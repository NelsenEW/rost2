//! Fast DDS XML profiles, for the default RMW (`rmw_fastrtps_cpp`).
//!
//! `XMLProfileManager::loadDefaultXMLFile` reads the file named by
//! `FASTDDS_DEFAULT_PROFILES_FILE`, then `./DEFAULT_FASTDDS_PROFILES.xml`
//! unless `SKIP_DEFAULT_XML_FILE=1`. Fast DDS 2 (ROS 2 Jazzy and before) has
//! `FASTRTPS` in both names instead (see [`names`]); on version 3 rmw_fastrtps
//! still reads the old variable, with a warning. It creates its participants from the
//! default participant profile (`is_default_profile="true"`), then applies
//! the ROS discovery options on top (`rmw_fastrtps_shared_cpp`
//! `participant.cpp`).
//!
//! The settings that decide what a participant discovers are honoured:
//! `builtin/initialPeersList`, `builtin/metatrafficUnicastLocatorList` /
//! `metatrafficMulticastLocatorList`, `builtin/discovery_config/
//! discoveryProtocol` with `discoveryServersList` (CLIENT, SUPER_CLIENT),
//! `participantID`, `port`, and UDPv4 `transport_descriptors` with
//! `interfaceWhiteList` / `maxInitialPeersRange` when
//! `useBuiltinTransports=false`.

use crate::ddsxml::{self, Element};
use crate::discovery_env::{NetPlan, Range};
use anyhow::{Context, Result, anyhow, bail};
use rustdds::Locator;
use rustdds::discovery::{DiscoveryServerPeer, ParticipantIndexPolicy, PortMapping};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, ToSocketAddrs};

/// Fast DDS 2's name of the profiles file variable.
const OLD_VARIABLE: &str = "FASTRTPS_DEFAULT_PROFILES_FILE";

/// (environment variable, file in the working directory) of the installed
/// Fast DDS: version 2 is `libfastrtps.so`, version 3 `libfastdds.so`.
pub fn names() -> (&'static str, &'static str) {
    let prefixes = std::env::var("AMENT_PREFIX_PATH").unwrap_or_default();
    let has = |lib: &str| prefixes.split(':').filter(|p| !p.is_empty()).any(|p| std::path::Path::new(p).join("lib").join(lib).exists());
    if has("libfastrtps.so") && !has("libfastdds.so") {
        (OLD_VARIABLE, "DEFAULT_FASTRTPS_PROFILES.xml")
    } else {
        ("FASTDDS_DEFAULT_PROFILES_FILE", "DEFAULT_FASTDDS_PROFILES.xml")
    }
}

/// A UDPv4 locator from the XML (port 0 = not given).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct XmlLocator {
    pub address: String,
    pub port: u16,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct FastDdsProfile {
    pub initial_peers: Vec<XmlLocator>,
    pub metatraffic_unicast: Vec<XmlLocator>,
    pub metatraffic_multicast: Option<Vec<XmlLocator>>,
    pub discovery_protocol: Option<String>,
    pub servers: Vec<(Option<String>, Vec<XmlLocator>)>,
    pub participant_id: Option<i32>,
    pub ports: [Option<u16>; 7],
    pub use_builtin_transports: Option<bool>,
    /// UDPv4 user transports: (interface allowlist, maxInitialPeersRange).
    pub udp_transports: Vec<(Vec<String>, Option<u32>)>,
    /// Non-UDPv4 user transports (TCP, SHM, ...).
    pub other_transports: Vec<String>,
}

const PORT_TAGS: [&str; 7] = ["portBase", "domainIDGain", "participantIDGain", "offsetd0", "offsetd1", "offsetd2", "offsetd3"];

fn locators(list: &Element) -> Vec<XmlLocator> {
    let mut v = Vec::new();
    for loc in list.children_named("locator") {
        for kind in &loc.children {
            if !kind.name.eq_ignore_ascii_case("udpv4") {
                continue;
            }
            v.push(XmlLocator {
                address: kind.child_text("address").unwrap_or("").to_string(),
                port: kind.child_text("port").and_then(|p| p.parse().ok()).unwrap_or(0),
            });
        }
    }
    v
}

fn truthy(s: &str) -> bool {
    s.trim().eq_ignore_ascii_case("true")
}

impl FastDdsProfile {
    /// The default profile from the files Fast DDS would load, if any.
    pub fn from_env() -> Result<Option<FastDdsProfile>> {
        let mut files = Vec::new();
        let (variable, in_cwd) = names();
        // rmw_fastrtps on Fast DDS 3 (`participant.cpp`) loads the file under
        // the old name itself, before the library loads its own.
        if variable != OLD_VARIABLE {
            if let Ok(f) = std::env::var(OLD_VARIABLE) {
                if !f.is_empty() {
                    static WARNED: std::sync::Once = std::sync::Once::new();
                    WARNED.call_once(|| {
                        eprintln!(
                            "[WARN] [rmw_fastrtps_shared_cpp]: {OLD_VARIABLE} value is used for participant configuration, \
                             but it is deprecated and will no longer be supported. Use {variable} instead."
                        )
                    });
                    files.push((f, true));
                }
            }
        }
        if let Ok(f) = std::env::var(variable) {
            if !f.is_empty() {
                files.push((f, true));
            }
        }
        if std::env::var("SKIP_DEFAULT_XML_FILE").map(|v| v.starts_with('1')) != Ok(true) {
            files.push((in_cwd.to_string(), false));
        }
        let mut out: Option<FastDdsProfile> = None;
        for (f, required) in files {
            let text = match std::fs::read_to_string(&f) {
                Ok(t) => t,
                // Fast DDS logs an error for an unreadable named file and
                // carries on with defaults.
                Err(_) if !required => continue,
                Err(_) => {
                    if std::env::var_os("ROST2_DEBUG").is_some() {
                        eprintln!("[rost2] cannot read {f}");
                    }
                    continue;
                }
            };
            if let Some(p) = Self::parse(&text).with_context(|| f.clone())? {
                out = Some(p);
            }
        }
        Ok(out)
    }

    /// The default participant profile of one XML file.
    pub fn parse(text: &str) -> Result<Option<FastDdsProfile>> {
        let (root, _) = ddsxml::parse_one(text, ddsxml::STRICT)?;
        let profiles = if root.name == "profiles" {
            root
        } else if root.name == "dds" {
            match root.child("profiles") {
                Some(p) => p.clone(),
                None => return Ok(None),
            }
        } else {
            bail!("<profiles> element not found");
        };
        let mut transports: Vec<(String, Element)> = Vec::new();
        for tds in profiles.children_named("transport_descriptors") {
            for td in tds.children_named("transport_descriptor") {
                if let Some(id) = td.child_text("transport_id") {
                    transports.push((id.to_string(), td.clone()));
                }
            }
        }
        let mut chosen = None;
        for p in profiles.children_named("participant") {
            if p.attr("is_default_profile").is_some_and(truthy) {
                chosen = Some(p);
            }
        }
        let Some(part) = chosen else { return Ok(None) };
        let mut prof = FastDdsProfile::default();
        let Some(rtps) = part.child("rtps") else { return Ok(Some(prof)) };
        if let Some(b) = rtps.child("builtin") {
            if let Some(l) = b.child("initialPeersList") {
                prof.initial_peers = locators(l);
            }
            if let Some(l) = b.child("metatrafficUnicastLocatorList") {
                prof.metatraffic_unicast = locators(l);
            }
            if let Some(l) = b.child("metatrafficMulticastLocatorList") {
                prof.metatraffic_multicast = Some(locators(l));
            }
            if let Some(dc) = b.child("discovery_config") {
                prof.discovery_protocol = dc.child_text("discoveryProtocol").map(str::to_string);
                if let Some(sl) = dc.child("discoveryServersList") {
                    for rs in sl.children_named("RemoteServer") {
                        let mut locs = Vec::new();
                        if let Some(l) = rs.child("metatrafficUnicastLocatorList") {
                            locs = locators(l);
                        }
                        prof.servers.push((rs.attr("prefix").map(str::to_string), locs));
                    }
                }
            }
        }
        if let Some(id) = rtps.child_text("participantID") {
            prof.participant_id = Some(id.parse().map_err(|_| anyhow!("participantID {id}: invalid"))?);
        }
        if let Some(port) = rtps.child("port") {
            for (i, t) in PORT_TAGS.iter().enumerate() {
                if let Some(v) = port.child_text(t) {
                    prof.ports[i] = Some(v.parse().map_err(|_| anyhow!("port/{t} {v}: invalid"))?);
                }
            }
        }
        prof.use_builtin_transports = rtps.child_text("useBuiltinTransports").map(truthy);
        if let Some(ut) = rtps.child("userTransports") {
            for id in ut.children_named("transport_id") {
                let id = id.text.trim();
                let Some((_, td)) = transports.iter().find(|(t, _)| t == id) else { bail!("transport_id {id}: not defined") };
                let kind = td.child_text("type").unwrap_or("").to_string();
                if kind == "UDPv4" {
                    let mut allow = Vec::new();
                    for wl in td.children.iter().filter(|c| c.name == "interfaceWhiteList" || c.name == "interface_allowlist") {
                        for a in &wl.children {
                            let v = a.attr("name").map(str::to_string).unwrap_or_else(|| a.text.trim().to_string());
                            if !v.is_empty() {
                                allow.push(v);
                            }
                        }
                    }
                    let range = td.child_text("maxInitialPeersRange").and_then(|v| v.parse().ok());
                    prof.udp_transports.push((allow, range));
                } else {
                    prof.other_transports.push(kind);
                }
            }
        }
        Ok(Some(prof))
    }

    fn port_mapping(&self) -> Option<PortMapping> {
        if self.ports.iter().all(Option::is_none) {
            return None;
        }
        let mut m = PortMapping::RTPS_DEFAULT;
        let slots = [
            &mut m.base,
            &mut m.domain_gain,
            &mut m.participant_gain,
            &mut m.d0,
            &mut m.d1,
            &mut m.d2,
            &mut m.d3,
        ];
        for (s, v) in slots.into_iter().zip(self.ports) {
            if let Some(v) = v {
                *s = v;
            }
        }
        (m != PortMapping::RTPS_DEFAULT).then_some(m)
    }

    fn resolve_ip(a: &str) -> Result<IpAddr> {
        if let Ok(ip) = a.parse::<Ipv4Addr>() {
            return Ok(IpAddr::V4(ip));
        }
        (a, 0)
            .to_socket_addrs()
            .ok()
            .and_then(|mut it| it.find(SocketAddr::is_ipv4))
            .map(|s| s.ip())
            .ok_or_else(|| anyhow!("Unable to resolve {a}"))
    }

    /// The interfaces of the UDPv4 user transport's allowlist (None when the
    /// builtin transports are used or there is no allowlist).
    fn allowlist(&self) -> Result<Option<Vec<IpAddr>>> {
        if self.use_builtin_transports != Some(false) {
            return Ok(None);
        }
        let names: Vec<&String> = self.udp_transports.iter().flat_map(|(a, _)| a).collect();
        if names.is_empty() {
            return Ok(None);
        }
        let host = crate::cyclone::host_interfaces();
        let mut ips = Vec::new();
        for n in names {
            match n.parse::<Ipv4Addr>() {
                Ok(ip) => ips.push(IpAddr::V4(ip)),
                Err(_) => ips.extend(host.iter().filter(|h| &h.name == n).map(|h| IpAddr::V4(h.ip))),
            }
        }
        if ips.is_empty() {
            bail!("interfaceWhiteList matches no local interface");
        }
        Ok(Some(ips))
    }

    fn max_initial_peers_range(&self, range: Range) -> u16 {
        if self.use_builtin_transports == Some(false) {
            if let Some(r) = self.udp_transports.iter().find_map(|(_, r)| *r) {
                return r.min(u16::MAX as u32) as u16;
            }
        }
        // rmw_fastrtps LOCALHOST replaces the transports with one of range 32.
        if range == Range::Localhost { 32 } else { 4 }
    }

    fn spdp_port(&self, domain: u16, pid: u16) -> u32 {
        let m = self.port_mapping().unwrap_or(PortMapping::RTPS_DEFAULT);
        m.base as u32 + m.domain_gain as u32 * domain as u32 + m.d1 as u32 + m.participant_gain as u32 * pid as u32
    }

    /// Transport-level settings (interfaces, ports, participant id) also used
    /// by discovery-server clients.
    pub fn apply_transport(&self, plan: &mut NetPlan, domain: u16) -> Result<()> {
        if !self.other_transports.is_empty() && self.use_builtin_transports == Some(false) && self.udp_transports.is_empty() {
            bail!("Fast DDS profile uses only {:?} transports; rost2 speaks UDPv4", self.other_transports);
        }
        for t in &self.other_transports {
            plan.notes.push(format!("Fast DDS {t} transport: not used by rost2 (UDPv4 only)"));
        }
        if let Some(ips) = self.allowlist()? {
            plan.only_networks = Some(ips);
        }
        let mut unicast_ips: Vec<IpAddr> = Vec::new();
        for l in &self.metatraffic_unicast {
            if !l.address.is_empty() && l.address != "0.0.0.0" {
                unicast_ips.push(Self::resolve_ip(&l.address)?);
            }
            if l.port != 0 {
                plan.notes.push(format!("metatrafficUnicastLocatorList port {}: rost2 uses the well-known port", l.port));
            }
        }
        if !unicast_ips.is_empty() {
            plan.only_networks = Some(match plan.only_networks.take() {
                Some(allow) => unicast_ips.into_iter().filter(|ip| allow.contains(ip)).collect(),
                None => unicast_ips,
            });
        }
        if let Some(pm) = self.port_mapping() {
            if !pm.fits(domain, 119) {
                bail!("port: port numbers out of range for domain {domain}");
            }
            plan.ports = Some(pm);
        }
        if let Some(id) = self.participant_id {
            if id >= 0 {
                plan.transport.participant_index = ParticipantIndexPolicy::Fixed(id as u16);
            }
        }
        Ok(())
    }

    /// Apply the profile to a SIMPLE-discovery participant (after the ROS
    /// discovery range has been mapped).
    pub fn apply(&self, plan: &mut NetPlan, domain: u16, range: Range) -> Result<()> {
        self.apply_transport(plan, domain)?;
        match self.discovery_protocol.as_deref() {
            None | Some("SIMPLE") => {}
            Some("NONE") => plan.transport.ignore_remote_participants = true,
            Some(p) => plan.notes.push(format!("discoveryProtocol {p}: rost2 uses SIMPLE discovery")),
        }
        // Unicast metatraffic without a multicast list: no SPDP multicast.
        if !self.metatraffic_unicast.is_empty() && self.metatraffic_multicast.as_ref().is_none_or(Vec::is_empty) {
            plan.transport.multicast = false;
        }
        if let Some(mc) = &self.metatraffic_multicast {
            if mc.is_empty() {
                plan.transport.multicast = false;
            }
        }
        // initialPeersList: unicast SPDP destinations. A peer without a port
        // is probed on the first maxInitialPeersRange participant ports.
        if range != Range::Off {
            let probe = self.max_initial_peers_range(range);
            for l in &self.initial_peers {
                let ip = Self::resolve_ip(&l.address)?;
                if ip.is_multicast() {
                    continue; // the SPDP multicast group, already announced to when multicast is on
                }
                if l.port != 0 {
                    plan.transport.spdp_unicast_peers.push(Locator::from(SocketAddr::new(ip, l.port)));
                } else {
                    for pid in 0..probe {
                        let p = self.spdp_port(domain, pid);
                        if p <= u16::MAX as u32 {
                            plan.transport.spdp_unicast_peers.push(Locator::from(SocketAddr::new(ip, p as u16)));
                        }
                    }
                }
            }
        }
        Ok(())
    }

    /// CLIENT / SUPER_CLIENT with a server list: the discovery servers.
    pub fn discovery_client(&self) -> Result<Option<(&'static str, Vec<DiscoveryServerPeer>)>> {
        let kind = match self.discovery_protocol.as_deref() {
            Some("CLIENT") => "CLIENT",
            Some("SUPER_CLIENT") => "SUPER_CLIENT",
            _ => return Ok(None),
        };
        let mut out = Vec::new();
        for (i, (prefix, locs)) in self.servers.iter().enumerate() {
            let guid_prefix = match prefix {
                Some(p) => {
                    let bytes: Vec<u8> = p
                        .split('.')
                        .map(|b| u8::from_str_radix(b.trim(), 16))
                        .collect::<std::result::Result<_, _>>()
                        .map_err(|_| anyhow!("RemoteServer prefix {p}: invalid"))?;
                    if bytes.len() != 12 {
                        bail!("RemoteServer prefix {p}: invalid");
                    }
                    rustdds::GuidPrefix::new(&bytes)
                }
                None => DiscoveryServerPeer::default_ros2_prefix(i.min(255) as u8),
            };
            let mut locators = Vec::new();
            for l in locs {
                let port = if l.port == 0 { crate::discovery_env::DEFAULT_SERVER_PORT } else { l.port };
                locators.push(Locator::from(SocketAddr::new(Self::resolve_ip(&l.address)?, port)));
            }
            out.push(DiscoveryServerPeer { guid_prefix, locators });
        }
        if out.is_empty() {
            return Ok(None);
        }
        Ok(Some((kind, out)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const XML: &str = r#"<?xml version="1.0" encoding="UTF-8" ?>
<dds xmlns="http://www.eprosima.com">
  <profiles>
    <transport_descriptors>
      <transport_descriptor>
        <transport_id>robot_udp</transport_id>
        <type>UDPv4</type>
        <interfaceWhiteList><address>10.42.0.2</address></interfaceWhiteList>
        <maxInitialPeersRange>8</maxInitialPeersRange>
      </transport_descriptor>
    </transport_descriptors>
    <participant profile_name="other"><rtps><participantID>3</participantID></rtps></participant>
    <participant profile_name="robot" is_default_profile="true">
      <rtps>
        <useBuiltinTransports>false</useBuiltinTransports>
        <userTransports><transport_id>robot_udp</transport_id></userTransports>
        <builtin>
          <initialPeersList>
            <locator><udpv4><address>10.42.0.1</address></udpv4></locator>
            <locator><udpv4><address>10.42.0.5</address><port>7777</port></udpv4></locator>
          </initialPeersList>
        </builtin>
      </rtps>
    </participant>
  </profiles>
</dds>"#;

    #[test]
    fn default_profile() {
        let p = FastDdsProfile::parse(XML).unwrap().unwrap();
        assert_eq!(p.participant_id, None);
        assert_eq!(p.initial_peers.len(), 2);
        assert_eq!(p.udp_transports, vec![(vec!["10.42.0.2".to_string()], Some(8))]);
        let mut plan = NetPlan::default();
        p.apply(&mut plan, 0, Range::Subnet).unwrap();
        assert_eq!(plan.only_networks, Some(vec![IpAddr::V4(Ipv4Addr::new(10, 42, 0, 2))]));
        assert_eq!(plan.transport.spdp_unicast_peers.len(), 9);
        assert_eq!(plan.transport.spdp_unicast_peers[1], Locator::from("10.42.0.1:7412".parse::<SocketAddr>().unwrap()));
        assert!(plan.transport.multicast);
    }

    #[test]
    fn unicast_only_and_server() {
        let x = r#"<profiles><participant profile_name="p" is_default_profile="true"><rtps>
          <participantID>5</participantID>
          <port><portBase>9000</portBase></port>
          <builtin>
            <metatrafficUnicastLocatorList><locator><udpv4><address>127.0.0.1</address></udpv4></locator></metatrafficUnicastLocatorList>
            <discovery_config><discoveryProtocol>SUPER_CLIENT</discoveryProtocol>
              <discoveryServersList><RemoteServer prefix="44.53.01.5f.45.50.52.4f.53.49.4d.41">
                <metatrafficUnicastLocatorList><locator><udpv4><address>127.0.0.1</address><port>11812</port></udpv4></locator></metatrafficUnicastLocatorList>
              </RemoteServer></discoveryServersList>
            </discovery_config>
          </builtin></rtps></participant></profiles>"#;
        let p = FastDdsProfile::parse(x).unwrap().unwrap();
        let mut plan = NetPlan::default();
        p.apply(&mut plan, 0, Range::Subnet).unwrap();
        assert!(!plan.transport.multicast);
        assert_eq!(plan.transport.participant_index, ParticipantIndexPolicy::Fixed(5));
        assert_eq!(plan.ports.unwrap().base, 9000);
        let (kind, servers) = p.discovery_client().unwrap().unwrap();
        assert_eq!(kind, "SUPER_CLIENT");
        assert_eq!(servers[0].guid_prefix, DiscoveryServerPeer::default_ros2_prefix(1));
        assert_eq!(servers[0].locators, vec![Locator::from("127.0.0.1:11812".parse::<SocketAddr>().unwrap())]);
        assert!(FastDdsProfile::parse("<profiles><participant profile_name=\"x\"/></profiles>").unwrap().is_none());
    }
}
