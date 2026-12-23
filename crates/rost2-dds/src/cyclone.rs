//! Cyclone DDS configuration (`CYCLONEDDS_URI`) mapped onto the RustDDS
//! participant, for `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`.
//!
//! Follows Cyclone DDS 0.10 (the version in ROS 2 Jazzy):
//!
//! * `ddsi_config.c` `ddsi_config_init`: the URI is a list of sources
//!   separated by `,` (and whitespace). A source starting with `<` is inline
//!   XML, which may leave out the `CycloneDDS` and `Domain` elements, use
//!   `</>` and unique prefixes of element names; anything else is a file
//!   (`file://` prefix optional), which must be a complete `CycloneDDS`
//!   document. Later sources override earlier ones; lists (`Peers`,
//!   `Interfaces`) accumulate. `Domain` elements apply when their `Id` is
//!   `any` or the domain id. Element and attribute names are case-insensitive
//!   and values expand `${VAR}` (`ddsrt_expand_envvars`).
//! * rmw_cyclonedds_cpp `check_create_domain`: the configuration derived from
//!   `ROS_AUTOMATIC_DISCOVERY_RANGE` / `ROS_STATIC_PEERS` comes first, then
//!   `CYCLONEDDS_URI`.
//! * `ddsi_ownip.c` (interface selection), `q_init.c` (multicast fallback,
//!   participant index), `q_addrset.c` (peer port expansion).

use crate::ddsxml::{self, Element};
use anyhow::{Context, Result, anyhow, bail};
use rustdds::Locator;
use rustdds::discovery::{DiscoveryTransportConfig, ParticipantIndexPolicy, PortMapping};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, ToSocketAddrs};

/// One `General/Interfaces/NetworkInterface` entry.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct IfaceSpec {
    pub name: Option<String>,
    pub address: Option<String>,
    pub autodetermine: bool,
    /// `multicast` attribute: None = default.
    pub multicast: Option<bool>,
    pub presence_required: bool,
}

/// The parts of a Cyclone configuration that change what a participant can
/// discover or how it is reached.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CycloneConfig {
    pub interfaces: Vec<IfaceSpec>,
    /// Deprecated `General/NetworkInterfaceAddress` (None = auto).
    pub network_interface_address: Option<String>,
    /// `General/AllowMulticast` (raw, last wins).
    pub allow_multicast: Option<String>,
    /// `Discovery/Peers/Peer@address`, accumulated over sources.
    pub peers: Vec<String>,
    /// `Discovery/Peers@AddLocalhost` (raw; `default` = only without SPDP multicast).
    pub add_localhost: Option<String>,
    pub participant_index: Option<String>,
    pub max_auto_participant_index: Option<String>,
    pub ports: [Option<String>; 7],
    pub tag: Option<String>,
    pub spdp_multicast_address: Option<String>,
    pub external_domain_id: Option<String>,
    pub transport: Option<String>,
    pub use_ipv6: Option<String>,
    pub socket_receive_buffer_min: Option<String>,
}

const PORT_NAMES: [&str; 7] =
    ["Base", "DomainGain", "ParticipantGain", "MulticastMetaOffset", "UnicastMetaOffset", "MulticastDataOffset", "UnicastDataOffset"];

// Element names per level (ddsi_cfgelems.h, Cyclone DDS 0.10), used to resolve
// unique prefixes in inline configuration. `a|b` are aliases of one element.
const ROOT: &[&str] = &[
    "Domain", "General", "Partitioning", "Channels", "Threads", "Sizing", "Compatibility", "Discovery", "Tracing",
    "Internal|Unsupported", "TCP", "DDSSecurity", "SSL", "SharedMemory", "DDSI2E|DDSI2",
];
const DOMAIN: &[&str] = &[
    "General", "Security|DDSSecurity", "Partitioning", "Channels", "Threads", "Sizing", "Compatibility", "Discovery",
    "Tracing", "Internal|Unsupported", "TCP", "SSL", "SharedMemory",
];
const GENERAL: &[&str] = &[
    "MulticastRecvNetworkInterfaceAddresses", "Interfaces", "NetworkInterfaceAddress", "ExternalNetworkAddress",
    "ExternalNetworkMask", "AllowMulticast", "PreferMulticast", "MulticastTimeToLive", "DontRoute", "UseIPv6",
    "Transport", "EnableMulticastLoopback", "MaxMessageSize", "MaxRexmitMessageSize", "FragmentSize",
    "RedundantNetworking", "EntityAutoNaming",
];
const DISCOVERY: &[&str] = &[
    "Tag", "ExternalDomainId", "DSGracePeriod", "Peers", "ParticipantIndex", "MaxAutoParticipantIndex",
    "SPDPMulticastAddress", "SPDPInterval", "DefaultMulticastAddress", "Ports", "EnableTopicDiscoveryEndpoints",
    "LeaseDuration",
];
const INTERNAL: &[&str] = &["MinimumSocketReceiveBufferSize", "SocketReceiveBufferSize", "Watermarks"];
const NETIF_ATTRS: &[&str] =
    &["autodetermine", "name", "address", "priority", "prefer_multicast", "presence_required", "multicast"];

/// Canonical name of `name` among `known` (case-insensitive, aliases), or a
/// unique prefix of one when `prefix_ok` (inline sources only).
fn resolve(name: &str, known: &[&'static str], prefix_ok: bool) -> Option<&'static str> {
    for k in known {
        if k.split('|').any(|a| a.eq_ignore_ascii_case(name)) {
            return Some(k.split('|').next().unwrap_or(k));
        }
    }
    if !prefix_ok {
        return None;
    }
    let lname = name.to_ascii_lowercase();
    let mut hit = None;
    for k in known {
        for a in k.split('|') {
            if a.to_ascii_lowercase().starts_with(&lname) {
                if hit.is_some_and(|h: &str| h != k.split('|').next().unwrap_or(k)) {
                    return None; // ambiguous
                }
                hit = Some(k.split('|').next().unwrap_or(k));
            }
        }
    }
    hit
}

struct Walker<'a> {
    cfg: &'a mut CycloneConfig,
    domain: u32,
    inline: bool,
}

impl Walker<'_> {
    fn val(&self, s: &str) -> Result<String> {
        ddsxml::expand_env(s.trim(), &[("CYCLONEDDS_DOMAIN_ID", self.domain.to_string())])
    }

    fn attr(&self, e: &Element, want: &str, known: &[&'static str]) -> Result<Option<String>> {
        for (k, v) in &e.attrs {
            if resolve(k, known, self.inline) == Some(want) {
                return Ok(Some(self.val(v)?));
            }
        }
        Ok(None)
    }

    fn root(&mut self, e: &Element) -> Result<()> {
        // CycloneDDS: Domain elements, or settings moved to Domain.
        for c in &e.children {
            match resolve(&c.name, ROOT, self.inline) {
                Some("Domain") => self.domain_elem(c)?,
                Some("DDSI2E") => self.domain_body(c)?,
                Some(other) => self.domain_child(other, c)?,
                None => bail!("{}: unknown element", c.name),
            }
        }
        Ok(())
    }

    fn domain_elem(&mut self, e: &Element) -> Result<()> {
        let id = self.attr(e, "Id", &["Id"])?.unwrap_or_else(|| "any".into());
        if !id.eq_ignore_ascii_case("any") {
            let n: u32 = id.parse().map_err(|_| anyhow!("'{id}': neither 'any' nor a less than 2**32-1"))?;
            if n != self.domain {
                return Ok(()); // URES_SKIP_ELEMENT
            }
        }
        self.domain_body(e)
    }

    fn domain_body(&mut self, e: &Element) -> Result<()> {
        for c in &e.children {
            match resolve(&c.name, DOMAIN, self.inline) {
                Some(n) => self.domain_child(n, c)?,
                None => bail!("{}: unknown element", c.name),
            }
        }
        Ok(())
    }

    fn domain_child(&mut self, name: &str, e: &Element) -> Result<()> {
        match name {
            "General" => self.general(e),
            "Discovery" => self.discovery(e),
            "Internal" => self.internal(e),
            _ => Ok(()), // Tracing, Sizing, SharedMemory, ... do not affect discovery
        }
    }

    fn general(&mut self, e: &Element) -> Result<()> {
        for c in &e.children {
            match resolve(&c.name, GENERAL, self.inline) {
                Some("Interfaces") => {
                    for ni in &c.children {
                        if !ni.name.eq_ignore_ascii_case("NetworkInterface")
                            && !(self.inline && "networkinterface".starts_with(&ni.name.to_ascii_lowercase()))
                        {
                            bail!("{}: unknown element", ni.name);
                        }
                        let b = |v: Option<String>, d: bool| -> Result<bool> {
                            match v.as_deref().map(str::to_ascii_lowercase).as_deref() {
                                None => Ok(d),
                                Some("true") => Ok(true),
                                Some("false") => Ok(false),
                                Some(x) => bail!("'{x}': invalid boolean"),
                            }
                        };
                        let mc = self.attr(ni, "multicast", NETIF_ATTRS)?;
                        let multicast = match mc.as_deref().map(str::to_ascii_lowercase).as_deref() {
                            None | Some("default") => None,
                            Some("true") => Some(true),
                            Some("false") => Some(false),
                            Some(x) => bail!("'{x}': invalid multicast setting"),
                        };
                        self.cfg.interfaces.push(IfaceSpec {
                            name: self.attr(ni, "name", NETIF_ATTRS)?.filter(|s| !s.is_empty()),
                            address: self.attr(ni, "address", NETIF_ATTRS)?.filter(|s| !s.is_empty()),
                            autodetermine: b(self.attr(ni, "autodetermine", NETIF_ATTRS)?, false)?,
                            multicast,
                            presence_required: b(self.attr(ni, "presence_required", NETIF_ATTRS)?, true)?,
                        });
                    }
                }
                Some("NetworkInterfaceAddress") => {
                    let v = self.val(&c.text)?;
                    self.cfg.network_interface_address = (!v.eq_ignore_ascii_case("auto") && !v.is_empty()).then_some(v);
                }
                Some("AllowMulticast") => self.cfg.allow_multicast = Some(self.val(&c.text)?),
                Some("Transport") => self.cfg.transport = Some(self.val(&c.text)?),
                Some("UseIPv6") => self.cfg.use_ipv6 = Some(self.val(&c.text)?),
                Some(_) => {}
                None => bail!("{}: unknown element", c.name),
            }
        }
        Ok(())
    }

    fn discovery(&mut self, e: &Element) -> Result<()> {
        for c in &e.children {
            match resolve(&c.name, DISCOVERY, self.inline) {
                Some("Peers") => {
                    if let Some(v) = self.attr(c, "AddLocalhost", &["AddLocalhost"])? {
                        self.cfg.add_localhost = Some(v);
                    }
                    for p in &c.children {
                        if !p.name.eq_ignore_ascii_case("Peer") && !(self.inline && "peer".starts_with(&p.name.to_ascii_lowercase())) {
                            bail!("{}: unknown element", p.name);
                        }
                        let a = self.attr(p, "Address", &["Address"])?.ok_or_else(|| anyhow!("Peer: missing address"))?;
                        self.cfg.peers.push(a);
                    }
                }
                Some("ParticipantIndex") => self.cfg.participant_index = Some(self.val(&c.text)?),
                Some("MaxAutoParticipantIndex") => self.cfg.max_auto_participant_index = Some(self.val(&c.text)?),
                Some("Tag") => self.cfg.tag = Some(self.val(&c.text)?),
                Some("SPDPMulticastAddress") => self.cfg.spdp_multicast_address = Some(self.val(&c.text)?),
                Some("ExternalDomainId") => self.cfg.external_domain_id = Some(self.val(&c.text)?),
                Some("Ports") => {
                    for p in &c.children {
                        let Some(n) = resolve(&p.name, &PORT_NAMES, self.inline) else { bail!("{}: unknown element", p.name) };
                        let i = PORT_NAMES.iter().position(|x| *x == n).unwrap_or(0);
                        self.cfg.ports[i] = Some(self.val(&p.text)?);
                    }
                }
                Some(_) => {}
                None => bail!("{}: unknown element", c.name),
            }
        }
        Ok(())
    }

    fn internal(&mut self, e: &Element) -> Result<()> {
        for c in &e.children {
            // Internal has many more elements; only these two matter here.
            match resolve(&c.name, INTERNAL, false) {
                Some("SocketReceiveBufferSize") => {
                    if let Some(m) = self.attr(c, "min", &["min", "max"])? {
                        self.cfg.socket_receive_buffer_min = Some(m);
                    }
                }
                Some("MinimumSocketReceiveBufferSize") => self.cfg.socket_receive_buffer_min = Some(self.val(&c.text)?),
                _ => {}
            }
        }
        Ok(())
    }
}

impl CycloneConfig {
    /// Parse a `CYCLONEDDS_URI`-style source list for `domain`, merging into
    /// `self` (so the rmw's own fragment can come first).
    pub fn merge_sources(&mut self, uri: &str, domain: u32) -> Result<()> {
        let mut rest = uri;
        loop {
            rest = rest.trim_start_matches(|c: char| c.is_whitespace() || c == ',');
            if rest.is_empty() {
                return Ok(());
            }
            if rest.starts_with('<') {
                let (e, used) = ddsxml::parse_one(rest, ddsxml::CYCLONE_INLINE).context("CYCLONEDDS_URI inline XML")?;
                let mut w = Walker { cfg: self, domain, inline: true };
                if e.name.eq_ignore_ascii_case("CycloneDDS") {
                    w.root(&e)?;
                } else if e.name.eq_ignore_ascii_case("Domain") {
                    w.domain_elem(&e)?;
                } else {
                    // implicit CycloneDDS/Domain
                    let wrapper = Element { name: "Domain".into(), children: vec![e], ..Default::default() };
                    w.domain_body(&wrapper)?;
                }
                rest = &rest[used..];
            } else {
                let end = rest.find(',').unwrap_or(rest.len());
                let tok = rest[..end].trim_end();
                let text = std::fs::read_to_string(tok)
                    .or_else(|e| match tok.strip_prefix("file://") {
                        Some(p) => std::fs::read_to_string(p),
                        None => Err(e),
                    })
                    .map_err(|_| anyhow!("can't open configuration file {tok}"))?;
                let (e, _) = ddsxml::parse_one(&text, ddsxml::STRICT).with_context(|| format!("{tok}"))?;
                if !e.name.eq_ignore_ascii_case("CycloneDDS") {
                    bail!("{tok}: {}: unknown element", e.name);
                }
                Walker { cfg: self, domain, inline: false }.root(&e).with_context(|| format!("{tok}"))?;
                rest = &rest[end..];
            }
        }
    }
}

/// A local IPv4 interface address.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HostIface {
    pub name: String,
    pub ip: Ipv4Addr,
    pub netmask: Ipv4Addr,
    pub loopback: bool,
    pub multicast: bool,
    pub wireless: bool,
    pub point_to_point: bool,
}

pub fn host_interfaces() -> Vec<HostIface> {
    let mut v = Vec::new();
    for i in netdev::get_interfaces() {
        if !i.is_up() {
            continue;
        }
        for n in &i.ipv4 {
            v.push(HostIface {
                name: i.name.clone(),
                ip: n.addr(),
                netmask: n.netmask(),
                loopback: i.is_loopback(),
                multicast: i.is_multicast(),
                wireless: matches!(i.if_type, netdev::interface::types::InterfaceType::Wireless80211),
                point_to_point: i.is_point_to_point(),
            });
        }
    }
    v
}

/// Cyclone's interface quality ordering (best first), for `autodetermine`.
fn quality(i: &HostIface) -> u8 {
    let mut q = 0;
    if !i.loopback {
        q += 4;
    }
    if i.multicast {
        q += 2;
    }
    if !i.point_to_point {
        q += 1;
    }
    q
}

fn find_iface<'h>(spec: &IfaceSpec, host: &'h [HostIface]) -> Result<Option<&'h HostIface>> {
    let by_name = |n: &str| host.iter().find(|h| h.name == n);
    let by_addr = |a: &str| -> Result<Option<&'h HostIface>> {
        let a = a.trim_start_matches("udp/");
        let ip: Ipv4Addr = match a.parse() {
            Ok(ip) => ip,
            Err(_) => match (a, 0).to_socket_addrs().ok().and_then(|mut it| it.find(|s| s.is_ipv4())) {
                Some(SocketAddr::V4(s)) => *s.ip(),
                _ => bail!("{a}: does not match an available interface"),
            },
        };
        if let Some(h) = host.iter().find(|h| h.ip == ip) {
            return Ok(Some(h));
        }
        // network address: host part zero, network part matches
        Ok(host.iter().find(|h| {
            let (r, m, i) = (u32::from(ip), u32::from(h.netmask), u32::from(h.ip));
            r & !m == 0 && r & m == i & m
        }))
    };
    let found = match (&spec.name, &spec.address) {
        (Some(n), Some(a)) => {
            let (x, y) = (by_name(n), by_addr(a)?);
            if x.is_some() && y.is_some() && x != y {
                bail!("{n}/{a}: do not match the same interface");
            }
            x.or(y)
        }
        (Some(n), None) => by_name(n),
        (None, Some(a)) => by_addr(a)?,
        (None, None) => bail!("Nameless and address-less interface listed in interfaces."),
    };
    if found.is_none() && spec.presence_required {
        bail!("{}: does not match an available interface", spec.name.clone().or(spec.address.clone()).unwrap_or_default());
    }
    Ok(found)
}

const AMC_SPDP: u8 = 1;
const AMC_ASM: u8 = 2;
const AMC_SSM: u8 = 4;
const AMC_DEFAULT: u8 = 8;

fn parse_allow_multicast(v: &str) -> Result<u8> {
    let mut f = 0u8;
    for tok in v.split(',').map(str::trim).filter(|t| !t.is_empty()) {
        let (neg, t) = match tok.strip_prefix('-') {
            Some(t) => (true, t),
            None => (false, tok),
        };
        let bits = match t.to_ascii_lowercase().as_str() {
            "false" => 0,
            "spdp" => AMC_SPDP,
            "asm" => AMC_ASM,
            "ssm" => AMC_SSM,
            "true" => AMC_SPDP | AMC_ASM | AMC_SSM,
            "default" => AMC_DEFAULT,
            _ => bail!("'{tok}': invalid AllowMulticast value"),
        };
        if t.eq_ignore_ascii_case("false") && !neg {
            f = 0;
        } else if neg {
            f &= !bits;
        } else {
            f |= bits;
        }
    }
    Ok(f)
}

fn parse_size(v: &str) -> Result<usize> {
    let v = v.trim();
    if v.eq_ignore_ascii_case("default") {
        return Ok(0);
    }
    let split = v.find(|c: char| !c.is_ascii_digit() && c != '.').unwrap_or(v.len());
    let num: f64 = v[..split].parse().map_err(|_| anyhow!("{v}: invalid size"))?;
    let mult: f64 = match v[split..].trim() {
        "" | "B" => 1.0,
        "KiB" | "kB" | "KB" => 1024.0,
        "MiB" | "MB" => 1048576.0,
        "GiB" | "GB" => 1073741824.0,
        u => bail!("{v}: unknown unit {u}"),
    };
    Ok((num * mult) as usize)
}

/// What the RustDDS participant should do for a Cyclone configuration.
#[derive(Debug, Clone, Default)]
pub struct CyclonePlan {
    pub transport: DiscoveryTransportConfig,
    pub only_networks: Option<Vec<IpAddr>>,
    pub recv_buf_min: Option<usize>,
    pub ports: Option<PortMapping>,
    /// Settings rost2 does not reproduce (reported with ROST2_DEBUG).
    pub notes: Vec<String>,
}

impl CyclonePlan {
    /// Only loopback interfaces are selected (a single-computer robot).
    pub fn loopback_only(&self) -> bool {
        self.only_networks.as_ref().is_some_and(|n| !n.is_empty() && n.iter().all(IpAddr::is_loopback))
    }
}

fn peer_locators(addr: &str, ports: &PortMapping, domain: u16, max_idx: u16) -> Result<Vec<Locator>> {
    let mut out = Vec::new();
    for a in addr.split(',').map(str::trim).filter(|a| !a.is_empty()) {
        let a = a.strip_prefix("udp/").unwrap_or(a);
        if a.starts_with('[') || a.matches(':').count() > 1 {
            bail!("{a}: IPv6 peers are not supported by rost2");
        }
        let (host, port) = match a.rsplit_once(':') {
            Some((h, p)) => (h, Some(p.parse::<u16>().map_err(|_| anyhow!("{a}: not a valid address"))?)),
            None => (a, None),
        };
        let ip: IpAddr = match host.parse::<Ipv4Addr>() {
            Ok(ip) => IpAddr::V4(ip),
            Err(_) => (host, 0)
                .to_socket_addrs()
                .ok()
                .and_then(|mut it| it.find(SocketAddr::is_ipv4))
                .map(|s| s.ip())
                .ok_or_else(|| anyhow!("{a}: unknown address"))?,
        };
        if ip.is_multicast() {
            // Cyclone adds the SPDP multicast port; RustDDS only multicasts to
            // 239.255.0.1.
            bail!("{a}: multicast peers are not supported by rost2");
        }
        match port {
            Some(p) => out.push(Locator::from(SocketAddr::new(ip, p))),
            None => {
                // q_addrset.c: indices 0 .. MaxAutoParticipantIndex-1 (at least 0)
                for i in 0..max_idx.max(1) {
                    let p = ports.base as u32
                        + ports.domain_gain as u32 * domain as u32
                        + ports.d1 as u32
                        + ports.participant_gain as u32 * i as u32;
                    if p <= u16::MAX as u32 {
                        out.push(Locator::from(SocketAddr::new(ip, p as u16)));
                    }
                }
            }
        }
    }
    Ok(out)
}

impl CycloneConfig {
    pub fn plan(&self, domain: u16, host: &[HostIface]) -> Result<CyclonePlan> {
        let mut plan = CyclonePlan::default();
        let mut tc = DiscoveryTransportConfig::default();

        if let Some(t) = &self.transport {
            if !matches!(t.to_ascii_lowercase().as_str(), "default" | "udp") {
                bail!("General/Transport {t}: rost2 supports UDP over IPv4 only");
            }
        }
        if let Some(t) = &self.use_ipv6 {
            if t.eq_ignore_ascii_case("true") {
                bail!("General/UseIPv6 true: rost2 supports UDP over IPv4 only");
            }
        }

        // Ports
        let mut pm = PortMapping::RTPS_DEFAULT;
        let mut custom_ports = false;
        for (i, v) in self.ports.iter().enumerate() {
            if let Some(v) = v {
                let n: u16 = v.parse().map_err(|_| anyhow!("Discovery/Ports/{}: {v}: invalid port", PORT_NAMES[i]))?;
                let slot = match i {
                    0 => &mut pm.base,
                    1 => &mut pm.domain_gain,
                    2 => &mut pm.participant_gain,
                    3 => &mut pm.d0,
                    4 => &mut pm.d1,
                    5 => &mut pm.d2,
                    _ => &mut pm.d3,
                };
                custom_ports |= *slot != n;
                *slot = n;
            }
        }
        // ExternalDomainId changes the domain used for port numbers.
        let port_domain = match self.external_domain_id.as_deref() {
            None => domain,
            Some(v) if v.eq_ignore_ascii_case("default") => domain,
            Some(v) => {
                plan.notes.push(format!("Discovery/ExternalDomainId {v}: port numbers use domain {v}"));
                v.parse().map_err(|_| anyhow!("Discovery/ExternalDomainId {v}: invalid"))?
            }
        };
        if port_domain != domain {
            // RustDDS computes ports from the participant's domain id;
            // fold the difference into the base.
            let shift = pm.domain_gain as i64 * (port_domain as i64 - domain as i64);
            let base = pm.base as i64 + shift;
            if !(0..=u16::MAX as i64).contains(&base) {
                bail!("Discovery/ExternalDomainId: port numbers out of range");
            }
            pm.base = base as u16;
            custom_ports = true;
        }
        if custom_ports {
            if !pm.fits(domain, 119) {
                bail!("Discovery/Ports: port numbers out of range for domain {domain}");
            }
            plan.ports = Some(pm);
        }

        // Interfaces
        let mut specs = self.interfaces.clone();
        if let Some(depr) = &self.network_interface_address {
            if !specs.is_empty() {
                bail!(
                    "General/Interfaces: do not pass deprecated configuration General/{{NetworkAddressString,MulticastRecvNetworkInterfaceAddresses,AssumeMulticastCapable}}"
                );
            }
            for a in depr.split(',').map(str::trim).filter(|a| !a.is_empty()) {
                let is_addr = a.starts_with(':') || a.as_bytes()[0].is_ascii_digit();
                specs.push(IfaceSpec {
                    name: (!is_addr).then(|| a.to_string()),
                    address: is_addr.then(|| a.to_string()),
                    presence_required: true,
                    ..Default::default()
                });
            }
        }
        let mut selected: Vec<(HostIface, bool)> = Vec::new(); // (iface, multicast capable)
        if !specs.is_empty() {
            let mut auto: Vec<&HostIface> = host.iter().collect();
            auto.sort_by_key(|h| std::cmp::Reverse(quality(h)));
            let mut auto_i = 0;
            for s in &specs {
                let h = if s.autodetermine {
                    if s.name.is_some() || s.address.is_some() {
                        bail!("An autodetermined interface should not have its name or address property specified.");
                    }
                    let h = auto.get(auto_i).copied().ok_or_else(|| anyhow!("No appropriate interface remaining for autoselect."))?;
                    auto_i += 1;
                    Some(h)
                } else {
                    find_iface(s, host)?
                };
                let Some(h) = h else { continue };
                if selected.iter().any(|(x, _)| x.name == h.name) {
                    bail!("{}: the same interface may not be selected twice", h.name);
                }
                let mc = match s.multicast {
                    Some(m) => m,
                    None => h.multicast,
                };
                selected.push((h.clone(), mc));
            }
            if selected.is_empty() {
                bail!("No network interface selected");
            }
            plan.only_networks = Some(selected.iter().map(|(h, _)| IpAddr::V4(h.ip)).collect());
        }
        // A computer without any network: Cyclone is left with the loopback interface.
        if specs.is_empty()
            && host.iter().all(|h| h.loopback)
            && let Some(lo) = host.first()
        {
            plan.only_networks = Some(vec![IpAddr::V4(lo.ip)]);
            selected.push((lo.clone(), false));
        }

        // Multicast
        let mut amc = parse_allow_multicast(self.allow_multicast.as_deref().unwrap_or("default"))?;
        let mut pidx = match self.participant_index.as_deref().map(str::to_ascii_lowercase).as_deref() {
            None | Some("none") => None,
            Some("auto") => Some(None),
            Some(n) => {
                let n: u16 = n.parse().map_err(|_| anyhow!("ParticipantIndex {n}: invalid"))?;
                if n > 120 {
                    bail!("ParticipantIndex {n}: value out of range");
                }
                Some(Some(n))
            }
        };
        let max_auto: u16 = match &self.max_auto_participant_index {
            Some(v) => v.parse().map_err(|_| anyhow!("MaxAutoParticipantIndex {v}: invalid"))?,
            None => 9,
        };
        let considered: Vec<(HostIface, bool)> = if selected.is_empty() {
            // Cyclone would pick one interface; RustDDS uses all of them.
            host.iter().filter(|h| !h.loopback).map(|h| (h.clone(), h.multicast)).collect()
        } else {
            selected.clone()
        };
        if amc != 0 {
            for (h, mc) in &considered {
                if !*mc && !selected.is_empty() {
                    // q_init.c: an interface without multicast disables it
                    // and forces a well-known port.
                    amc = 0;
                    pidx = Some(None);
                } else if amc & AMC_DEFAULT != 0 {
                    amc = if h.wireless { AMC_SPDP } else { AMC_SPDP | AMC_ASM | AMC_SSM };
                }
            }
            if amc & AMC_DEFAULT != 0 {
                amc = AMC_SPDP | AMC_ASM | AMC_SSM;
            }
        }
        tc.multicast = amc & AMC_SPDP != 0;
        // ddsi_init.c decide_participant_index_and_add_localhost_to_peers:
        // without SPDP multicast, participants on this host are reached at our
        // own address. Cyclone 11 drops SPDP that arrives on an interface it
        // does not use, so a `localhost` peer alone does not reach them.
        let add_self = match self.add_localhost.as_deref().map(str::to_ascii_lowercase).as_deref() {
            None | Some("default") => !tc.multicast,
            Some("true") => true,
            Some("false") => false,
            Some(v) => bail!("Peers AddLocalhost {v}: invalid"),
        };
        let self_peers: Vec<Ipv4Addr> = if add_self { considered.iter().map(|(h, _)| h.ip).collect() } else { vec![] };
        tc.multicast_spdp_only = tc.multicast && amc & (AMC_ASM | AMC_SSM) == 0;
        if amc & AMC_SPDP == 0 && amc & (AMC_ASM | AMC_SSM) != 0 {
            plan.notes.push("AllowMulticast without spdp: rost2 does not multicast user data without multicast SPDP".into());
        }
        tc.participant_index = match pidx {
            // Cyclone's default: no well-known port (reached via multicast or
            // the locators we announce only).
            None => ParticipantIndexPolicy::Ephemeral,
            Some(None) => ParticipantIndexPolicy::Auto { max: max_auto },
            Some(Some(n)) => ParticipantIndexPolicy::Fixed(n),
        };

        if let Some(a) = &self.spdp_multicast_address {
            if a.trim() != "239.255.0.1" {
                plan.notes.push(format!("Discovery/SPDPMulticastAddress {a}: rost2 always uses 239.255.0.1"));
            }
        }
        tc.domain_tag = self.tag.clone().unwrap_or_default();

        // Peers
        for p in &self.peers {
            tc.spdp_unicast_peers.extend(peer_locators(p, &pm, port_domain.min(u16::MAX), max_auto)?);
        }
        for ip in self_peers {
            tc.spdp_unicast_peers.extend(peer_locators(&ip.to_string(), &pm, port_domain, max_auto)?);
        }
        if let Some(m) = &self.socket_receive_buffer_min {
            let n = parse_size(m)?;
            if n > 0 {
                plan.recv_buf_min = Some(n);
            }
        }
        plan.transport = tc;
        Ok(plan)
    }
}

/// The configuration fragment rmw_cyclonedds_cpp puts before
/// `CYCLONEDDS_URI` for the ROS discovery options (`check_create_domain`).
pub fn rmw_fragment(range: crate::discovery_env::Range, static_peers: &[String]) -> String {
    use crate::discovery_env::Range;
    let (localhost, add_static, no_mc) = match range {
        Range::Subnet => (false, true, false),
        Range::SystemDefault => (false, false, false),
        Range::Localhost => (true, true, true),
        Range::Off => (false, false, true),
    };
    // rmw tests the flags, not the peer count: SUBNET (the default) always
    // gets ParticipantIndex auto / MaxAutoParticipantIndex 32.
    if !(localhost || add_static || no_mc) {
        return String::new();
    }
    let mut c = String::from("<CycloneDDS><Domain>");
    if no_mc {
        c += "<General><AllowMulticast>false</AllowMulticast></General>";
    }
    if no_mc && !localhost && !add_static {
        c += "<Discovery><ParticipantIndex>none</ParticipantIndex>";
        c += &format!("<Tag>ros_discovery_off_{}</Tag>", std::process::id());
    } else {
        c += "<Discovery><ParticipantIndex>auto</ParticipantIndex>";
        c += "<MaxAutoParticipantIndex>32</MaxAutoParticipantIndex>";
    }
    if (add_static && !static_peers.is_empty()) || localhost {
        c += "<Peers>";
        if localhost {
            c += "<Peer address=\"localhost\"/>";
        }
        if add_static {
            for p in static_peers {
                c += &format!("<Peer address=\"{p}\"/>");
            }
        }
        c += "</Peers>";
    }
    c += "</Discovery></Domain></CycloneDDS>,";
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    fn host() -> Vec<HostIface> {
        let h = |name: &str, ip: [u8; 4], mask: [u8; 4], lo: bool, mc: bool| HostIface {
            name: name.into(),
            ip: Ipv4Addr::from(ip),
            netmask: Ipv4Addr::from(mask),
            loopback: lo,
            multicast: mc,
            wireless: false,
            point_to_point: false,
        };
        vec![
            h("lo", [127, 0, 0, 1], [255, 0, 0, 0], true, false),
            h("eth0", [172, 18, 0, 5], [255, 255, 0, 0], false, true),
            h("eth1", [10, 42, 0, 2], [255, 255, 255, 0], false, true),
        ]
    }

    const ROBOT_OPC: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
            xsi:schemaLocation="https://cdds.io/config https://raw.githubusercontent.com/eclipse-cyclonedds/cyclonedds/master/etc/cyclonedds.xsd">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface address="10.42.0.2" priority="default" multicast="default"/>
      </Interfaces>
      <AllowMulticast>spdp</AllowMulticast>
      <MaxMessageSize>14720B</MaxMessageSize>
    </General>
    <Discovery>
      <Peers>
        <Peer Address="10.42.0.1"/>
      </Peers>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>
    </Discovery>
    <Internal>
      <SocketReceiveBufferSize min="10MB" max="10MB"/>
      <SocketSendBufferSize min="10MB" max="10MB"/>
      <Watermarks>
        <WhcHigh>8MB</WhcHigh>
      </Watermarks>
    </Internal>
    <SharedMemory>
      <Enable>false</Enable>
    </SharedMemory>
  </Domain>
</CycloneDDS>"#;

    fn file(name: &str, text: &str) -> String {
        let p = std::env::temp_dir().join(format!("rost2-cyc-{}-{name}", std::process::id()));
        std::fs::write(&p, text).unwrap();
        p.to_string_lossy().into_owned()
    }

    #[test]
    fn robot_profile() {
        let f = file("opc.xml", ROBOT_OPC);
        let mut c = CycloneConfig::default();
        c.merge_sources(&f, 0).unwrap();
        let p = c.plan(0, &host()).unwrap();
        assert_eq!(p.only_networks, Some(vec![IpAddr::V4(Ipv4Addr::new(10, 42, 0, 2))]));
        assert!(!p.loopback_only());
        assert!(p.transport.multicast && p.transport.multicast_spdp_only);
        assert_eq!(p.transport.participant_index, ParticipantIndexPolicy::Auto { max: 120 });
        // peer without port: indices 0..119
        assert_eq!(p.transport.spdp_unicast_peers.len(), 120);
        assert_eq!(p.transport.spdp_unicast_peers[0], Locator::from("10.42.0.1:7410".parse::<SocketAddr>().unwrap()));
        assert_eq!(p.transport.spdp_unicast_peers[119], Locator::from("10.42.0.1:7648".parse::<SocketAddr>().unwrap()));
        assert_eq!(p.recv_buf_min, Some(10 * 1048576));
        assert!(p.ports.is_none());
        // file:// prefix works too; domain 3 shifts peer ports
        let mut c = CycloneConfig::default();
        c.merge_sources(&format!("file://{f}"), 3).unwrap();
        let p = c.plan(3, &host()).unwrap();
        assert_eq!(p.transport.spdp_unicast_peers[0], Locator::from("10.42.0.1:8160".parse::<SocketAddr>().unwrap()));
    }

    #[test]
    fn inline_and_multiple_sources_override() {
        let f = file("opc2.xml", ROBOT_OPC);
        // later inline source overrides AllowMulticast and adds a peer with port
        let uri = format!("{f}, <Gen><AllowMulticast>false</></Gen><Disc><Peers><Peer address=\"10.42.0.9:7777\"/></></>");
        let mut c = CycloneConfig::default();
        c.merge_sources(&uri, 0).unwrap();
        let p = c.plan(0, &host()).unwrap();
        assert!(!p.transport.multicast);
        // peer 10.42.0.1, our own address on the selected interface (no SPDP multicast), the peer with a port
        assert_eq!(p.transport.spdp_unicast_peers.len(), 120 + 120 + 1);
        assert!(p.transport.spdp_unicast_peers.contains(&Locator::from("10.42.0.9:7777".parse::<SocketAddr>().unwrap())));
        // a file cannot leave out CycloneDDS
        let g = file("bad.xml", "<General/>");
        assert!(CycloneConfig::default().merge_sources(&g, 0).is_err());
        assert!(CycloneConfig::default().merge_sources("/no/such/file.xml", 0).is_err());
    }

    #[test]
    fn domain_id_filter() {
        let uri = r#"<CycloneDDS><Domain id="5"><General><AllowMulticast>false</AllowMulticast></General></Domain><Domain Id="any"><Discovery><ParticipantIndex>7</ParticipantIndex></Discovery></Domain></CycloneDDS>"#;
        let mut c = CycloneConfig::default();
        c.merge_sources(uri, 0).unwrap();
        assert_eq!(c.allow_multicast, None);
        assert_eq!(c.participant_index.as_deref(), Some("7"));
        let mut c = CycloneConfig::default();
        c.merge_sources(uri, 5).unwrap();
        assert_eq!(c.allow_multicast.as_deref(), Some("false"));
        let p = c.plan(5, &host()).unwrap();
        assert_eq!(p.transport.participant_index, ParticipantIndexPolicy::Fixed(7));
    }

    #[test]
    fn deprecated_network_interface_address_and_names() {
        let mut c = CycloneConfig::default();
        c.merge_sources("<General><NetworkInterfaceAddress>eth1</NetworkInterfaceAddress></General>", 0).unwrap();
        let p = c.plan(0, &host()).unwrap();
        assert_eq!(p.only_networks, Some(vec![IpAddr::V4(Ipv4Addr::new(10, 42, 0, 2))]));
        // network address match
        let mut c = CycloneConfig::default();
        c.merge_sources("<General><NetworkInterfaceAddress>10.42.0.0</NetworkInterfaceAddress></General>", 0).unwrap();
        assert_eq!(c.plan(0, &host()).unwrap().only_networks, Some(vec![IpAddr::V4(Ipv4Addr::new(10, 42, 0, 2))]));
        // both new and deprecated: error
        let mut c = CycloneConfig::default();
        c.merge_sources("<General><Interfaces><NetworkInterface name=\"eth0\"/></Interfaces><NetworkInterfaceAddress>eth1</NetworkInterfaceAddress></General>", 0).unwrap();
        assert!(c.plan(0, &host()).is_err());
        // unknown interface: error unless presence_required=false
        let mut c = CycloneConfig::default();
        c.merge_sources("<General><Interfaces><NetworkInterface name=\"wlan9\"/></Interfaces></General>", 0).unwrap();
        assert!(c.plan(0, &host()).is_err());
        let mut c = CycloneConfig::default();
        c.merge_sources("<General><Interfaces><NetworkInterface name=\"wlan9\" presence_required=\"false\"/><NetworkInterface name=\"eth0\"/></Interfaces></General>", 0).unwrap();
        assert_eq!(c.plan(0, &host()).unwrap().only_networks, Some(vec![IpAddr::V4(Ipv4Addr::new(172, 18, 0, 5))]));
    }

    #[test]
    fn loopback_without_multicast_falls_back_to_unicast() {
        // lo has no IFF_MULTICAST: multicast off, ParticipantIndex auto, own address as peer
        let mut c = CycloneConfig::default();
        c.merge_sources("<General><Interfaces><NetworkInterface name=\"lo\"/></Interfaces></General>", 0).unwrap();
        let p = c.plan(0, &host()).unwrap();
        assert!(p.loopback_only());
        assert!(!p.transport.multicast);
        assert_eq!(p.transport.participant_index, ParticipantIndexPolicy::Auto { max: 9 });
        assert_eq!(p.transport.spdp_unicast_peers.len(), 9);
        assert_eq!(p.transport.spdp_unicast_peers[0], Locator::from("127.0.0.1:7410".parse::<SocketAddr>().unwrap()));
        // multicast="true" forces it
        let mut c = CycloneConfig::default();
        c.merge_sources("<General><Interfaces><NetworkInterface name=\"lo\" multicast=\"true\"/></Interfaces></General>", 0).unwrap();
        let p = c.plan(0, &host()).unwrap();
        assert!(p.transport.multicast && !p.transport.multicast_spdp_only);
    }

    #[test]
    fn without_a_network_the_loopback_interface_is_used() {
        let offline = &host()[..1];
        let p = CycloneConfig::default().plan(0, offline).unwrap();
        assert!(p.loopback_only() && !p.transport.multicast);
        assert_eq!(p.transport.spdp_unicast_peers[0], Locator::from("127.0.0.1:7410".parse::<SocketAddr>().unwrap()));
        // with a network, nothing changes
        assert_eq!(CycloneConfig::default().plan(0, &host()).unwrap().only_networks, None);
    }

    #[test]
    fn allow_multicast_values() {
        assert_eq!(parse_allow_multicast("spdp").unwrap(), AMC_SPDP);
        assert_eq!(parse_allow_multicast("spdp,asm").unwrap(), AMC_SPDP | AMC_ASM);
        assert_eq!(parse_allow_multicast("true,-asm").unwrap(), AMC_SPDP | AMC_SSM);
        assert_eq!(parse_allow_multicast("FALSE").unwrap(), 0);
        assert!(parse_allow_multicast("maybe").is_err());
    }

    #[test]
    fn ports_tag_and_rmw_fragment() {
        let mut c = CycloneConfig::default();
        let frag = rmw_fragment(crate::discovery_env::Range::Localhost, &["10.1.2.3".into()]);
        c.merge_sources(&format!("{frag}<Discovery><Ports><Base>7000</Base></Ports><Tag>t${{CYCLONEDDS_DOMAIN_ID}}</Tag></Discovery>"), 2).unwrap();
        let p = c.plan(2, &host()).unwrap();
        assert!(!p.transport.multicast);
        assert_eq!(p.transport.participant_index, ParticipantIndexPolicy::Auto { max: 32 });
        assert_eq!(p.ports.unwrap().base, 7000);
        assert_eq!(p.transport.domain_tag, "t2");
        // localhost + static peer + our own addresses, 32 ports each, ports from the custom base
        let own: Vec<_> = host().into_iter().filter(|h| !h.loopback).collect();
        assert_eq!(p.transport.spdp_unicast_peers.len(), 32 * (2 + own.len()));
        for h in &own {
            assert!(p.transport.spdp_unicast_peers.contains(&Locator::from(SocketAddr::new(h.ip.into(), 7510))));
        }
        let mut off = CycloneConfig::default();
        off.merge_sources(&format!("{frag}<Discovery><Peers AddLocalhost=\"false\"/></Discovery>"), 2).unwrap();
        assert_eq!(off.plan(2, &host()).unwrap().transport.spdp_unicast_peers.len(), 64);
        assert_eq!(p.transport.spdp_unicast_peers[0], Locator::from("127.0.0.1:7510".parse::<SocketAddr>().unwrap()));
        assert_eq!(
            rmw_fragment(crate::discovery_env::Range::Subnet, &[]),
            "<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>32</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>,"
        );
        assert_eq!(rmw_fragment(crate::discovery_env::Range::SystemDefault, &["x".into()]), "");
        // no configuration at all: Cyclone defaults (ParticipantIndex none)
        let p = CycloneConfig::default().plan(0, &host()).unwrap();
        assert_eq!(p.transport.participant_index, ParticipantIndexPolicy::Ephemeral);
        assert!(p.transport.multicast && !p.transport.multicast_spdp_only);
        assert!(p.only_networks.is_none() && p.transport.spdp_unicast_peers.is_empty());
        assert!(rmw_fragment(crate::discovery_env::Range::Off, &[]).contains("<Tag>ros_discovery_off_"));
    }
}
