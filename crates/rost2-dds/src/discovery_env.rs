//! Discovery settings from the environment, mapped onto the DDS participant
//! the way rcl + the selected DDS rmw map them:
//!
//! * `ROS_AUTOMATIC_DISCOVERY_RANGE` / `ROS_STATIC_PEERS` / `ROS_LOCALHOST_ONLY`
//!   (rcl `discovery_options.c`, `init.c`; rmw_fastrtps_shared_cpp
//!   `participant.cpp`; rmw_cyclonedds_cpp `rmw_node.cpp` `check_create_domain`).
//! * `ROS_DISCOVERY_SERVER` / `ROS_SUPER_CLIENT` (Fast DDS only:
//!   `RTPSDomainImpl::clientServerEnvironmentCreationOverride`,
//!   `load_environment_server_info`).

use anyhow::{Result, bail};
use rustdds::discovery::{DiscoveryServerPeer, DiscoveryTransportConfig};
use rustdds::Locator;
use std::net::{IpAddr, SocketAddr, ToSocketAddrs};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Range {
    Off,
    Localhost,
    Subnet,
    SystemDefault,
}

/// rcl's view of the discovery options (after `ROS_LOCALHOST_ONLY`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiscoveryOptions {
    pub range: Range,
    pub static_peers: Vec<String>,
}

pub(crate) fn env(k: &str) -> String {
    std::env::var(k).unwrap_or_default()
}

/// Whether the installed rcl reads the environment variable `name`: its
/// library contains the name. False without an installed rcl.
fn rcl_knows(name: &str) -> bool {
    env("AMENT_PREFIX_PATH")
        .split(':')
        .filter(|p| !p.is_empty())
        .find_map(|p| std::fs::read(std::path::Path::new(p).join("lib/librcl.so")).ok())
        .is_some_and(|lib| lib.windows(name.len()).any(|w| w == name.as_bytes()))
}

impl DiscoveryOptions {
    pub fn from_env() -> DiscoveryOptions {
        // rcl init.c up to Kilted: ROS_LOCALHOST_ONLY=1 forces LOCALHOST and
        // drops static peers. Lyrical removed the variable.
        if env("ROS_LOCALHOST_ONLY") == "1" && rcl_knows("ROS_LOCALHOST_ONLY") {
            return DiscoveryOptions { range: Range::Localhost, static_peers: vec![] };
        }
        let range = match env("ROS_AUTOMATIC_DISCOVERY_RANGE").as_str() {
            "" | "SUBNET" => Range::Subnet,
            "OFF" => Range::Off,
            "LOCALHOST" => Range::Localhost,
            "SYSTEM_DEFAULT" => Range::SystemDefault,
            // rcl: "Invalid value ... assuming localhost only"
            _ => Range::Localhost,
        };
        let static_peers = if range == Range::Off {
            vec![]
        } else {
            env("ROS_STATIC_PEERS").split(';').filter(|s| !s.is_empty()).map(str::to_string).collect()
        };
        DiscoveryOptions { range, static_peers }
    }
}

/// Which DDS rmw the graph uses (`RMW_IMPLEMENTATION`); rost2 always speaks
/// through RustDDS but follows that rmw's discovery mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DdsFlavor {
    FastDds,
    Cyclone,
}

impl DdsFlavor {
    pub fn from_env() -> DdsFlavor {
        if env("RMW_IMPLEMENTATION").trim() == "rmw_cyclonedds_cpp" { DdsFlavor::Cyclone } else { DdsFlavor::FastDds }
    }
}

/// SPDP well-known unicast port (RTPS 9.6.1.1, PB=7400 DG=250 PG=2 d1=10).
pub(crate) fn spdp_unicast_port(domain: u16, participant_id: u16) -> u16 {
    7400 + 250 * domain + 10 + 2 * participant_id
}

fn resolve_v4(host: &str) -> Option<IpAddr> {
    if let Ok(ip) = host.parse::<IpAddr>() {
        return Some(ip);
    }
    (host, 0).to_socket_addrs().ok()?.map(|a| a.ip()).find(IpAddr::is_ipv4)
}

/// `host` or `host:port` (Cyclone `<Peer address>` allows a port; Fast DDS
/// takes a bare address and probes the first `range` participant ports).
pub(crate) fn peer_locators(peer: &str, domain: u16, range: u16) -> Result<Vec<Locator>> {
    let (host, port) = match peer.rsplit_once(':') {
        Some((h, p)) if !h.contains(':') && p.parse::<u16>().is_ok() => (h, Some(p.parse::<u16>().unwrap_or(0))),
        _ => (peer, None),
    };
    let Some(ip) = resolve_v4(host.trim_matches(['[', ']'])) else { bail!("Unable to resolve peer {peer}") };
    Ok(match port {
        Some(p) => vec![Locator::from(SocketAddr::new(ip, p))],
        None => (0..range).map(|pid| Locator::from(SocketAddr::new(ip, spdp_unicast_port(domain, pid)))).collect(),
    })
}

/// Fast DDS default discovery server port.
pub const DEFAULT_SERVER_PORT: u16 = 11811;

/// `ROS_DISCOVERY_SERVER`: `;`-separated, the position is the server id,
/// empty positions are skipped. Each entry is `host[:port]` (UDPv4).
pub fn discovery_servers() -> Result<Vec<DiscoveryServerPeer>> {
    let v = env("ROS_DISCOVERY_SERVER");
    let mut out = Vec::new();
    for (id, entry) in v.split(';').enumerate() {
        let entry = entry.trim();
        if entry.is_empty() {
            continue;
        }
        if id > 255 {
            bail!("ROS_DISCOVERY_SERVER: more than 256 servers");
        }
        let entry = entry.strip_prefix("UDPv4:").unwrap_or(entry);
        let (host, port) = match entry.rsplit_once(':') {
            Some((h, p)) if !h.contains(':') => {
                (h, p.parse::<u16>().map_err(|_| anyhow::anyhow!("ROS_DISCOVERY_SERVER: invalid port in '{entry}'"))?)
            }
            _ => (entry, DEFAULT_SERVER_PORT),
        };
        let host = host.trim_matches(['[', ']']);
        let Some(ip) = resolve_v4(host) else { bail!("ROS_DISCOVERY_SERVER: cannot resolve '{host}'") };
        out.push(DiscoveryServerPeer {
            guid_prefix: DiscoveryServerPeer::default_ros2_prefix(id as u8),
            locators: vec![Locator::from(SocketAddr::new(ip, port))],
        });
    }
    Ok(out)
}

/// Fast DDS `ros_super_client_env`.
pub fn super_client() -> bool {
    matches!(env("ROS_SUPER_CLIENT").as_str(), "TRUE" | "true" | "True" | "1")
}

/// eProsima's RTPS vendor id; a Fast DDS discovery server ignores DATA(p)
/// from any other vendor.
const VENDOR_EPROSIMA: [u8; 2] = [0x01, 0x0f];

/// Everything about the participant's network setup that comes from the
/// environment (ROS discovery options and the DDS vendor configuration).
#[derive(Debug, Clone, Default)]
pub struct NetPlan {
    pub transport: DiscoveryTransportConfig,
    /// Interfaces to announce and multicast on (None = all).
    pub only_networks: Option<Vec<IpAddr>>,
    /// Minimum socket receive buffer size.
    pub recv_buf_min: Option<usize>,
    /// RTPS port mapping when not the default.
    pub ports: Option<rustdds::discovery::PortMapping>,
    /// Vendor settings rost2 does not reproduce (printed with ROST2_DEBUG).
    pub notes: Vec<String>,
    /// RustDDS same-host loopback (SPDP to 127.0.0.1 well-known ports). Fast
    /// DDS finds same-host participants without multicast (shared-memory
    /// locators); Cyclone DDS does not, so it is off for Cyclone.
    pub same_host_loopback: bool,
}

/// The participant's discovery configuration for `domain` from the environment.
pub fn transport_config(domain: u16) -> Result<DiscoveryTransportConfig> {
    Ok(net_plan(domain)?.transport)
}

/// The participant's network plan for `domain` from the environment:
/// `ROS_*` discovery options mapped the way the selected rmw maps them, plus
/// that rmw's vendor configuration (`CYCLONEDDS_URI` for Cyclone DDS, the
/// Fast DDS XML profiles file for Fast DDS).
pub fn net_plan(domain: u16) -> Result<NetPlan> {
    let flavor = DdsFlavor::from_env();
    if flavor == DdsFlavor::Cyclone {
        return cyclone_plan(domain);
    }
    let mut plan = NetPlan { same_host_loopback: true, ..Default::default() };
    // Fast DDS uses multicast for SPDP only: SEDP goes unicast
    // (`avoid_builtin_multicast`) and participants announce no default
    // multicast locator for user data. Announcing one made a Fast DDS writer
    // with two RustDDS readers on one host send to the shared multicast
    // locator, which is lost where multicast does not cross hosts.
    plan.transport.multicast_spdp_only = true;
    let fast = crate::fastdds_xml::FastDdsProfile::from_env()?;
    let cfg = &mut plan.transport;

    let mut servers = discovery_servers()?;
    let mut kind = if super_client() { "SUPER_CLIENT" } else { "CLIENT" };
    if servers.is_empty() {
        if let Some(p) = &fast {
            // ROS_DISCOVERY_SERVER overrides the XML; otherwise the XML's
            // CLIENT/SUPER_CLIENT discovery protocol applies.
            if let Some((k, s)) = p.discovery_client()? {
                kind = k;
                servers = s;
            }
        }
    }
    if !servers.is_empty() {
        // The environment override turns the (SIMPLE) participant into a
        // client whatever the discovery range says.
        cfg.discovery_servers = servers;
        cfg.multicast = false;
        cfg.announced_vendor_id = Some(VENDOR_EPROSIMA);
        cfg.participant_properties = vec![
            ("DS_VERSION".into(), "2.0".into()),
            ("PARTICIPANT_TYPE".into(), kind.into()),
        ];
        if let Some(p) = &fast {
            p.apply_transport(&mut plan, domain)?;
        }
        return Ok(plan);
    }

    let opts = DiscoveryOptions::from_env();
    // Ports probed per static peer without an explicit port: Fast DDS's UDP
    // maxInitialPeersRange (4 by default, 32 for LOCALHOST).
    let probe = match opts.range {
        Range::Subnet => 4,
        _ => 32,
    };
    match opts.range {
        Range::Off => {
            cfg.multicast = false;
            cfg.ignore_remote_participants = true;
        }
        Range::Localhost => {
            cfg.multicast = false;
            for p in &opts.static_peers {
                cfg.spdp_unicast_peers.extend(peer_locators(p, domain, probe)?);
            }
        }
        Range::Subnet => {
            for p in &opts.static_peers {
                cfg.spdp_unicast_peers.extend(peer_locators(p, domain, probe)?);
            }
        }
        // Both rmws leave their DDS defaults alone and ignore static peers.
        Range::SystemDefault => {}
    }
    if let Some(p) = &fast {
        p.apply(&mut plan, domain, opts.range)?;
    }
    Ok(plan)
}

/// rmw_cyclonedds_cpp: the discovery options become a configuration
/// fragment placed before `CYCLONEDDS_URI`, and Cyclone applies the result.
fn cyclone_plan(domain: u16) -> Result<NetPlan> {
    let opts = DiscoveryOptions::from_env();
    let mut cfg = crate::cyclone::CycloneConfig::default();
    let frag = crate::cyclone::rmw_fragment(opts.range, &opts.static_peers);
    cfg.merge_sources(&frag, domain as u32)?;
    cfg.merge_sources(&env("CYCLONEDDS_URI"), domain as u32)?;
    let p = cfg.plan(domain, &crate::cyclone::host_interfaces())?;
    let loopback_only = p.loopback_only();
    let mut transport = p.transport;
    if opts.range == Range::Off {
        // The fragment's per-process Tag already isolates us; also skip
        // remote participants entirely, as before.
        transport.ignore_remote_participants = true;
    }
    Ok(NetPlan {
        transport,
        only_networks: p.only_networks,
        recv_buf_min: p.recv_buf_min,
        ports: p.ports,
        notes: p.notes,
        // A peer on a loopback-only network announces no other address:
        // without this RustDDS never sends to it (and our SEDP is lost).
        same_host_loopback: loopback_only,
    })
}

/// Text that identifies the discovery configuration (environment variables
/// and the contents of the configuration files they name), for the daemon's
/// identity.
pub fn config_fingerprint() -> String {
    let mut tag = String::new();
    for k in DISCOVERY_ENV_VARS {
        if let Ok(v) = std::env::var(k) {
            tag.push_str(&format!("{k}={v};"));
            let files: Vec<&str> = match *k {
                "CYCLONEDDS_URI" => v
                    .split(',')
                    .map(str::trim)
                    .filter(|t| !t.is_empty() && !t.starts_with('<') && !t.contains('>'))
                    .collect(),
                "FASTRTPS_DEFAULT_PROFILES_FILE" | "FASTDDS_DEFAULT_PROFILES_FILE" => vec![v.as_str()],
                _ => vec![],
            };
            for f in files {
                if let Ok(t) = std::fs::read(f.strip_prefix("file://").unwrap_or(f)) {
                    tag.push_str(&format!("{}:{};", f, String::from_utf8_lossy(&t)));
                }
            }
        }
    }
    // Fast DDS also reads a file in the working directory.
    {
        if let Ok(t) = std::fs::read(crate::fastdds_xml::names().1) {
            if let Ok(cwd) = std::env::current_dir() {
                tag.push_str(&format!("{}:{};", cwd.display(), String::from_utf8_lossy(&t)));
            }
        }
    }
    tag
}

/// Environment variables that change what the participant can discover
/// (part of the daemon's identity).
pub const DISCOVERY_ENV_VARS: &[&str] = &[
    "ROS_LOCALHOST_ONLY",
    "ROS_AUTOMATIC_DISCOVERY_RANGE",
    "ROS_STATIC_PEERS",
    "RMW_IMPLEMENTATION",
    "ROS_DISCOVERY_SERVER",
    "ROS_SUPER_CLIENT",
    "ROS_SECURITY_ENABLE",
    "ROS_SECURITY_STRATEGY",
    "ROS_SECURITY_KEYSTORE",
    "ROS_SECURITY_ENCLAVE_OVERRIDE",
    "CYCLONEDDS_URI",
    "FASTRTPS_DEFAULT_PROFILES_FILE",
    "FASTDDS_DEFAULT_PROFILES_FILE",
    "FASTDDS_BUILTIN_TRANSPORTS",
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn peers() {
        let l = peer_locators("127.0.0.1", 30, 4).unwrap();
        assert_eq!(l.len(), 4);
        assert_eq!(l[0], Locator::from(SocketAddr::new("127.0.0.1".parse().unwrap(), 7400 + 7500 + 10)));
        assert_eq!(peer_locators("10.0.0.2:7412", 0, 4).unwrap(), vec![Locator::from("10.0.0.2:7412".parse::<SocketAddr>().unwrap())]);
        assert!(peer_locators("no.such.host.invalid", 0, 4).is_err());
    }

    #[test]
    fn server_prefix() {
        let p = DiscoveryServerPeer::default_ros2_prefix(2);
        assert_eq!(p, rustdds::GuidPrefix::new(&[0x44, 0x53, 0x02, 0x5f, 0x45, 0x50, 0x52, 0x4f, 0x53, 0x49, 0x4d, 0x41]));
    }
}
