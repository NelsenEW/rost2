//! Shared command context: backend selection, graph access (daemon first on
//! DDS), registry, session.

use crate::backend::Rmw;
use anyhow::Result;
use rost2_core::idl::Registry;
use rost2_dds::{Graph, Session, daemon, session::domain_from_env, timing};
use std::cell::OnceCell;
use std::io::Write;

#[derive(Debug, Clone, Default)]
pub struct GraphOpts {
    pub no_daemon: bool,
    pub spin_time: Option<f64>,
}

pub struct Ctx {
    pub domain: u16,
    pub rmw: Rmw,
    registry: OnceCell<Registry>,
    session: OnceCell<Session>,
    #[cfg(feature = "zenoh")]
    zenoh: OnceCell<rost2_zenoh::ZSession>,
}

impl Ctx {
    pub fn new() -> Ctx {
        Ctx {
            domain: domain_from_env(),
            rmw: Rmw::from_env(),
            registry: OnceCell::new(),
            session: OnceCell::new(),
            #[cfg(feature = "zenoh")]
            zenoh: OnceCell::new(),
        }
    }

    pub fn registry(&self) -> &Registry {
        self.registry.get_or_init(Registry::default)
    }

    /// The DDS participant. Callers only reach this on a DDS RMW; under
    /// rmw_zenoh_cpp every native verb goes through `zenoh()` instead.
    pub fn session(&self) -> Result<&Session> {
        if let Some(s) = self.session.get() {
            return Ok(s);
        }
        #[cfg(feature = "zenoh")]
        if self.rmw == Rmw::Zenoh {
            anyhow::bail!("internal error: DDS session requested while RMW_IMPLEMENTATION=rmw_zenoh_cpp");
        }
        check_discovery_configuration();
        let s = Session::new(self.domain)?;
        crate::quit::install();
        Ok(self.session.get_or_init(|| s))
    }

    /// The Zenoh session (rmw_zenoh_cpp backend).
    #[cfg(feature = "zenoh")]
    pub fn zenoh(&self) -> Result<&rost2_zenoh::ZSession> {
        if let Some(s) = self.zenoh.get() {
            return Ok(s);
        }
        check_discovery_configuration();
        let s = rost2_zenoh::ZSession::open(self.domain)?;
        Ok(self.zenoh.get_or_init(|| s))
    }

    /// Graph snapshot: ask the warm daemon; otherwise spawn it for next time
    /// and discover directly. On Zenoh the router answers a liveliness query
    /// directly, so there is no daemon.
    pub fn graph(&self, opts: &GraphOpts) -> Result<Graph> {
        check_discovery_configuration();
        self.graph_inner(opts).map(|g| with_cli_node(g, self.domain))
    }

    fn graph_inner(&self, opts: &GraphOpts) -> Result<Graph> {
        #[cfg(feature = "zenoh")]
        if self.rmw == Rmw::Zenoh {
            return self.zenoh()?.graph();
        }
        if !opts.no_daemon {
            if let Some(g) = daemon::query_graph(self.domain) {
                return Ok(g);
            }
            // Cold start: launch the daemon and use it once it has settled,
            // so this and every later invocation share one warm graph.
            if daemon::spawn(self.domain).is_ok() {
                let start = std::time::Instant::now();
                // A daemon on a secured graph may settle for longer (PKI-DH).
                let secure = matches!(rost2_dds::security::decide(), Ok(rost2_dds::security::Decision::Secure(_)));
                let wait = if secure { timing::SECURE_SETTLE_MAX + timing::DAEMON_SPAWN_WAIT - timing::SETTLE_MAX_DEFAULT } else { timing::DAEMON_SPAWN_WAIT };
                while start.elapsed() < wait {
                    std::thread::sleep(timing::DAEMON_SPAWN_POLL);
                    if let Some(g) = daemon::query_graph(self.domain) {
                        return Ok(g);
                    }
                }
            }
        }
        // An explicit --spin-time spins that long, like ros2cli's DirectNode
        // (participants reachable only through a peer's periodic unicast
        // SPDP show up late; settling early would miss them). Without it,
        // rost2 stops as soon as the graph is complete.
        if let Some(t) = opts.spin_time {
            let t = timing::seconds(t);
            return Ok(self.session()?.settle(t, timing::SETTLE_QUIET, t));
        }
        Ok(self.session()?.settle_default(timing::SETTLE_MAX_DEFAULT))
    }

    /// Fresh graph from this process's own participant (for long-running
    /// verbs that already hold a session).
    pub fn live_graph(&self) -> Result<Graph> {
        #[cfg(feature = "zenoh")]
        if self.rmw == Rmw::Zenoh {
            return self.zenoh()?.graph();
        }
        Ok(self.session()?.graph())
    }
}

/// ros2cli `helpers.check_discovery_configuration`: warn (once, on stderr)
/// when `ROS_AUTOMATIC_DISCOVERY_RANGE=OFF` leaves no way to discover anything.
fn check_discovery_configuration() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        let range = std::env::var("ROS_AUTOMATIC_DISCOVERY_RANGE").unwrap_or_default();
        let peers = std::env::var("ROS_STATIC_PEERS").unwrap_or_default();
        if range == "OFF" && peers.trim().is_empty() {
            eprintln!(
                "Warning: ROS_AUTOMATIC_DISCOVERY_RANGE=OFF with no ROS_STATIC_PEERS configured.\n\
                 No discovery mechanism is available. Results will be empty.\n\
                 Either:\n  - Set ROS_STATIC_PEERS to specify peers explicitly, or\n\
                 \x20 - Change ROS_AUTOMATIC_DISCOVERY_RANGE to LOCALHOST or SUBNET"
            );
        }
    });
}

/// The Python ros2 always sees its own node (`_ros2cli_daemon_<domain>_<uuid>`,
/// or the direct node) in the graph it queries: two publishers, `/rosout`
/// and `/parameter_events`. When that node is not visible to rost2 (no
/// Python daemon around, or discovery restricted so that nothing else is
/// visible, e.g. `ROS_AUTOMATIC_DISCOVERY_RANGE=OFF`), stand in for it.
fn with_cli_node(mut g: Graph, domain: u16) -> Graph {
    use rost2_dds::graph::{Endpoint, Kind, NodeInfo};
    use rost2_dds::qos::{Dur, Qos};
    if g.nodes.iter().any(|n| n.name.starts_with(CLI_DAEMON_NODE_PREFIX)) {
        return g;
    }
    let mut gid = [0u8; 16];
    gid[..12].copy_from_slice(&random_bytes::<12>());
    let mut node = NodeInfo {
        namespace: "/".into(),
        name: format!("{CLI_DAEMON_NODE_PREFIX}{domain}_{}", random_bytes::<16>().iter().map(|b| format!("{b:02x}")).collect::<String>()),
        participant: gid,
        enclave: "/".into(),
        readers: vec![],
        writers: vec![],
    };
    // rcl rosout (KEEP_LAST 1000, RELIABLE, TRANSIENT_LOCAL, lifespan 10 s) and
    // rclpy parameter events (KEEP_LAST 1000, RELIABLE, VOLATILE).
    let rosout = Qos { depth: 1000, durability: Dur::TransientLocal, lifespan: Some(10_000_000_000), ..Qos::default() };
    let events = Qos { depth: 1000, ..Qos::default() };
    for (i, (topic, ty, qos)) in [("rt/rosout", "rcl_interfaces::msg::dds_::Log_", rosout), ("rt/parameter_events", "rcl_interfaces::msg::dds_::ParameterEvent_", events)]
        .into_iter()
        .enumerate()
    {
        let mut egid = gid;
        egid[15] = 0x03;
        egid[14] = i as u8 + 1;
        node.writers.push(egid);
        g.endpoints.push(Endpoint { gid: egid, kind: Kind::Writer, dds_topic: topic.into(), dds_type: ty.into(), qos, type_hash: None });
    }
    g.nodes.push(node);
    g
}

const CLI_DAEMON_NODE_PREFIX: &str = "_ros2cli_daemon_";

/// Line-buffered stdout writer that ignores broken pipes (`| head`).
pub fn out() -> std::io::StdoutLock<'static> {
    std::io::stdout().lock()
}

pub fn println(s: &str) {
    let mut o = out();
    if writeln!(o, "{s}").and_then(|_| o.flush()).is_err() {
        crate::quit::exit(0);
    }
}

/// Read all of standard input (ros2cli `--stdin`).
pub fn read_stdin() -> Result<String> {
    use std::io::Read;
    let mut s = String::new();
    std::io::stdin().read_to_string(&mut s)?;
    Ok(s)
}

/// Random bytes from the OS (goal ids need uniqueness, not secrecy).
pub fn random_bytes<const N: usize>() -> [u8; N] {
    use std::io::Read;
    let mut b = [0u8; N];
    if std::fs::File::open("/dev/urandom").and_then(|mut f| f.read_exact(&mut b)).is_err() {
        let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default().as_nanos();
        let mix = t ^ ((std::process::id() as u128) << 64);
        for (i, x) in b.iter_mut().enumerate() {
            *x = (mix >> ((i * 8) % 128)) as u8;
        }
    }
    b
}

pub fn print(s: &str) {
    let mut o = out();
    if write!(o, "{s}").and_then(|_| o.flush()).is_err() {
        crate::quit::exit(0);
    }
}
