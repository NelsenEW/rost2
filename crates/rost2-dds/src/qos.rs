//! ROS QoS profiles: presets, ros2cli-style overrides, rustdds conversion and
//! the "compatible with running endpoints" choice used by echo/pub.

use crate::graph::Kind;
use rustdds::policy::{Deadline, Durability, History, Lifespan, Liveliness, Reliability};
use rustdds::{QosPolicies, QosPolicyBuilder};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Rel {
    SystemDefault,
    Reliable,
    BestEffort,
    Unknown,
    BestAvailable,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Dur {
    SystemDefault,
    TransientLocal,
    Volatile,
    Unknown,
    BestAvailable,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Hist {
    SystemDefault,
    KeepLast,
    KeepAll,
    Unknown,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Live {
    SystemDefault,
    Automatic,
    ManualByTopic,
    Unknown,
    BestAvailable,
}

/// Duration in nanoseconds; `None` = infinite.
pub type Nanos = Option<i64>;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Qos {
    pub reliability: Rel,
    pub durability: Dur,
    pub history: Hist,
    pub depth: u32,
    pub deadline: Nanos,
    pub lifespan: Nanos,
    pub liveliness: Live,
    pub lease: Nanos,
}

impl Default for Qos {
    /// rclpy `QoSProfile(depth=10)` / rmw_qos_profile_default.
    fn default() -> Self {
        Qos {
            reliability: Rel::Reliable,
            durability: Dur::Volatile,
            history: Hist::KeepLast,
            depth: 10,
            deadline: None,
            lifespan: None,
            liveliness: Live::SystemDefault,
            lease: None,
        }
    }
}

impl Qos {
    pub fn preset(name: &str) -> Option<Qos> {
        let d = Qos::default();
        Some(match name {
            "default" => d,
            "sensor_data" => Qos { reliability: Rel::BestEffort, depth: 5, ..d },
            "system_default" => Qos {
                reliability: Rel::SystemDefault,
                durability: Dur::SystemDefault,
                history: Hist::SystemDefault,
                depth: 0,
                ..d
            },
            "services_default" => d,
            "parameters" | "parameter_events" => Qos { depth: 1000, ..d },
            "action_status_default" => Qos { durability: Dur::TransientLocal, depth: 1, ..d },
            "rosout_default" => Qos { durability: Dur::TransientLocal, depth: 1000, lifespan: Some(10_000_000_000), ..d },
            "best_available" => Qos { reliability: Rel::BestAvailable, durability: Dur::BestAvailable, liveliness: Live::BestAvailable, ..d },
            "unknown" => Qos {
                reliability: Rel::Unknown,
                durability: Dur::Unknown,
                history: Hist::Unknown,
                liveliness: Live::Unknown,
                ..d
            },
            _ => return None,
        })
    }

    /// Convert to rustdds policies (system defaults map to DDS defaults).
    pub fn to_dds(&self) -> QosPolicies {
        let mut b = QosPolicyBuilder::new();
        b = match self.reliability {
            Rel::BestEffort => b.reliability(Reliability::BestEffort),
            _ => b.reliability(Reliability::Reliable {
                max_blocking_time: rustdds::Duration::from_std(crate::timing::RELIABLE_MAX_BLOCKING),
            }),
        };
        b = match self.durability {
            Dur::TransientLocal => b.durability(Durability::TransientLocal),
            _ => b.durability(Durability::Volatile),
        };
        b = match self.history {
            Hist::KeepAll => b.history(History::KeepAll),
            _ => b.history(History::KeepLast { depth: self.depth.max(1) as i32 }),
        };
        if let Some(ns) = self.deadline {
            b = b.deadline(Deadline(rustdds::Duration::from_nanos(ns)));
        }
        if let Some(ns) = self.lifespan {
            b = b.lifespan(Lifespan { duration: rustdds::Duration::from_nanos(ns) });
        }
        b = match self.liveliness {
            Live::ManualByTopic => b.liveliness(Liveliness::ManualByTopic {
                lease_duration: self.lease.map(rustdds::Duration::from_nanos).unwrap_or(rustdds::Duration::INFINITE),
            }),
            _ => b.liveliness(Liveliness::Automatic {
                lease_duration: self.lease.map(rustdds::Duration::from_nanos).unwrap_or(rustdds::Duration::INFINITE),
            }),
        };
        b.build()
    }

    /// QoS of a remote endpoint from its discovery data.
    pub fn from_dds(q: &QosPolicies, kind: Kind) -> Qos {
        let dur_ns = |d: rustdds::Duration| -> Nanos { if d == rustdds::Duration::INFINITE { None } else { Some(d.to_nanoseconds()) } };
        let (liveliness, lease) = match q.liveliness() {
            Some(Liveliness::Automatic { lease_duration }) => (Live::Automatic, dur_ns(lease_duration)),
            Some(Liveliness::ManualByTopic { lease_duration }) => (Live::ManualByTopic, dur_ns(lease_duration)),
            Some(Liveliness::ManualByParticipant { lease_duration }) => (Live::Automatic, dur_ns(lease_duration)),
            None => (Live::Automatic, None),
        };
        // HISTORY is not part of the DDS builtin-topic data (DDS 1.4 §2.2.5,
        // Publication/SubscriptionBuiltinTopicData): Fast DDS omits it and
        // rmw_fastrtps reports UNKNOWN, while Cyclone DDS sends PID_HISTORY in
        // SEDP and rmw_cyclonedds_cpp reports e.g. "KEEP_LAST (7)".
        let (history, depth) = match q.history() {
            Some(History::KeepLast { depth }) => (Hist::KeepLast, depth.max(0) as u32),
            Some(History::KeepAll) => (Hist::KeepAll, 0),
            None => (Hist::Unknown, 0),
        };
        Qos {
            reliability: match q.reliability() {
                Some(Reliability::BestEffort) => Rel::BestEffort,
                Some(Reliability::Reliable { .. }) => Rel::Reliable,
                // Not sent means the default, which is not the same for both sides (DDS 1.4,
                // 2.2.3): Fast DDS 3 leaves out a best effort reader's, as does Cyclone DDS 0.10.
                None if kind == Kind::Reader => Rel::BestEffort,
                None => Rel::Reliable,
            },
            durability: match q.durability() {
                Some(Durability::TransientLocal) | Some(Durability::Transient) | Some(Durability::Persistent) => Dur::TransientLocal,
                _ => Dur::Volatile,
            },
            history,
            depth,
            deadline: q.deadline().and_then(|d| dur_ns(d.0)),
            lifespan: q.lifespan().and_then(|l| dur_ns(l.duration)),
            liveliness,
            lease,
        }
    }
}

pub fn rel_name(r: Rel) -> &'static str {
    match r {
        Rel::SystemDefault => "SYSTEM_DEFAULT",
        Rel::Reliable => "RELIABLE",
        Rel::BestEffort => "BEST_EFFORT",
        Rel::Unknown => "UNKNOWN",
        Rel::BestAvailable => "BEST_AVAILABLE",
    }
}

pub fn dur_name(d: Dur) -> &'static str {
    match d {
        Dur::SystemDefault => "SYSTEM_DEFAULT",
        Dur::TransientLocal => "TRANSIENT_LOCAL",
        Dur::Volatile => "VOLATILE",
        Dur::Unknown => "UNKNOWN",
        Dur::BestAvailable => "BEST_AVAILABLE",
    }
}

pub fn hist_name(h: Hist) -> &'static str {
    match h {
        Hist::SystemDefault => "SYSTEM_DEFAULT",
        Hist::KeepLast => "KEEP_LAST",
        Hist::KeepAll => "KEEP_ALL",
        Hist::Unknown => "UNKNOWN",
    }
}

pub fn live_name(l: Live) -> &'static str {
    match l {
        Live::SystemDefault => "SYSTEM_DEFAULT",
        Live::Automatic => "AUTOMATIC",
        Live::ManualByTopic => "MANUAL_BY_TOPIC",
        Live::Unknown => "UNKNOWN",
        Live::BestAvailable => "BEST_AVAILABLE",
    }
}

pub fn nanos_str(n: Nanos) -> String {
    match n {
        None => "Infinite".into(),
        Some(ns) => format!("{ns} nanoseconds"),
    }
}

/// ros2cli `--qos-*` command line overrides.
#[derive(Debug, Clone, Default)]
pub struct QosArgs {
    pub profile: Option<String>,
    pub depth: Option<u32>,
    pub history: Option<String>,
    pub reliability: Option<String>,
    pub durability: Option<String>,
    pub liveliness: Option<String>,
    pub lease_secs: Option<f64>,
}

fn parse_rel(s: &str) -> Option<Rel> {
    Some(match s {
        "system_default" => Rel::SystemDefault,
        "reliable" => Rel::Reliable,
        "best_effort" => Rel::BestEffort,
        "unknown" => Rel::Unknown,
        "best_available" => Rel::BestAvailable,
        _ => return None,
    })
}

fn parse_dur(s: &str) -> Option<Dur> {
    Some(match s {
        "system_default" => Dur::SystemDefault,
        "transient_local" => Dur::TransientLocal,
        "volatile" => Dur::Volatile,
        "unknown" => Dur::Unknown,
        "best_available" => Dur::BestAvailable,
        _ => return None,
    })
}

fn parse_live(s: &str) -> Option<Live> {
    Some(match s {
        "system_default" => Live::SystemDefault,
        "automatic" => Live::Automatic,
        "manual_by_topic" => Live::ManualByTopic,
        "unknown" => Live::Unknown,
        "best_available" => Live::BestAvailable,
        _ => return None,
    })
}

/// `ros2cli.qos.qos_profile_from_short_keys`: the profile plus the overrides
/// given on the command line; the graph is not consulted.
pub fn qos_from_args(args: &QosArgs, default_profile: &str) -> Qos {
    let mut q = Qos::preset(args.profile.as_deref().unwrap_or(default_profile)).unwrap_or_default();
    if let Some(h) = &args.history {
        q.history = match h.as_str() {
            "keep_all" => Hist::KeepAll,
            "system_default" => Hist::SystemDefault,
            "unknown" => Hist::Unknown,
            _ => Hist::KeepLast,
        };
    }
    if let Some(d) = args.durability.as_deref().and_then(parse_dur) {
        q.durability = d;
    }
    if let Some(r) = args.reliability.as_deref().and_then(parse_rel) {
        q.reliability = r;
    }
    if let Some(l) = args.liveliness.as_deref().and_then(parse_live) {
        q.liveliness = l;
    }
    // `if liveliness_lease_duration_s and ... >= 0`: 0 keeps the profile's
    if let Some(s) = args.lease_secs.filter(|s| *s > 0.0) {
        q.lease = Some((s * 1e9) as i64);
    }
    match args.depth.filter(|d| *d > 0) {
        Some(d) => q.depth = d,
        None if q.durability == Dur::TransientLocal && q.depth == 0 => q.depth = 1,
        None => {}
    }
    q
}

/// `ros2cli.qos.choose_qos`: any explicit policy option means profile plus
/// overrides; otherwise reliability and durability follow the discovered
/// publishers. The second value holds the notices ros2cli prints when the
/// publishers disagree.
pub fn choose_qos(args: &QosArgs, default_profile: &str, peers: &[Qos]) -> (Qos, Vec<&'static str>) {
    let mut q = qos_from_args(args, default_profile);
    let explicit = args.reliability.is_some()
        || args.durability.is_some()
        || args.depth.is_some()
        || args.history.is_some()
        || args.liveliness.is_some()
        || args.lease_secs.is_some();
    if explicit || peers.is_empty() {
        return (q, vec![]);
    }
    let mut notices = vec![];
    let reliable = peers.iter().filter(|p| p.reliability == Rel::Reliable).count();
    q.reliability = if reliable == peers.len() {
        Rel::Reliable
    } else {
        if reliable > 0 {
            notices.push(
                "Some, but not all, publishers are offering QoSReliabilityPolicy.RELIABLE. Falling back to \
                 QoSReliabilityPolicy.BEST_EFFORT as it will connect to all publishers",
            );
        }
        Rel::BestEffort
    };
    let transient = peers.iter().filter(|p| p.durability == Dur::TransientLocal).count();
    q.durability = if transient == peers.len() {
        Dur::TransientLocal
    } else {
        if transient > 0 {
            notices.push(
                "Some, but not all, publishers are offering QoSDurabilityPolicy.TRANSIENT_LOCAL. Falling back to \
                 QoSDurabilityPolicy.VOLATILE as it will connect to all publishers",
            );
        }
        Dur::Volatile
    };
    (q, notices)
}

#[cfg(test)]
mod choose_tests {
    use super::*;

    #[test]
    fn explicit_policy_ignores_publishers() {
        let reliable = Qos::default();
        let latched = Qos { durability: Dur::TransientLocal, ..reliable };
        let (q, n) = choose_qos(&QosArgs::default(), "sensor_data", &[latched]);
        assert_eq!((q.reliability, q.durability, n.len()), (Rel::Reliable, Dur::TransientLocal, 0));
        let args = QosArgs { depth: Some(3), ..Default::default() };
        let (q, _) = choose_qos(&args, "sensor_data", &[latched]);
        assert_eq!((q.reliability, q.durability, q.depth), (Rel::BestEffort, Dur::Volatile, 3));
        let best = Qos { reliability: Rel::BestEffort, ..reliable };
        let (q, n) = choose_qos(&QosArgs::default(), "sensor_data", &[latched, best]);
        assert_eq!((q.reliability, q.durability, n.len()), (Rel::BestEffort, Dur::Volatile, 2));
    }

    #[test]
    fn reliability_that_was_not_sent() {
        let sent = rustdds::QosPolicyBuilder::new().build();
        assert_eq!(Qos::from_dds(&sent, Kind::Reader).reliability, Rel::BestEffort);
        assert_eq!(Qos::from_dds(&sent, Kind::Writer).reliability, Rel::Reliable);
    }

    #[test]
    fn transient_local_needs_a_depth() {
        let args = QosArgs { profile: Some("system_default".into()), durability: Some("transient_local".into()), ..Default::default() };
        assert_eq!(qos_from_args(&args, "default").depth, 1);
    }
}
