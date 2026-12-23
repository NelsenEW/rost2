//! The compact QoS string inside rmw_zenoh liveliness tokens.
//!
//! Adapted from ros2-client 0.12.1 `zenoh_backend/qos_encoding.rs`
//! (Apache-2.0); format from rmw_zenoh_cpp `liveliness_utils.cpp`
//! (`qos_to_keyexpr` / `keyexpr_to_qos`):
//!
//! ```text
//! <rel>:<dur>:<hist>,<depth>:<deadline s>,<ns>:<lifespan s>,<ns>:<liveliness>,<lease s>,<ns>
//! ```
//!
//! Every field but the depth is left empty when it equals the default
//! profile (`rmw_qos_profile_default`). Policy codes are the numeric values
//! of the `rmw_qos_*_policy_e` enums.

use rost2_dds::qos::{Dur, Hist, Live, Nanos, Qos, Rel};

/// `rmw_qos_reliability_policy_e`.
mod rel {
    pub const SYSTEM_DEFAULT: &str = "0";
    pub const RELIABLE: &str = "1";
    pub const BEST_EFFORT: &str = "2";
    pub const UNKNOWN: &str = "3";
    pub const BEST_AVAILABLE: &str = "4";
}
/// `rmw_qos_durability_policy_e`.
mod dur {
    pub const SYSTEM_DEFAULT: &str = "0";
    pub const TRANSIENT_LOCAL: &str = "1";
    pub const VOLATILE: &str = "2";
    pub const UNKNOWN: &str = "3";
    pub const BEST_AVAILABLE: &str = "4";
}
/// `rmw_qos_history_policy_e`.
mod hist {
    pub const SYSTEM_DEFAULT: &str = "0";
    pub const KEEP_LAST: &str = "1";
    pub const KEEP_ALL: &str = "2";
    pub const UNKNOWN: &str = "3";
}
/// `rmw_qos_liveliness_policy_e` (2 = deprecated MANUAL_BY_NODE).
mod live {
    pub const SYSTEM_DEFAULT: &str = "0";
    pub const AUTOMATIC: &str = "1";
    pub const MANUAL_BY_TOPIC: &str = "3";
    pub const UNKNOWN: &str = "4";
    pub const BEST_AVAILABLE: &str = "5";
}

const NANOS_PER_SEC: i64 = 1_000_000_000;

/// Groups of the QoS string, split on `:`.
const GROUPS: usize = 6;

/// rmw_zenoh_cpp's default history depth (`QoS::QoS()` `default_qos_` in
/// `detail/qos.cpp`), which replaces `RMW_QOS_POLICY_DEPTH_SYSTEM_DEFAULT`
/// (0); an rclpy `system_default` subscription shows `KEEP_LAST (42)` on Jazzy.
pub const DEFAULT_DEPTH: u32 = 42;

/// Resolve SYSTEM_DEFAULT policies the way rmw_zenoh_cpp does before it
/// writes an entity's liveliness token (`QoS::best_available_qos`,
/// `detail/qos.cpp`): reliable, volatile, keep-last of [`DEFAULT_DEPTH`],
/// automatic liveliness. BEST_AVAILABLE stays as requested (rmw_zenoh
/// advertises it unresolved). Without this an rclpy default profile
/// (liveliness SYSTEM_DEFAULT) would show as `Liveliness: SYSTEM_DEFAULT`
/// instead of `AUTOMATIC` in `ros2 topic info -v`.
pub fn resolve_system_defaults(q: &Qos) -> Qos {
    let mut r = *q;
    if r.reliability == Rel::SystemDefault {
        r.reliability = Rel::Reliable;
    }
    if r.durability == Dur::SystemDefault {
        r.durability = Dur::Volatile;
    }
    if r.history == Hist::SystemDefault {
        r.history = Hist::KeepLast;
    }
    if r.history == Hist::KeepLast && r.depth == 0 {
        r.depth = DEFAULT_DEPTH;
    }
    if r.liveliness == Live::SystemDefault {
        r.liveliness = Live::Automatic;
    }
    r
}

/// The QoS string for one of our own tokens: [`encode`] of the profile as
/// rmw_zenoh_cpp resolves it ([`resolve_system_defaults`]).
pub fn token_qos(q: &Qos) -> String {
    encode(&resolve_system_defaults(q))
}

fn parse_duration(s: &str, ns: &str) -> Nanos {
    if s.is_empty() && ns.is_empty() {
        return None;
    }
    let s: i64 = s.parse().unwrap_or(0);
    let ns: i64 = ns.parse().unwrap_or(0);
    Some(s.saturating_mul(NANOS_PER_SEC).saturating_add(ns))
}

fn fmt_duration(d: Nanos) -> String {
    match d {
        None => ",".into(),
        Some(n) => format!("{},{}", n / NANOS_PER_SEC, n % NANOS_PER_SEC),
    }
}

/// Decode a token's QoS string (unparseable fields fall back to defaults).
pub fn decode(s: &str) -> Qos {
    let d = Qos::default();
    let g: Vec<&str> = s.split(':').collect();
    if g.len() != GROUPS {
        return d;
    }
    let reliability = match g[0] {
        rel::SYSTEM_DEFAULT => Rel::SystemDefault,
        rel::BEST_EFFORT => Rel::BestEffort,
        rel::UNKNOWN => Rel::Unknown,
        rel::BEST_AVAILABLE => Rel::BestAvailable,
        rel::RELIABLE | _ => d.reliability,
    };
    let durability = match g[1] {
        dur::SYSTEM_DEFAULT => Dur::SystemDefault,
        dur::TRANSIENT_LOCAL => Dur::TransientLocal,
        dur::UNKNOWN => Dur::Unknown,
        dur::BEST_AVAILABLE => Dur::BestAvailable,
        dur::VOLATILE | _ => d.durability,
    };
    let (h, depth) = g[2].split_once(',').unwrap_or((g[2], ""));
    let history = match h {
        hist::SYSTEM_DEFAULT => Hist::SystemDefault,
        hist::KEEP_ALL => Hist::KeepAll,
        hist::UNKNOWN => Hist::Unknown,
        hist::KEEP_LAST | _ => Hist::KeepLast,
    };
    let pair = |x: &str| -> Nanos {
        let (a, b) = x.split_once(',').unwrap_or((x, ""));
        parse_duration(a, b)
    };
    let mut l = g[5].splitn(3, ',');
    let (lv, ls, lns) = (l.next().unwrap_or(""), l.next().unwrap_or(""), l.next().unwrap_or(""));
    let liveliness = match lv {
        live::SYSTEM_DEFAULT => Live::SystemDefault,
        live::MANUAL_BY_TOPIC => Live::ManualByTopic,
        live::UNKNOWN => Live::Unknown,
        live::BEST_AVAILABLE => Live::BestAvailable,
        live::AUTOMATIC | _ => Live::Automatic,
    };
    Qos {
        reliability,
        durability,
        history,
        depth: depth.parse().unwrap_or(0),
        deadline: pair(g[3]),
        lifespan: pair(g[4]),
        liveliness,
        lease: parse_duration(ls, lns),
    }
}

/// Encode a QoS profile the way rmw_zenoh does for its own tokens.
pub fn encode(q: &Qos) -> String {
    let r = match q.reliability {
        Rel::BestEffort => rel::BEST_EFFORT,
        Rel::Reliable => "",
        Rel::SystemDefault => rel::SYSTEM_DEFAULT,
        Rel::Unknown => rel::UNKNOWN,
        Rel::BestAvailable => rel::BEST_AVAILABLE,
    };
    let du = match q.durability {
        Dur::TransientLocal => dur::TRANSIENT_LOCAL,
        Dur::Volatile => "",
        Dur::SystemDefault => dur::SYSTEM_DEFAULT,
        Dur::Unknown => dur::UNKNOWN,
        Dur::BestAvailable => dur::BEST_AVAILABLE,
    };
    let h = match q.history {
        Hist::KeepAll => hist::KEEP_ALL,
        Hist::KeepLast => "",
        Hist::SystemDefault => hist::SYSTEM_DEFAULT,
        Hist::Unknown => hist::UNKNOWN,
    };
    let lv = match q.liveliness {
        Live::ManualByTopic => live::MANUAL_BY_TOPIC,
        Live::Automatic => "",
        Live::SystemDefault => live::SYSTEM_DEFAULT,
        Live::Unknown => live::UNKNOWN,
        Live::BestAvailable => live::BEST_AVAILABLE,
    };
    format!("{r}:{du}:{h},{}:{}:{}:{lv},{}", q.depth, fmt_duration(q.deadline), fmt_duration(q.lifespan), fmt_duration(q.lease))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_profile() {
        let q = decode("::,10:,:,:,,");
        assert_eq!(q, Qos { liveliness: Live::Automatic, ..Qos::default() });
        assert_eq!(encode(&q), "::,10:,:,:,,");
    }

    #[test]
    fn non_default() {
        let s = "2:1:,1:,:,:,,";
        let q = decode(s);
        assert_eq!((q.reliability, q.durability, q.depth), (Rel::BestEffort, Dur::TransientLocal, 1));
        assert_eq!(encode(&q), s);
        let q = decode(":::,:1,500:3,2,0");
        assert_eq!((q.history, q.deadline, q.lifespan, q.liveliness, q.lease), (Hist::KeepLast, None, Some(1_000_000_500), Live::ManualByTopic, Some(2 * NANOS_PER_SEC)));
    }

    #[test]
    fn own_tokens_resolve_system_defaults() {
        // rclpy QoSProfile(depth=10): liveliness SYSTEM_DEFAULT -> AUTOMATIC (empty field).
        assert_eq!(token_qos(&Qos::default()), "::,10:,:,:,,");
        // rclpy system_default: reliable, volatile, KEEP_LAST (42), automatic.
        assert_eq!(token_qos(&Qos::preset("system_default").unwrap()), "::,42:,:,:,,");
        // BEST_AVAILABLE is advertised as requested.
        let q = Qos { reliability: Rel::BestAvailable, durability: Dur::BestAvailable, ..Qos::default() };
        assert_eq!(token_qos(&q), "4:4:,10:,:,:,,");
    }
}
