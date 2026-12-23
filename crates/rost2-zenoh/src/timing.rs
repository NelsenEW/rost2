//! Timing knobs of the Zenoh backend, with the reason for each value.
//! (Shared CLI knobs such as poll intervals live in `rost2_dds::timing`.)

use std::time::Duration;

/// Upper bound for one liveliness query of the graph. The router answers
/// from its token table in a few milliseconds; the bound only matters when
/// the router is unreachable.
pub const GRAPH_QUERY_TIMEOUT: Duration = Duration::from_secs(2);

/// How long `zenoh::open` may wait for the router before failing (client
/// mode exits on failure). rmw_zenoh's peers wait forever
/// (`connect/timeout_ms/peer = -1`), which would hang a CLI with no router
/// running; this only applies when the user has not provided a config via
/// `ZENOH_SESSION_CONFIG_URI`.
/// It is also one router check attempt (`ZENOH_ROUTER_CHECK_ATTEMPTS`): a
/// shorter bound made a loaded machine miss a running router and fall back
/// to an isolated session (an empty graph).
pub const ROUTER_CONNECT_TIMEOUT: Duration = Duration::from_secs(2);

/// After the last `put`, give the transport this long to flush before the
/// session is closed (zenoh `put` only enqueues).
pub const PUBLISH_FLUSH_GRACE: Duration = Duration::from_millis(100);

/// Minimum interval between graph queries when counting matched
/// subscriptions of a publisher (`topic pub -w`).
pub const MATCH_GRAPH_REFRESH: Duration = Duration::from_millis(50);

/// Sporadic heartbeat period of RELIABLE + TRANSIENT_LOCAL publishers
/// (rmw_zenoh_cpp `SAMPLE_MISS_DETECTION_HEARTBEAT_PERIOD`, 500 ms).
pub const SAMPLE_MISS_HEARTBEAT: Duration = Duration::from_millis(500);

/// Interval between router checks (rmw_zenoh_cpp: 1 s, `ZENOH_ROUTER_CHECK_ATTEMPTS`).
pub const ROUTER_CHECK_PERIOD: Duration = Duration::from_secs(1);
