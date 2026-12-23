//! Every timing knob in rost2, in one place, with the reason for its value.
//!
//! None of these are protocol constants: they trade latency against
//! completeness of DDS discovery and against CPU spent polling. Values were
//! measured against Fast DDS and Cyclone DDS peers on ROS 2 Jazzy.

use std::time::Duration;

/// "No limit" for waits that compute a deadline (`Duration::MAX` overflows).
pub const FOREVER: Duration = Duration::from_secs(365 * 24 * 60 * 60);

/// Seconds given by the user as a Duration: negative is 0, `inf` and huge values are `FOREVER`.
pub fn seconds(s: f64) -> Duration {
    Duration::try_from_secs_f64(s.max(0.0)).unwrap_or(FOREVER).min(FOREVER)
}

// ---- graph discovery ---------------------------------------------------------

/// Minimum time to spin before a discovered graph may be considered settled.
/// RustDDS publishes its first SPDP announcement 100 ms after start and peers
/// answer shortly after; anything shorter can observe a half-built graph.
pub const SETTLE_MIN: Duration = Duration::from_millis(500);

/// The graph is settled once nothing changed for this long (and every ROS
/// participant has reported its nodes on `ros_discovery_info`).
pub const SETTLE_QUIET: Duration = Duration::from_millis(250);

/// Upper bound for direct (daemon-less) discovery when `--spin-time` is not
/// given. Covers Fast DDS's default 3 s heartbeat period, after which late
/// transient-local `ros_discovery_info` samples are guaranteed to arrive.
pub const SETTLE_MAX_DEFAULT: Duration = Duration::from_secs(5);

/// The default settle cap on a secured graph (see `Session::settle_cap`).
pub const SECURE_SETTLE_MAX: Duration = Duration::from_secs(15);

/// If not a single remote endpoint has appeared by now, the graph is reported
/// as empty instead of waiting for `SETTLE_MAX_DEFAULT`.
pub const EMPTY_GRAPH_FLOOR: Duration = Duration::from_millis(1500);

/// How often the settle loop re-reads discovery data.
pub const SETTLE_POLL: Duration = Duration::from_millis(10);

/// Upper bound for announcing our departure when the process is stopped.
/// Normally done within milliseconds; this only keeps Ctrl-C from hanging
/// when the network does not accept our packets.
pub const LEAVE_MAX: Duration = Duration::from_millis(500);

/// Withdrawing our node waits at most this long for the other participants to
/// confirm it, so that it disappears from `node list` right away.
pub const RETRACT_ACK_WAIT: Duration = Duration::from_millis(500);

// ---- daemon ------------------------------------------------------------------

/// Minimum discovery time before a freshly started daemon answers its first
/// query. Later queries see the continuously updated graph, so this one-off
/// cost buys a complete first answer: under load, some Fast DDS participants
/// (e.g. Python `ros2 topic pub`) answer our SPDP announcement >1 s late.
pub const DAEMON_FIRST_SETTLE_MIN: Duration = Duration::from_millis(1500);

/// How long a freshly spawned daemon may take before the CLI gives up on it
/// and discovers directly: `SETTLE_MAX_DEFAULT` plus process start-up.
pub const DAEMON_SPAWN_WAIT: Duration = Duration::from_secs(7);

/// How often an idle daemon reads `ros_discovery_info`. RustDDS keeps at most 64 unread
/// samples, and starting a large launch file produces more than that within seconds.
pub const DAEMON_IDLE_POLL: Duration = Duration::from_millis(250);

/// Poll interval while waiting for a freshly spawned daemon to answer.
pub const DAEMON_SPAWN_POLL: Duration = Duration::from_millis(50);

/// Socket timeout for graph queries. A daemon that is still settling holds
/// the reply, so this must exceed `SETTLE_MAX_DEFAULT`.
pub const DAEMON_QUERY_TIMEOUT: Duration = Duration::from_secs(6);

/// Socket timeout for `daemon status` / `daemon stop`.
pub const DAEMON_CONTROL_TIMEOUT: Duration = Duration::from_secs(2);

/// How long the daemon waits for a client to send its request line.
pub const DAEMON_READ_TIMEOUT: Duration = Duration::from_secs(2);

// ---- services ----------------------------------------------------------------

/// How long to look for a service server before printing
/// "waiting for service to become available..." (ros2cli waits 1 s first).
pub const SERVICE_QUICK_WAIT: Duration = Duration::from_secs(1);

/// After discovery reports a matched server, give the server's reply writer
/// time to match our reply reader; otherwise the first reply can be dropped.
pub const SERVICE_REPLY_MATCH_GRACE: Duration = Duration::from_millis(20);

/// The same with DDS-Security: the server matches our reply reader only
/// after a crypto-token exchange over the volatile secure channel.
pub const SECURE_SERVICE_REPLY_MATCH_GRACE: Duration = Duration::from_millis(50);

/// Poll interval while waiting for a service server.
pub const SERVICE_DISCOVERY_POLL: Duration = Duration::from_millis(5);

/// Poll interval while waiting for a reply.
pub const SERVICE_REPLY_POLL: Duration = Duration::from_millis(1);

/// A server's reply waits at most this long for the client's reply reader to
/// match: a volatile reply sent earlier is lost (rmw_cyclonedds waits too).
pub const REPLY_READER_MATCH_WAIT: Duration = Duration::from_secs(2);

/// Poll interval of that wait.
pub const REPLY_READER_MATCH_POLL: Duration = Duration::from_millis(2);

/// With `ROST2_DEBUG`, report a request without a reply after this long.
pub const NO_REPLY_REPORT_AFTER: Duration = Duration::from_secs(2);

/// Timeout for internal service calls (parameter services).
pub const SERVICE_CALL_TIMEOUT: Duration = Duration::from_secs(30);

/// How long parameter verbs wait for a node's parameter services.
pub const PARAM_SERVICE_WAIT: Duration = Duration::from_secs(5);

// ---- topics ------------------------------------------------------------------

/// Sleep between empty polls of a reader in `echo` (bounds added latency).
pub const ECHO_POLL: Duration = Duration::from_micros(500);

/// `echo` on DDS keeps at least this many samples queued locally unless
/// `--qos-depth` is given. There the reader's History depth only sizes the
/// local queue (it is not advertised and plays no part in matching; rmw_zenoh
/// does advertise it, so Zenoh keeps the profile's depth). With the depth of
/// 5 a scheduling stall of 5 ms at 1000 Hz already overwrote samples before
/// they could be printed.
pub const ECHO_MIN_QUEUE_DEPTH: u32 = 100;

/// Sleep between empty polls in `hz`; sets the timestamp resolution.
pub const HZ_POLL: Duration = Duration::from_micros(200);

/// Sleep between polls in `bw`.
pub const BW_POLL: Duration = Duration::from_millis(1);

/// `hz` and `bw` print once per this period (ros2cli behaviour).
pub const REPORT_PERIOD: Duration = Duration::from_secs(1);

/// Poll interval while waiting for a topic's type to become known.
pub const TYPE_WAIT_POLL: Duration = Duration::from_millis(100);

/// Poll interval while waiting for a node to appear (`param --timeout`).
pub const NODE_WAIT_POLL: Duration = Duration::from_millis(100);

/// `topic pub -w`: print the waiting notice only if matching takes longer.
pub const PUB_WAIT_NOTICE_AFTER: Duration = Duration::from_millis(200);

/// Poll interval while waiting for matching subscriptions.
pub const PUB_MATCH_POLL: Duration = Duration::from_millis(5);

/// Before the first sample, wait at most this long for every matched reliable
/// reader to prove it has matched our writer (its first ACKNACK). Cyclone DDS
/// drops DATA from writers it has not matched yet, and a VOLATILE Cyclone
/// reader then starts after the first HEARTBEAT it sees, so publishing on our
/// own match alone loses the first sample under load. Our writer heartbeats
/// unacknowledged readers every 100 ms, so this normally takes milliseconds.
pub const READER_CONFIRM_WAIT: Duration = Duration::from_secs(3);

/// After the last `topic pub` / `bag play` sample, wait at most this long for
/// reliable readers to acknowledge before exiting (returns as soon as they
/// have). Repairing the last 1 MB samples to a loaded reader can take longer
/// than half a second, and exiting earlier loses them.
pub const PUB_ACK_WAIT: Duration = Duration::from_secs(2);

/// After the last sample to a BEST_EFFORT reader, stay alive this long before
/// exiting. Nothing acknowledges such a sample, and a Cyclone DDS reader that
/// processes our participant's disposal before it has delivered the sample
/// drops it (seen as the last message of `bag play` missing under CPU load).
pub const BEST_EFFORT_LINGER: Duration = Duration::from_millis(200);

// ---- bags ----------------------------------------------------------------------

/// How often `bag record` looks for new topics (rosbag2 `--polling-interval`
/// default: 100 ms).
pub const RECORD_DISCOVERY_POLL: Duration = Duration::from_millis(100);

/// Sleep between empty polls of the recorder's readers.
pub const RECORD_POLL: Duration = Duration::from_millis(1);

/// `bag play` waits at most this long for already-running subscribers to
/// match its writers before publishing the first message.
pub const PLAY_MATCH_WAIT: Duration = Duration::from_secs(2);

/// Longest sleep of the player's loop: the delay of its control services and
/// keys, and the error of a message's play time.
pub const PLAY_POLL: Duration = Duration::from_millis(2);

/// Shortest sleep before the next `/clock` message, so that a high `--clock`
/// rate does not turn the loop into a busy wait.
pub const PLAY_CLOCK_NAP_MIN: Duration = Duration::from_micros(100);

// ---- doctor hello --------------------------------------------------------------

/// The multicast receiver looks this often whether it should stop.
pub const HELLO_RECEIVE_TIMEOUT: Duration = Duration::from_millis(100);

/// Poll interval of the hello subscription between two publications.
pub const HELLO_POLL: Duration = Duration::from_millis(5);

// ---- launch --------------------------------------------------------------------

/// Longest pause of the launch ROS worker while nothing is going on, and
/// while a service call is under way.
pub const LAUNCH_IDLE_POLL: Duration = Duration::from_millis(10);
pub const LAUNCH_CALL_POLL: Duration = Duration::from_millis(1);

/// One look for a service before the worker turns to its other calls.
pub const LAUNCH_SERVICE_LOOK: Duration = Duration::from_millis(5);

/// How often a waiting action checks for cancellation.
pub const LAUNCH_CANCEL_POLL: Duration = Duration::from_millis(100);

/// After a cancellation the worker answers by itself; give up on a stuck one
/// after this long.
pub const LAUNCH_CANCEL_WAIT: Duration = Duration::from_secs(5);

// ---- DDS QoS -----------------------------------------------------------------

/// `max_blocking_time` for reliable writers (DDS default is 100 ms).
pub const RELIABLE_MAX_BLOCKING: Duration = Duration::from_millis(100);

/// After a remote reader acknowledged the key-exchange sample with our
/// writer's crypto tokens, time for it to register them before our first
/// sample (see `Session::confirm_readers_keyed`).
pub const SECURE_KEYS_APPLY_GRACE: Duration = Duration::from_millis(30);

// ---- commands for agents -------------------------------------------------------

/// How long `diagnose` and `snapshot` watch by default. A rate needs two messages, so
/// this shows one for everything that sends at least once per second, the slowest
/// usual rate of a status topic, with a second to spare.
pub const OBSERVE_DEFAULT: Duration = Duration::from_secs(3);

/// Time an observation may need besides watching: discovery at its worst
/// (`SETTLE_MAX_DEFAULT`), then leaving and fetching message definitions.
pub const AGENT_CALL_OVERHEAD: Duration = Duration::from_secs(30);

/// Default limit of one `ros2` tool call: discovery (`SETTLE_MAX_DEFAULT`) must fit.
pub const AGENT_CALL_DEFAULT: Duration = Duration::from_secs(5);

/// Upper limit an agent can ask for: MCP clients give up after about a minute.
pub const AGENT_CALL_MAX: Duration = Duration::from_secs(45);

/// Wait for a stopped command to leave the ROS graph (`LEAVE_MAX`, twice) before killing it.
pub const AGENT_STOP_WAIT: Duration = Duration::from_secs(1);
pub const AGENT_STOP_POLL: Duration = Duration::from_millis(10);
