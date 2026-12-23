//! `ros2 bag play` / `ros2 bag burst`: rosbag2_transport's Player (rate,
//! pause/resume, play-next, burst, seek, loop, /clock, playback bounds,
//! keyboard controls, `/rosbag2_player/*` control services, service request
//! replay, multiple input bags).

use super::record::status;
use super::server::{Cdr, CdrIn};
use crate::node::ReplyTo;
use super::{from_offered, input_bags, input_groups, qos_overrides, readable_file, ros2bag_error, ros2bag_warn, set_log_level, usage_error};
use crate::backend::{Client, Publication};
use crate::ctx::Ctx;
use anyhow::{Result, anyhow};
use clap::{ArgAction, Args};
use rost2_bag::keyboard::{Key, Keyboard};
use rost2_bag::metadata::{OfferedQos, TopicMeta};
use rost2_bag::storage::{RawMessage, ReadFilter};
use super::action_client::ActionReplayer;
use rost2_bag::{Bag, BagReader, action, log, service_event};
use rost2_dds::graph::Kind;
use rost2_dds::names;
use rost2_dds::qos::{Qos, Rel};
use rost2_dds::timing;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

const LOGGER: &str = "rosbag2_player";
const DEFAULT_NODE: &str = "rosbag2_player";
/// History depth of the player's VOLATILE writers.
const PLAY_VOLATILE_DEPTH: u32 = 1000;

fn positive_float(s: &str) -> Result<f64, String> {
    let v: f64 = s.parse().map_err(|_| format!("invalid positive_float value: '{s}'"))?;
    if v <= 0.0 {
        return Err(format!("invalid positive_float value: '{s}'"));
    }
    Ok(v)
}

fn check_positive_float(s: &str) -> Result<f64, String> {
    let v: f64 = s.parse().map_err(|_| format!("{s} is not the valid type (float)"))?;
    if v <= 0.0 {
        return Err(format!("{s} is not in the valid range (> 0.0)"));
    }
    Ok(v)
}

fn check_not_negative_float(s: &str) -> Result<f64, String> {
    let v: f64 = s.parse().map_err(|_| format!("{s} is not the valid type (float)"))?;
    if v < 0.0 {
        return Err(format!("Value {s} is less than zero."));
    }
    Ok(v)
}

fn check_not_negative_int(s: &str) -> Result<i64, String> {
    let v: i64 = s.parse().map_err(|_| format!("{s} is not the valid type (int)"))?;
    if v < 0 {
        return Err(format!("Value {v} is less than zero."));
    }
    Ok(v)
}

#[derive(Args)]
pub struct PlayArgs {
    /// Bag to open. Use --input instead to provide an input bag with a specific storage ID.
    bag_path: Option<PathBuf>,
    /// URI (and optional storage ID) of an input bag. May be provided more than once for multiple input bags.
    #[arg(short = 'i', long = "input", num_args = 1..=2, action = ArgAction::Append, value_names = ["uri", "storage_id"])]
    input: Vec<String>,
    /// size of message queue rosbag tries to hold in memory to help deterministic playback.
    #[arg(long, default_value_t = 1000, allow_negative_numbers = true)]
    read_ahead_queue_size: i64,
    /// rate at which to play back messages. Valid range > 0.0.
    #[arg(short = 'r', long, default_value = "1.0", value_parser = check_positive_float)]
    rate: f64,
    /// Space-delimited list of topics to play.
    #[arg(long, num_args = 1.., value_name = "topic")]
    topics: Vec<String>,
    /// Space-delimited list of services to play.
    #[arg(long, num_args = 1.., value_name = "service")]
    services: Vec<String>,
    /// Space-delimited list of actions to play.
    #[arg(long, num_args = 1.., value_name = "action")]
    actions: Vec<String>,
    /// Play only topics and services matches with regular expression.
    #[arg(short = 'e', long, default_value = "")]
    regex: String,
    /// regular expressions to exclude topics and services from replay.
    #[arg(short = 'x', long, default_value = "")]
    exclude_regex: String,
    /// Space-delimited list of topics not to play.
    #[arg(long, num_args = 1.., value_name = "topic")]
    exclude_topics: Vec<String>,
    /// Space-delimited list of services not to play.
    #[arg(long, num_args = 1.., value_name = "service")]
    exclude_services: Vec<String>,
    /// Space-delimited list of actions not to play.
    #[arg(long, num_args = 1.., value_name = "action")]
    exclude_actions: Vec<String>,
    /// Path to a yaml file defining overrides of the QoS profile for specific topics.
    #[arg(long)]
    qos_profile_overrides_path: Option<PathBuf>,
    /// enables loop playback when playing a bagfile.
    #[arg(short = 'l', long = "loop")]
    looping: bool,
    /// list of topics to be remapped: in the form "old_topic1:=new_topic1 old_topic2:=new_topic2 etc."
    #[arg(short = 'm', long, num_args = 1..)]
    remap: Vec<String>,
    /// Path to a yaml file defining storage specific configurations.
    #[arg(long)]
    storage_config_file: Option<PathBuf>,
    /// Publish to /clock at a specific frequency in Hz, to act as a ROS Time Source.
    #[arg(long, value_name = "Hz", num_args = 0..=1, default_missing_value = "40", value_parser = positive_float, conflicts_with_all = ["clock_topics", "clock_topics_all"])]
    clock: Option<f64>,
    /// List of topics separated by spaces that will trigger a /clock update when a message is published on them
    #[arg(long, num_args = 1.., conflicts_with = "clock_topics_all")]
    clock_topics: Vec<String>,
    /// Publishes an update on /clock immediately before each replayed message
    #[arg(long)]
    clock_topics_all: bool,
    /// Sleep duration before play (loops are not affected), in seconds.
    #[arg(short = 'd', long, value_parser = positive_float)]
    delay: Option<f64>,
    /// Playback duration, in seconds. Negative durations mark an infinite playback.
    #[arg(long, default_value_t = -1.0, allow_negative_numbers = true)]
    playback_duration: f64,
    /// Playback until timestamp, expressed in seconds since epoch.
    #[arg(long, default_value_t = -1.0, allow_negative_numbers = true, conflicts_with = "playback_until_nsec")]
    playback_until_sec: f64,
    /// Playback until timestamp, expressed in nanoseconds since epoch.
    #[arg(long, default_value_t = -1, allow_negative_numbers = true)]
    playback_until_nsec: i64,
    /// disables keyboard controls for playback
    #[arg(long)]
    disable_keyboard_controls: bool,
    /// Start the playback player in a paused state.
    #[arg(short = 'p', long)]
    start_paused: bool,
    /// Start the playback player this many seconds into the bag file.
    #[arg(long, default_value = "0.0", value_parser = check_not_negative_float)]
    start_offset: f64,
    /// Wait until all published messages are acknowledged by all subscribers or until the timeout elapses in millisecond before play is terminated.
    #[arg(long, value_name = "TIMEOUT", value_parser = check_not_negative_int)]
    wait_for_all_acked: Option<i64>,
    /// Disable to publish as loaned message.
    #[arg(long)]
    disable_loan_message: bool,
    /// Publish recorded service requests instead of recorded service events
    #[arg(long)]
    publish_service_requests: bool,
    /// Send the recorded action requests as an action client
    #[arg(long)]
    send_actions_as_client: bool,
    /// The reference to use for bag message chronological ordering.
    #[arg(long, default_value = "received", value_parser = ["received", "sent"])]
    message_order: String,
    /// Maximum update rate of the progress bar in Hz (0: none).
    #[arg(long, value_name = "Hz", allow_negative_numbers = true)]
    progress_bar_update_rate: Option<i64>,
    /// Lines between the progress bar and the rest of the output.
    #[arg(long)]
    progress_bar_separation_lines: Option<i64>,
    /// Determine the source of the service requests to be replayed.
    #[arg(long, default_value = "service_introspection", value_parser = ["service_introspection", "client_introspection"])]
    service_requests_source: String,
    /// Logging level.
    #[arg(long, default_value = "info", value_parser = ["debug", "info", "warn", "error", "fatal"])]
    log_level: String,
}

#[derive(Args)]
pub struct BurstArgs {
    /// Bag to open.
    bag_path: PathBuf,
    /// Storage implementation of bag.
    #[arg(short = 's', long, default_value = "", value_parser = ["", "sqlite3", "mcap"], hide_default_value = true)]
    storage: String,
    /// size of message queue rosbag tries to hold in memory to help deterministic playback.
    #[arg(long, default_value_t = 1000, allow_negative_numbers = true)]
    read_ahead_queue_size: i64,
    /// topics to replay, separated by space.
    #[arg(long, num_args = 1..)]
    topics: Vec<String>,
    /// services to replay, separated by space.
    #[arg(long, num_args = 1..)]
    services: Vec<String>,
    /// actions to replay, separated by space.
    #[arg(long, num_args = 1..)]
    actions: Vec<String>,
    /// Path to a yaml file defining overrides of the QoS profile for specific topics.
    #[arg(long)]
    qos_profile_overrides_path: Option<PathBuf>,
    /// list of topics to be remapped
    #[arg(short = 'm', long, num_args = 1..)]
    remap: Vec<String>,
    /// Path to a yaml file defining storage specific configurations.
    #[arg(long)]
    storage_config_file: Option<PathBuf>,
    /// Start the playback player this many seconds into the bag file.
    #[arg(long, default_value = "0.0", value_parser = check_not_negative_float)]
    start_offset: f64,
    /// Burst the specified number of messages, then pause.
    #[arg(short = 'n', long, default_value = "0", value_parser = check_not_negative_int)]
    num_messages: i64,
}

/// `PlayOptions`.
struct Options {
    inputs: Vec<(PathBuf, String)>,
    read_ahead: i64,
    rate: f64,
    topics: Vec<String>,
    services: Vec<String>,
    actions: Vec<String>,
    regex: String,
    exclude_regex: String,
    exclude_topics: Vec<String>,
    exclude_services: Vec<String>,
    exclude_actions: Vec<String>,
    overrides: Vec<(String, OfferedQos)>,
    looping: bool,
    remap: Vec<String>,
    clock_hz: f64,
    clock_topics: Vec<String>,
    clock_on_publish: bool,
    delay_ns: i64,
    playback_duration_ns: i64,
    playback_until_ns: i64,
    disable_keyboard: bool,
    start_paused: bool,
    start_offset_ns: i64,
    wait_acked_ms: i64,
    publish_service_requests: bool,
    send_actions_as_client: bool,
    client_introspection: bool,
    burst: Option<u64>,
    bar_rate: i64,
    bar_lines: i64,
    /// `--message-order sent`.
    by_send_time: bool,
}

impl Options {
    /// The time a message is ordered and played by.
    fn at(&self, m: &RawMessage) -> i64 {
        if self.by_send_time { m.send_ns } else { m.recv_ns }
    }
}

pub fn play(ctx: &Ctx, a: PlayArgs) -> Result<i32> {
    if let Some(r) = readable_file("play", "--qos-profile-overrides-path", &a.qos_profile_overrides_path) {
        return r;
    }
    if let Some(r) = readable_file("play", "--storage-config-file", &a.storage_config_file) {
        return r;
    }
    if let Some(p) = &a.bag_path
        && !p.exists()
    {
        return usage_error("play", &format!("argument bag_path: Bag path '{}' does not exist!", p.display()));
    }
    let overrides = qos_overrides(a.qos_profile_overrides_path.as_ref())?;
    if a.bag_path.is_some() && !a.input.is_empty() {
        return Err(ros2bag_error("do not mix the [bag_path] positional argument and the -i,--input option; for multiple input bags, use -i,--input multiple times"));
    }
    let mut inputs = vec![];
    if let Some(p) = &a.bag_path {
        inputs.push((p.clone(), String::new()));
    }
    inputs.extend(input_bags(&input_groups(&a.input))?);
    if inputs.is_empty() {
        return Err(ros2bag_error("no input bags were provided"));
    }
    let ids: HashSet<&String> = inputs.iter().map(|(_, s)| s).filter(|s| !s.is_empty()).collect();
    if a.storage_config_file.is_some() && ids.len() > 1 {
        ros2bag_warn(&format!(
            "a global --storage-config-file was provided, but -i,--input bags are using different explicit storage IDs, which may lead to errors with replay: {{{}}}",
            ids.iter().map(|s| format!("'{s}'")).collect::<Vec<_>>().join(", ")
        ));
    }
    set_log_level(&a.log_level);
    let until = if a.playback_until_sec >= 0.0 {
        (a.playback_until_sec * 1e9) as i64
    } else if a.playback_until_nsec >= 0 {
        a.playback_until_nsec
    } else {
        -1
    };
    let mut exclude_topics = a.exclude_topics.clone();
    let clock_hz = a.clock.unwrap_or(0.0);
    if clock_hz > 0.0 {
        exclude_topics.push("/clock".into());
    }
    let opts = Options {
        inputs,
        read_ahead: a.read_ahead_queue_size,
        rate: a.rate,
        topics: a.topics,
        services: a.services.iter().map(|s| service_event::event_topic(s)).collect(),
        actions: a.actions,
        exclude_actions: a.exclude_actions,
        send_actions_as_client: a.send_actions_as_client,
        regex: a.regex,
        exclude_regex: a.exclude_regex,
        exclude_topics,
        exclude_services: a.exclude_services.iter().map(|s| service_event::event_topic(s)).collect(),
        overrides,
        looping: a.looping,
        remap: a.remap,
        clock_hz,
        clock_on_publish: a.clock_topics_all || !a.clock_topics.is_empty(),
        clock_topics: a.clock_topics,
        delay_ns: (a.delay.unwrap_or(0.0) * 1e9) as i64,
        playback_duration_ns: if a.playback_duration < 0.0 { -1 } else { (a.playback_duration * 1e9) as i64 },
        playback_until_ns: until,
        disable_keyboard: a.disable_keyboard_controls,
        start_paused: a.start_paused,
        start_offset_ns: (a.start_offset * 1e9) as i64,
        wait_acked_ms: a.wait_for_all_acked.unwrap_or(-1),
        publish_service_requests: a.publish_service_requests,
        client_introspection: a.service_requests_source == "client_introspection",
        burst: None,
        bar_rate: a.progress_bar_update_rate.unwrap_or(3),
        bar_lines: a.progress_bar_separation_lines.unwrap_or(2),
        by_send_time: a.message_order == "sent",
    };
    run_player(ctx, opts)
}

pub fn burst(ctx: &Ctx, a: BurstArgs) -> Result<i32> {
    if let Some(r) = readable_file("burst", "--qos-profile-overrides-path", &a.qos_profile_overrides_path) {
        return r;
    }
    if let Some(r) = readable_file("burst", "--storage-config-file", &a.storage_config_file) {
        return r;
    }
    if !a.bag_path.exists() {
        return usage_error("burst", &format!("argument bag_path: Bag path '{}' does not exist!", a.bag_path.display()));
    }
    let overrides = qos_overrides(a.qos_profile_overrides_path.as_ref())?;
    let opts = Options {
        inputs: vec![(a.bag_path.clone(), a.storage.clone())],
        read_ahead: a.read_ahead_queue_size,
        rate: 1.0,
        topics: a.topics,
        services: a.services.iter().map(|s| service_event::event_topic(s)).collect(),
        actions: a.actions,
        exclude_actions: vec![],
        send_actions_as_client: false,
        regex: String::new(),
        exclude_regex: String::new(),
        exclude_topics: vec![],
        exclude_services: vec![],
        overrides,
        looping: false,
        remap: a.remap,
        clock_hz: 0.0,
        clock_topics: vec![],
        clock_on_publish: false,
        delay_ns: 0,
        playback_duration_ns: -1,
        playback_until_ns: -1,
        disable_keyboard: false,
        start_paused: true,
        start_offset_ns: (a.start_offset * 1e9) as i64,
        wait_acked_ms: -1,
        publish_service_requests: false,
        client_introspection: false,
        burst: Some(a.num_messages as u64),
        bar_rate: 0, // rosbag2_transport's default: no bar
        bar_lines: 3,
        by_send_time: false,
    };
    run_player(ctx, opts)
}

// ---- clock -------------------------------------------------------------------

/// `rosbag2_cpp::TimeControllerClock`: bag time advancing at `rate` from an
/// anchor, pausable, jumpable.
struct PlayerClock {
    ros_anchor: i64,
    steady_anchor: Instant,
    rate: f64,
    paused: bool,
}

impl PlayerClock {
    fn now(&self) -> i64 {
        if self.paused {
            return self.ros_anchor;
        }
        self.ros_anchor + (self.steady_anchor.elapsed().as_nanos() as f64 * self.rate) as i64
    }
    fn reanchor(&mut self, t: i64) {
        self.ros_anchor = t;
        self.steady_anchor = Instant::now();
    }
    fn jump(&mut self, t: i64) {
        self.reanchor(t);
    }
    fn set_rate(&mut self, rate: f64) -> bool {
        if rate <= 0.0 {
            return false;
        }
        let n = self.now();
        self.rate = rate;
        self.reanchor(n);
        true
    }
    fn pause(&mut self) {
        let n = self.now();
        self.paused = true;
        self.reanchor(n);
    }
    fn resume(&mut self) {
        let n = self.now();
        self.paused = false;
        self.reanchor(n);
    }
    /// Steady time until bag time `t` is reached (zero if past).
    fn until(&self, t: i64) -> Duration {
        let ahead = t - self.now();
        if ahead <= 0 { Duration::ZERO } else { Duration::from_nanos((ahead as f64 / self.rate) as u64) }
    }
}

/// C++ `ostream << double` (6 significant digits, `%g`).
pub fn fmt_double(v: f64) -> String {
    if v == 0.0 {
        return "0".into();
    }
    let exp = v.abs().log10().floor() as i32;
    if !(-5..6).contains(&exp) {
        let s = format!("{:.5e}", v);
        let (m, e) = s.split_once('e').unwrap();
        let m = m.trim_end_matches('0').trim_end_matches('.');
        let e: i32 = e.parse().unwrap_or(0);
        return format!("{m}e{}{:02}", if e < 0 { '-' } else { '+' }, e.abs());
    }
    let decimals = (5 - exp).max(0) as usize;
    let s = format!("{:.*}", decimals, v);
    if s.contains('.') { s.trim_end_matches('0').trim_end_matches('.').to_string() } else { s }
}

// ---- message source ----------------------------------------------------------

/// Messages of several bags merged by receive time.
struct Source<'a> {
    readers: Vec<BagReader<'a>>,
    heads: Vec<Option<RawMessage>>,
    files: Vec<usize>,
    /// `--message-order sent`: the read-ahead queue, which rosbag2 pops by
    /// send time (so messages reorder only within its size); 0: not used.
    window: usize,
    queue: Vec<RawMessage>,
}

impl<'a> Source<'a> {
    fn new(bags: &'a [Bag], filter: &ReadFilter, start: i64, o: &Options) -> Result<Source<'a>> {
        let mut readers = vec![];
        for b in bags {
            let mut r = b.reader()?;
            r.set_filter(filter.clone());
            r.seek(start);
            readers.push(r);
        }
        let mut s = Source { heads: vec![None; readers.len()], files: vec![0; readers.len()], readers, window: if o.by_send_time { o.read_ahead as usize } else { 0 }, queue: vec![] };
        for i in 0..s.readers.len() {
            s.heads[i] = s.readers[i].read_next()?;
        }
        Ok(s)
    }

    fn next(&mut self) -> Result<Option<RawMessage>> {
        if self.window == 0 {
            return self.next_received();
        }
        while self.queue.len() < self.window {
            let Some(m) = self.next_received()? else { break };
            self.queue.push(m);
        }
        let first = (0..self.queue.len()).min_by_key(|i| self.queue[*i].send_ns);
        Ok(first.map(|i| self.queue.remove(i)))
    }

    fn next_received(&mut self) -> Result<Option<RawMessage>> {
        let mut best: Option<usize> = None;
        for (i, h) in self.heads.iter().enumerate() {
            if let Some(m) = h
                && best.is_none_or(|b| m.recv_ns < self.heads[b].as_ref().unwrap().recv_ns)
            {
                best = Some(i);
            }
        }
        let Some(i) = best else { return Ok(None) };
        let m = self.heads[i].take();
        self.heads[i] = self.readers[i].read_next()?;
        Ok(m)
    }
}

// ---- topic selection ---------------------------------------------------------

/// The player's `allow_topic` (regexes must match the whole name).
struct PlayFilter {
    topics: Vec<String>,
    services: Vec<String>,
    /// Interface topics of the selected actions.
    actions: Vec<String>,
    exclude_actions: Vec<String>,
    exclude_topics: Vec<String>,
    exclude_services: Vec<String>,
    regex: Option<regex::Regex>,
    exclude: Option<regex::Regex>,
}

#[derive(Clone, Copy, PartialEq)]
enum TopicKind {
    Topic,
    Service,
    Action,
}

fn topic_kind(t: &TopicMeta) -> TopicKind {
    if action::parse_topic(&t.name, &t.type_name).is_some() {
        TopicKind::Action
    } else if service_event::is_service_event_topic(&t.name, &t.type_name) {
        TopicKind::Service
    } else {
        TopicKind::Topic
    }
}

fn full_regex(r: &str) -> Result<Option<regex::Regex>> {
    if r.is_empty() {
        return Ok(None);
    }
    Ok(Some(regex::Regex::new(&format!("^(?:{r})$")).map_err(|e| anyhow!("{e}"))?))
}

impl PlayFilter {
    fn allow(&self, kind: TopicKind, topic: &str) -> bool {
        let none = vec![];
        let (include, exclude) = match kind {
            TopicKind::Topic => (&self.topics, &self.exclude_topics),
            TopicKind::Service => (&self.services, &self.exclude_services),
            // sic: rosbag2 0.33 only looks at the excluded actions when
            // topics are excluded too
            TopicKind::Action if self.exclude_topics.is_empty() => (&self.actions, &none),
            TopicKind::Action => (&self.actions, &self.exclude_actions),
        };
        if exclude.iter().any(|t| t == topic) {
            return false;
        }
        if self.exclude.as_ref().is_some_and(|r| r.is_match(topic)) {
            return false;
        }
        let set_include = !include.is_empty();
        if set_include || self.regex.is_some() {
            if include.iter().any(|t| t == topic) {
                return true;
            }
            match &self.regex {
                None => return false,
                Some(r) => return r.is_match(topic),
            }
        }
        true
    }
}

/// `Rosbag2QoS::adapt_offer_to_recorded_offers`.
fn publisher_qos(t: &TopicMeta, overrides: &[(String, OfferedQos)]) -> Qos {
    if let Some((_, o)) = overrides.iter().find(|(n, _)| *n == t.name) {
        log::info(LOGGER, &format!("Overriding QoS profile for topic {}", t.name));
        return from_offered(o);
    }
    let Some(first) = t.offered_qos.first() else { return Qos::default() };
    let same = t.offered_qos.iter().all(|q| {
        q.reliability == first.reliability
            && q.durability == first.durability
            && q.liveliness == first.liveliness
            && q.deadline_ns == first.deadline_ns
            && q.lifespan_ns == first.lifespan_ns
            && q.liveliness_lease_ns == first.liveliness_lease_ns
    });
    if !same {
        log::warn(
            "rosbag2_storage",
            &format!(
                "Not all original publishers on topic {} offered the same QoS profiles. Rosbag2 cannot yet choose an adapted profile to offer for this mixed case. Falling back to the rosbag2_storage default publisher offer.",
                t.name
            ),
        );
        return Qos::default();
    }
    let mut q = from_offered(first);
    q.history = rost2_dds::qos::Hist::KeepLast;
    q.depth = 10;
    q
}

/// `--remap` rules: topic remaps plus `__node:=` / `__ns:=`.
struct Remaps {
    topics: HashMap<String, String>,
    node: String,
    namespace: String,
}

fn parse_remaps(rules: &[String]) -> Remaps {
    let mut r = Remaps { topics: HashMap::new(), node: DEFAULT_NODE.into(), namespace: "/".into() };
    for rule in rules {
        let rule = rule.strip_prefix(&format!("{DEFAULT_NODE}:")).unwrap_or(rule);
        let Some((from, to)) = rule.split_once(":=") else { continue };
        match from {
            "__node" | "__name" => r.node = to.to_string(),
            "__ns" => r.namespace = names::ensure_abs(to),
            _ => {
                r.topics.insert(names::expand(from), names::expand(to));
            }
        }
    }
    r
}

// ---- service request replay --------------------------------------------------

struct RequestReplayer {
    client: Client,
    service: String,
    event_type: String,
    ready: bool,
    warned_metadata_only: bool,
}

/// The `request[0]` of a serialized service event, re-serialized alone.
fn extract_request(ctx: &Ctx, event_type: &str, payload: &[u8]) -> Result<Option<Vec<u8>>> {
    let schema = ctx.registry().resolve(event_type).map_err(|e| anyhow!("{e}"))?;
    let ev = rost2_core::cdr::decode(&schema, payload).map_err(|e| anyhow!("{e}"))?;
    match ev.get("request") {
        Some(rost2_core::value::Value::Array(rost2_core::value::Array::Struct(v))) => match v.first() {
            Some(req) => Ok(Some(rost2_core::cdr::encode(req).map_err(|e| anyhow!("{e}"))?)),
            None => Ok(None),
        },
        _ => Ok(None),
    }
}

// ---- the player ---------------------------------------------------------------

struct Publisher {
    out_topic: String,
    publication: Publication,
}

fn clock_payload(t: i64) -> Vec<u8> {
    Cdr::new().i32(t.div_euclid(1_000_000_000) as i32).u32(t.rem_euclid(1_000_000_000) as u32).finish()
}

fn run_player(ctx: &Ctx, o: Options) -> Result<i32> {
    if o.read_ahead < 1 {
        return Err(anyhow!("read_ahead_queue_size must be at least 1"));
    }
    let bags: Vec<Bag> = o.inputs.iter().map(|(p, s)| Bag::open_with_storage(p, s)).collect::<Result<_>>()?;
    // KeyboardHandler is created before the player (its notice comes first).
    let keyboard = if o.disable_keyboard { None } else { Keyboard::start() };
    let remaps = parse_remaps(&o.remap);
    let node_fqn = names::node_fqn(&remaps.namespace, &remaps.node);
    let expand = |v: &[String]| -> Vec<String> { v.iter().map(|t| names::expand(t)).collect() };
    let filter = PlayFilter {
        topics: expand(&o.topics),
        services: expand(&o.services),
        actions: action::interface_topics(&expand(&o.actions)),
        exclude_actions: action::interface_topics(&expand(&o.exclude_actions)),
        exclude_topics: expand(&o.exclude_topics),
        exclude_services: expand(&o.exclude_services),
        regex: full_regex(&o.regex)?,
        exclude: full_regex(&o.exclude_regex)?,
    };
    let overrides: Vec<(String, OfferedQos)> = o.overrides.iter().map(|(t, q)| (names::expand(t), q.clone())).collect();

    // Bag time range.
    let earliest = bags.iter().map(|b| b.metadata.starting_time_ns).min().unwrap_or(0);
    let latest = bags.iter().map(|b| b.metadata.starting_time_ns.saturating_add(b.metadata.duration_ns)).max().unwrap_or(0);
    let starting_time = earliest + o.start_offset_ns;
    // rosbag2_cpp SequentialReader::open (in the Player constructor): the
    // first file is opened with receive-time read order, and an empty topic
    // list is reported.
    for b in &bags {
        if let Some(f) = b.files.first()
            && let Ok(mut s) = b.open_file(f)
        {
            s.set_read_order_received();
        }
        if b.metadata.topics.is_empty() {
            log::warn("rosbag2_cpp", "No topics were listed in metadata.");
        }
    }
    let mut clock = PlayerClock { ros_anchor: starting_time, steady_anchor: Instant::now(), rate: 1.0, paused: o.start_paused };
    if clock.set_rate(o.rate) {
        log::info(LOGGER, &format!("Set rate to {}", fmt_double(o.rate)));
    }

    // The rosbag2_player node first: every entity below belongs to it.
    let mut services = PlayerServices::create(ctx, &node_fqn);
    // Publishers and service clients.
    let mut topics: Vec<TopicMeta> = vec![];
    for b in &bags {
        for t in b.topics() {
            if !topics.iter().any(|x| x.name == t.name) {
                topics.push(t);
            }
        }
    }
    let clock_pub = if o.clock_hz > 0.0 || o.clock_on_publish {
        Some(ctx.publisher("/clock", "rosgraph_msgs/msg/Clock", &Qos { reliability: Rel::BestEffort, depth: 1, ..Qos::default() })?)
    } else {
        None
    };
    let mut publishers: BTreeMap<String, Publisher> = BTreeMap::new();
    let mut replayers: HashMap<String, RequestReplayer> = HashMap::new();
    let mut action_clients: HashMap<String, ActionReplayer> = HashMap::new();
    let mut no_ack_support = vec![];
    for t in &topics {
        let kind = topic_kind(t);
        if !filter.allow(kind, &t.name) {
            continue;
        }
        if o.send_actions_as_client && kind == TopicKind::Action {
            let Some((name, _)) = action::parse_topic(&t.name, &t.type_name) else { continue };
            // the cancel and status types do not name the action type
            let ty = action::action_type(&t.type_name);
            if ty.is_empty() || action_clients.contains_key(&name) {
                continue;
            }
            match ActionReplayer::new(ctx, &name, ty) {
                Ok(c) => drop(action_clients.insert(name, c)),
                Err(e) => log::warn(LOGGER, &format!("Ignoring a action '{name}', reason: {e:#}.")),
            }
            continue;
        }
        if o.publish_service_requests && kind == TopicKind::Service {
            let service = service_event::service_name(&t.name);
            let srv_type = service_event::service_type(&t.type_name);
            match ctx.service_client(&service, &srv_type) {
                Ok(client) => {
                    replayers.insert(t.name.clone(), RequestReplayer { client, service, event_type: t.type_name.clone(), ready: false, warned_metadata_only: false });
                }
                Err(e) => log::warn(LOGGER, &format!("Ignoring a service '{service}', reason: {e:#}.")),
            }
            continue;
        }
        let out_topic = remaps.topics.get(&t.name).cloned().unwrap_or_else(|| t.name.clone());
        let mut q = publisher_qos(t, &overrides);
        // Bags can hold bursts (e.g. a transient-local publisher's history
        // recorded at once); a VOLATILE writer needs no history for late
        // joiners, so keep enough to not overwrite unacknowledged samples.
        if q.durability != rost2_dds::qos::Dur::TransientLocal && q.history == rost2_dds::qos::Hist::KeepLast {
            q.depth = q.depth.max(PLAY_VOLATILE_DEPTH);
        }
        if rost2_core::idl::ros_to_dds_type(&t.type_name).is_none() {
            log::warn(LOGGER, &format!("Ignoring a topic '{}', reason: invalid type {}.", t.name, t.type_name));
            continue;
        }
        match ctx.publisher_with_hash(&out_topic, &t.type_name, &q, Some(&t.type_hash)) {
            Ok(p) => {
                if o.wait_acked_ms >= 0 && q.reliability == Rel::BestEffort {
                    no_ack_support.push(t.name.clone());
                }
                publishers.insert(t.name.clone(), Publisher { out_topic, publication: p });
            }
            Err(e) => log::warn(LOGGER, &format!("Ignoring a topic '{}', reason: {e:#}.", t.name)),
        }
    }
    if !no_ack_support.is_empty() {
        log::warn(LOGGER, &format!("--wait-for-all-acked is invalid for the below topics since reliability of QOS is BestEffort.\n{}", no_ack_support.join(", ")));
    }
    let split_pub = ctx.publisher("/events/read_split", "rosbag2_interfaces/msg/ReadSplitEvent", &Qos { depth: 3, ..Qos::default() }).ok();
    // topic -> (action, interface, event type) of the requests to replay
    let mut action_topics = HashMap::new();
    if o.send_actions_as_client {
        for t in &topics {
            if let Some((name, i)) = action::parse_topic(&t.name, &t.type_name)
                && i.is_service()
                && action_clients.contains_key(&name)
            {
                action_topics.insert(t.name.clone(), (name, i, t.type_name.clone()));
            }
        }
    }
    let read_filter = ReadFilter { topics: Some(publishers.keys().chain(replayers.keys()).chain(action_topics.keys()).cloned().collect()) };

    if !o.disable_keyboard {
        log::info(LOGGER, "Adding keyboard callbacks.");
        for (k, op) in [(Key::Space, "Pause/Resume"), (Key::CursorRight, "Play Next Message"), (Key::CursorUp, "Increase Rate 10%"), (Key::CursorDown, "Decrease Rate 10%")] {
            log::info(LOGGER, &format!("Press {} for {op}", k.name()));
        }
    }

    let bar = ProgressBar::new(starting_time, latest, o.bar_rate, o.bar_lines);
    bar.print_help();

    // Let already-running subscribers and servers match before the first message.
    if let Ok(g) = ctx.graph(&crate::StrategyArgs::default().graph_opts()) {
        let deadline = Instant::now() + timing::PLAY_MATCH_WAIT;
        for p in publishers.values_mut() {
            let expected = g.topic_endpoints(&p.out_topic, Kind::Reader).len();
            while p.publication.matched(ctx) < expected && Instant::now() < deadline {
                std::thread::sleep(timing::PUB_MATCH_POLL);
            }
            // Our side matching first does not mean the reader has matched us
            // (Cyclone matches asymmetrically and drops samples from writers it
            // does not know yet): wait until the readers can receive.
            if expected > 0 {
                p.publication.confirm_readers(ctx);
            }
        }
        for r in replayers.values_mut() {
            let left = deadline.saturating_duration_since(Instant::now());
            r.ready = r.client.wait_for_service(ctx, Some(left)).unwrap_or(false);
        }
        for a in action_clients.values_mut() {
            a.wait_ready(ctx, deadline.saturating_duration_since(Instant::now()));
        }
    }

    let stop = Arc::new(AtomicBool::new(false));
    {
        let s = stop.clone();
        crate::quit::stop_on_sigterm(stop.clone());
        ctrlc::set_handler(move || s.store(true, Ordering::SeqCst)).map_err(|e| anyhow!("{e}"))?;
    }
    let play_until = playback_bound(starting_time, o.playback_duration_ns, o.playback_until_ns);
    let mut p = Player {
        ctx,
        o: &o,
        clock,
        publishers,
        replayers,
        action_clients,
        action_topics,
        clock_pub,
        split_pub,
        node_fqn,
        play_until,
        starting_time,
        stop_requested: false,
        warned_missing: HashSet::new(),
        bar,
    };
    p.bar.update(Status::Stopped, None);
    log::info(LOGGER, &format!("Playback until timestamp: {play_until}"));
    let result = p.run(&bags, &read_filter, &mut services, keyboard.as_ref(), &stop);
    ctx.retract_node();
    drop(keyboard);
    result?;
    Ok(0)
}

/// `configure_play_until_timestamp`; -1: no bound.
fn playback_bound(start: i64, duration: i64, until: i64) -> i64 {
    match duration {
        d if d < 0 && until < 0 => -1,
        0 => until.max(0),
        d => (start + d).max(until),
    }
}

struct Player<'a> {
    ctx: &'a Ctx,
    o: &'a Options,
    clock: PlayerClock,
    publishers: BTreeMap<String, Publisher>,
    replayers: HashMap<String, RequestReplayer>,
    action_clients: HashMap<String, ActionReplayer>,
    action_topics: HashMap<String, (String, action::Interface, String)>,
    clock_pub: Option<Publication>,
    split_pub: Option<Publication>,
    node_fqn: String,
    play_until: i64,
    starting_time: i64,
    stop_requested: bool,
    warned_missing: HashSet<String>,
    bar: ProgressBar,
}

/// `PlayerProgressBar::PlayerStatus`.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Status {
    Running,
    Paused,
    Burst,
    Delayed,
    Stopped,
}

/// `PlayerProgressBar`: two lines below the log output, redrawn in place.
struct ProgressBar {
    enabled: bool,
    period: Duration,
    lines: usize,
    start_ns: i64,
    total_s: f64,
    now_ns: i64,
    status: Status,
    last: Option<Instant>,
}

impl ProgressBar {
    fn new(start: i64, end: i64, rate: i64, lines: i64) -> ProgressBar {
        ProgressBar {
            enabled: rate != 0,
            period: Duration::from_millis(if rate > 0 { (1000 / rate) as u64 } else { 0 }),
            lines: lines.max(0) as usize,
            start_ns: start.min(end),
            total_s: ((end - start) as f64).max(0.0) / 1e9,
            now_ns: start.min(end),
            status: Status::Stopped,
            last: None,
        }
    }

    fn write(&self, text: &str) {
        use std::io::Write;
        let mut out = std::io::stdout().lock();
        let _ = out.write_all(text.as_bytes()).and_then(|()| out.flush());
    }

    fn print_help(&self) {
        if !self.enabled {
            return;
        }
        let rate = match self.period.as_millis() {
            0 => "for every message".to_string(),
            ms => format!("at {} Hz", 1000 / ms),
        };
        self.write(&format!("Progress bar enabled {rate}.\nProgress bar [?]: [R]unning, [P]aused, [B]urst, [D]elayed, [S]topped\n"));
    }

    fn update(&mut self, status: Status, at: Option<i64>) {
        self.status = status;
        if self.enabled {
            self.now_ns = at.unwrap_or(self.now_ns);
            self.write(&self.frame());
        }
    }

    /// `update_with_limited_rate`.
    fn update_limited(&mut self, status: Status, at: i64) {
        self.status = status;
        if !self.period.is_zero() {
            if self.last.is_some_and(|l| l.elapsed() < self.period) {
                return;
            }
            self.last = Some(Instant::now());
        }
        self.update(status, Some(at));
    }

    /// A message was played (or skipped at the end bound).
    fn message(&mut self, at: i64) {
        match self.status {
            Status::Paused => self.update(Status::Paused, Some(at)),
            Status::Burst => self.update_limited(Status::Burst, at),
            _ => self.update_limited(Status::Running, at),
        }
    }

    fn frame(&self) -> String {
        let c = match self.status {
            Status::Running => 'R',
            Status::Paused => 'P',
            Status::Burst => 'B',
            Status::Delayed => 'D',
            Status::Stopped => 'S',
        };
        format!(
            "{}\x1b[2K====== Playback Progress ======\n\x1b[2K[{:.9}] Duration {:.2}/{:.2} [{c}]\n\x1b[{}A",
            "\x1b[2K\n".repeat(self.lines),
            self.now_ns as f64 / 1e9,
            (self.now_ns - self.start_ns) as f64 / 1e9,
            self.total_s,
            self.lines + 2,
        )
    }

    /// Leave the cursor below the bar.
    fn close(&self) {
        if self.enabled {
            self.write(&format!("\x1b[{}B", self.lines + 2));
        }
    }
}

/// Requests from services or keys that the play loop acts on.
enum Action {
    PlayNext(Option<(String, ReplyTo)>),
    Burst(u64, Option<(String, ReplyTo)>),
    Seek(i64),
}

struct PlayerServices {
    node: Option<crate::node::RosNode>,
}

impl PlayerServices {
    /// The `rosbag2_player` node; must exist before the player's other entities.
    fn create(ctx: &Ctx, node: &str) -> PlayerServices {
        let (ns, name) = names::split_fqn(node);
        let opts = crate::node::NodeOptions { parameter_event_publisher: true, use_sim_time: false };
        let mut n = match crate::node::RosNode::new(ctx, &ns, &name, opts) {
            Ok(n) => n,
            Err(e) => {
                log::warn(LOGGER, &format!("failed to create node {node}: {e:#}"));
                return PlayerServices { node: None };
            }
        };
        for (name, ty) in [
            ("pause", "Pause"),
            ("resume", "Resume"),
            ("toggle_paused", "TogglePaused"),
            ("is_paused", "IsPaused"),
            ("get_rate", "GetRate"),
            ("set_rate", "SetRate"),
            ("play", "Play"),
            ("play_next", "PlayNext"),
            ("burst", "Burst"),
            ("seek", "Seek"),
            ("stop", "Stop"),
        ] {
            n.add_service(ctx, name, &format!("rosbag2_interfaces/srv/{ty}"));
        }
        PlayerServices { node: Some(n) }
    }

    fn reply(&self, name: &str, to: ReplyTo, payload: Vec<u8>) {
        if let Some(n) = &self.node {
            n.reply(name, to, payload);
        }
    }
}

impl Player<'_> {
    fn pause(&mut self) {
        self.clock.pause();
        log::info(LOGGER, "Pausing play.");
        self.bar.update(Status::Paused, None);
    }

    fn resume(&mut self) {
        self.clock.resume();
        log::info(LOGGER, "Resuming play.");
        self.bar.update(Status::Running, None);
    }

    /// Redraw with the clock's state.
    fn refresh_bar(&mut self) {
        self.bar.update(if self.clock.paused { Status::Paused } else { Status::Running }, None);
    }

    fn request_stop(&mut self) {
        if !self.stop_requested {
            self.stop_requested = true;
            log::info(LOGGER, "Stopping playback.");
            self.bar.update(Status::Stopped, None);
        }
    }

    fn toggle(&mut self) {
        if self.clock.paused { self.resume() } else { self.pause() }
        self.refresh_bar();
    }

    fn set_rate(&mut self, rate: f64) -> bool {
        let ok = self.clock.set_rate(rate);
        if ok {
            log::info(LOGGER, &format!("Set rate to {}", fmt_double(rate)));
        } else {
            log::warn(LOGGER, &format!("Failed to set rate to invalid value {}", fmt_double(rate)));
        }
        self.refresh_bar();
        ok
    }

    fn publish_clock(&self) {
        if let Some(c) = &self.clock_pub {
            let _ = c.publish(clock_payload(self.clock.now()));
        }
    }

    fn shall_stop_at(&self, t: i64) -> bool {
        self.play_until >= 0 && t > self.play_until
    }

    /// Publish one message (or send it as a service request).
    fn publish(&mut self, m: &RawMessage) -> bool {
        if let Some(p) = self.publishers.get(&*m.topic) {
            if self.o.clock_on_publish && (self.o.clock_topics.is_empty() || self.o.clock_topics.iter().any(|t| *t == *m.topic)) {
                self.publish_clock();
            }
            return match p.publication.publish(m.data.clone()) {
                Ok(()) => true,
                Err(e) => {
                    log::error(LOGGER, &format!("Failed to publish message on '{}' topic. \nError: {e:#}", m.topic));
                    false
                }
            };
        }
        if let Some(r) = self.replayers.get_mut(&*m.topic) {
            let Some(info) = service_event::parse_event_info(&m.data) else {
                log::error(LOGGER, &format!("Failed to deserialize service event message for '{}' service!\n", r.service));
                return false;
            };
            let wanted = if self.o.client_introspection { service_event::REQUEST_SENT } else { service_event::REQUEST_RECEIVED };
            if info.event_type != wanted {
                return false;
            }
            if !r.ready {
                r.ready = r.client.wait_for_service(self.ctx, Some(Duration::ZERO)).unwrap_or(false);
            }
            if !r.ready {
                log::error(LOGGER, &format!("Service request hasn't been sent. The '{}' service isn't ready !", r.service));
                return false;
            }
            let req = match extract_request(self.ctx, &r.event_type, &m.data) {
                Ok(Some(req)) => req,
                Ok(None) => {
                    if !r.warned_metadata_only {
                        r.warned_metadata_only = true;
                        if info.event_type == service_event::REQUEST_RECEIVED {
                            log::warn(
                                "rosbag2_transport",
                                &format!("Can't send service request. The configuration of introspection for '{}' was metadata only on service side!", r.service),
                            );
                        } else {
                            log::warn(
                                "rosbag2_transport",
                                &format!(
                                    "Can't send service request. The configuration of introspection for '{}' client [ID: {}]` was metadata only!",
                                    r.service,
                                    service_event::client_id_to_string(&info.client_gid)
                                ),
                            );
                        }
                    }
                    return false;
                }
                Err(e) => {
                    log::error(LOGGER, &format!("Failed to send request on '{}' service. \nError: {e:#}", r.service));
                    return false;
                }
            };
            return match r.client.send(&req) {
                Ok(_) => true,
                Err(e) => {
                    log::error(LOGGER, &format!("Failed to send request on '{}' service. \nError: {e:#}", r.service));
                    false
                }
            };
        }
        if let Some((name, interface, event_type)) = self.action_topics.get(&*m.topic)
            && let Some(client) = self.action_clients.get_mut(name)
        {
            let Some(info) = service_event::parse_event_info(&m.data) else {
                log::error(LOGGER, &format!("Failed to deserialize service event message for '{name}' action!"));
                return false;
            };
            let wanted = if self.o.client_introspection { service_event::REQUEST_SENT } else { service_event::REQUEST_RECEIVED };
            if info.event_type != wanted {
                return true; // responses and the other side's requests
            }
            if !client.wait_ready(self.ctx, Duration::ZERO) {
                log::error(LOGGER, &format!("The action server '{name}' isn't ready !"));
                return false;
            }
            let sent = extract_request(self.ctx, event_type, &m.data).and_then(|r| client.replay(*interface, r));
            return match sent {
                Ok(()) => true,
                Err(e) => {
                    log::error(LOGGER, &format!("Failed to send action request for '{name}' action. \nError: {e:#}"));
                    false
                }
            };
        }
        if self.warned_missing.insert(m.topic.to_string()) {
            log::warn("rosbag2_transport", &format!("Publisher for topic '{}' not found", m.topic));
        }
        false
    }

    /// Handle action servers' replies (accepted goals unblock their cancel
    /// and result requests).
    fn poll_actions(&mut self) {
        for a in self.action_clients.values_mut() {
            if let Err(e) = a.poll() {
                log::error(LOGGER, &format!("Failed to send action request for '{}' action. \nError: {e:#}", a.action));
            }
        }
    }

    fn handle_events(&mut self, services: &mut PlayerServices, keyboard: Option<&Keyboard>, actions: &mut Vec<Action>) {
        self.poll_actions();
        if let Some(k) = keyboard {
            while let Some(key) = k.try_key() {
                match key {
                    Key::Space => self.toggle(),
                    Key::CursorRight => actions.push(Action::PlayNext(None)),
                    Key::CursorUp => {
                        let r = self.clock.rate + 0.1;
                        self.set_rate(r);
                    }
                    Key::CursorDown => {
                        let r = self.clock.rate - 0.1;
                        self.set_rate(r);
                    }
                    _ => {}
                }
            }
        }
        let reqs = match services.node.as_mut() {
            Some(n) => n.poll(self.ctx),
            None => vec![],
        };
        for crate::node::Request { service: i, payload: req, reply_to: to } in reqs {
            match i.as_str() {
                "pause" => {
                    self.pause();
                    services.reply(&i, to, Cdr::empty());
                }
                "resume" => {
                    let mut r = CdrIn::new(&req);
                    let _ = r.time_ns();
                    let mode = r.i32().unwrap_or(0);
                    let topic = r.string().unwrap_or_default();
                    let reply = match mode {
                        0 if topic.is_empty() => {
                            self.resume();
                            status(0, "")
                        }
                        0 => status(2, "tracking_topic_name is not supported by player Resume service."),
                        1 | 2 => status(1, "Resume modes publish_time and receive_time are not supported by player."),
                        _ => status(1, "Invalid resume_mode for Resume request."),
                    };
                    services.reply(&i, to, reply);
                }
                "toggle_paused" => {
                    self.toggle();
                    services.reply(&i, to, Cdr::empty());
                }
                "is_paused" => services.reply(&i, to, Cdr::new().bool(self.clock.paused).finish()),
                "get_rate" => services.reply(&i, to, Cdr::new().f64(self.clock.rate).finish()),
                "set_rate" => {
                    let rate = CdrIn::new(&req).f64().unwrap_or(0.0);
                    let ok = self.set_rate(rate);
                    services.reply(&i, to, Cdr::new().bool(ok).finish());
                }
                "play" => {
                    // The new bounds apply even though the request is dismissed.
                    let mut r = CdrIn::new(&req);
                    let _start_offset = r.time_ns();
                    let duration = r.time_ns().unwrap_or(0);
                    let until = r.time_ns().unwrap_or(0);
                    self.play_until = playback_bound(self.starting_time, duration, until);
                    log::warn(LOGGER, "Trying to play() while in playback, dismissing request.");
                    self.refresh_bar();
                    services.reply(&i, to, Cdr::new().bool(false).finish());
                }
                "play_next" => actions.push(Action::PlayNext(Some((i, to)))),
                "burst" => {
                    let n = CdrIn::new(&req).u64().unwrap_or(0);
                    actions.push(Action::Burst(n, Some((i, to))));
                }
                "seek" => {
                    let t = CdrIn::new(&req).time_ns().unwrap_or(0);
                    actions.push(Action::Seek(t));
                    services.reply(&i, to, Cdr::new().bool(true).finish());
                }
                "stop" => {
                    self.request_stop();
                    services.reply(&i, to, status(0, ""));
                }
                _ => services.reply(&i, to, Cdr::empty()),
            }
        }
    }

    fn run(&mut self, bags: &[Bag], filter: &ReadFilter, services: &mut PlayerServices, keyboard: Option<&Keyboard>, stop: &AtomicBool) -> Result<()> {
        if self.o.delay_ns > 0 {
            log::info(LOGGER, &format!("Sleep {} ns", self.o.delay_ns));
            self.bar.update(Status::Delayed, None);
            std::thread::sleep(Duration::from_nanos(self.o.delay_ns as u64));
        }
        let clock_period = (self.o.clock_hz > 0.0).then(|| timing::seconds(1.0 / self.o.clock_hz));
        let mut actions: Vec<Action> = vec![];
        let mut burst_pending = self.o.burst;
        'outer: loop {
            self.refresh_bar();
            let mut src = Source::new(bags, filter, self.starting_time, self.o)?;
            let mut file_idx: Vec<usize> = src.files.clone();
            self.clock.jump(self.starting_time);
            let mut next_clock = Instant::now();
            let mut next = src.next()?;
            loop {
                if stop.load(Ordering::SeqCst) {
                    self.request_stop();
                }
                if self.stop_requested {
                    break 'outer;
                }
                self.handle_events(services, keyboard, &mut actions);
                if let Some(n) = burst_pending.take() {
                    actions.push(Action::Burst(n, None));
                }
                if let Some(period) = clock_period
                    && Instant::now() >= next_clock
                {
                    self.publish_clock();
                    next_clock += period;
                }
                // Act on play-next / burst / seek requests.
                for act in std::mem::take(&mut actions) {
                    match act {
                        Action::Seek(t) => {
                            let t = t.max(self.starting_time);
                            src = Source::new(bags, filter, t, self.o)?;
                            self.clock.jump(t);
                            next = src.next()?;
                        }
                        Action::PlayNext(reply) => {
                            let ok = if !self.clock.paused {
                                log::warn(LOGGER, "Called play next, but not in paused state.");
                                self.bar.update(Status::Running, None);
                                false
                            } else {
                                match next.take() {
                                    Some(m) => {
                                        let ok = !self.shall_stop_at(self.o.at(&m)) && self.publish(&m);
                                        self.clock.jump(self.o.at(&m));
                                        self.bar.message(self.o.at(&m));
                                        next = src.next()?;
                                        ok
                                    }
                                    None => false,
                                }
                            };
                            if let Some((i, to)) = reply {
                                services.reply(&i, to, Cdr::new().bool(ok).finish());
                            }
                        }
                        Action::Burst(n, reply) => {
                            let mut played = 0u64;
                            if !self.clock.paused {
                                log::warn(LOGGER, "Burst can only be used when in the paused state.");
                                self.bar.update(Status::Running, None);
                            } else {
                                self.bar.update(Status::Burst, None);
                                while n == 0 || played < n {
                                    let Some(m) = next.take() else { break };
                                    let ok = !self.shall_stop_at(self.o.at(&m)) && self.publish(&m);
                                    self.clock.jump(self.o.at(&m));
                                    self.bar.message(self.o.at(&m));
                                    next = src.next()?;
                                    if !ok {
                                        break;
                                    }
                                    played += 1;
                                }
                                log::info(LOGGER, &format!("Burst {played} messages."));
                                self.refresh_bar();
                            }
                            if let Some((i, to)) = reply {
                                services.reply(&i, to, Cdr::new().u64(played).finish());
                            }
                        }
                    }
                }
                self.publish_split_events(&src, &mut file_idx);
                if self.clock.paused {
                    std::thread::sleep(timing::PLAY_POLL);
                    continue;
                }
                let Some(m) = next.as_ref() else { break };
                if self.shall_stop_at(self.o.at(m)) {
                    break;
                }
                let wait = self.clock.until(self.o.at(m));
                if wait.is_zero() {
                    let m = next.take().unwrap();
                    self.publish(&m);
                    self.bar.message(self.o.at(&m));
                    next = src.next()?;
                } else {
                    let mut nap = wait.min(timing::PLAY_POLL);
                    if let Some(period) = clock_period {
                        nap = nap.min(next_clock.saturating_duration_since(Instant::now()).max(timing::PLAY_CLOCK_NAP_MIN).min(period));
                    }
                    std::thread::sleep(nap);
                }
            }
            if !self.o.looping {
                break;
            }
        }
        // rosbag2 redraws before and after waiting for acknowledgments, and
        // once more when the player goes away.
        self.refresh_bar();
        self.finish();
        self.refresh_bar();
        self.refresh_bar();
        self.bar.close();
        Ok(())
    }

    fn publish_split_events(&self, src: &Source, last: &mut [usize]) {
        for (i, r) in src.readers.iter().enumerate() {
            let now = r.file_index();
            if now != last[i] {
                if let (Some(p), Some(closed), Some(opened)) = (&self.split_pub, r.file_path(last[i]), r.file_path(now)) {
                    let msg = Cdr::new().string(&closed).string(&opened).string(&self.node_fqn).finish();
                    let _ = p.publish(msg);
                }
                last[i] = now;
            }
        }
    }

    /// Wait for acknowledgments (`--wait-for-all-acked`) or give reliable
    /// readers a moment to receive the tail.
    fn finish(&mut self) {
        if !self.action_clients.is_empty() {
            // let the last goals be answered and their requests arrive
            let end = Instant::now() + timing::PLAY_MATCH_WAIT;
            while self.action_clients.values().any(ActionReplayer::unanswered) && Instant::now() < end {
                self.poll_actions();
                std::thread::sleep(timing::SERVICE_REPLY_POLL);
            }
            self.action_clients.values().for_each(ActionReplayer::flush);
        }
        if self.o.wait_acked_ms >= 0 {
            // 0 means forever
            let timeout = if self.o.wait_acked_ms == 0 { timing::FOREVER } else { Duration::from_millis(self.o.wait_acked_ms as u64) };
            for (topic, p) in &self.publishers {
                if let Publication::Dds { writer, .. } = &p.publication
                    && writer.wait_for_acknowledgments(timeout).ok() != Some(true)
                {
                    log::error(LOGGER, &format!("Timed out while waiting for all published messages to be acknowledged for topic {topic}"));
                }
            }
        }
        crate::backend::finish_all(self.ctx, self.publishers.values_mut().map(|p| &mut p.publication));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cpp_double_format() {
        assert_eq!(fmt_double(1.0), "1");
        assert_eq!(fmt_double(0.5), "0.5");
        assert_eq!(fmt_double(1.1), "1.1");
        assert_eq!(fmt_double(1.2000000000000002), "1.2");
        assert_eq!(fmt_double(2.25), "2.25");
        assert_eq!(fmt_double(100.0), "100");
    }

    #[test]
    fn allow_topic_semantics() {
        let f = PlayFilter {
            topics: vec!["/a".into()],
            services: vec![],
            actions: vec!["/f/_action/status".into()],
            exclude_actions: vec!["/f/_action/status".into()],
            exclude_topics: vec![],
            exclude_services: vec![],
            regex: full_regex("/b.*").unwrap(),
            exclude: None,
        };
        assert!(f.allow(TopicKind::Action, "/f/_action/status")); // sic
        assert!(!f.allow(TopicKind::Action, "/g/_action/status"));
        assert!(f.allow(TopicKind::Topic, "/a"));
        assert!(f.allow(TopicKind::Topic, "/bc"));
        assert!(!f.allow(TopicKind::Topic, "/cb"));
    }
}
