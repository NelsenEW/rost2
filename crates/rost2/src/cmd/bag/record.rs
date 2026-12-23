//! `ros2 bag record`: rosbag2_transport's Recorder (topic discovery,
//! filtering, QoS adaptation, pause/resume, snapshot, splitting, control
//! services, service-event recording).

use super::server::{Cdr, CdrIn};
use super::{from_offered, qos_overrides, readable_file, ros2bag_error, ros2bag_warn, set_log_level, to_offered, usage_error};
use crate::backend::{Publication, Subscription};
use crate::ctx::{Ctx, GraphOpts};
use anyhow::{Result, anyhow};
use clap::Args;
use rost2_bag::compression::CompressionMode;
use rost2_bag::keyboard::{Key, Keyboard};
use rost2_bag::log;
use rost2_bag::metadata::{OfferedQos, TopicMeta};
use rost2_bag::service_event;
use rost2_bag::storage::{MessageDefinition, RawMessage};
use rost2_bag::topic_filter::{GraphView, RecordFilter, TopicFilter};
use rost2_bag::writer::{SequentialWriter, WriterOptions};
use rost2_dds::graph::{Graph, Kind};
use rost2_dds::names;
use rost2_dds::qos::{Dur, Hist, Qos, Rel};
use rost2_dds::timing;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// The recorder node's logger name (`--node-name`).
static LOGGER_NAME: std::sync::OnceLock<String> = std::sync::OnceLock::new();

fn lg() -> &'static str {
    LOGGER_NAME.get().map_or("rosbag2_recorder", String::as_str)
}
/// Depth for recorder subscriptions (rosbag2 uses KEEP_ALL when publishers
/// do not advertise a depth); large enough to absorb bursts between polls.
const RECORD_QUEUE_DEPTH: u32 = 1000;

#[derive(Args)]
pub struct RecordArgs {
    /// Destination of the bagfile to create, defaults to a timestamped folder in the current directory.
    #[arg(short = 'o', long)]
    output: Option<PathBuf>,
    /// Storage identifier to be used, defaults to 'mcap'.
    #[arg(short = 's', long, default_value = "mcap", value_parser = ["sqlite3", "mcap"])]
    storage: String,
    /// Space-delimited list of topics to record.
    #[arg(long, num_args = 1.., value_name = "Topic")]
    topics: Vec<String>,
    /// Space-delimited list of services to record.
    #[arg(long, num_args = 1.., value_name = "ServiceName")]
    services: Vec<String>,
    /// Space-delimited list of actions to record.
    #[arg(long, num_args = 1.., value_name = "ActionName")]
    actions: Vec<String>,
    /// Path to a YAML file with statically defined topic names and types.
    #[arg(long)]
    static_topics_path: Option<PathBuf>,
    /// Space-delimited list of topic types to record.
    #[arg(long, num_args = 1.., value_name = "TopicType")]
    topic_types: Vec<String>,
    /// Record all topics and services (Exclude hidden topic).
    #[arg(short = 'a', long)]
    all: bool,
    /// Record all topics (Exclude hidden topic).
    #[arg(long)]
    all_topics: bool,
    /// Record all services via service event topics.
    #[arg(long)]
    all_services: bool,
    /// Record all actions via internal topics and service event topics.
    #[arg(long)]
    all_actions: bool,
    /// Record only topics and services containing provided regular expression.
    #[arg(short = 'e', long, default_value = "")]
    regex: String,
    /// Exclude topics and services containing provided regular expression.
    #[arg(long, default_value = "")]
    exclude_regex: String,
    /// Space-delimited list of topic types not being recorded.
    #[arg(long, num_args = 1.., value_name = "ExcludeTopicTypes")]
    exclude_topic_types: Vec<String>,
    /// Space-delimited list of topics not being recorded.
    #[arg(long, num_args = 1.., value_name = "Topic")]
    exclude_topics: Vec<String>,
    /// Space-delimited list of services not being recorded.
    #[arg(long, num_args = 1.., value_name = "ServiceName")]
    exclude_services: Vec<String>,
    /// Space-delimited list of actions not being recorded.
    #[arg(long, num_args = 1.., value_name = "ActionName")]
    exclude_actions: Vec<String>,
    /// Discover and record topics which have no publisher.
    #[arg(long)]
    include_unpublished_topics: bool,
    /// Discover and record hidden topics as well.
    #[arg(long)]
    include_hidden_topics: bool,
    /// Disables topic auto discovery during recording: only topics present at startup will be recorded.
    #[arg(long)]
    no_discovery: bool,
    /// Time in ms to wait between querying available topics for recording.
    #[arg(short = 'p', long, default_value_t = 100)]
    polling_interval: i64,
    /// Ignore topics without a subscription.
    #[arg(long)]
    ignore_leaf_topics: bool,
    /// Path to a yaml file defining overrides of the QoS profile for specific topics.
    #[arg(long)]
    qos_profile_overrides_path: Option<PathBuf>,
    /// The rmw serialization format in which the messages are saved, defaults to the rmw currently in use.
    #[arg(short = 'f', long)]
    serialization_format: Option<String>,
    /// Maximum size in bytes before the bagfile will be split.
    #[arg(short = 'b', long, default_value_t = 0)]
    max_bag_size: i64,
    /// Maximum duration in seconds before the bagfile will be split.
    #[arg(short = 'd', long, default_value_t = 0)]
    max_bag_duration: i64,
    /// Maximum number of bag files to retain before deleting the oldest bagfile.
    #[arg(long, default_value_t = 0, allow_negative_numbers = true)]
    max_bag_files: i64,
    /// Maximum cache duration in seconds.
    #[arg(long, default_value_t = 0, allow_negative_numbers = true)]
    max_cache_duration: i64,
    /// Transient-local topics whose last messages are repeated in each new file.
    #[arg(long, num_args = 1.., value_name = "Topic[=Depth]")]
    repeat_transient_local: Vec<String>,
    /// Same, for every transient-local topic.
    #[arg(long, num_args = 0..=1, default_value_t = 0, default_missing_value = "1", value_name = "Depth", allow_negative_numbers = true)]
    repeat_all_transient_local: i64,
    /// Maximum rate (Hz) of the lost-message statistics.
    #[arg(long = "stats_max_publishing_rate", default_value_t = 1.0, allow_negative_numbers = true)]
    stats_max_publishing_rate: f64,
    /// Maximum size (in bytes) of messages to hold in each buffer of cache.
    #[arg(long, default_value_t = 100 * 1024 * 1024)]
    max_cache_size: i64,
    /// disables keyboard controls for recorder
    #[arg(long)]
    disable_keyboard_controls: bool,
    /// Start the recorder in a paused state.
    #[arg(long)]
    start_paused: bool,
    /// Use simulation time for message timestamps by subscribing to the /clock topic.
    #[arg(long)]
    use_sim_time: bool,
    /// Specify the recorder node name.
    #[arg(long, default_value = "rosbag2_recorder")]
    node_name: String,
    /// Space-delimited list of key=value pairs stored in the metadata custom_data.
    #[arg(long, num_args = 0.., value_name = "KEY=VALUE")]
    custom_data: Option<Vec<String>>,
    /// Enable snapshot mode.
    #[arg(long)]
    snapshot_mode: bool,
    /// Logging level.
    #[arg(long, default_value = "info", value_parser = ["debug", "info", "warn", "error", "fatal"])]
    log_level: String,
    /// Path to a yaml file defining storage specific configurations.
    #[arg(long)]
    storage_config_file: Option<PathBuf>,
    /// Select a preset configuration for the storage plugin.
    #[arg(long, default_value = "none")]
    storage_preset_profile: String,
    /// Number of files or messages that may be queued for compression before being dropped.
    #[arg(long, default_value_t = 1)]
    compression_queue_size: i64,
    /// Number of files or messages that may be compressed in parallel.
    #[arg(long, default_value_t = 0)]
    compression_threads: i64,
    /// Compression threads scheduling priority.
    #[arg(long, default_value_t = 0)]
    compression_threads_priority: i64,
    /// Choose mode of compression for the storage.
    #[arg(long, default_value = "none", value_parser = ["none", "file", "message"])]
    compression_mode: String,
    /// Choose the compression format/algorithm.
    #[arg(long, default_value = "", value_parser = ["", "zstd"], hide_default_value = true)]
    compression_format: String,
}

fn now_ns() -> i64 {
    SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos() as i64
}

/// `validate_parsed_arguments`; returns the error text.
fn validate(a: &RecordArgs, uri: &std::path::Path) -> Result<()> {
    let any = a.all || a.all_topics || a.all_services || a.all_actions || a.static_topics_path.is_some() || !a.actions.is_empty() || !a.services.is_empty() || !a.topics.is_empty() || !a.topic_types.is_empty() || !a.regex.is_empty();
    if !any {
        return Err(ros2bag_error(
            "Need to specify at least one option out of --all, --all-topics, --all-services, --services, --topics, --topic-types,--static-topics-path or --regex",
        ));
    }
    if !a.exclude_regex.is_empty() && !(a.all || a.all_topics || !a.topic_types.is_empty() || a.all_services || a.all_actions || !a.regex.is_empty()) {
        return Err(ros2bag_error("--exclude-regex argument requires either --all, --all-topics, --topic-types, --all-services, --all-actions or --regex"));
    }
    if !a.exclude_topics.is_empty() && !(a.all || a.all_topics || !a.topic_types.is_empty() || !a.regex.is_empty()) {
        return Err(ros2bag_error("--exclude-topics argument requires either --all, --all-topics, --topic-types or --regex"));
    }
    if !a.exclude_topic_types.is_empty() && !(a.all || a.all_topics || !a.topic_types.is_empty() || !a.regex.is_empty()) {
        return Err(ros2bag_error("--exclude-topic-types argument requires either --all, --all-topics or --regex"));
    }
    if !a.exclude_services.is_empty() && !(a.all || a.all_services || !a.regex.is_empty()) {
        return Err(ros2bag_error("--exclude-services argument requires either --all, --all-services or --regex"));
    }
    if !a.exclude_actions.is_empty() && !(a.all || a.all_actions || !a.regex.is_empty()) {
        return Err(ros2bag_error("--exclude-actions argument requires either --all, --all-actions or --regex"));
    }
    if (a.all || a.all_services) && !a.services.is_empty() {
        ros2bag_warn("--all or --all-services will override --services");
    }
    if (a.all || a.all_topics) && !a.topics.is_empty() {
        ros2bag_warn("--all or --all-topics will override --topics");
    }
    if (a.all || a.all_actions) && !a.actions.is_empty() {
        ros2bag_warn("--all or --all-actions will override --actions");
    }
    if (a.all || a.all_topics || a.all_services || a.all_actions) && !a.regex.is_empty() {
        ros2bag_warn("--all, --all-topics --all-services or --all-actions will override --regex");
    }
    if uri.is_dir() {
        return Err(ros2bag_error(&format!("Output folder '{}' already exists.", uri.display())));
    }
    if a.use_sim_time && a.no_discovery {
        return Err(ros2bag_error(
            "--use-sim-time and --no-discovery both set, but are incompatible settings. The /clock topic needs to be discovered to record with sim time.",
        ));
    }
    if !a.compression_format.is_empty() && a.compression_mode == "none" {
        return Err(ros2bag_error("Invalid choice: Cannot specify compression format without a compression mode."));
    }
    if a.compression_queue_size < 0 {
        return Err(ros2bag_error("Compression queue size must be at least 0."));
    }
    if !(0.0..=1000.0).contains(&a.stats_max_publishing_rate) {
        return Err(ros2bag_error("stats_max_publishing_rate must be between 0 and 1000."));
    }
    let u32_max = i64::from(u32::MAX);
    if a.max_cache_size < 0 {
        return Err(ros2bag_error("max_cache_size must be a non-negative integer."));
    }
    if a.max_cache_size > u32_max {
        return Err(ros2bag_error("max_cache_size must not exceed 4294967295 bytes (~4 GiB, uint32_t max)."));
    }
    if a.max_cache_duration < 0 {
        return Err(ros2bag_error("max_cache_duration must be a non-negative integer."));
    }
    if a.max_cache_duration > u32_max {
        return Err(ros2bag_error("max_cache_duration must not exceed 4294967295 seconds (~136 years, uint32_t max)."));
    }
    if a.snapshot_mode && a.max_cache_duration == 0 && a.max_cache_size == 0 {
        return Err(ros2bag_error("In snapshot mode, either the max_cache_duration or max_cache_size shall not be set to zero."));
    }
    if a.repeat_all_transient_local < 0 {
        return Err(ros2bag_error("--repeat-all-transient-local depth must be a non-negative integer."));
    }
    repeat_topics(&a.repeat_transient_local).map_err(|e| ros2bag_error(&e))?;
    Ok(())
}

/// `parse_repeat_transient_local_topics`: `<topic>[=<depth>]`.
fn repeat_topics(values: &[String]) -> std::result::Result<Vec<(String, usize)>, String> {
    let mut out: Vec<(String, usize)> = vec![];
    for v in values {
        let (topic, depth) = v.split_once('=').unwrap_or((v, "1"));
        if topic.is_empty() {
            return Err(format!("Invalid value for --repeat-transient-local: \"{v}\". Topic name must not be empty."));
        }
        if depth.is_empty() {
            return Err(format!("Invalid value for --repeat-transient-local: \"{v}\". Expected format <topic> or <topic>=<depth>."));
        }
        let Ok(depth) = depth.trim().parse::<i64>() else {
            return Err(format!("Invalid depth for --repeat-transient-local: \"{v}\". Depth must be a positive integer."));
        };
        if depth <= 0 {
            return Err(format!("Invalid depth for --repeat-transient-local: \"{v}\". Depth must be greater than 0."));
        }
        out.retain(|(t, _)| t != topic);
        out.push((topic.to_string(), depth as usize));
    }
    Ok(out)
}

/// `static_topics_and_types_list` of `--static-topics-path`.
fn static_topics(path: Option<&PathBuf>) -> Result<Vec<(String, String)>> {
    let Some(p) = path else { return Ok(vec![]) };
    let text = std::fs::read_to_string(p).map_err(|e| anyhow!("{}: {e}", p.display()))?;
    let docs = rost2_core::yaml11::load(&text).map_err(|e| anyhow!("{}: {e}", p.display()))?;
    let list = docs.first().and_then(|d| d["static_topics_and_types_list"].as_vec().cloned());
    let list = list.ok_or_else(|| anyhow!("{}: no static_topics_and_types_list", p.display()))?;
    list.iter()
        .map(|e| match (e[0].as_str(), e[1].as_str()) {
            (Some(t), Some(ty)) => Ok((names::expand(t), ty.to_string())),
            _ => Err(anyhow!("{}: expected [topic, type] entries", p.display())),
        })
        .collect()
}

struct GraphAdapter<'a>(&'a Graph);

impl GraphView for GraphAdapter<'_> {
    fn has_publishers(&self, topic: &str) -> bool {
        !self.0.topic_endpoints(topic, Kind::Writer).is_empty()
    }
    fn has_subscriptions(&self, topic: &str) -> bool {
        !self.0.topic_endpoints(topic, Kind::Reader).is_empty()
    }
}

/// `Rosbag2QoS::adapt_request_to_offers`.
fn adapt_request_to_offers(topic: &str, offers: &[Qos]) -> Qos {
    let mut q = Qos { depth: RECORD_QUEUE_DEPTH, ..Qos::default() };
    if offers.is_empty() {
        return Qos { depth: 10, ..Qos::default() };
    }
    let max_depth = offers.iter().map(|o| o.depth).max().unwrap_or(0);
    if max_depth > 1 {
        q.history = Hist::KeepLast;
        q.depth = max_depth.max(RECORD_QUEUE_DEPTH);
    }
    let reliable = offers.iter().filter(|o| o.reliability == Rel::Reliable).count();
    if reliable == offers.len() {
        q.reliability = Rel::Reliable;
    } else {
        if reliable > 0 {
            log::warn(
                "rosbag2_storage",
                &format!(
                    "Some, but not all, publishers on topic \"{topic}\" are offering RMW_QOS_POLICY_RELIABILITY_RELIABLE. Falling back to RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT as it will connect to all publishers. Some messages from Reliable publishers could be dropped."
                ),
            );
        }
        q.reliability = Rel::BestEffort;
    }
    let tl = offers.iter().filter(|o| o.durability == Dur::TransientLocal).count();
    if tl == offers.len() {
        q.durability = Dur::TransientLocal;
    } else {
        if tl > 0 {
            log::warn(
                "rosbag2_storage",
                &format!(
                    "Some, but not all, publishers on topic \"{topic}\" are offering RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL. Falling back to RMW_QOS_POLICY_DURABILITY_VOLATILE as it will connect to all publishers. Previously-published latched messages will not be retrieved."
                ),
            );
        }
        q.durability = Dur::Volatile;
    }
    q
}

/// The recorder's control services (`~/pause`, ...).
struct Services {
    node: Option<crate::node::RosNode>,
}

impl Services {
    /// The `rosbag2_recorder` node (announced before any other entity).
    fn create(ctx: &Ctx, node: &str, snapshot: bool, use_sim_time: bool) -> Services {
        let (ns, name) = names::split_fqn(node);
        let opts = crate::node::NodeOptions { parameter_event_publisher: false, use_sim_time };
        let mut n = match crate::node::RosNode::new(ctx, &ns, &name, opts) {
            Ok(n) => n,
            Err(e) => {
                log::warn(lg(), &format!("failed to create node {node}: {e:#}"));
                return Services { node: None };
            }
        };
        let mut list: Vec<(&'static str, &str)> = vec![];
        if snapshot {
            list.push(("snapshot", "Snapshot"));
        }
        list.extend([
            ("split_bagfile", "SplitBagfile"),
            ("start_discovery", "StartDiscovery"),
            ("stop_discovery", "StopDiscovery"),
            ("is_discovery_running", "IsDiscoveryRunning"),
            ("record", "Record"),
            ("stop", "Stop"),
            ("pause", "Pause"),
            ("resume", "Resume"),
            ("is_paused", "IsPaused"),
        ]);
        for (name, ty) in list {
            n.add_service(ctx, name, &format!("rosbag2_interfaces/srv/{ty}"));
        }
        Services { node: Some(n) }
    }
}

struct Recorder<'a> {
    ctx: &'a Ctx,
    a: RecordArgs,
    uri: PathBuf,
    node_fqn: String,
    filter: TopicFilter,
    overrides: Vec<(String, OfferedQos)>,
    static_topics: Vec<(String, String)>,
    writer: Option<SequentialWriter>,
    subs: Vec<(Arc<str>, Subscription)>,
    /// Topics whose publishers were asked for the type's definition.
    asked: std::cell::RefCell<std::collections::HashSet<String>>,
    paused: bool,
    discovery_running: bool,
    in_recording: bool,
    clock_sub: Option<Subscription>,
    sim_now: Option<i64>,
    split_pub: Option<Publication>,
    /// `--repeat-transient-local`, extended by `--repeat-all-transient-local`.
    repeat: Vec<(String, usize)>,
    /// `events/rosbag2_messages_lost`: advertised like rosbag2 does.
    _lost_pub: Option<Publication>,
    /// `DelayedActionTaskRunner`: requests for a later node time.
    tasks: Vec<(i64, Task)>,
    /// Last (publish, receive) times by topic; "" is any topic.
    last_seen: std::collections::HashMap<String, (i64, i64)>,
    pending_resume: Option<Pending>,
    pending_split: Option<Pending>,
}

/// A control request scheduled for later.
enum Task {
    Record(String),
    Resume,
    Split,
}

/// A resume/split waiting for a message stamped `time_ns` or later.
struct Pending {
    topic: String,
    time_ns: i64,
    by_receive_time: bool,
}

impl Pending {
    fn due(&self, topic: &str, publish: i64, receive: i64) -> bool {
        (self.topic.is_empty() || self.topic == topic) && if self.by_receive_time { receive } else { publish } >= self.time_ns
    }
}

fn seconds(ns: i64) -> f64 {
    ns as f64 / 1e9
}

/// `{int32 return_code, string error_string}`.
pub fn status(code: i32, error: &str) -> Vec<u8> {
    Cdr::new().i32(code).string(error).finish()
}

impl Recorder<'_> {
    fn writer_options(&self, uri: &std::path::Path) -> WriterOptions {
        let a = &self.a;
        let mut w = WriterOptions::new(uri, &a.storage);
        w.storage.preset_profile = a.storage_preset_profile.clone();
        w.storage.config_file = a.storage_config_file.clone();
        w.max_bagfile_size = a.max_bag_size.max(0) as u64;
        w.max_bagfile_duration = a.max_bag_duration.max(0) as u64;
        w.max_cache_size = a.max_cache_size.max(0) as u64;
        w.max_cache_duration = a.max_cache_duration.max(0) as u64;
        w.max_bag_files = a.max_bag_files.max(0) as u64;
        w.snapshot_mode = a.snapshot_mode;
        w.custom_data = custom_data(&a.custom_data);
        w.compression_mode = CompressionMode::parse(&a.compression_mode);
        w.compression_format = a.compression_format.clone();
        w
    }

    fn now(&self) -> i64 {
        if self.a.use_sim_time { self.sim_now.unwrap_or(0) } else { now_ns() }
    }

    fn start(&mut self, uri: PathBuf) -> Result<()> {
        log::info(lg(), &format!("Starting recording to '{}'", uri.display()));
        let uri = free_directory(uri);
        log::warn(lg(), "No input serialization format specified, using default rmw serialization format: 'cdr'.");
        let w = SequentialWriter::open(self.writer_options(&uri))?;
        self.writer = Some(w);
        self.uri = uri;
        self.subs.clear();
        if !self.static_topics.is_empty() {
            let g = self.ctx.live_graph()?;
            for (topic, ty) in self.static_topics.clone() {
                self.subscribe(&g, &topic, &ty)?;
            }
        }
        if !self.a.use_sim_time {
            self.discover()?;
        }
        if !self.a.no_discovery {
            self.discovery_running = true;
            log::info(lg(), "Listening for topics...");
        }
        if self.paused {
            if !self.a.disable_keyboard_controls {
                log::info(lg(), "Wait for recording: Press SPACE to start.");
            }
        } else {
            log::info(lg(), "Recording...");
        }
        if self.discovery_running {
            log::info(lg(), "Topics discovery started.");
            if self.a.use_sim_time {
                log::info(lg(), "use_sim_time set, waiting for /clock before starting recording...");
            }
        }
        self.in_recording = true;
        Ok(())
    }

    fn has_sub(&self, topic: &str) -> bool {
        self.subs.iter().any(|(t, _)| &**t == topic)
    }

    /// Subscribe to every requested/available topic not subscribed yet.
    fn discover(&mut self) -> Result<()> {
        // (Subscribing from a warm daemon's graph before our own participant
        // has discovered the publishers starts sooner, but then the reader
        // exists before the match and receives the publishers' history as
        // one burst; rosbag2 does not, so subscriptions follow our own graph.)
        let g = self.ctx.live_graph()?;
        let reg = self.ctx.registry();
        let known = |ty: &str| {
            let pkg = ty.split('/').next().unwrap_or("");
            reg.index.package_prefix(pkg).is_some() || reg.resolve(ty).is_ok()
        };
        for (topic, types) in g.topics(true) {
            if self.has_sub(&topic) {
                continue;
            }
            let types: Vec<&String> = types.iter().collect();
            if types.len() != 1 {
                if types.len() > 1 && self.filter.take(&topic, types[0], Some(&GraphAdapter(&g)), &known) {
                    log::error("rosbag2_transport", &format!("Topic '{topic}' has more than one type associated. Only topics with one type are supported"));
                }
                continue;
            }
            let ty = types[0].clone();
            // Without any ROS install the type's definition comes from the
            // publisher. With one, unknown types are skipped as rosbag2 does.
            let known_or_learned = |ty: &str| {
                known(ty)
                    || (reg.index.prefixes.is_empty()
                        && self.asked.borrow_mut().insert(topic.clone())
                        && crate::remote_types::schema_for_topic(self.ctx, &GraphOpts::default(), &topic, ty).is_ok())
            };
            if !self.filter.take(&topic, &ty, Some(&GraphAdapter(&g)), &known_or_learned) {
                continue;
            }
            self.subscribe(&g, &topic, &ty)?;
        }
        Ok(())
    }

    fn subscribe(&mut self, g: &Graph, topic: &str, ty: &str) -> Result<()> {
        let pubs = g.topic_endpoints(topic, Kind::Writer);
        let offers: Vec<Qos> = pubs.iter().map(|e| e.qos).collect();
        let mut hashes = pubs.iter().filter_map(|e| e.type_hash.clone()).filter(|h| !h.is_empty());
        let type_hash = match hashes.next() {
            Some(first) => {
                if hashes.all(|h| h == first) {
                    first
                } else {
                    log::warn("rosbag2_transport", &format!("type description hashes for topic type '{ty}' conflict"));
                    String::new()
                }
            }
            None => String::new(),
        };
        let meta = TopicMeta {
            name: topic.to_string(),
            type_name: ty.to_string(),
            serialization_format: "cdr".into(),
            offered_qos: offers.iter().map(to_offered).collect(),
            type_hash: type_hash.clone(),
        };
        // All topics of an action carry the action's definition; the status and
        // cancel types do not name it, so ask the action's other topics.
        let action_type = rost2_bag::action::parse_topic(topic, ty).and_then(|(name, _)| {
            let known = |t: &str| Some(rost2_bag::action::action_type(t)).filter(|a| !a.is_empty()).map(str::to_string);
            known(ty).or_else(|| {
                rost2_bag::action::Interface::ALL.into_iter().find_map(|i| g.topic_types(&i.topic(&name)).iter().find_map(|t| known(t)))
            })
        });
        let def_type = match action_type {
            Some(a) => a,
            None if service_event::is_service_event_topic(topic, ty) => service_event::service_type(ty),
            None => ty.to_string(),
        };
        let mut def = rost2_bag::schema::message_definition(self.ctx.registry(), &def_type);
        if def.text.is_empty() || def.encoding.is_empty() || def.encoding == "unknown" {
            log::warn(
                "rosbag2_cpp",
                &format!("Message definition for topic '{topic}' with type '{def_type}' not found. Message definition will be left empty in bag."),
            );
            def = MessageDefinition::empty_for(ty);
        }
        def.type_hash = type_hash;
        let qos = match self.overrides.iter().find(|(t, _)| t == topic) {
            Some((_, o)) => {
                log::info(lg(), &format!("Overriding subscription profile for {topic}"));
                from_offered(o)
            }
            None => adapt_request_to_offers(topic, &offers),
        };
        if self.a.repeat_all_transient_local > 0 && !self.repeat.iter().any(|(t, _)| t == topic) {
            if offers.is_empty() {
                log::warn(
                    lg(),
                    &format!(
                        "No publishers found for topic '{topic}', cannot determine if it is transient-local. Use --repeat-transient-local to explicitly specify this topic."
                    ),
                );
            } else if offers.iter().any(|o| o.durability == Dur::TransientLocal) {
                self.repeat.push((topic.to_string(), self.a.repeat_all_transient_local as usize));
            }
        }
        let repeat = self.repeat.iter().find(|(t, _)| t == topic).map(|(_, d)| *d);
        let w = self.writer.as_mut().ok_or_else(|| anyhow!("Bag is not open"))?;
        w.create_topic(&meta, &def)?;
        if let Some(depth) = repeat {
            w.repeat_topic(topic, depth);
        }
        match self.ctx.subscribe(topic, ty, &qos) {
            Ok(sub) => {
                self.subs.push((Arc::from(topic), sub));
                let note = repeat.map(|d| format!(" (repeat-transient-local, depth={d})")).unwrap_or_default();
                log::info(lg(), &format!("Subscribed to topic '{topic}'{note}"));
            }
            Err(e) => {
                let _ = w.remove_topic(topic);
                log::warn(lg(), &format!("failed to subscribe to '{topic}': {e:#}"));
            }
        }
        Ok(())
    }

    fn stop_discovery(&mut self) {
        if self.discovery_running {
            self.discovery_running = false;
            log::info(lg(), "Topics discovery stopped.");
        }
    }

    fn pause(&mut self) {
        if !self.paused {
            self.paused = true;
            log::info(lg(), "Pausing recording.");
        }
    }

    /// rosbag2 swapped the two messages of `resume()`: actually resuming is
    /// silent (debug), resuming a running recorder is announced.
    fn resume(&mut self) {
        if std::mem::replace(&mut self.paused, false) {
            log::debug(lg(), "Already in the recording.");
        } else {
            log::info(lg(), "Resuming recording.");
        }
    }

    fn run_task(&mut self, task: Task) {
        match task {
            Task::Resume => self.resume(),
            Task::Record(uri) => {
                if let Err(e) = self.record_uri(&uri) {
                    log::error(lg(), &format!("Error starting on Record request: {e:#}"));
                }
            }
            Task::Split => {
                if let Err(e) = self.split_if_recording() {
                    log::error(lg(), &format!("Error during 'SplitBagfile' request: {e:#}"));
                }
            }
        }
    }

    fn run_due_tasks(&mut self) {
        let now = self.now();
        while let Some(i) = (0..self.tasks.len()).filter(|i| self.tasks[*i].0 <= now).min_by_key(|i| self.tasks[*i].0) {
            let (_, task) = self.tasks.remove(i);
            self.run_task(task);
        }
    }

    fn schedule(&mut self, at: i64, task: Task, description: &str) {
        self.tasks.push((at, task));
        log::info(lg(), &format!("Scheduled '{description}' for {:.9} seconds", seconds(at)));
    }

    /// `Recorder::record(uri)`; false when already recording.
    fn record_uri(&mut self, uri: &str) -> Result<bool> {
        if self.in_recording {
            log::warn(lg(), "Called Recorder::record(uri) while already in recording, dismissing request.");
            return Ok(false);
        }
        let uri = if uri.is_empty() { self.uri.clone() } else { PathBuf::from(uri) };
        self.start(uri)?;
        Ok(true)
    }

    fn split_if_recording(&mut self) -> Result<bool> {
        if !self.in_recording {
            log::warn(lg(), "Received SplitBagfile request while not in recording. Ignoring request.");
            return Ok(false);
        }
        self.split()?;
        Ok(true)
    }

    fn split_now(&mut self) -> Vec<u8> {
        match self.split_if_recording() {
            Ok(true) => status(0, ""),
            Ok(false) => status(1, "Called 'SplitBagfile' request while not in recording. Request ignored."),
            Err(e) => {
                log::error(lg(), &format!("Error during 'SplitBagfile' request: {e:#}"));
                status(4, &format!("{e:#}"))
            }
        }
    }

    fn act(&mut self, resume: bool) -> Vec<u8> {
        if resume {
            self.resume();
            status(0, "")
        } else {
            self.split_now()
        }
    }

    /// `~/resume` and `~/split_bagfile`: `{Time time, int32 mode, string
    /// tracking_topic_name}`, now, at a node time, or once a message with a
    /// later publish/receive stamp arrives.
    fn timed_request(&mut self, resume: bool, req: &[u8]) -> Vec<u8> {
        let mut r = CdrIn::new(req);
        let at = r.time_ns().filter(|t| *t != 0);
        let mode = r.i32().unwrap_or(0);
        let topic = r.string().unwrap_or_default();
        let (what, field, service, verb) = if resume { ("resume", "tracking", "Resume", "Resuming now.") } else { ("split", "split", "SplitBagfile", "Splitting immediately.") };
        // RETURN_CODE_INVALID_*: Resume 1/2, SplitBagfile 2/3.
        let base = if resume { 1 } else { 2 };
        if !(0..=2).contains(&mode) {
            log::error(lg(), &format!("Invalid {what}_mode {mode} for {service} request."));
            return status(base, &format!("Invalid {what}_mode for {service} request."));
        }
        if mode == 0 {
            return match at {
                Some(t) if t > self.now() => {
                    if resume {
                        self.schedule(t, Task::Resume, "Resume recording");
                    } else {
                        self.schedule(t, Task::Split, "Split bag file");
                    }
                    status(0, "")
                }
                _ => self.act(resume),
            };
        }
        let topic = if topic.is_empty() {
            topic
        } else {
            match expand_topic(&topic, &self.node_fqn) {
                Ok(t) => t,
                Err(e) => {
                    log::error(lg(), &format!("Invalid {field} topic name '{topic}' for {service} request: {e}"));
                    return status(base + 1, &format!("Invalid tracking_topic_name for {service} request."));
                }
            }
        };
        let Some(at) = at else { return self.act(resume) };
        let on = if topic.is_empty() { String::new() } else { format!(" on '{topic}' topic") };
        let by_receive_time = mode == 2;
        let (publish, receive) = self.last_seen.get(&topic).copied().unwrap_or((0, 0));
        if (if by_receive_time { receive } else { publish }) >= at {
            log::info(lg(), &format!("Timestamp-based {what} request{on} already due (req={:.9} s). {verb}", seconds(at)));
            return self.act(resume);
        }
        let slot = if resume { &mut self.pending_resume } else { &mut self.pending_split };
        if let Some(old) = slot {
            log::warn(lg(), &format!("Overriding pending {what} request ({:.9} s) with newer request ({:.9} s).", seconds(old.time_ns), seconds(at)));
        }
        *slot = Some(Pending { topic, time_ns: at, by_receive_time });
        let stamps = if by_receive_time { "receive" } else { "publish" };
        log::info(lg(), &format!("Scheduled timestamp-based {what} at {:.9} seconds using {stamps} timestamps{on}.", seconds(at)));
        status(0, "")
    }

    fn toggle(&mut self) {
        if self.paused {
            self.paused = false;
            log::info(lg(), "Resuming recording.");
        } else {
            self.paused = true;
            log::info(lg(), "Pausing recording.");
        }
    }

    fn stop(&mut self) -> Result<()> {
        if !self.in_recording {
            return Ok(());
        }
        self.stop_discovery();
        self.paused = true;
        self.subs.clear();
        if let Some(w) = self.writer.take() {
            if self.a.max_cache_size > 0 || self.a.max_cache_duration > 0 {
                log::info("rosbag2_cpp", "Writing remaining messages from cache to the bag. It may take a while");
            }
            let base = w.base().to_path_buf();
            let meta = w.close()?;
            // Closing the last file is announced as a split without successor.
            if let Some(f) = meta.relative_file_paths.last() {
                self.publish_split(&base.join(f), std::path::Path::new(""));
            }
        }
        self.pending_split = None;
        self.pending_resume = None;
        self.last_seen.clear();
        self.in_recording = false;
        log::info(lg(), "Recording stopped");
        Ok(())
    }

    fn publish_split(&mut self, closed: &std::path::Path, opened: &std::path::Path) {
        let Some(p) = &self.split_pub else { return };
        let msg = Cdr::new().string(&closed.to_string_lossy()).string(&opened.to_string_lossy()).string(&self.node_fqn).finish();
        let _ = p.publish(msg);
    }

    fn split(&mut self) -> Result<()> {
        let Some(w) = self.writer.as_mut() else { return Ok(()) };
        if self.a.max_cache_size > 0 || self.a.max_cache_duration > 0 {
            log::info("rosbag2_cpp", "Writing remaining messages from cache to the bag. It may take a while");
        }
        w.split()?;
        for (closed, opened) in w.take_splits() {
            self.publish_split(&closed, &opened);
        }
        Ok(())
    }

    /// Drain all subscriptions into the bag. Returns true if anything was read.
    fn poll_messages(&mut self) -> Result<bool> {
        let mut got = false;
        if let Some(c) = self.clock_sub.as_mut() {
            while let Some(s) = c.try_next() {
                let mut r = CdrIn::new(&s.data);
                if let Some(t) = r.time_ns() {
                    if self.sim_now.is_none() {
                        log::info(lg(), "Sim time /clock found, starting recording.");
                    }
                    self.sim_now = Some(t);
                }
            }
        }
        let now = self.now();
        let sim_waiting = self.a.use_sim_time && self.sim_now.is_none();
        let Some(w) = self.writer.as_mut() else { return Ok(false) };
        for (topic, sub) in self.subs.iter_mut() {
            while let Some(sample) = sub.try_next() {
                got = true;
                let recv = if self.a.use_sim_time { now } else { now_ns() };
                let send = sample.source_timestamp.map(|n| n as i64).unwrap_or(0);
                self.last_seen.insert(String::new(), (send, recv));
                match self.last_seen.get_mut(&**topic) {
                    Some(t) => *t = (send, recv),
                    None => drop(self.last_seen.insert(topic.to_string(), (send, recv))),
                }
                if self.pending_resume.as_ref().is_some_and(|p| p.due(topic, send, recv)) {
                    self.pending_resume = None;
                    if !std::mem::replace(&mut self.paused, false) {
                        log::info(lg(), "Resuming recording.");
                    }
                }
                if self.paused || sim_waiting {
                    continue;
                }
                w.write(RawMessage { topic: topic.clone(), recv_ns: recv, send_ns: send, data: sample.data })?;
                if self.pending_split.as_ref().is_some_and(|p| p.due(topic, send, recv)) {
                    self.pending_split = None;
                    self.tasks.push((now, Task::Split));
                    log::info(lg(), &format!("Scheduled 'Split bag file' for {:.9} seconds", seconds(now)));
                }
            }
        }
        for (c, o) in w.take_splits() {
            self.publish_split(&c, &o);
        }
        Ok(got)
    }

    fn handle_services(&mut self, services: &mut Services) -> Result<()> {
        let Some(node) = services.node.as_mut() else { return Ok(()) };
        let requests = node.poll(self.ctx);
        for crate::node::Request { service, payload: req, reply_to: to } in requests {
            let name = service.as_str();
            let reply = match name {
                "pause" => {
                    self.pause();
                    Cdr::empty()
                }
                "resume" => self.timed_request(true, &req),
                "is_paused" => Cdr::new().bool(self.paused).finish(),
                "split_bagfile" => self.timed_request(false, &req),
                "snapshot" => {
                    let ok = match self.writer.as_mut() {
                        Some(w) => {
                            let r = w.take_snapshot();
                            for (closed, opened) in w.take_splits() {
                                self.publish_split(&closed, &opened);
                            }
                            match r {
                                Ok(ok) => ok,
                                Err(e) => {
                                    log::error(lg(), &format!("Error during Snapshot request: {e:#}"));
                                    false
                                }
                            }
                        }
                        None => {
                            log::warn(lg(), "Received Snapshot request while not in recording. Ignoring request.");
                            false
                        }
                    };
                    Cdr::new().bool(ok).finish()
                }
                "start_discovery" => {
                    if !self.in_recording {
                        log::warn(lg(), "Received StartDiscovery request while not in recording. Ignoring request.");
                        status(1, "Recorder is not currently recording.")
                    } else if self.discovery_running {
                        log::warn(lg(), "Received StartDiscovery request while discovery is already running. Ignoring request.");
                        status(1, "Discovery is already running.")
                    } else {
                        self.discovery_running = true;
                        log::info(lg(), "Topics discovery started.");
                        status(0, "")
                    }
                }
                "stop_discovery" => {
                    if self.discovery_running {
                        self.stop_discovery();
                        status(0, "")
                    } else {
                        log::warn(lg(), "Received StopDiscovery request while discovery is not running. Ignoring request.");
                        status(1, "Discovery is not running.")
                    }
                }
                "is_discovery_running" => Cdr::new().bool(self.discovery_running).finish(),
                "record" => {
                    let mut r = CdrIn::new(&req);
                    let uri = r.string().unwrap_or_default();
                    match r.time_ns().filter(|t| *t > self.now()) {
                        Some(t) => {
                            self.schedule(t, Task::Record(uri), "Start recording");
                            status(0, "")
                        }
                        None => match self.record_uri(&uri) {
                            Ok(true) => status(0, ""),
                            Ok(false) => status(1, "Called record(uri) while already in recording."),
                            Err(e) => {
                                log::error(lg(), &format!("Error starting on 'Record' request: {e:#}"));
                                status(1, &format!("{e:#}"))
                            }
                        },
                    }
                }
                "stop" => {
                    if !self.in_recording {
                        log::warn(lg(), "Received Stop request while not in recording. Ignoring request.");
                        status(1, "Recorder is already stopped.")
                    } else {
                        match self.stop() {
                            Ok(()) => status(0, ""),
                            Err(e) => {
                                log::error(lg(), &format!("Error during Stop request: {e:#}"));
                                status(1, &format!("{e:#}"))
                            }
                        }
                    }
                }
                _ => Cdr::empty(),
            };
            if let Some(n) = services.node.as_ref() {
                n.reply(name, to, reply);
            }
        }
        Ok(())
    }
}

/// `rclcpp::expand_topic_or_service_name` for a request's topic.
fn expand_topic(topic: &str, node_fqn: &str) -> std::result::Result<String, String> {
    let full = match topic.strip_prefix('~') {
        Some(rest) => format!("{node_fqn}{rest}"),
        None => names::expand(topic),
    };
    let ok = |t: &str| !t.is_empty() && !t.starts_with(|c: char| c.is_ascii_digit()) && t.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
    if full.trim_start_matches('/').split('/').all(ok) { Ok(full) } else { Err(format!("Invalid topic name: '{topic}'")) }
}

/// An existing bag directory is not reused: `<uri>(1)`, `<uri>(2)`, ...
fn free_directory(uri: PathBuf) -> PathBuf {
    if !uri.is_dir() {
        return uri;
    }
    log::warn(lg(), &format!("Bag directory '{}' already exists.", uri.display()));
    let new = (1u64..).map(|i| PathBuf::from(format!("{}({i})", uri.display()))).find(|p| !p.exists()).expect("a free name");
    log::warn(lg(), &format!("Changing bag directory to '{}'.", new.display()));
    new
}

/// `--custom-data KEY=VALUE ...` like the Python dict comprehension (later
/// keys override, `a=b=c` keeps `b`), stored in rosbag2's map order.
fn custom_data(pairs: &Option<Vec<String>>) -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = vec![];
    for p in pairs.iter().flatten() {
        let parts: Vec<&str> = p.split('=').collect();
        let k = parts[0].to_string();
        let v = parts.get(1).map(|s| s.to_string()).unwrap_or_default();
        match out.iter_mut().find(|(ek, _)| *ek == k) {
            Some(e) => e.1 = v,
            None => out.push((k, v)),
        }
    }
    // std::unordered_map (libstdc++) iterates newest-first.
    out.reverse();
    out
}

pub fn record(ctx: &Ctx, a: RecordArgs) -> Result<i32> {
    if let Some(r) = readable_file("record", "--qos-profile-overrides-path", &a.qos_profile_overrides_path) {
        return r;
    }
    if let Some(r) = readable_file("record", "--static-topics-path", &a.static_topics_path) {
        return r;
    }
    if let Some(r) = readable_file("record", "--storage-config-file", &a.storage_config_file) {
        return r;
    }
    if let Some(f) = &a.serialization_format {
        return usage_error("record", &format!("argument -f/--serialization-format: invalid choice: '{f}' (choose from )"));
    }
    let presets: &[&str] = if a.storage == "sqlite3" { &["none", "resilient"] } else { &["none", "fastwrite", "zstd_fast", "zstd_small"] };
    if !presets.contains(&a.storage_preset_profile.as_str()) {
        let choices = presets.iter().map(|p| format!("'{p}'")).collect::<Vec<_>>().join(", ");
        return usage_error("record", &format!("argument --storage-preset-profile: invalid choice: '{}' (choose from {choices})", a.storage_preset_profile));
    }
    let uri = a.output.clone().unwrap_or_else(|| PathBuf::from(format!("rosbag2_{}", rost2_bag::info::local_stamp_for_name(now_ns()))));
    validate(&a, &uri)?;
    let overrides = qos_overrides(a.qos_profile_overrides_path.as_ref())?;
    set_log_level(&a.log_level);
    let node_fqn = names::expand(&a.node_name);
    let _ = LOGGER_NAME.set(node_fqn.trim_start_matches('/').replace('/', "."));
    let expand = |v: &[String]| -> Vec<String> { v.iter().map(|t| names::expand(t)).collect() };
    let static_topics = static_topics(a.static_topics_path.as_ref())?;
    let filter = RecordFilter {
        all_topics: a.all_topics || a.all,
        all_services: a.all_services || a.all,
        all_actions: a.all_actions || a.all,
        action_interfaces: rost2_bag::action::interface_topics(&expand(&a.actions)),
        exclude_action_interfaces: rost2_bag::action::interface_topics(&expand(&a.exclude_actions)),
        static_topics: static_topics.iter().map(|(t, _)| t.clone()).collect(),
        topics: expand(&a.topics),
        topic_types: a.topic_types.clone(),
        services: a.services.iter().map(|s| service_event::event_topic(&names::expand(s))).collect(),
        exclude_topics: expand(&a.exclude_topics),
        exclude_topic_types: a.exclude_topic_types.clone(),
        exclude_service_events: a.exclude_services.iter().map(|s| service_event::event_topic(&names::expand(s))).collect(),
        regex: a.regex.clone(),
        exclude_regex: a.exclude_regex.clone(),
        include_hidden_topics: a.include_hidden_topics,
        include_unpublished_topics: a.include_unpublished_topics,
        ignore_leaf_topics: a.ignore_leaf_topics,
    };
    let filter = TopicFilter::new(filter).map_err(|e| anyhow!("{e}"))?;
    let overrides: Vec<(String, OfferedQos)> = overrides.into_iter().map(|(t, q)| (names::expand(&t), q)).collect();

    let keyboard = if a.disable_keyboard_controls { None } else { Keyboard::start() };
    if !a.disable_keyboard_controls {
        log::info(lg(), &format!("Press {} for pausing/resuming", Key::Space.name()));
    }
    log::info(lg(), "Event publisher thread: Started");
    // Open the middleware before creating the bag, so a missing router fails
    // without leaving an empty bag behind.
    let _ = ctx.live_graph()?;
    let mut services = Services::create(ctx, &node_fqn, a.snapshot_mode, a.use_sim_time);
    let split_pub = ctx.publisher("/events/write_split", "rosbag2_interfaces/msg/WriteSplitEvent", &Qos::default()).ok();
    let lost_pub = ctx.publisher("/events/rosbag2_messages_lost", "rosbag2_interfaces/msg/MessagesLostEvent", &Qos::default()).ok();
    let clock_sub = if a.use_sim_time {
        Some(ctx.subscribe("/clock", "rosgraph_msgs/msg/Clock", &Qos { reliability: Rel::BestEffort, depth: 1, ..Qos::default() })?)
    } else {
        None
    };
    let stop = Arc::new(AtomicBool::new(false));
    {
        let s = stop.clone();
        crate::quit::stop_on_sigterm(stop.clone());
        ctrlc::set_handler(move || s.store(true, Ordering::SeqCst)).map_err(|e| anyhow!("{e}"))?;
    }
    let paused = a.start_paused;
    let repeat = repeat_topics(&a.repeat_transient_local).map_err(|e| ros2bag_error(&e))?;
    let repeat = repeat.into_iter().map(|(t, d)| (names::expand(&t), d)).collect();
    let mut rec = Recorder {
        ctx,
        a,
        uri: uri.clone(),
        node_fqn,
        filter,
        overrides,
        static_topics,
        writer: None,
        subs: vec![],
        asked: Default::default(),
        paused,
        discovery_running: false,
        in_recording: false,
        clock_sub,
        sim_now: None,
        split_pub,
        _lost_pub: lost_pub,
        repeat,
        tasks: vec![],
        last_seen: Default::default(),
        pending_resume: None,
        pending_split: None,
    };
    let result = run_loop(&mut rec, &mut services, keyboard.as_ref(), &stop, uri);
    let stopped = rec.stop();
    ctx.retract_node();
    log::info(lg(), "Event publisher thread: Exited");
    drop(keyboard);
    // Remove the bag directory if nothing was created in it.
    if rec.uri.is_dir() && std::fs::read_dir(&rec.uri).map(|mut d| d.next().is_none()).unwrap_or(false) {
        let _ = std::fs::remove_dir(&rec.uri);
    }
    result?;
    stopped?;
    Ok(0)
}

fn run_loop(rec: &mut Recorder, services: &mut Services, keyboard: Option<&Keyboard>, stop: &AtomicBool, uri: PathBuf) -> Result<()> {
    rec.start(uri)?;
    let poll = Duration::from_millis(rec.a.polling_interval.max(1) as u64);
    let mut last_discovery = Instant::now();
    while !stop.load(Ordering::SeqCst) {
        if rec.in_recording && rec.discovery_running && last_discovery.elapsed() >= poll {
            last_discovery = Instant::now();
            let all_subscribed = !rec.filter.opts.topics.is_empty() && rec.subs.len() == rec.filter.opts.topics.len() && !(rec.filter.opts.all_actions || !rec.filter.opts.action_interfaces.is_empty());
            if all_subscribed {
                log::info(lg(), "All requested topics are subscribed. Stopping discovery...");
                rec.stop_discovery();
            } else if !rec.a.use_sim_time || rec.sim_now.is_some() {
                rec.discover()?;
            }
        }
        if let Some(k) = keyboard {
            while let Some(key) = k.try_key() {
                if key == Key::Space {
                    rec.toggle();
                }
            }
        }
        rec.handle_services(services)?;
        rec.run_due_tasks();
        let got = rec.poll_messages()?;
        if !got {
            std::thread::sleep(timing::RECORD_POLL);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn custom_data_like_python() {
        let v = custom_data(&Some(vec!["a=b".into(), "c=d".into(), "a=x=y".into()]));
        assert_eq!(v, vec![("c".to_string(), "d".to_string()), ("a".to_string(), "x".to_string())]);
    }
}
