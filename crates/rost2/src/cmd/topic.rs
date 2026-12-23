//! `ros2 topic ...`

use crate::StrategyArgs;
use crate::cmd::select::arg_or_select;
use crate::defaults;
use crate::ctx::{Ctx, print, println};
use anyhow::{Result, anyhow, bail};
use clap::{Args, Subcommand};
use rost2_core::cdr;
use rost2_core::format::{self, Options, py, yaml};
use rost2_core::idl::Schema;
use rost2_core::input::{InputOptions, message_from_yaml_str};
use rost2_dds::graph::{Kind, gid_str};
use rost2_dds::names;
use rost2_dds::qos::{self, Qos, QosArgs};
use rost2_dds::timing;
use std::sync::Arc;
use std::time::{Duration, Instant};

#[derive(Subcommand)]
pub enum TopicCmd {
    /// Output a list of available topics
    List(ListArgs),
    /// Output messages from a topic
    Echo(EchoArgs),
    /// Print the average publishing rate to screen
    Hz(crate::cmd::topic_rate::HzArgs),
    /// Display bandwidth used by topic
    Bw(crate::cmd::topic_rate::BwArgs),
    /// Publish a message to a topic
    Pub(PubArgs),
    /// Print information about a topic
    Info(InfoArgs),
    /// Print a topic's type
    Type(TypeArgs),
    /// Output a list of available topics of a given type
    Find(FindArgs),
    /// Display delay of topic from timestamp in header
    Delay(crate::cmd::topic_delay::DelayArgs),
}

#[derive(Args)]
pub struct ListArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Additionally show the topic type
    #[arg(short = 't', long)]
    show_types: bool,
    /// Only display the number of topics discovered
    #[arg(short = 'c', long)]
    count_topics: bool,
    /// Consider hidden topics as well
    #[arg(long)]
    include_hidden_topics: bool,
    /// List full details about each topic
    #[arg(short = 'v', long)]
    verbose: bool,
}

#[derive(Args, Clone, Default)]
pub struct QosFlags {
    /// Quality of service preset profile
    #[arg(long)]
    qos_profile: Option<String>,
    /// Queue size setting
    #[arg(long, value_name = "N")]
    qos_depth: Option<u32>,
    /// History of samples setting
    #[arg(long)]
    qos_history: Option<String>,
    /// Reliability setting
    #[arg(long)]
    qos_reliability: Option<String>,
    /// Durability setting
    #[arg(long)]
    qos_durability: Option<String>,
    /// Liveliness setting
    #[arg(long)]
    qos_liveliness: Option<String>,
    /// Liveliness lease duration in seconds
    #[arg(long)]
    qos_liveliness_lease_duration_seconds: Option<f64>,
}

impl QosFlags {
    pub fn args(&self) -> QosArgs {
        QosArgs {
            profile: self.qos_profile.clone(),
            depth: self.qos_depth,
            history: self.qos_history.clone(),
            reliability: self.qos_reliability.clone(),
            durability: self.qos_durability.clone(),
            liveliness: self.qos_liveliness.clone(),
            lease_secs: self.qos_liveliness_lease_duration_seconds,
        }
    }
}

#[derive(Args)]
pub struct EchoArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[command(flatten)]
    q: QosFlags,
    /// Output all recursive fields separated by commas
    #[arg(long)]
    csv: bool,
    /// Echo a selected field of a message ('.' separated); may be repeated
    #[arg(long)]
    field: Vec<String>,
    /// Output all elements for arrays, bytes, and strings
    #[arg(long, short = 'f')]
    full_length: bool,
    /// The length to truncate arrays, bytes, and string to
    #[arg(long, short = 'l', default_value_t = defaults::ECHO_TRUNCATE_LENGTH)]
    truncate_length: usize,
    /// Don't print array fields of messages
    #[arg(long)]
    no_arr: bool,
    /// Don't print string fields of messages
    #[arg(long)]
    no_str: bool,
    /// Print collections in flow style
    #[arg(long)]
    flow_style: bool,
    /// Don't report when a message is lost
    #[arg(long)]
    no_lost_messages: bool,
    /// Echo the raw binary representation
    #[arg(long)]
    raw: bool,
    /// Python expression to filter messages that are printed
    #[arg(long = "filter", allow_hyphen_values = true)]
    filter_expr: Option<String>,
    /// Print the first message received and then exit
    #[arg(long)]
    once: bool,
    /// Set a timeout in seconds for waiting
    #[arg(long, value_name = "N")]
    timeout: Option<f64>,
    /// Shows the associated message info
    #[arg(long, short = 'i')]
    include_message_info: bool,
    /// Clear screen before printing next message
    #[arg(long, short = 'c')]
    clear: bool,
    /// The name of the echoing node
    #[arg(long, short = 'n')]
    node_name: Option<String>,
    /// Name of the ROS topic to listen to (e.g. '/chatter')
    topic_name: Option<String>,
    /// Type of the ROS message (e.g. 'std_msgs/msg/String')
    message_type: Option<String>,
}

#[derive(Args)]
pub struct PubArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[command(flatten)]
    q: QosFlags,
    /// Publishing rate in Hz (default: 1)
    #[arg(short = 'r', long, value_name = "N", default_value_t = defaults::PUB_RATE_HZ)]
    rate: f64,
    /// Only print every N-th published message (default: 1)
    #[arg(short = 'p', long = "print", value_name = "N", default_value_t = defaults::PUB_PRINT_NTH)]
    print_nth: u64,
    /// Publish one message and exit
    #[arg(short = '1', long)]
    once: bool,
    /// Publish this number of times and then exit
    #[arg(short = 't', long)]
    times: Option<u64>,
    /// Wait until finding the specified number of matching subscriptions
    #[arg(short = 'w', long)]
    wait_matching_subscriptions: Option<usize>,
    /// Maximum wait time in seconds if --wait-matching-subscriptions is set
    #[arg(long)]
    max_wait_time_secs: Option<f64>,
    /// Keep publishing node alive for N seconds after the last msg
    #[arg(long, value_name = "N", default_value_t = defaults::PUB_KEEP_ALIVE_S)]
    keep_alive: f64,
    /// Name of the created publishing node
    #[arg(short = 'n', long)]
    node_name: Option<String>,
    /// Read values from standard input
    #[arg(long, conflicts_with = "values")]
    stdin: bool,
    /// YAML file that has message contents, e.g STDOUT from ros2 topic echo <topic>
    #[arg(long, conflicts_with_all = ["values", "stdin"])]
    yaml_file: Option<String>,
    /// Name of the ROS topic to publish to (e.g. '/chatter')
    topic_name: String,
    /// Type of the ROS message (e.g. 'std_msgs/String')
    message_type: String,
    /// Values to fill the message with in YAML format
    values: Option<String>,
}

#[derive(Args)]
pub struct InfoArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Prints detailed information like the node name, node namespace, topic type, GUID and QoS Profile
    #[arg(short = 'v', long)]
    verbose: bool,
    /// Consider hidden topics as well (a `ros2 topic` option in ros2cli)
    #[arg(long, hide = true)]
    include_hidden_topics: bool,
    /// Name of the ROS topic to get info (e.g. '/chatter')
    topic_name: Option<String>,
}

#[derive(Args)]
pub struct TypeArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Consider hidden topics as well
    #[arg(long)]
    include_hidden_topics: bool,
    topic_name: Option<String>,
}

#[derive(Args)]
pub struct FindArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Only display the number of topics discovered
    #[arg(short = 'c', long)]
    count_topics: bool,
    /// Consider hidden topics as well
    #[arg(long)]
    include_hidden_topics: bool,
    topic_type: String,
}

pub fn run(ctx: &Ctx, cmd: TopicCmd) -> Result<i32> {
    match cmd {
        TopicCmd::List(a) => list(ctx, a),
        TopicCmd::Info(a) => info(ctx, a),
        TopicCmd::Type(a) => {
            let g = ctx.graph(&a.s.graph_opts())?;
            let available = || Ok(g.topics(a.include_hidden_topics).into_keys().collect());
            let Some(name) = arg_or_select(a.topic_name, available, "topics", "Select topic to get type:")? else { return Ok(0) };
            let name = names::expand(&name);
            match g.topics(a.include_hidden_topics).get(&name) {
                Some(types) => {
                    for t in types {
                        println(t);
                    }
                    Ok(0)
                }
                None => Ok(1),
            }
        }
        TopicCmd::Find(a) => {
            let g = ctx.graph(&a.s.graph_opts())?;
            let found: Vec<String> = g
                .topics(a.include_hidden_topics)
                .into_iter()
                .filter(|(_, t)| t.contains(&a.topic_type))
                .map(|(n, _)| n)
                .collect();
            if a.count_topics {
                println(&found.len().to_string());
            } else {
                for f in found {
                    println(&f);
                }
            }
            Ok(0)
        }
        TopicCmd::Echo(a) => echo(ctx, a),
        TopicCmd::Hz(a) => crate::cmd::topic_rate::hz(ctx, a),
        TopicCmd::Bw(a) => crate::cmd::topic_rate::bw(ctx, a),
        TopicCmd::Pub(a) => publish(ctx, a),
        TopicCmd::Delay(a) => crate::cmd::topic_delay::delay(ctx, a),
    }
}

fn list(ctx: &Ctx, a: ListArgs) -> Result<i32> {
    let g = ctx.graph(&a.s.graph_opts())?;
    let topics = g.topics(a.include_hidden_topics);
    if a.count_topics {
        println(&topics.len().to_string());
        return Ok(0);
    }
    if topics.is_empty() {
        return Ok(0);
    }
    let mut out = String::new();
    if a.verbose {
        for (is_pub, title, word) in [(true, "Published topics:\n", "publisher"), (false, "Subscribed topics:\n", "subscriber")] {
            out.push_str(title);
            for (name, types) in &topics {
                let n = g.topic_endpoints(name, if is_pub { Kind::Writer } else { Kind::Reader }).len();
                if n > 0 {
                    let tys: Vec<&str> = types.iter().map(String::as_str).collect();
                    out.push_str(&format!(" * {name} [{}] {n} {word}{}\n", tys.join(", "), if n > 1 { "s" } else { "" }));
                }
            }
            out.push('\n');
        }
    } else {
        for (name, types) in &topics {
            if a.show_types {
                let tys: Vec<&str> = types.iter().map(String::as_str).collect();
                out.push_str(&format!("{name} [{}]\n", tys.join(", ")));
            } else {
                out.push_str(name);
                out.push('\n');
            }
        }
    }
    print(&out);
    Ok(0)
}

fn info(ctx: &Ctx, a: InfoArgs) -> Result<i32> {
    let g = ctx.graph(&a.s.graph_opts())?;
    let available = || Ok(g.topics(a.include_hidden_topics).into_keys().collect());
    let Some(name) = arg_or_select(a.topic_name, available, "topics", "Select topic for info:")? else { return Ok(0) };
    let name = names::expand(&name);
    let Some(types) = g.topics(true).remove(&name) else {
        bail!("Unknown topic '{name}'");
    };
    let end = if a.verbose { "\n\n" } else { "\n" };
    let ty = if types.len() == 1 {
        types.iter().next().unwrap().clone()
    } else {
        format!("[{}]", types.iter().map(|t| format!("'{t}'")).collect::<Vec<_>>().join(", "))
    };
    let mut out = format!("Type: {ty}{end}");
    for (kind, label) in [(Kind::Writer, "Publisher count"), (Kind::Reader, "Subscription count")] {
        let eps = g.topic_endpoints(&name, kind);
        out.push_str(&format!("{label}: {}{end}", eps.len()));
        if a.verbose {
            for e in eps {
                let (nname, nns) = match g.node_of(&e.gid) {
                    Some(n) => (n.name.clone(), n.namespace.clone()),
                    None => ("_CREATED_BY_BARE_DDS_APP_".into(), "_CREATED_BY_BARE_DDS_APP_".into()),
                };
                let q = &e.qos;
                let hist = if q.history == qos::Hist::KeepLast {
                    format!("KEEP_LAST ({})", q.depth)
                } else {
                    qos::hist_name(q.history).to_string()
                };
                out.push_str(&format!(
                    "Node name: {nname}\nNode namespace: {nns}\nTopic type: {}\nTopic type hash: {}\nEndpoint type: {}\nGID: {}\nQoS profile:\n  Reliability: {}\n  History (Depth): {hist}\n  Durability: {}\n  Lifespan: {}\n  Deadline: {}\n  Liveliness: {}\n  Liveliness lease duration: {}{end}",
                    rost2_core::idl::dds_to_ros_type(&e.dds_type),
                    e.type_hash.clone().unwrap_or_else(|| "INVALID".into()),
                    if kind == Kind::Writer { "PUBLISHER" } else { "SUBSCRIPTION" },
                    gid_str(&e.gid),
                    qos::rel_name(q.reliability),
                    qos::dur_name(q.durability),
                    qos::nanos_str(q.lifespan),
                    qos::nanos_str(q.deadline),
                    qos::live_name(q.liveliness),
                    qos::nanos_str(q.lease),
                ));
            }
        }
    }
    print(&out);
    Ok(0)
}

/// Determine a topic's type, waiting for it to appear if necessary.
/// `ros2topic.api.get_msg_class`: `blocking` (hz, bw) waits for the topic;
/// otherwise (echo) one look at the graph, then the warning and an error.
pub fn resolve_topic_type(ctx: &Ctx, s: &StrategyArgs, topic: &str, given: Option<&str>, blocking: bool) -> Result<String> {
    if let Some(t) = given {
        return Ok(t.to_string());
    }
    let mut warned = false;
    let mut g = ctx.graph(&s.graph_opts())?;
    loop {
        let types = g.topic_types(topic);
        match types.len() {
            1 => return Ok(types.into_iter().next().unwrap()),
            n if n > 1 => bail!("Cannot echo topic '{topic}', as it contains more than one type: [{}]", types.into_iter().collect::<Vec<_>>().join(", ")),
            _ => {}
        }
        if !warned {
            println(&format!("WARNING: topic [{topic}] does not appear to be published yet"));
            warned = true;
        }
        if !blocking {
            bail!("Could not determine the type for the passed topic");
        }
        std::thread::sleep(timing::TYPE_WAIT_POLL);
        g = ctx.live_graph()?;
    }
}

pub fn schema_for(ctx: &Ctx, ty: &str) -> Result<Arc<Schema>> {
    ctx.registry().resolve(ty).map_err(|e| anyhow!("{e}"))
}

/// `ros2cli.qos.choose_qos` for a subscription to `topic`, with its notices.
pub fn subscription_qos(ctx: &Ctx, s: &StrategyArgs, q: &QosFlags, topic: &str) -> Result<Qos> {
    let peers: Vec<Qos> = ctx.graph(&s.graph_opts())?.topic_endpoints(topic, Kind::Writer).iter().map(|e| e.qos).collect();
    let (qos, notices) = qos::choose_qos(&q.args(), defaults::SUBSCRIBE_QOS_PROFILE, &peers);
    for n in notices {
        println(n);
    }
    Ok(qos)
}

/// `--field a.b.[2].c`: the selected value and, for a plain field, its definition.
fn select_field(msg: &rost2_core::Value, path: &[String]) -> std::result::Result<(rost2_core::Value, Option<rost2_core::idl::Field>), String> {
    use rost2_core::Value;
    let mut val = msg.clone();
    let mut def = None;
    for p in path {
        let index = p.strip_prefix('[').and_then(|s| s.strip_suffix(']')).filter(|d| !d.is_empty() && d.bytes().all(|b| b.is_ascii_digit()));
        val = match (&val, index) {
            (Value::Array(items), Some(d)) => {
                use rost2_core::{idl::ArrayKind, value::Array};
                // numeric fields are array.array or, with a fixed size, numpy
                let numeric = !matches!(items, Array::Bool(_) | Array::Byte(_) | Array::Char(_) | Array::String(_) | Array::WString(_) | Array::Struct(_));
                let fixed = def.as_ref().is_some_and(|f: &rost2_core::idl::Field| matches!(f.array, ArrayKind::Fixed(_)));
                def = None;
                let i: usize = d.parse().unwrap_or(usize::MAX);
                items.iter().nth(i).ok_or_else(|| match (numeric, fixed) {
                    (true, true) => format!("index {d} is out of bounds for axis 0 with size {}", items.iter().count()),
                    (true, false) => "array index out of range".to_string(),
                    _ => "list index out of range".to_string(),
                })?
            }
            (Value::Struct(s), None) => {
                def = s.schema.field(p).cloned();
                s.get(p).cloned().ok_or_else(|| format!("'{}' object has no attribute '{p}'", s.schema.full_name.rsplit('/').next().unwrap_or("")))?
            }
            (Value::Struct(s), Some(_)) => return Err(format!("'{}' object is not subscriptable", s.schema.full_name.rsplit('/').next().unwrap_or(""))),
            (_, None) => return Err(format!("object has no attribute '{p}'")),
            (_, Some(_)) => return Err("object is not subscriptable".into()),
        };
    }
    Ok((val, def))
}

fn echo(ctx: &Ctx, a: EchoArgs) -> Result<i32> {
    let topic_name = match &a.topic_name {
        Some(t) => t.clone(),
        None => {
            let available: Vec<String> = ctx.graph(&a.s.graph_opts())?.topics(false).into_keys().collect();
            if available.is_empty() {
                bail!("No topics available to select from.");
            }
            match crate::cmd::select::interactive_select(&available, "Select topic to echo:") {
                Some(t) => t,
                None => return Ok(0),
            }
        }
    };
    let mut field_paths: Vec<Vec<String>> = vec![];
    for f in &a.field {
        let path: Vec<String> = f.split('.').filter(|s| !s.is_empty()).map(String::from).collect();
        if path.is_empty() {
            bail!("Invalid field value '{f}'");
        }
        field_paths.push(path);
    }
    if let Some(n) = &a.node_name {
        ctx.announce_node("/", n)?;
    }
    let topic = names::expand(&topic_name);
    let timeout = a.timeout.map(timing::seconds);
    let ty = resolve_topic_type(ctx, &a.s, &topic, a.message_type.as_deref(), false)?;
    let schema = if a.raw { None } else { Some(crate::remote_types::schema_for_topic(ctx, &a.s.graph_opts(), &topic, &ty)?) };
    let mut q = subscription_qos(ctx, &a.s, &a.q, &topic)?;
    if a.q.qos_depth.is_none() && ctx.rmw == crate::backend::Rmw::Dds {
        // DDS does not advertise History, so this only sizes the local queue
        // (rmw_zenoh does advertise it): see ECHO_MIN_QUEUE_DEPTH.
        q.depth = q.depth.max(timing::ECHO_MIN_QUEUE_DEPTH);
    }
    let mut sub = ctx.subscribe(&topic, &ty, &q)?;
    let opts = Options {
        truncate_length: if a.full_length { None } else { Some(a.truncate_length) },
        no_arr: a.no_arr,
        no_str: a.no_str,
    };
    let filter = a.filter_expr.as_deref().map(rost2_core::pyexpr::Filter::new);
    let start = Instant::now();
    let mut seq: u64 = 0;
    loop {
        let mut got = false;
        while let Some(sample) = sub.try_next() {
            got = true;
            seq += 1;
            let raw = &sample.data;
            let mut text = String::new();
            if a.raw {
                if let Some(f) = &filter
                    && !f.matches_bytes(raw).map_err(|e| anyhow!(e.traceback()))?
                {
                    continue;
                }
                text.push_str(&py::bytes_repr(raw));
                text.push_str("\n---\n");
            } else {
                let schema = schema.as_ref().unwrap();
                let msg = match cdr::decode(schema, raw) {
                    Ok(m) => m,
                    Err(e) => {
                        eprintln!("failed to deserialize message: {e}");
                        continue;
                    }
                };
                let whole = rost2_core::Value::Struct(msg);
                let mut parts = vec![];
                if field_paths.is_empty() {
                    parts.push((whole, None));
                } else {
                    for path in &field_paths {
                        parts.push(select_field(&whole, path).map_err(|e| anyhow!("Invalid field '{}': {e}", path.join(".")))?);
                    }
                }
                if let Some(f) = &filter {
                    let mut kept = vec![];
                    for (v, def) in parts {
                        if f.matches(&v, def.as_ref()).map_err(|e| anyhow!(e.traceback()))? {
                            kept.push((v, def));
                        }
                    }
                    parts = kept;
                    if parts.is_empty() {
                        continue;
                    }
                }
                let info_yaml = || {
                    let st = sample.source_timestamp.unwrap_or(0);
                    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default().as_nanos() as i128;
                    (st, now)
                };
                let last = parts.len() - 1;
                for (i, (val, field_def)) in parts.iter().enumerate() {
                let end = if i == last { "---\n" } else { "" };
                match val {
                    rost2_core::Value::Struct(s) => {
                        if a.csv {
                            let mut line = format::to_csv(s, &opts);
                            if a.include_message_info {
                                let (st, now) = info_yaml();
                                line = format!("{st},{now},{seq},{seq},{line}");
                            }
                            text.push_str(&line);
                            text.push('\n');
                        } else {
                            if a.include_message_info {
                                let (st, now) = info_yaml();
                                let n = yaml::Node::Map(vec![
                                    ("source_timestamp".into(), yaml::Node::Int(st)),
                                    ("received_timestamp".into(), yaml::Node::Int(now)),
                                    ("publication_sequence_number".into(), yaml::Node::Int(seq as i128)),
                                    ("reception_sequence_number".into(), yaml::Node::Int(seq as i128)),
                                ]);
                                text.push_str(&yaml::dump(&n, false));
                                text.push_str("---\n");
                            }
                            text.push_str(&format::to_yaml(s, &opts, a.flow_style));
                            text.push_str(end);
                        }
                    }
                    other => {
                        text.push_str(&format::py_str(other, field_def.as_ref()));
                        text.push('\n');
                        text.push_str(end);
                    }
                }
                }
            }
            if a.clear {
                println(crate::cmd::topic_rate::CLEAR_TERMINAL);
            }
            print(&text);
            if a.once {
                return Ok(0);
            }
        }
        if let Some(t) = timeout
            && start.elapsed() >= t
        {
            return Ok(0);
        }
        if !got {
            std::thread::sleep(timing::ECHO_POLL);
        }
    }
}

fn publish(ctx: &Ctx, a: PubArgs) -> Result<i32> {
    let topic = names::expand(&a.topic_name);
    let schema = schema_for(ctx, &a.message_type)?;
    let values = if a.stdin { crate::ctx::read_stdin()? } else { a.values.clone().unwrap_or_default() };
    // --yaml-file: one message per document, published in turn; fields that a
    // document does not name keep the previous message's value.
    let mut documents = match &a.yaml_file {
        Some(f) => {
            let text = std::fs::read_to_string(f).map_err(|_| anyhow!("[Errno 2] No such file or directory: '{f}'"))?;
            let docs = rost2_core::yaml11::load(&text).map_err(|e| anyhow!("{e}"))?;
            Some(docs.into_iter().filter(|d| !matches!(d, yaml_rust2::Yaml::Null)).collect::<Vec<_>>().into_iter())
        }
        None => None,
    };
    let mut from_file = rost2_core::Struct::default_for(&schema);
    let msg = message_from_yaml_str(&schema, &values, &InputOptions::default()).map_err(|e| anyhow!("Failed to populate field: {e}"))?;
    let q = qos::qos_from_args(&a.q.args(), defaults::PUBLISH_QOS_PROFILE);
    let mut publication = ctx.publisher(&topic, &schema.full_name, &q)?;
    let times = if a.once { Some(1) } else { a.times };
    let wait_n = a.wait_matching_subscriptions.unwrap_or(if times.is_some() { 1 } else { 0 });
    if wait_n > 0 {
        let start = Instant::now();
        let mut announced = false;
        while publication.matched(ctx) < wait_n {
            if !announced && start.elapsed() > timing::PUB_WAIT_NOTICE_AFTER {
                println(&format!("Waiting for at least {wait_n} matching subscription(s)..."));
                announced = true;
            }
            if let Some(m) = a.max_wait_time_secs
                && start.elapsed().as_secs_f64() > m
            {
                bail!("Timed out waiting for subscribers: Expected {wait_n} subcribers but only got {} subscribers", publication.matched(ctx));
            }
            std::thread::sleep(timing::PUB_MATCH_POLL);
        }
        publication.confirm_readers(ctx);
    }
    println("publisher: beginning loop");
    let payload = cdr::encode(&msg)?;
    let repr = format::to_repr(&msg);
    let period = if a.rate > 0.0 { timing::seconds(1.0 / a.rate) } else { Duration::ZERO };
    let mut count: u64 = 0;
    let mut next = Instant::now();
    // `node.get_clock().now()`: /clock time with -s/--use-sim-time
    let mut clock = super::ros_clock::RosClock::new(ctx, a.s.use_sim_time)?;
    let restamp = values.contains("auto") || values.contains("now");
    loop {
        // Re-stamp `auto`/`now` fields on every publish like ros2 topic pub.
        let (bytes, stamped_repr) = if let Some(docs) = &mut documents {
            let Some(doc) = docs.next() else {
                std::thread::sleep(timing::seconds(a.keep_alive));
                publication.finish(ctx);
                return Ok(0);
            };
            if doc.as_hash().is_none() {
                println("The contents in YAML file need to be a YAML format");
                continue;
            }
            let t = clock.now();
            let opts = InputOptions { now: ((t / 1_000_000_000) as i32, (t % 1_000_000_000) as u32), ..InputOptions::default() };
            rost2_core::input::set_fields(&mut from_file, &doc, &opts).map_err(|e| anyhow!("Failed to populate field: {e}"))?;
            (cdr::encode(&from_file)?, Some(format::to_repr(&from_file)))
        } else if restamp {
            let t = clock.now();
            let opts = InputOptions { now: ((t / 1_000_000_000) as i32, (t % 1_000_000_000) as u32), ..InputOptions::default() };
            let m = message_from_yaml_str(&schema, &values, &opts)?;
            (cdr::encode(&m)?, Some(format::to_repr(&m)))
        } else {
            (payload.clone(), None)
        };
        publication.publish(bytes)?;
        count += 1;
        // ros2cli: `if print_nth and count % print_nth == 0`
        if a.print_nth > 0 && count % a.print_nth == 0 {
            println(&format!("publishing #{count}: {}\n", stamped_repr.as_deref().unwrap_or(&repr)));
        }
        if times.is_some_and(|t| count >= t) {
            std::thread::sleep(timing::seconds(a.keep_alive));
            publication.finish(ctx);
            return Ok(0);
        }
        next += period;
        let now = Instant::now();
        if next > now {
            std::thread::sleep(next - now);
        } else {
            next = now;
        }
    }
}

/// RTPS Time_t is 32.32 fixed-point seconds (RTPS 2.5 §9.3.2.1).
pub(crate) fn rtps_time_to_nanos(t: rustdds::Timestamp) -> i128 {
    const NANOS_PER_SEC: u128 = 1_000_000_000;
    let ticks = t.to_ticks();
    let secs = (ticks >> 32) as u128;
    let frac = (ticks & u32::MAX as u64) as u128;
    (secs * NANOS_PER_SEC + ((frac * NANOS_PER_SEC) >> 32)) as i128
}
