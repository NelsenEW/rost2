//! One look at a whole running robot: the graph, how every topic behaves for a
//! few seconds, the parameters, transforms, logs and diagnostics.
//!
//! Read-only: it subscribes and calls `list_parameters`, `get_parameters` and
//! `get_state`. Topics with large messages (images, point clouds) are left
//! alone unless named, because one more subscriber can cost a robot its
//! network or start a camera encoder that was idle.

use crate::backend::{Client, PendingCall, Subscription};
use crate::cmd::{lifecycle, param};
use crate::ctx::{Ctx, GraphOpts};
use crate::{defaults, remote_types};
use anyhow::Result;
use rost2_core::idl::Schema;
use rost2_core::value::{Array, Struct, Value};
use rost2_core::{cdr, input};
use rost2_dds::graph::{Graph, Kind};
use rost2_dds::qos::{Dur, Qos, QosArgs, choose_qos};
use rost2_dds::timing;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

/// Format of a saved snapshot; `diagnose --since` refuses another one.
pub const FORMAT: u32 = 1;

pub struct Options {
    pub window: Duration,
    /// Topics to measure even if their messages are large.
    pub topics: Vec<String>,
    pub params: bool,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Observation {
    pub format: u32,
    /// Seconds since the UNIX epoch at the end of the observation.
    pub taken_at: f64,
    pub seconds: f64,
    pub domain: u16,
    pub rmw: String,
    pub nodes: BTreeMap<String, Node>,
    pub topics: BTreeMap<String, Topic>,
    pub services: BTreeMap<String, Service>,
    pub transforms: Vec<Transform>,
    pub logs: Vec<Log>,
    pub diagnostics: Vec<Status>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Node {
    /// Nodes with this very name (more than one is a mistake).
    pub instances: usize,
    /// `None`: not asked, or the node offers no parameter services.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub params: Option<BTreeMap<String, String>>,
    /// Offers parameter services but did not answer during the observation.
    #[serde(default, skip_serializing_if = "is_false")]
    pub silent: bool,
    /// Lifecycle state.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub state: Option<String>,
    /// Was there at the start of the observation, but not at its end.
    #[serde(default, skip_serializing_if = "is_false")]
    pub left: bool,
}

fn is_false(b: &bool) -> bool {
    !*b
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Peer {
    pub node: String,
    pub ty: String,
    pub qos: Qos,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hash: Option<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Topic {
    pub types: Vec<String>,
    pub publishers: Vec<Peer>,
    pub subscribers: Vec<Peer>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub traffic: Option<Traffic>,
    /// Why `traffic` is missing although somebody publishes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub not_measured: Option<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Traffic {
    pub messages: usize,
    /// Every publisher keeps its last messages for late subscribers, so
    /// `messages` may have been sent long ago.
    pub latched: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hz: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bytes_per_s: Option<f64>,
    /// Longest time between two messages, in seconds.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub longest_gap: Option<f64>,
    /// Seconds from the last message to the end of the observation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub quiet_for: Option<f64>,
    /// `header.frame_id` of the last message.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frame: Option<String>,
    /// Arrival minus `header.stamp` of the last message, in seconds.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub age: Option<f64>,
    /// Fields of the last message that are NaN, or arrays with nothing but NaN.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub not_finite: Vec<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Service {
    pub types: Vec<String>,
    pub servers: Vec<String>,
    pub clients: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Transform {
    pub parent: String,
    pub child: String,
    pub is_static: bool,
    /// Arrival minus the stamp of the newest one (moving transforms only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub age: Option<f64>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Log {
    pub level: String,
    pub node: String,
    /// Text of the newest one; numbers may differ between the repeats.
    pub text: String,
    pub count: usize,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Status {
    pub name: String,
    pub level: String,
    pub message: String,
}

const LOG_TOPIC: &str = "/rosout";
const TF_TOPICS: [&str; 2] = ["/tf", "/tf_static"];
const DIAGNOSTICS_TYPE: &str = "diagnostic_msgs/msg/DiagnosticArray";

struct Watch {
    topic: String,
    ty: String,
    latched: bool,
    sub: Subscription,
    /// Arrival of the first and last message, and the longest gap between two.
    first: Option<Instant>,
    last: Option<Instant>,
    gap: Duration,
    count: usize,
    bytes: usize,
    /// Last message with its arrival time (UNIX seconds).
    sample: Option<(Vec<u8>, f64)>,
    /// All messages, for topics whose content matters (tf, logs, diagnostics).
    keep: Option<Vec<(Vec<u8>, f64)>>,
}

enum Question {
    Names,
    Values(Vec<String>),
    State,
}

struct Ask {
    node: String,
    question: Question,
    client: Client,
    pending: PendingCall,
}

/// ros2cli's own nodes, and rost2's stand-in for them, are not the robot's.
pub fn is_tool(node: &str) -> bool {
    node.rsplit('/').next().is_some_and(|n| n.starts_with("_ros2cli"))
}

fn unix_now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_secs_f64()
}

/// Every subscription and service client has open files of its own. The usual soft limit of 1024
/// is too low for a large robot, and past it nodes are left out without a word.
fn raise_open_file_limit() {
    let mut l = libc::rlimit { rlim_cur: 0, rlim_max: 0 };
    unsafe {
        if libc::getrlimit(libc::RLIMIT_NOFILE, &mut l) == 0 {
            l.rlim_cur = l.rlim_max;
            libc::setrlimit(libc::RLIMIT_NOFILE, &l);
        }
    }
}

pub fn observe(ctx: &Ctx, o: &Options) -> Result<Observation> {
    raise_open_file_limit();
    // This process subscribes anyway, so it looks for itself instead of asking the daemon.
    let graph = ctx.graph(&GraphOpts { no_daemon: true, spin_time: None })?;
    let mut out = Observation { format: FORMAT, domain: ctx.domain, rmw: crate::cmd::doctor::rmw_identifier(), ..Default::default() };
    for n in graph.node_names(false) {
        if !is_tool(&n) {
            out.nodes.entry(n).or_default().instances += 1;
        }
    }
    out.topics = topics(&graph);
    out.services = services(&graph);

    let mut watches = vec![];
    for (name, t) in &mut out.topics {
        match watch(ctx, name, t, o) {
            Ok(Some(w)) => watches.push(w),
            Ok(None) => {}
            Err(e) => t.not_measured = Some(e.to_string()),
        }
        receive(&mut watches);
    }
    // Connecting to a service takes tens of milliseconds, seconds for a whole robot. The topics
    // are read after every question: a message counts as arrived when it is taken from its queue.
    let mut asks = vec![];
    if o.params {
        for (node, question) in questions(&graph, &out) {
            asks.extend(ask(ctx, &node, question));
            receive(&mut watches);
        }
    }

    let start = Instant::now();
    let mut asked = start;
    let mut todo = VecDeque::new();
    // Nodes that told their parameter names are asked for the values even if that takes longer.
    while start.elapsed() < o.window
        || !todo.is_empty()
        || (asks.iter().any(|a| matches!(a.question, Question::Values(_))) && asked.elapsed() < timing::SERVICE_QUICK_WAIT)
    {
        let got = receive(&mut watches);
        let mut next = vec![];
        for mut a in std::mem::take(&mut asks) {
            match a.client.try_reply(&a.pending) {
                Ok(None) => next.push(a),
                Ok(Some(reply)) => todo.extend(answer(ctx, &mut out, a, &reply)),
                Err(_) => {}
            }
        }
        asks = next;
        if let Some((node, question)) = todo.pop_front() {
            asks.extend(ask(ctx, &node, question));
            asked = Instant::now();
        } else if !got {
            std::thread::sleep(timing::HZ_POLL);
        }
    }
    let end = Instant::now();
    out.seconds = start.elapsed().as_secs_f64();
    out.taken_at = unix_now();
    // `get_parameters` is only sent after an answer, so that node is alive.
    for a in &asks {
        if !matches!(a.question, Question::Values(_))
            && let Some(n) = out.nodes.get_mut(&a.node)
        {
            n.silent = true;
        }
    }
    let after: BTreeSet<String> = ctx.live_graph()?.node_names(false).into_iter().collect();
    for (name, n) in &mut out.nodes {
        n.left = !after.contains(name);
        // a node that left cannot answer; that is one problem, not two
        n.silent &= !n.left;
    }
    for w in watches {
        let traffic = w.finish(ctx, &mut out, end);
        if let Some(t) = out.topics.get_mut(&w.topic) {
            t.traffic = Some(traffic);
        }
    }
    out.logs.sort_by(|a, b| (level_rank(&b.level), b.count).cmp(&(level_rank(&a.level), a.count)));
    Ok(out)
}

fn topics(g: &Graph) -> BTreeMap<String, Topic> {
    let peers = |topic: &str, kind| -> Vec<Peer> {
        let mut v: Vec<Peer> = g
            .topic_endpoints(topic, kind)
            .into_iter()
            .map(|e| Peer {
                node: g.node_of(&e.gid).map_or_else(|| "(unknown node)".into(), |n| n.fqn()),
                ty: rost2_core::idl::dds_to_ros_type(&e.dds_type),
                qos: e.qos,
                hash: e.type_hash.clone(),
            })
            .filter(|p| !is_tool(&p.node))
            .collect();
        v.sort_by(|a, b| a.node.cmp(&b.node));
        v
    };
    let mut out = BTreeMap::new();
    for (name, types) in g.topics(false) {
        let t = Topic {
            types: types.into_iter().collect(),
            publishers: peers(&name, Kind::Writer),
            subscribers: peers(&name, Kind::Reader),
            ..Default::default()
        };
        if !t.publishers.is_empty() || !t.subscribers.is_empty() {
            out.insert(name, t);
        }
    }
    out
}

fn services(g: &Graph) -> BTreeMap<String, Service> {
    let mut out: BTreeMap<String, Service> = g
        .services(true)
        .into_iter()
        .map(|(name, types)| (name, Service { types: types.into_iter().collect(), ..Default::default() }))
        .collect();
    for node in g.node_names(false).into_iter().collect::<BTreeSet<_>>() {
        let Some(i) = g.node_interfaces(&node).filter(|_| !is_tool(&node)) else { continue };
        for s in i.service_servers.keys() {
            out.entry(s.clone()).or_default().servers.push(node.clone());
        }
        for s in i.service_clients.keys() {
            out.entry(s.clone()).or_default().clients.push(node.clone());
        }
    }
    out.retain(|_, s| !s.servers.is_empty() || !s.clients.is_empty());
    out
}

fn watch(ctx: &Ctx, name: &str, t: &mut Topic, o: &Options) -> Result<Option<Watch>> {
    if t.publishers.is_empty() {
        return Ok(None);
    }
    let [ty] = t.types.as_slice() else {
        t.not_measured = Some("more than one type".into());
        return Ok(None);
    };
    let large = ctx.registry().resolve(ty).is_ok_and(|s| s.has_byte_sequence());
    if large && !o.topics.iter().any(|w| w == name) {
        t.not_measured = Some("large messages".into());
        return Ok(None);
    }
    let offered: Vec<Qos> = t.publishers.iter().map(|p| p.qos).collect();
    let (mut qos, _) = choose_qos(&QosArgs::default(), defaults::SUBSCRIBE_QOS_PROFILE, &offered);
    qos.depth = qos.depth.max(timing::ECHO_MIN_QUEUE_DEPTH);
    let keep = name == LOG_TOPIC || TF_TOPICS.contains(&name) || ty == DIAGNOSTICS_TYPE;
    Ok(Some(Watch {
        topic: name.to_string(),
        ty: ty.clone(),
        latched: offered.iter().all(|q| q.durability == Dur::TransientLocal),
        sub: ctx.subscribe(name, ty, &qos)?,
        first: None,
        last: None,
        gap: Duration::ZERO,
        count: 0,
        bytes: 0,
        sample: None,
        keep: keep.then(Vec::new),
    }))
}

/// Take what has arrived on all topics; whether there was anything.
fn receive(watches: &mut [Watch]) -> bool {
    watches.iter_mut().fold(false, |got, w| w.receive() | got)
}

impl Watch {
    fn receive(&mut self) -> bool {
        let mut got = false;
        while let Some(s) = self.sub.try_next() {
            got = true;
            let now = Instant::now();
            self.first.get_or_insert(now);
            if let Some(last) = self.last.replace(now) {
                self.gap = self.gap.max(now - last);
            }
            self.count += 1;
            self.bytes += s.data.len();
            match &mut self.keep {
                Some(k) => k.push((s.data, unix_now())),
                None => self.sample = Some((s.data, unix_now())),
            }
        }
        got
    }

    fn finish(&self, ctx: &Ctx, out: &mut Observation, end: Instant) -> Traffic {
        let mut t = Traffic { messages: self.count, latched: self.latched, ..Default::default() };
        t.quiet_for = self.last.map(|l| (end - l).as_secs_f64());
        if let (Some(a), Some(b)) = (self.first, self.last)
            && self.count > 1
            && !self.latched
            && b > a
        {
            let span = (b - a).as_secs_f64();
            t.hz = Some((self.count - 1) as f64 / span);
            t.bytes_per_s = Some(self.bytes as f64 / self.count as f64 * (self.count - 1) as f64 / span);
            t.longest_gap = Some(self.gap.as_secs_f64());
        }
        let kept = self.keep.as_deref().unwrap_or_default();
        let Some(last) = self.sample.as_ref().or(kept.last()) else { return t };
        let opts = GraphOpts { no_daemon: true, spin_time: None };
        let Ok(schema) = remote_types::schema_for_topic(ctx, &opts, &self.topic, &self.ty) else { return t };
        if let Ok(msg) = cdr::decode(&schema, &last.0) {
            (t.frame, t.age) = header(&msg, last.1);
            not_finite(&msg, "", &mut t.not_finite);
        }
        self.content(&schema, kept, out);
        t
    }

    /// Transforms, logs and diagnostics from the messages that were kept.
    fn content(&self, schema: &Arc<Schema>, kept: &[(Vec<u8>, f64)], out: &mut Observation) {
        for (data, at) in kept {
            let Ok(m) = cdr::decode(schema, data) else { continue };
            if self.topic == LOG_TOPIC {
                add_log(&m, &mut out.logs);
            } else if self.ty == DIAGNOSTICS_TYPE {
                for s in structs(&m, "status") {
                    let status = Status { name: text(s, "name"), level: diagnostic_level(s), message: text(s, "message") };
                    out.diagnostics.retain(|d| d.name != status.name);
                    out.diagnostics.push(status);
                }
            } else {
                for tf in structs(&m, "transforms") {
                    let (parent, age) = header(tf, *at);
                    let is_static = self.topic == TF_TOPICS[1];
                    let new = Transform { parent: parent.unwrap_or_default(), child: text(tf, "child_frame_id"), is_static, age: age.filter(|_| !is_static) };
                    out.transforms.retain(|t| (&t.parent, &t.child, t.is_static) != (&new.parent, &new.child, new.is_static));
                    out.transforms.push(new);
                }
            }
        }
    }
}

fn text(s: &Struct, field: &str) -> String {
    s.get(field).and_then(Value::as_str).unwrap_or_default().to_string()
}

fn structs<'a>(s: &'a Struct, field: &str) -> &'a [Struct] {
    match s.get(field) {
        Some(Value::Array(Array::Struct(v))) => v,
        _ => &[],
    }
}

/// `header.frame_id`, and how old `header.stamp` was on arrival.
fn header(m: &Struct, arrival: f64) -> (Option<String>, Option<f64>) {
    let Some(h) = m.get("header").and_then(Value::as_struct) else { return (None, None) };
    let stamp = h.get("stamp").and_then(Value::as_struct).and_then(|s| {
        let part = |f| s.get(f).and_then(Value::as_f64);
        Some(part("sec")? + part("nanosec")? * 1e-9)
    });
    (Some(text(h, "frame_id")).filter(|f| !f.is_empty()), stamp.map(|s| arrival - s))
}

fn not_finite(m: &Struct, at: &str, out: &mut Vec<String>) {
    for (f, v) in m.iter() {
        let path = if at.is_empty() { f.name.clone() } else { format!("{at}.{}", f.name) };
        let bad = match v {
            Value::F32(x) => x.is_nan(),
            Value::F64(x) => x.is_nan(),
            // infinite is a measurement: a laser scan with nothing in range (REP 117)
            Value::Array(Array::F32(a)) => !a.is_empty() && a.iter().all(|x| x.is_nan()),
            Value::Array(Array::F64(a)) => !a.is_empty() && a.iter().all(|x| x.is_nan()),
            Value::Struct(s) => {
                not_finite(s, &path, out);
                false
            }
            _ => false,
        };
        if bad {
            out.push(path);
        }
    }
}

fn add_log(m: &Struct, logs: &mut Vec<Log>) {
    // rcl_interfaces/msg/Log: DEBUG 10, INFO 20, WARN 30, ERROR 40, FATAL 50
    let level = match m.get("level").and_then(Value::as_i128) {
        Some(30) => "WARN",
        Some(40) => "ERROR",
        Some(50) => "FATAL",
        _ => return,
    };
    let (node, msg) = (text(m, "name"), text(m, "msg"));
    let shape = |s: &str| s.replace(|c: char| c.is_ascii_digit(), "");
    match logs.iter_mut().find(|l| l.level == level && l.node == node && shape(&l.text) == shape(&msg)) {
        Some(l) => {
            l.count += 1;
            l.text = msg;
        }
        None => logs.push(Log { level: level.into(), node, text: msg, count: 1 }),
    }
}

pub fn level_rank(level: &str) -> u8 {
    ["WARN", "ERROR", "FATAL"].iter().position(|l| *l == level).map_or(0, |i| i as u8 + 1)
}

fn diagnostic_level(s: &Struct) -> String {
    match s.get("level").and_then(|v| if let Value::Byte(b) = v { Some(i128::from(*b)) } else { v.as_i128() }) {
        Some(0) => "OK",
        Some(1) => "WARN",
        Some(2) => "ERROR",
        _ => "STALE",
    }
    .into()
}

// ---- parameters and lifecycle states -------------------------------------------

/// What to ask every node; the answers are collected while the topics are watched.
fn questions(g: &Graph, out: &Observation) -> Vec<(String, Question)> {
    let names = out.nodes.keys().filter(|n| out.services.contains_key(&format!("{n}/list_parameters")));
    let states = lifecycle::lifecycle_nodes(g, false).into_iter().collect::<BTreeSet<_>>();
    names.map(|n| (n.clone(), Question::Names)).chain(states.into_iter().map(|n| (n, Question::State))).collect()
}

fn ask(ctx: &Ctx, node: &str, question: Question) -> Option<Ask> {
    let (service, ty, body) = match &question {
        Question::Names => ("list_parameters", "rcl_interfaces/srv/ListParameters", "{prefixes: [], depth: 0}".to_string()),
        Question::Values(names) => ("get_parameters", "rcl_interfaces/srv/GetParameters", format!("{{names: {}}}", param::yaml_list(names))),
        Question::State => ("get_state", "lifecycle_msgs/srv/GetState", "{}".to_string()),
    };
    let schema = ctx.registry().resolve(&format!("{ty}_Request")).ok()?;
    let request = cdr::encode(&input::message_from_yaml_str(&schema, &body, &Default::default()).ok()?).ok()?;
    let mut client = ctx.service_client(&format!("{node}/{service}"), ty).ok()?;
    if !client.wait_for_service(ctx, Some(timing::SERVICE_QUICK_WAIT)).ok()? {
        return None;
    }
    let pending = client.send(&request).ok()?;
    Some(Ask { node: node.to_string(), question, client, pending })
}

/// Store an answer; the parameter names lead to the question for their values.
fn answer(ctx: &Ctx, out: &mut Observation, a: Ask, reply: &[u8]) -> Option<(String, Question)> {
    let ty = match a.question {
        Question::Names => "rcl_interfaces/srv/ListParameters_Response",
        Question::Values(_) => "rcl_interfaces/srv/GetParameters_Response",
        Question::State => "lifecycle_msgs/srv/GetState_Response",
    };
    let m = cdr::decode(&ctx.registry().resolve(ty).ok()?, reply).ok()?;
    let node = out.nodes.get_mut(&a.node)?;
    match a.question {
        Question::Names => {
            let names = match m.get("result").and_then(Value::as_struct)?.get("names") {
                Some(Value::Array(Array::String(v))) => v.clone(),
                _ => vec![],
            };
            node.params = Some(BTreeMap::new());
            (!names.is_empty()).then_some((a.node, Question::Values(names)))
        }
        Question::Values(names) => {
            let values = structs(&m, "values").iter().map(|v| param::value_py(v).1.unwrap_or_else(|| "(not set)".into()));
            node.params = Some(names.into_iter().zip(values).collect());
            None
        }
        Question::State => {
            node.state = m.get("current_state").and_then(Value::as_struct).map(|s| text(s, "label"));
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nan_but_not_infinity_is_invalid() {
        let ctx = Ctx::new();
        let schema = ctx.registry().resolve("std_msgs/msg/Float32MultiArray").unwrap();
        let invalid = |data: &str| {
            let m = input::message_from_yaml_str(&schema, &format!("{{data: {data}}}"), &Default::default()).unwrap();
            let mut out = vec![];
            not_finite(&m, "", &mut out);
            out
        };
        assert_eq!(invalid("[.nan, .nan]"), ["data"]);
        for fine in ["[]", "[.inf, .inf]", "[.nan, 1.0]"] {
            assert!(invalid(fine).is_empty(), "{fine}");
        }
    }
}
