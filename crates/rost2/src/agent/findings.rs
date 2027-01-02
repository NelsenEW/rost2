//! What looks wrong in an [`Observation`], and what changed since another one.
//!
//! Every rule states evidence that was observed, never a guess about the cause.
//! What may be normal (an event topic without messages) is a note, not a problem.

use super::observe::{Observation, Peer, Topic, level_rank};
use rost2_dds::qos::{Dur, Live, Qos, Rel, dur_name, rel_name};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Level {
    Error,
    Warning,
    Note,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Finding {
    pub level: Level,
    /// Short stable name of the rule.
    pub rule: &'static str,
    /// Topic, node, service or frame it is about.
    pub about: String,
    pub what: String,
    /// A command or place that settles it.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub next: String,
}

/// A stamp this far in the future means that two clocks differ: tf2 lookups of
/// navigation stacks fail from about this offset on (Nav2 `transform_tolerance`).
const FUTURE_STAMP_S: f64 = 0.1;

struct List(Vec<Finding>);

impl List {
    fn add(&mut self, level: Level, rule: &'static str, about: &str, what: String, next: impl Into<String>) {
        self.0.push(Finding { level, rule, about: about.into(), what, next: next.into() });
    }
}

pub fn find(o: &Observation) -> Vec<Finding> {
    let mut l = List(vec![]);
    nodes(o, &mut l);
    for (name, t) in &o.topics {
        connections(o, name, t, &mut l);
        traffic(o, name, t, &mut l);
    }
    unpublished(o, &mut l);
    services(o, &mut l);
    transforms(o, &mut l);
    reports(o, &mut l);
    l.0.sort_by_key(|f| f.level);
    l.0
}

/// Topics every node has; nothing listening or talking there is normal.
fn is_plumbing(topic: &str) -> bool {
    ["/rosout", "/parameter_events"].contains(&topic)
}

fn nodes(o: &Observation, l: &mut List) {
    for (name, n) in &o.nodes {
        if n.instances > 1 {
            l.add(Level::Error, "duplicate_node", name, format!("{} nodes have this name; parameter and service calls reach an arbitrary one", n.instances), "stop one, or rename it with --ros-args -r __node:=NAME");
        }
        if n.left {
            l.add(Level::Error, "node_left", name, "was running when the observation began and is gone: it stopped or crashed".into(), "check the output of its launch file; run diagnose again to see whether it came back");
        }
        if n.silent {
            l.add(Level::Error, "node_not_responding", name, format!("offers parameter services but did not answer within {:.0} s: its executor is blocked or overloaded", o.seconds), format!("look for a long or blocking callback; node info {name}"));
        }
        if let Some(s) = n.state.as_deref().filter(|s| *s != "active") {
            l.add(Level::Warning, "lifecycle_not_active", name, format!("lifecycle state is '{s}'; it does no work until it is active"), format!("lifecycle list {name}"));
        }
    }
    let sim: BTreeMap<&String, bool> = o
        .nodes
        .iter()
        .filter_map(|(n, i)| Some((n, i.params.as_ref()?.get("use_sim_time")? == "True")))
        .collect();
    let on: Vec<&str> = sim.iter().filter(|(_, v)| **v).map(|(n, _)| n.as_str()).collect();
    let off: Vec<&str> = sim.iter().filter(|(_, v)| !**v).map(|(n, _)| n.as_str()).collect();
    let clock = o.topics.get("/clock").is_some_and(|t| !t.publishers.is_empty());
    if !on.is_empty() && !clock {
        l.add(Level::Error, "sim_time_without_clock", &on.join(", "), "use_sim_time is true but nothing publishes /clock: time stands still at 0, timers never fire".into(), "set use_sim_time to false, or start the simulator or bag player with --clock");
    } else if !on.is_empty() && !off.is_empty() {
        let (few, state) = if on.len() <= off.len() { (&on, "true") } else { (&off, "false") };
        l.add(Level::Warning, "mixed_sim_time", &few.join(", "), format!("use_sim_time is {state} here and the opposite in the other {} nodes: their stamps cannot be compared", sim.len() - few.len()), "param get NODE use_sim_time");
    }
}

fn seconds(ns: Option<i64>) -> String {
    ns.map_or_else(|| "none".into(), |n| format!("{} s", n as f64 / 1e9))
}

/// Why DDS will not connect this publisher and subscriber (request vs offer).
fn incompatible(offer: &Qos, want: &Qos) -> Vec<String> {
    let mut v = vec![];
    if offer.reliability == Rel::BestEffort && want.reliability == Rel::Reliable {
        v.push(format!("publisher is {}, subscriber wants {}", rel_name(offer.reliability), rel_name(want.reliability)));
    }
    if offer.durability == Dur::Volatile && want.durability == Dur::TransientLocal {
        v.push(format!("publisher is {}, subscriber wants {}", dur_name(offer.durability), dur_name(want.durability)));
    }
    let longer = |a: Option<i64>, b: Option<i64>| b.is_some_and(|b| a.is_none_or(|a| a > b));
    if longer(offer.deadline, want.deadline) {
        v.push(format!("publisher deadline is {}, subscriber wants {}", seconds(offer.deadline), seconds(want.deadline)));
    }
    if offer.liveliness == Live::Automatic && want.liveliness == Live::ManualByTopic {
        v.push("publisher liveliness is AUTOMATIC, subscriber wants MANUAL_BY_TOPIC".into());
    }
    if longer(offer.lease, want.lease) {
        v.push(format!("publisher liveliness lease is {}, subscriber wants {}", seconds(offer.lease), seconds(want.lease)));
    }
    v
}

fn names(peers: &[Peer]) -> String {
    let s: BTreeSet<&str> = peers.iter().map(|p| p.node.as_str()).collect();
    if s.is_empty() { "nobody".into() } else { s.into_iter().collect::<Vec<_>>().join(", ") }
}

fn connections(o: &Observation, name: &str, t: &Topic, l: &mut List) {
    if t.types.len() > 1 {
        let users: Vec<String> = t.types.iter().map(|ty| {
            let of = |p: &[Peer]| names(&p.iter().filter(|p| &p.ty == ty).cloned().collect::<Vec<_>>());
            format!("{ty} (published by {}, subscribed by {})", of(&t.publishers), of(&t.subscribers))
        }).collect();
        l.add(Level::Error, "type_mismatch", name, format!("used with different types, which never connect: {}", users.join("; ")), "make both sides use one type, or one of them another topic name");
    }
    let mut bad: BTreeMap<String, BTreeSet<(&str, &str)>> = BTreeMap::new();
    for p in &t.publishers {
        for s in t.subscribers.iter().filter(|s| s.ty == p.ty) {
            if o.rmw != "rmw_zenoh_cpp" {
                // Zenoh connects them whatever they ask for
                for why in incompatible(&p.qos, &s.qos) {
                    bad.entry(why).or_default().insert((&p.node, &s.node));
                }
            }
            if let (Some(a), Some(b)) = (&p.hash, &s.hash)
                && a != b
            {
                l.add(Level::Error, "type_version", name, format!("{} and {} were built with different definitions of {}", p.node, s.node, p.ty), "rebuild both against the same interface package");
            }
        }
    }
    for (why, pairs) in bad {
        let pairs: Vec<String> = pairs.into_iter().map(|(p, s)| format!("{p} -> {s}")).collect();
        l.add(Level::Error, "qos_incompatible", name, format!("no messages pass {}: {why}", pairs.join(", ")), format!("make the QoS of the two sides match; topic info -v {name}"));
    }
}

/// Types that a working source sends all the time, with or without news.
fn is_continuous(ty: &str) -> bool {
    (ty.starts_with("sensor_msgs/") && !ty.contains("/Joy")) || ["nav_msgs/msg/Odometry", "tf2_msgs/msg/TFMessage"].contains(&ty)
}

/// Fields for which the message definition says that NaN means "not measured".
fn may_be_nan(ty: &str, field: &str) -> bool {
    match ty {
        "sensor_msgs/msg/BatteryState" => field != "voltage",
        "sensor_msgs/msg/NavSatFix" => field == "altitude",
        "sensor_msgs/msg/MagneticField" => field.starts_with("magnetic_field."),
        _ => false,
    }
}

fn traffic(o: &Observation, name: &str, t: &Topic, l: &mut List) {
    let Some(m) = &t.traffic else { return };
    let by = names(&t.publishers);
    let continuous = t.types.iter().any(|t| is_continuous(t));
    if is_plumbing(name) || name == "/tf_static" {
        return;
    }
    if m.messages == 0 && !m.latched && continuous {
        l.add(Level::Error, "no_messages", name, format!("{by} has a publisher here but sent nothing in {:.0} s", o.seconds), format!("check whether {by} gets its own input or hardware data; its logs"));
    }
    if let (Some(gap), Some(quiet), Some(hz)) = (m.longest_gap, m.quiet_for, m.hz)
        && m.messages > 2
        && quiet > 3.0 * gap.max(1.0 / hz)
        && continuous
    {
        l.add(Level::Error, "messages_stopped", name, format!("{by} sent {hz:.1} Hz and then nothing for the last {quiet:.1} s"), format!("check {by} and its logs"));
    }
    let invalid: Vec<&str> = m.not_finite.iter().map(String::as_str).filter(|f| !t.types.iter().any(|ty| may_be_nan(ty, f))).collect();
    if !invalid.is_empty() {
        l.add(Level::Error, "invalid_numbers", name, format!("{by} sends NaN in: {}", invalid.join(", ")), format!("topic echo {name} --once"));
    }
    // Simulated stamps say nothing about this computer's clock, and bond (every lifecycle node of
    // Nav2) stamps with the steady clock, which starts at boot.
    let other_clock = o.topics.contains_key("/clock") || t.types.iter().any(|t| t == "bond/msg/Status");
    if let Some(age) = m.age.filter(|_| !m.latched && !other_clock) {
        if age > o.taken_at - o.seconds - 1.0 {
            l.add(Level::Warning, "stamp_zero", name, format!("{by} leaves header.stamp at 0; time filters and tf lookups will reject it"), "set the stamp from the node's clock");
        } else if age > o.seconds {
            l.add(Level::Error, "old_stamps", name, format!("messages from {by} arrive now but their stamps are {age:.1} s old: delayed data, or clocks that differ"), format!("topic delay {name}; compare the clocks of the two computers"));
        } else if age < -FUTURE_STAMP_S {
            l.add(Level::Error, "future_stamps", name, format!("stamps from {by} are {:.2} s in the future: clocks differ", -age), "compare the clocks of the two computers (chrony, ntp)");
        }
    }
}

fn distance(a: &str, b: &str) -> usize {
    let b: Vec<char> = b.chars().collect();
    let mut row: Vec<usize> = (0..=b.len()).collect();
    for (i, ca) in a.chars().enumerate() {
        let mut diagonal = row[0];
        row[0] = i + 1;
        for (j, cb) in b.iter().enumerate() {
            let cost = diagonal + usize::from(ca != *cb);
            diagonal = row[j + 1];
            row[j + 1] = cost.min(row[j] + 1).min(diagonal + 1);
        }
    }
    row[b.len()]
}

/// Two names that one typo, namespace or remap could turn into each other: the same
/// last part, one with an added word (`cmd_vel`, `cmd_vel_safe`), or few letters apart.
fn alike(a: &str, b: &str) -> bool {
    let words = |s: &str| s.rsplit('/').next().unwrap_or_default().split('_').map(String::from).collect::<BTreeSet<_>>();
    let (x, y) = (words(a), words(b));
    x.is_subset(&y) || y.is_subset(&x) || distance(a, b) * 3 <= a.len().max(b.len())
}

/// Nodes that people start to look at a robot: they subscribe, but do nothing with a message.
fn only_looks(node: &str) -> bool {
    let name = node.rsplit('/').next().unwrap_or_default();
    ["rosbag2_recorder", "rviz", "rqt", "foxglove_bridge", "rosbridge"].iter().any(|n| name.starts_with(n))
}

/// Subscriptions that nobody serves, next to a publisher that nobody hears.
fn unpublished(o: &Observation, l: &mut List) {
    for (name, t) in o.topics.iter().filter(|(n, t)| t.publishers.is_empty() && !is_plumbing(n)) {
        let near: Vec<&String> = o
            .topics
            .iter()
            .filter(|(other, u)| !u.publishers.is_empty() && u.types == t.types && alike(name, other))
            .map(|(n, _)| n)
            .collect();
        let who = names(&t.subscribers);
        let unheard = near.iter().any(|n| o.topics[*n].subscribers.iter().all(|s| only_looks(&s.node)));
        let near: Vec<String> = near.into_iter().map(|n| format!("{n} (by {})", names(&o.topics[n].publishers))).collect();
        let similar = if near.is_empty() { String::new() } else { format!("; the same type is published on {}", near.join(", ")) };
        let what = format!("{who} subscribes but nobody publishes{similar}");
        if unheard {
            l.add(Level::Error, "topic_name_mismatch", name, what, "remap one side to the other's topic name");
        } else {
            // a publisher with a subscriber of its own is no lost half: /cmd_vel next to an unused /cmd_vel_joy
            let level = if t.types.iter().any(|t| is_continuous(t)) { Level::Warning } else { Level::Note };
            l.add(level, "no_publisher", name, what, "start its source, or check the topic name");
        }
    }
}

fn services(o: &Observation, l: &mut List) {
    for (name, s) in o.services.iter().filter(|(_, s)| s.servers.is_empty()) {
        // an action is several services and one problem
        if let Some((action, part)) = name.split_once("/_action/") {
            if part == "send_goal" {
                l.add(Level::Warning, "no_action_server", action, format!("{} uses this action but no node serves it", s.clients.join(", ")), "start the server, or check the action name");
            }
        } else {
            l.add(Level::Warning, "no_service_server", name, format!("{} calls this service but no node serves it", s.clients.join(", ")), "start the server, or check the service name");
        }
    }
}

fn frame(f: &str) -> &str {
    f.trim_start_matches('/')
}

fn transforms(o: &Observation, l: &mut List) {
    if o.transforms.is_empty() {
        return;
    }
    let mut parents: BTreeMap<&str, BTreeSet<&str>> = BTreeMap::new();
    for t in &o.transforms {
        parents.entry(frame(&t.child)).or_default().insert(frame(&t.parent));
        if let Some(age) = t.age.filter(|a| *a > o.seconds && !o.topics.contains_key("/clock")) {
            l.add(Level::Error, "old_transform", &t.child, format!("transform {} -> {} is stamped {age:.1} s in the past", t.parent, t.child), "check the node that publishes it");
        }
    }
    for (child, p) in parents.iter().filter(|(_, p)| p.len() > 1) {
        l.add(Level::Error, "frame_two_parents", child, format!("frame has several parents ({}), so it jumps between them", p.iter().copied().collect::<Vec<_>>().join(", ")), "find both publishers with topic info -v /tf and stop one");
    }
    let all: BTreeSet<&str> = parents.iter().flat_map(|(c, p)| p.iter().copied().chain([*c])).collect();
    let roots: Vec<&str> = all.iter().copied().filter(|f| !parents.contains_key(f)).collect();
    if roots.len() > 1 {
        let trees: Vec<String> = roots.iter().map(|r| format!("{r} ({} frames)", all.iter().filter(|f| root(&parents, f) == Some(*r)).count())).collect();
        l.add(Level::Error, "tf_split", "/tf", format!("the transform tree is in {} separate parts, with the roots {}: nothing can be converted between them", roots.len(), trees.join(", ")), "a transform between them is missing; find the node that should publish it");
    }
    for (topic, t) in &o.topics {
        if let Some(f) = t.traffic.as_ref().and_then(|m| m.frame.as_deref())
            && !all.contains(frame(f))
            && !topic.starts_with("/tf")
        {
            l.add(Level::Error, "unknown_frame", topic, format!("messages are in frame '{f}', which is not in the transform tree"), format!("fix frame_id in {}, or publish a transform for '{f}'", names(&t.publishers)));
        }
    }
}

fn root<'a>(parents: &BTreeMap<&'a str, BTreeSet<&'a str>>, f: &&'a str) -> Option<&'a str> {
    let mut at = *f;
    // a loop would never end; a tree is at most as deep as it has frames
    for _ in 0..=parents.len() {
        match parents.get(at).and_then(|p| p.first()) {
            Some(p) => at = p,
            None => return Some(at),
        }
    }
    None
}

/// What the robot itself complains about.
fn reports(o: &Observation, l: &mut List) {
    for g in &o.logs {
        let level = if level_rank(&g.level) > 1 { Level::Error } else { Level::Warning };
        let times = if g.count > 1 { format!(" ({} times)", g.count) } else { String::new() };
        l.add(level, "log", &g.node, format!("{}{times}: {}", g.level, g.text), "");
    }
    for d in o.diagnostics.iter().filter(|d| d.level != "OK") {
        let level = if d.level == "ERROR" { Level::Error } else { Level::Warning };
        l.add(level, "diagnostics", &d.name, format!("{}: {}", d.level, d.message), "");
    }
}

// ---- comparison ------------------------------------------------------------------

/// Whether two rates differ by more than counting can explain: a message more or
/// less at the edges of the observation, and a quarter of ordinary jitter.
fn rate_changed(old: f64, new: f64, seconds: f64) -> bool {
    (old - new).abs() > 0.25 * old.max(new) + 1.0 / seconds.max(1.0)
}

/// What differs from `old`, a snapshot of the same robot when it worked.
pub fn compare(old: &Observation, new: &Observation) -> Vec<Finding> {
    let mut l = List(vec![]);
    for (name, was) in &old.nodes {
        let Some(now) = new.nodes.get(name) else {
            l.add(Level::Error, "node_missing", name, "was running before and is not now".into(), "check its launch file and logs");
            continue;
        };
        if let (Some(a), Some(b)) = (&was.params, &now.params) {
            for key in a.keys().chain(b.keys()).collect::<BTreeSet<_>>() {
                let show = |v: Option<&String>| v.map_or_else(|| "(absent)".into(), String::clone);
                if a.get(key) != b.get(key) && !b.is_empty() {
                    l.add(Level::Warning, "parameter_changed", name, format!("{key}: {} -> {}", show(a.get(key)), show(b.get(key))), format!("param get {name} {key}"));
                }
            }
        }
        if was.state != now.state && now.state.is_some() {
            l.add(Level::Warning, "state_changed", name, format!("lifecycle state: {} -> {}", was.state.as_deref().unwrap_or("?"), now.state.as_deref().unwrap_or("?")), "");
        }
    }
    for name in new.nodes.keys().filter(|n| !old.nodes.contains_key(*n)) {
        l.add(Level::Note, "node_new", name, "was not running before".into(), "");
    }
    for (name, was) in old.topics.iter().filter(|(n, _)| !is_plumbing(n)) {
        let empty = Topic::default();
        let now = new.topics.get(name).unwrap_or(&empty);
        let set = |p: &[Peer]| p.iter().map(|p| p.node.clone()).collect::<BTreeSet<_>>();
        // a missing node is reported once, as a node
        let lost = |a: &[Peer], b: &[Peer]| set(a).difference(&set(b)).filter(|n| new.nodes.contains_key(*n)).cloned().collect::<Vec<_>>().join(", ");
        for (what, who) in [("publishes", lost(&was.publishers, &now.publishers)), ("subscribes to", lost(&was.subscribers, &now.subscribers))] {
            if !who.is_empty() {
                l.add(Level::Error, "connection_lost", name, format!("{who} no longer {what} it"), format!("node info {who}"));
            }
        }
        for (a, b) in was.publishers.iter().chain(&was.subscribers).filter_map(|a| {
            let side = if was.publishers.iter().any(|p| std::ptr::eq(p, a)) { &now.publishers } else { &now.subscribers };
            side.iter().find(|b| b.node == a.node).map(|b| (a, b))
        }) {
            if (a.qos.reliability, a.qos.durability) != (b.qos.reliability, b.qos.durability) {
                let q = |q: &Qos| format!("{}/{}", rel_name(q.reliability), dur_name(q.durability));
                l.add(Level::Warning, "qos_changed", name, format!("{}: {} -> {}", a.node, q(&a.qos), q(&b.qos)), "");
            }
            if a.ty != b.ty {
                l.add(Level::Warning, "type_changed", name, format!("{}: {} -> {}", a.node, a.ty, b.ty), "");
            }
        }
        if let (Some(a), Some(b)) = (&was.traffic, &now.traffic) {
            let (x, y) = (a.hz.unwrap_or(0.0), b.hz.unwrap_or(0.0));
            if !a.latched && a.hz.is_some() && rate_changed(x, y, old.seconds.min(new.seconds)) {
                l.add(Level::Error, "rate_changed", name, format!("{x:.1} Hz -> {y:.1} Hz (published by {})", names(&now.publishers)), format!("topic hz {name}"));
            }
            if let (Some(a), Some(b)) = (&a.frame, &b.frame)
                && a != b
            {
                l.add(Level::Warning, "frame_changed", name, format!("frame_id: {a} -> {b}"), "");
            }
        }
    }
    let edges = |o: &Observation| o.transforms.iter().map(|t| (t.parent.clone(), t.child.clone())).collect::<BTreeSet<_>>();
    let (a, b) = (edges(old), edges(new));
    for (p, c) in a.difference(&b) {
        l.add(Level::Error, "transform_missing", c, format!("transform {p} -> {c} is no longer published"), "");
    }
    for (p, c) in b.difference(&a) {
        l.add(Level::Note, "transform_new", c, format!("transform {p} -> {c} was not there before"), "");
    }
    l.0.sort_by_key(|f| f.level);
    l.0
}

#[cfg(test)]
mod tests {
    use super::super::observe::*;
    use super::*;

    fn peer(node: &str, ty: &str, qos: Qos) -> Peer {
        Peer { node: node.into(), ty: ty.into(), qos, hash: None }
    }

    fn topic(ty: &str, publishers: &[&str], subscribers: &[&str], hz: Option<f64>) -> Topic {
        let of = |v: &[&str]| v.iter().map(|n| peer(n, ty, Qos::default())).collect::<Vec<_>>();
        Topic {
            types: vec![ty.into()],
            publishers: of(publishers),
            subscribers: of(subscribers),
            traffic: (!publishers.is_empty()).then(|| Traffic {
                messages: hz.map_or(0, |h| (h * 3.0) as usize),
                hz,
                longest_gap: hz.map(|h| 1.0 / h),
                quiet_for: hz.map(|_| 0.0),
                age: hz.map(|_| 0.01),
                ..Default::default()
            }),
            not_measured: None,
        }
    }

    const SCAN: &str = "sensor_msgs/msg/LaserScan";

    fn robot() -> Observation {
        let mut o = Observation { seconds: 3.0, taken_at: 1.8e9, rmw: "rmw_cyclonedds_cpp".into(), ..Default::default() };
        for n in ["/lidar", "/slam"] {
            o.nodes.insert(n.into(), Node { instances: 1, params: Some([("use_sim_time".to_string(), "False".to_string())].into()), ..Default::default() });
        }
        o.topics.insert("/scan".into(), topic(SCAN, &["/lidar"], &["/slam"], Some(10.0)));
        for (parent, child) in [("map", "odom"), ("odom", "base")] {
            o.transforms.push(Transform { parent: parent.into(), child: child.into(), is_static: false, age: Some(0.01) });
        }
        o
    }

    fn rules(v: &[Finding]) -> Vec<&'static str> {
        v.iter().map(|f| f.rule).collect()
    }

    #[test]
    fn healthy_robot_has_no_findings() {
        assert_eq!(find(&robot()), vec![]);
        assert_eq!(compare(&robot(), &robot()), vec![]);
    }

    #[test]
    fn qos() {
        let mut o = robot();
        o.topics.get_mut("/scan").unwrap().publishers[0].qos.reliability = Rel::BestEffort;
        let f = find(&o);
        assert_eq!(rules(&f), ["qos_incompatible"]);
        assert!(f[0].what.contains("/lidar -> /slam"), "{}", f[0].what);
        // the reverse connects, and Zenoh connects everything
        o.rmw = "rmw_zenoh_cpp".into();
        assert!(find(&o).is_empty());
        let t = o.topics.get_mut("/scan").unwrap();
        std::mem::swap(&mut t.publishers[0].qos, &mut t.subscribers[0].qos);
        o.rmw = "rmw_cyclonedds_cpp".into();
        assert!(find(&o).is_empty());
        let limit = |d| Qos { deadline: d, ..Qos::default() };
        assert_eq!(incompatible(&limit(None), &limit(Some(5))).len(), 1);
        assert_eq!(incompatible(&limit(Some(9)), &limit(Some(5))).len(), 1);
        assert!(incompatible(&limit(Some(5)), &limit(Some(5))).is_empty());
        assert!(incompatible(&limit(Some(5)), &limit(None)).is_empty());
    }

    #[test]
    fn wrong_topic_name() {
        let mut o = robot();
        o.topics.get_mut("/scan").unwrap().subscribers.clear();
        o.topics.insert("/lidar/scan".into(), topic(SCAN, &[], &["/slam"], None));
        let f = find(&o);
        assert_eq!(rules(&f), ["topic_name_mismatch"]);
        assert!(f[0].what.contains("/scan (by /lidar)"), "{}", f[0].what);
        o.topics.insert("/initialpose".into(), topic("geometry_msgs/msg/PoseWithCovarianceStamped", &[], &["/slam"], None));
        assert_eq!(find(&o).last().unwrap().level, Level::Note);
        // an optional input of a multiplexer, next to its connected output
        let twist = "geometry_msgs/msg/Twist";
        o = robot();
        o.topics.insert("/cmd_vel".into(), topic(twist, &["/lidar"], &["/slam"], Some(10.0)));
        o.topics.insert("/cmd_vel_joy".into(), topic(twist, &[], &["/lidar"], None));
        let f = find(&o);
        assert_eq!((rules(&f), f[0].level), (vec!["no_publisher"], Level::Note));
        assert!(f[0].what.contains("/cmd_vel (by /lidar)"), "{}", f[0].what);
        // recording or showing a topic does not make it the right one
        o.topics.insert("/cmd_vel".into(), topic(twist, &["/lidar"], &["/rosbag2_recorder", "/rviz2"], Some(10.0)));
        assert_eq!(rules(&find(&o)), ["topic_name_mismatch"]);
        assert!(alike("/cmd_vel", "/cmd_vell") && alike("/a/scan", "/scan") && alike("/cmd_vel_safe", "/cmd_vel") && !alike("/map", "/battery"));
    }

    #[test]
    fn quiet_sensor_but_not_quiet_events() {
        let mut o = robot();
        o.topics.insert("/scan".into(), topic(SCAN, &["/lidar"], &["/slam"], None));
        o.topics.insert("/button".into(), topic("std_msgs/msg/Bool", &["/lidar"], &["/slam"], None));
        assert_eq!(rules(&find(&o)), ["no_messages"]);
        o = robot();
        o.topics.get_mut("/scan").unwrap().traffic.as_mut().unwrap().quiet_for = Some(1.0);
        assert_eq!(rules(&find(&o)), ["messages_stopped"]);
    }

    #[test]
    fn time() {
        let mut o = robot();
        let set = |o: &mut Observation, age| o.topics.get_mut("/scan").unwrap().traffic.as_mut().unwrap().age = Some(age);
        for (age, rule) in [(30.0, "old_stamps"), (-2.0, "future_stamps"), (1.8e9, "stamp_zero")] {
            set(&mut o, age);
            assert_eq!(rules(&find(&o)), [rule], "{age}");
        }
        set(&mut o, 0.0);
        let mut bond = topic("bond/msg/Status", &["/slam"], &["/lidar"], Some(10.0));
        bond.traffic.as_mut().unwrap().age = Some(1.7e9);
        o.topics.insert("/bond".into(), bond);
        assert_eq!(find(&o), vec![]);
        o.nodes.get_mut("/slam").unwrap().params = Some([("use_sim_time".to_string(), "True".to_string())].into());
        assert_eq!(rules(&find(&o)), ["sim_time_without_clock"]);
        o.topics.insert("/clock".into(), topic("rosgraph_msgs/msg/Clock", &["/sim"], &["/slam"], Some(100.0)));
        assert_eq!(rules(&find(&o)), ["mixed_sim_time"]);
    }

    #[test]
    fn nan_that_means_not_measured() {
        let mut o = robot();
        let with = |ty, fields: &[&str]| {
            let mut t = topic(ty, &["/lidar"], &["/slam"], Some(1.0));
            t.traffic.as_mut().unwrap().not_finite = fields.iter().map(|f| f.to_string()).collect();
            t
        };
        o.topics.insert("/battery".into(), with("sensor_msgs/msg/BatteryState", &["temperature", "cell_voltage"]));
        o.topics.insert("/fix".into(), with("sensor_msgs/msg/NavSatFix", &["altitude"]));
        assert_eq!(find(&o), vec![]);
        o.topics.insert("/battery".into(), with("sensor_msgs/msg/BatteryState", &["voltage", "current"]));
        o.topics.insert("/fix".into(), with("sensor_msgs/msg/NavSatFix", &["latitude"]));
        let f = find(&o);
        assert_eq!(rules(&f), ["invalid_numbers", "invalid_numbers"]);
        assert!(f[0].what.ends_with("sends NaN in: voltage"), "{}", f[0].what);
    }

    #[test]
    fn transform_tree() {
        let mut o = robot();
        o.transforms.remove(0);
        o.transforms.push(Transform { parent: "map".into(), child: "goal".into(), is_static: true, age: None });
        let f = find(&o);
        assert_eq!(rules(&f), ["tf_split"]);
        assert!(f[0].what.contains("map (2 frames), odom (2 frames)"), "{}", f[0].what);
        o = robot();
        o.transforms.push(Transform { parent: "map".into(), child: "base".into(), is_static: false, age: None });
        assert_eq!(rules(&find(&o)), ["frame_two_parents"]);
        o = robot();
        o.topics.get_mut("/scan").unwrap().traffic.as_mut().unwrap().frame = Some("laser".into());
        assert_eq!(rules(&find(&o)), ["unknown_frame"]);
        // a loop has no root and must not hang
        o = robot();
        o.transforms.push(Transform { parent: "base".into(), child: "map".into(), is_static: false, age: None });
        find(&o);
    }

    #[test]
    fn nodes_and_reports() {
        let mut o = robot();
        let n = o.nodes.get_mut("/slam").unwrap();
        (n.instances, n.silent, n.state) = (2, true, Some("inactive".into()));
        o.logs.push(Log { level: "ERROR".into(), node: "slam".into(), text: "no scan".into(), count: 4 });
        o.diagnostics.push(Status { name: "battery".into(), level: "WARN".into(), message: "low".into() });
        assert_eq!(rules(&find(&o)), ["duplicate_node", "node_not_responding", "log", "lifecycle_not_active", "diagnostics"]);
    }

    #[test]
    fn changes() {
        let (old, mut new) = (robot(), robot());
        new.topics.get_mut("/scan").unwrap().traffic.as_mut().unwrap().hz = Some(4.0);
        new.nodes.get_mut("/slam").unwrap().params = Some([("use_sim_time".to_string(), "False".to_string()), ("x".into(), "1".into())].into());
        new.transforms.remove(0);
        assert_eq!(rules(&compare(&old, &new)), ["rate_changed", "transform_missing", "parameter_changed"]);
        new = robot();
        new.nodes.remove("/lidar");
        new.topics.remove("/scan");
        // the subscriber's side is still a lost connection of a running node
        assert_eq!(rules(&compare(&old, &new)), ["node_missing", "connection_lost"]);
        assert!(!rate_changed(10.0, 9.0, 3.0) && !rate_changed(1.0, 1.3, 3.0) && rate_changed(10.0, 0.0, 3.0));
    }

    #[test]
    fn snapshot_survives_json() {
        let text = serde_json::to_string(&robot()).unwrap();
        let back: Observation = serde_json::from_str(&text).unwrap();
        assert_eq!(compare(&robot(), &back), vec![]);
        assert_eq!(serde_json::to_string(&back).unwrap(), text);
    }
}
