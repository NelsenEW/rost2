//! `ros2 bag info` output, matching rosbag2_py's `format_bag_meta_data` and
//! `format_service_info`.

use crate::metadata::{BagMetadata, TopicInfo};
use crate::reader::Bag;
use crate::action::{self, Interface};
use crate::service_event::{self, REQUEST_RECEIVED, REQUEST_SENT, RESPONSE_RECEIVED, RESPONSE_SENT};
use anyhow::Result;
use chrono::{Local, TimeZone};
use std::collections::{BTreeMap, BTreeSet, HashMap};

const NANOS_PER_SEC: i64 = 1_000_000_000;
/// Width of the left column ("Topic information: ").
const INDENT: usize = 19;

/// rosbag2 `format_file_size`: binary units, one decimal above bytes.
pub fn format_size(bytes: u64) -> String {
    const UNITS: [&str; 5] = ["B", "KiB", "MiB", "GiB", "TiB"];
    let mut size = bytes as f64;
    let mut i = 0;
    while size >= 1024.0 && i < UNITS.len() - 1 {
        size /= 1024.0;
        i += 1;
    }
    if i == 0 { format!("{size:.0} {}", UNITS[i]) } else { format!("{size:.1} {}", UNITS[i]) }
}

fn split_ns(ns: i64) -> (i64, i64) {
    // std::chrono::duration_cast truncates toward zero.
    (ns / NANOS_PER_SEC, ns % NANOS_PER_SEC)
}

fn format_duration(ns: i64) -> String {
    let (s, f) = split_ns(ns);
    format!("{s}.{:09}", f.abs())
}

fn format_time(ns: i64) -> String {
    let (secs, frac) = split_ns(ns);
    let frac = frac.abs();
    let local = Local.timestamp_opt(secs, 0).single().map(|t| t.format("%b %e %Y %H:%M:%S").to_string()).unwrap_or_default();
    format!("{local}.{frac:09} ({secs}.{frac:09})")
}

/// `YYYY_MM_DD-HH_MM_SS` in local time, rosbag2's default bag folder suffix.
pub fn local_stamp_for_name(ns: i64) -> String {
    Local
        .timestamp_opt(ns.div_euclid(NANOS_PER_SEC), 0)
        .single()
        .map(|t| t.format("%Y_%m_%d-%H_%M_%S").to_string())
        .unwrap_or_else(|| "unknown_time".into())
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SortBy {
    Name,
    Type,
    Count,
}

impl SortBy {
    pub fn parse(s: &str) -> Option<SortBy> {
        match s.to_ascii_lowercase().as_str() {
            "name" => Some(SortBy::Name),
            "type" => Some(SortBy::Type),
            "count" => Some(SortBy::Count),
            _ => None,
        }
    }
}

pub struct InfoOptions {
    pub verbose: bool,
    pub topic_names_only: bool,
    pub sort: SortBy,
}

fn is_action(t: &TopicInfo) -> bool {
    action::parse_topic(&t.name, &t.type_name).is_some()
}

/// A service event topic that is not part of an action.
fn is_service(t: &TopicInfo) -> bool {
    !is_action(t) && service_event::is_service_event_topic(&t.name, &t.type_name)
}

/// One action of a bag; service counts are (requests, responses).
#[derive(Default)]
pub struct ActionInfo {
    pub name: String,
    pub type_name: String,
    pub serialization_format: String,
    /// Messages per interface topic.
    messages: HashMap<Interface, u64>,
    calls: HashMap<Interface, (u64, u64)>,
}

impl ActionInfo {
    fn count(&self, i: Interface) -> u64 {
        self.messages.get(&i).copied().unwrap_or(0)
    }

    fn total(&self) -> u64 {
        self.messages.values().sum()
    }
}

/// The entry of `topic`'s action in `actions`, created on first use.
fn action_entry<'a>(actions: &'a mut BTreeMap<String, ActionInfo>, topic: &str, ty: &str, format: &str) -> Option<(&'a mut ActionInfo, Interface)> {
    let (name, interface) = action::parse_topic(topic, ty)?;
    let e = actions
        .entry(name.clone())
        .or_insert_with(|| ActionInfo { name, serialization_format: format.to_string(), ..Default::default() });
    if e.type_name.is_empty() {
        e.type_name = action::action_type(ty).to_string();
    }
    Some((e, interface))
}

/// The action block shared by the plain and the verbose output; `tail` gives
/// the counts of a service interface.
fn format_actions(actions: &[&ActionInfo], size: impl Fn(&ActionInfo) -> String, tail: impl Fn(&ActionInfo, Interface) -> String) -> String {
    let mut o = format!("Actions:           {}\nAction information: ", actions.len());
    for a in actions {
        o.push_str(&format!(
            "\n  Action: {} | Type: {} | Topics: 2 | Service: 3 | {}Serialization Format: {}",
            a.name,
            a.type_name,
            size(a),
            a.serialization_format
        ));
        for i in [Interface::Feedback, Interface::Status] {
            o.push_str(&format!("\n    Topic: {} | Count: {}", i.name(), a.count(i)));
        }
        for i in [Interface::SendGoal, Interface::CancelGoal, Interface::GetResult] {
            o.push_str(&format!("\n    Service: {} | {}", i.name(), tail(a, i)));
        }
    }
    o
}

fn sorted<'a, T>(items: Vec<&'a T>, sort: SortBy, key: impl Fn(&T) -> (&str, &str, u64)) -> Vec<&'a T> {
    let mut v = items;
    match sort {
        SortBy::Name => v.sort_by(|a, b| key(a).0.cmp(key(b).0)),
        SortBy::Type => v.sort_by(|a, b| key(a).1.cmp(key(b).1)),
        SortBy::Count => v.sort_by(|a, b| key(a).2.cmp(&key(b).2)),
    }
    v
}

/// `format_bag_meta_data(metadata, verbose, only_topic, sizes, sort)`.
pub fn format_bag_metadata(m: &BagMetadata, verbose: bool, only_topic: bool, sizes: &BTreeMap<String, u64>, sort: SortBy) -> String {
    let pad = " ".repeat(INDENT);
    let topics: Vec<&TopicInfo> = sorted(m.topics.iter().collect(), sort, |t| (&t.name, &t.type_name, t.message_count));
    let services: Vec<&TopicInfo> = m.topics.iter().filter(|t| is_service(t)).collect();
    let service_msgs: u64 = services.iter().map(|t| t.message_count).sum();
    let mut actions: BTreeMap<String, ActionInfo> = BTreeMap::new();
    for t in &m.topics {
        if let Some((a, i)) = action_entry(&mut actions, &t.name, &t.type_name, &t.serialization_format) {
            a.messages.insert(i, t.message_count);
        }
    }
    let action_msgs: u64 = actions.values().map(ActionInfo::total).sum();
    let mut o = String::from("\n");
    o.push_str("Files:             ");
    if m.relative_file_paths.is_empty() {
        o.push('\n');
    } else {
        o.push_str(&m.relative_file_paths.join(&format!("\n{pad}")));
        o.push('\n');
    }
    o.push_str(&format!("Bag size:          {}\n", format_size(m.bag_size)));
    o.push_str(&format!("Storage id:        {}\n", m.storage_identifier));
    o.push_str(&format!("ROS Distro:        {}\n", if m.ros_distro.is_empty() { "unknown" } else { &m.ros_distro }));
    o.push_str(&format!("Duration:          {}s\n", format_duration(m.duration_ns)));
    o.push_str(&format!("Start:             {}\n", format_time(m.starting_time_ns)));
    o.push_str(&format!("End:               {}\n", format_time(m.starting_time_ns.wrapping_add(m.duration_ns))));
    o.push_str(&format!("Messages:          {}\n", m.message_count.wrapping_sub(service_msgs + action_msgs)));
    o.push_str("Topic information: ");
    let plain: Vec<&&TopicInfo> = topics.iter().filter(|t| !is_service(t) && !is_action(t)).collect();
    if plain.is_empty() {
        o.push('\n');
    }
    for (i, t) in plain.iter().enumerate() {
        if i > 0 {
            o.push_str(&pad);
        }
        let size = if verbose { format!("Size Contribution: {} | ", format_size(*sizes.get(&t.name).unwrap_or(&0))) } else { String::new() };
        o.push_str(&format!(
            "Topic: {} | Type: {} | Count: {} | {size}Serialization Format: {}\n",
            t.name, t.type_name, t.message_count, t.serialization_format
        ));
    }
    if !only_topic {
        o.push_str(&format!("Services:          {}\n", services.len()));
        o.push_str("Service information: ");
        if services.is_empty() {
            o.push('\n');
        }
        let services = sorted(services, sort, |t| (&t.name, &t.type_name, t.message_count));
        for (i, s) in services.iter().enumerate() {
            if i > 0 {
                o.push_str(&" ".repeat(INDENT + 2));
            }
            let size = if verbose { format!("Size Contribution: {} | ", format_size(*sizes.get(&s.name).unwrap_or(&0))) } else { String::new() };
            o.push_str(&format!(
                "Service: {} | Type: {} | Event Count: {} | {size}Serialization Format: {}\n",
                service_event::service_name(&s.name),
                service_event::service_type(&s.type_name),
                s.message_count,
                s.serialization_format
            ));
        }
        let actions = sorted(actions.values().collect(), sort, |a| (&a.name, &a.type_name, a.total()));
        // sic: rosbag2 0.33 prints get_result's count for send_goal
        let shown = |i| if i == Interface::SendGoal { Interface::GetResult } else { i };
        o.push_str(&format_actions(&actions, |_| String::new(), |a, i| format!("Event Count: {}", a.count(shown(i)))));
    }
    o
}

/// Request/response counts of one service in one file (`rosbag2_service_info_t`).
pub struct ServiceInfo {
    pub name: String,
    pub type_name: String,
    pub serialization_format: String,
    pub request_count: u64,
    pub response_count: u64,
}

/// The files `ros2 bag info -v` opens: `<uri>/<files[].path>` as given in
/// the metadata (for file-compressed bags these are the uncompressed names,
/// which rosbag2 then fails to open).
fn verbose_paths(bag: &Bag) -> Vec<std::path::PathBuf> {
    let root = bag.root.to_string_lossy();
    let root = root.trim_end_matches('/');
    bag.metadata.files.iter().map(|f| std::path::PathBuf::from(format!("{root}/{}", f.path))).collect()
}

/// Open one storage file like `StorageFactory::open_read_only`, logging and
/// failing the way rosbag2 does.
fn open_verbose(bag: &Bag, path: &std::path::Path) -> Result<Box<dyn crate::storage::StorageRead>> {
    let id = bag.storage_id();
    match crate::storage::open_read(path, &id) {
        Ok(s) => Ok(s),
        Err(e) => {
            let reason = if path.exists() { format!("{e:#}") } else if id == "sqlite3" {
                format!("Failed to read from bag: File '{}' does not exist!", path.display())
            } else {
                "No such file or directory".to_string()
            };
            crate::log::error("rosbag2_storage", &format!("Could not open '{}' with '{id}'. Error: {reason}", path.display()));
            crate::log::error("rosbag2_storage", &format!("Could not load/open plugin with storage id: '{id}'"));
            crate::log::info("rosbag2_storage", "Available storage plugins: 'sqlite3', 'mcap', ");
            anyhow::bail!("No plugin detected that could open file {}", path.display())
        }
    }
}

/// `Info::compute_messages_size_contribution` over the bag's files.
pub fn size_contributions(bag: &Bag) -> Result<BTreeMap<String, u64>> {
    let mut out = BTreeMap::new();
    for f in verbose_paths(bag) {
        let mut s = open_verbose(bag, &f)?;
        // rosbag2_cpp Info: the read order is set before reading, and an
        // unindexed MCAP file makes `info -v` fail.
        if !s.set_read_order_received() {
            anyhow::bail!("Failed to set read order on {}", f.display());
        }
        while let Some(m) = s.read_next()? {
            *out.entry(m.topic.to_string()).or_insert(0) += m.data.len() as u64;
        }
    }
    Ok(out)
}

/// `Info::read_service_and_action_info` for every file of the bag.
pub fn read_service_and_action_info(bag: &Bag) -> Result<(Vec<ServiceInfo>, Vec<ActionInfo>)> {
    let mut out = vec![];
    let mut all_actions = vec![];
    for f in verbose_paths(bag) {
        let mut s = open_verbose(bag, &f)?;
        let topics = s.topics();
        let mut actions: BTreeMap<String, ActionInfo> = BTreeMap::new();
        let mut interfaces: HashMap<String, (String, Interface)> = HashMap::new();
        for t in &topics {
            if let Some((a, i)) = action_entry(&mut actions, &t.name, &t.type_name, &t.serialization_format) {
                interfaces.insert(t.name.clone(), (a.name.clone(), i));
            }
        }
        let svc: Vec<_> =
            topics.iter().filter(|t| !interfaces.contains_key(&t.name) && service_event::is_service_event_topic(&t.name, &t.type_name)).collect();
        if svc.is_empty() && actions.is_empty() {
            continue;
        }
        type Seen = HashMap<[u8; 16], BTreeSet<i64>>;
        let mut req: HashMap<String, Seen> = HashMap::new();
        let mut resp: HashMap<String, Seen> = HashMap::new();
        let message_mode = bag.compression_mode() == crate::compression::CompressionMode::Message;
        while let Some(m) = s.read_next()? {
            if let Some((action, i)) = interfaces.get(&*m.topic) {
                if let Some(a) = actions.get_mut(action) {
                    *a.messages.entry(*i).or_insert(0) += 1;
                }
                if !i.is_service() {
                    continue;
                }
            } else if !svc.iter().any(|t| *t.name == *m.topic) {
                continue;
            }
            let data = if message_mode { crate::compression::decompress_message(&m.data)? } else { m.data };
            let Some(e) = service_event::parse_event_info(&data) else { anyhow::bail!("Failed to deserialize message from {} !", m.topic) };
            let map = match e.event_type {
                REQUEST_SENT | REQUEST_RECEIVED => &mut req,
                RESPONSE_SENT | RESPONSE_RECEIVED => &mut resp,
                _ => continue,
            };
            map.entry(m.topic.to_string()).or_default().entry(e.client_gid).or_default().insert(e.sequence_number);
        }
        let count = |m: &HashMap<String, Seen>, t: &str| m.get(t).map(|c| c.values().map(|s| s.len() as u64).sum()).unwrap_or(0);
        for t in svc {
            out.push(ServiceInfo {
                name: service_event::service_name(&t.name),
                type_name: service_event::service_type(&t.type_name),
                serialization_format: t.serialization_format.clone(),
                request_count: count(&req, &t.name),
                response_count: count(&resp, &t.name),
            });
        }
        for (topic, (action, i)) in &interfaces {
            if let Some(a) = actions.get_mut(action) {
                a.calls.insert(*i, (count(&req, topic), count(&resp, topic)));
            }
        }
        all_actions.extend(actions.into_values());
    }
    Ok((out, all_actions))
}

/// `format_action_info`.
pub fn format_action_info(actions: &[ActionInfo], sizes: &BTreeMap<String, u64>, sort: SortBy) -> String {
    let size = |a: &ActionInfo| {
        let total: u64 = Interface::ALL.iter().filter_map(|i| sizes.get(&i.topic(&a.name))).sum();
        format!("Size Contribution: {} | ", format_size(total))
    };
    let calls = |a: &ActionInfo, i| {
        let (requests, responses) = a.calls.get(&i).copied().unwrap_or_default();
        format!("Request Count: {requests} | Response Count: {responses}")
    };
    format_actions(&sorted(actions.iter().collect(), sort, |a| (&a.name, &a.type_name, a.total())), size, calls)
}

/// `format_service_info`.
pub fn format_service_info(services: &[ServiceInfo], sizes: &BTreeMap<String, u64>, verbose: bool, sort: SortBy) -> String {
    let head = "Service information: ";
    let mut o = format!("Services:          {}\n{head}", services.len());
    if services.is_empty() {
        o.push('\n');
    }
    let mut v: Vec<&ServiceInfo> = services.iter().collect();
    v.sort_by(|a, b| a.name.cmp(&b.name));
    let v = sorted(v, sort, |s| (&s.name, &s.type_name, s.request_count + s.response_count));
    for (i, s) in v.iter().enumerate() {
        if i > 0 {
            o.push_str(&" ".repeat(head.len()));
        }
        let size = if verbose {
            format!("Size Contribution: {} | ", format_size(*sizes.get(&service_event::event_topic(&s.name)).unwrap_or(&0)))
        } else {
            String::new()
        };
        o.push_str(&format!(
            "Service: {} | Type: {} | Request Count: {} | Response Count: {} | {size}Serialization Format: {}\n",
            s.name, s.type_name, s.request_count, s.response_count, s.serialization_format
        ));
    }
    o
}

/// Everything `ros2 bag info` prints to stdout.
pub fn format_info(bag: &Bag, opts: &InfoOptions) -> Result<String> {
    let m = &bag.metadata;
    let mut out = String::new();
    if opts.verbose {
        if opts.topic_names_only {
            out.push_str("Warning! You have set both the '-t' and '-v' parameters. The '-t' parameter will be ignored.\n");
        }
        let (services, actions) = read_service_and_action_info(bag)?;
        let sizes = size_contributions(bag)?;
        out.push_str(&format_bag_metadata(m, true, true, &sizes, opts.sort));
        out.push_str(&format_service_info(&services, &sizes, true, opts.sort));
        out.push_str(&format_action_info(&actions, &sizes, opts.sort));
        out.push('\n');
        return Ok(out);
    }
    if opts.topic_names_only {
        let topics = sorted(m.topics.iter().collect(), opts.sort, |t: &TopicInfo| (&t.name, &t.type_name, t.message_count));
        for t in topics.into_iter().filter(|t| !is_service(t) && !is_action(t)) {
            out.push_str(&t.name);
            out.push('\n');
        }
        return Ok(out);
    }
    out.push_str(&format_bag_metadata(m, false, false, &BTreeMap::new(), opts.sort));
    out.push('\n');
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn ref_bag_dir() -> PathBuf {
        // Assemble a bag dir from the fixtures (mcap + metadata) in a temp dir.
        // Unique per call: tests run in parallel within one process.
        static N: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
        let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!("rost2-ref-bag-{}-{n}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let fx = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures");
        std::fs::copy(fx.join("ref_metadata.yaml"), dir.join("metadata.yaml")).unwrap();
        std::fs::copy(fx.join("ref_bag_0.mcap"), dir.join("ref_bag_0.mcap")).unwrap();
        dir
    }

    #[test]
    fn info_matches_rosbag2() {
        // Fixture recorded in a UTC container.
        unsafe { std::env::set_var("TZ", "UTC") };
        let dir = ref_bag_dir();
        let bag = Bag::open(&dir).unwrap();
        let fx = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures");
        let plain = format_info(&bag, &InfoOptions { verbose: false, topic_names_only: false, sort: SortBy::Name }).unwrap();
        assert_eq!(plain, std::fs::read_to_string(fx.join("ref_info.txt")).unwrap());
        let verbose = format_info(&bag, &InfoOptions { verbose: true, topic_names_only: false, sort: SortBy::Name }).unwrap();
        assert_eq!(verbose, std::fs::read_to_string(fx.join("ref_info_v.txt")).unwrap());
        // A bare .mcap file yields the same numbers from its summary.
        let bare = Bag::open(&dir.join("ref_bag_0.mcap")).unwrap();
        assert_eq!(bare.metadata.message_count, 10);
        assert_eq!(bare.metadata.ros_distro, "jazzy");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
