//! rosbag2 bag metadata (`metadata.yaml`, format version 9 as written by
//! ROS 2 Jazzy) and the offered-QoS YAML stored per topic.

use anyhow::{Context, Result, anyhow};
use std::fmt::Write;
use yaml_rust2::{Yaml, YamlLoader};

/// rosbag2 metadata format version written by Jazzy.
pub const METADATA_VERSION: i64 = 9;
pub const METADATA_FILE: &str = "metadata.yaml";
pub const STORAGE_MCAP: &str = "mcap";
pub const STORAGE_SQLITE3: &str = "sqlite3";
pub const SERIALIZATION_CDR: &str = "cdr";
/// rmw "infinite" duration as written by rosbag2 (`{sec: i64::MAX / 1e9, nsec: i64::MAX % 1e9}`).
pub const INFINITE_NS: i64 = i64::MAX;
const NANOS_PER_SEC: i64 = 1_000_000_000;

/// One offered QoS profile, in rosbag2's vocabulary.
#[derive(Debug, Clone, PartialEq)]
pub struct OfferedQos {
    /// `keep_last`, `keep_all`, `system_default`, `unknown`
    pub history: String,
    pub depth: u32,
    /// `reliable`, `best_effort`, `system_default`, ...
    pub reliability: String,
    /// `volatile`, `transient_local`, ...
    pub durability: String,
    /// `None` = infinite
    pub deadline_ns: Option<i64>,
    pub lifespan_ns: Option<i64>,
    /// `automatic`, `manual_by_topic`, ...
    pub liveliness: String,
    pub liveliness_lease_ns: Option<i64>,
    pub avoid_ros_namespace_conventions: bool,
}

impl Default for OfferedQos {
    fn default() -> Self {
        OfferedQos {
            history: "keep_last".into(),
            depth: 10,
            reliability: "reliable".into(),
            durability: "volatile".into(),
            deadline_ns: None,
            lifespan_ns: None,
            liveliness: "automatic".into(),
            liveliness_lease_ns: None,
            avoid_ros_namespace_conventions: false,
        }
    }
}

fn duration_yaml(out: &mut String, indent: &str, key: &str, ns: Option<i64>) {
    let ns = ns.unwrap_or(INFINITE_NS);
    let _ = write!(out, "{indent}{key}:\n{indent}  sec: {}\n{indent}  nsec: {}\n", ns / NANOS_PER_SEC, ns % NANOS_PER_SEC);
}

/// YAML sequence of profiles, each line prefixed with `indent`.
pub fn qos_profiles_yaml(profiles: &[OfferedQos], indent: &str) -> String {
    let mut out = String::new();
    for q in profiles {
        let _ = writeln!(out, "{indent}- history: {}", q.history);
        let inner = format!("{indent}  ");
        let _ = writeln!(out, "{inner}depth: {}", q.depth);
        let _ = writeln!(out, "{inner}reliability: {}", q.reliability);
        let _ = writeln!(out, "{inner}durability: {}", q.durability);
        duration_yaml(&mut out, &inner, "deadline", q.deadline_ns);
        duration_yaml(&mut out, &inner, "lifespan", q.lifespan_ns);
        let _ = writeln!(out, "{inner}liveliness: {}", q.liveliness);
        duration_yaml(&mut out, &inner, "liveliness_lease_duration", q.liveliness_lease_ns);
        let _ = writeln!(out, "{inner}avoid_ros_namespace_conventions: {}", q.avoid_ros_namespace_conventions);
    }
    out
}

/// The string stored in MCAP channel metadata and the sqlite3 `topics`
/// table (`offered_qos_profiles`), as yaml-cpp's `Dump` writes it.
pub fn qos_profiles_string(profiles: &[OfferedQos]) -> String {
    if profiles.is_empty() {
        return "[]".into();
    }
    qos_profiles_yaml(profiles, "").trim_end().to_string()
}

fn yaml_duration(y: &Yaml) -> Option<i64> {
    let sec = y["sec"].as_i64()?;
    let nsec = y["nsec"].as_i64()?;
    // Foxy-era "infinite" encodings (see rosbag2_storage/qos.cpp).
    if (sec == 0x7FFF_FFFF && (nsec == 0xFFFF_FFFF || nsec == 0x7FFF_FFFF)) || sec >= INFINITE_NS / NANOS_PER_SEC {
        return None;
    }
    let ns = sec.checked_mul(NANOS_PER_SEC)?.checked_add(nsec)?;
    if ns >= INFINITE_NS - NANOS_PER_SEC { None } else { Some(ns) }
}

/// Policy names of metadata version <= 8 (stored as rmw enum integers).
fn policy_from_int(kind: &str, v: i64) -> &'static str {
    match (kind, v) {
        (_, 0) => "system_default",
        ("history", 1) => "keep_last",
        ("history", 2) => "keep_all",
        ("reliability", 1) => "reliable",
        ("reliability", 2) => "best_effort",
        ("durability", 1) => "transient_local",
        ("durability", 2) => "volatile",
        ("liveliness", 1) => "automatic",
        ("liveliness", 3) => "manual_by_topic",
        ("reliability", 3) | ("durability", 3) => "best_available",
        _ => "unknown",
    }
}

pub fn qos_from_yaml(y: &Yaml) -> OfferedQos {
    let s = |k: &str, d: &str| match &y[k] {
        Yaml::String(s) => s.clone(),
        Yaml::Integer(i) => policy_from_int(k, *i).to_string(),
        _ => d.to_string(),
    };
    OfferedQos {
        history: s("history", "keep_last"),
        depth: y["depth"].as_i64().unwrap_or(0) as u32,
        reliability: s("reliability", "reliable"),
        durability: s("durability", "volatile"),
        deadline_ns: yaml_duration(&y["deadline"]),
        lifespan_ns: yaml_duration(&y["lifespan"]),
        liveliness: s("liveliness", "automatic"),
        liveliness_lease_ns: yaml_duration(&y["liveliness_lease_duration"]),
        avoid_ros_namespace_conventions: y["avoid_ros_namespace_conventions"].as_bool().unwrap_or(false),
    }
}

/// Parse an `offered_qos_profiles` YAML string (from MCAP channel metadata).
pub fn parse_qos_profiles(text: &str) -> Vec<OfferedQos> {
    match YamlLoader::load_from_str(text).ok().and_then(|d| d.into_iter().next()) {
        Some(Yaml::Array(a)) => a.iter().map(qos_from_yaml).collect(),
        _ => vec![],
    }
}

/// Topic metadata (`rosbag2_storage::TopicMetadata`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TopicMeta {
    pub name: String,
    pub type_name: String,
    pub serialization_format: String,
    pub offered_qos: Vec<OfferedQos>,
    pub type_hash: String,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct TopicInfo {
    pub name: String,
    pub type_name: String,
    pub serialization_format: String,
    pub offered_qos: Vec<OfferedQos>,
    pub type_hash: String,
    pub message_count: u64,
}

impl TopicInfo {
    pub fn meta(&self) -> TopicMeta {
        TopicMeta {
            name: self.name.clone(),
            type_name: self.type_name.clone(),
            serialization_format: self.serialization_format.clone(),
            offered_qos: self.offered_qos.clone(),
            type_hash: self.type_hash.clone(),
        }
    }
    pub fn from_meta(m: &TopicMeta, message_count: u64) -> TopicInfo {
        TopicInfo {
            name: m.name.clone(),
            type_name: m.type_name.clone(),
            serialization_format: m.serialization_format.clone(),
            offered_qos: m.offered_qos.clone(),
            type_hash: m.type_hash.clone(),
            message_count,
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct FileInfo {
    pub path: String,
    pub starting_time_ns: i64,
    pub duration_ns: i64,
    pub message_count: u64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct BagMetadata {
    pub version: i64,
    /// Not serialized: size of the bag on disk.
    pub bag_size: u64,
    pub storage_identifier: String,
    pub duration_ns: i64,
    pub starting_time_ns: i64,
    pub message_count: u64,
    pub topics: Vec<TopicInfo>,
    pub compression_format: String,
    pub compression_mode: String,
    pub relative_file_paths: Vec<String>,
    pub files: Vec<FileInfo>,
    /// `--custom-data` key/value pairs, in insertion order.
    pub custom_data: Vec<(String, String)>,
    pub ros_distro: String,
}

impl Default for BagMetadata {
    fn default() -> Self {
        BagMetadata {
            version: METADATA_VERSION,
            bag_size: 0,
            storage_identifier: String::new(),
            duration_ns: 0,
            starting_time_ns: 0,
            message_count: 0,
            topics: vec![],
            compression_format: String::new(),
            compression_mode: String::new(),
            relative_file_paths: vec![],
            files: vec![],
            custom_data: vec![],
            ros_distro: String::new(),
        }
    }
}

/// Emit a scalar string the way yaml-cpp does: plain when safe, otherwise
/// double-quoted.
pub fn yaml_scalar(s: &str) -> String {
    let needs_quotes = s.is_empty()
        || s.starts_with([' ', '-', '?', ':', ',', '[', ']', '{', '}', '#', '&', '*', '!', '|', '>', '\'', '"', '%', '@', '`'])
        || s.ends_with(' ')
        || s.contains(": ")
        || s.contains(" #")
        || s.contains('\n')
        || matches!(s, "~" | "null" | "Null" | "NULL" | "true" | "True" | "TRUE" | "false" | "False" | "FALSE" | "yes" | "no" | "on" | "off");
    if !needs_quotes {
        return s.to_string();
    }
    let mut o = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => o.push_str("\\\""),
            '\\' => o.push_str("\\\\"),
            '\n' => o.push_str("\\n"),
            '\t' => o.push_str("\\t"),
            c => o.push(c),
        }
    }
    o.push('"');
    o
}

fn yaml_str(y: &Yaml) -> Option<String> {
    match y {
        Yaml::String(s) | Yaml::Real(s) => Some(s.clone()),
        Yaml::Integer(i) => Some(i.to_string()),
        Yaml::Boolean(b) => Some(b.to_string()),
        Yaml::Null => Some(String::new()),
        _ => None,
    }
}

impl BagMetadata {
    /// Body of the metadata (without the `rosbag2_bagfile_information` root),
    /// indented by `indent`. This is also the MCAP `serialized_metadata` and
    /// the sqlite3 `metadata` table content.
    pub fn body_yaml(&self, indent: &str) -> String {
        let i = indent;
        let mut o = String::new();
        let _ = writeln!(o, "{i}version: {}", self.version);
        let _ = writeln!(o, "{i}storage_identifier: {}", yaml_scalar(&self.storage_identifier));
        let _ = writeln!(o, "{i}duration:\n{i}  nanoseconds: {}", self.duration_ns);
        let _ = writeln!(o, "{i}starting_time:\n{i}  nanoseconds_since_epoch: {}", self.starting_time_ns);
        let _ = writeln!(o, "{i}message_count: {}", self.message_count);
        if self.topics.is_empty() {
            let _ = writeln!(o, "{i}topics_with_message_count:\n{i}  []");
        } else {
            let _ = writeln!(o, "{i}topics_with_message_count:");
            for t in &self.topics {
                let _ = writeln!(o, "{i}  - topic_metadata:");
                let ti = format!("{i}      ");
                let _ = writeln!(o, "{ti}name: {}", yaml_scalar(&t.name));
                let _ = writeln!(o, "{ti}type: {}", yaml_scalar(&t.type_name));
                let _ = writeln!(o, "{ti}serialization_format: {}", yaml_scalar(&t.serialization_format));
                if t.offered_qos.is_empty() {
                    let _ = writeln!(o, "{ti}offered_qos_profiles:\n{ti}  []");
                } else {
                    let _ = writeln!(o, "{ti}offered_qos_profiles:");
                    o.push_str(&qos_profiles_yaml(&t.offered_qos, &format!("{ti}  ")));
                }
                let _ = writeln!(o, "{ti}type_description_hash: {}", yaml_scalar(&t.type_hash));
                let _ = writeln!(o, "{i}    message_count: {}", t.message_count);
            }
        }
        let _ = writeln!(o, "{i}compression_format: {}", yaml_scalar(&self.compression_format));
        let _ = writeln!(o, "{i}compression_mode: {}", yaml_scalar(&self.compression_mode));
        if self.relative_file_paths.is_empty() {
            let _ = writeln!(o, "{i}relative_file_paths:\n{i}  []");
        } else {
            let _ = writeln!(o, "{i}relative_file_paths:");
            for f in &self.relative_file_paths {
                let _ = writeln!(o, "{i}  - {}", yaml_scalar(f));
            }
        }
        if self.files.is_empty() {
            let _ = writeln!(o, "{i}files:\n{i}  []");
        } else {
            let _ = writeln!(o, "{i}files:");
            for f in &self.files {
                let _ = writeln!(o, "{i}  - path: {}", yaml_scalar(&f.path));
                let _ = writeln!(o, "{i}    starting_time:\n{i}      nanoseconds_since_epoch: {}", f.starting_time_ns);
                let _ = writeln!(o, "{i}    duration:\n{i}      nanoseconds: {}", f.duration_ns);
                let _ = writeln!(o, "{i}    message_count: {}", f.message_count);
            }
        }
        if self.custom_data.is_empty() {
            let _ = writeln!(o, "{i}custom_data: ~");
        } else {
            let _ = writeln!(o, "{i}custom_data:");
            for (k, v) in &self.custom_data {
                let _ = writeln!(o, "{i}  {}: {}", yaml_scalar(k), yaml_scalar(v));
            }
        }
        let _ = write!(o, "{i}ros_distro: {}", yaml_scalar(&self.ros_distro));
        o
    }

    /// Full `metadata.yaml` content (rosbag2 writes no trailing newline).
    pub fn to_yaml(&self) -> String {
        format!("rosbag2_bagfile_information:\n{}", self.body_yaml("  "))
    }

    pub fn from_yaml(text: &str) -> Result<BagMetadata> {
        let docs = YamlLoader::load_from_str(text).context("parsing metadata.yaml")?;
        let root = docs.into_iter().next().ok_or_else(|| anyhow!("empty metadata.yaml"))?;
        let m = &root["rosbag2_bagfile_information"];
        if m.is_badvalue() {
            return Err(anyhow!("metadata.yaml has no rosbag2_bagfile_information"));
        }
        Self::from_node(m)
    }

    /// Parse the body (the content under `rosbag2_bagfile_information`, or a
    /// storage-embedded `serialized_metadata`).
    pub fn from_body_yaml(text: &str) -> Result<BagMetadata> {
        let docs = YamlLoader::load_from_str(text).context("parsing serialized metadata")?;
        let root = docs.into_iter().next().ok_or_else(|| anyhow!("empty serialized metadata"))?;
        Self::from_node(&root)
    }

    fn from_node(m: &Yaml) -> Result<BagMetadata> {
        let topics = m["topics_with_message_count"]
            .as_vec()
            .map(|v| {
                v.iter()
                    .map(|t| {
                        let tm = &t["topic_metadata"];
                        let qos = match &tm["offered_qos_profiles"] {
                            Yaml::Array(a) => a.iter().map(qos_from_yaml).collect(),
                            // Older formats store the profiles as a YAML string.
                            Yaml::String(s) => parse_qos_profiles(s),
                            _ => vec![],
                        };
                        TopicInfo {
                            name: yaml_str(&tm["name"]).unwrap_or_default(),
                            type_name: yaml_str(&tm["type"]).unwrap_or_default(),
                            serialization_format: yaml_str(&tm["serialization_format"]).unwrap_or_else(|| SERIALIZATION_CDR.into()),
                            offered_qos: qos,
                            type_hash: yaml_str(&tm["type_description_hash"]).unwrap_or_default(),
                            message_count: t["message_count"].as_i64().unwrap_or(0) as u64,
                        }
                    })
                    .collect()
            })
            .unwrap_or_default();
        let relative_file_paths: Vec<String> =
            m["relative_file_paths"].as_vec().map(|v| v.iter().filter_map(yaml_str).collect()).unwrap_or_default();
        let files = match m["files"].as_vec() {
            Some(v) => v
                .iter()
                .map(|f| FileInfo {
                    path: yaml_str(&f["path"]).unwrap_or_default(),
                    starting_time_ns: f["starting_time"]["nanoseconds_since_epoch"].as_i64().unwrap_or(0),
                    duration_ns: f["duration"]["nanoseconds"].as_i64().unwrap_or(0),
                    message_count: f["message_count"].as_i64().unwrap_or(0) as u64,
                })
                .collect(),
            None => vec![],
        };
        let custom_data = match &m["custom_data"] {
            Yaml::Hash(h) => h.iter().filter_map(|(k, v)| Some((yaml_str(k)?, yaml_str(v)?))).collect(),
            _ => vec![],
        };
        Ok(BagMetadata {
            version: m["version"].as_i64().unwrap_or(METADATA_VERSION),
            bag_size: 0,
            storage_identifier: yaml_str(&m["storage_identifier"]).unwrap_or_default(),
            duration_ns: m["duration"]["nanoseconds"].as_i64().unwrap_or(0),
            starting_time_ns: m["starting_time"]["nanoseconds_since_epoch"].as_i64().unwrap_or(0),
            message_count: m["message_count"].as_i64().unwrap_or(0) as u64,
            topics,
            compression_format: yaml_str(&m["compression_format"]).unwrap_or_default(),
            compression_mode: yaml_str(&m["compression_mode"]).unwrap_or_default(),
            relative_file_paths,
            files,
            custom_data,
            ros_distro: yaml_str(&m["ros_distro"]).unwrap_or_default(),
        })
    }

    /// Storage file paths in playback order: `files[].path` when present,
    /// otherwise `relative_file_paths`. For file-compressed bags the
    /// relative paths carry the compression extension.
    pub fn storage_paths(&self) -> Vec<String> {
        if !self.relative_file_paths.is_empty() { self.relative_file_paths.clone() } else { self.files.iter().map(|f| f.path.clone()).collect() }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_reference_metadata() {
        let reference = include_str!("../tests/fixtures/ref_metadata.yaml");
        let m = BagMetadata::from_yaml(reference).unwrap();
        assert_eq!(m.message_count, 10);
        assert_eq!(m.topics.len(), 2);
        assert_eq!(m.topics[0].offered_qos[0].reliability, "reliable");
        assert_eq!(m.topics[0].offered_qos[0].deadline_ns, None);
        // Byte-identical re-emission of what rosbag2 (yaml-cpp) wrote.
        assert_eq!(m.to_yaml(), reference);
    }

    #[test]
    fn custom_data_roundtrip() {
        let m = BagMetadata { custom_data: vec![("a".into(), "b".into())], ros_distro: "jazzy".into(), ..Default::default() };
        let back = BagMetadata::from_yaml(&m.to_yaml()).unwrap();
        assert_eq!(back.custom_data, vec![("a".to_string(), "b".to_string())]);
    }
}

/// `--qos-profile-overrides-path` YAML (`{topic: {reliability: ..., ...}}`),
/// validated like ros2bag's `interpret_dict_as_qos_profile`.
pub fn parse_qos_overrides(text: &str) -> Result<Vec<(String, OfferedQos)>> {
    let docs = YamlLoader::load_from_str(text).map_err(|e| anyhow!("{e}"))?;
    let Some(Yaml::Hash(h)) = docs.into_iter().next() else { return Ok(vec![]) };
    let mut out = vec![];
    for (topic, prof) in h {
        let topic = yaml_str(&topic).unwrap_or_default();
        let Yaml::Hash(p) = prof else { return Err(anyhow!("Unexpected key `{topic}` for QoS profile.")) };
        let mut q = OfferedQos { history: String::new(), depth: 0, liveliness: "system_default".into(), ..Default::default() };
        let mut depth_set = false;
        for (k, v) in p {
            let k = yaml_str(&k).unwrap_or_default();
            match k.as_str() {
                "deadline" | "lifespan" | "liveliness_lease_duration" => {
                    let ns = match &v {
                        Yaml::Null => Some(0),
                        Yaml::Hash(_) => {
                            let (Some(s), Some(n)) = (v["sec"].as_i64(), v["nsec"].as_i64()) else {
                                return Err(anyhow!("Time overrides must include both seconds (sec) and nanoseconds (nsec)."));
                            };
                            let ns = s * NANOS_PER_SEC + n;
                            if ns < 0 {
                                return Err(anyhow!("Time duration may not be a negative value."));
                            }
                            Some(ns)
                        }
                        _ => return Err(anyhow!("Time overrides must include both seconds (sec) and nanoseconds (nsec).")),
                    };
                    let ns = ns.filter(|n| *n != 0);
                    match k.as_str() {
                        "deadline" => q.deadline_ns = ns,
                        "lifespan" => q.lifespan_ns = ns,
                        _ => q.liveliness_lease_ns = ns,
                    }
                }
                "history" | "reliability" | "durability" | "liveliness" => {
                    let s = yaml_str(&v).unwrap_or_default().to_ascii_lowercase();
                    let ok = match k.as_str() {
                        "history" => matches!(s.as_str(), "keep_last" | "keep_all" | "system_default" | "unknown"),
                        "reliability" => matches!(s.as_str(), "reliable" | "best_effort" | "system_default" | "best_available" | "unknown"),
                        "durability" => matches!(s.as_str(), "volatile" | "transient_local" | "system_default" | "best_available" | "unknown"),
                        _ => matches!(s.as_str(), "automatic" | "manual_by_topic" | "system_default" | "best_available" | "unknown"),
                    };
                    if !ok {
                        return Err(anyhow!("'{s}'"));
                    }
                    match k.as_str() {
                        "history" => q.history = s,
                        "reliability" => q.reliability = s,
                        "durability" => q.durability = s,
                        _ => q.liveliness = s,
                    }
                }
                "depth" | "avoid_ros_namespace_conventions" => {
                    let n = v.as_i64().or_else(|| v.as_bool().map(i64::from)).unwrap_or(0);
                    if n < 0 {
                        return Err(anyhow!("`{k}` may not be a negative value."));
                    }
                    if k == "depth" {
                        q.depth = n as u32;
                        depth_set = true;
                    } else {
                        q.avoid_ros_namespace_conventions = n != 0;
                    }
                }
                other => return Err(anyhow!("Unexpected key `{other}` for QoS profile.")),
            }
        }
        if q.history.is_empty() {
            if !depth_set {
                return Err(anyhow!("History and/or depth settings are required."));
            }
            q.history = "keep_last".into();
        }
        out.push((topic, q));
    }
    Ok(out)
}

/// How a profile looks after a round trip through `rclcpp::QoS` (as when
/// rosbag2 reads topics back from storage): non-KEEP_LAST profiles get the
/// default depth 10.
pub fn rclcpp_normalized(mut q: OfferedQos) -> OfferedQos {
    if q.history != "keep_last" {
        q.depth = 10;
    }
    q
}
