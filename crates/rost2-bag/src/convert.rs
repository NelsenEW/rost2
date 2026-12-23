//! `rosbag2_transport::bag_rewrite` (`ros2 bag convert`): merge input bags
//! in receive-time order into one or more output bags described by a YAML
//! file of StorageOptions/RecordOptions dicts.

use crate::compression::CompressionMode;
use crate::metadata::{OfferedQos, TopicMeta};
use crate::reader::Bag;
use crate::storage::{MessageDefinition, RawMessage};
use crate::topic_filter::{RecordFilter, TopicFilter};
use crate::writer::{SequentialWriter, WriterOptions};
use anyhow::{Result, anyhow, bail};
use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};
use yaml_rust2::{Yaml, YamlLoader};

/// One output bag of the options file.
pub struct OutputBag {
    pub writer: WriterOptions,
    pub filter: RecordFilter,
    pub serialization_format: String,
}

fn strings(y: &Yaml) -> Vec<String> {
    y.as_vec().map(|v| v.iter().filter_map(|s| s.as_str().map(String::from)).collect()).unwrap_or_default()
}

fn scalar(y: &Yaml) -> Option<String> {
    match y {
        Yaml::String(s) | Yaml::Real(s) => Some(s.clone()),
        Yaml::Integer(i) => Some(i.to_string()),
        Yaml::Boolean(b) => Some(b.to_string()),
        _ => None,
    }
}

/// Parse the `--input-options` YAML file into (path, storage id) pairs.
pub fn parse_input_options(path: &Path) -> Result<Vec<(PathBuf, String)>> {
    let text = std::fs::read_to_string(path).map_err(|_| anyhow!("bad file: {}", path.display()))?;
    let docs = YamlLoader::load_from_str(&text).map_err(|e| anyhow!("{e}"))?;
    let root = docs.into_iter().next().unwrap_or(Yaml::Null);
    let bags = &root["input_bags"];
    if bags.is_badvalue() || bags.is_null() {
        bail!("Input bag config YAML file must have top-level key 'input_bags'");
    }
    let Some(list) = bags.as_vec() else { bail!("Top-level key 'input_bags' must contain a list of StorageOptions dicts.") };
    list.iter()
        .map(|n| {
            let uri = scalar(&n["uri"]).ok_or_else(|| anyhow!("yaml-cpp: error at line 0, column 0: bad conversion"))?;
            Ok((PathBuf::from(uri), scalar(&n["storage_id"]).unwrap_or_default()))
        })
        .collect()
}

/// Parse the `--output-options` YAML file.
pub fn parse_output_options(path: &Path) -> Result<Vec<OutputBag>> {
    let text = std::fs::read_to_string(path).map_err(|_| anyhow!("bad file: {}", path.display()))?;
    let docs = YamlLoader::load_from_str(&text).map_err(|e| anyhow!("{e}"))?;
    let root = docs.into_iter().next().unwrap_or(Yaml::Null);
    let bags = &root["output_bags"];
    if bags.is_badvalue() || bags.is_null() {
        bail!("Output bag config YAML file must have top-level key 'output_bags'");
    }
    let Some(list) = bags.as_vec() else { bail!("Top-level key 'output_bags' must contain a list of StorageOptions/RecordOptions dicts.") };
    let mut out = vec![];
    for n in list {
        let uri = scalar(&n["uri"]).ok_or_else(|| anyhow!("yaml-cpp: error at line 0, column 0: bad conversion"))?;
        let storage_id = scalar(&n["storage_id"]).unwrap_or_default();
        let mut w = WriterOptions::new(PathBuf::from(uri), &storage_id);
        let u = |k: &str| n[k].as_i64();
        if let Some(v) = u("max_bagfile_size") {
            w.max_bagfile_size = v as u64;
        }
        if let Some(v) = u("max_bagfile_duration") {
            w.max_bagfile_duration = v as u64;
        }
        // bag_rewrite always writes uncached.
        w.max_cache_size = 0;
        if let Some(v) = scalar(&n["storage_preset_profile"]) {
            w.storage.preset_profile = v;
        }
        if let Some(v) = scalar(&n["storage_config_uri"]).filter(|s| !s.is_empty()) {
            w.storage.config_file = Some(PathBuf::from(v));
        }
        if let Some(v) = n["snapshot_mode"].as_bool() {
            w.snapshot_mode = v;
        }
        if let Some(v) = u("start_time_ns") {
            w.start_time_ns = v;
        }
        if let Some(v) = u("end_time_ns") {
            w.end_time_ns = v;
        }
        if let Yaml::Hash(h) = &n["custom_data"] {
            w.custom_data = h.iter().filter_map(|(k, v)| Some((scalar(k)?, scalar(v)?))).collect();
        }
        w.compression_mode = CompressionMode::parse(&scalar(&n["compression_mode"]).unwrap_or_default());
        w.compression_format = scalar(&n["compression_format"]).unwrap_or_default();
        let all = n["all"].as_bool().unwrap_or(false);
        let filter = RecordFilter {
            all_topics: n["all_topics"].as_bool().unwrap_or(false) || all,
            all_services: n["all_services"].as_bool().unwrap_or(false) || all,
            all_actions: n["all_actions"].as_bool().unwrap_or(false) || all,
            action_interfaces: crate::action::interface_topics(&strings(&n["actions"])),
            exclude_action_interfaces: crate::action::interface_topics(&strings(&n["exclude_actions"])),
            static_topics: vec![],
            topics: strings(&n["topics"]),
            topic_types: strings(&n["topic_types"]),
            services: strings(&n["services"]),
            exclude_topics: strings(&n["exclude_topics"]),
            exclude_topic_types: strings(&n["exclude_topic_types"]),
            exclude_service_events: strings(&n["exclude_services"]),
            regex: scalar(&n["regex"]).unwrap_or_default(),
            exclude_regex: scalar(&n["exclude_regex"]).or_else(|| scalar(&n["exclude"])).unwrap_or_default(),
            include_hidden_topics: n["include_hidden_topics"].as_bool().unwrap_or(false),
            include_unpublished_topics: n["include_unpublished_topics"].as_bool().unwrap_or(false),
            ignore_leaf_topics: n["ignore_leaf_topics"].as_bool().unwrap_or(false),
        };
        out.push(OutputBag { writer: w, filter, serialization_format: scalar(&n["rmw_serialization_format"]).unwrap_or_default() });
    }
    Ok(out)
}

/// Rewrite `inputs` (path, storage id) into `outputs`. `local_definition`
/// supplies definitions for types the input bags carry none for.
pub fn bag_rewrite(inputs: &[(PathBuf, String)], outputs: Vec<OutputBag>, local_definition: &dyn Fn(&str) -> MessageDefinition) -> Result<()> {
    if inputs.is_empty() || outputs.is_empty() {
        bail!("Must provide at least one input and one output bag to rewrite.");
    }
    let bags: Vec<Bag> = inputs.iter().map(|(p, s)| Bag::open_with_storage(p, s)).collect::<Result<_>>()?;
    // Topic name -> (types, serialization format, qos); type -> definition.
    let mut topic_types: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut formats: HashMap<String, String> = HashMap::new();
    let mut qos: HashMap<String, Vec<OfferedQos>> = HashMap::new();
    let mut defs: HashMap<String, MessageDefinition> = HashMap::new();
    for b in &bags {
        for t in b.topics() {
            topic_types.entry(t.name.clone()).or_default().push(t.type_name.clone());
            formats.insert(t.name.clone(), t.serialization_format.clone());
            qos.entry(t.name.clone()).or_default().extend(t.offered_qos.iter().cloned().map(crate::metadata::rclcpp_normalized));
        }
        for d in b.message_definitions() {
            defs.insert(d.topic_type.clone(), d);
        }
    }
    let mut writers: Vec<SequentialWriter> = vec![];
    let mut routes: HashMap<String, Vec<usize>> = HashMap::new();
    for o in outputs {
        let filter = TopicFilter::new(o.filter).map_err(|e| anyhow!("{e}"))?;
        let mut w = SequentialWriter::open(o.writer)?;
        for (name, types) in &topic_types {
            if types.iter().any(|t| t != &types[0]) {
                crate::log::error("rosbag2_transport", &format!("Topic '{name}' has more than one type associated. Only topics with one type are supported"));
                continue;
            }
            let ty = &types[0];
            if !filter.take(name, ty, None, &|_| true) {
                continue;
            }
            let meta = TopicMeta {
                name: name.clone(),
                type_name: ty.clone(),
                serialization_format: if o.serialization_format.is_empty() { formats[name].clone() } else { o.serialization_format.clone() },
                offered_qos: qos[name].clone(),
                type_hash: String::new(),
            };
            let def = defs.get(ty).cloned().unwrap_or_else(|| local_definition(ty));
            w.create_topic(&meta, &def)?;
            routes.entry(name.clone()).or_default().push(writers.len());
        }
        writers.push(w);
    }
    // Merge inputs by receive time (ties: earlier input first).
    let mut readers: Vec<_> = bags.iter().map(|b| b.reader()).collect::<Result<_>>()?;
    let mut heads: Vec<Option<RawMessage>> = readers.iter_mut().map(|r| r.read_next()).collect::<Result<_>>()?;
    loop {
        let mut best: Option<usize> = None;
        for (i, h) in heads.iter().enumerate() {
            if let Some(m) = h
                && best.is_none_or(|b| m.recv_ns < heads[b].as_ref().unwrap().recv_ns)
            {
                best = Some(i);
            }
        }
        let Some(i) = best else { break };
        let msg = heads[i].take().unwrap();
        heads[i] = readers[i].read_next()?;
        if let Some(ws) = routes.get(&*msg.topic) {
            for &wi in ws {
                writers[wi].write(msg.clone())?;
            }
        }
    }
    for w in writers {
        w.close()?;
    }
    Ok(())
}
