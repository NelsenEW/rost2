//! `ros2 bag` (burst convert info list play record reindex) on rosbag2 bags
//! of either storage (MCAP, sqlite3), with zstd compression and splitting.

mod action_client;
mod play;
mod record;
mod server;

use crate::ctx::{Ctx, print};
use anyhow::{Result, anyhow};
use clap::{ArgAction, Args, Subcommand};
use rost2_bag::info::{InfoOptions, SortBy, format_info};
use rost2_bag::metadata::OfferedQos;
use rost2_bag::{Bag, log};
use rost2_dds::qos::{Dur, Hist, Live, Qos, Rel};
use std::path::{Path, PathBuf};

#[derive(Subcommand)]
pub enum BagCmd {
    /// Burst data from a bag
    Burst(play::BurstArgs),
    /// Given an input bag, write out a new bag with different settings
    Convert(ConvertArgs),
    /// Print information about a bag to the screen
    Info(InfoArgs),
    /// Print information about available plugins to the screen
    List(ListArgs),
    /// Play back ROS data from a bag
    Play(play::PlayArgs),
    /// Record ROS data to a bag
    Record(record::RecordArgs),
    /// Reconstruct metadata file for a bag
    Reindex(ReindexArgs),
}

#[derive(Args)]
pub struct InfoArgs {
    /// Bag to open.
    bag_path: PathBuf,
    /// Storage implementation of bag. By default attempts to detect automatically - use this argument to override.
    #[arg(short = 's', long, default_value = "", value_parser = ["", "sqlite3", "mcap"], hide_default_value = true)]
    storage: String,
    /// Only display topic names.
    #[arg(short = 't', long)]
    topic_name: bool,
    /// Display request/response information for services
    #[arg(short = 'v', long)]
    verbose: bool,
    /// Configuration for sorting of output. By default sorts by topic name - use this argument to override.
    #[arg(long, default_value = "name", value_parser = ["name", "type", "count"])]
    sort: String,
}

#[derive(Args)]
pub struct ListArgs {
    /// lists available plugins
    #[arg(value_parser = ["storage", "converter", "compressor", "decompressor"])]
    plugin_type: String,
    /// output verbose information about the available plugin
    #[arg(short = 'v', long)]
    verbose: bool,
}

#[derive(Args)]
pub struct ReindexArgs {
    /// Bag to open.
    bag_path: PathBuf,
    /// Storage implementation of bag. By default attempts to detect automatically - use this argument to override.
    #[arg(short = 's', long, default_value = "", value_parser = ["", "sqlite3", "mcap"], hide_default_value = true)]
    storage: String,
}

#[derive(Args)]
pub struct ConvertArgs {
    /// URI (and optional storage ID) of an input bag. May be provided more than once for multiple input bags.
    #[arg(short = 'i', long = "input", num_args = 1..=2, action = ArgAction::Append, value_names = ["uri", "storage_id"])]
    input: Vec<String>,
    /// YAML file with options for input bags (top-level key "input_bags"), instead of --input.
    #[arg(long)]
    input_options: Option<PathBuf>,
    /// YAML file with options for output bags. Must have one top-level key "output_bags", which contains a sequence of StorageOptions/RecordOptions objects.
    #[arg(short = 'o', long = "output-options", required = true)]
    output_options: PathBuf,
}

pub fn run(ctx: &Ctx, cmd: BagCmd) -> Result<i32> {
    match cmd {
        BagCmd::Burst(a) => play::burst(ctx, a),
        BagCmd::Convert(a) => convert(ctx, a),
        BagCmd::Info(a) => info(a),
        BagCmd::List(a) => list(a),
        BagCmd::Play(a) => play::play(ctx, a),
        BagCmd::Record(a) => record::record(ctx, a),
        BagCmd::Reindex(a) => reindex(a),
    }
}

/// ros2bag's `print_error`.
pub fn ros2bag_error(msg: &str) -> anyhow::Error {
    anyhow!("[ERROR] [ros2bag]: {msg}")
}

/// ros2bag's `print_warn` (printed to stdout).
pub fn ros2bag_warn(msg: &str) {
    crate::ctx::println(&format!("[WARN] [ros2bag]: {msg}"));
}

/// argparse-style usage error (exit code 2).
pub fn usage_error(verb: &str, msg: &str) -> Result<i32> {
    eprintln!("usage: ros2 bag {verb} [-h] ...");
    eprintln!("ros2 bag {verb}: error: {msg}");
    Ok(2)
}

pub fn set_log_level(level: &str) {
    if let Some(l) = log::Level::parse(level) {
        log::set_level(l);
    }
}

fn info(a: InfoArgs) -> Result<i32> {
    if !a.bag_path.exists() {
        return usage_error("info", &format!("argument bag_path: Bag path '{}' does not exist!", a.bag_path.display()));
    }
    let bag = Bag::open_with_storage(&a.bag_path, &a.storage)?;
    let sort = SortBy::parse(&a.sort).unwrap_or(SortBy::Name);
    print(&format_info(&bag, &InfoOptions { verbose: a.verbose, topic_names_only: a.topic_name, sort })?);
    Ok(0)
}

fn reindex(a: ReindexArgs) -> Result<i32> {
    if !a.bag_path.exists() {
        return usage_error("reindex", &format!("argument bag_path: Bag path '{}' does not exist!", a.bag_path.display()));
    }
    if !a.bag_path.is_dir() {
        return Err(ros2bag_error("Must specify a bag directory"));
    }
    rost2_bag::reindex::reindex(&a.bag_path, &a.storage)?;
    Ok(0)
}

/// Group the flattened `-i/--input` values per occurrence (argparse
/// `action='append', nargs='+'`), recovered from the raw command line.
pub fn input_groups(flat: &[String]) -> Vec<Vec<String>> {
    if flat.is_empty() {
        return vec![];
    }
    let args: Vec<String> = std::env::args().collect();
    let mut groups: Vec<Vec<String>> = vec![];
    let mut i = 0;
    while i < args.len() {
        let a = &args[i];
        if a == "-i" || a == "--input" {
            let mut g = vec![];
            i += 1;
            while i < args.len() && !args[i].starts_with('-') {
                g.push(args[i].clone());
                i += 1;
            }
            groups.push(g);
            continue;
        }
        if let Some(v) = a.strip_prefix("--input=").or_else(|| a.strip_prefix("-i").filter(|v| !v.is_empty() && !a.starts_with("--"))) {
            let mut g = vec![v.to_string()];
            i += 1;
            while i < args.len() && !args[i].starts_with('-') {
                g.push(args[i].clone());
                i += 1;
            }
            groups.push(g);
            continue;
        }
        i += 1;
    }
    if groups.iter().map(|g| g.len()).sum::<usize>() < flat.len() {
        return flat.iter().map(|f| vec![f.clone()]).collect();
    }
    groups
}

/// Validate `-i/--input` values into (path, storage id).
pub fn input_bags(input: &[Vec<String>]) -> Result<Vec<(PathBuf, String)>> {
    let mut out = vec![];
    for i in input {
        if i.len() > 2 {
            return Err(ros2bag_error(&format!("--input expects 1 or 2 arguments, {} provided", i.len())));
        }
        let path = PathBuf::from(&i[0]);
        if !path.exists() {
            return Err(ros2bag_error(&format!("Bag path '{}' does not exist!", i[0])));
        }
        let id = i.get(1).cloned().unwrap_or_default();
        if !id.is_empty() && !rost2_bag::storage::STORAGE_IDS.contains(&id.as_str()) {
            return Err(ros2bag_error(&format!("Unknown storage ID '{id}', options are: {}", rost2_bag::storage::STORAGE_IDS.join(", "))));
        }
        out.push((path, id));
    }
    Ok(out)
}

fn convert(ctx: &Ctx, a: ConvertArgs) -> Result<i32> {
    let inputs = match &a.input_options {
        None if a.input.is_empty() => return Err(anyhow!("At least one of --input or --input-options must be provided.")),
        Some(_) if !a.input.is_empty() => {
            return Err(anyhow!("Exactly one input source must be provided: provide either -i, --input or --input-options YAML file, but not both."));
        }
        Some(f) => rost2_bag::convert::parse_input_options(f)?,
        None => input_bags(&input_groups(&a.input)).map_err(|e| anyhow!("{}", e.to_string().trim_start_matches("[ERROR] [ros2bag]: ")))?,
    };
    let outputs = rost2_bag::convert::parse_output_options(&a.output_options)?;
    let reg = ctx.registry();
    rost2_bag::convert::bag_rewrite(&inputs, outputs, &|ty| rost2_bag::schema::message_definition(reg, ty))?;
    Ok(0)
}

// ---- list --------------------------------------------------------------------

struct Plugin {
    name: String,
    ty: String,
    base: String,
    description: String,
}

/// Plugins registered in the ament index under `resource` (pluginlib XML),
/// in directory order like `ament_index_python.get_resources`.
fn plugins(resource: &str) -> Vec<Plugin> {
    let index = rost2_core::idl::AmentIndex::from_env();
    let re_class = regex::Regex::new(r#"(?s)<class\b([^>]*)>(.*?)</class>"#).unwrap();
    let re_attr = |name: &str| regex::Regex::new(&format!(r#"\b{name}\s*=\s*"([^"]*)""#)).unwrap();
    let (re_name, re_type, re_base) = (re_attr("name"), re_attr("type"), re_attr("base_class_type"));
    let re_desc = regex::Regex::new(r"(?s)<description>(.*?)</description>").unwrap();
    let mut out = vec![];
    let mut seen = std::collections::HashSet::new();
    for prefix in std::env::var("AMENT_PREFIX_PATH").unwrap_or_default().split(':').filter(|p| !p.is_empty()) {
        let dir = Path::new(prefix).join("share/ament_index/resource_index").join(resource);
        let Ok(rd) = std::fs::read_dir(&dir) else { continue };
        for e in rd.flatten() {
            let pkg = e.file_name().to_string_lossy().into_owned();
            if !seen.insert(pkg.clone()) {
                continue;
            }
            let content = std::fs::read_to_string(e.path()).unwrap_or_default();
            for rel in content.lines().filter(|l| !l.is_empty()) {
                let xml = std::fs::read_to_string(Path::new(prefix).join(rel)).unwrap_or_default();
                for c in re_class.captures_iter(&xml) {
                    let attrs = &c[1];
                    let get = |re: &regex::Regex| re.captures(attrs).map(|m| m[1].to_string()).unwrap_or_default();
                    out.push(Plugin {
                        name: get(&re_name),
                        ty: get(&re_type),
                        base: get(&re_base),
                        description: re_desc.captures(&c[2]).map(|m| m[1].to_string()).unwrap_or_default(),
                    });
                }
            }
        }
    }
    let _ = index;
    out
}

fn list(a: ListArgs) -> Result<i32> {
    let resource = match a.plugin_type.as_str() {
        "storage" => "rosbag2_storage__pluginlib__plugin",
        "compressor" | "decompressor" => "rosbag2_compression__pluginlib__plugin",
        _ => "rosbag2_cpp__pluginlib__plugin",
    };
    let mut found = plugins(resource);
    if std::env::var_os("AMENT_PREFIX_PATH").is_none() {
        // No ROS environment: report what rost2 itself implements.
        found = match a.plugin_type.as_str() {
            "storage" => vec![
                Plugin {
                    name: "sqlite3".into(),
                    ty: "rosbag2_storage_plugins::SqliteStorage".into(),
                    base: "rosbag2_storage::storage_interfaces::ReadWriteInterface".into(),
                    description: "Plugin to write to SQLite3 databases".into(),
                },
                Plugin {
                    name: "mcap".into(),
                    ty: "rosbag2_storage_plugins::MCAPStorage".into(),
                    base: "rosbag2_storage::storage_interfaces::ReadWriteInterface".into(),
                    description: "rosbag2 storage plugin using the MCAP file format".into(),
                },
            ],
            "compressor" => vec![Plugin {
                name: "zstd".into(),
                ty: "rosbag2_compression_zstd::ZstdCompressor".into(),
                base: "rosbag2_compression::BaseCompressorInterface".into(),
                description: "Zstd implementation for rosbag2 compressor".into(),
            }],
            "decompressor" => vec![Plugin {
                name: "zstd".into(),
                ty: "rosbag2_compression_zstd::ZstdDecompressor".into(),
                base: "rosbag2_compression::BaseDecompressorInterface".into(),
                description: "Zstd implementation for rosbag2 decompressor".into(),
            }],
            _ => vec![],
        };
    }
    let mut out = String::new();
    if a.verbose {
        out.push_str(&format!("available {} plugins are:\n", a.plugin_type));
    }
    for p in found {
        if a.plugin_type == "compressor" && p.base != "rosbag2_compression::BaseCompressorInterface" {
            continue;
        }
        if a.plugin_type == "decompressor" && p.base != "rosbag2_compression::BaseDecompressorInterface" {
            continue;
        }
        if a.verbose {
            out.push_str(&format!("name: {}\n\t{}\n\ttype: {}\n\tbase_class: {}\n", p.name, p.description, p.ty, p.base));
        } else {
            out.push_str(&format!("{}\n", p.name));
        }
    }
    print(&out);
    Ok(0)
}

// ---- QoS conversion between rost2 and rosbag2 vocabularies -------------------

pub fn to_offered(q: &Qos) -> OfferedQos {
    let s = |x: &str| x.to_ascii_lowercase();
    OfferedQos {
        history: s(rost2_dds::qos::hist_name(q.history)),
        depth: q.depth,
        reliability: s(rost2_dds::qos::rel_name(q.reliability)),
        durability: s(rost2_dds::qos::dur_name(q.durability)),
        deadline_ns: q.deadline,
        lifespan_ns: q.lifespan,
        liveliness: s(rost2_dds::qos::live_name(q.liveliness)),
        liveliness_lease_ns: q.lease,
        avoid_ros_namespace_conventions: false,
    }
}

pub fn from_offered(o: &OfferedQos) -> Qos {
    Qos {
        reliability: match o.reliability.as_str() {
            "best_effort" => Rel::BestEffort,
            "system_default" => Rel::SystemDefault,
            _ => Rel::Reliable,
        },
        durability: if o.durability == "transient_local" { Dur::TransientLocal } else { Dur::Volatile },
        history: if o.history == "keep_all" { Hist::KeepAll } else { Hist::KeepLast },
        depth: if o.depth > 0 { o.depth } else { Qos::default().depth },
        deadline: o.deadline_ns.filter(|n| *n > 0),
        lifespan: o.lifespan_ns.filter(|n| *n > 0),
        liveliness: if o.liveliness == "manual_by_topic" { Live::ManualByTopic } else { Live::Automatic },
        lease: o.liveliness_lease_ns.filter(|n| *n > 0),
    }
}

/// Read `--qos-profile-overrides-path`.
pub fn qos_overrides(path: Option<&PathBuf>) -> Result<Vec<(String, OfferedQos)>> {
    let Some(p) = path else { return Ok(vec![]) };
    let text = std::fs::read_to_string(p).map_err(|e| anyhow!("can't open '{}': {e}", p.display()))?;
    rost2_bag::metadata::parse_qos_overrides(&text).map_err(|e| ros2bag_error(&e.to_string()))
}

/// Check a `FileType('r')` argument the way argparse does.
pub fn readable_file(verb: &str, flag: &str, p: &Option<PathBuf>) -> Option<Result<i32>> {
    let p = p.as_ref()?;
    if std::fs::File::open(p).is_err() {
        return Some(usage_error(verb, &format!("argument {flag}: can't open '{}': [Errno 2] No such file or directory: '{}'", p.display(), p.display())));
    }
    None
}
