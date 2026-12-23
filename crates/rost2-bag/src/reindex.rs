//! `rosbag2_cpp::Reindexer`: rebuild `metadata.yaml` from the storage files
//! of a bag directory.

use crate::metadata::{BagMetadata, METADATA_FILE, TopicInfo};
use crate::compression::{self, CompressionMode};
use crate::storage;
use anyhow::{Result, bail};
use regex::Regex;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

pub fn reindex(dir: &Path, storage_id: &str) -> Result<BagMetadata> {
    crate::log::info("rosbag2_cpp", &format!("Beginning reindexing bag in directory: \"{}\"", dir.display()));
    // `<n>_<name>_<time>.<ext>` (Lyrical) or `<name>_<n>.<ext>` (before)
    let new = Regex::new(&format!(r"^(\d+)_.+_{}\.[a-zA-Z0-9.]+$", crate::writer::TIMESTAMP)).unwrap();
    let old = Regex::new(r"^.+_(\d+)\.([a-zA-Z0-9])+$").unwrap();
    let entries: Vec<PathBuf> = std::fs::read_dir(dir)?.flatten().map(|e| e.path()).collect();
    if entries.is_empty() {
        bail!("Empty directory.");
    }
    let mut files: Vec<(u64, PathBuf)> = entries
        .into_iter()
        .filter_map(|p| {
            let name = p.file_name()?.to_string_lossy().into_owned();
            let caps = new.captures(&name).or_else(|| old.captures(&name))?;
            Some((caps[1].parse().ok()?, p))
        })
        .collect();
    if files.is_empty() {
        bail!("No storage files found for reindexing. Abort");
    }
    files.sort_by_key(|(n, _)| *n);
    let mut m = BagMetadata { storage_identifier: storage_id.into(), starting_time_ns: i64::MAX, ..Default::default() };
    m.relative_file_paths = files.iter().map(|(_, p)| p.file_name().unwrap().to_string_lossy().into_owned()).collect();
    let mut topics: BTreeMap<String, TopicInfo> = BTreeMap::new();
    let mut latest_start = i64::MIN;
    let mut end = i64::MIN;
    for (_, f) in &files {
        m.bag_size += std::fs::metadata(f).map(|x| x.len()).unwrap_or(0);
        let mut s = if f.extension().is_some_and(|e| e == compression::ZSTD) {
            m.compression_format = compression::ZSTD.into();
            m.compression_mode = CompressionMode::File.as_str().into();
            storage::open_read_copy(&f.with_extension(""), compression::decompress_file(f)?.path(), storage_id)?
        } else {
            storage::open_read(f, storage_id)?
        };
        let fm = s.metadata()?;
        m.storage_identifier = fm.storage_identifier.clone();
        if latest_start < fm.starting_time_ns {
            latest_start = fm.starting_time_ns;
            if !fm.custom_data.is_empty() {
                m.custom_data = fm.custom_data.clone();
            }
            if !fm.ros_distro.is_empty() {
                m.ros_distro = fm.ros_distro.clone();
            }
        }
        if CompressionMode::parse(&fm.compression_mode) == CompressionMode::Message {
            m.compression_format = fm.compression_format.clone();
            m.compression_mode = fm.compression_mode.clone();
        }
        // an empty file (the last one of a snapshot bag) has no times
        if fm.message_count > 0 {
            m.starting_time_ns = m.starting_time_ns.min(fm.starting_time_ns);
            end = end.max(fm.starting_time_ns + fm.duration_ns);
        }
        m.message_count += fm.message_count;
        for mut t in fm.topics {
            t.offered_qos = t.offered_qos.into_iter().map(crate::metadata::rclcpp_normalized).collect();
            match topics.get_mut(&t.name) {
                None => {
                    topics.insert(t.name.clone(), t);
                }
                Some(found) => {
                    found.message_count += t.message_count;
                    if !t.offered_qos.is_empty() {
                        found.offered_qos = t.offered_qos;
                    }
                    if !t.serialization_format.is_empty() {
                        found.serialization_format = t.serialization_format;
                    }
                    if !t.type_name.is_empty() {
                        found.type_name = t.type_name;
                    }
                }
            }
        }
    }
    if m.message_count == 0 {
        (m.starting_time_ns, end) = (0, 0);
    }
    m.duration_ns = end - m.starting_time_ns;
    m.topics = topics.into_values().collect();
    std::fs::write(dir.join(METADATA_FILE), m.to_yaml())?;
    crate::log::info("rosbag2_cpp", "Reindexing complete.");
    Ok(m)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::reader::Bag;
    use crate::storage::{MessageDefinition, RawMessage};
    use crate::writer::{SequentialWriter, WriterOptions};
    use crate::metadata::TopicMeta;

    fn dir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("rost2-reindex-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    fn record(d: &Path, opts: WriterOptions, n: i64) -> BagMetadata {
        let mut w = SequentialWriter::open(WriterOptions { uri: d.into(), ..opts }).unwrap();
        let t = TopicMeta { name: "/t".into(), type_name: "std_msgs/msg/String".into(), serialization_format: "cdr".into(), ..Default::default() };
        w.create_topic(&t, &MessageDefinition::default()).unwrap();
        for i in 1..=n {
            // noise, so that compressed chunks reach the file
            let data = (0..4000u32).map(|k| (k.wrapping_mul(2654435761).wrapping_add(i as u32 * 7919) >> 13) as u8).collect();
            w.write(RawMessage { topic: "/t".into(), recv_ns: i * 1_000_000_000, send_ns: 0, data }).unwrap();
        }
        w.close().unwrap()
    }

    fn count(d: &Path) -> u64 {
        let (bag, mut n) = (Bag::open(d).unwrap(), 0);
        bag.for_each_message(|m| {
            assert_eq!(m.data.len(), 4000);
            n += 1;
            Ok(true)
        })
        .unwrap();
        n
    }

    fn opts(storage: &str) -> WriterOptions {
        WriterOptions::new("", storage)
    }

    #[test]
    fn killed_recorder() {
        for preset in ["", "fastwrite"] {
            let d = dir(&format!("killed{preset}"));
            let mut o = opts("mcap");
            o.storage.preset_profile = preset.into();
            let m = record(&d, o, 1000);
            let f = d.join(&m.relative_file_paths[0]);
            let len = std::fs::metadata(&f).unwrap().len();
            std::fs::OpenOptions::new().write(true).open(&f).unwrap().set_len(len * 6 / 10).unwrap();
            std::fs::remove_file(d.join(METADATA_FILE)).unwrap();
            let r = reindex(&d, "").unwrap();
            assert!((300..1000).contains(&r.message_count), "{preset}: {}", r.message_count);
            assert_eq!(count(&d), r.message_count, "{preset}");
            assert_eq!(r.starting_time_ns, 1_000_000_000);
            std::fs::remove_dir_all(&d).unwrap();
        }
    }

    #[test]
    fn compressed_and_split() {
        for (storage, mode) in [("mcap", "message"), ("mcap", "file"), ("sqlite3", "message"), ("sqlite3", "file")] {
            let d = dir(&format!("{storage}{mode}"));
            let o = WriterOptions { compression_format: "zstd".into(), compression_mode: CompressionMode::parse(mode), max_bagfile_duration: 20, ..opts(storage) };
            let m = record(&d, o, 100);
            assert!(m.relative_file_paths.len() > 3);
            std::fs::remove_file(d.join(METADATA_FILE)).unwrap();
            assert_eq!(reindex(&d, "").unwrap().message_count, 100, "{storage} {mode}");
            assert_eq!(count(&d), 100, "{storage} {mode}");
            assert!(!std::fs::read_dir(&d).unwrap().flatten().any(|e| e.file_name().to_string_lossy().ends_with(".tmp")));
            std::fs::remove_dir_all(&d).unwrap();
        }
    }

    #[test]
    fn oldest_compressed_files_are_deleted() {
        let d = dir("max");
        let o = WriterOptions { compression_format: "zstd".into(), compression_mode: CompressionMode::File, max_bagfile_duration: 10, max_bag_files: 3, ..opts("mcap") };
        let m = record(&d, o, 100);
        assert_eq!(m.relative_file_paths.len(), 3);
        assert_eq!(std::fs::read_dir(&d).unwrap().count(), 3 + 1); // and metadata.yaml
        assert_eq!(count(&d), m.message_count);
        std::fs::remove_dir_all(&d).unwrap();
    }
}
