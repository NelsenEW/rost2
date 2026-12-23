//! rosbag2's `SequentialWriter` / `SequentialCompressionWriter`: a bag
//! directory of storage files `<name>_<n>.<ext>` plus `metadata.yaml`, with
//! splitting by size/duration, snapshot mode and zstd compression.

use crate::compression::{self, CompressionMode};
use crate::metadata::{BagMetadata, FileInfo, METADATA_FILE, TopicInfo, TopicMeta};
use crate::storage::{self, MessageDefinition, RawMessage, StorageWrite};
use anyhow::{Context, Result, bail};
use std::collections::{BTreeMap, VecDeque};
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, Default)]
pub struct WriterOptions {
    pub uri: PathBuf,
    pub storage: storage::WriteOptions,
    /// Bytes; 0 = no split by size.
    pub max_bagfile_size: u64,
    /// Seconds; 0 = no split by duration.
    pub max_bagfile_duration: u64,
    /// Bytes; 0 = write each message directly.
    pub max_cache_size: u64,
    /// Seconds; 0 = the cache is not limited by time.
    pub max_cache_duration: u64,
    /// Files to keep, oldest deleted first; 0 = all.
    pub max_bag_files: u64,
    pub snapshot_mode: bool,
    pub custom_data: Vec<(String, String)>,
    pub compression_mode: CompressionMode,
    /// Empty = no compression (rosbag2 only compresses when a format is set).
    pub compression_format: String,
    /// Only messages with `recv_ns >= start_time_ns` (negative = no bound).
    pub start_time_ns: i64,
    pub end_time_ns: i64,
}

impl WriterOptions {
    pub fn new(uri: impl Into<PathBuf>, storage_id: &str) -> WriterOptions {
        WriterOptions {
            uri: uri.into(),
            storage: storage::WriteOptions { storage_id: storage_id.into(), ..Default::default() },
            max_cache_size: 100 * 1024 * 1024,
            start_time_ns: -1,
            end_time_ns: -1,
            ..Default::default()
        }
    }

    fn compressing(&self) -> Option<CompressionMode> {
        (!self.compression_format.is_empty() && self.compression_mode != CompressionMode::None).then_some(self.compression_mode)
    }
}

struct Topic {
    info: TopicInfo,
    def: MessageDefinition,
}

pub struct SequentialWriter {
    opts: WriterOptions,
    base: PathBuf,
    storage: Option<Box<dyn StorageWrite>>,
    metadata: BagMetadata,
    topics: Vec<Topic>,
    first_message: bool,
    /// Snapshot-mode circular buffer and its payload size.
    snapshot: VecDeque<RawMessage>,
    snapshot_bytes: u64,
    /// Index of the next storage file; keeps counting when old files go.
    next_index: usize,
    /// Written messages by topic for each file in `metadata.files`.
    file_counts: VecDeque<BTreeMap<String, u64>>,
    /// `TransientLocalMessagesCache`: the last `depth` messages of a topic,
    /// repeated at the start of every new file.
    repeated: BTreeMap<String, (usize, VecDeque<RawMessage>)>,
    /// (receive, send) time of the last message.
    last_times: (i64, i64),
    /// (closed, opened) files since the last `take_splits`.
    splits: Vec<(PathBuf, PathBuf)>,
}

/// `YYYY_MM_DD-HH_MM_SS`.
pub(crate) const TIMESTAMP: &str = r"\d{4}_\d{2}_\d{2}-\d{2}_\d{2}_\d{2}";

fn file_name(p: &Path) -> String {
    p.file_name().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default()
}

impl SequentialWriter {
    /// Create the bag directory and its first storage file.
    pub fn open(opts: WriterOptions) -> Result<SequentialWriter> {
        if opts.uri.as_os_str().is_empty() {
            bail!("Can't open rosbag2_cpp::SequentialWriter. The input URI is empty");
        }
        if let Some(mode) = opts.compressing() {
            compression::check_format(&opts.compression_format)?;
            let _ = mode;
        }
        let base = opts.uri.clone();
        if base.is_dir() {
            bail!("Bag directory already exists ({}), can't overwrite existing bag", base.display());
        }
        std::fs::create_dir_all(&base).with_context(|| format!("Failed to create bag directory ({}).", base.display()))?;
        let storage = storage::open_write(&Self::storage_uri(&base, 0), &opts.storage)?;
        if opts.max_bagfile_size != 0 && opts.max_bagfile_size < storage.minimum_split_size() {
            bail!(
                "Invalid bag splitting size given. Please provide a value greater than {}. Specified value of {}",
                storage.minimum_split_size(),
                opts.max_bagfile_size
            );
        }
        if opts.snapshot_mode && opts.max_cache_size == 0 && opts.max_cache_duration == 0 {
            bail!("Either the max cache size or the maximum cache duration must be greater than 0 when snapshot mode is enabled");
        }
        let path = file_name(storage.path());
        let mut metadata = BagMetadata {
            storage_identifier: if opts.storage.storage_id.is_empty() { storage::DEFAULT_STORAGE_ID.into() } else { opts.storage.storage_id.clone() },
            starting_time_ns: i64::MAX,
            relative_file_paths: vec![path.clone()],
            files: vec![FileInfo { path, starting_time_ns: i64::MAX, duration_ns: 0, message_count: 0 }],
            custom_data: opts.custom_data.clone(),
            ros_distro: std::env::var("ROS_DISTRO").unwrap_or_default(),
            ..Default::default()
        };
        if let Some(mode) = opts.compressing() {
            metadata.compression_format = opts.compression_format.clone();
            metadata.compression_mode = mode.as_str().into();
        }
        let mut w = SequentialWriter {
            opts,
            base,
            storage: Some(storage),
            metadata,
            topics: vec![],
            first_message: true,
            snapshot: VecDeque::new(),
            snapshot_bytes: 0,
            next_index: 1,
            file_counts: VecDeque::from([BTreeMap::new()]),
            repeated: BTreeMap::new(),
            last_times: (0, 0),
            splits: vec![],
        };
        let m = w.metadata.clone();
        w.storage_mut()?.update_metadata(&m)?;
        Ok(w)
    }

    /// `format_storage_uri`: `<n>_<bag name>_<local time>`; the time stamp
    /// of a default bag directory name is not repeated.
    fn storage_uri(base: &Path, n: usize) -> PathBuf {
        let name = file_name(base);
        let stamp = regex::Regex::new(&format!("_{TIMESTAMP}$")).expect("valid pattern");
        let prefix = stamp.replace(if name.is_empty() { "rosbag2" } else { &name }, "").into_owned();
        let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default().as_nanos() as i64;
        base.join(format!("{n}_{prefix}_{}", crate::info::local_stamp_for_name(now)))
    }

    fn storage_mut(&mut self) -> Result<&mut Box<dyn StorageWrite>> {
        self.storage.as_mut().ok_or_else(|| anyhow::anyhow!("Bag is not open. Call open() before writing."))
    }

    pub fn base(&self) -> &Path {
        &self.base
    }

    /// The splits to announce.
    pub fn take_splits(&mut self) -> Vec<(PathBuf, PathBuf)> {
        std::mem::take(&mut self.splits)
    }

    pub fn has_topic(&self, name: &str) -> bool {
        self.topics.iter().any(|t| t.info.name == name)
    }

    pub fn topic_count(&self) -> usize {
        self.topics.len()
    }

    pub fn metadata(&self) -> &BagMetadata {
        &self.metadata
    }

    /// Register a topic with its message definition.
    pub fn create_topic(&mut self, topic: &TopicMeta, def: &MessageDefinition) -> Result<()> {
        if self.has_topic(&topic.name) {
            return Ok(());
        }
        self.storage_mut()?.create_topic(topic, def)?;
        self.topics.push(Topic { info: TopicInfo::from_meta(topic, 0), def: def.clone() });
        Ok(())
    }

    /// `create_transient_local_topic`: repeat the topic's last `depth`
    /// messages in every new file.
    pub fn repeat_topic(&mut self, name: &str, depth: usize) {
        self.repeated.insert(name.to_string(), (depth.max(1), VecDeque::new()));
    }

    /// Cached transient-local messages, oldest first.
    fn repeated_messages(&self) -> Vec<RawMessage> {
        let mut v: Vec<RawMessage> = self.repeated.values().flat_map(|(_, q)| q.iter().cloned()).collect();
        v.sort_by(|a, b| (a.recv_ns, a.send_ns, &a.topic).cmp(&(b.recv_ns, b.send_ns, &b.topic)));
        v
    }

    /// Write to the current file and count the message.
    fn store(&mut self, m: &RawMessage) -> Result<()> {
        self.storage_mut()?.write(m)?;
        if let Some(f) = self.metadata.files.last_mut() {
            f.message_count += 1;
        }
        if let Some(t) = self.topics.iter_mut().find(|t| *t.info.name == *m.topic) {
            t.info.message_count += 1;
        }
        if let Some(c) = self.file_counts.back_mut() {
            match c.get_mut(&*m.topic) {
                Some(n) => *n += 1,
                None => drop(c.insert(m.topic.to_string(), 1)),
            }
        }
        Ok(())
    }

    /// `delete_oldest_files_if_needed` (`--max-bag-files`).
    fn delete_oldest_files(&mut self) {
        while self.opts.max_bag_files != 0 && self.metadata.files.len() as u64 > self.opts.max_bag_files {
            let oldest = &self.metadata.files[0];
            // `files` keeps the name before compression
            let name = &self.metadata.relative_file_paths[0];
            let path = self.base.join(name);
            match std::fs::metadata(&path) {
                Ok(m) => {
                    if let Err(e) = std::fs::remove_file(&path) {
                        crate::log::error("rosbag2_cpp", &format!("Failed to delete oldest bagfile: {}. Error: {e}", path.display()));
                        break; // still tracked: retried at the next split
                    }
                    crate::log::info("rosbag2_cpp", &format!("Deleted oldest bagfile: {} ({} bytes, {} ns)", name, m.len(), oldest.duration_ns));
                }
                Err(_) => crate::log::error("rosbag2_cpp", &format!("Oldest bagfile to delete not found: {}", path.display())),
            }
            for (topic, n) in self.file_counts.pop_front().unwrap_or_default() {
                if let Some(t) = self.topics.iter_mut().find(|t| t.info.name == topic) {
                    t.info.message_count -= n;
                }
            }
            self.metadata.files.remove(0);
            self.metadata.relative_file_paths.remove(0);
            if let Some(f) = self.metadata.files.first() {
                self.metadata.starting_time_ns = f.starting_time_ns;
            }
        }
    }

    pub fn remove_topic(&mut self, name: &str) -> Result<()> {
        self.repeated.remove(name);
        let Some(i) = self.topics.iter().position(|t| t.info.name == name) else {
            bail!("Failed to remove the non-existing topic \"{name}\"!");
        };
        self.topics.remove(i);
        self.storage_mut()?.remove_topic(name)
    }

    fn should_split(&self, t: i64) -> bool {
        let Some(s) = &self.storage else { return false };
        let by_size = self.opts.max_bagfile_size != 0 && s.size() >= self.opts.max_bagfile_size;
        let by_time = self.opts.max_bagfile_duration != 0
            && self.metadata.files.last().is_some_and(|f| t.saturating_sub(f.starting_time_ns) > self.opts.max_bagfile_duration as i64 * 1_000_000_000);
        by_size || by_time
    }

    /// Close the current storage file and continue in the next one
    /// (`split_bagfile`).
    pub fn split(&mut self) -> Result<()> {
        let m = self.metadata.clone();
        let mut old = self.storage.take().ok_or_else(|| anyhow::anyhow!("Bag is not open"))?;
        old.update_metadata(&m)?;
        let closed = old.path().to_path_buf();
        old.close()?;
        if self.opts.compressing() == Some(CompressionMode::File) {
            self.compress_file(&closed)?;
        }
        let mut next = storage::open_write(&Self::storage_uri(&self.base, self.next_index), &self.opts.storage)?;
        self.next_index += 1;
        let path = file_name(next.path());
        self.metadata.files.push(FileInfo { path: path.clone(), starting_time_ns: i64::MAX, duration_ns: 0, message_count: 0 });
        self.metadata.relative_file_paths.push(path);
        self.file_counts.push_back(BTreeMap::new());
        self.delete_oldest_files();
        next.update_metadata(&self.metadata)?;
        for t in &self.topics {
            next.create_topic(&t.info.meta(), &t.def)?;
        }
        let opened = next.path().to_path_buf();
        self.storage = Some(next);
        if !self.opts.snapshot_mode {
            let (recv, send) = self.last_times;
            for mut m in self.repeated_messages() {
                (m.recv_ns, m.send_ns) = (recv, send);
                self.store(&m)?;
                self.metadata.starting_time_ns = self.metadata.starting_time_ns.min(recv);
                if let Some(f) = self.metadata.files.last_mut() {
                    f.starting_time_ns = f.starting_time_ns.min(recv);
                }
            }
        }
        self.splits.push((closed, opened));
        Ok(())
    }

    fn compress_file(&mut self, path: &Path) -> Result<()> {
        let rel = file_name(path);
        let nonempty = std::fs::metadata(path).map(|m| m.is_file() && m.len() > 0).unwrap_or(false);
        if !nonempty {
            crate::log::warn("rosbag2_compression", &format!("Removing last file: \"{}\" because it either is empty or does not exist.", path.display()));
            return Ok(());
        }
        crate::log::info("rosbag2_compression", &format!("Compressing file: {}", path.display()));
        let out = compression::compress_file(path)?;
        if let Some(p) = self.metadata.relative_file_paths.iter_mut().find(|p| **p == rel) {
            *p = file_name(&out);
        }
        if let Err(e) = std::fs::remove_file(path) {
            crate::log::error(
                "rosbag2_compression",
                &format!("Failed to remove original pre-compressed bag file: \"{}\".{e}", path.display()),
            );
        }
        Ok(())
    }

    /// Write one message (`SequentialWriter::write`).
    pub fn write(&mut self, mut msg: RawMessage) -> Result<()> {
        let t = msg.recv_ns;
        if (self.opts.start_time_ns >= 0 && t < self.opts.start_time_ns) || (self.opts.end_time_ns >= 0 && t > self.opts.end_time_ns) {
            return Ok(());
        }
        if !self.has_topic(&msg.topic) {
            bail!("Failed to write on topic '{}'. Call create_topic() before first write.", msg.topic);
        }
        if self.first_message {
            self.metadata.starting_time_ns = t;
            self.first_message = false;
        }
        if !self.opts.snapshot_mode && self.should_split(t) {
            self.split()?;
            if let Some(f) = self.metadata.files.last_mut() {
                f.starting_time_ns = t;
            }
        }
        self.metadata.starting_time_ns = self.metadata.starting_time_ns.min(t);
        let start = self.metadata.starting_time_ns;
        self.metadata.duration_ns = self.metadata.duration_ns.max(t - start);
        if let Some(f) = self.metadata.files.last_mut() {
            f.starting_time_ns = f.starting_time_ns.min(t);
            f.duration_ns = f.duration_ns.max(t - f.starting_time_ns);
        }
        if self.opts.compressing() == Some(CompressionMode::Message) {
            msg.data = compression::compress_message(&msg.data)?;
        }
        if let Some((depth, q)) = self.repeated.get_mut(&*msg.topic) {
            q.push_back(msg.clone());
            while q.len() > *depth {
                q.pop_front();
            }
        }
        self.last_times = (msg.recv_ns, msg.send_ns);
        if self.opts.snapshot_mode {
            self.buffer(msg);
            return Ok(());
        }
        self.store(&msg)
    }

    /// `MessageCacheCircularBuffer::push`: make room by size and by age.
    fn buffer(&mut self, msg: RawMessage) {
        let (max, len) = (self.opts.max_cache_size, msg.data.len() as u64);
        if max > 0 && len > max {
            crate::log::warn("rosbag2_cpp", "Last message exceeds snapshot buffer size. Dropping message!");
            return;
        }
        let max_age = self.opts.max_cache_duration as i64 * 1_000_000_000;
        if max_age > 0
            && let Some(old) = self.snapshot.front()
            && msg.recv_ns < old.recv_ns
        {
            crate::log::error(
                "rosbag2_cpp",
                &format!(
                    "Can't calculate prospected circular cache buffer duration: oldest message timestamp {} is earlier than new message timestamp {}. Dropping new message!",
                    old.recv_ns, msg.recv_ns
                ),
            );
            return;
        }
        while let Some(old) = self.snapshot.front() {
            let too_big = max > 0 && self.snapshot_bytes + len > max;
            let too_old = max_age > 0 && msg.recv_ns - old.recv_ns > max_age;
            if !too_big && !too_old {
                break;
            }
            self.snapshot_bytes -= old.data.len() as u64;
            self.snapshot.pop_front();
        }
        self.snapshot_bytes += len;
        self.snapshot.push_back(msg);
    }

    /// Snapshot mode: write the buffered messages and start a new file.
    pub fn take_snapshot(&mut self) -> Result<bool> {
        if !self.opts.snapshot_mode {
            crate::log::warn("rosbag2_cpp", "SequentialWriter take_snapshot called when snapshot mode is disabled");
            return Ok(false);
        }
        let mut msgs: Vec<RawMessage> = self.snapshot.drain(..).collect();
        self.snapshot_bytes = 0;
        if let Some((recv, send)) = msgs.first().map(|m| (m.recv_ns, m.send_ns)) {
            // Transient-local messages from before the snapshot window.
            let mut all: Vec<RawMessage> = self.repeated_messages().into_iter().filter(|m| m.recv_ns < recv).collect();
            for m in &mut all {
                (m.recv_ns, m.send_ns) = (recv, send);
            }
            all.append(&mut msgs);
            msgs = all;
        }
        if let (Some(first), Some(last)) = (msgs.first(), msgs.last())
            && let Some(f) = self.metadata.files.last_mut()
        {
            f.starting_time_ns = first.recv_ns;
            f.duration_ns = last.recv_ns - first.recv_ns;
        }
        for m in &msgs {
            self.store(m)?;
        }
        self.split()?;
        Ok(true)
    }

    fn finalize_metadata(&mut self) {
        self.metadata.topics = self.topics.iter().map(|t| t.info.clone()).collect();
        self.metadata.message_count = self.topics.iter().map(|t| t.info.message_count).sum();
    }

    /// Finalize the last file, compress it (FILE mode) and write `metadata.yaml`.
    pub fn close(mut self) -> Result<BagMetadata> {
        self.finalize_metadata();
        if let Some(mut s) = self.storage.take() {
            s.update_metadata(&self.metadata)?;
            let last = s.path().to_path_buf();
            s.close()?;
            if self.opts.compressing() == Some(CompressionMode::File)
                && let Err(e) = self.compress_file(&last)
            {
                crate::log::warn("rosbag2_compression", &format!("Could not compress the last bag file.\n{e}"));
            }
        }
        std::fs::write(self.base.join(METADATA_FILE), self.metadata.to_yaml())?;
        Ok(self.metadata)
    }
}
