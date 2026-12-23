//! rosbag2 storage plugins: one storage file per split, MCAP (`.mcap`) or
//! sqlite3 (`.db3`), behind a common read/write interface like
//! `rosbag2_storage::storage_interfaces`.

pub mod mcap;
pub mod sqlite;

use crate::metadata::{BagMetadata, STORAGE_MCAP, STORAGE_SQLITE3, TopicMeta};
use anyhow::{Result, bail};
use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::Arc;

/// rosbag2's default storage plugin in Jazzy.
pub const DEFAULT_STORAGE_ID: &str = STORAGE_MCAP;
/// Storage plugins rost2 implements, in `ros2 bag list storage` order.
pub const STORAGE_IDS: &[&str] = &[STORAGE_SQLITE3, STORAGE_MCAP];

/// A message definition as stored with the topic (`rosbag2_storage::MessageDefinition`).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MessageDefinition {
    pub topic_type: String,
    /// `ros2msg`, `ros2idl`, or `unknown`/empty when the definition was not found.
    pub encoding: String,
    pub text: String,
    pub type_hash: String,
}

impl MessageDefinition {
    pub fn empty_for(topic_type: &str) -> MessageDefinition {
        MessageDefinition { topic_type: topic_type.into(), encoding: "unknown".into(), text: String::new(), type_hash: String::new() }
    }
}

/// One serialized message (`rosbag2_storage::SerializedBagMessage`).
#[derive(Debug, Clone)]
pub struct RawMessage {
    pub topic: Arc<str>,
    /// Receive time (MCAP log time, sqlite `timestamp`).
    pub recv_ns: i64,
    /// Publish (source) time; 0 when unknown (sqlite3 does not store it).
    pub send_ns: i64,
    pub data: Vec<u8>,
}

/// Storage-level read filter.
#[derive(Debug, Clone, Default)]
pub struct ReadFilter {
    /// `None` = every topic.
    pub topics: Option<HashSet<String>>,
}

impl ReadFilter {
    pub fn accepts(&self, topic: &str) -> bool {
        self.topics.as_ref().is_none_or(|t| t.contains(topic))
    }
}

pub trait StorageRead {
    /// Metadata of this single file, as `ReadOnlyInterface::get_metadata`.
    fn metadata(&mut self) -> Result<BagMetadata>;
    fn topics(&self) -> Vec<TopicMeta>;
    fn message_definitions(&self) -> Vec<MessageDefinition>;
    fn set_filter(&mut self, filter: ReadFilter);
    /// Restart reading at the first message with `recv_ns >= t`.
    fn seek(&mut self, t: i64) -> Result<()>;
    /// Next message in receive-time order (ties in storage order).
    fn read_next(&mut self) -> Result<Option<RawMessage>>;
    /// `set_read_order(ReceivedTimestamp)`: false (after rosbag2's warning)
    /// when the file cannot be read in that order (MCAP without a message
    /// index); rost2 still reads it, sorted in memory.
    fn set_read_order_received(&mut self) -> bool {
        true
    }
}

pub trait StorageWrite {
    fn create_topic(&mut self, topic: &TopicMeta, def: &MessageDefinition) -> Result<()>;
    fn remove_topic(&mut self, topic: &str) -> Result<()>;
    fn write(&mut self, msg: &RawMessage) -> Result<()>;
    /// Current size of the file, as used for `--max-bag-size` splitting.
    fn size(&self) -> u64;
    fn update_metadata(&mut self, metadata: &BagMetadata) -> Result<()>;
    /// Finalize the file.
    fn close(self: Box<Self>) -> Result<()>;
    /// Path of the storage file (with extension).
    fn path(&self) -> &Path;
    /// Smallest `--max-bag-size` this storage accepts.
    fn minimum_split_size(&self) -> u64;
}

/// Options for creating a storage file.
#[derive(Debug, Clone, Default)]
pub struct WriteOptions {
    pub storage_id: String,
    pub preset_profile: String,
    pub config_file: Option<PathBuf>,
}

/// Create `<uri>.<ext>` for writing.
pub fn open_write(uri: &Path, opts: &WriteOptions) -> Result<Box<dyn StorageWrite>> {
    match opts.storage_id.as_str() {
        "" | STORAGE_MCAP => Ok(Box::new(mcap::McapWriter::create(uri, opts)?)),
        STORAGE_SQLITE3 => Ok(Box::new(sqlite::SqliteWriter::create(uri, opts)?)),
        other => bail!("No storage plugin found with ID '{other}'."),
    }
}

/// Which plugin can read `path`: by explicit id, else by extension / magic.
pub fn detect_storage(path: &Path, storage_id: &str) -> Option<&'static str> {
    match storage_id {
        STORAGE_MCAP => return Some(STORAGE_MCAP),
        STORAGE_SQLITE3 => return Some(STORAGE_SQLITE3),
        _ => {}
    }
    let mut head = [0u8; 16];
    if let Ok(mut f) = std::fs::File::open(path) {
        use std::io::Read;
        let n = f.read(&mut head).unwrap_or(0);
        if n >= 8 && head.starts_with(b"\x89MCAP0\r\n") {
            return Some(STORAGE_MCAP);
        }
        if n >= 16 && head.starts_with(b"SQLite format 3\0") {
            return Some(STORAGE_SQLITE3);
        }
    }
    match path.extension().and_then(|e| e.to_str()) {
        Some("mcap") => Some(STORAGE_MCAP),
        Some("db3") => Some(STORAGE_SQLITE3),
        _ => None,
    }
}

/// Open one storage file for reading.
pub fn open_read(path: &Path, storage_id: &str) -> Result<Box<dyn StorageRead>> {
    match detect_storage(path, storage_id) {
        Some(STORAGE_MCAP) => Ok(Box::new(mcap::McapReader::open(path)?)),
        Some(STORAGE_SQLITE3) => Ok(Box::new(sqlite::SqliteReader::open(path)?)),
        _ => bail!("No storage could be initialized from the inputs."),
    }
}

/// Open `file`, a temporary decompressed copy of the storage file `path`. The copy may be
/// deleted as soon as this returns: the reader keeps it open.
pub fn open_read_copy(path: &Path, file: &Path, storage_id: &str) -> Result<Box<dyn StorageRead>> {
    match detect_storage(file, storage_id) {
        Some(STORAGE_MCAP) => Ok(Box::new(mcap::McapReader::open_as(path, file)?)),
        Some(STORAGE_SQLITE3) => Ok(Box::new(sqlite::SqliteReader::open_as(path, file)?)),
        _ => bail!("No storage could be initialized from the inputs."),
    }
}
