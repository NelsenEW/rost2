//! Opens rosbag2 bags (a bag directory with `metadata.yaml`, or a single
//! storage file) of any storage and compression, and iterates their
//! messages like `rosbag2_cpp::readers::SequentialReader`.

use crate::compression::{self, CompressionMode};
use crate::metadata::{BagMetadata, METADATA_FILE, TopicMeta};
use crate::storage::{self, MessageDefinition, RawMessage, ReadFilter, StorageRead};
use anyhow::{Context, Result, bail};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

pub struct Bag {
    /// The bag directory, or the storage file for a bare file.
    pub root: PathBuf,
    pub metadata: BagMetadata,
    /// Storage files in playback order.
    pub files: Vec<PathBuf>,
    /// Explicit storage id (`-s`), empty = detect.
    pub storage_id: String,
}

/// A message read from a bag (decompressed).
pub type BagMessage = RawMessage;

/// Size of the regular files directly inside `dir`
/// (`rcutils_calculate_directory_size`).
pub fn directory_size(dir: &Path) -> u64 {
    std::fs::read_dir(dir)
        .map(|rd| rd.flatten().filter_map(|e| e.metadata().ok()).filter(|m| m.is_file()).map(|m| m.len()).sum())
        .unwrap_or(0)
}

fn resolve(dir: &Path, rel: &str) -> PathBuf {
    let p = dir.join(rel);
    if p.exists() {
        return p;
    }
    // Older bags stored paths prefixed with the bag name.
    match Path::new(rel).file_name() {
        Some(f) if dir.join(f).exists() => dir.join(f),
        _ => p,
    }
}

impl Bag {
    /// Open the metadata like `rosbag2_cpp::Info::read_metadata`.
    pub fn open(path: &Path) -> Result<Bag> {
        Self::open_with_storage(path, "")
    }

    pub fn open_with_storage(path: &Path, storage_id: &str) -> Result<Bag> {
        if !path.exists() {
            bail!("Bag path {} does not exist.", path.display());
        }
        let meta_path = path.join(METADATA_FILE);
        if path.is_dir() && meta_path.is_file() {
            let text = std::fs::read_to_string(&meta_path)?;
            let mut metadata = BagMetadata::from_yaml(&text).map_err(|e| anyhow::anyhow!("Exception on parsing info file: {e:#}"))?;
            metadata.bag_size = directory_size(path);
            let files = metadata.storage_paths().iter().map(|p| resolve(path, p)).collect();
            return Ok(Bag { root: path.to_path_buf(), metadata, files, storage_id: storage_id.into() });
        }
        if path.is_dir() {
            bail!("Could not find metadata in bag directory {}", path.display());
        }
        let mut s = storage::open_read(path, storage_id).map_err(|_| anyhow::anyhow!("No plugin detected that could open file {}", path.display()))?;
        let metadata = s.metadata()?;
        Ok(Bag { root: path.to_path_buf(), metadata, files: vec![path.to_path_buf()], storage_id: storage_id.into() })
    }

    pub fn is_directory(&self) -> bool {
        self.root.is_dir()
    }

    pub fn compression_mode(&self) -> CompressionMode {
        if self.metadata.compression_format.is_empty() { CompressionMode::None } else { CompressionMode::parse(&self.metadata.compression_mode) }
    }

    /// Total size of the bag on disk.
    pub fn size_bytes(&self) -> u64 {
        if self.root.is_file() { std::fs::metadata(&self.root).map(|m| m.len()).unwrap_or(0) } else { directory_size(&self.root) }
    }

    /// Storage id from metadata or detection.
    pub fn storage_id(&self) -> String {
        if !self.storage_id.is_empty() {
            return self.storage_id.clone();
        }
        self.metadata.storage_identifier.clone()
    }

    /// Open one storage file of this bag, decompressing FILE-mode files.
    pub fn open_file(&self, path: &Path) -> Result<Box<dyn StorageRead>> {
        let id = self.storage_id();
        // By name, not by the metadata: a file whose compression failed is still plain.
        if path.extension().is_some_and(|e| e == compression::ZSTD) {
            let copy = compression::decompress_file(path)?;
            return storage::open_read_copy(&path.with_extension(""), copy.path(), &id);
        }
        storage::open_read(path, &id).with_context(|| format!("opening {}", path.display()))
    }

    /// Topics with types/QoS (metadata order).
    pub fn topics(&self) -> Vec<TopicMeta> {
        self.metadata.topics.iter().map(|t| t.meta()).collect()
    }

    /// Message definitions from the first readable storage file.
    pub fn message_definitions(&self) -> Vec<MessageDefinition> {
        self.files.iter().find_map(|f| self.open_file(f).ok()).map(|s| s.message_definitions()).unwrap_or_default()
    }

    pub fn reader(&self) -> Result<BagReader<'_>> {
        Ok(BagReader { bag: self, idx: 0, current: None, filter: ReadFilter::default(), start: i64::MIN })
    }

    /// Per-topic total serialized size (`bag info -v` "Size Contribution"),
    /// as stored (compressed payloads count compressed).
    pub fn size_contributions(&self) -> Result<BTreeMap<String, u64>> {
        let mut out = BTreeMap::new();
        for f in &self.files {
            let mut s = match self.open_file(f) {
                Ok(s) => s,
                Err(_) => continue,
            };
            while let Some(m) = s.read_next()? {
                *out.entry(m.topic.to_string()).or_insert(0) += m.data.len() as u64;
            }
        }
        Ok(out)
    }

    /// Visit every message in order (decompressed).
    pub fn for_each_message(&self, mut f: impl FnMut(BagMessage) -> Result<bool>) -> Result<()> {
        let mut r = self.reader()?;
        while let Some(m) = r.read_next()? {
            if !f(m)? {
                break;
            }
        }
        Ok(())
    }
}

/// Sequential reader over all files of a bag.
pub struct BagReader<'a> {
    bag: &'a Bag,
    idx: usize,
    current: Option<Box<dyn StorageRead>>,
    filter: ReadFilter,
    start: i64,
}

impl BagReader<'_> {
    pub fn set_filter(&mut self, filter: ReadFilter) {
        self.filter = filter;
        self.idx = 0;
        self.current = None;
    }

    /// Index of the storage file currently being read.
    pub fn file_index(&self) -> usize {
        self.idx.min(self.bag.files.len().saturating_sub(1))
    }

    /// Path of storage file `i` (as rosbag2 reports it in split events).
    pub fn file_path(&self, i: usize) -> Option<String> {
        self.bag.files.get(i).map(|p| p.to_string_lossy().into_owned())
    }

    /// Restart at the first message with `recv_ns >= t`.
    pub fn seek(&mut self, t: i64) {
        self.start = t;
        self.idx = 0;
        self.current = None;
    }

    pub fn read_next(&mut self) -> Result<Option<RawMessage>> {
        loop {
            if self.current.is_none() {
                let Some(path) = self.bag.files.get(self.idx) else { return Ok(None) };
                let mut s = self.bag.open_file(path)?;
                s.set_filter(self.filter.clone());
                if self.start != i64::MIN {
                    s.seek(self.start)?;
                }
                self.current = Some(s);
            }
            let s = self.current.as_mut().unwrap();
            match s.read_next()? {
                Some(mut m) => {
                    if self.bag.compression_mode() == CompressionMode::Message {
                        m.data = compression::decompress_message(&m.data)?;
                    }
                    return Ok(Some(m));
                }
                None => {
                    self.current = None;
                    self.idx += 1;
                }
            }
        }
    }
}
