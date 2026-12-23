//! MCAP storage (`rosbag2_storage_mcap`): `ros2` profile, `ros2msg` schemas,
//! channel metadata `offered_qos_profiles` / `topic_type_hash`, and the bag
//! metadata in a `rosbag2` metadata record.

use super::{MessageDefinition, RawMessage, ReadFilter, StorageRead, StorageWrite, WriteOptions};
use crate::metadata::{BagMetadata, FileInfo, STORAGE_MCAP, TopicInfo, TopicMeta, parse_qos_profiles, qos_profiles_string};
use anyhow::{Context, Result, anyhow, bail};
use mcap::records::{MessageHeader, Metadata, Record};
use mcap::sans_io::indexed_reader::{IndexedReadEvent, IndexedReader, IndexedReaderOptions, ReadOrder};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::fs::File;
use std::io::{BufWriter, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use yaml_rust2::YamlLoader;

pub const EXTENSION: &str = "mcap";
pub const MCAP_PROFILE: &str = "ros2";
pub const METADATA_RECORD_NAME: &str = "rosbag2";
pub const METADATA_RECORD_KEY: &str = "serialized_metadata";
/// mcap-cpp's default chunk size.
const DEFAULT_CHUNK_SIZE: u64 = 768 * 1024;
const MIN_SPLIT_SIZE: u64 = 1024;

// ---- reading -----------------------------------------------------------------

struct Buffer(memmap2::Mmap);

impl Buffer {
    fn bytes(&self) -> &[u8] {
        &self.0
    }
}

enum ReadState {
    Fresh,
    Indexed(Box<IndexedReader>),
    Linear(VecDeque<LinearMessage>),
    Done,
}

/// A message of a file without a message index, sorted before it is read.
struct LinearMessage {
    topic: Arc<str>,
    recv_ns: i64,
    send_ns: i64,
    data: Payload,
}

enum Payload {
    /// Part of the mapped file (outside chunks): not copied until it is read.
    InFile(std::ops::Range<usize>),
    Owned(Vec<u8>),
}

pub struct McapReader {
    path: PathBuf,
    buf: Buffer,
    summary: Option<mcap::Summary>,
    topics: Vec<TopicMeta>,
    channel_topics: HashMap<u16, Arc<str>>,
    filter: ReadFilter,
    start: i64,
    state: ReadState,
}

fn map_file(path: &Path) -> Result<memmap2::Mmap> {
    let f = File::open(path).with_context(|| format!("opening {}", path.display()))?;
    // SAFETY: read-only mapping; concurrent truncation by another process
    // would be a user error (rosbag2 makes the same assumption).
    Ok(unsafe { memmap2::Mmap::map(&f)? })
}

impl McapReader {
    pub fn open(path: &Path) -> Result<McapReader> {
        Self::open_as(path, path)
    }

    /// Open `file` but call it `path` (a decompressed copy of `path`).
    pub fn open_as(path: &Path, file: &Path) -> Result<McapReader> {
        let buf = Buffer(map_file(file)?);
        if !buf.bytes().starts_with(mcap::MAGIC) {
            bail!("Bad magic in {}", path.display());
        }
        let summary = mcap::Summary::read(buf.bytes()).ok().flatten();
        let mut r = McapReader {
            path: path.to_path_buf(),
            buf,
            summary,
            topics: vec![],
            channel_topics: HashMap::new(),
            filter: ReadFilter::default(),
            start: i64::MIN,
            state: ReadState::Fresh,
        };
        r.load_channels();
        Ok(r)
    }

    fn load_channels(&mut self) {
        let mut chans: Vec<Arc<mcap::Channel<'static>>> = match &self.summary {
            Some(s) => s.channels.values().cloned().collect(),
            None => {
                // No summary (crashed recording): collect channels linearly.
                let mut seen: BTreeMap<u16, Arc<mcap::Channel<'static>>> = BTreeMap::new();
                if let Ok(stream) = mcap::MessageStream::new(self.buf.bytes()) {
                    for m in stream.map_while(Result::ok) {
                        seen.entry(m.channel.id).or_insert_with(|| Arc::new(owned_channel(&m.channel)));
                    }
                }
                seen.into_values().collect()
            }
        };
        chans.sort_by_key(|c| c.id);
        for c in chans {
            self.channel_topics.insert(c.id, Arc::from(c.topic.as_str()));
            self.topics.push(TopicMeta {
                name: c.topic.clone(),
                type_name: c.schema.as_ref().map(|s| s.name.clone()).unwrap_or_default(),
                serialization_format: c.message_encoding.clone(),
                offered_qos: c.metadata.get("offered_qos_profiles").map(|q| parse_qos_profiles(q)).unwrap_or_default(),
                type_hash: c.metadata.get("topic_type_hash").cloned().unwrap_or_default(),
            });
        }
    }

    fn file_name(&self) -> String {
        self.path.to_string_lossy().into_owned()
    }

    /// The last `rosbag2` metadata record, if any.
    fn embedded_metadata(&self) -> Option<String> {
        let buf = self.buf.bytes();
        if let Some(s) = &self.summary
            && !s.metadata_indexes.is_empty()
        {
            return s
                .metadata_indexes
                .iter()
                .filter(|i| i.name == METADATA_RECORD_NAME)
                .filter_map(|i| mcap::read::metadata(buf, i).ok())
                .filter_map(|m| m.metadata.get(METADATA_RECORD_KEY).cloned())
                .next_back();
        }
        mcap::read::LinearReader::new(buf)
            .ok()?
            // a truncated file (killed recorder) repeats the error forever
            .map_while(Result::ok)
            .filter_map(|rec| match rec {
                Record::Metadata(m) if m.name == METADATA_RECORD_NAME => m.metadata.get(METADATA_RECORD_KEY).cloned(),
                _ => None,
            })
            .last()
    }

    fn start_reading(&mut self) -> Result<()> {
        let indexed = self.summary.as_ref().filter(|s| !s.chunk_indexes.is_empty());
        if let Some(summary) = indexed {
            let mut opts = IndexedReaderOptions::new().with_order(ReadOrder::LogTime);
            if let Some(t) = &self.filter.topics {
                opts = opts.include_topics(t.iter().cloned());
            }
            if self.start > 0 {
                opts = opts.starting_at(self.start as u64);
            }
            let r = IndexedReader::new_with_options(summary, opts).map_err(|e| anyhow!("{e}"))?;
            self.state = ReadState::Indexed(Box::new(r));
        } else {
            let mut msgs: Vec<LinearMessage> = vec![];
            let file = self.buf.bytes();
            for m in mcap::MessageStream::new(file)? {
                let m = match m {
                    Ok(m) => m,
                    Err(e) => {
                        // the recorder was killed: everything before this point is good
                        crate::log::warn("rosbag2_storage_mcap", &format!("{} is incomplete, reading what is there: {e}", self.path.display()));
                        break;
                    }
                };
                if !self.filter.accepts(&m.channel.topic) || (m.log_time as i64) < self.start {
                    continue;
                }
                let topic = self.channel_topics.get(&m.channel.id).cloned().unwrap_or_else(|| Arc::from(m.channel.topic.as_str()));
                let data = match m.data {
                    std::borrow::Cow::Borrowed(d) => {
                        let at = (d.as_ptr() as usize).wrapping_sub(file.as_ptr() as usize);
                        if at <= file.len() && d.len() <= file.len() - at { Payload::InFile(at..at + d.len()) } else { Payload::Owned(d.to_vec()) }
                    }
                    std::borrow::Cow::Owned(d) => Payload::Owned(d),
                };
                msgs.push(LinearMessage { topic, recv_ns: m.log_time as i64, send_ns: m.publish_time as i64, data });
            }
            msgs.sort_by_key(|m| m.recv_ns);
            self.state = ReadState::Linear(msgs.into());
        }
        Ok(())
    }
}

fn owned_channel(c: &mcap::Channel<'_>) -> mcap::Channel<'static> {
    mcap::Channel {
        id: c.id,
        topic: c.topic.clone(),
        schema: c.schema.as_ref().map(|s| {
            Arc::new(mcap::Schema { id: s.id, name: s.name.clone(), encoding: s.encoding.clone(), data: std::borrow::Cow::Owned(s.data.to_vec()) })
        }),
        message_encoding: c.message_encoding.clone(),
        metadata: c.metadata.clone(),
    }
}

impl StorageRead for McapReader {
    fn metadata(&mut self) -> Result<BagMetadata> {
        let mut m = match self.embedded_metadata() {
            Some(s) => BagMetadata::from_body_yaml(&s).unwrap_or_default(),
            None => BagMetadata { version: 8, ..Default::default() },
        };
        m.storage_identifier = STORAGE_MCAP.into();
        m.bag_size = self.buf.bytes().len() as u64;
        m.relative_file_paths = vec![self.file_name()];
        let (count, start, end, per_channel) = match self.summary.as_ref().and_then(|s| s.stats.clone()) {
            Some(st) => (st.message_count, st.message_start_time as i64, st.message_end_time as i64, st.channel_message_counts),
            None => {
                let mut per: BTreeMap<u16, u64> = BTreeMap::new();
                let (mut n, mut lo, mut hi) = (0u64, i64::MAX, 0i64);
                for msg in mcap::MessageStream::new(self.buf.bytes())?.map_while(Result::ok) {
                    *per.entry(msg.channel.id).or_insert(0) += 1;
                    n += 1;
                    lo = lo.min(msg.log_time as i64);
                    hi = hi.max(msg.log_time as i64);
                }
                if n == 0 {
                    lo = 0;
                }
                (n, lo, hi, per)
            }
        };
        m.message_count = count;
        m.starting_time_ns = start;
        m.duration_ns = end - start;
        let mut ids: Vec<(&u16, &Arc<str>)> = self.channel_topics.iter().collect();
        ids.sort();
        m.topics = ids
            .into_iter()
            .filter_map(|(id, name)| {
                let t = self.topics.iter().find(|t| t.name == **name)?;
                Some(TopicInfo::from_meta(t, per_channel.get(id).copied().unwrap_or(0)))
            })
            .collect();
        Ok(m)
    }

    fn topics(&self) -> Vec<TopicMeta> {
        self.topics.clone()
    }

    fn message_definitions(&self) -> Vec<MessageDefinition> {
        let Some(s) = &self.summary else { return vec![] };
        let mut schemas: Vec<_> = s.schemas.values().collect();
        schemas.sort_by_key(|s| s.id);
        schemas
            .into_iter()
            .map(|s| MessageDefinition {
                topic_type: s.name.clone(),
                encoding: s.encoding.clone(),
                text: String::from_utf8_lossy(&s.data).into_owned(),
                type_hash: String::new(),
            })
            .collect()
    }

    fn set_filter(&mut self, filter: ReadFilter) {
        self.filter = filter;
        self.state = ReadState::Fresh;
    }

    fn seek(&mut self, t: i64) -> Result<()> {
        self.start = t;
        self.state = ReadState::Fresh;
        Ok(())
    }

    fn set_read_order_received(&mut self) -> bool {
        // rosbag2_storage_mcap: receive-time order needs the message index.
        let indexed = self.summary.as_ref().is_some_and(|s| !s.chunk_indexes.is_empty());
        if !indexed {
            crate::log::warn("rosbag2_storage_mcap", "attempted to read in receive timestamp order with no message index");
        }
        indexed
    }

    fn read_next(&mut self) -> Result<Option<RawMessage>> {
        if matches!(self.state, ReadState::Fresh) {
            self.start_reading()?;
        }
        let buf = self.buf.bytes();
        match &mut self.state {
            ReadState::Indexed(r) => loop {
                match r.next_event() {
                    None => {
                        self.state = ReadState::Done;
                        return Ok(None);
                    }
                    Some(Err(e)) => return Err(anyhow!("reading {}: {e}", self.path.display())),
                    Some(Ok(IndexedReadEvent::ReadChunkRequest { offset, length })) => {
                        let o = offset as usize;
                        let chunk = buf.get(o..o + length).ok_or_else(|| anyhow!("chunk out of bounds in {}", self.path.display()))?;
                        r.insert_chunk_record_data(offset, chunk).map_err(|e| anyhow!("{e}"))?;
                    }
                    Some(Ok(IndexedReadEvent::Message { header, data })) => {
                        let topic = self.channel_topics.get(&header.channel_id).cloned().unwrap_or_else(|| Arc::from(""));
                        return Ok(Some(RawMessage { topic, recv_ns: header.log_time as i64, send_ns: header.publish_time as i64, data: data.to_vec() }));
                    }
                }
            },
            ReadState::Linear(q) => Ok(q.pop_front().map(|m| RawMessage {
                topic: m.topic,
                recv_ns: m.recv_ns,
                send_ns: m.send_ns,
                data: match m.data {
                    Payload::InFile(r) => buf[r].to_vec(),
                    Payload::Owned(d) => d,
                },
            })),
            ReadState::Done | ReadState::Fresh => Ok(None),
        }
    }
}

// ---- writing -----------------------------------------------------------------

/// Counts bytes handed to the file (rosbag2 splits on the data sink size).
struct Counting<W> {
    inner: W,
    pos: u64,
    size: Arc<AtomicU64>,
}

impl<W: Write> Write for Counting<W> {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        let n = self.inner.write(b)?;
        self.pos += n as u64;
        self.size.fetch_max(self.pos, Ordering::Relaxed);
        Ok(n)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        self.inner.flush()
    }
}

impl<W: Seek> Seek for Counting<W> {
    fn seek(&mut self, to: SeekFrom) -> std::io::Result<u64> {
        self.pos = self.inner.seek(to)?;
        Ok(self.pos)
    }
}

pub struct McapWriter {
    path: PathBuf,
    writer: mcap::Writer<Counting<BufWriter<File>>>,
    size: Arc<AtomicU64>,
    schemas: HashMap<String, u16>,
    channels: HashMap<String, u16>,
}

/// mcap-cpp writer options that the Rust writer can express.
struct Opts {
    chunking: bool,
    chunk_size: u64,
    compression: Option<mcap::Compression>,
    level: Option<u32>,
    chunk_crc: bool,
    data_crc: bool,
    summary_crc: bool,
    summary: bool,
    message_index: bool,
    chunk_index: bool,
    statistics: bool,
    summary_offsets: bool,
    repeat_channels: bool,
    repeat_schemas: bool,
    metadata_index: bool,
    attachment_index: bool,
}

fn level_value(name: &str) -> Option<u32> {
    // mcap-cpp's CompressionLevel names mapped to zstd levels.
    Some(match name {
        "Fastest" | "Fast" => 1,
        "Default" => 3,
        "Slow" => 9,
        "Slowest" => 19,
        _ => return None,
    })
}

fn apply_preset(o: &mut Opts, preset: &str) -> Result<()> {
    match preset {
        "" | "none" => {}
        "fastwrite" => {
            o.chunking = false;
            o.summary_crc = false;
        }
        "zstd_fast" => {
            o.compression = Some(mcap::Compression::Zstd);
            o.level = Some(1);
            o.chunk_crc = false;
        }
        "zstd_small" => {
            o.compression = Some(mcap::Compression::Zstd);
            o.level = Some(19);
            o.chunk_size = 4 * 1024 * 1024;
            o.chunk_crc = false;
        }
        other => bail!(
            "Unknown storage preset profile \"{other}\" (valid options are 'none', 'fastwrite', 'zstd_fast', 'zstd_small'): "
        ),
    }
    Ok(())
}

fn apply_config(o: &mut Opts, path: &Path) -> Result<()> {
    let text = std::fs::read_to_string(path).with_context(|| format!("bad file: {}", path.display()))?;
    let docs = YamlLoader::load_from_str(&text).map_err(|e| anyhow!("{e}"))?;
    let Some(node) = docs.into_iter().next() else { return Ok(()) };
    let b = |k: &str| node[k].as_bool();
    if let Some(v) = b("noCRC") {
        o.chunk_crc = !v;
        o.data_crc = !v;
        o.summary_crc = !v;
    }
    if let Some(v) = b("noChunkCRC") {
        o.chunk_crc = !v;
    }
    if let Some(v) = b("enableDataCRC") {
        o.data_crc = v;
    }
    if let Some(v) = b("noSummaryCRC") {
        o.summary_crc = !v;
    }
    if let Some(v) = b("noChunking") {
        o.chunking = !v;
    }
    if let Some(v) = b("noMessageIndex") {
        o.message_index = !v;
    }
    if let Some(v) = b("noSummary") {
        o.summary = !v;
    }
    if let Some(v) = node["chunkSize"].as_i64() {
        o.chunk_size = v.max(1) as u64;
    }
    if let Some(c) = node["compression"].as_str() {
        o.compression = match c {
            "None" | "none" | "" => None,
            "Lz4" | "lz4" => Some(mcap::Compression::Lz4),
            "Zstd" | "zstd" => Some(mcap::Compression::Zstd),
            other => bail!("Unknown compression: {other}"),
        };
    }
    if let Some(l) = node["compressionLevel"].as_str() {
        o.level = level_value(l);
    }
    if let Some(v) = b("noRepeatedSchemas") {
        o.repeat_schemas = !v;
    }
    if let Some(v) = b("noRepeatedChannels") {
        o.repeat_channels = !v;
    }
    if let Some(v) = b("noAttachmentIndex") {
        o.attachment_index = !v;
    }
    if let Some(v) = b("noMetadataIndex") {
        o.metadata_index = !v;
    }
    if let Some(v) = b("noChunkIndex") {
        o.chunk_index = !v;
    }
    if let Some(v) = b("noStatistics") {
        o.statistics = !v;
    }
    if let Some(v) = b("noSummaryOffsets") {
        o.summary_offsets = !v;
    }
    Ok(())
}

impl McapWriter {
    pub fn create(uri: &Path, wo: &WriteOptions) -> Result<McapWriter> {
        let path = PathBuf::from(format!("{}.{EXTENSION}", uri.display()));
        if path.exists() {
            bail!("Failed to create bag: File '{}' already exists!", path.display());
        }
        let mut o = Opts {
            chunking: true,
            chunk_size: DEFAULT_CHUNK_SIZE,
            compression: None,
            level: None,
            chunk_crc: false,
            data_crc: false,
            summary_crc: true,
            summary: true,
            message_index: true,
            chunk_index: true,
            statistics: true,
            summary_offsets: true,
            repeat_channels: true,
            repeat_schemas: true,
            metadata_index: true,
            attachment_index: true,
        };
        apply_preset(&mut o, &wo.preset_profile)?;
        if let Some(cfg) = &wo.config_file {
            apply_config(&mut o, cfg)?;
        }
        let mut opts = mcap::WriteOptions::new()
            .profile(MCAP_PROFILE)
            .library(concat!("rost2 ", env!("CARGO_PKG_VERSION")))
            .compression(o.compression)
            .use_chunks(o.chunking)
            .chunk_size(Some(o.chunk_size))
            .calculate_chunk_crcs(o.chunk_crc)
            .calculate_data_section_crc(o.data_crc)
            .calculate_summary_section_crc(o.summary_crc)
            .emit_message_indexes(o.message_index && o.chunking)
            .emit_chunk_indexes(o.chunk_index && o.chunking)
            .emit_statistics(o.statistics)
            .emit_summary_offsets(o.summary_offsets)
            .repeat_channels(o.repeat_channels)
            .repeat_schemas(o.repeat_schemas)
            .emit_metadata_indexes(o.metadata_index)
            .emit_attachment_indexes(o.attachment_index);
        if !o.summary {
            opts = opts.emit_summary_records(false).emit_summary_offsets(false).emit_statistics(false).emit_chunk_indexes(false);
        }
        if let Some(l) = o.level {
            opts = opts.compression_level(l);
        }
        let file = File::create(&path).with_context(|| format!("creating {}", path.display()))?;
        let size = Arc::new(AtomicU64::new(0));
        let writer = opts.create(Counting { inner: BufWriter::new(file), pos: 0, size: size.clone() })?;
        Ok(McapWriter { path, writer, size, schemas: HashMap::new(), channels: HashMap::new() })
    }
}

impl StorageWrite for McapWriter {
    fn create_topic(&mut self, topic: &TopicMeta, def: &MessageDefinition) -> Result<()> {
        if self.channels.contains_key(&topic.name) {
            return Ok(());
        }
        let schema_id = match self.schemas.get(&topic.type_name) {
            Some(id) => *id,
            None => {
                let id = self.writer.add_schema(&topic.type_name, &def.encoding, def.text.as_bytes())?;
                self.schemas.insert(topic.type_name.clone(), id);
                id
            }
        };
        let mut md = BTreeMap::new();
        md.insert("offered_qos_profiles".to_string(), qos_profiles_string(&topic.offered_qos));
        md.insert("topic_type_hash".to_string(), topic.type_hash.clone());
        let id = self.writer.add_channel(schema_id, &topic.name, &topic.serialization_format, &md)?;
        self.channels.insert(topic.name.clone(), id);
        Ok(())
    }

    fn remove_topic(&mut self, topic: &str) -> Result<()> {
        self.channels.remove(topic);
        Ok(())
    }

    fn write(&mut self, msg: &RawMessage) -> Result<()> {
        let Some(&id) = self.channels.get(&*msg.topic) else { bail!("Unknown message topic \"{}\"", msg.topic) };
        self.writer.write_to_known_channel(
            &MessageHeader { channel_id: id, sequence: 0, log_time: msg.recv_ns as u64, publish_time: msg.send_ns.max(0) as u64 },
            &msg.data,
        )?;
        Ok(())
    }

    fn size(&self) -> u64 {
        self.size.load(Ordering::Relaxed)
    }

    fn update_metadata(&mut self, metadata: &BagMetadata) -> Result<()> {
        // (Jazzy's MCAP plugin is built without the "no message compression"
        // check, so MESSAGE-mode MCAP bags are valid there.)
        let mut map = BTreeMap::new();
        map.insert(METADATA_RECORD_KEY.to_string(), metadata.body_yaml(""));
        self.writer.write_metadata(&Metadata { name: METADATA_RECORD_NAME.into(), metadata: map })?;
        Ok(())
    }

    fn close(mut self: Box<Self>) -> Result<()> {
        self.writer.finish()?;
        Ok(())
    }

    fn path(&self) -> &Path {
        &self.path
    }

    fn minimum_split_size(&self) -> u64 {
        MIN_SPLIT_SIZE
    }
}

/// Single-file metadata entry for `files:`.
pub fn file_info(name: &str, m: &BagMetadata) -> FileInfo {
    FileInfo { path: name.into(), starting_time_ns: m.starting_time_ns, duration_ns: m.duration_ns, message_count: m.message_count }
}
