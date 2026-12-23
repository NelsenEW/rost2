//! sqlite3 storage (`rosbag2_storage_sqlite3`, database schema version 4):
//! tables `schema`, `metadata`, `topics`, `message_definitions`, `messages`.

use super::{MessageDefinition, RawMessage, ReadFilter, StorageRead, StorageWrite, WriteOptions};
use crate::metadata::{BagMetadata, STORAGE_SQLITE3, TopicInfo, TopicMeta, parse_qos_profiles, qos_profiles_string};
use anyhow::{Context, Result, anyhow, bail};
use rusqlite::{Connection, OpenFlags, params};
use std::collections::{HashMap, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use yaml_rust2::YamlLoader;

pub const EXTENSION: &str = "db3";
pub const DB_SCHEMA_VERSION: i64 = 4;
/// Minimum size of a sqlite3 database file in bytes (84 KiB).
const MIN_SPLIT_SIZE: u64 = 86016;
const READ_BATCH: i64 = 1000;
/// ... or fewer, once they hold this many bytes (camera images).
const READ_BATCH_BYTES: usize = 16 << 20;
/// Commit the write transaction after this many messages.
const COMMIT_EVERY: usize = 256;
/// ... or this long after the last commit, so that a slow topic survives a killed recorder.
const COMMIT_AFTER: std::time::Duration = std::time::Duration::from_secs(1);

fn table_exists(c: &Connection, name: &str) -> bool {
    c.query_row("SELECT count(*) FROM sqlite_master WHERE type='table' AND name=?", [name], |r| r.get::<_, i64>(0)).unwrap_or(0) > 0
}

fn field_exists(c: &Connection, table: &str, field: &str) -> bool {
    let Ok(mut st) = c.prepare(&format!("PRAGMA table_info({table})")) else { return false };
    let Ok(rows) = st.query_map([], |r| r.get::<_, String>(1)) else { return false };
    rows.flatten().any(|n| n == field)
}

/// `storage_config_uri` YAML: `{read: {pragmas: [...]}, write: {pragmas: [...]}}`.
fn config_pragmas(path: &Path, section: &str) -> Result<Vec<String>> {
    let text = std::fs::read_to_string(path).with_context(|| format!("bad file: {}", path.display()))?;
    let docs = YamlLoader::load_from_str(&text).map_err(|e| anyhow!("{e}"))?;
    let Some(node) = docs.first() else { return Ok(vec![]) };
    Ok(node[section]["pragmas"].as_vec().map(|v| v.iter().filter_map(|p| p.as_str().map(String::from)).collect()).unwrap_or_default())
}

fn pragma_name(p: &str) -> String {
    let cut = p.find(['=', '(']).unwrap_or(p.len());
    p[..cut].trim().to_string()
}

// ---- reading -----------------------------------------------------------------

pub struct SqliteReader {
    path: PathBuf,
    conn: Connection,
    schema_version: i64,
    topics: Vec<(i64, TopicMeta)>,
    topic_names: HashMap<i64, Arc<str>>,
    filter: ReadFilter,
    /// Position: last (timestamp, id) returned.
    cursor: (i64, i64),
    queue: VecDeque<RawMessage>,
    exhausted: bool,
}

impl SqliteReader {
    pub fn open(path: &Path) -> Result<SqliteReader> {
        if !path.exists() {
            bail!("Failed to read from bag: File '{}' does not exist!", path.display());
        }
        let conn = Connection::open_with_flags(path, OpenFlags::SQLITE_OPEN_READ_ONLY | OpenFlags::SQLITE_OPEN_NO_MUTEX)
            .map_err(|e| anyhow!("Failed to setup storage. Error: Could not read-only open database. SQLite error: {e}"))?;
        let r = Self::init(path, conn)?;
        crate::log::info("rosbag2_storage", &format!("Opened database '{}' for READ_ONLY.", path.display()));
        Ok(r)
    }

    /// Open `file` but call it `path` (a decompressed copy of `path`).
    pub fn open_as(path: &Path, file: &Path) -> Result<SqliteReader> {
        let conn = Connection::open_with_flags(file, OpenFlags::SQLITE_OPEN_READ_ONLY | OpenFlags::SQLITE_OPEN_NO_MUTEX)?;
        Self::init(path, conn)
    }

    fn init(path: &Path, conn: Connection) -> Result<SqliteReader> {
        let schema_version = if table_exists(&conn, "schema") {
            conn.query_row("SELECT schema_version FROM schema", [], |r| r.get::<_, i64>(0)).unwrap_or(3)
        } else if field_exists(&conn, "topics", "offered_qos_profiles") {
            2
        } else {
            1
        };
        let has_qos = field_exists(&conn, "topics", "offered_qos_profiles");
        let has_hash = field_exists(&conn, "topics", "type_description_hash");
        let sql = format!(
            "SELECT id, name, type, serialization_format, {}, {} FROM topics ORDER BY id",
            if has_qos { "offered_qos_profiles" } else { "''" },
            if has_hash { "type_description_hash" } else { "''" }
        );
        let mut topics = vec![];
        {
            let mut st = conn.prepare(&sql).context("reading topics table")?;
            let rows = st.query_map([], |r| {
                Ok((r.get::<_, i64>(0)?, r.get::<_, String>(1)?, r.get::<_, String>(2)?, r.get::<_, String>(3)?, r.get::<_, String>(4)?, r.get::<_, String>(5)?))
            })?;
            for row in rows {
                let (id, name, ty, ser, qos, hash) = row?;
                topics.push((id, TopicMeta { name, type_name: ty, serialization_format: ser, offered_qos: parse_qos_profiles(&qos), type_hash: hash }));
            }
        }
        let topic_names = topics.iter().map(|(id, t)| (*id, Arc::from(t.name.as_str()))).collect();
        Ok(SqliteReader {
            path: path.to_path_buf(),
            conn,
            schema_version,
            topics,
            topic_names,
            filter: ReadFilter::default(),
            cursor: (i64::MIN, i64::MIN),
            queue: VecDeque::new(),
            exhausted: false,
        })
    }

    fn fill(&mut self) -> Result<()> {
        let mut st = self.conn.prepare_cached(
            "SELECT timestamp, messages.id, topic_id, data FROM messages \
             WHERE timestamp > ?1 OR (timestamp = ?1 AND messages.id > ?2) \
             ORDER BY timestamp, messages.id LIMIT ?3",
        )?;
        let mut rows = st.query(params![self.cursor.0, self.cursor.1, READ_BATCH])?;
        let (mut n, mut bytes) = (0, 0);
        while let Some(r) = rows.next()? {
            n += 1;
            let ts: i64 = r.get(0)?;
            let id: i64 = r.get(1)?;
            let tid: i64 = r.get(2)?;
            self.cursor = (ts, id);
            let Some(topic) = self.topic_names.get(&tid) else { continue };
            if !self.filter.accepts(topic) {
                continue;
            }
            let data: Vec<u8> = r.get(3)?;
            bytes += data.len();
            self.queue.push_back(RawMessage { topic: topic.clone(), recv_ns: ts, send_ns: 0, data });
            if bytes >= READ_BATCH_BYTES {
                return Ok(()); // the next call continues at the cursor
            }
        }
        if n < READ_BATCH {
            self.exhausted = true;
        }
        Ok(())
    }
}

impl StorageRead for SqliteReader {
    fn metadata(&mut self) -> Result<BagMetadata> {
        let c = &self.conn;
        let mut m = BagMetadata::default();
        let mut from_table = false;
        if self.schema_version >= 3 && table_exists(c, "metadata") {
            let last: Option<String> = c.query_row("SELECT metadata FROM metadata ORDER BY id DESC LIMIT 1", [], |r| r.get(0)).ok();
            if let Some(text) = last
                && let Ok(parsed) = BagMetadata::from_body_yaml(&text)
            {
                m = parsed;
                from_table = true;
            }
        }
        if !from_table {
            m.storage_identifier = STORAGE_SQLITE3.into();
            m.relative_file_paths = vec![self.path.to_string_lossy().into_owned()];
        }
        m.message_count = 0;
        m.topics = self.topics.iter().map(|(_, t)| TopicInfo::from_meta(t, 0)).collect();
        let (mut lo, mut hi) = (i64::MAX, 0i64);
        {
            let mut st = c.prepare("SELECT topic_id, COUNT(id), MIN(timestamp), MAX(timestamp) FROM messages GROUP BY topic_id")?;
            let rows = st.query_map([], |r| Ok((r.get::<_, i64>(0)?, r.get::<_, i64>(1)?, r.get::<_, i64>(2)?, r.get::<_, i64>(3)?)))?;
            for row in rows {
                let (tid, n, mn, mx) = row?;
                if let Some(name) = self.topic_names.get(&tid)
                    && let Some(t) = m.topics.iter_mut().find(|t| *t.name == **name)
                {
                    t.message_count += n as u64;
                }
                m.message_count += n as u64;
                lo = lo.min(mn);
                hi = hi.max(mx);
            }
        }
        if m.message_count == 0 {
            lo = 0;
            hi = 0;
        }
        m.starting_time_ns = lo;
        m.duration_ns = hi - lo;
        let page_size: i64 = c.query_row("PRAGMA page_size", [], |r| r.get(0)).unwrap_or(4096);
        let page_count: i64 = c.query_row("PRAGMA page_count", [], |r| r.get(0)).unwrap_or(0);
        m.bag_size = (page_size * page_count) as u64;
        if self.schema_version >= 3 && table_exists(c, "schema") {
            m.ros_distro = c.query_row("SELECT ros_distro FROM schema", [], |r| r.get(0)).unwrap_or_default();
        }
        Ok(m)
    }

    fn topics(&self) -> Vec<TopicMeta> {
        self.topics.iter().map(|(_, t)| t.clone()).collect()
    }

    fn message_definitions(&self) -> Vec<MessageDefinition> {
        if self.schema_version < 4 {
            return vec![];
        }
        let Ok(mut st) =
            self.conn.prepare("SELECT topic_type, encoding, encoded_message_definition, type_description_hash FROM message_definitions ORDER BY id")
        else {
            return vec![];
        };
        st.query_map([], |r| Ok(MessageDefinition { topic_type: r.get(0)?, encoding: r.get(1)?, text: r.get(2)?, type_hash: r.get(3)? }))
            .map(|rows| rows.flatten().collect())
            .unwrap_or_default()
    }

    fn set_filter(&mut self, filter: ReadFilter) {
        self.filter = filter;
        self.queue.clear();
        self.exhausted = false;
        self.cursor = (i64::MIN, i64::MIN);
    }

    fn seek(&mut self, t: i64) -> Result<()> {
        self.queue.clear();
        self.exhausted = false;
        self.cursor = (t.saturating_sub(1), i64::MAX);
        Ok(())
    }

    fn read_next(&mut self) -> Result<Option<RawMessage>> {
        while self.queue.is_empty() && !self.exhausted {
            self.fill()?;
        }
        Ok(self.queue.pop_front())
    }
}

// ---- writing -----------------------------------------------------------------

pub struct SqliteWriter {
    path: PathBuf,
    conn: Connection,
    topics: HashMap<String, i64>,
    definitions: HashMap<String, i64>,
    pending: usize,
    last_commit: std::time::Instant,
    in_tx: bool,
    page_size: u64,
    size: u64,
}

impl SqliteWriter {
    pub fn create(uri: &Path, wo: &WriteOptions) -> Result<SqliteWriter> {
        let path = PathBuf::from(format!("{}.{EXTENSION}", uri.display()));
        if path.exists() {
            bail!("Failed to create bag: File '{}' already exists!", path.display());
        }
        let resilient = match wo.preset_profile.as_str() {
            "" | "none" => false,
            "resilient" => true,
            other => bail!(
                "Invalid storage preset profile string: {other}\nValid options are:\n'none': configure writer for maximum write throughput and to minimize dropped messages.\n'resilient': indicate preference for avoiding data corruption in case of crashes, at the cost of performance. Setting this flag disables optimization settings for storage."
            ),
        };
        let conn = Connection::open_with_flags(&path, OpenFlags::SQLITE_OPEN_READ_WRITE | OpenFlags::SQLITE_OPEN_CREATE | OpenFlags::SQLITE_OPEN_NO_MUTEX)
            .map_err(|e| anyhow!("Failed to setup storage. Error: Could not read-write open database. SQLite error: {e}"))?;
        let mut pragmas: Vec<String> = match &wo.config_file {
            Some(p) => config_pragmas(p, "write")?,
            None => vec![],
        };
        let have: Vec<String> = pragmas.iter().map(|p| pragma_name(p)).collect();
        let defaults: &[(&str, &str)] = if resilient {
            &[("journal_mode", "journal_mode=WAL"), ("synchronous", "synchronous=NORMAL")]
        } else {
            &[("journal_mode", "journal_mode=MEMORY"), ("synchronous", "synchronous=OFF")]
        };
        for (name, stmt) in defaults {
            if !have.iter().any(|h| h == name) {
                pragmas.push((*stmt).to_string());
            }
        }
        for p in &pragmas {
            // Assignments may or may not return a row.
            let mut st = conn.prepare(&format!("PRAGMA {p};"))?;
            let mut rows = st.query([])?;
            while rows.next()?.is_some() {}
        }
        conn.execute_batch(
            "CREATE TABLE schema(schema_version INTEGER PRIMARY KEY,ros_distro TEXT NOT NULL);\
             CREATE TABLE metadata(id INTEGER PRIMARY KEY,metadata_version INTEGER NOT NULL,metadata TEXT NOT NULL);\
             CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT NOT NULL,type TEXT NOT NULL,serialization_format TEXT NOT NULL,offered_qos_profiles TEXT NOT NULL,type_description_hash TEXT NOT NULL);\
             CREATE TABLE message_definitions(id INTEGER PRIMARY KEY,topic_type TEXT NOT NULL,encoding TEXT NOT NULL,encoded_message_definition TEXT NOT NULL,type_description_hash TEXT NOT NULL);\
             CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER NOT NULL,timestamp INTEGER NOT NULL, data BLOB NOT NULL);\
             CREATE INDEX timestamp_idx ON messages (timestamp ASC);",
        )?;
        let distro = std::env::var("ROS_DISTRO").unwrap_or_default();
        conn.execute("INSERT INTO schema (schema_version, ros_distro) VALUES (?, ?)", params![DB_SCHEMA_VERSION, distro])?;
        let page_size: i64 = conn.query_row("PRAGMA page_size", [], |r| r.get(0))?;
        let mut w = SqliteWriter {
            path,
            conn,
            topics: HashMap::new(),
            definitions: HashMap::new(),
            pending: 0,
            last_commit: std::time::Instant::now(),
            in_tx: false,
            page_size: page_size as u64,
            size: 0,
        };
        w.refresh_size();
        crate::log::info("rosbag2_storage", &format!("Opened database '{}' for READ_WRITE.", w.path.display()));
        Ok(w)
    }

    fn refresh_size(&mut self) {
        let pages: i64 = self.conn.query_row("PRAGMA page_count", [], |r| r.get(0)).unwrap_or(0);
        self.size = pages as u64 * self.page_size;
    }

    fn commit(&mut self) -> Result<()> {
        if self.in_tx {
            self.conn.execute_batch("COMMIT;")?;
            self.in_tx = false;
            self.pending = 0;
            self.last_commit = std::time::Instant::now();
            self.refresh_size();
        }
        Ok(())
    }
}

impl StorageWrite for SqliteWriter {
    fn create_topic(&mut self, topic: &TopicMeta, def: &MessageDefinition) -> Result<()> {
        self.commit()?;
        if !self.topics.contains_key(&topic.name) {
            self.conn.execute(
                "INSERT INTO topics(name, type, serialization_format, offered_qos_profiles, type_description_hash) VALUES (?, ?, ?, ?, ?)",
                params![topic.name, topic.type_name, topic.serialization_format, qos_profiles_string(&topic.offered_qos), topic.type_hash],
            )?;
            self.topics.insert(topic.name.clone(), self.conn.last_insert_rowid());
        }
        if !def.topic_type.is_empty() && !self.definitions.contains_key(&def.topic_type) {
            let hash = if def.type_hash.is_empty() { &topic.type_hash } else { &def.type_hash };
            self.conn.execute(
                "INSERT INTO message_definitions (topic_type, encoding, encoded_message_definition, type_description_hash) VALUES (?, ?, ?, ?)",
                params![def.topic_type, def.encoding, def.text, hash],
            )?;
            self.definitions.insert(def.topic_type.clone(), self.conn.last_insert_rowid());
        }
        self.refresh_size();
        Ok(())
    }

    fn remove_topic(&mut self, topic: &str) -> Result<()> {
        self.commit()?;
        if self.topics.remove(topic).is_some() {
            self.conn.execute("DELETE FROM topics where name = ?", [topic])?;
        }
        Ok(())
    }

    fn write(&mut self, msg: &RawMessage) -> Result<()> {
        let Some(&id) = self.topics.get(&*msg.topic) else { bail!("Topic '{}' has not been created yet! Call 'create_topic' first.", msg.topic) };
        if !self.in_tx {
            self.conn.execute_batch("BEGIN TRANSACTION;")?;
            self.in_tx = true;
        }
        self.conn.prepare_cached("INSERT INTO messages (timestamp, topic_id, data) VALUES (?, ?, ?);")?.execute(params![msg.recv_ns, id, msg.data])?;
        self.size += msg.data.len() as u64 + 24;
        self.pending += 1;
        if self.pending >= COMMIT_EVERY || self.last_commit.elapsed() >= COMMIT_AFTER {
            self.commit()?;
        }
        Ok(())
    }

    fn size(&self) -> u64 {
        self.size
    }

    fn update_metadata(&mut self, metadata: &BagMetadata) -> Result<()> {
        self.commit()?;
        self.conn
            .execute("INSERT INTO metadata (metadata_version, metadata) VALUES (?, ?)", params![metadata.version, metadata.body_yaml("")])?;
        self.refresh_size();
        Ok(())
    }

    fn close(mut self: Box<Self>) -> Result<()> {
        self.commit()?;
        Ok(())
    }

    fn path(&self) -> &Path {
        &self.path
    }

    fn minimum_split_size(&self) -> u64 {
        MIN_SPLIT_SIZE
    }
}
