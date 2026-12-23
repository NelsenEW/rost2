//! A Zenoh session speaking rmw_zenoh_cpp's conventions: graph snapshots
//! from liveliness tokens, raw CDR pub/sub and a service client.
//!
//! Session handling follows ros2-client 0.12.1 `zenoh_backend/{context,
//! pubsub,service}.rs` (Apache-2.0) and rmw_zenoh_cpp 0.2.x (Jazzy).

use crate::attachment::{Attachment, Gid, gid_from_token, now_nanos};
use crate::keyexpr::{self, EntityKind, NodeIds, Token, Topic};
use crate::{qos as zqos, timing};
use anyhow::{Context, Result, anyhow, bail};
use rost2_dds::graph::{Endpoint, Graph, Kind, NodeInfo};
use rost2_dds::names;
use rost2_dds::qos::Qos;
use std::collections::HashMap;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::Duration;
use zenoh::handlers::FifoChannelHandler;
use zenoh::liveliness::LivelinessToken;
use zenoh::qos::CongestionControl;
use zenoh::query::{ConsolidationMode, QueryTarget, Reply};
use zenoh::sample::Sample;
use zenoh::{Config, Wait};

/// Default session config: like rmw_zenoh_cpp's
/// (`config/DEFAULT_RMW_ZENOH_SESSION_CONFIG.json5`) it connects to the
/// router at `tcp/localhost:7447` with multicast scouting off, but as a
/// *client* rather than a peer. rmw_zenoh nodes are peers that gossip-connect
/// to each other, and with zenoh 1.10 the router does not answer liveliness
/// queries on behalf of peer tokens: a short-lived peer session sees an empty
/// graph until its own gossip connections are up. In client mode the router
/// answers for the whole graph at once (measured: ~20 ms for `topic list`)
/// and routes data and queries, which is all a CLI needs.
const DEFAULT_CONFIG: &[(&str, &str)] = &[
    ("mode", r#""client""#),
    ("connect/endpoints", r#"["tcp/localhost:7447"]"#),
    ("scouting/multicast/enabled", "false"),
];

/// Environment variables honoured like rmw_zenoh_cpp (`zenoh_config.cpp`).
pub const ENV_SESSION_CONFIG_URI: &str = "ZENOH_SESSION_CONFIG_URI";
pub const ENV_CONFIG_OVERRIDE: &str = "ZENOH_CONFIG_OVERRIDE";
pub const ENV_ROUTER_CHECK_ATTEMPTS: &str = "ZENOH_ROUTER_CHECK_ATTEMPTS";

/// Hidden node that owns the liveliness tokens of this process's entities
/// (a leading underscore hides it from `node list`, like `_ros2cli_*`).
const OWN_NODE_PREFIX: &str = "_rost2_";
/// rmw_zenoh numbers nodes and entities per context; ours has one node.
const OWN_NODE_ID: u64 = 0;
/// Root namespace and the default (empty) enclave.
const ROOT_NAMESPACE: &str = "/";
const DEFAULT_ENCLAVE: &str = "/";

/// `ros2 service call` waits for the response indefinitely; a zenoh query
/// needs a finite timeout, so "indefinitely" is a day.
pub const INDEFINITE: Duration = Duration::from_secs(24 * 60 * 60);

/// `ROST2_DEBUG` set: trace protocol details on stderr (as in rost2-dds).
fn debug() -> bool {
    std::env::var_os("ROST2_DEBUG").is_some()
}

fn zerr(e: zenoh::Error) -> anyhow::Error {
    anyhow!("{e}")
}

fn session_config() -> Result<Config> {
    let mut c = match std::env::var(ENV_SESSION_CONFIG_URI) {
        Ok(uri) if !uri.trim().is_empty() => {
            let mut c = Config::from_file(uri.trim()).map_err(|e| anyhow!("Invalid configuration file {uri}: {e}"))?;
            // The file is an rmw_zenoh session config (normally a peer); keep
            // its endpoints but join as a client, for the reason given at
            // DEFAULT_CONFIG. ZENOH_CONFIG_OVERRIDE can still force a mode.
            if c.get_json("mode").map(|m| m.trim_matches('"') == "peer").unwrap_or(true) {
                c.insert_json5("mode", r#""client""#).map_err(|e| anyhow!("zenoh config mode: {e}"))?;
            }
            c
        }
        _ => {
            let mut c = Config::default();
            for (k, v) in DEFAULT_CONFIG {
                c.insert_json5(k, v).map_err(|e| anyhow!("zenoh config {k}: {e}"))?;
            }
            let ms = timing::ROUTER_CONNECT_TIMEOUT.as_millis();
            c.insert_json5("connect/timeout_ms", &format!("{{ router: -1, peer: {ms}, client: {ms} }}"))
                .map_err(|e| anyhow!("zenoh config connect/timeout_ms: {e}"))?;
            c
        }
    };
    // rmw_zenoh_cpp `_get_z_config`: `key=value` pairs split on `;`; pairs
    // without `=` are skipped and invalid ones ignored with a warning.
    if let Ok(ov) = std::env::var(ENV_CONFIG_OVERRIDE) {
        for entry in ov.split(';') {
            let Some((k, v)) = entry.split_once('=') else { continue };
            if c.insert_json5(k.trim(), v.trim()).is_err() {
                eprintln!("[WARN] [rmw_zenoh_cpp]: Ignore the invalid configuration key-value pair: ({k}, {v})");
            }
        }
    }
    Ok(c)
}

/// rmw_zenoh_cpp `zenoh_router_check_attempts`: unset/empty = 1 attempt,
/// N > 0 = N attempts one second apart, 0 = forever, < 0 = no check.
fn router_check_attempts() -> Option<u64> {
    match std::env::var(ENV_ROUTER_CHECK_ATTEMPTS).ok().filter(|v| !v.is_empty()) {
        None => Some(1),
        Some(v) => {
            // strtoll: optional sign and leading numerals; nothing parsable is 0.
            let t = v.trim_start();
            let end = t.char_indices().take_while(|(i, ch)| ch.is_ascii_digit() || (*i == 0 && (*ch == '-' || *ch == '+'))).count();
            match t[..end].parse::<i64>().unwrap_or(0) {
                n if n > 0 => Some(n as u64),
                n if n < 0 => None,
                _ => Some(u64::MAX),
            }
        }
    }
}

/// A session that talks to nobody: what an rmw_zenoh node has when no
/// router could be reached (it only sees its own entities).
fn isolated_config() -> Result<Config> {
    let mut c = Config::default();
    for (k, v) in [
        ("mode", r#""peer""#),
        ("connect/endpoints", "[]"),
        ("listen/endpoints", "[]"),
        ("scouting/multicast/enabled", "false"),
        ("scouting/gossip/enabled", "false"),
    ] {
        c.insert_json5(k, v).map_err(|e| anyhow!("zenoh config {k}: {e}"))?;
    }
    Ok(c)
}

/// Request/reply DDS type of a service from the service type carried in
/// tokens: `pkg::srv::dds_::Name_` → `pkg::srv::dds_::Name_Request_`.
fn service_part_type(srv_dds_type: &str, part: &str) -> String {
    format!("{}_{part}_", srv_dds_type.trim_end_matches('_'))
}

/// Build a rost2 graph from liveliness token keys, skipping `own_zid`.
/// Endpoints use the DDS-style mangled names (`rt/…`, `rq/…Request`) so
/// every graph query works unchanged.
pub fn graph_from_tokens<'a>(keys: impl IntoIterator<Item = &'a str>, own_zid: &str) -> Graph {
    let mut nodes: Vec<NodeInfo> = Vec::new();
    let mut node_index: HashMap<(String, u64), usize> = HashMap::new();
    let mut endpoints = Vec::new();
    let mut node_of = |t: &Token, nodes: &mut Vec<NodeInfo>| -> usize {
        *node_index.entry((t.zid.clone(), t.node_id)).or_insert_with(|| {
            nodes.push(NodeInfo {
                namespace: t.namespace.clone(),
                name: t.node_name.clone(),
                participant: gid_from_token(&t.zid),
                enclave: if t.enclave.is_empty() { "/".into() } else { t.enclave.clone() },
                readers: vec![],
                writers: vec![],
            });
            nodes.len() - 1
        })
    };
    for key in keys {
        let Some(t) = keyexpr::parse_token(key) else { continue };
        if t.zid == own_zid {
            continue;
        }
        let n = node_of(&t, &mut nodes);
        let Some(topic) = &t.topic else { continue };
        let (kind, dds_topic, dds_type) = match t.kind {
            EntityKind::Publisher => (Kind::Writer, names::topic_to_dds(&topic.name), topic.dds_type.clone()),
            EntityKind::Subscription => (Kind::Reader, names::topic_to_dds(&topic.name), topic.dds_type.clone()),
            // A server reads requests and a client writes them, as in DDS.
            EntityKind::ServiceServer => (Kind::Reader, names::service_request_dds(&topic.name), service_part_type(&topic.dds_type, "Request")),
            EntityKind::ServiceClient => (Kind::Writer, names::service_request_dds(&topic.name), service_part_type(&topic.dds_type, "Request")),
            EntityKind::Node => continue,
        };
        let gid = gid_from_token(key);
        match kind {
            Kind::Writer => nodes[n].writers.push(gid),
            Kind::Reader => nodes[n].readers.push(gid),
        }
        endpoints.push(Endpoint {
            gid,
            kind,
            dds_topic,
            dds_type,
            qos: zqos::decode(&topic.qos),
            type_hash: Some(topic.type_hash.clone()),
        });
    }
    Graph { endpoints, nodes }
}

/// A token of a remote service server or topic endpoint.
#[derive(Debug, Clone)]
pub struct RemoteEntity {
    pub kind: EntityKind,
    pub topic: Topic,
}

pub struct ZSession {
    session: zenoh::Session,
    pub domain: u16,
    zid: String,
    own_node: OnceLock<Result<(String, LivelinessToken), String>>,
    /// (namespace, name) of the ROS node this process announces, if any;
    /// otherwise entities belong to a hidden `_rost2_<pid>` node.
    node_name: Mutex<Option<(String, String)>>,
    next_entity: AtomicU64,
}

impl ZSession {
    pub fn open(domain: u16) -> Result<ZSession> {
        if debug() {
            // zenoh's own tracing, filtered by RUST_LOG.
            zenoh::try_init_log_from_env();
        }
        let session = Self::open_session()?;
        let zid = session.zid().to_string();
        Ok(ZSession { session, domain, zid, own_node: OnceLock::new(), node_name: Mutex::new(None), next_entity: AtomicU64::new(OWN_NODE_ID + 1) })
    }

    /// Connect to the router like rmw_zenoh_cpp's router check: retry
    /// once a second for `ZENOH_ROUTER_CHECK_ATTEMPTS`, then carry on
    /// without one (an isolated session that sees an empty graph).
    fn open_session() -> Result<zenoh::Session> {
        let config = session_config()?;
        let attempts = router_check_attempts();
        let mut tried: u64 = 0;
        loop {
            let attempt = std::time::Instant::now();
            match zenoh::open(config.clone()).wait() {
                Ok(s) => return Ok(s),
                Err(e) if debug() => eprintln!("[rost2] zenoh open: {e}"),
                Err(_) => {}
            }
            let Some(max) = attempts else { break };
            eprintln!("[WARN] [rmw_zenoh_cpp]: Unable to connect to a Zenoh router. Have you started a router with `ros2 run rmw_zenoh_cpp rmw_zenohd`?");
            tried += 1;
            if tried >= max {
                eprintln!(
                    "[WARN] [rmw_zenoh_cpp]: Unable to connect to a Zenoh router after {tried} attempt(s). Please ensure that a Zenoh router is running and can be reached. You may increase the number of attempts to check for a router by setting the ZENOH_ROUTER_CHECK_ATTEMPTS environment variable. Proceeding with initialization but other peers will not discover or receive data from peers in this session until a router is started."
                );
                break;
            }
            std::thread::sleep(timing::ROUTER_CHECK_PERIOD.saturating_sub(attempt.elapsed()));
        }
        zenoh::open(isolated_config()?).wait().map_err(zerr).context("failed to open a zenoh session")
    }

    /// All liveliness token keys of this domain (one liveliness query).
    pub fn token_keys(&self) -> Result<Vec<String>> {
        let replies = self
            .session
            .liveliness()
            .get(keyexpr::graph_keyexpr(self.domain))
            .timeout(timing::GRAPH_QUERY_TIMEOUT)
            .wait()
            .map_err(zerr)?;
        let mut keys = Vec::new();
        while let Ok(reply) = replies.recv() {
            match reply.result() {
                Ok(sample) => keys.push(sample.key_expr().as_str().to_string()),
                Err(e) if debug() => eprintln!("[rost2] liveliness reply error: {:?}", e.payload()),
                Err(_) => {}
            }
        }
        if debug() {
            eprintln!("[rost2] zid {} got {} liveliness tokens", self.zid, keys.len());
            for k in &keys {
                eprintln!("[rost2] token {k}");
            }
        }
        Ok(keys)
    }

    pub fn graph(&self) -> Result<Graph> {
        let keys = self.token_keys()?;
        Ok(graph_from_tokens(keys.iter().map(String::as_str), &self.zid))
    }

    /// Remote entities of `kind` on a ROS name (topic or service).
    pub fn remote_entities(&self, kind: EntityKind, ros_name: &str) -> Result<Vec<RemoteEntity>> {
        Ok(self
            .token_keys()?
            .iter()
            .filter_map(|k| keyexpr::parse_token(k))
            .filter(|t| t.zid != self.zid && t.kind == kind)
            .filter_map(|t| t.topic)
            .filter(|t| t.name == ros_name)
            .map(|topic| RemoteEntity { kind, topic })
            .collect())
    }

    /// Announce this process as the ROS node `namespace`/`name` (like an
    /// rclcpp node): its liveliness token is declared and every entity
    /// created afterwards belongs to it. Must be called before the first
    /// entity is created; returns false if the node was already declared.
    pub fn set_node(&self, namespace: &str, name: &str) -> bool {
        if self.own_node.get().is_some() {
            return false;
        }
        *self.node_name.lock().unwrap() = Some((namespace.to_string(), name.to_string()));
        self.own_node().is_ok()
    }

    /// (namespace, name) of the node owning our entities.
    fn own_node(&self) -> Result<(String, String)> {
        let r = self.own_node.get_or_init(|| {
            let (ns, name) = self.node_name.lock().unwrap().clone().unwrap_or_else(|| (ROOT_NAMESPACE.into(), format!("{OWN_NODE_PREFIX}{}", std::process::id())));
            let ids = NodeIds { zid: &self.zid, node_id: OWN_NODE_ID, enclave: DEFAULT_ENCLAVE, namespace: &ns, name: &name };
            let key = keyexpr::node_token(self.domain, &ids);
            match self.session.liveliness().declare_token(key).wait() {
                Ok(tok) => Ok((format!("{ns}\n{name}"), tok)),
                Err(e) => Err(e.to_string()),
            }
        });
        r.as_ref()
            .map(|(n, _)| {
                let (ns, name) = n.split_once('\n').unwrap_or((ROOT_NAMESPACE, n));
                (ns.to_string(), name.to_string())
            })
            .map_err(|e| anyhow!("failed to declare node token: {e}"))
    }

    /// Declare the liveliness token of one of our entities; returns its GID.
    fn declare_entity(&self, kind: EntityKind, topic: Topic) -> Result<(Gid, LivelinessToken)> {
        let (ns, name) = self.own_node()?;
        let ids = NodeIds { zid: &self.zid, node_id: OWN_NODE_ID, enclave: DEFAULT_ENCLAVE, namespace: &ns, name: &name };
        let eid = self.next_entity.fetch_add(1, Ordering::Relaxed);
        let key = keyexpr::entity_token(self.domain, &ids, eid, kind, &topic);
        let gid = gid_from_token(&key);
        let tok = self.session.liveliness().declare_token(key).wait().map_err(zerr)?;
        Ok((gid, tok))
    }

    /// Subscribe to a topic's raw CDR payloads. The hash chunk of the key is
    /// a wildcard so publishers built from slightly different definitions
    /// still match; `type_hash` only goes into our liveliness token (none is
    /// declared without it, since the hash is part of the token key).
    pub fn subscribe(&self, topic: &str, dds_type: &str, type_hash: Option<&str>, qos: &Qos) -> Result<RawSubscriber> {
        let key = keyexpr::data_keyexpr(self.domain, topic, dds_type, keyexpr::ANY_CHUNK);
        let q = zqos::resolve_system_defaults(qos);
        let sub = if q.durability == rost2_dds::qos::Dur::TransientLocal {
            // rmw_zenoh_cpp SubscriptionData: a TRANSIENT_LOCAL subscription is
            // an advanced subscriber that detects (late) publishers and
            // queries their caches for up to `depth` samples, and recovers
            // missed samples of RELIABLE publishers from their heartbeats.
            use zenoh_ext::{AdvancedSubscriberBuilderExt, HistoryConfig, RecoveryConfig};
            let mut b = self
                .session
                .declare_subscriber(key.as_str())
                .subscriber_detection()
                .query_timeout(INDEFINITE)
                .history(HistoryConfig::default().detect_late_publishers().max_samples(history_depth(&q)));
            if q.reliability == rost2_dds::qos::Rel::Reliable {
                b = b.recovery(RecoveryConfig::default().heartbeat());
            }
            SubInner::Advanced(b.wait().map_err(zerr)?)
        } else {
            SubInner::Plain(self.session.declare_subscriber(key.as_str()).wait().map_err(zerr)?)
        };
        // rmw_zenoh_cpp of Lyrical sends messages with `uint8[]` data on
        // `<key>/_buf_cpu` when it takes all subscribers for buffer-aware,
        // and it takes every subscriber for one (`on_subscriber_discovered`
        // does not look for the token's backends). So join like its own CPU
        // subscriptions: say so in the token and read both keys; a message is
        // only ever sent on one. TRANSIENT_LOCAL endpoints never use buffers.
        let buffers = if q.durability != rost2_dds::qos::Dur::TransientLocal
            && self.remote_entities(EntityKind::Publisher, topic)?.iter().any(|e| e.topic.buffers)
        {
            Some(self.session.declare_subscriber(format!("{key}/_buf_cpu")).wait().map_err(zerr)?)
        } else {
            None
        };
        let token = type_hash.and_then(|h| {
            self.declare_entity(
                EntityKind::Subscription,
                Topic { name: topic.into(), dds_type: dds_type.into(), type_hash: h.into(), qos: zqos::token_qos(qos), buffers: buffers.is_some() },
            )
            .ok()
            .map(|(_, t)| t)
        });
        Ok(RawSubscriber { sub, buffers, _token: token })
    }

    pub fn publisher(&self, topic: &str, dds_type: &str, type_hash: &str, qos: &Qos) -> Result<RawPublisher> {
        let key = keyexpr::data_keyexpr(self.domain, topic, dds_type, type_hash);
        // rmw_zenoh_cpp blocks only for RELIABLE + KEEP_ALL publishers.
        let cc = if qos.reliability == rost2_dds::qos::Rel::Reliable && qos.history == rost2_dds::qos::Hist::KeepAll {
            CongestionControl::Block
        } else {
            CongestionControl::Drop
        };
        let q = zqos::resolve_system_defaults(qos);
        let publisher = if q.durability == rost2_dds::qos::Dur::TransientLocal {
            // rmw_zenoh_cpp PublisherData: TRANSIENT_LOCAL publishers keep the
            // last `depth` samples in a cache late joiners query, announce
            // themselves for late-publisher detection and, when RELIABLE,
            // send sporadic heartbeats for sample-miss recovery.
            use zenoh_ext::{AdvancedPublisherBuilderExt, CacheConfig, MissDetectionConfig};
            let mut b = self
                .session
                .declare_publisher(key)
                .congestion_control(cc)
                .cache(CacheConfig::default().max_samples(history_depth(&q)))
                .publisher_detection();
            if q.reliability == rost2_dds::qos::Rel::Reliable {
                b = b.sample_miss_detection(MissDetectionConfig::default().sporadic_heartbeat(timing::SAMPLE_MISS_HEARTBEAT));
            }
            PubInner::Advanced(b.wait().map_err(zerr)?)
        } else {
            PubInner::Plain(self.session.declare_publisher(key).congestion_control(cc).wait().map_err(zerr)?)
        };
        let (gid, token) = self.declare_entity(
            EntityKind::Publisher,
            Topic { name: topic.into(), dds_type: dds_type.into(), type_hash: type_hash.into(), qos: zqos::token_qos(qos), buffers: false },
        )?;
        Ok(RawPublisher { publisher, gid, seq: Mutex::new(0), _token: token })
    }

    /// Client for a service whose server advertised `srv_dds_type`/`type_hash`.
    pub fn service_client(&self, service: &str, srv_dds_type: &str, type_hash: &str, qos: &Qos) -> Result<ServiceClient> {
        let (gid, token) = self.declare_entity(
            EntityKind::ServiceClient,
            Topic { name: service.into(), dds_type: srv_dds_type.into(), type_hash: type_hash.into(), qos: zqos::token_qos(qos), buffers: false },
        )?;
        Ok(ServiceClient {
            session: self.session.clone(),
            service: service.to_string(),
            key: keyexpr::data_keyexpr(self.domain, service, srv_dds_type, type_hash),
            gid,
            seq: 0,
            _token: token,
        })
    }
}

impl ZSession {
    /// Service server (rmw_zenoh_cpp ServiceData): a complete queryable on
    /// the service's data key plus an `SS` liveliness token.
    pub fn service_server(&self, service: &str, srv_dds_type: &str, type_hash: &str) -> Result<ServiceServer> {
        let qos = Qos::preset("services_default").unwrap_or_default();
        let key = keyexpr::data_keyexpr(self.domain, service, srv_dds_type, type_hash);
        let queryable = self.session.declare_queryable(key).complete(true).wait().map_err(zerr)?;
        let (_, token) = self.declare_entity(
            EntityKind::ServiceServer,
            Topic { name: service.into(), dds_type: srv_dds_type.into(), type_hash: type_hash.into(), qos: zqos::token_qos(&qos), buffers: false },
        )?;
        Ok(ServiceServer { service: service.to_string(), queryable, _token: token })
    }
}

pub struct ServiceServer {
    pub service: String,
    queryable: zenoh::query::Queryable<FifoChannelHandler<zenoh::query::Query>>,
    _token: LivelinessToken,
}

/// A request waiting for its reply.
pub struct PendingQuery {
    query: zenoh::query::Query,
    request: Option<Attachment>,
}

impl ServiceServer {
    /// Next request payload (CDR with encapsulation header), if any.
    pub fn try_take(&self) -> Option<(Vec<u8>, PendingQuery)> {
        let q = self.queryable.try_recv().ok()??;
        let payload = q.payload().map(|p| p.to_bytes().into_owned()).unwrap_or_default();
        let request = q.attachment().and_then(|a| Attachment::decode(&a.to_bytes()));
        Some((payload, PendingQuery { query: q, request }))
    }

    /// Reply with the request's sequence number and client GID in the
    /// attachment (rmw_zenoh_cpp `ServiceData::send_response`).
    pub fn reply(&self, to: PendingQuery, payload: Vec<u8>) -> Result<()> {
        let req = to.request.unwrap_or(Attachment { sequence_number: 0, source_timestamp: 0, source_gid: [0; crate::attachment::GID_LEN] });
        let att = Attachment { sequence_number: req.sequence_number, source_timestamp: now_nanos(), source_gid: req.source_gid };
        to.query.reply(to.query.key_expr().clone(), payload).attachment(att.encode()).wait().map_err(zerr)
    }
}

impl Drop for ZSession {
    fn drop(&mut self) {
        let _ = self.session.close().wait();
    }
}

/// One received sample.
pub struct ZSample {
    /// CDR payload including the encapsulation header.
    pub payload: Vec<u8>,
    /// Source timestamp (ns since the UNIX epoch) from the attachment.
    pub source_timestamp: Option<i64>,
    pub sequence_number: Option<i64>,
}

/// Samples cached/requested for a TRANSIENT_LOCAL entity: the QoS depth, as
/// rmw_zenoh_cpp passes it (zenoh-ext rejects 0, which only a KEEP_ALL
/// profile without a depth can have; that gets [`KEEP_ALL_HISTORY`]).
fn history_depth(q: &Qos) -> usize {
    if q.depth > 0 { q.depth as usize } else { KEEP_ALL_HISTORY }
}

const KEEP_ALL_HISTORY: usize = 1000;

enum SubInner {
    Plain(zenoh::pubsub::Subscriber<FifoChannelHandler<Sample>>),
    Advanced(zenoh_ext::AdvancedSubscriber<FifoChannelHandler<Sample>>),
}

pub struct RawSubscriber {
    sub: SubInner,
    buffers: Option<zenoh::pubsub::Subscriber<FifoChannelHandler<Sample>>>,
    _token: Option<LivelinessToken>,
}

impl RawSubscriber {
    pub fn try_next(&mut self) -> Option<ZSample> {
        let base = match &self.sub {
            SubInner::Plain(s) => s.try_recv(),
            SubInner::Advanced(s) => s.try_recv(),
        };
        let s = base.ok().flatten().or_else(|| self.buffers.as_ref()?.try_recv().ok().flatten())?;
        let att = s.attachment().and_then(|a| Attachment::decode(&a.to_bytes()));
        Some(ZSample {
            payload: s.payload().to_bytes().into_owned(),
            source_timestamp: att.map(|a| a.source_timestamp),
            sequence_number: att.map(|a| a.sequence_number),
        })
    }
}

enum PubInner {
    Plain(zenoh::pubsub::Publisher<'static>),
    Advanced(zenoh_ext::AdvancedPublisher<'static>),
}

pub struct RawPublisher {
    publisher: PubInner,
    gid: Gid,
    seq: Mutex<i64>,
    _token: LivelinessToken,
}

impl RawPublisher {
    /// Publish a CDR payload (with encapsulation header).
    pub fn put(&self, payload: Vec<u8>) -> Result<()> {
        let seq = {
            let mut s = self.seq.lock().unwrap();
            *s += 1;
            *s
        };
        let att = Attachment { sequence_number: seq, source_timestamp: now_nanos(), source_gid: self.gid };
        match &self.publisher {
            PubInner::Plain(p) => p.put(payload).attachment(att.encode()).wait().map_err(zerr),
            PubInner::Advanced(p) => p.put(payload).attachment(att.encode()).wait().map_err(zerr),
        }
    }

    /// Whether at least one subscriber's key expression matches ours (i.e.
    /// same topic, type and type hash).
    pub fn matching(&self) -> bool {
        match &self.publisher {
            PubInner::Plain(p) => p.matching_status().wait().map(|m| m.matching()).unwrap_or(false),
            PubInner::Advanced(p) => p.matching_status().wait().map(|m| m.matching()).unwrap_or(false),
        }
    }
}

pub struct ServiceClient {
    session: zenoh::Session,
    pub service: String,
    key: String,
    gid: Gid,
    seq: i64,
    _token: LivelinessToken,
}

impl ServiceClient {
    /// Send one request and wait for the first reply (payloads include the
    /// CDR encapsulation header).
    pub fn call(&mut self, request: &[u8], timeout: Duration) -> Result<Vec<u8>> {
        let pending = self.send(request, timeout)?;
        match pending.replies.recv() {
            Ok(reply) => pending.reply_payload(reply),
            Err(_) => bail!("timed out waiting for a response from '{}'", self.service),
        }
    }

    /// Send a request without waiting; poll the reply with
    /// [`PendingReply::try_reply`]. The query stays open for `timeout`.
    pub fn send(&mut self, request: &[u8], timeout: Duration) -> Result<PendingReply> {
        self.seq += 1;
        let att = Attachment { sequence_number: self.seq, source_timestamp: now_nanos(), source_gid: self.gid };
        let replies = self
            .session
            .get(&self.key)
            .payload(request.to_vec())
            .attachment(att.encode())
            .target(QueryTarget::AllComplete)
            .consolidation(ConsolidationMode::None)
            .timeout(timeout.min(INDEFINITE))
            .wait()
            .map_err(zerr)?;
        Ok(PendingReply { service: self.service.clone(), replies })
    }
}

/// An outstanding service request (an open zenoh query).
pub struct PendingReply {
    service: String,
    replies: FifoChannelHandler<Reply>,
}

impl PendingReply {
    /// Non-blocking: the reply payload once it has arrived, `Ok(None)` while
    /// waiting, an error if the server replied with an error or the query
    /// timed out without a reply.
    pub fn try_reply(&self) -> Result<Option<Vec<u8>>> {
        match self.replies.try_recv() {
            Ok(Some(reply)) => self.reply_payload(reply).map(Some),
            Ok(None) => Ok(None),
            Err(_) => bail!("timed out waiting for a response from '{}'", self.service),
        }
    }

    fn reply_payload(&self, reply: Reply) -> Result<Vec<u8>> {
        match reply.result() {
            Ok(sample) => Ok(sample.payload().to_bytes().into_owned()),
            Err(e) => bail!("service '{}' replied with an error: {}", self.service, String::from_utf8_lossy(&e.payload().to_bytes())),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn graph_mapping() {
        let h = "RIHS01_00";
        let keys = [
            "@ros2_lv/0/z1/0/0/NN/%/%/talker".to_string(),
            format!("@ros2_lv/0/z1/0/1/MP/%/%/talker/%chatter/std_msgs::msg::dds_::String_/{h}/::,7:,:,:,,"),
            format!("@ros2_lv/0/z1/0/2/SS/%/%/talker/%add_two_ints/example_interfaces::srv::dds_::AddTwoInts_/{h}/::,10:,:,:,,"),
            "@ros2_lv/0/me/0/0/NN/%/%/_rost2_1".to_string(),
        ];
        let g = graph_from_tokens(keys.iter().map(String::as_str), "me");
        assert_eq!(g.node_names(true), vec!["/talker"]);
        assert_eq!(g.topics(false).get("/chatter").unwrap().iter().next().unwrap(), "std_msgs/msg/String");
        assert_eq!(g.services(false).get("/add_two_ints").unwrap().iter().next().unwrap(), "example_interfaces/srv/AddTwoInts");
        let ni = g.node_interfaces("/talker").unwrap();
        assert!(ni.publishers.contains_key("/chatter") && ni.service_servers.contains_key("/add_two_ints"));
        assert_eq!(g.topic_endpoints("/chatter", Kind::Writer)[0].qos.depth, 7);
    }
}
