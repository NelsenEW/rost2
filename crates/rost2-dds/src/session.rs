//! A DDS participant plus ROS graph bookkeeping.

use crate::graph::{Endpoint, Gid, Graph, Kind, NodeInfo};
use crate::proto::{self, GID_LEN, GUID_PREFIX_LEN};
use crate::qos::Qos;
use crate::timing;
use crate::raw::{RawAdapter, RawMsg};
use anyhow::{Context, Result, anyhow};
use rost2_core::cdr;
use rost2_core::idl::{AmentIndex, Registry, Schema};
use rost2_core::value::{Array, Value};
use rustdds::no_key::{DataReader, DataWriter};
use rustdds::policy::{Durability, History, Reliability};
use rustdds::{DomainParticipant, Publisher, QosPolicyBuilder, Subscriber, TopicKind};
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub type RawReader = DataReader<RawMsg, RawAdapter>;
pub type RawWriter = DataWriter<RawMsg, RawAdapter>;

/// Drops samples already delivered: RustDDS can hand out the same sample
/// twice when it arrives over several locators (e.g. multicast and unicast)
/// on a best-effort reader.
#[derive(Default)]
pub struct Dedup(HashMap<Gid, i64>);

impl Dedup {
    /// Next sample from `reader` that has not been seen before.
    pub fn take(&mut self, reader: &mut RawReader) -> Option<rustdds::no_key::DataSample<RawMsg>> {
        loop {
            let sample = reader.take_next_sample().ok()??;
            let id = sample.sample_info().sample_identity();
            let seq: i64 = id.sequence_number.into();
            if std::env::var_os("ROST2_DEBUG").is_some() {
                eprintln!("[rost2] sample writer={:?} seq={seq} len={}", id.writer_guid, sample.value().0.len());
            }
            let last = self.0.entry(id.writer_guid.to_bytes()).or_insert(i64::MIN);
            if seq > *last {
                *last = seq;
                return Some(sample);
            }
        }
    }
}

/// Track which remote readers a writer is matched with (from status events).
#[derive(Default)]
pub struct Matches(pub std::collections::HashSet<Gid>);

impl Matches {
    pub fn update(&mut self, w: &RawWriter) -> usize {
        use rustdds::StatusEvented;
        while let Some(ev) = w.try_recv_status() {
            if let rustdds::DataWriterStatus::PublicationMatched { current, reader, .. } = ev {
                if current.count_change() > 0 {
                    self.0.insert(reader.to_bytes());
                } else if current.count_change() < 0 {
                    self.0.remove(&reader.to_bytes());
                }
            }
        }
        self.0.len()
    }
}

/// Track which remote writers a reader is matched with (from status events);
/// the DDS side of `rcl_subscription_get_publisher_count`.
#[derive(Default)]
pub struct ReaderMatches(pub std::collections::HashSet<Gid>);

impl ReaderMatches {
    pub fn update(&mut self, r: &RawReader) -> usize {
        use rustdds::StatusEvented;
        while let Some(ev) = r.try_recv_status() {
            if let rustdds::DataReaderStatus::SubscriptionMatched { current, writer, .. } = ev {
                if current.count_change() > 0 {
                    self.0.insert(writer.to_bytes());
                } else if current.count_change() < 0 {
                    self.0.remove(&writer.to_bytes());
                }
            }
        }
        self.0.len()
    }
}

pub const DISCOVERY_TOPIC: &str = "ros_discovery_info";
pub const DISCOVERY_TYPE: &str = "rmw_dds_common::msg::dds_::ParticipantEntitiesInfo_";

/// `ROS_DOMAIN_ID` (default 0).
pub fn domain_from_env() -> u16 {
    std::env::var("ROS_DOMAIN_ID").ok().and_then(|s| s.trim().parse().ok()).unwrap_or(0)
}

static DEPARTURES: Mutex<Vec<rustdds::Departure>> = Mutex::new(vec![]);

/// Announce that this process leaves the graph. Only right before it ends,
/// on paths that skip destructors: otherwise our endpoints stay in everyone's
/// graph until the participant lease expires, and reliable writers keep
/// history for them.
pub fn leave_graph() {
    if let Ok(all) = DEPARTURES.try_lock() {
        for d in all.iter() {
            d.leave(timing::LEAVE_MAX);
        }
    }
}

pub struct Session {
    pub dp: DomainParticipant,
    pub domain: u16,
    subscriber: Subscriber,
    publisher: Publisher,
    disc_reader: Mutex<RawReader>,
    pei_schema: Arc<Schema>,
    /// participant gid -> nodes announced by it
    nodes: Mutex<HashMap<Gid, Vec<NodeInfo>>>,
    started: Instant,
    /// DDS-Security is on (SROS2 enclave in use).
    pub secure: bool,
    /// Secure discovery progress: participants still authenticating, and
    /// authenticated ones (whose protected SEDP data follows).
    auth: Mutex<AuthTracker>,
    /// The ROS node this process announces on `ros_discovery_info`, if any.
    own_node: Mutex<Option<OwnNode>>,
}

/// Our announced node: its entities and the `ros_discovery_info` writer.
struct OwnNode {
    namespace: String,
    name: String,
    readers: Vec<Gid>,
    writers: Vec<Gid>,
    writer: RawWriter,
}

#[cfg(feature = "security")]
fn prefix_bytes(p: &rustdds::GuidPrefix) -> [u8; GUID_PREFIX_LEN] {
    let mut b = [0u8; GUID_PREFIX_LEN];
    b.copy_from_slice(&p.as_ref()[..GUID_PREFIX_LEN]);
    b
}

#[derive(Default)]
struct AuthTracker {
    authenticating: std::collections::HashSet<[u8; GUID_PREFIX_LEN]>,
    authenticated: std::collections::HashSet<[u8; GUID_PREFIX_LEN]>,
}

fn gid_from_array(v: Option<&Value>) -> Option<Gid> {
    // rmw_dds_common/msg/Gid: `char[16] data` (Jazzy+; older distros use 24
    // bytes whose first 16 are the GUID).
    let Some(Value::Struct(s)) = v else { return None };
    match s.get("data") {
        Some(Value::Array(Array::Char(b))) | Some(Value::Array(Array::U8(b))) if b.len() >= GID_LEN => {
            let mut g = [0u8; GID_LEN];
            g.copy_from_slice(&b[..GID_LEN]);
            Some(g)
        }
        _ => None,
    }
}

/// `typehash=RIHS01_...;` in an endpoint's USER_DATA. Service endpoints also
/// have `sertypehash=`, the hash of the service type, which wins. The data
/// starts with a binary length, so it is not UTF-8 as a whole.
fn hash_in_user_data(data: &[u8]) -> Option<String> {
    let s = String::from_utf8_lossy(data);
    let value = |key: &str| Some(s.split_once(key)?.1.split(';').next()?.to_string());
    value("sertypehash=").or_else(|| value("typehash="))
}

fn gid_list(v: Option<&Value>) -> Vec<Gid> {
    match v {
        Some(Value::Array(Array::Struct(items))) => items
            .iter()
            .filter_map(|s| gid_from_array(Some(&Value::Struct(s.clone()))))
            .collect(),
        _ => vec![],
    }
}

impl Session {
    pub fn new(domain: u16) -> Result<Session> {
        let secure = matches!(crate::security::decide()?, crate::security::Decision::Secure(_));
        let net = crate::discovery_env::net_plan(domain)?;
        if std::env::var_os("ROST2_DEBUG").is_some() {
            eprintln!("[rost2] network plan: {net:?}");
            for n in &net.notes {
                eprintln!("[rost2] not reproduced: {n}");
            }
        }
        if let Some(pm) = net.ports {
            rustdds::discovery::set_port_mapping(pm);
        }
        let mut builder = crate::security::participant_builder(domain)?
            .discovery_transport(net.transport)
            .same_host_loopback(net.same_host_loopback);
        if let Some(nets) = net.only_networks {
            builder = builder.with_only_networks(nets);
        }
        if let Some(min) = net.recv_buf_min {
            builder = builder.socket_receive_buffer_size(min.max(rustdds::DomainParticipantBuilder::DEFAULT_SOCKET_RECEIVE_BUFFER_SIZE));
        }
        let dp = builder.build().map_err(|e| anyhow!("failed to create DDS participant: {e:?}"))?;
        DEPARTURES.lock().unwrap_or_else(|e| e.into_inner()).push(dp.departure());
        let qos = QosPolicyBuilder::new().build();
        let subscriber = dp.create_subscriber(&qos).map_err(|e| anyhow!("{e:?}"))?;
        let publisher = dp.create_publisher(&qos).map_err(|e| anyhow!("{e:?}"))?;
        let disc_qos = QosPolicyBuilder::new()
            .reliability(Reliability::Reliable { max_blocking_time: rustdds::Duration::from_std(timing::RELIABLE_MAX_BLOCKING) })
            .durability(Durability::TransientLocal)
            // KEEP_ALL: on a keyless topic, depth 1 would let the historical
            // sample of one participant overwrite another's before we poll.
            .history(History::KeepAll)
            .build();
        let topic = dp
            .create_topic(DISCOVERY_TOPIC.into(), DISCOVERY_TYPE.into(), &disc_qos, TopicKind::NoKey)
            .map_err(|e| anyhow!("{e:?}"))?;
        let disc_reader = subscriber
            .create_datareader_no_key::<RawMsg, RawAdapter>(&topic, Some(disc_qos))
            .map_err(|e| anyhow!("{e:?}"))?;
        let reg = Registry::new(AmentIndex::with_prefixes(vec![]));
        let pei_schema = reg.resolve("rmw_dds_common/msg/ParticipantEntitiesInfo").context("embedded rmw_dds_common")?;
        Ok(Session {
            dp,
            domain,
            subscriber,
            publisher,
            disc_reader: Mutex::new(disc_reader),
            pei_schema,
            nodes: Mutex::new(HashMap::new()),
            started: Instant::now(),
            secure,
            auth: Mutex::new(AuthTracker::default()),
            own_node: Mutex::new(None),
        })
    }

    /// RTPS vendor of the participant owning `gid`: as announced in its SPDP
    /// data (needed with DDS-Security, whose GUID prefixes come from the
    /// identity certificate), else the first two bytes of the GUID prefix.
    pub fn vendor_of(&self, gid: &Gid) -> [u8; 2] {
        self.dp
            .discovered_participant_vendor(rustdds::GUID::from_bytes(*gid).prefix)
            .unwrap_or_else(|| proto::vendor(gid))
    }

    pub fn age(&self) -> Duration {
        self.started.elapsed()
    }

    fn own_prefix(&self) -> [u8; GUID_PREFIX_LEN] {
        use rustdds::RTPSEntity;
        proto::prefix(&self.dp.guid().to_bytes())
    }

    /// Drain pending `ros_discovery_info` updates.
    pub fn poll_discovery(&self) {
        let mut reader = self.disc_reader.lock().unwrap();
        let mut nodes = self.nodes.lock().unwrap();
        while let Ok(Some(sample)) = reader.take_next_sample() {
            let msg = match cdr::decode(&self.pei_schema, &sample.value().0) {
                Ok(m) => m,
                Err(e) => {
                    if std::env::var_os("ROST2_DEBUG").is_some() {
                        eprintln!("[rost2] ros_discovery_info decode error: {e} ({} bytes)", sample.value().0.len());
                    }
                    continue;
                }
            };
            if std::env::var_os("ROST2_DEBUG").is_some() {
                eprintln!("[rost2] ros_discovery_info: {}", rost2_core::format::to_yaml(&msg, &Default::default(), true).trim());
            }
            let Some(pgid) = gid_from_array(msg.get("gid")) else { continue };
            let mut list = Vec::new();
            if let Some(Value::Array(Array::Struct(ns))) = msg.get("node_entities_info_seq") {
                for n in ns {
                    list.push(NodeInfo {
                        namespace: n.get("node_namespace").and_then(|v| v.as_str()).unwrap_or("/").to_string(),
                        name: n.get("node_name").and_then(|v| v.as_str()).unwrap_or("").to_string(),
                        participant: pgid,
                        enclave: "/".into(),
                        readers: gid_list(n.get("reader_gid_seq")),
                        writers: gid_list(n.get("writer_gid_seq")),
                    });
                }
            }
            nodes.insert(pgid, list);
        }
        // Forget participants that left (their report can arrive before we discover them, so
        // only once there are more than can be explained by that).
        if nodes.len() > 256 {
            let known: std::collections::HashSet<[u8; GUID_PREFIX_LEN]> =
                self.dp.discovered_participants_user_data().iter().map(|(g, _)| proto::prefix(&g.to_bytes())).collect();
            nodes.retain(|g, _| known.contains(&proto::prefix(g)));
        }
    }

    /// Current graph snapshot (excluding this process's own entities).
    pub fn graph(&self) -> Graph {
        self.poll_discovery();
        let own = self.own_prefix();
        let user_hash = |ud: &[u8]| hash_in_user_data(ud);
        let mut endpoints = Vec::new();
        for w in self.dp.discovered_writers() {
            let gid = w.writer_proxy.remote_writer_guid.to_bytes();
            if proto::prefix(&gid) == own {
                continue;
            }
            let t = &w.publication_topic_data;
            endpoints.push(Endpoint {
                gid,
                kind: Kind::Writer,
                dds_topic: t.topic_name.clone(),
                dds_type: t.type_name.clone(),
                qos: Qos::from_dds(&t.qos(), Kind::Writer),
                type_hash: user_hash(&w.user_data),
            });
        }
        for r in self.dp.discovered_readers() {
            let gid = r.reader_proxy.remote_reader_guid.to_bytes();
            if proto::prefix(&gid) == own {
                continue;
            }
            let t = &r.subscription_topic_data;
            endpoints.push(Endpoint {
                gid,
                kind: Kind::Reader,
                dds_topic: t.topic_name().clone(),
                dds_type: t.type_name().clone(),
                qos: Qos::from_dds(&t.qos(), Kind::Reader),
                type_hash: user_hash(&r.user_data),
            });
        }
        let alive: std::collections::HashSet<[u8; GUID_PREFIX_LEN]> = endpoints.iter().map(|e| proto::prefix(&e.gid)).collect();
        let enclaves: HashMap<[u8; GUID_PREFIX_LEN], String> = self
            .dp
            .discovered_participants_user_data()
            .into_iter()
            .filter_map(|(g, ud)| Some((proto::prefix(&g.to_bytes()), crate::graph::enclave_from_user_data(&ud)?)))
            .collect();
        let nodes = self
            .nodes
            .lock()
            .unwrap()
            .iter()
            .filter(|(pgid, _)| {
                let p = proto::prefix(pgid);
                alive.contains(&p) && p != own
            })
            .flat_map(|(pgid, v)| {
                let enclave = enclaves.get(&proto::prefix(pgid)).cloned();
                v.iter().cloned().map(move |mut n| {
                    if let Some(e) = &enclave {
                        n.enclave = e.clone();
                    }
                    n
                })
            })
            .collect();
        Graph { endpoints, nodes }
    }

    /// Drain participant status events: with DDS-Security, track which
    /// remote participants are still being authenticated.
    #[cfg(feature = "security")]
    fn poll_auth(&self) {
        use rustdds::{AuthenticationStatus, DomainParticipantStatusEvent as Ev, StatusEvented};
        let listener = self.dp.status_listener();
        let mut auth = self.auth.lock().unwrap();
        while let Some(ev) = listener.try_recv_status() {
            match ev {
                Ev::Authentication { participant, status } => {
                    let p = prefix_bytes(&participant);
                    auth.authenticating.remove(&p);
                    match status {
                        AuthenticationStatus::Authenticating => {
                            auth.authenticating.insert(p);
                        }
                        AuthenticationStatus::Authenticated => {
                            auth.authenticated.insert(p);
                        }
                        _ => {}
                    }
                }
                Ev::ParticipantLost { id, .. } => {
                    let p = prefix_bytes(&id);
                    auth.authenticating.remove(&p);
                    auth.authenticated.remove(&p);
                }
                _ => {}
            }
        }
    }

    /// Secure participants whose endpoints cannot be complete yet: still
    /// authenticating, or authenticated without any (protected) SEDP data.
    fn pending_secure_participants(&self, g: &Graph) -> usize {
        if !self.secure {
            return 0;
        }
        #[cfg(feature = "security")]
        self.poll_auth();
        let auth = self.auth.lock().unwrap();
        // An authenticated ROS participant is complete once its (protected)
        // ros_discovery_info writer is known; its node report is then
        // awaited by `missing_ros_node_reports`.
        let with_endpoints: std::collections::HashSet<[u8; GUID_PREFIX_LEN]> = g
            .endpoints
            .iter()
            .filter(|e| e.kind == Kind::Writer && e.dds_topic == DISCOVERY_TOPIC)
            .map(|e| proto::prefix(&e.gid))
            .collect();
        // Every participant whose SPDP we have seen and whose handshake is
        // not finished (from the discovery DB, so a handshake that never
        // produced a status event is counted too), plus authenticated ones
        // whose protected SEDP data has not arrived.
        let authenticating = self.dp.participants_authenticating().max(auth.authenticating.len());
        authenticating + auth.authenticated.iter().filter(|p| !with_endpoints.contains(*p)).count()
    }

    /// Participants that have a `ros_discovery_info` writer but whose node
    /// list has not arrived yet (plus, with security, participants still in
    /// secure discovery).
    pub fn missing_node_reports(&self, g: &Graph) -> usize {
        self.missing_ros_node_reports(g) + self.pending_secure_participants(g)
    }

    fn missing_ros_node_reports(&self, g: &Graph) -> usize {
        let nodes = self.nodes.lock().unwrap();
        let reported: std::collections::HashSet<[u8; GUID_PREFIX_LEN]> = nodes.keys().map(proto::prefix).collect();
        let mut pending: std::collections::HashSet<[u8; GUID_PREFIX_LEN]> = std::collections::HashSet::new();
        for e in &g.endpoints {
            if e.kind == Kind::Writer && e.dds_topic == DISCOVERY_TOPIC && !reported.contains(&proto::prefix(&e.gid)) {
                pending.insert(proto::prefix(&e.gid));
            }
        }
        pending.len()
    }

    /// Spin until the discovered graph stops changing and every ROS
    /// participant has reported its nodes (or `max` elapses).
    /// Settle with the default windows from [`timing`], capped at `max`.
    pub fn settle_default(&self, max: Duration) -> Graph {
        self.settle(timing::SETTLE_MIN.min(max), timing::SETTLE_QUIET, self.settle_cap(max))
    }

    /// With DDS-Security the PKI-DH handshakes (several round trips each,
    /// resent once a second when lost) can outlast the plain settle cap;
    /// settling still ends as soon as nothing is pending.
    pub fn settle_cap(&self, max: Duration) -> Duration {
        if self.secure && max == timing::SETTLE_MAX_DEFAULT { timing::SECURE_SETTLE_MAX } else { max }
    }

    pub fn settle(&self, min: Duration, quiet: Duration, max: Duration) -> Graph {
        let start = Instant::now();
        let mut last_sig = (usize::MAX, usize::MAX);
        let mut last_change = Instant::now();
        loop {
            let g = self.graph();
            let sig = (g.endpoints.len(), g.nodes.len());
            if sig != last_sig {
                last_sig = sig;
                last_change = Instant::now();
            }
            let el = start.elapsed();
            // An empty graph only counts as settled after EMPTY_GRAPH_FLOOR:
            // before that, peers may simply not have answered SPDP yet.
            let seen_any = !g.endpoints.is_empty() || el >= timing::EMPTY_GRAPH_FLOOR;
            if el >= max || (el >= min && seen_any && last_change.elapsed() >= quiet && self.missing_node_reports(&g) == 0) {
                return g;
            }
            std::thread::sleep(timing::SETTLE_POLL);
        }
    }

    /// Before the first sample: wait (at most `timeout` in total) until the
    /// remote readers `matched` (see [`Matches`]) can receive from `writer`.
    /// Reliable readers must have sent an ACKNACK (Cyclone DDS drops DATA from
    /// writers it has not matched, and a VOLATILE Cyclone reader starts after
    /// the first HEARTBEAT it sees); every reader's participant must have
    /// acknowledged our SEDP announcement of `writer` (the only proof
    /// available for BEST_EFFORT readers). Returns whether both held.
    pub fn confirm_readers(&self, writer: &RawWriter, matched: &Matches, timeout: Duration) -> bool {
        let start = Instant::now();
        let acked = writer.wait_for_readers_confirmed(timeout);
        let remotes: Vec<rustdds::GUID> = matched.0.iter().map(|g| rustdds::GUID::from_bytes(*g)).collect();
        let known = remotes.is_empty() || self.dp.wait_for_participants_to_know_local(true, &remotes, timeout.saturating_sub(start.elapsed()));
        let keyed = self.confirm_readers_keyed(writer, &remotes, timeout.saturating_sub(start.elapsed()));
        if std::env::var_os("ROST2_DEBUG").is_some() {
            eprintln!("[rost2] readers acked={acked} known={known} keyed={keyed} ({} matched) after {:?}", remotes.len(), start.elapsed());
        }
        acked && known && keyed
    }

    /// With DDS-Security: wait until every remote reader in `remotes` has
    /// acknowledged the key-exchange message carrying `writer`'s crypto
    /// tokens. A reader that gets a sample before it has our keys drops it
    /// although the RTPS level acknowledges it. Always `true` unsecured.
    pub fn confirm_readers_keyed(&self, writer: &RawWriter, remotes: &[rustdds::GUID], timeout: Duration) -> bool {
        use rustdds::RTPSEntity;
        if !self.secure || remotes.is_empty() {
            return true;
        }
        let keyed = self.dp.wait_for_remote_endpoints_keyed(writer.guid(), remotes, timeout);
        // The remote acknowledges the key-exchange sample on reception and
        // applies the tokens right after; give that a moment.
        std::thread::sleep(timing::SECURE_KEYS_APPLY_GRACE);
        keyed
    }

    /// Whether any of the `matched` remote readers is BEST_EFFORT.
    pub fn has_best_effort_reader(&self, matched: &Matches) -> bool {
        self.dp.discovered_readers().iter().any(|r| {
            matched.0.contains(&r.reader_proxy.remote_reader_guid.to_bytes())
                && !r.subscription_topic_data.qos().is_reliable()
        })
    }

    /// Wait (at most `timeout`) until the participants of `remotes` have
    /// acknowledged our SEDP announcement of our readers, so their writers
    /// send to them (e.g. a service server's reply writer).
    pub fn confirm_local_readers_known(&self, remotes: &[Gid], timeout: Duration) -> bool {
        let remotes: Vec<rustdds::GUID> = remotes.iter().map(|g| rustdds::GUID::from_bytes(*g)).collect();
        self.dp.wait_for_participants_to_know_local(false, &remotes, timeout)
    }

    pub fn raw_reader(&self, dds_topic: &str, dds_type: &str, qos: &Qos) -> Result<RawReader> {
        let r = self.auxiliary_reader(dds_topic, dds_type, qos)?;
        {
            use rustdds::RTPSEntity;
            self.register_entity(r.guid().to_bytes(), false);
        }
        Ok(r)
    }

    /// A reader that is not listed among the node's subscriptions.
    pub fn auxiliary_reader(&self, dds_topic: &str, dds_type: &str, qos: &Qos) -> Result<RawReader> {
        let q = qos.to_dds();
        let topic = self
            .dp
            .create_topic(dds_topic.into(), dds_type.into(), &q, TopicKind::NoKey)
            .map_err(|e| anyhow!("create topic {dds_topic}: {e:?}"))?;
        let r = self
            .subscriber
            .create_datareader_no_key::<RawMsg, RawAdapter>(&topic, Some(q))
            .map_err(|e| anyhow!("create reader {dds_topic}: {e:?}"))?;
        Ok(r)
    }

    pub fn raw_writer(&self, dds_topic: &str, dds_type: &str, qos: &Qos) -> Result<RawWriter> {
        let q = qos.to_dds();
        let topic = self
            .dp
            .create_topic(dds_topic.into(), dds_type.into(), &q, TopicKind::NoKey)
            .map_err(|e| anyhow!("create topic {dds_topic}: {e:?}"))?;
        let w = self
            .publisher
            .create_datawriter_no_key::<RawMsg, RawAdapter>(&topic, Some(q))
            .map_err(|e| anyhow!("create writer {dds_topic}: {e:?}"))?;
        {
            use rustdds::RTPSEntity;
            self.register_entity(w.guid().to_bytes(), true);
        }
        Ok(w)
    }

    /// Announce this process as the ROS node `namespace`/`name`, the way
    /// rmw_dds_common does (a `ParticipantEntitiesInfo` sample on
    /// `ros_discovery_info`). Readers and writers created afterwards are
    /// listed as the node's entities, so `ros2 node list/info` show them.
    pub fn announce_node(&self, namespace: &str, name: &str) -> Result<()> {
        let qos = Qos { durability: crate::qos::Dur::TransientLocal, depth: 1, ..Qos::default() };
        let q = qos.to_dds();
        let topic = self
            .dp
            .create_topic(DISCOVERY_TOPIC.into(), DISCOVERY_TYPE.into(), &q, TopicKind::NoKey)
            .map_err(|e| anyhow!("create topic {DISCOVERY_TOPIC}: {e:?}"))?;
        let writer = self.publisher.create_datawriter_no_key::<RawMsg, RawAdapter>(&topic, Some(q)).map_err(|e| anyhow!("{e:?}"))?;
        let mut own = self.own_node.lock().unwrap();
        *own = Some(OwnNode { namespace: namespace.into(), name: name.into(), readers: vec![], writers: vec![], writer });
        self.publish_own(own.as_ref().unwrap());
        Ok(())
    }

    /// Withdraw the node announced by [`Self::announce_node`] (an empty node
    /// list, as rmw publishes when a node is destroyed) and give readers a
    /// moment to receive it, so it disappears from `node list` right away.
    pub fn retract_node(&self) {
        let mut own = self.own_node.lock().unwrap();
        let Some(n) = own.take() else { return };
        use rustdds::RTPSEntity;
        let mut b = vec![0u8, 1, 0, 0];
        b.extend_from_slice(&self.dp.guid().to_bytes()[..GID_LEN]);
        b.extend_from_slice(&0u32.to_le_bytes());
        let _ = n.writer.write(RawMsg(b), None);
        let _ = n.writer.wait_for_acknowledgments(timing::RETRACT_ACK_WAIT);
    }

    fn register_entity(&self, gid: Gid, is_writer: bool) {
        let mut own = self.own_node.lock().unwrap();
        let Some(n) = own.as_mut() else { return };
        if is_writer {
            n.writers.push(gid);
        } else {
            n.readers.push(gid);
        }
        self.publish_own(n);
    }

    /// Serialize and publish our `ParticipantEntitiesInfo` (CDR LE).
    fn publish_own(&self, n: &OwnNode) {
        use rustdds::RTPSEntity;
        fn string(b: &mut Vec<u8>, s: &str) {
            while (b.len() - 4) % 4 != 0 {
                b.push(0);
            }
            b.extend_from_slice(&(s.len() as u32 + 1).to_le_bytes());
            b.extend_from_slice(s.as_bytes());
            b.push(0);
        }
        fn gids(b: &mut Vec<u8>, g: &[Gid]) {
            while (b.len() - 4) % 4 != 0 {
                b.push(0);
            }
            b.extend_from_slice(&(g.len() as u32).to_le_bytes());
            for x in g {
                b.extend_from_slice(x);
            }
        }
        let mut b = vec![0u8, 1, 0, 0];
        b.extend_from_slice(&self.dp.guid().to_bytes()[..GID_LEN]);
        b.extend_from_slice(&1u32.to_le_bytes());
        string(&mut b, &n.namespace);
        string(&mut b, &n.name);
        gids(&mut b, &n.readers);
        gids(&mut b, &n.writers);
        while (b.len() - 4) % 4 != 0 {
            b.push(0);
        }
        let _ = n.writer.write(RawMsg(b), None);
    }
}

#[cfg(test)]
mod hash_tests {
    use super::hash_in_user_data;

    #[test]
    fn service_hash_after_a_long_length() {
        assert_eq!(hash_in_user_data(b"Q\0\0\0typehash=RIHS01_ab;\0"), Some("RIHS01_ab".into()));
        // 0xa2 (length 162) is not valid UTF-8
        assert_eq!(hash_in_user_data(b"\xa2\0\0\0typehash=RIHS01_ab;sertypehash=RIHS01_cd;\0"), Some("RIHS01_cd".into()));
        assert_eq!(hash_in_user_data(b"enclave=/;"), None);
    }
}
