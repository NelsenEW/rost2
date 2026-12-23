//! Middleware backends behind the verbs: DDS (RustDDS) or rmw_zenoh
//! (feature `zenoh`), selected from `RMW_IMPLEMENTATION` like rmw itself.
//!
//! Verbs only see raw CDR payloads (with the encapsulation header), so the
//! codec and every output format are shared by both backends.

use crate::ctx::Ctx;
use anyhow::{Result, anyhow, bail};
use rost2_dds::qos::Qos;
use rost2_dds::service::{Mapping, Pending as DdsPending, ServiceClient};
use rost2_dds::session::{Dedup, Matches, RawReader, RawWriter, ReaderMatches};
use rost2_dds::{names, timing};
use std::time::Duration;

/// `RMW_IMPLEMENTATION` value that selects the Zenoh backend.
pub const RMW_ZENOH: &str = "rmw_zenoh_cpp";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Rmw {
    Dds,
    #[cfg(feature = "zenoh")]
    Zenoh,
}

impl Rmw {
    pub fn from_env() -> Rmw {
        match std::env::var("RMW_IMPLEMENTATION") {
            #[cfg(feature = "zenoh")]
            Ok(v) if v.trim() == RMW_ZENOH => Rmw::Zenoh,
            #[cfg(not(feature = "zenoh"))]
            Ok(v) if v.trim() == RMW_ZENOH => {
                eprintln!("rost2: built without the `zenoh` feature; using DDS despite RMW_IMPLEMENTATION={RMW_ZENOH}");
                Rmw::Dds
            }
            _ => Rmw::Dds,
        }
    }
}

/// One received message.
pub struct Sample {
    /// Serialized message including the 4-byte encapsulation header.
    pub data: Vec<u8>,
    /// Source timestamp in nanoseconds since the UNIX epoch, if known.
    pub source_timestamp: Option<i128>,
}

pub enum Subscription {
    Dds { reader: Box<RawReader>, dedup: Dedup, matches: ReaderMatches, buffers: Option<Box<(RawReader, Dedup)>> },
    #[cfg(feature = "zenoh")]
    Zenoh { sub: rost2_zenoh::session::RawSubscriber, topic: String },
}

impl Subscription {
    /// Number of publishers this subscription is matched with, like
    /// `rcl_subscription_get_publisher_count` (on Zenoh: publisher tokens on
    /// the topic, as rmw_zenoh counts them from its graph cache).
    #[cfg_attr(not(feature = "zenoh"), allow(unused_variables))]
    pub fn publisher_count(&mut self, ctx: &Ctx) -> usize {
        match self {
            Subscription::Dds { reader, matches, .. } => matches.update(reader),
            #[cfg(feature = "zenoh")]
            Subscription::Zenoh { topic, .. } => {
                use rost2_zenoh::keyexpr::EntityKind;
                ctx.zenoh().and_then(|z| z.remote_entities(EntityKind::Publisher, topic)).map(|v| v.len()).unwrap_or(0)
            }
        }
    }

    /// Next pending message, without blocking.
    pub fn try_next(&mut self) -> Option<Sample> {
        match self {
            Subscription::Dds { reader, dedup, buffers, .. } => {
                let s = dedup.take(reader).or_else(|| buffers.as_mut().and_then(|b| b.1.take(&mut b.0)))?;
                let source_timestamp = s.sample_info().source_timestamp().map(crate::cmd::topic::rtps_time_to_nanos);
                Some(Sample { data: s.into_value().0, source_timestamp })
            }
            #[cfg(feature = "zenoh")]
            Subscription::Zenoh { sub, .. } => {
                let s = sub.try_next()?;
                Some(Sample { data: s.payload, source_timestamp: s.source_timestamp.map(i128::from) })
            }
        }
    }
}

pub enum Publication {
    Dds { writer: Box<RawWriter>, matches: Matches },
    #[cfg(feature = "zenoh")]
    Zenoh { publisher: rost2_zenoh::session::RawPublisher, topic: String, matched: zenoh_match::Cache },
}

impl Publication {
    pub fn publish(&self, payload: Vec<u8>) -> Result<()> {
        match self {
            Publication::Dds { writer, .. } => {
                writer.write(rost2_dds::raw::RawMsg(payload), None).map_err(|e| anyhow!("publish failed: {e:?}"))
            }
            #[cfg(feature = "zenoh")]
            Publication::Zenoh { publisher, .. } => publisher.put(payload),
        }
    }

    /// Number of matched subscriptions (`ctx` is needed by the Zenoh backend).
    #[cfg_attr(not(feature = "zenoh"), allow(unused_variables))]
    pub fn matched(&mut self, ctx: &Ctx) -> usize {
        match self {
            Publication::Dds { writer, matches } => {
                matches.update(writer);
                // With DDS-Security a subscriber only accepts our samples once
                // it has our key material; count it as matched when it has
                // answered with its own tokens (Fast DDS's secure match).
                match ctx.session() {
                    Ok(s) if s.secure => {
                        use rustdds::RTPSEntity;
                        let me = writer.guid();
                        matches.0.iter().filter(|g| s.dp.remote_endpoint_keyed(me, rustdds::GUID::from_bytes(**g))).count()
                    }
                    _ => matches.0.len(),
                }
            }
            #[cfg(feature = "zenoh")]
            Publication::Zenoh { publisher, topic, matched } => matched.get(ctx, publisher, topic),
        }
    }

    /// Wait (bounded) until every matched reader can receive our samples,
    /// so the first one is not dropped as coming from an unknown writer (see
    /// `Session::confirm_readers`).
    #[cfg_attr(not(feature = "zenoh"), allow(unused_variables))]
    pub fn confirm_readers(&mut self, ctx: &Ctx) {
        match self {
            Publication::Dds { writer, matches } => {
                matches.update(writer);
                if let Ok(session) = ctx.session() {
                    session.confirm_readers(writer, matches, timing::READER_CONFIRM_WAIT);
                }
            }
            #[cfg(feature = "zenoh")]
            Publication::Zenoh { .. } => {}
        }
    }

    /// Give readers a chance to receive everything before exiting.
    pub fn finish(&mut self, ctx: &Ctx) {
        finish_all(ctx, std::iter::once(self));
    }

    /// Wait until the samples are out and reliable readers have them; return
    /// how long to stay alive afterwards for readers that cannot acknowledge.
    #[cfg_attr(not(feature = "zenoh"), allow(unused_variables))]
    fn flush(&mut self, ctx: &Ctx) -> Duration {
        match self {
            Publication::Dds { writer, matches } => {
                matches.update(writer);
                let start = std::time::Instant::now();
                // BEST_EFFORT readers get no repair: put the last samples on
                // the wire before the process (and its event loop) exits.
                writer.wait_for_transmitted(timing::PUB_ACK_WAIT);
                let acked = writer.wait_for_acknowledgments(timing::PUB_ACK_WAIT.saturating_sub(start.elapsed()));
                if std::env::var_os("ROST2_DEBUG").is_some() {
                    eprintln!("[rost2] acknowledged={acked:?} after {:?}", start.elapsed());
                }
                if ctx.session().is_ok_and(|s| s.has_best_effort_reader(matches)) { timing::BEST_EFFORT_LINGER } else { Duration::ZERO }
            }
            #[cfg(feature = "zenoh")]
            Publication::Zenoh { .. } => rost2_zenoh::timing::PUBLISH_FLUSH_GRACE,
        }
    }
}

/// [`Publication::finish`] for several publications, lingering once.
pub fn finish_all<'a>(ctx: &Ctx, pubs: impl Iterator<Item = &'a mut Publication>) {
    let linger = pubs.map(|p| p.flush(ctx)).max().unwrap_or_default();
    std::thread::sleep(linger);
}

#[cfg(feature = "zenoh")]
mod zenoh_match {
    use super::*;
    use rost2_zenoh::keyexpr::EntityKind;
    use std::time::Instant;

    /// Matched-subscription count for a Zenoh publisher: zenoh's own
    /// matching status (the subscriber's key, i.e. type hash, matches ours)
    /// times the number of subscription tokens, refreshed at most every
    /// `MATCH_GRAPH_REFRESH`.
    #[derive(Default)]
    pub struct Cache {
        last: Option<(Instant, usize)>,
    }

    impl Cache {
        pub fn get(&mut self, ctx: &Ctx, p: &rost2_zenoh::session::RawPublisher, topic: &str) -> usize {
            if !p.matching() {
                return 0;
            }
            if let Some((t, n)) = self.last
                && t.elapsed() < rost2_zenoh::timing::MATCH_GRAPH_REFRESH
            {
                return n;
            }
            let n = ctx
                .zenoh()
                .and_then(|z| z.remote_entities(EntityKind::Subscription, topic))
                .map(|v| v.len())
                .unwrap_or(0)
                .max(1);
            self.last = Some((Instant::now(), n));
            n
        }
    }
}

pub enum Client {
    Dds { client: Box<ServiceClient>, mapping: Option<Mapping> },
    #[cfg(feature = "zenoh")]
    Zenoh { service: String, srv_type: String, qos: Qos, client: Option<rost2_zenoh::session::ServiceClient> },
}

impl Client {
    /// Wait until a server is available (`None` = forever).
    pub fn wait_for_service(&mut self, ctx: &Ctx, timeout: Option<Duration>) -> Result<bool> {
        match self {
            Client::Dds { client, mapping } => {
                *mapping = client.wait_for_service(ctx.session()?, timeout);
                Ok(mapping.is_some())
            }
            #[cfg(feature = "zenoh")]
            Client::Zenoh { service, srv_type, qos, client } => {
                use rost2_zenoh::keyexpr::EntityKind;
                let z = ctx.zenoh()?;
                let want = rost2_core::idl::ros_to_dds_type(srv_type).ok_or_else(|| anyhow!("invalid service type '{srv_type}'"))?;
                let start = std::time::Instant::now();
                loop {
                    let servers = z.remote_entities(EntityKind::ServiceServer, service)?;
                    if let Some(s) = servers.iter().find(|s| s.topic.dds_type == want) {
                        *client = Some(z.service_client(service, &want, &s.topic.type_hash, qos)?);
                        return Ok(true);
                    }
                    if timeout.is_some_and(|t| start.elapsed() >= t) {
                        return Ok(false);
                    }
                    std::thread::sleep(timing::SERVICE_DISCOVERY_POLL);
                }
            }
        }
    }

    /// Wait (bounded) until the requests sent so far have arrived. (Zenoh
    /// queries are handed to the router when they are made.)
    pub fn flush(&self) {
        match self {
            Client::Dds { client, .. } => client.flush(),
            #[cfg(feature = "zenoh")]
            Client::Zenoh { .. } => {}
        }
    }

    /// Send one request (CDR with encapsulation header) and wait for the reply.
    pub fn call(&mut self, request: &[u8], timeout: Duration) -> Result<Vec<u8>> {
        match self {
            Client::Dds { client, mapping } => {
                let Some(m) = *mapping else { bail!("service '{}' is not available", client.service) };
                client.call(m, request, timeout)
            }
            #[cfg(feature = "zenoh")]
            Client::Zenoh { service, client, .. } => match client {
                Some(c) => c.call(request, timeout),
                None => bail!("service '{service}' is not available"),
            },
        }
    }

    /// Send one request without waiting; poll the reply with [`Self::try_reply`].
    pub fn send(&mut self, request: &[u8]) -> Result<PendingCall> {
        match self {
            Client::Dds { client, mapping } => {
                let Some(m) = *mapping else { bail!("service '{}' is not available", client.service) };
                Ok(PendingCall::Dds(client.send(m, request)?))
            }
            #[cfg(feature = "zenoh")]
            Client::Zenoh { service, client, .. } => match client {
                Some(c) => Ok(PendingCall::Zenoh(c.send(request, rost2_zenoh::session::INDEFINITE)?)),
                None => bail!("service '{service}' is not available"),
            },
        }
    }

    /// Non-blocking check for the reply to `pending` (`Ok(None)` = not yet).
    pub fn try_reply(&mut self, pending: &PendingCall) -> Result<Option<Vec<u8>>> {
        match (self, pending) {
            (Client::Dds { client, .. }, PendingCall::Dds(p)) => Ok(client.try_reply(p)),
            #[cfg(feature = "zenoh")]
            (Client::Zenoh { .. }, PendingCall::Zenoh(p)) => p.try_reply(),
            #[cfg(feature = "zenoh")]
            _ => bail!("reply polled on a client of another middleware"),
        }
    }

    /// `spin_until_future_complete(future, timeout_sec)`: send one request and
    /// wait for its reply; `None` when `timeout` seconds passed first. No (or
    /// a negative) timeout waits indefinitely.
    pub fn call_within(&mut self, request: &[u8], timeout: Option<f64>) -> Result<Option<Vec<u8>>> {
        let Some(t) = timeout.filter(|t| *t >= 0.0) else {
            return self.call(request, Duration::MAX).map(Some);
        };
        let start = std::time::Instant::now();
        let pending = self.send(request)?;
        loop {
            if let Some(b) = self.try_reply(&pending)? {
                return Ok(Some(b));
            }
            if start.elapsed().as_secs_f64() >= t {
                return Ok(None);
            }
            std::thread::sleep(timing::SERVICE_REPLY_POLL);
        }
    }

    /// When this client's own discovery timed out, reuse what `other` (a
    /// client of a sibling service on the same server) found: on DDS the
    /// request/reply mapping is a property of the server's rmw.
    pub fn adopt_mapping_from(&mut self, other: &Client) {
        if let Client::Dds { mapping, .. } = self
            && mapping.is_none()
            && let Client::Dds { mapping: theirs, .. } = other
        {
            *mapping = *theirs;
        }
    }
}

/// An outstanding request of a [`Client`].
pub enum PendingCall {
    Dds(DdsPending),
    #[cfg(feature = "zenoh")]
    Zenoh(rost2_zenoh::session::PendingReply),
}

impl Ctx {
    /// Subscribe to `topic` (absolute ROS name) carrying `ros_type`.
    /// rmw_fastrtps_cpp of Lyrical sends messages with `uint8[]` data either
    /// on the topic or, when it believes that all subscribers know it, on
    /// `<topic>/_buf_cpu`. It keeps counting such subscribers after they left
    /// (rmw_fastrtps lyrical, `rmw_publish`), and then nothing arrives on the
    /// topic itself. Its own subscriptions read both; so do we. A message is
    /// only ever sent on one of them.
    fn buffer_reader(&self, topic: &str, ros_type: &str, dds_type: &str, qos: &Qos) -> Result<Option<Box<(RawReader, Dedup)>>> {
        use rost2_dds::qos::Dur;
        if qos.durability == Dur::TransientLocal || crate::cmd::doctor::rmw_identifier() != "rmw_fastrtps_cpp" {
            return Ok(None);
        }
        // Without a definition (raw recording) assume that it may apply.
        if self.registry().resolve(ros_type).is_ok_and(|s| !s.has_byte_sequence()) {
            return Ok(None);
        }
        let name = format!("{}/_buf_cpu", names::topic_to_dds(topic));
        Ok(Some(Box::new((self.session()?.auxiliary_reader(&name, dds_type, qos)?, Dedup::default()))))
    }

    pub fn subscribe(&self, topic: &str, ros_type: &str, qos: &Qos) -> Result<Subscription> {
        let dds_type = rost2_core::idl::ros_to_dds_type(ros_type).ok_or_else(|| anyhow!("The passed message type is invalid"))?;
        match self.rmw {
            Rmw::Dds => Ok(Subscription::Dds {
                reader: Box::new(self.session()?.raw_reader(&names::topic_to_dds(topic), &dds_type, qos)?),
                dedup: Dedup::default(),
                matches: ReaderMatches::default(),
                buffers: self.buffer_reader(topic, ros_type, &dds_type, qos)?,
            }),
            #[cfg(feature = "zenoh")]
            Rmw::Zenoh => {
                use rost2_zenoh::keyexpr::EntityKind;
                let hash = self.zenoh_type_hash(EntityKind::Publisher, topic, ros_type, &dds_type);
                Ok(Subscription::Zenoh { sub: self.zenoh()?.subscribe(topic, &dds_type, hash.as_deref(), qos)?, topic: topic.to_string() })
            }
        }
    }

    pub fn publisher(&self, topic: &str, ros_type: &str, qos: &Qos) -> Result<Publication> {
        self.publisher_with_hash(topic, ros_type, qos, None)
    }

    /// Like [`Self::publisher`], with a RIHS01 type hash known from elsewhere
    /// (a bag's metadata) that Zenoh uses when no subscriber advertises one,
    /// so raw CDR can be replayed without the interface definition.
    #[cfg_attr(not(feature = "zenoh"), allow(unused_variables))]
    pub fn publisher_with_hash(&self, topic: &str, ros_type: &str, qos: &Qos, known_hash: Option<&str>) -> Result<Publication> {
        let dds_type = rost2_core::idl::ros_to_dds_type(ros_type).ok_or_else(|| anyhow!("The passed message type is invalid"))?;
        match self.rmw {
            Rmw::Dds => Ok(Publication::Dds {
                writer: Box::new(self.session()?.raw_writer(&names::topic_to_dds(topic), &dds_type, qos)?),
                matches: Matches::default(),
            }),
            #[cfg(feature = "zenoh")]
            Rmw::Zenoh => {
                use rost2_zenoh::keyexpr::EntityKind;
                let hash = self
                    .zenoh_advertised_hash(EntityKind::Subscription, topic, &dds_type)
                    .or_else(|| known_hash.filter(|h| !h.is_empty()).map(str::to_string))
                    .or_else(|| self.zenoh_type_hash(EntityKind::Subscription, topic, ros_type, &dds_type))
                    .ok_or_else(|| anyhow!("cannot determine the RIHS01 type hash of '{ros_type}'"))?;
                Ok(Publication::Zenoh {
                    publisher: self.zenoh()?.publisher(topic, &dds_type, &hash, qos)?,
                    topic: topic.to_string(),
                    matched: Default::default(),
                })
            }
        }
    }

    /// Client for `service` (absolute name) of ROS type `srv_type`.
    pub fn service_client(&self, service: &str, srv_type: &str) -> Result<Client> {
        self.service_client_qos(service, srv_type, &Qos::preset("services_default").expect("built-in QoS preset"))
    }

    pub fn service_client_qos(&self, service: &str, srv_type: &str, qos: &Qos) -> Result<Client> {
        match self.rmw {
            Rmw::Dds => Ok(Client::Dds { client: Box::new(ServiceClient::new(self.session()?, service, srv_type, qos)?), mapping: None }),
            #[cfg(feature = "zenoh")]
            Rmw::Zenoh => Ok(Client::Zenoh { service: names::expand(service), srv_type: srv_type.to_string(), qos: *qos, client: None }),
        }
    }

    /// RIHS01 hash for a topic type: advertised by a peer of `peer_kind`
    /// with the same type if there is one, else computed from the local
    /// interface definition (REP-2016).
    #[cfg(feature = "zenoh")]
    fn zenoh_type_hash(&self, peer_kind: rost2_zenoh::keyexpr::EntityKind, topic: &str, ros_type: &str, dds_type: &str) -> Option<String> {
        self.zenoh_advertised_hash(peer_kind, topic, dds_type)
            .or_else(|| rost2_core::idl::type_hash::message_type_hash(self.registry(), ros_type).ok())
    }

    /// RIHS01 hash advertised by a peer of `peer_kind` on `topic` with `dds_type`.
    #[cfg(feature = "zenoh")]
    fn zenoh_advertised_hash(&self, peer_kind: rost2_zenoh::keyexpr::EntityKind, topic: &str, dds_type: &str) -> Option<String> {
        self.zenoh()
            .and_then(|z| z.remote_entities(peer_kind, topic))
            .ok()
            .and_then(|v| v.into_iter().find(|e| e.topic.dds_type == dds_type).map(|e| e.topic.type_hash))
    }
}
