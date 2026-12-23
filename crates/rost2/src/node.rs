//! Being a ROS node: service servers on either middleware, the node
//! announcement (DDS `ros_discovery_info` / Zenoh liveliness token), and
//! the standard endpoints every rclcpp node has (`/rosout`,
//! `/parameter_events`, the parameter services, `get_type_description`)
//! with working parameter services, so `ros2 node list/info` and
//! `ros2 param` see rost2 the way they see rclcpp.

use crate::backend::{Publication, Rmw};
use crate::ctx::Ctx;
use anyhow::{Result, anyhow};
use rost2_core::cdr::{self, ENCAPSULATION_LEN};
use rost2_core::input::{InputOptions, message_from_yaml_str};
use rost2_core::value::{Array, Value};
use rost2_dds::names;
use rost2_dds::proto::{self, CYCLONE_HEADER_LEN};
use rost2_dds::qos::{Dur, Qos};
use rost2_dds::raw::RawMsg;
use rost2_dds::session::{Dedup, Matches, RawReader, RawWriter, Session};
use rustdds::{SampleIdentity, Timestamp, WriteOptionsBuilder};

// ---- service servers -------------------------------------------------------------

/// rmw_fastrtps / rmw_cyclonedds service server over raw DDS. Replies follow
/// the client's RMW: Fast DDS clients get `related_sample_identity` = {their
/// response reader (or request writer) GUID, request sequence number};
/// Cyclone clients get their 16-byte `{client_id, seq}` header echoed back.
pub struct DdsServer {
    name: String,
    reader: RawReader,
    writer: RawWriter,
    dedup: Dedup,
    matches: std::cell::RefCell<Matches>,
    /// To look up a client's RTPS vendor from its SPDP data: with DDS-Security
    /// the GUID prefix comes from the identity certificate, not the vendor id.
    dp: rustdds::DomainParticipant,
}

pub struct DdsReplyTo {
    identity: SampleIdentity,
    cyclone_header: Option<[u8; CYCLONE_HEADER_LEN]>,
}

impl DdsServer {
    pub fn new(session: &Session, service: &str, srv_type: &str) -> Result<DdsServer> {
        let base = rost2_core::idl::ros_to_dds_type(srv_type).ok_or_else(|| anyhow!("invalid service type '{srv_type}'"))?;
        let base = base.trim_end_matches('_');
        let qos = Qos::preset("services_default").unwrap();
        let reader = session.raw_reader(&names::service_request_dds(service), &format!("{base}_Request_"), &qos)?;
        let writer = session.raw_writer(&names::service_reply_dds(service), &format!("{base}_Response_"), &qos)?;
        Ok(DdsServer { name: service.to_string(), reader, writer, dedup: Dedup::default(), matches: Default::default(), dp: session.dp.clone() })
    }

    fn try_take(&mut self) -> Option<(Vec<u8>, DdsReplyTo)> {
        let s = self.dedup.take(&mut self.reader)?;
        let info = s.sample_info();
        let sid = info.sample_identity();
        let gid = sid.writer_guid.to_bytes();
        let raw = s.value().0.clone();
        let vendor = self.dp.discovered_participant_vendor(sid.writer_guid.prefix).unwrap_or_else(|| proto::vendor(&gid));
        if vendor == proto::VENDOR_ECLIPSE_CYCLONE && raw.len() >= ENCAPSULATION_LEN + CYCLONE_HEADER_LEN {
            let mut hdr = [0u8; CYCLONE_HEADER_LEN];
            hdr.copy_from_slice(&raw[ENCAPSULATION_LEN..ENCAPSULATION_LEN + CYCLONE_HEADER_LEN]);
            let mut body = raw[..ENCAPSULATION_LEN].to_vec();
            body.extend_from_slice(&raw[ENCAPSULATION_LEN + CYCLONE_HEADER_LEN..]);
            return Some((body, DdsReplyTo { identity: sid, cyclone_header: Some(hdr) }));
        }
        let identity = match info.related_sample_identity() {
            Some(rsi) if rsi.writer_guid != rustdds::GUID::GUID_UNKNOWN => SampleIdentity { writer_guid: rsi.writer_guid, sequence_number: sid.sequence_number },
            _ => sid,
        };
        Some((raw, DdsReplyTo { identity, cyclone_header: None }))
    }

    fn reply(&self, to: &DdsReplyTo, payload: Vec<u8>) -> Result<()> {
        let data = match to.cyclone_header {
            Some(h) => {
                let mut p = payload[..ENCAPSULATION_LEN].to_vec();
                p.extend_from_slice(&h);
                p.extend_from_slice(&payload[ENCAPSULATION_LEN..]);
                p
            }
            None => payload,
        };
        // Like rmw_cyclonedds, wait (briefly) until the client's response
        // reader is matched: a reliable volatile reply sent earlier is lost.
        let client = proto::prefix(&to.identity.writer_guid.to_bytes());
        let deadline = std::time::Instant::now() + rost2_dds::timing::REPLY_READER_MATCH_WAIT;
        loop {
            let mut m = self.matches.borrow_mut();
            m.update(&self.writer);
            if m.0.iter().any(|g| proto::prefix(g) == client) || std::time::Instant::now() >= deadline {
                break;
            }
            drop(m);
            std::thread::sleep(rost2_dds::timing::REPLY_READER_MATCH_POLL);
        }
        // With DDS-Security the client's response reader must also have our
        // reply writer's crypto tokens, or it drops the reply.
        {
            use rustdds::RTPSEntity;
            let readers: Vec<rustdds::GUID> =
                self.matches.borrow().0.iter().filter(|g| proto::prefix(g) == client).map(|g| rustdds::GUID::from_bytes(*g)).collect();
            if !readers.is_empty() {
                self.dp.wait_for_remote_endpoints_keyed(self.writer.guid(), &readers, deadline.saturating_duration_since(std::time::Instant::now()));
            }
        }
        let opts = WriteOptionsBuilder::new().source_timestamp(Timestamp::now()).related_sample_identity(to.identity).build();
        self.writer.write_with_options(RawMsg(data), opts).map_err(|e| anyhow!("failed to send reply on {}: {e:?}", self.name))?;
        Ok(())
    }
}

pub enum ServiceServer {
    Dds(Box<DdsServer>),
    #[cfg(feature = "zenoh")]
    Zenoh(rost2_zenoh::session::ServiceServer),
}

/// Where to send the reply to one request.
pub enum ReplyTo {
    Dds(DdsReplyTo),
    #[cfg(feature = "zenoh")]
    Zenoh(rost2_zenoh::session::PendingQuery),
}

impl ServiceServer {
    /// Next pending request body (CDR with encapsulation header).
    pub fn try_take(&mut self) -> Option<(Vec<u8>, ReplyTo)> {
        match self {
            ServiceServer::Dds(s) => s.try_take().map(|(b, r)| (b, ReplyTo::Dds(r))),
            #[cfg(feature = "zenoh")]
            ServiceServer::Zenoh(s) => s.try_take().map(|(b, r)| (b, ReplyTo::Zenoh(r))),
        }
    }

    pub fn reply(&self, to: ReplyTo, payload: Vec<u8>) -> Result<()> {
        match (self, to) {
            (ServiceServer::Dds(s), ReplyTo::Dds(r)) => s.reply(&r, payload),
            #[cfg(feature = "zenoh")]
            (ServiceServer::Zenoh(s), ReplyTo::Zenoh(r)) => s.reply(r, payload),
            #[cfg(feature = "zenoh")]
            _ => Err(anyhow!("reply on a server of another middleware")),
        }
    }
}

impl Ctx {
    /// Serve `service` (absolute) of ROS type `srv_type`.
    pub fn service_server(&self, service: &str, srv_type: &str) -> Result<ServiceServer> {
        match self.rmw {
            Rmw::Dds => Ok(ServiceServer::Dds(Box::new(DdsServer::new(self.session()?, service, srv_type)?))),
            #[cfg(feature = "zenoh")]
            Rmw::Zenoh => {
                let dds = rost2_core::idl::ros_to_dds_type(srv_type).ok_or_else(|| anyhow!("invalid service type '{srv_type}'"))?;
                let hash = rost2_core::idl::type_hash::service_type_hash(self.registry(), srv_type).map_err(|e| anyhow!("{e}"))?;
                Ok(ServiceServer::Zenoh(self.zenoh()?.service_server(service, &dds, &hash)?))
            }
        }
    }

    /// Announce this process as ROS node `namespace`/`name`; entities created
    /// afterwards belong to it.
    pub fn announce_node(&self, namespace: &str, name: &str) -> Result<()> {
        match self.rmw {
            Rmw::Dds => self.session()?.announce_node(namespace, name),
            #[cfg(feature = "zenoh")]
            Rmw::Zenoh => {
                self.zenoh()?.set_node(namespace, name);
                Ok(())
            }
        }
    }
}

impl Ctx {
    /// Withdraw the announced node (before exiting; `process::exit` skips
    /// destructors). On Zenoh the router drops our tokens with the session.
    pub fn retract_node(&self) {
        if self.rmw == Rmw::Dds
            && let Ok(s) = self.session()
        {
            s.retract_node();
        }
    }
}

// ---- an rclcpp-like node -----------------------------------------------------------

/// A parameter of the node (`rcl_interfaces/msg/ParameterValue` subset).
#[derive(Clone, Debug)]
pub enum ParamValue {
    Bool(bool),
    Int(i64),
    Str(String),
}

impl ParamValue {
    fn type_id(&self) -> u8 {
        match self {
            ParamValue::Bool(_) => 1,
            ParamValue::Int(_) => 2,
            ParamValue::Str(_) => 4,
        }
    }
    fn yaml(&self) -> String {
        match self {
            ParamValue::Bool(b) => format!("{{type: 1, bool_value: {b}}}"),
            ParamValue::Int(i) => format!("{{type: 2, integer_value: {i}}}"),
            ParamValue::Str(s) => format!("{{type: 4, string_value: '{}'}}", s.replace('\'', "''")),
        }
    }
}

#[derive(Clone, Debug)]
pub struct Param {
    pub name: String,
    pub value: ParamValue,
    pub read_only: bool,
}

pub struct NodeOptions {
    /// rclcpp `start_parameter_event_publisher`.
    pub parameter_event_publisher: bool,
    pub use_sim_time: bool,
}

const PARAM_SERVICES: &[(&str, &str)] = &[
    ("describe_parameters", "rcl_interfaces/srv/DescribeParameters"),
    ("get_parameter_types", "rcl_interfaces/srv/GetParameterTypes"),
    ("get_parameters", "rcl_interfaces/srv/GetParameters"),
    ("list_parameters", "rcl_interfaces/srv/ListParameters"),
    ("set_parameters", "rcl_interfaces/srv/SetParameters"),
    ("set_parameters_atomically", "rcl_interfaces/srv/SetParametersAtomically"),
    ("get_type_description", "type_description_interfaces/srv/GetTypeDescription"),
];

pub struct RosNode {
    pub fqn: String,
    params: Vec<Param>,
    /// (short name, service type, server)
    servers: Vec<(String, String, ServiceServer)>,
    _pubs: Vec<Publication>,
}

/// A request for one of the node's own (non-parameter) services.
pub struct Request {
    pub service: String,
    pub payload: Vec<u8>,
    pub reply_to: ReplyTo,
}

impl RosNode {
    /// Announce the node and create the endpoints rclcpp creates for it.
    pub fn new(ctx: &Ctx, namespace: &str, name: &str, opts: NodeOptions) -> Result<RosNode> {
        ctx.announce_node(namespace, name)?;
        let fqn = names::node_fqn(namespace, name);
        let mut node = RosNode { fqn, params: vec![], servers: vec![], _pubs: vec![] };
        let param_events = Qos { depth: 1000, ..Qos::default() };
        let rosout = Qos { durability: Dur::TransientLocal, depth: 1000, lifespan: Some(10_000_000_000), ..Qos::default() };
        if let Ok(p) = ctx.publisher("/rosout", "rcl_interfaces/msg/Log", &rosout) {
            node._pubs.push(p);
        }
        if opts.parameter_event_publisher
            && let Ok(p) = ctx.publisher("/parameter_events", "rcl_interfaces/msg/ParameterEvent", &param_events)
        {
            node._pubs.push(p);
        }
        for (s, t) in PARAM_SERVICES {
            node.add_service(ctx, s, t);
        }
        let ro = |name: &str, value: ParamValue| Param { name: name.into(), value, read_only: true };
        node.params = vec![
            ro("qos_overrides./parameter_events.publisher.depth", ParamValue::Int(1000)),
            ro("qos_overrides./parameter_events.publisher.durability", ParamValue::Str("volatile".into())),
            ro("qos_overrides./parameter_events.publisher.history", ParamValue::Str("keep_last".into())),
            ro("qos_overrides./parameter_events.publisher.reliability", ParamValue::Str("reliable".into())),
            ro("start_type_description_service", ParamValue::Bool(true)),
            Param { name: "use_sim_time".into(), value: ParamValue::Bool(opts.use_sim_time), read_only: false },
        ];
        Ok(node)
    }

    /// Add a service `~/<short>`; failures are logged and skipped.
    pub fn add_service(&mut self, ctx: &Ctx, short: &str, srv_type: &str) {
        let full = format!("{}/{short}", self.fqn.trim_end_matches('/'));
        match ctx.service_server(&full, srv_type) {
            Ok(s) => self.servers.push((short.to_string(), srv_type.to_string(), s)),
            Err(e) => rost2_bag::log::warn(self.fqn.trim_start_matches('/'), &format!("failed to create service {full}: {e:#}")),
        }
    }

    /// Answer parameter-service requests; return requests for other services.
    pub fn poll(&mut self, ctx: &Ctx) -> Vec<Request> {
        let mut own = vec![];
        let mut out = vec![];
        for (short, ty, s) in self.servers.iter_mut() {
            while let Some((payload, reply_to)) = s.try_take() {
                if PARAM_SERVICES.iter().any(|(n, _)| n == short) {
                    own.push((short.clone(), ty.clone(), payload, reply_to));
                } else {
                    out.push(Request { service: short.clone(), payload, reply_to });
                }
            }
        }
        for (short, ty, payload, reply_to) in own {
            let resp = self.param_response(ctx, &short, &ty, &payload).unwrap_or_else(|_| empty_response(ctx, &ty));
            self.reply(&short, reply_to, resp);
        }
        out
    }

    pub fn reply(&self, service: &str, to: ReplyTo, payload: Vec<u8>) {
        if let Some((_, _, s)) = self.servers.iter().find(|(n, _, _)| n == service) {
            let _ = s.reply(to, payload);
        }
    }

    fn param(&self, name: &str) -> Option<&Param> {
        self.params.iter().find(|p| p.name == name)
    }

    fn param_response(&mut self, ctx: &Ctx, short: &str, ty: &str, payload: &[u8]) -> Result<Vec<u8>> {
        let reg = ctx.registry();
        let req = cdr::decode(&reg.resolve(&format!("{ty}_Request")).map_err(|e| anyhow!("{e}"))?, payload)?;
        let strings = |f: &str| -> Vec<String> {
            match req.get(f) {
                Some(Value::Array(Array::String(v))) => v.clone(),
                Some(Value::Array(a)) => a.iter().filter_map(|x| x.as_str().map(String::from)).collect(),
                _ => vec![],
            }
        };
        let q = |s: &str| format!("'{}'", s.replace('\'', "''"));
        let yaml = match short {
            "list_parameters" => {
                let prefixes = strings("prefixes");
                let depth = req.get("depth").and_then(|v| v.as_i128()).unwrap_or(0) as usize;
                let mut names = vec![];
                let mut pre: Vec<String> = vec![];
                let mut sorted: Vec<&Param> = self.params.iter().collect();
                sorted.sort_by(|a, b| a.name.cmp(&b.name));
                for p in sorted {
                    let n = &p.name;
                    let matches = prefixes.is_empty() || prefixes.iter().any(|x| n == x || n.starts_with(&format!("{x}.")));
                    if !matches {
                        continue;
                    }
                    let seps = n.matches('.').count();
                    if depth == 0 || seps < depth {
                        names.push(q(n));
                    }
                    if let Some(i) = n.rfind('.') {
                        let pfx = q(&n[..i]);
                        if !pre.contains(&pfx) {
                            pre.push(pfx);
                        }
                    }
                }
                format!("{{result: {{names: [{}], prefixes: [{}]}}}}", names.join(", "), pre.join(", "))
            }
            "get_parameters" => {
                let vals: Vec<String> = strings("names").iter().map(|n| self.param(n).map(|p| p.value.yaml()).unwrap_or_else(|| "{type: 0}".into())).collect();
                format!("{{values: [{}]}}", vals.join(", "))
            }
            "get_parameter_types" => {
                let t: Vec<String> = strings("names").iter().map(|n| self.param(n).map(|p| p.value.type_id()).unwrap_or(0).to_string()).collect();
                format!("{{types: [{}]}}", t.join(", "))
            }
            "describe_parameters" => {
                let d: Vec<String> = strings("names")
                    .iter()
                    .map(|n| match self.param(n) {
                        Some(p) => format!("{{name: {}, type: {}, read_only: {}}}", q(n), p.value.type_id(), p.read_only),
                        None => format!("{{name: {}, type: 0}}", q(n)),
                    })
                    .collect();
                format!("{{descriptors: [{}]}}", d.join(", "))
            }
            "set_parameters" | "set_parameters_atomically" => {
                let mut results = vec![];
                if let Some(Value::Array(Array::Struct(ps))) = req.get("parameters") {
                    for p in ps {
                        let name = p.get("name").and_then(|v| v.as_str()).unwrap_or("").to_string();
                        let r = match self.params.iter_mut().find(|x| x.name == name) {
                            None => format!("{{successful: false, reason: {}}}", q(&format!("parameter '{name}' cannot be set because it was not declared"))),
                            Some(x) if x.read_only => format!("{{successful: false, reason: {}}}", q(&format!("parameter '{name}' cannot be set because it is read-only"))),
                            Some(x) => {
                                let v = p.get("value").and_then(|v| v.as_struct());
                                match (&x.value, v.and_then(|v| v.get("bool_value"))) {
                                    (ParamValue::Bool(_), Some(Value::Bool(b))) if v.and_then(|v| v.get("type")).and_then(|t| t.as_i128()) == Some(1) => {
                                        x.value = ParamValue::Bool(*b);
                                        "{successful: true}".to_string()
                                    }
                                    _ => format!("{{successful: false, reason: {}}}", q(&format!("Wrong parameter type, parameter {{{name}}} is of type {{bool}}"))),
                                }
                            }
                        };
                        results.push(r);
                    }
                }
                if short == "set_parameters" {
                    format!("{{results: [{}]}}", results.join(", "))
                } else {
                    let ok = !results.is_empty() && results.iter().all(|r| r == "{successful: true}");
                    format!("{{result: {{successful: {ok}}}}}")
                }
            }
            "get_type_description" => "{successful: false, failure_reason: 'Type not found'}".to_string(),
            _ => "{}".to_string(),
        };
        let schema = reg.resolve(&format!("{ty}_Response")).map_err(|e| anyhow!("{e}"))?;
        let msg = message_from_yaml_str(&schema, &yaml, &InputOptions::default())?;
        Ok(cdr::encode(&msg)?)
    }
}

fn empty_response(ctx: &Ctx, ty: &str) -> Vec<u8> {
    ctx.registry()
        .resolve(&format!("{ty}_Response"))
        .ok()
        .and_then(|s| cdr::encode(&rost2_core::value::Struct::default_for(&s)).ok())
        .unwrap_or_else(|| vec![0, 1, 0, 0, 0, 0, 0, 0])
}
