//! `ros2 launch`: native launch system (crate `rost2-launch`). This file only
//! provides the ROS side the launch executor needs (composable node loading,
//! lifecycle transitions and transition events) on top of rost2's backends.

use crate::ctx::Ctx;
use rost2_core::cdr;
use rost2_core::input::{InputOptions, message_from_yaml_str};
use rost2_core::value::Value;
use rost2_launch::ros::{LoadNodeRequest, LoadNodeResponse, RosClient};
use rost2_launch::val::{DumpOpts, Val, yaml_dump_opts};
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};
use std::time::Instant;

pub fn main(args: &[String]) -> i32 {
    // The embedded Python interpreter (for .launch.py files) recurses on the
    // native stack; give it CPython-like headroom.
    let args = args.to_vec();
    std::thread::Builder::new()
        .name("launch".into())
        .stack_size(256 << 20)
        .spawn(move || rost2_launch::run_cli(&args, Some(Arc::new(Ros::default()))))
        .ok()
        .and_then(|t| t.join().ok())
        .unwrap_or(1)
}


type Reply<T> = Sender<std::result::Result<T, String>>;
type TransitionCb = Box<dyn Fn(u8, String, u8, String, u8, String, u64) + Send>;

enum Job {
    /// create a service client now (`node.create_client`)
    Client(String, &'static str, Reply<()>),
    /// create a subscription now (`node.create_subscription`)
    Subscribe(String, TransitionCb, Reply<()>),
    LoadNode(String, LoadNodeRequest, Arc<AtomicBool>, Reply<LoadNodeResponse>),
    ChangeState(String, u8, Arc<AtomicBool>, Reply<bool>),
}

/// The equivalent of launch_ros' `ROSAdapter`: one node (`launch_ros_<pid>`,
/// one DDS participant) owned by one thread. Like `get_ros_node()`, it is
/// created synchronously the first time an action needs ROS, and clients and
/// subscriptions are created synchronously by the action that asks for them,
/// before that action's processes are started. Requests then run in the
/// background while subscriptions keep being serviced (the rclpy executor).
#[derive(Default)]
struct Ros {
    worker: Mutex<Option<Sender<Job>>>,
}

fn param_msg(name: &str, v: &Val) -> Val {
    let s = |x: &str| Val::Str(x.into());
    let (ty, key, value) = match v {
        Val::Bool(b) => (1, "bool_value", Val::Bool(*b)),
        Val::Int(i) => (2, "integer_value", Val::Int(*i)),
        Val::Float(f) => (3, "double_value", Val::Float(*f)),
        Val::Str(t) => (4, "string_value", Val::Str(t.clone())),
        Val::Bytes(b) => (5, "byte_array_value", Val::List(b.iter().map(|x| Val::Int(*x as i64)).collect())),
        Val::List(l) | Val::Tuple(l) => match l.first() {
            Some(Val::Bool(_)) => (6, "bool_array_value", Val::List(l.clone())),
            Some(Val::Int(_)) => (7, "integer_array_value", Val::List(l.clone())),
            Some(Val::Float(_)) => (8, "double_array_value", Val::List(l.clone())),
            _ => (9, "string_array_value", Val::List(l.clone())),
        },
        _ => (0, "string_value", Val::Str(String::new())),
    };
    Val::Dict(vec![(s("name"), s(name)), (s("value"), Val::Dict(vec![(s("type"), Val::Int(ty)), (s(key), value)]))])
}

fn flow(v: &Val) -> String {
    yaml_dump_opts(v, DumpOpts { default_flow_style: true, allow_unicode: true, width: usize::MAX / 2, sort_keys: false, quote_strings: false })
}


/// launch_ros talks to ROS through an rclpy node named `launch_ros_<pid>`;
/// announce the same node (DDS or Zenoh) so the graph looks the same.
fn announce_launch_node(ctx: &Ctx) -> Option<()> {
    ctx.announce_node("/", &format!("launch_ros_{}", std::process::id())).ok()
}

struct Node {
    ctx: Ctx,
    _announce: Option<()>,
    clients: HashMap<String, crate::backend::Client>,
    subs: Vec<(crate::backend::Subscription, TransitionCb)>,
    transition_schema: Option<std::sync::Arc<rost2_core::idl::Schema>>,
}

impl Node {
    fn new() -> Node {
        let ctx = Ctx::new();
        let announce = announce_launch_node(&ctx);
        let transition_schema = ctx.registry().resolve("lifecycle_msgs/msg/TransitionEvent").ok();
        Node { ctx, _announce: announce, clients: HashMap::new(), subs: vec![], transition_schema }
    }

    fn client(&mut self, service: &str, srv_type: &str) -> std::result::Result<(), String> {
        if !self.clients.contains_key(service) {
            let c = self.ctx.service_client(service, srv_type).map_err(|e| e.to_string())?;
            self.clients.insert(service.to_string(), c);
        }
        Ok(())
    }

    /// Deliver received transition events (the executor's subscription callbacks).
    fn spin_once(&mut self) {
        let Some(schema) = &self.transition_schema else { return };
        for (s, cb) in self.subs.iter_mut() {
            while let Some(sample) = s.try_next() {
                let Ok(m) = cdr::decode(schema, &sample.data) else { continue };
                let m = Value::Struct(m);
                let int = |p: &str| m.path(p).and_then(|v| v.as_i128()).unwrap_or(0);
                let id = |p: &str| int(p) as u8;
                let label = |p: &str| m.path(p).and_then(|v| v.as_str().map(str::to_string)).unwrap_or_default();
                cb(
                    id("transition.id"),
                    label("transition.label"),
                    id("start_state.id"),
                    label("start_state.label"),
                    id("goal_state.id"),
                    label("goal_state.label"),
                    (int("stamp.sec") * 1_000_000_000 + int("stamp.nanosec")) as u64,
                );
            }
        }
    }

    /// Advance an outstanding call by one step (`wait_for_service`, then
    /// `call_async` and its reply); never blocks for more than a few ms.
    fn step(&mut self, c: &mut Call) -> Option<std::result::Result<rost2_core::Struct, String>> {
        if c.cancel.load(Ordering::SeqCst) {
            return Some(Err(if c.sent.is_none() { rost2_launch::ros::CANCELLED_WAITING_FOR_SERVICE.into() } else { "cancelled".into() }));
        }
        if let Err(e) = self.client(&c.service, c.srv_type) {
            return Some(Err(e));
        }
        let client = self.clients.get_mut(&c.service).unwrap();
        match &c.sent {
            None => match client.wait_for_service(&self.ctx, Some(rost2_dds::timing::LAUNCH_SERVICE_LOOK)) {
                Ok(true) => match client.send(&c.request) {
                    Ok(p) => {
                        c.sent = Some(p);
                        None
                    }
                    Err(e) => Some(Err(e.to_string())),
                },
                Ok(false) => None,
                Err(e) => Some(Err(e.to_string())),
            },
            Some(p) => match client.try_reply(p) {
                Ok(Some(b)) => Some(cdr::decode(&c.response, &b).map_err(|e| e.to_string())),
                Ok(None) => None,
                Err(e) => Some(Err(e.to_string())),
            },
        }
    }

    fn start_call(&self, service: &str, srv_type: &'static str, request_yaml: &str, cancel: Arc<AtomicBool>, done: Done) -> std::result::Result<Call, (Done, String)> {
        let r = (|| {
            let req_schema = self.ctx.registry().resolve(&format!("{srv_type}_Request")).map_err(|e| e.to_string())?;
            let response = self.ctx.registry().resolve(&format!("{srv_type}_Response")).map_err(|e| e.to_string())?;
            let req = message_from_yaml_str(&req_schema, request_yaml, &InputOptions::default()).map_err(|e| e.to_string())?;
            let request = cdr::encode(&req).map_err(|e| e.to_string())?;
            Ok::<_, String>((request, response))
        })();
        match r {
            Ok((request, response)) => Ok(Call { service: service.to_string(), srv_type, request, response, cancel, sent: None, done }),
            Err(e) => Err((done, e)),
        }
    }
}

/// What to do with a finished call's response.
enum Done {
    Load(Reply<LoadNodeResponse>),
    Change(Reply<bool>),
}

impl Done {
    fn finish(self, r: std::result::Result<rost2_core::Struct, String>) {
        match self {
            Done::Load(reply) => {
                let _ = reply.send(r.map(|m| {
                    let st = |f: &str| m.get(f).and_then(Value::as_str).unwrap_or("").to_string();
                    LoadNodeResponse {
                        success: matches!(m.get("success"), Some(Value::Bool(true))),
                        error_message: st("error_message"),
                        full_node_name: st("full_node_name"),
                        unique_id: m.get("unique_id").and_then(Value::as_i128).unwrap_or(0) as u64,
                    }
                }));
            }
            Done::Change(reply) => {
                let _ = reply.send(r.map(|m| matches!(m.get("success"), Some(Value::Bool(true)))));
            }
        }
    }
}

/// An outstanding service call (rclpy's `call_async` future).
struct Call {
    service: String,
    srv_type: &'static str,
    request: Vec<u8>,
    response: std::sync::Arc<rost2_core::idl::Schema>,
    cancel: Arc<AtomicBool>,
    sent: Option<crate::backend::PendingCall>,
    done: Done,
}

/// The executor thread: creates entities when asked (immediately, also while
/// calls are outstanding, like rclpy), advances calls and delivers
/// subscription callbacks.
fn worker(rx: Receiver<Job>, ready: Reply<()>) {
    let mut node = Node::new();
    let _ = ready.send(Ok(()));
    let mut calls: Vec<Call> = vec![];
    loop {
        let wait = if calls.is_empty() { rost2_dds::timing::LAUNCH_IDLE_POLL } else { rost2_dds::timing::LAUNCH_CALL_POLL };
        match rx.recv_timeout(wait) {
            Ok(job) => match job {
                Job::Client(service, srv_type, reply) => {
                    let _ = reply.send(node.client(&service, srv_type));
                }
                Job::Subscribe(topic, cb, reply) => {
                    let qos = rost2_dds::qos::Qos::preset("default").expect("default qos");
                    let r = node.ctx.subscribe(&topic, "lifecycle_msgs/msg/TransitionEvent", &qos).map_err(|e| e.to_string());
                    let r = r.map(|s| node.subs.push((s, cb)));
                    let _ = reply.send(r);
                }
                Job::LoadNode(service, r, cancel, reply) => {
                    let s = |x: &str| Val::Str(x.into());
                    let req = Val::Dict(vec![
                        (s("package_name"), s(&r.package_name)),
                        (s("plugin_name"), s(&r.plugin_name)),
                        (s("node_name"), s(&r.node_name)),
                        (s("node_namespace"), s(&r.node_namespace)),
                        (s("log_level"), Val::Int(r.log_level as i64)),
                        (s("remap_rules"), Val::List(r.remap_rules.iter().map(|x| s(x)).collect())),
                        (s("parameters"), Val::List(r.parameters.iter().map(|(k, v)| param_msg(k, v)).collect())),
                        (s("extra_arguments"), Val::List(r.extra_arguments.iter().map(|(k, v)| param_msg(k, v)).collect())),
                    ]);
                    match node.start_call(&service, "composition_interfaces/srv/LoadNode", &flow(&req), cancel, Done::Load(reply)) {
                        Ok(c) => calls.push(c),
                        Err((d, e)) => d.finish(Err(e)),
                    }
                }
                Job::ChangeState(service, tid, cancel, reply) => {
                    match node.start_call(&service, "lifecycle_msgs/srv/ChangeState", &format!("{{transition: {{id: {tid}}}}}"), cancel, Done::Change(reply)) {
                        Ok(c) => calls.push(c),
                        Err((d, e)) => d.finish(Err(e)),
                    }
                }
            },
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {}
            Err(_) => return,
        }
        let mut i = 0;
        while i < calls.len() {
            let mut c = calls.remove(i);
            match node.step(&mut c) {
                Some(r) => c.done.finish(r),
                None => {
                    calls.insert(i, c);
                    i += 1;
                }
            }
        }
        node.spin_once();
    }
}

impl Ros {
    /// The worker, started (and its node created) synchronously on first use.
    fn node(&self) -> std::result::Result<Sender<Job>, String> {
        let mut g = self.worker.lock().unwrap();
        if let Some(tx) = g.as_ref() {
            return Ok(tx.clone());
        }
        let (tx, rx) = channel();
        let (ready_tx, ready_rx) = channel();
        std::thread::Builder::new().name("launch_ros".into()).spawn(move || worker(rx, ready_tx)).map_err(|e| e.to_string())?;
        ready_rx.recv().map_err(|e| e.to_string())??;
        *g = Some(tx.clone());
        Ok(tx)
    }

    /// Run a job and wait for its reply.
    fn sync<T>(&self, job: impl FnOnce(Reply<T>) -> Job) -> std::result::Result<T, String> {
        let (tx, rx) = channel();
        self.node()?.send(job(tx)).map_err(|e| e.to_string())?;
        rx.recv().map_err(|e| e.to_string())?
    }
}

fn wait_reply<T>(rx: Receiver<std::result::Result<T, String>>, cancel: &AtomicBool) -> std::result::Result<T, String> {
    // The worker answers a cancelled call itself (telling whether it still
    // waited for the service); this is only a safety net for a stuck worker,
    // counted from when the cancellation was seen, so a worker that is merely
    // slow under load still gives its own answer.
    let mut cancel_seen: Option<Instant> = None;
    loop {
        match rx.recv_timeout(rost2_dds::timing::LAUNCH_CANCEL_POLL) {
            Ok(r) => return r,
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                if cancel.load(Ordering::SeqCst) {
                    let t = *cancel_seen.get_or_insert_with(Instant::now);
                    if t.elapsed() > rost2_dds::timing::LAUNCH_CANCEL_WAIT {
                        return Err("cancelled".into());
                    }
                }
            }
            Err(_) => return Err("ROS worker stopped".into()),
        }
    }
}

impl RosClient for Ros {
    fn create_client(&self, service: &str, srv_type: &str) -> std::result::Result<(), String> {
        let t: &'static str = match srv_type {
            "composition_interfaces/srv/LoadNode" => "composition_interfaces/srv/LoadNode",
            _ => "lifecycle_msgs/srv/ChangeState",
        };
        self.sync(|r| Job::Client(service.to_string(), t, r))
    }

    fn load_node(&self, service: &str, req: &LoadNodeRequest, cancel: &Arc<AtomicBool>) -> std::result::Result<LoadNodeResponse, String> {
        let (tx, rx) = channel();
        self.node()?.send(Job::LoadNode(service.to_string(), req.clone(), cancel.clone(), tx)).map_err(|e| e.to_string())?;
        wait_reply(rx, cancel)
    }

    fn change_state(&self, service: &str, transition_id: u8, cancel: &Arc<AtomicBool>) -> std::result::Result<bool, String> {
        let (tx, rx) = channel();
        self.node()?.send(Job::ChangeState(service.to_string(), transition_id, cancel.clone(), tx)).map_err(|e| e.to_string())?;
        wait_reply(rx, cancel)
    }

    fn subscribe_transition_events(&self, topic: &str, cb: TransitionCb) -> std::result::Result<(), String> {
        self.sync(|r| Job::Subscribe(topic.to_string(), cb, r))
    }
}
