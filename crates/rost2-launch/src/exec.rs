//! The launch service: event loop, entity visiting, action execution,
//! process supervision and shutdown (`launch.LaunchService`,
//! `launch.actions.*.execute`, `launch_ros.actions.*.execute`).

use crate::action::*;
use crate::context::{Env, GlobalParam, LaunchContext, LcVal, LocalVal};
use crate::event::*;
use crate::logging::{OutputCfg, logger};
use crate::params::{perform_bool, perform_float};
use crate::process::{Ext, SpawnSpec};
use crate::ros::RosClient;
use crate::subst::{Subs, Subst, perform, text};
use crate::val::Val;
use crate::{LaunchError, Result, fail};
use std::cell::RefCell;
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::rc::Rc;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, channel};
use std::time::{Duration, Instant};

/// Runtime state of an `ExecuteProcess` / `Node` action.
#[derive(Default)]
pub struct ExecState {
    pub executed: bool,
    pub substitutions_performed: bool,
    pub final_name: Option<String>,
    pub final_cmd: Vec<String>,
    pub final_cwd: Option<String>,
    pub final_env: Env,
    pub pid: Option<u32>,
    pub proc_id: Option<usize>,
    pub running: bool,
    pub returncode: Option<i32>,
    pub completed_future: Option<usize>,
    pub completed: bool,
    pub shutdown_future: bool,
    pub shutdown_done: bool,
    pub sigterm_timer: Option<Rc<Action>>,
    pub sigkill_timer: Option<Rc<Action>>,
    pub stdout_buf: String,
    pub stderr_buf: String,
    pub buffers_closed: bool,
    pub respawn: bool,
    pub respawn_retries: i64,
    pub respawn_pending: Option<usize>,
    pub output: OutputCfg,
    pub stdin: Option<std::process::ChildStdin>,
    pub stdout_cache: String,
    pub stderr_cache: String,
}

enum Task {
    Spawn(Rc<Action>),
    Cleanup(Rc<Action>),
}

enum TimerKind {
    Timer(Rc<Action>),
    Respawn(Rc<Action>),
    /// a delayed SIGINT (see `signal_process`)
    Kill(Rc<Action>, u32),
}

struct PendingTimer {
    id: usize,
    at: Instant,
    kind: TimerKind,
}

/// How long after ctrl-c launch's own SIGINT reaches the children (Python
/// launch needs a few ms through its event loop: rclcpp nodes restore SIG_DFL
/// ~5 ms into their shutdown, so a later second SIGINT would kill them);
/// `ROST2_LAUNCH_SIGINT_DELAY_MS`.
fn sigint_delay() -> Duration {
    let ms = std::env::var("ROST2_LAUNCH_SIGINT_DELAY_MS").ok().and_then(|v| v.parse().ok()).unwrap_or(1);
    Duration::from_millis(ms)
}

static PROCESS_COUNTER:std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

pub struct Executor {
    pub ctx: LaunchContext,
    handlers: Vec<Rc<EventHandler>>,
    queue: VecDeque<Rc<Event>>,
    tasks: VecDeque<Task>,
    timers: Vec<PendingTimer>,
    next_id: usize,
    futures: BTreeSet<usize>,
    /// ExecutionComplete events waiting for an action future
    complete_waiters: Vec<(usize, Rc<Event>)>,
    procs: BTreeMap<usize, Rc<Action>>,
    pub tx: Sender<Ext>,
    rx: Receiver<Ext>,
    shutting_down: bool,
    sigint_received: bool,
    return_code: i32,
    timer_handler_installed: bool,
    pub ros: Option<Arc<dyn RosClient>>,
    /// lifecycle node name -> action (for StateTransition events)
    lifecycle_nodes: BTreeMap<String, Rc<Action>>,
    shutdown_flag: Arc<AtomicBool>,
    /// launch_ros `ROSAdapter` state: None until an action needs the ROS node
    /// (`get_ros_adapter`), then whether it is still running.
    ros_adapter_running: Option<bool>,
}

/// Negative is 0; `inf` ("never") and huge values are a year.
fn seconds(s: f64) -> Duration {
    const FOREVER: Duration = Duration::from_secs(365 * 24 * 60 * 60);
    Duration::try_from_secs_f64(s.max(0.0)).unwrap_or(FOREVER).min(FOREVER)
}

fn native<F: Fn(&mut Executor, &Rc<Event>) -> Result<Vec<Entity>> + 'static>(f: F) -> Body {
    Body::Native(Rc::new(f))
}

pub fn opaque<F: Fn(&mut Executor) -> Result<Vec<Entity>> + 'static>(f: F) -> Entity {
    Entity::Action(Action::new(Kind::Opaque(OpaqueFn::Native(Rc::new(f)))))
}

fn act(k: Kind) -> Entity {
    Entity::Action(Action::new(k))
}

/// `ForEach.execute`: one set of entities per `;`-separated YAML dict.
fn for_each(values: &str, mut f: impl FnMut(&[(crate::val::Val, crate::val::Val)]) -> Result<Vec<Entity>>) -> Result<Vec<Entity>> {
    use crate::val::Val;
    let log = logger("launch.actions.for_loop");
    log.debug(&format!("input_values={values}"));
    let mut dicts = vec![];
    for v in values.trim().split(';').filter(|v| !v.is_empty()) {
        dicts.push(crate::val::yaml_load(v.trim()).map_err(LaunchError::msg)?);
    }
    if dicts.is_empty() {
        log.warning("no input values: will not iterate");
    }
    let mut out = vec![];
    for d in dicts {
        log.debug(&format!("iteration: {}", d.py_str()));
        match &d {
            Val::None => {}
            Val::Dict(vars) => out.extend(f(vars)?),
            o => fail!("launch.actions.for_loop.ForEach.parse.<locals>.for_each() argument after ** must be a mapping, not {}", o.type_name()),
        }
    }
    Ok(out)
}

/// `GroupAction.get_sub_entities()`.
pub fn group_sub_entities(g: &Group) -> Vec<Entity> {
    if let Some(c) = g.cached.borrow().as_ref() {
        return c.clone();
    }
    let sets: Vec<Entity> = g.launch_configurations.iter().map(|(k, v)| act(Kind::SetLaunchConfig { name: k.clone(), value: v.clone() })).collect();
    let out: Vec<Entity> = if g.scoped {
        let mut v = vec![act(Kind::PushLC), act(Kind::PushEnv)];
        if g.forwarding {
            v.extend(sets);
        } else {
            v.push(act(Kind::ResetEnv));
            v.push(act(Kind::ResetLC(Some(g.launch_configurations.clone()))));
        }
        v.extend(g.actions.iter().cloned());
        v.push(act(Kind::PopEnv));
        v.push(act(Kind::PopLC));
        v
    } else {
        let mut v = sets;
        v.extend(g.actions.iter().cloned());
        v
    };
    *g.cached.borrow_mut() = Some(out.clone());
    out
}

impl Executor {
    pub fn new(ctx: LaunchContext, ros: Option<Arc<dyn RosClient>>) -> Executor {
        let (tx, rx) = channel();
        let mut e = Executor {
            ctx,
            handlers: vec![],
            queue: VecDeque::new(),
            tasks: VecDeque::new(),
            timers: vec![],
            next_id: 1,
            futures: BTreeSet::new(),
            complete_waiters: vec![],
            procs: BTreeMap::new(),
            tx,
            rx,
            shutting_down: false,
            sigint_received: false,
            return_code: 0,
            timer_handler_installed: false,
            ros,
            lifecycle_nodes: BTreeMap::new(),
            shutdown_flag: Arc::new(AtomicBool::new(false)),
            ros_adapter_running: None,
        };
        // OnIncludeLaunchDescription
        e.register_handler(Rc::new(EventHandler::new(
            Matcher::IncludeLaunchDescription,
            native(|_, ev| match &**ev {
                Event::IncludeLaunchDescription(d) => Ok(vec![d.clone()]),
                _ => Ok(vec![]),
            }),
            "OnIncludeLaunchDescription",
        )));
        // LaunchService.__on_shutdown
        e.register_handler(Rc::new(EventHandler::new(
            Matcher::Shutdown,
            native(|ex, _| {
                ex.shutting_down = true;
                ex.ctx.is_shutdown = true;
                Ok(vec![])
            }),
            "OnShutdown",
        )));
        e
    }

    fn new_id(&mut self) -> usize {
        self.next_id += 1;
        self.next_id
    }

    fn new_future(&mut self) -> usize {
        let id = self.new_id();
        self.futures.insert(id);
        id
    }

    fn complete_future(&mut self, id: usize) {
        if self.futures.remove(&id) {
            let mut i = 0;
            while i < self.complete_waiters.len() {
                if self.complete_waiters[i].0 == id {
                    let (_, ev) = self.complete_waiters.remove(i);
                    self.emit(ev);
                } else {
                    i += 1;
                }
            }
        }
    }

    // ---- event handlers
    pub fn register_handler(&mut self, h: Rc<EventHandler>) {
        self.handlers.insert(0, h);
    }
    pub fn register_handler_append(&mut self, h: Rc<EventHandler>) {
        self.handlers.push(h);
    }
    pub fn unregister_handler(&mut self, h: &Rc<EventHandler>) -> Result<()> {
        match self.handlers.iter().position(|x| Rc::ptr_eq(x, h)) {
            Some(i) => {
                self.handlers.remove(i);
                Ok(())
            }
            None => Err(LaunchError::kind("ValueError", "deque.remove(x): x not in deque")),
        }
    }
    pub fn handlers(&self) -> &[Rc<EventHandler>] {
        &self.handlers
    }

    pub fn emit(&mut self, ev: Rc<Event>) {
        if crate::logging::is_debug() {
            let sync = match &*ev {
                Event::ProcessStarted(_) | Event::ProcessExited(..) | Event::TimerEvent(_) => "",
                Event::Shutdown { reason, .. } if reason == "idle" => "",
                _ => " synchronously",
            };
            logger("launch.launch_context").debug(&format!("emitting event{sync}: '{}'", ev.name()));
        }
        self.queue.push_back(ev);
    }

    fn would_handle(&self, ev: &Rc<Event>) -> Result<bool> {
        for h in &self.handlers {
            if h.matches(ev)? {
                return Ok(true);
            }
        }
        Ok(false)
    }

    pub fn include_launch_description(&mut self, d: Entity) {
        self.emit(Rc::new(Event::IncludeLaunchDescription(d)));
    }

    // ---- event processing
    fn process_event(&mut self, ev: Rc<Event>) -> Result<()> {
        if crate::logging::is_debug() {
            crate::logging::service_logger().debug(&format!("processing event: '{}'", ev.repr()));
        }
        let snapshot: Vec<Rc<EventHandler>> = self.handlers.clone();
        for h in snapshot {
            if !h.matches(&ev)? {
                continue;
            }
            if crate::logging::is_debug() {
                crate::logging::service_logger().debug(&format!("processing event: '{}' ✓ '{}'", ev.repr(), h.repr()));
            }
            self.ctx.push_locals();
            let r = self.handle(&h, &ev);
            let r = r.and_then(|ents| {
                for e in ents {
                    self.visit(&e)?;
                }
                Ok(())
            });
            self.ctx.pop_locals();
            r?;
        }
        Ok(())
    }

    fn handle(&mut self, h: &Rc<EventHandler>, ev: &Rc<Event>) -> Result<Vec<Entity>> {
        self.ctx.extend_locals("event", LocalVal::Event(ev.clone()));
        if h.handle_once {
            let _ = self.unregister_handler(h);
        }
        match &h.body {
            Body::Entities(e) => Ok(e.clone()),
            Body::Native(f) => {
                let f = f.clone();
                f(self, ev)
            }
            Body::Py(p) => crate::python::call_handler(self, p, ev),
            Body::PyIO { stdout, stderr, stdin } => {
                let cb = match &**ev {
                    Event::ProcessStdout(..) => stdout,
                    Event::ProcessStderr(..) => stderr,
                    Event::ProcessStdin(..) => stdin,
                    _ => &None,
                };
                match cb {
                    Some(p) => crate::python::call_io_handler(self, p, ev),
                    None => Ok(vec![]),
                }
            }
        }
    }

    /// `visit_all_entities_and_collect_futures`.
    pub fn visit(&mut self, e: &Entity) -> Result<()> {
        match e {
            Entity::Desc(d) => {
                if let Some(reason) = &d.deprecated {
                    let msg = match self.ctx.local_str("current_launch_file_path") {
                        Some(p) => format!("launch file [{p}] is deprecated: {reason}"),
                        None => format!("deprecated launch description: {reason}"),
                    };
                    logger("root").warning(&msg);
                }
                let ents = d.entities.borrow().clone();
                for s in ents {
                    self.visit(&s)?;
                }
                Ok(())
            }
            Entity::Action(a) => {
                let run = match &a.condition {
                    None => true,
                    Some(c) => c.evaluate(&mut self.ctx)?,
                };
                if !run {
                    return Ok(());
                }
                let result = self.execute(a);
                let ev = Rc::new(Event::ExecutionComplete(a.clone()));
                if self.would_handle(&ev)? {
                    match self.action_future(a) {
                        Some(f) if self.futures.contains(&f) => self.complete_waiters.push((f, ev)),
                        _ => self.emit(ev),
                    }
                }
                for s in result? {
                    self.visit(&s)?;
                }
                Ok(())
            }
            Entity::Py(p) => {
                let ents = crate::python::visit_entity(self, p)?;
                for s in ents {
                    self.visit(&s)?;
                }
                Ok(())
            }
        }
    }

    fn action_future(&self, a: &Rc<Action>) -> Option<usize> {
        match &a.kind {
            Kind::Exec(x) => x.state.borrow().completed_future,
            Kind::Timer(t) => t.state.borrow().future,
            _ => None,
        }
    }

    // ---- actions
    fn execute(&mut self, a: &Rc<Action>) -> Result<Vec<Entity>> {
        let ctx = &mut self.ctx;
        match &a.kind {
            Kind::DeclareArg(d) => {
                if ctx.lc_get(&d.name).is_none() {
                    match &d.default {
                        None => {
                            logger("launch.actions.declare_launch_argument").error(&format!(
                                "Required launch argument \"{}\" (description: \"{}\") was not provided",
                                d.name, d.description
                            ));
                            fail!("Required launch argument \"{}\" was not provided.", d.name);
                        }
                        Some(def) => {
                            let v = perform(ctx, def)?;
                            ctx.lc_set(&d.name, LcVal::Str(v));
                        }
                    }
                }
                if let Some(choices) = &d.choices {
                    let v = ctx.lc_str(&d.name).unwrap_or_default();
                    if !choices.contains(&v) {
                        let m = format!(
                            "Argument \"{}\" provided value \"{}\" is not valid. Valid options are: {}",
                            d.name,
                            v,
                            crate::action::py_str_list(choices)
                        );
                        logger("launch.actions.declare_launch_argument").error(&m);
                        fail!("{}", m);
                    }
                }
                Ok(vec![])
            }
            Kind::SetLaunchConfig { name, value } => {
                let n = perform(ctx, name)?;
                let v = perform(ctx, value)?;
                ctx.lc_set(&n, LcVal::Str(v));
                Ok(vec![])
            }
            Kind::UnsetLaunchConfig { name } => {
                let n = perform(ctx, name)?;
                ctx.lc.remove(&n);
                Ok(vec![])
            }
            Kind::PushLC => {
                ctx.push_lc();
                Ok(vec![])
            }
            Kind::PopLC => {
                ctx.pop_lc()?;
                Ok(vec![])
            }
            Kind::ResetLC(None) => {
                ctx.lc.clear();
                Ok(vec![])
            }
            Kind::ResetLC(Some(keep)) => {
                let mut vals = vec![];
                for (k, v) in keep {
                    vals.push((perform(ctx, k)?, perform(ctx, v)?));
                }
                ctx.lc.clear();
                for (k, v) in vals {
                    ctx.lc_set(&k, LcVal::Str(v));
                }
                Ok(vec![])
            }
            Kind::RestoreLC(saved) => {
                ctx.lc = saved.clone();
                Ok(vec![])
            }
            Kind::PushEnv => {
                ctx.push_env();
                Ok(vec![])
            }
            Kind::PopEnv => {
                ctx.pop_env()?;
                Ok(vec![])
            }
            Kind::ResetEnv => {
                ctx.reset_env();
                Ok(vec![])
            }
            Kind::ReplaceEnv(env) => {
                let mut new = crate::context::Env::new();
                for (k, v) in env {
                    new.insert(perform(ctx, k)?, perform(ctx, v)?);
                }
                ctx.env = new;
                Ok(vec![])
            }
            Kind::SetEnv { name, value } => {
                let n = perform(ctx, name)?;
                let v = perform(ctx, value)?;
                ctx.env.insert(n, v);
                Ok(vec![])
            }
            Kind::UnsetEnv { name } => {
                let n = perform(ctx, name)?;
                ctx.env.remove(&n);
                Ok(vec![])
            }
            Kind::AppendEnv { name, value, prepend, separator } => {
                let n = perform(ctx, name)?;
                let v = perform(ctx, value)?;
                let p = perform_bool(ctx, prepend)?;
                let sep = perform(ctx, separator)?;
                let nv = match ctx.env.get(&n) {
                    Some(old) if p => format!("{v}{sep}{old}"),
                    Some(old) => format!("{old}{sep}{v}"),
                    None => v,
                };
                ctx.env.insert(n, nv);
                Ok(vec![])
            }
            Kind::Group(g) => Ok(group_sub_entities(g)),
            Kind::Include(i) => self.execute_include(i),
            Kind::Log { msg, level, .. } => {
                use crate::logging::Level;
                const NAMES: [&str; 8] = ["CRITICAL", "FATAL", "ERROR", "WARN", "WARNING", "INFO", "DEBUG", "NOTSET"];
                let l = perform(ctx, level)?.to_uppercase();
                let level = match l.as_str() {
                    "CRITICAL" | "FATAL" => Some(Level::Critical),
                    "ERROR" => Some(Level::Error),
                    "WARN" | "WARNING" => Some(Level::Warning),
                    "INFO" => Some(Level::Info),
                    "DEBUG" => Some(Level::Debug),
                    "NOTSET" => None, // below every threshold
                    _ => {
                        let names: Vec<String> = NAMES.iter().map(|n| n.to_string()).collect();
                        let m = format!("Invalid log level '{l}', expected: dict_keys({})", py_str_list(&names));
                        // str(KeyError(m))
                        fail!("{}", crate::val::Val::Str(m).py_repr());
                    }
                };
                let m = perform(ctx, msg)?;
                if let Some(level) = level {
                    logger("launch.user").log(level, &m);
                }
                Ok(vec![])
            }
            Kind::ForEach { values, body, index } => {
                let v = perform(ctx, values)?;
                let (body, index) = (body.clone(), index.clone());
                for_each(&v, |vars| {
                    let mut out = vec![opaque(|ex| {
                        ex.ctx.push_locals();
                        Ok(vec![])
                    })];
                    let vars: Vec<(String, String)> = vars.iter().map(|(k, v)| (crate::subst::loop_var_local(&index.clone().unwrap_or_else(|| k.py_str())), v.py_str())).collect();
                    out.push(opaque(move |ex| {
                        for (k, v) in &vars {
                            ex.ctx.extend_locals(k, LocalVal::Str(v.clone()));
                        }
                        Ok(vec![])
                    }));
                    out.extend(body()?);
                    out.push(opaque(|ex| {
                        ex.ctx.pop_locals();
                        Ok(vec![])
                    }));
                    Ok(out)
                })
            }
            Kind::ForLoop { len, name, body } => {
                let v = perform(ctx, len)?;
                let Some(n) = crate::subst::py_int(&v) else {
                    fail!("invalid literal for int() with base 10: {}", crate::val::Val::Str(v).py_repr());
                };
                logger("launch.actions.for_loop").debug(&format!("for-loop length={n}"));
                let values = (0..n).map(|i| format!("{{i: {i}}}")).collect::<Vec<_>>().join(";");
                logger("launch.actions.for_loop").debug(&format!("input_values={values}"));
                Ok(vec![act(Kind::ForEach { values: text(values), body: body.clone(), index: Some(name.clone()) })])
            }
            Kind::EmitEvent(ev) => {
                self.emit(ev.clone());
                Ok(vec![])
            }
            Kind::Shutdown { reason } => {
                if let Some(LocalVal::Event(ev)) = ctx.local("event")
                    && let Event::ProcessExited(p, _) = &*ev
                {
                    // a plain logging.getLogger('launch'): without handlers when
                    // --log-file-name gives the launch service another name
                    let l = crate::logging::service_logger();
                    if l.name == "launch" {
                        l.info(&format!("process[{}] was required: shutting down launched system", p.name));
                    }
                }
                let r = perform(ctx, reason)?;
                self.emit(Rc::new(Event::Shutdown { reason: r, due_to_sigint: false }));
                Ok(vec![])
            }
            Kind::Timer(_) => self.execute_timer(a),
            Kind::RegisterEventHandler(h) => {
                self.register_handler(h.clone());
                Ok(vec![])
            }
            Kind::UnregisterEventHandler(h) => {
                self.unregister_handler(h)?;
                Ok(vec![])
            }
            Kind::Opaque(OpaqueFn::Native(f)) => {
                let f = f.clone();
                f(self)
            }
            Kind::Opaque(OpaqueFn::Py { function, args, kwargs }) => crate::python::call_opaque(self, function, args.as_ref(), kwargs.as_ref()),
            Kind::Exec(_) => self.execute_exec(a),
            Kind::LoadComposableNodes { nodes, target } => self.execute_load_nodes(nodes, target),
            Kind::LifecycleTransition { node_names, transition_ids } => self.execute_lifecycle_transition(node_names, transition_ids),
            Kind::PushRosNamespace(ns) => {
                let pushed = perform(ctx, ns)?;
                let prev = ctx.lc_str("ros_namespace");
                let nsv = crate::ros::make_namespace_absolute(crate::ros::prefix_namespace(prev.as_deref(), Some(&pushed))).unwrap_or_default();
                if crate::ros::validate_namespace(&nsv).is_err() {
                    fail!(
                        "The resulting namespace is invalid: [previous_namespace='{}', pushed_namespace='{}']",
                        prev.as_deref().unwrap_or("None"),
                        pushed
                    );
                }
                ctx.lc_set("ros_namespace", LcVal::Str(nsv));
                Ok(vec![])
            }
            Kind::SetParameter { name, value } => {
                let d = crate::params::evaluate_dict(ctx, &[(name.clone(), value.clone())])?;
                let list = match ctx.lc_get("global_params") {
                    Some(LcVal::Params(p)) => p.clone(),
                    _ => Rc::new(RefCell::new(vec![])),
                };
                for (k, v) in d {
                    list.borrow_mut().push(GlobalParam::Value(k, v));
                }
                ctx.lc_set("global_params", LcVal::Params(list));
                Ok(vec![])
            }
            Kind::SetParametersFromFile(f) => {
                let f = perform(ctx, f)?;
                let list = match ctx.lc_get("global_params") {
                    Some(LcVal::Params(p)) => p.clone(),
                    _ => Rc::new(RefCell::new(vec![])),
                };
                list.borrow_mut().push(GlobalParam::File(f));
                ctx.lc_set("global_params", LcVal::Params(list));
                Ok(vec![])
            }
            Kind::SetRemap { src, dst } => {
                let s = perform(ctx, src)?;
                let d = perform(ctx, dst)?;
                let list = match ctx.lc_get("ros_remaps") {
                    Some(LcVal::Remaps(p)) => p.clone(),
                    _ => Rc::new(RefCell::new(vec![])),
                };
                list.borrow_mut().push((s, d));
                ctx.lc_set("ros_remaps", LcVal::Remaps(list));
                Ok(vec![])
            }
            Kind::SetUseSimTime(v) => {
                let b = perform_bool(ctx, v)?;
                self.ensure_ros_adapter();
                if let Some(r) = &self.ros {
                    r.set_use_sim_time(b).map_err(LaunchError::msg)?;
                }
                Ok(vec![])
            }
            Kind::SetRosLogDir(d) => {
                let nd = perform(ctx, d)?;
                let cur = ctx.env.get("ROS_LOG_DIR").cloned().unwrap_or_else(|| {
                    let home = ctx.env.get("ROS_HOME").cloned().filter(|s| !s.is_empty()).unwrap_or_else(|| format!("{}/.ros", std::env::var("HOME").unwrap_or_default()));
                    format!("{home}/log")
                });
                let p = std::path::Path::new(&cur).join(nd);
                ctx.env.insert("ROS_LOG_DIR".into(), p.display().to_string());
                Ok(vec![])
            }
            Kind::Py => crate::python::execute_action(self, a),
        }
    }

    // ---- include
    pub fn load_source(ctx: &mut LaunchContext, src: &LaunchSource) -> Result<Rc<LaunchDescription>> {
        if src.expanded.borrow().is_none() {
            let p = perform(ctx, &src.location)?;
            *src.expanded.borrow_mut() = Some(p);
        }
        if let Some(d) = &src.preloaded {
            return Ok(d.clone());
        }
        if let Some(d) = src.loaded.borrow().as_ref() {
            return Ok(d.clone());
        }
        let path = src.expanded.borrow().clone().unwrap();
        let d = crate::cli::load_launch_file(&path, src.kind)?;
        *src.loaded.borrow_mut() = Some(d.clone());
        Ok(d)
    }

    fn execute_include(&mut self, i: &Include) -> Result<Vec<Entity>> {
        let ld = Self::load_source(&mut self.ctx, &i.source)?;
        let loc = i.source.expanded.borrow().clone().unwrap_or_default();
        let file = crate::ros::abspath(&loc);
        let dir = if std::path::Path::new(&file).exists() {
            std::path::Path::new(&file).parent().map(|p| p.display().to_string()).unwrap_or_default()
        } else {
            loc.clone()
        };
        // the including file's location is restored after the included entities
        self.ctx.push_locals();
        const LOCATION: [&str; 2] = ["current_launch_file_path", "current_launch_file_directory"];
        let previous = LOCATION.map(|k| self.ctx.local(k));
        self.ctx.extend_locals(LOCATION[0], LocalVal::Str(file));
        self.ctx.extend_locals(LOCATION[1], LocalVal::Str(dir));
        let mut my_names = vec![];
        for (n, _) in &i.launch_arguments {
            my_names.push(perform(&mut self.ctx, n)?);
        }
        let declared = crate::introspect::launch_arguments_with_includes(&ld, false);
        for (arg, ilds) in declared {
            let d = match &arg.kind {
                Kind::DeclareArg(d) => d,
                _ => continue,
            };
            if d.conditionally_included.get() || d.default.is_some() {
                continue;
            }
            let mut names = my_names.clone();
            for ild in &ilds {
                if let Kind::Include(inc) = &ild.kind {
                    names.extend(crate::introspect::try_arg_names_without_context(inc));
                }
            }
            if !names.contains(&d.name) {
                fail!(
                    "Included launch description missing required argument '{}' (description: '{}'), given: [{}]",
                    d.name,
                    d.description,
                    names.join(", ")
                );
            }
        }
        let mut out: Vec<Entity> = i
            .launch_arguments
            .iter()
            .map(|(n, v)| act(Kind::SetLaunchConfig { name: n.clone(), value: v.clone() }))
            .collect();
        out.push(Entity::Desc(ld));
        out.push(opaque(move |ex| {
            let mut locals = ex.ctx.locals_snapshot();
            locals.retain(|(k, _)| !LOCATION.contains(&k.as_str()));
            for (k, v) in LOCATION.iter().zip(&previous) {
                if let Some(v) = v {
                    locals.push((k.to_string(), v.clone()));
                }
            }
            ex.ctx.pop_locals();
            ex.ctx.set_locals(locals);
            Ok(vec![])
        }));
        Ok(out)
    }

    // ---- timers
    fn execute_timer(&mut self, a: &Rc<Action>) -> Result<Vec<Entity>> {
        let Kind::Timer(t) = &a.kind else { unreachable!() };
        let fut = self.new_future();
        t.state.borrow_mut().future = Some(fut);
        if t.state.borrow().canceled {
            self.complete_future(fut);
            return Ok(vec![]);
        }
        if !self.timer_handler_installed {
            self.register_handler(Rc::new(EventHandler::new(
                Matcher::TimerEvent,
                native(|ex, ev| match &**ev {
                    Event::TimerEvent(a) => ex.timer_handle(a),
                    _ => Ok(vec![]),
                }),
                "EventHandler",
            )));
            self.timer_handler_installed = true;
        }
        {
            let mut st = t.state.borrow_mut();
            st.saved_locals = self.ctx.locals_snapshot();
            st.saved_lc = self.ctx.lc.clone();
            st.saved_env = self.ctx.env.clone();
            st.started = true;
        }
        let period = perform_float(&mut self.ctx, &t.period)?;
        let id = self.new_id();
        self.timers.push(PendingTimer { id, at: Instant::now() + seconds(period), kind: TimerKind::Timer(a.clone()) });
        if perform_bool(&mut self.ctx, &t.cancel_on_shutdown)? {
            let a2 = a.clone();
            self.register_handler(Rc::new(EventHandler::new(
                Matcher::Shutdown,
                native(move |ex, _| {
                    ex.cancel_timer(&a2);
                    Ok(vec![])
                }),
                "EventHandler",
            )));
        }
        Ok(vec![])
    }

    fn timer_handle(&mut self, a: &Rc<Action>) -> Result<Vec<Entity>> {
        let Kind::Timer(t) = &a.kind else { return Ok(vec![]) };
        let (locals, lc, env) = {
            let st = t.state.borrow();
            (st.saved_locals.clone(), st.saved_lc.clone(), st.saved_env.clone())
        };
        self.ctx.set_locals(locals);
        let env = env.into_iter().map(|(k, v)| (text(k), text(v))).collect();
        let mut v = vec![act(Kind::PushEnv), act(Kind::PushLC), act(Kind::ReplaceEnv(env)), act(Kind::RestoreLC(lc))];
        v.extend(t.actions.iter().cloned());
        v.push(act(Kind::PopEnv));
        v.push(act(Kind::PopLC));
        Ok(v)
    }

    pub fn cancel_timer(&mut self, a: &Rc<Action>) {
        let Kind::Timer(t) = &a.kind else { return };
        let fut = {
            let mut st = t.state.borrow_mut();
            st.canceled = true;
            if st.done {
                return;
            }
            st.future
        };
        let before = self.timers.len();
        self.timers.retain(|p| !matches!(&p.kind, TimerKind::Timer(x) if Rc::ptr_eq(x, a)));
        if self.timers.len() != before {
            t.state.borrow_mut().done = true;
            if let Some(f) = fut {
                self.complete_future(f);
            }
        }
    }

    fn fire_due_timers(&mut self) -> bool {
        let now = Instant::now();
        let Some(i) = self.timers.iter().enumerate().filter(|(_, t)| t.at <= now).min_by_key(|(_, t)| (t.at, t.id)).map(|(i, _)| i) else {
            return false;
        };
        let t = self.timers.remove(i);
        match t.kind {
            TimerKind::Timer(a) => {
                let Kind::Timer(tm) = &a.kind else { return true };
                let (canceled, fut) = {
                    let mut st = tm.state.borrow_mut();
                    st.done = true;
                    (st.canceled, st.future)
                };
                if !canceled {
                    self.emit(Rc::new(Event::TimerEvent(a.clone())));
                }
                if let Some(f) = fut {
                    self.complete_future(f);
                }
            }
            TimerKind::Kill(a, pid) => {
                let x = a.exec().unwrap();
                let still = { let st = x.state.borrow(); st.running && st.pid == Some(pid) };
                if still {
                    let _ = crate::process::send_signal(pid, libc::SIGINT);
                }
            }
            TimerKind::Respawn(a) => {
                let x = a.exec().unwrap();
                let shutdown = {
                    let mut st = x.state.borrow_mut();
                    st.respawn_pending = None;
                    st.shutdown_done
                };
                if shutdown {
                    self.cleanup_process(&a);
                } else {
                    self.tasks.push_back(Task::Spawn(a.clone()));
                }
            }
        }
        true
    }

    // ---- processes
    fn execute_exec(&mut self, a: &Rc<Action>) -> Result<Vec<Entity>> {
        let x = a.exec().unwrap();
        let mut extra: Vec<Entity> = vec![];
        if let Some(n) = &x.node {
            // LifecycleNode / ComposableNodeContainer pre-work
            if !x.state.borrow().substitutions_performed {
                let ex = crate::ros::expand_node(&mut self.ctx, n)?;
                x.state.borrow_mut().substitutions_performed = true;
                x.cmd.borrow_mut().extend(ex.cmd_extension.into_iter().map(text));
                self.ctx.extend_locals("ros_specific_arguments", LocalVal::StrDict(ex.ros_specific.clone()));
            } else {
                let mut rs = vec![];
                let nn = n.final_node_name.borrow().clone().unwrap_or_default();
                if let Some(name) = &n.name {
                    let v = perform(&mut self.ctx, name)?;
                    rs.push(("name".to_string(), format!("__node:={v}")));
                }
                let _ = nn;
                if let Some(ns) = n.expanded_namespace.borrow().clone() {
                    rs.push(("ns".to_string(), format!("__ns:={ns}")));
                }
                self.ctx.extend_locals("ros_specific_arguments", LocalVal::StrDict(rs));
            }
            let node_name = n.final_node_name.borrow().clone().unwrap_or_default();
            if let Some(auto) = &n.lifecycle_autostart {
                if node_name.contains(crate::ros::UNSPECIFIED_NODE_NAME) {
                    fail!("node_name unexpectedly incomplete for lifecycle node");
                }
                self.setup_lifecycle_manager(a, &node_name)?;
                if perform_bool(&mut self.ctx, auto)? {
                    extra.push(act(Kind::LifecycleTransition {
                        node_names: vec![text(node_name.clone())],
                        transition_ids: vec![text("1"), text("3")],
                    }));
                }
            }
            if let Some(comp) = &n.composable {
                let mut valid = vec![];
                for c in comp {
                    let ok = match &c.condition {
                        None => true,
                        Some(cond) => cond.evaluate(&mut self.ctx)?,
                    };
                    if ok {
                        valid.push(c.clone());
                    }
                }
                if !valid.is_empty() {
                    extra.push(act(Kind::LoadComposableNodes { nodes: valid, target: LoadTarget::Container(a.clone()) }));
                }
            }
        }
        self.execute_local(a)?;
        if let Some(n) = &x.node {
            let node_name = n.final_node_name.borrow().clone().unwrap_or_default();
            if crate::ros::is_fully_specified(&node_name) {
                let c = self.ctx.node_names.entry(node_name.clone()).or_insert(0);
                *c += 1;
                if *c > 1 {
                    let name = x.state.borrow().final_name.clone().unwrap_or_default();
                    logger(&name).warning(&format!(
                        "there are now at least {} nodes with the name {} created within this launch context",
                        c, node_name
                    ));
                }
            }
        }
        // ComposableNodeContainer returns [LoadComposableNodes] after the node actions,
        // LifecycleNode returns its autostart transition.
        Ok(extra)
    }

    /// `ExecuteLocal.prepare` + `execute`.
    fn execute_local(&mut self, a: &Rc<Action>) -> Result<()> {
        let x = a.exec().unwrap();
        // prepare
        let cmd_subs = x.cmd.borrow().clone();
        let mut cmd = vec![];
        for c in &cmd_subs {
            cmd.push(perform(&mut self.ctx, c)?);
        }
        let apply_prefix;
        let prefix_subs: Subs;
        match &x.prefix {
            None => {
                let filter = perform(&mut self.ctx, &[Subst::LaunchConfig { name: text("launch-prefix-filter"), default: Some(text("")) }])?;
                let base = cmd.first().map(|c| c.rsplit('/').next().unwrap_or("").to_string()).unwrap_or_default();
                apply_prefix = match regex::Regex::new(&format!("^(?:{filter})")) {
                    Ok(re) => re.is_match(&base),
                    Err(e) => fail!("{}", e),
                };
                prefix_subs = vec![Subst::LaunchConfig { name: text("launch-prefix"), default: Some(text("")) }];
            }
            Some(p) => {
                apply_prefix = true;
                prefix_subs = p.clone();
            }
        }
        if apply_prefix {
            let p = perform(&mut self.ctx, &prefix_subs)?;
            let mut pre = crate::subst::shlex_split(&p).map_err(LaunchError::msg)?;
            pre.extend(cmd);
            cmd = pre;
        }
        let base_name = match &x.name {
            None => cmd.first().map(|c| c.rsplit('/').next().unwrap_or("").to_string()).unwrap_or_default(),
            Some(n) => perform(&mut self.ctx, n)?,
        };
        let counter = PROCESS_COUNTER.fetch_add(1, Ordering::SeqCst) + 1;
        let final_name = format!("{base_name}-{counter}");
        let cwd = match &x.cwd {
            Some(c) => Some(perform(&mut self.ctx, c)?),
            None => None,
        };
        let mut env: Env = BTreeMap::new();
        match &x.env {
            Some(pairs) => {
                for (k, v) in pairs {
                    let k = perform(&mut self.ctx, k)?;
                    let v = perform(&mut self.ctx, v)?;
                    env.insert(k, v);
                }
            }
            None => env = self.ctx.env.clone(),
        }
        if let Some(pairs) = &x.additional_env {
            for (k, v) in pairs {
                let k = perform(&mut self.ctx, k)?;
                let v = perform(&mut self.ctx, v)?;
                env.insert(k, v);
            }
        }
        let respawn = perform_bool(&mut self.ctx, &x.respawn)?;
        {
            let mut st = x.state.borrow_mut();
            st.final_name = Some(final_name.clone());
            st.final_cmd = cmd;
            st.final_cwd = cwd;
            st.final_env = env;
            st.respawn = respawn;
        }
        if x.state.borrow().executed {
            fail!("ExecuteLocal action '{}': executed more than once: {}", final_name, a.repr());
        }
        x.state.borrow_mut().executed = true;
        if self.ctx.is_shutdown {
            return Ok(());
        }
        // output configuration
        let override_out = self.ctx.env.get("OVERRIDE_LAUNCH_PROCESS_OUTPUT").cloned().or_else(|| std::env::var("OVERRIDE_LAUNCH_PROCESS_OUTPUT").ok());
        let output = match (&override_out, &x.output) {
            (Some(o), _) => crate::logging::normalize_output(o)?,
            (None, Output::Subs(s)) => {
                let o = perform(&mut self.ctx, s)?;
                crate::logging::normalize_output(&o)?
            }
            (None, Output::Dict(d)) => crate::logging::normalize_output_dict(d)?,
        };
        if [&output.both, &output.stdout, &output.stderr].iter().any(|d| d.iter().any(|x| x == "log")) {
            crate::logging::touch_file("launch.log");
        }
        let proc_name = self.proc_name(a);
        for (dests, suffix) in [(&output.both, ""), (&output.stdout, "-stdout"), (&output.stderr, "-stderr")] {
            if dests.iter().any(|d| d == "own_log") {
                crate::logging::touch_file(&format!("{proc_name}{suffix}.log"));
            }
        }
        // event handlers (each prepended, like the Python list order)
        let a1 = a.clone();
        let h_shutdown_proc = Rc::new(EventHandler::new(
            Matcher::ShutdownProcess,
            native(move |ex, ev| {
                if let Event::ShutdownProcess(m) = &**ev
                    && ex.proc_matches(m, &a1)?
                {
                    return ex.shutdown_process(&a1, true);
                }
                Ok(vec![])
            }),
            "EventHandler",
        ));
        let a2 = a.clone();
        let h_signal = Rc::new(EventHandler::new(
            Matcher::SignalProcess,
            native(move |ex, ev| {
                if let Event::SignalProcess(m, sig) = &**ev
                    && ex.proc_matches(m, &a2)?
                {
                    ex.signal_process(&a2, *sig)?;
                }
                Ok(vec![])
            }),
            "EventHandler",
        ));
        let a3 = a.clone();
        let h_io = Rc::new(EventHandler::new(
            Matcher::ProcessIO(TargetMatcher::Action(a.clone())),
            native(move |ex, ev| {
                match &**ev {
                    Event::ProcessStdout(_, d) => ex.on_output(&a3, false, d),
                    Event::ProcessStderr(_, d) => ex.on_output(&a3, true, d),
                    Event::ProcessStdin(..) => {
                        logger(&ex.proc_name(&a3)).warning("in ExecuteProcess().__on_process_stdin_event()");
                    }
                    _ => {}
                }
                Ok(vec![])
            }),
            "OnProcessIO",
        ));
        let a4 = a.clone();
        let h_shutdown = Rc::new(EventHandler::new(
            Matcher::Shutdown,
            native(move |ex, ev| {
                let due = matches!(&**ev, Event::Shutdown { due_to_sigint: true, .. });
                let send = !due || ex.ctx.noninteractive;
                ex.shutdown_process(&a4, send)
            }),
            "OnShutdown",
        ));
        let on_exit_body = match &x.on_exit {
            OnExit::None => Body::Entities(vec![]),
            OnExit::Entities(e) => Body::Entities(e.clone()),
            OnExit::Py(p) => Body::Py(p.clone()),
        };
        let h_exit = Rc::new(EventHandler::new(Matcher::ProcessExit(TargetMatcher::Action(a.clone())), on_exit_body, "OnProcessExit"));
        let a6 = a.clone();
        let h_flush = Rc::new(EventHandler::new(
            Matcher::ProcessExit(TargetMatcher::Action(a.clone())),
            native(move |ex, _| {
                ex.flush_buffers(&a6);
                Ok(vec![])
            }),
            "OnProcessExit",
        ));
        for h in [h_shutdown_proc, h_signal, h_io, h_shutdown, h_exit, h_flush] {
            self.register_handler(h);
        }
        let fut = self.new_future();
        {
            let mut st = x.state.borrow_mut();
            st.completed_future = Some(fut);
            st.shutdown_future = true;
            st.output = output;
        }
        self.tasks.push_back(Task::Spawn(a.clone()));
        Ok(())
    }

    fn proc_name(&self, a: &Rc<Action>) -> String {
        a.exec().and_then(|x| x.state.borrow().final_name.clone()).unwrap_or_default()
    }

    fn proc_info(&self, a: &Rc<Action>) -> ProcInfo {
        let x = a.exec().unwrap();
        let st = x.state.borrow();
        ProcInfo {
            action: a.clone(),
            name: st.final_name.clone().unwrap_or_default(),
            cmd: st.final_cmd.clone(),
            cwd: st.final_cwd.clone(),
            env: st.final_env.clone(),
            pid: st.pid.unwrap_or(0),
        }
    }

    fn proc_matches(&self, m: &ProcMatcher, a: &Rc<Action>) -> Result<bool> {
        let x = a.exec().unwrap();
        let st = x.state.borrow();
        Ok(match m {
            ProcMatcher::All => true,
            ProcMatcher::Action(id) => Rc::as_ptr(a) as usize == *id,
            ProcMatcher::Name(n) => st.final_name.as_deref() == Some(n.as_str()),
            ProcMatcher::Pid(p) => st.pid == Some(*p),
            ProcMatcher::Executable(e) => st.final_cmd.first().is_some_and(|c| c == e),
            ProcMatcher::Py(p) => {
                drop(st);
                crate::python::call_action_matcher(p, a)?
            }
        })
    }

    fn spawn_process(&mut self, a: &Rc<Action>) {
        let x = a.exec().unwrap();
        let (cmd, cwd, env, name, log_cmd) = {
            let st = x.state.borrow();
            (st.final_cmd.clone(), st.final_cwd.clone(), st.final_env.clone(), st.final_name.clone().unwrap_or_default(), x.log_cmd)
        };
        let log = logger(&name);
        if log_cmd {
            let joined: Vec<&str> = cmd.iter().map(|s| s.as_str()).filter(|p| !p.trim().is_empty()).collect();
            log.info(&format!(
                "process details: cmd='{}', cwd='{}', custom_env?={}",
                joined.join(" "),
                cwd.as_deref().unwrap_or("None"),
                "True"
            ));
        }
        let mut emulate_tty = x.emulate_tty;
        if let Some(v) = self.ctx.lc_str("emulate_tty") {
            match crate::action::evaluate_condition_expression(&mut self.ctx, &text(v)) {
                Ok(b) => emulate_tty = b,
                Err(e) => {
                    log.error(&format!("exception occurred while executing process:\n{e}"));
                    self.cleanup_process(a);
                    return;
                }
            }
        }
        let proc_id = self.new_id();
        let r = crate::process::spawn(
            SpawnSpec { cmd: &cmd, cwd: cwd.as_deref(), env: &env, shell: x.shell, emulate_tty },
            proc_id,
            self.tx.clone(),
        );
        match r {
            Err(e) => {
                let exe = cmd.first().cloned().unwrap_or_default();
                let msg = match e.kind() {
                    std::io::ErrorKind::NotFound => format!("[Errno 2] No such file or directory: '{exe}'"),
                    std::io::ErrorKind::PermissionDenied => format!("[Errno 13] Permission denied: '{exe}'"),
                    _ => e.to_string(),
                };
                log.error(&format!(
                    "exception occurred while executing process:\nTraceback (most recent call last):\n{}: {msg}\n",
                    if e.kind() == std::io::ErrorKind::NotFound { "FileNotFoundError" } else { "OSError" }
                ));
                self.cleanup_process(a);
            }
            Ok(sp) => {
                log.info(&format!("process started with pid [{}]", sp.pid));
                {
                    let mut st = x.state.borrow_mut();
                    st.pid = Some(sp.pid);
                    st.proc_id = Some(proc_id);
                    st.running = true;
                    st.returncode = None;
                    st.stdin = sp.stdin;
                }
                self.procs.insert(proc_id, a.clone());
                let info = self.proc_info(a);
                self.emit(Rc::new(Event::ProcessStarted(info)));
            }
        }
    }

    fn on_exited(&mut self, proc: usize, code: i32) {
        let Some(a) = self.procs.remove(&proc) else { return };
        let x = a.exec().unwrap();
        let (pid, cmd) = {
            let mut st = x.state.borrow_mut();
            st.returncode = Some(code);
            (st.pid.unwrap_or(0), st.final_cmd.clone())
        };
        let name = self.proc_name(&a);
        let log = logger(&name);
        if code == 0 {
            log.info(&format!("process has finished cleanly [pid {pid}]"));
        } else {
            let joined: Vec<&str> = cmd.iter().map(|s| s.as_str()).filter(|p| !p.trim().is_empty()).collect();
            log.error(&format!("process has died [pid {pid}, exit code {code}, cmd '{}'].", joined.join(" ")));
        }
        let info = self.proc_info(&a);
        self.emit(Rc::new(Event::ProcessExited(info, code)));
        let (respawn, delay) = {
            let mut st = x.state.borrow_mut();
            let ok = !self.ctx.is_shutdown
                && st.shutdown_future
                && !st.shutdown_done
                && st.respawn
                && (x.respawn_max_retries < 0 || st.respawn_retries < x.respawn_max_retries);
            if ok {
                st.respawn_retries += 1;
            }
            (ok, x.respawn_delay)
        };
        if respawn {
            match delay {
                Some(d) if d > 0.0 => {
                    let id = self.new_id();
                    x.state.borrow_mut().respawn_pending = Some(id);
                    self.timers.push(PendingTimer { id, at: Instant::now() + seconds(d), kind: TimerKind::Respawn(a.clone()) });
                }
                _ => self.tasks.push_back(Task::Spawn(a.clone())),
            }
            return;
        }
        self.cleanup_process(&a);
    }

    fn cleanup_process(&mut self, a: &Rc<Action>) {
        let x = a.exec().unwrap();
        let (t1, t2, fut) = {
            let mut st = x.state.borrow_mut();
            st.running = false;
            st.stdin = None;
            if st.completed {
                return;
            }
            st.completed = true;
            (st.sigterm_timer.take(), st.sigkill_timer.take(), st.completed_future)
        };
        if let Some(t) = t1 {
            self.cancel_timer(&t);
        }
        if let Some(t) = t2 {
            self.cancel_timer(&t);
        }
        if let Some(f) = fut {
            self.complete_future(f);
        }
    }

    /// `ExecuteLocal._shutdown_process`.
    pub fn shutdown_process(&mut self, a: &Rc<Action>, send_sigint: bool) -> Result<Vec<Entity>> {
        let x = a.exec().unwrap();
        {
            let mut st = x.state.borrow_mut();
            if !st.shutdown_future || st.shutdown_done {
                return Ok(vec![]);
            }
            if st.completed_future.is_none() || st.completed {
                st.shutdown_done = true;
                return Ok(vec![]);
            }
            if st.pid.is_none() {
                drop(st);
                let a2 = a.clone();
                self.register_handler(Rc::new(EventHandler::new(
                    Matcher::ProcessStart(TargetMatcher::Any),
                    native(move |ex, _| ex.shutdown_process(&a2, send_sigint)),
                    "OnProcessStart",
                )));
                return Ok(vec![]);
            }
            st.shutdown_done = true;
            if let Some(id) = st.respawn_pending.take() {
                drop(st);
                self.timers.retain(|t| t.id != id);
                self.tasks.push_back(Task::Cleanup(a.clone()));
            }
        }
        let name = self.proc_name(a);
        self.ctx.extend_locals("process_name", LocalVal::Str(name));
        let base = "process[{}] failed to terminate '{}' seconds after receiving '{}', escalating to '{}'";
        let sigterm_timeout = x.sigterm_timeout.clone();
        let mut expr: Subs = text("float(");
        expr.extend(x.sigterm_timeout.iter().cloned());
        expr.push(Subst::Text(") + float(".into()));
        expr.extend(x.sigkill_timeout.iter().cloned());
        expr.push(Subst::Text(")".into()));
        let sigkill_timeout: Subs = vec![Subst::PythonExpr { expr, modules: text("math") }];
        let printer = |timeout: Subs, from: &'static str, to: &'static str| {
            opaque(move |ex| {
                let pn = ex.ctx.local_str("process_name").unwrap_or_default();
                let t = perform(&mut ex.ctx, &timeout)?;
                let m = base.replacen("{}", &pn, 1).replacen("{}", &t, 1).replacen("{}", from, 1).replacen("{}", to, 1);
                logger(&ex.proc_name_by_local(&pn)).error(&m);
                Ok(vec![])
            })
        };
        let id = Rc::as_ptr(a) as usize;
        let sigterm = Action::new(Kind::Timer(Timer {
            period: Typed::Subs(sigterm_timeout.clone()),
            actions: vec![
                printer(sigterm_timeout.clone(), "SIGINT", "SIGTERM"),
                act(Kind::EmitEvent(Rc::new(Event::SignalProcess(ProcMatcher::Action(id), libc::SIGTERM)))),
            ],
            cancel_on_shutdown: Typed::Lit(Val::Bool(false)),
            state: Default::default(),
        }));
        let sigkill = Action::new(Kind::Timer(Timer {
            period: Typed::Subs(sigkill_timeout.clone()),
            actions: vec![
                printer(sigkill_timeout, "SIGTERM", "SIGKILL"),
                act(Kind::EmitEvent(Rc::new(Event::SignalProcess(ProcMatcher::Action(id), libc::SIGKILL)))),
            ],
            cancel_on_shutdown: Typed::Lit(Val::Bool(false)),
            state: Default::default(),
        }));
        {
            let mut st = x.state.borrow_mut();
            st.sigterm_timer = Some(sigterm.clone());
            st.sigkill_timer = Some(sigkill.clone());
        }
        let mut v = vec![Entity::Action(sigterm), Entity::Action(sigkill)];
        if send_sigint {
            v.push(act(Kind::EmitEvent(Rc::new(Event::SignalProcess(ProcMatcher::Action(id), libc::SIGINT)))));
        }
        Ok(v)
    }

    fn proc_name_by_local(&self, pn: &str) -> String {
        // the printer logs with the action's logger, named after the process
        pn.to_string()
    }

    fn signal_process(&mut self, a: &Rc<Action>, sig: i32) -> Result<()> {
        let x = a.exec().unwrap();
        let (name, pid, running) = {
            let st = x.state.borrow();
            (st.final_name.clone(), st.pid, st.running)
        };
        let Some(name) = name else { fail!("Signal event received before execution.") };
        let Some(pid) = pid else { fail!("Signal event received before subprocess transport available.") };
        let log = logger(&name);
        if !running {
            log.debug(&format!("signal '{}' not set to '{}' because it is already closing", crate::process::signal_name(sig), name));
            return Ok(());
        }
        log.info(&format!("sending signal '{}' to process[{}]", crate::process::signal_name(sig), name));
        if sig == libc::SIGINT && self.sigint_received {
            // After ctrl-c the whole process group already got SIGINT. Python
            // launch's own SIGINT reaches the children milliseconds later, when
            // most have exited; an immediate second SIGINT would instead hit
            // nodes mid-shutdown (rclcpp has restored SIG_DFL) and kill them.
            let id = self.new_id();
            self.timers.push(PendingTimer { id, at: Instant::now() + sigint_delay(), kind: TimerKind::Kill(a.clone(), pid) });
            return Ok(());
        }
        if crate::process::send_signal(pid, sig).is_err() {
            log.debug(&format!("signal '{}' not sent to '{}' because it has closed already", crate::process::signal_name(sig), name));
        }
        Ok(())
    }

    fn format_line(x: &Exec, name: &str, line: &str) -> String {
        x.output_format.replace("{this.process_description.final_name}", name).replace("{this.name}", name).replace("{line}", line)
    }

    /// `ExecuteLocal.__on_process_output` (line buffering per stream).
    fn on_output(&mut self, a: &Rc<Action>, stderr: bool, data: &[u8]) {
        let x = a.exec().unwrap();
        let name = self.proc_name(a);
        let text = String::from_utf8_lossy(data).into_owned();
        let cfg = x.state.borrow().output.clone();
        let mut lines = vec![];
        {
            let mut st = x.state.borrow_mut();
            if x.cached_output {
                if stderr {
                    st.stderr_cache.push_str(&text);
                } else {
                    st.stdout_cache.push_str(&text);
                }
            }
            if st.buffers_closed {
                lines.push(text.clone());
            } else {
                let buf = if stderr { &mut st.stderr_buf } else { &mut st.stdout_buf };
                buf.push_str(&text);
                while let Some(i) = buf.find('\n') {
                    let l: String = buf.drain(..=i).collect();
                    lines.push(l[..l.len() - 1].to_string());
                }
            }
        }
        for l in lines {
            crate::logging::output_line(&name, stderr, &cfg, &Self::format_line(x, &name, &l));
        }
    }

    fn flush_buffers(&mut self, a: &Rc<Action>) {
        let x = a.exec().unwrap();
        let name = self.proc_name(a);
        let cfg = x.state.borrow().output.clone();
        let (o, e) = {
            let mut st = x.state.borrow_mut();
            let o = std::mem::take(&mut st.stdout_buf);
            let e = std::mem::take(&mut st.stderr_buf);
            if !st.shutdown_future || st.shutdown_done {
                st.buffers_closed = true;
            }
            (o, e)
        };
        if !o.is_empty() {
            crate::logging::output_line(&name, false, &cfg, &Self::format_line(x, &name, &o));
        }
        if !e.is_empty() {
            crate::logging::output_line(&name, true, &cfg, &Self::format_line(x, &name, &e));
        }
    }

    // ---- launch_ros: composition and lifecycle
    fn execute_load_nodes(&mut self, nodes: &[ComposableNode], target: &LoadTarget) -> Result<Vec<Entity>> {
        let container = match target {
            LoadTarget::Container(c) => match c.exec().and_then(|x| x.node.as_ref()).and_then(|n| n.final_node_name.borrow().clone()) {
                Some(n) => n,
                None => fail!("cannot access 'node_name' before executing action"),
            },
            LoadTarget::Subs(s) => perform(&mut self.ctx, s)?,
        };
        self.ensure_ros_adapter();
        if let Some(ros) = &self.ros {
            ros.create_client(&format!("{container}/_container/load_node"), "composition_interfaces/srv/LoadNode").map_err(LaunchError::msg)?;
        }
        let mut requests = vec![];
        let mut autostart: Vec<Entity> = vec![];
        for n in nodes {
            let req = crate::ros::load_request(&mut self.ctx, n)?;
            if let Some(auto) = &n.lifecycle_autostart
                && perform_bool(&mut self.ctx, auto)?
            {
                let Some(r) = &req else { fail!("'NoneType' object has no attribute 'node_namespace'") };
                let sep = match r.node_namespace.chars().last() {
                    Some('/') => "",
                    Some(_) => "/",
                    None => fail!("string index out of range"),
                };
                let mut full = format!("{}{sep}{}", r.node_namespace, r.node_name);
                if !full.starts_with('/') {
                    full = format!("/{full}");
                }
                logger("launch_ros.actions.load_composable_nodes").info(&format!("Autostart enabled for requested lifecycle node {full}"));
                // like launch_ros, for the node's bare name (without namespace)
                let name = r.node_name.clone();
                self.setup_lifecycle_manager(&Action::new(Kind::Opaque(OpaqueFn::Native(Rc::new(|_| Ok(vec![]))))), &name)?;
                autostart.push(act(Kind::LifecycleTransition { node_names: vec![text(full)], transition_ids: vec![text("1"), text("3")] }));
            }
            if let Some(r) = req {
                requests.push(r);
            }
        }
        if !requests.is_empty() {
            let fut = self.new_future();
            let Some(ros) = self.ros.clone() else {
                logger("launch_ros.actions.load_composable_nodes").error("no ROS middleware available to load composable nodes");
                self.complete_future(fut);
                return Ok(autostart);
            };
            let tx = self.tx.clone();
            let flag = self.shutdown_flag.clone();
            let service = format!("{container}/_container/load_node");
            std::thread::spawn(move || {
                let mut log = vec![];
                for req in requests {
                    match ros.load_node(&service, &req, &flag) {
                        Ok(resp) => {
                            let node_name = if resp.full_node_name.is_empty() { req.node_name.clone() } else { resp.full_node_name.clone() };
                            if resp.success {
                                log.push(format!("I{}\u{1}{}\u{1}{}", node_name, resp.full_node_name, container));
                            } else {
                                log.push(format!(
                                    "EFailed to load node '{}' of type '{}' in container '{}': {}",
                                    node_name, req.plugin_name, container, resp.error_message
                                ));
                            }
                        }
                        // rclpy: the adapter destroyed the node while
                        // `wait_for_service` polled it (InvalidHandle). If the
                        // wait times out first, Python abandons it instead.
                        Err(e) if e == crate::ros::CANCELLED_WAITING_FOR_SERVICE => {
                            log.push(format!("X{}", crate::ros::DESTROYED_NODE_ERROR));
                            break;
                        }
                        Err(e) if e == "cancelled" => {
                            log.push(format!("WAbandoning wait for the '{service}' service response, due to shutdown."));
                            break;
                        }
                        Err(e) => {
                            log.push(format!("E{e}"));
                            break;
                        }
                    }
                    // report each load as it completes
                    let _ = tx.send(Ext::Done { future: 0, result: Ok(log.join("\u{2}")) });
                    log.clear();
                }
                let _ = tx.send(Ext::Done { future: fut, result: Ok(log.join("\u{2}")) });
            });
        }
        Ok(autostart)
    }

    fn on_done(&mut self, future: usize, result: std::result::Result<String, String>) {
        match result {
            Ok(s) => {
                for entry in s.split('\u{2}').filter(|e| !e.is_empty()) {
                    let (k, m) = entry.split_at(1);
                    let l = logger("launch_ros.actions.load_composable_nodes");
                    match k {
                        "I" => {
                            let parts: Vec<&str> = m.split('\u{1}').collect();
                            let (node_name, full, container) = (parts[0], parts[1], parts[2]);
                            let c = self.ctx.node_names.entry(node_name.to_string()).or_insert(0);
                            *c += 1;
                            if *c > 1 {
                                logger(container).warning(&format!(
                                    "there are now at least {} nodes with the name {} created within this launch context",
                                    c, node_name
                                ));
                            }
                            l.info(&format!("Loaded node '{full}' in container '{container}'"));
                        }
                        "W" => l.warning(m),
                        "E" => l.error(m),
                        "L" => logger("launch_ros.utilities.lifecycle_event_manager").error(m),
                        "X" => self.on_exception(LaunchError::msg(m)),
                        "w" => logger("launch_ros.utilities.lifecycle_event_manager").warning(m),
                        // an exception from an executor future (asyncio.wait)
                        _ => {}
                    }
                }
            }
            Err(e) => {
                logger("launch").error(&e);
            }
        }
        if future != 0 {
            self.complete_future(future);
        }
    }

    /// launch_ros `get_ros_adapter`: the first action that needs the ROS
    /// node starts the adapter, which registers an OnShutdown handler that
    /// shuts it down. `ROSAdapter.shutdown()` raises when the adapter is no
    /// longer running, so a second Shutdown event (e.g. a required process
    /// exiting after ctrl-c) makes Python launch report "Caught exception in
    /// launch ... Cannot shutdown a ROS adapter that is not running" and exit
    /// 1. Reproduced here.
    fn ensure_ros_adapter(&mut self) {
        if self.ros_adapter_running.is_some() {
            return;
        }
        self.ros_adapter_running = Some(true);
        self.register_handler(Rc::new(EventHandler::new(
            Matcher::Shutdown,
            native(|ex, _| {
                if ex.ros_adapter_running == Some(true) {
                    ex.ros_adapter_running = Some(false);
                    Ok(vec![])
                } else {
                    Err(LaunchError::msg("Cannot shutdown a ROS adapter that is not running"))
                }
            }),
            "OnShutdown",
        )));
    }

    fn setup_lifecycle_manager(&mut self, a: &Rc<Action>, node_name: &str) -> Result<()> {
        self.ensure_ros_adapter();
        self.lifecycle_nodes.insert(node_name.to_string(), a.clone());
        if let Some(ros) = self.ros.clone() {
            let tx = self.tx.clone();
            let n = node_name.to_string();
            // relative to launch_ros' own node, which is in the root namespace
            let abs = format!("/{}", node_name.trim_start_matches('/'));
            let topic = format!("{abs}/transition_event");
            ros.subscribe_transition_events(
                &topic,
                Box::new(move |tid, tl, sid, sl, gid, gl, ts| {
                    let _ = tx.send(Ext::Transition {
                        node: n.clone(),
                        transition_id: tid,
                        transition: tl,
                        start_id: sid,
                        start: sl,
                        goal_id: gid,
                        goal: gl,
                        timestamp: ts,
                    });
                }),
            )
            .map_err(LaunchError::msg)?;
            ros.create_client(&format!("{abs}/change_state"), "lifecycle_msgs/srv/ChangeState").map_err(LaunchError::msg)?;
        }
        let a2 = a.clone();
        let nn = node_name.to_string();
        self.register_handler(Rc::new(EventHandler::new(
            Matcher::ChangeState,
            native(move |ex, ev| {
                let Event::ChangeState { node_matcher, transition_id } = &**ev else { return Ok(vec![]) };
                let m = match node_matcher {
                    NodeMatcher::Name(n) => {
                        let n = if n.starts_with('/') { n.clone() } else { format!("/{n}") };
                        n == nn
                    }
                    NodeMatcher::Action(id) => *id == Rc::as_ptr(&a2) as usize,
                    NodeMatcher::Py(p) => crate::python::call_action_matcher(p, &a2)?,
                };
                if m {
                    ex.call_change_state(&nn, *transition_id);
                }
                Ok(vec![])
            }),
            "EventHandler",
        )));
        Ok(())
    }

    fn call_change_state(&mut self, node_name: &str, tid: u8) {
        let fut = self.new_future();
        let Some(ros) = self.ros.clone() else {
            logger("launch_ros.utilities.lifecycle_event_manager").error("no ROS middleware available for lifecycle transitions");
            self.complete_future(fut);
            return;
        };
        let tx = self.tx.clone();
        let flag = self.shutdown_flag.clone();
        let service = format!("{node_name}/change_state");
        let nn = node_name.to_string();
        std::thread::spawn(move || {
            let msg = match ros.change_state(&service, tid, &flag) {
                Ok(true) => String::new(),
                Ok(false) => format!(
                    "LFailed to make transition '{}' for LifecycleNode '{}'",
                    crate::ros::transition_name(tid).unwrap_or("?"),
                    nn
                ),
                Err(e) if e == crate::ros::CANCELLED_WAITING_FOR_SERVICE => format!("X{}", crate::ros::DESTROYED_NODE_ERROR),
                Err(e) if e == "cancelled" => format!("wAbandoning wait for the '{service}' service response, due to shutdown."),
                Err(e) => format!("L{e}"),
            };
            let _ = tx.send(Ext::Done { future: fut, result: Ok(msg) });
        });
    }

    fn execute_lifecycle_transition(&mut self, names: &[Subs], ids: &[Subs]) -> Result<Vec<Entity>> {
        if ids.is_empty() {
            fail!("No transition_ids provided.");
        }
        if names.is_empty() {
            fail!("No lifecycle_node_names provided.");
        }
        let mut node_names = vec![];
        for n in names {
            node_names.push(perform(&mut self.ctx, n)?);
        }
        let mut tids: Vec<u8> = vec![];
        for t in ids {
            let s = perform(&mut self.ctx, t)?;
            match s.trim().parse::<u8>() {
                Ok(v) => tids.push(v),
                Err(_) => fail!("expected integer for lifecycle transition, got {}", s),
            }
        }
        for t in &tids {
            if crate::ros::transition_name(*t).is_none() {
                fail!("given transition_id of '{}', expected one of {{...}}", t);
            }
        }
        let emit = |name: &str, tid: u8| act(Kind::EmitEvent(Rc::new(Event::ChangeState { node_matcher: NodeMatcher::Name(name.to_string()), transition_id: tid })));
        let handlers: Rc<RefCell<BTreeMap<String, Vec<Rc<EventHandler>>>>> = Rc::default();
        let mut actions = vec![];
        for (i, tid) in tids.iter().enumerate() {
            for name in &node_names {
                let (start, goal) = crate::ros::transition_targets(*tid).unwrap_or(("", ""));
                let full = if name.starts_with('/') { name.clone() } else { format!("/{name}") };
                let matcher = Matcher::NodeStartGoal { node_name: full, start: Some(start.into()), goal: goal.into() };
                let body = if i + 1 < tids.len() {
                    Body::Entities(vec![emit(name, tids[i + 1])])
                } else {
                    let hs = handlers.clone();
                    let nm = name.clone();
                    Body::Entities(vec![opaque(move |ex| {
                        for h in hs.borrow().get(&nm).cloned().unwrap_or_default() {
                            let _ = ex.unregister_handler(&h);
                        }
                        Ok(vec![])
                    })])
                };
                let mut h = EventHandler::new(matcher, body, "OnStateTransition");
                h.handle_once = true;
                let h = Rc::new(h);
                handlers.borrow_mut().entry(name.clone()).or_default().push(h.clone());
                actions.push(act(Kind::RegisterEventHandler(h)));
            }
        }
        for name in &node_names {
            let full = if name.starts_with('/') { name.clone() } else { format!("/{name}") };
            let hs = handlers.clone();
            let nm = name.clone();
            let mut h = EventHandler::new(
                Matcher::NodeStartGoal { node_name: full, start: None, goal: "errorprocessing".into() },
                Body::Entities(vec![opaque(move |ex| {
                    logger("launch_ros.actions.lifecycle_transition")
                        .info(&format!("Stopping transitions for {nm} because 'error occurred during transitions'"));
                    for h in hs.borrow().get(&nm).cloned().unwrap_or_default() {
                        let _ = ex.unregister_handler(&h);
                    }
                    Ok(vec![])
                })]),
                "EventHandler",
            );
            h.handle_once = true;
            let h = Rc::new(h);
            handlers.borrow_mut().entry(name.clone()).or_default().push(h.clone());
            self.register_handler(h);
        }
        for name in &node_names {
            actions.push(emit(name, tids[0]));
        }
        Ok(actions)
    }

    fn on_transition(&mut self, node: String, tid: u8, tl: String, sid: u8, sl: String, gid: u8, gl: String, ts: u64) {
        let Some(a) = self.lifecycle_nodes.get(&node).cloned() else { return };
        self.emit(Rc::new(Event::StateTransition(StateTransition {
            action: a,
            node_name: node,
            timestamp: ts,
            transition_id: tid,
            transition: tl,
            start_id: sid,
            start_state: sl,
            goal_id: gid,
            goal_state: gl,
        })));
    }

    // ---- the loop
    /// `LaunchService._shutdown`.
    pub fn shutdown(&mut self, reason: &str, due_to_sigint: bool) {
        if !self.shutting_down {
            self.emit(Rc::new(Event::Shutdown { reason: reason.into(), due_to_sigint }));
        }
        self.shutting_down = true;
        self.ctx.is_shutdown = true;
        self.shutdown_flag.store(true, Ordering::SeqCst);
    }

    /// Handle signals first: Python launch reacts to them (wakeup fd) before
    /// child exits or output it has not processed yet.
    fn check_signals(&mut self) -> bool {
        for sig in crate::process::take_pending_signals() {
            if !self.on_signal(sig) {
                return false;
            }
        }
        true
    }

    fn on_signal(&mut self, sig: i32) -> bool {
        let l = crate::logging::service_logger();
        if sig == libc::SIGINT {
            let base = "user interrupted with ctrl-c (SIGINT)";
            if !self.sigint_received {
                l.warning(base);
                self.shutdown("ctrl-c (SIGINT)", true);
                self.sigint_received = true;
            } else {
                l.warning(&format!("{base} again, ignoring..."));
            }
        } else if sig == libc::SIGTERM {
            // `ros2 launch` dies from SIGTERM without touching its children
            // (exit status 143, processes orphaned); do the same.
            unsafe {
                libc::signal(sig, libc::SIG_DFL);
                libc::raise(sig);
            }
            return false;
        } else {
            let name = crate::process::signal_name(sig);
            l.error(&format!("user interrupted with ctrl-\\ ({name}), terminating..."));
            l.error(&format!("using {name} can result in orphaned processes"));
            l.error("make sure no processes launched are still running");
            return false;
        }
        true
    }

    fn handle_ext(&mut self, x: Ext) -> bool {
        if !self.check_signals() {
            return false;
        }
        match x {
            Ext::Output { proc, stderr, data } => {
                if let Some(a) = self.procs.get(&proc).cloned() {
                    let info = self.proc_info(&a);
                    self.emit(Rc::new(if stderr { Event::ProcessStderr(info, data) } else { Event::ProcessStdout(info, data) }));
                }
            }
            Ext::Exited { proc, code } => self.on_exited(proc, code),
            Ext::Signal(_) => {}
            Ext::Done { future, result } => self.on_done(future, result),
            Ext::Transition { node, transition_id, transition, start_id, start, goal_id, goal, timestamp } => {
                self.on_transition(node, transition_id, transition, start_id, start, goal_id, goal, timestamp)
            }
        }
        true
    }

    fn run_tasks(&mut self) {
        while let Some(t) = self.tasks.pop_front() {
            match t {
                Task::Spawn(a) => self.spawn_process(&a),
                Task::Cleanup(a) => self.cleanup_process(&a),
            }
        }
    }

    fn on_exception(&mut self, e: LaunchError) {
        let msg = format!("Caught exception in launch (see debug for traceback): {}", e.msg);
        crate::logging::service_logger().error(&msg);
        self.shutdown(&msg, false);
        self.return_code = 1;
    }

    /// `LaunchService.run()`; returns the launch return code.
    pub fn run(&mut self) -> i32 {
        crate::logging::log_launch_config();
        loop {
            self.run_tasks();
            let mut cancelled = false;
            while let Ok(x) = self.rx.try_recv() {
                if !self.handle_ext(x) {
                    cancelled = true;
                    break;
                }
            }
            if cancelled {
                crate::logging::service_logger().error("run task was canceled");
                self.return_code = 1;
                break;
            }
            if let Some(ev) = self.queue.pop_front() {
                if let Err(e) = self.process_event(ev) {
                    self.on_exception(e);
                }
                continue;
            }
            if !self.tasks.is_empty() {
                continue;
            }
            if self.fire_due_timers() {
                continue;
            }
            let idle = self.futures.is_empty() && self.queue.is_empty();
            if !self.shutting_down && idle {
                self.shutdown("idle", false);
                continue;
            }
            if self.shutting_down && idle {
                break;
            }
            let timeout = self.timers.iter().map(|t| t.at).min().map(|t| t.saturating_duration_since(Instant::now())).unwrap_or(Duration::from_secs(3600));
            match self.rx.recv_timeout(timeout) {
                Ok(x) => {
                    if !self.handle_ext(x) {
                        crate::logging::service_logger().error("run task was canceled");
                        self.return_code = 1;
                        break;
                    }
                }
                Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {}
                Err(_) => break,
            }
        }
        self.return_code
    }

    /// Pids of processes still running (for teardown after a cancelled run).
    pub fn running_pids(&self) -> Vec<u32> {
        self.procs.values().filter_map(|a| a.exec().and_then(|x| x.state.borrow().pid)).collect()
    }
}
