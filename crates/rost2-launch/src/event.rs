//! Events and event handlers (`launch.events`, `launch.event_handlers`,
//! `launch_ros.events.lifecycle`, `launch_ros.event_handlers`).

use crate::action::{Action, Entity};
use crate::context::Env;
use crate::exec::Executor;
use crate::python::PyRef;
use crate::Result;
use std::rc::Rc;

/// Details carried by every process event (`RunningProcessEvent`).
#[derive(Clone)]
pub struct ProcInfo {
    pub action: Rc<Action>,
    pub name: String,
    pub cmd: Vec<String>,
    pub cwd: Option<String>,
    pub env: Env,
    pub pid: u32,
}

/// Which processes a `ShutdownProcess` / `SignalProcess` event targets.
#[derive(Clone)]
pub enum ProcMatcher {
    All,
    Action(usize),
    Name(String),
    Pid(u32),
    Executable(String),
    Py(PyRef),
}

#[derive(Clone)]
pub enum Event {
    IncludeLaunchDescription(Entity),
    Shutdown { reason: String, due_to_sigint: bool },
    ProcessStarted(ProcInfo),
    ProcessExited(ProcInfo, i32),
    ProcessStdout(ProcInfo, Vec<u8>),
    ProcessStderr(ProcInfo, Vec<u8>),
    ProcessStdin(ProcInfo, Vec<u8>),
    ShutdownProcess(ProcMatcher),
    SignalProcess(ProcMatcher, i32),
    ExecutionComplete(Rc<Action>),
    TimerEvent(Rc<Action>),
    ChangeState { node_matcher: NodeMatcher, transition_id: u8 },
    StateTransition(StateTransition),
    /// An `Event` subclass defined in Python.
    Py(PyRef),
}

#[derive(Clone)]
pub enum NodeMatcher {
    Name(String),
    Action(usize),
    Py(PyRef),
}

#[derive(Clone)]
pub struct StateTransition {
    pub action: Rc<Action>,
    pub node_name: String,
    pub timestamp: u64,
    pub transition_id: u8,
    pub transition: String,
    pub start_id: u8,
    pub start_state: String,
    pub goal_id: u8,
    pub goal_state: String,
}

impl Event {
    /// `Event.name`.
    pub fn name(&self) -> String {
        match self {
            Event::IncludeLaunchDescription(_) => "launch.events.IncludeLaunchDescription".into(),
            Event::Shutdown { .. } => "launch.events.Shutdown".into(),
            Event::ProcessStarted(_) => "launch.events.process.ProcessStarted".into(),
            Event::ProcessExited(..) => "launch.events.process.ProcessExited".into(),
            Event::ProcessStdout(..) => "launch.events.process.ProcessStdout".into(),
            Event::ProcessStderr(..) => "launch.events.process.ProcessStderr".into(),
            Event::ProcessStdin(..) => "launch.events.process.ProcessStdin".into(),
            Event::ShutdownProcess(_) => "launch.events.process.ShutdownProcess".into(),
            Event::SignalProcess(..) => "launch.events.process.SignalProcess".into(),
            Event::ExecutionComplete(_) => "launch.events.ExecutionComplete".into(),
            Event::TimerEvent(_) => "launch.events.TimerEvent".into(),
            Event::ChangeState { .. } => "launch_ros.events.lifecycle.ChangeState".into(),
            Event::StateTransition(_) => "launch_ros.events.lifecycle.StateTransition".into(),
            Event::Py(p) => crate::python::event_name(p),
        }
    }

    pub fn repr(&self) -> String {
        let n = self.name();
        let (m, c) = n.rsplit_once('.').unwrap_or(("", &n));
        // the class lives in a module of its own: launch.events.shutdown.Shutdown
        let m = format!("{m}.{}", snake_case(c));
        format!("<{}.{} object at {}>", m, c, crate::subst::fake_addr(self as *const Event))
    }

    pub fn proc_info(&self) -> Option<&ProcInfo> {
        match self {
            Event::ProcessStarted(p) | Event::ProcessExited(p, _) | Event::ProcessStdout(p, _) | Event::ProcessStderr(p, _) | Event::ProcessStdin(p, _) => Some(p),
            _ => None,
        }
    }
}

/// `ProcessStarted` -> `process_started`
fn snake_case(class: &str) -> String {
    let mut out = String::new();
    let mut prev_lower = false;
    for c in class.chars() {
        if c.is_uppercase() && prev_lower {
            out.push('_');
        }
        prev_lower = c.is_lowercase();
        out.extend(c.to_lowercase());
    }
    out
}

/// How an `OnAction*` handler selects the action of the event.
#[derive(Clone)]
pub enum TargetMatcher {
    Any,
    Action(Rc<Action>),
    Py(PyRef),
}

#[derive(Clone)]
pub enum Matcher {
    ProcessStart(TargetMatcher),
    ProcessExit(TargetMatcher),
    ProcessIO(TargetMatcher),
    ExecutionComplete(TargetMatcher),
    Shutdown,
    IncludeLaunchDescription,
    TimerEvent,
    ShutdownProcess,
    SignalProcess,
    ChangeState,
    /// `OnStateTransition(target_lifecycle_node, transition, start_state, goal_state)`
    StateTransition { target: Option<Rc<Action>>, transition: Option<String>, start: Option<String>, goal: Option<String> },
    /// launch_ros `match_node_name_start_goal` / `match_node_name_goal`
    NodeStartGoal { node_name: String, start: Option<String>, goal: String },
    /// `EventHandler(matcher=<python callable>)`
    Py(PyRef),
}

pub type NativeFn = Rc<dyn Fn(&mut Executor, &Rc<Event>) -> Result<Vec<Entity>>>;

#[derive(Clone)]
pub enum Body {
    Entities(Vec<Entity>),
    Native(NativeFn),
    /// Python callable `(event, context) -> entities`
    Py(PyRef),
    /// Python `OnProcessIO(on_stdout=..., on_stderr=..., on_stdin=...)` callables `(event) -> entities`
    PyIO { stdout: Option<PyRef>, stderr: Option<PyRef>, stdin: Option<PyRef> },
}

pub struct EventHandler {
    pub matcher: Matcher,
    pub body: Body,
    pub handle_once: bool,
    /// Python class name for introspection (`OnProcessExit`, `EventHandler`, ...)
    pub class: &'static str,
    /// Python object for handlers created in a launch file (identity, describe()).
    pub py: Option<PyRef>,
}

fn target_matches(t: &TargetMatcher, a: &Rc<Action>) -> Result<bool> {
    Ok(match t {
        TargetMatcher::Any => true,
        TargetMatcher::Action(x) => Rc::ptr_eq(x, a),
        TargetMatcher::Py(p) => crate::python::call_action_matcher(p, a)?,
    })
}

impl EventHandler {
    pub fn matches(&self, ev: &Rc<Event>) -> Result<bool> {
        Ok(match (&self.matcher, &**ev) {
            (Matcher::ProcessStart(t), Event::ProcessStarted(p)) => target_matches(t, &p.action)?,
            (Matcher::ProcessExit(t), Event::ProcessExited(p, _)) => target_matches(t, &p.action)?,
            (Matcher::ProcessIO(t), Event::ProcessStdout(p, _) | Event::ProcessStderr(p, _) | Event::ProcessStdin(p, _)) => {
                target_matches(t, &p.action)?
            }
            (Matcher::ExecutionComplete(t), Event::ExecutionComplete(a)) => target_matches(t, a)?,
            (Matcher::Shutdown, Event::Shutdown { .. }) => true,
            (Matcher::IncludeLaunchDescription, Event::IncludeLaunchDescription(_)) => true,
            (Matcher::TimerEvent, Event::TimerEvent(_)) => true,
            (Matcher::ShutdownProcess, Event::ShutdownProcess(_)) => true,
            (Matcher::SignalProcess, Event::SignalProcess(..)) => true,
            (Matcher::ChangeState, Event::ChangeState { .. }) => true,
            (Matcher::StateTransition { target, transition, start, goal }, Event::StateTransition(st)) => {
                target.as_ref().is_none_or(|t| Rc::ptr_eq(t, &st.action))
                    && transition.as_ref().is_none_or(|t| *t == st.transition)
                    && start.as_ref().is_none_or(|t| *t == st.start_state)
                    && goal.as_ref().is_none_or(|t| *t == st.goal_state)
            }
            (Matcher::NodeStartGoal { node_name, start, goal }, Event::StateTransition(st)) => {
                st.node_name == *node_name && st.goal_state == *goal && start.as_ref().is_none_or(|s| *s == st.start_state)
            }
            (Matcher::Py(p), _) => crate::python::call_event_matcher(p, ev)?,
            _ => false,
        })
    }

    pub fn repr(&self) -> String {
        if let Some(p) = &self.py {
            return crate::python::repr(p);
        }
        let module = match self.class {
            "EventHandler" => "launch.event_handler".to_string(),
            "OnStateTransition" => "launch_ros.event_handlers.on_state_transition".to_string(),
            c => format!("launch.event_handlers.{}", snake_case(c)),
        };
        format!("<{module}.{} object at {}>", self.class, crate::subst::fake_addr(self as *const EventHandler))
    }

    pub fn new(matcher: Matcher, body: Body, class: &'static str) -> EventHandler {
        EventHandler { matcher, body, handle_once: false, class, py: None }
    }

    /// `(description, entities)` like `BaseEventHandler.describe()`.
    pub fn describe(&self) -> (String, Vec<Entity>) {
        let handler = match &self.body {
            Body::Entities(_) => "<actions>".to_string(),
            Body::Py(p) => crate::python::repr(p),
            _ => "<function>".to_string(),
        };
        let matcher = match &self.matcher {
            Matcher::ProcessStart(t) => on_action_desc("ProcessStarted", t),
            Matcher::ProcessExit(t) => on_action_desc("ProcessExited", t),
            Matcher::ProcessIO(t) => on_action_desc("ProcessIO", t),
            Matcher::ExecutionComplete(t) => on_action_desc("ExecutionComplete", t),
            Matcher::Shutdown => "event issubclass of launch.events.Shutdown".into(),
            Matcher::StateTransition { target: None, .. } => "event == StateTransition".into(),
            Matcher::StateTransition { target: Some(t), .. } => {
                format!("event == StateTransition and event.action == LifecycleNode({})", crate::subst::fake_addr(Rc::as_ptr(t)))
            }
            _ => "<matcher>".into(),
        };
        let class = match self.class {
            "OnProcessStart" | "OnProcessExit" | "OnProcessIO" | "OnExecutionComplete" | "OnShutdown" | "OnStateTransition" => self.class,
            _ => "EventHandler",
        };
        let once = if self.handle_once { "True" } else { "False" };
        let text = format!("{class}(matcher='{matcher}', handler='{handler}', handle_once={once})");
        let ents = match &self.body {
            Body::Entities(e) => e.clone(),
            _ => vec![],
        };
        (text, ents)
    }
}

fn on_action_desc(ev: &str, t: &TargetMatcher) -> String {
    match t {
        TargetMatcher::Any => format!("event == {ev}"),
        _ => format!("event == {ev} and ExecuteLocal(event.action)"),
    }
}
