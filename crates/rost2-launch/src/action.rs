//! The launch description model: entities, actions and conditions.

use crate::context::{LcVal, OrderedMap};
use crate::event::{Event, EventHandler};
use crate::exec::Executor;
use crate::params::ParamEntry;
use crate::python::PyRef;
use crate::subst::{Subs, Subst, describe_subs};
use crate::val::Val;
use crate::Result;
use std::cell::{Cell, RefCell};
use std::rc::Rc;

#[derive(Clone)]
pub enum Entity {
    Action(Rc<Action>),
    Desc(Rc<LaunchDescription>),
    /// A Python `LaunchDescriptionEntity` that is neither an action nor a description.
    Py(PyRef),
}

pub struct LaunchDescription {
    pub entities: RefCell<Vec<Entity>>,
    pub deprecated: Option<String>,
    pub py: Option<PyRef>,
}

impl LaunchDescription {
    pub fn new(entities: Vec<Entity>) -> Rc<LaunchDescription> {
        Rc::new(LaunchDescription { entities: RefCell::new(entities), deprecated: None, py: None })
    }
    pub fn repr(&self) -> String {
        format!("<launch.launch_description.LaunchDescription object at {}>", crate::subst::fake_addr(self as *const LaunchDescription))
    }
}

#[derive(Clone)]
pub enum Condition {
    If(Subs),
    Unless(Subs),
    LcEquals { name: String, expected: Option<Subs>, negate: bool },
    Py(PyRef),
}

impl Condition {
    pub fn evaluate(&self, ctx: &mut crate::context::LaunchContext) -> Result<bool> {
        match self {
            Condition::If(s) => evaluate_condition_expression(ctx, s),
            Condition::Unless(s) => Ok(!evaluate_condition_expression(ctx, s)?),
            Condition::LcEquals { name, expected, negate } => {
                let exp = match expected {
                    Some(e) => Some(crate::subst::perform(ctx, e)?),
                    None => None,
                };
                let r = match ctx.lc_get(name) {
                    Some(v) => Some(v.to_py_str()) == exp,
                    None => exp.is_none(),
                };
                Ok(r != *negate)
            }
            Condition::Py(p) => crate::python::condition_evaluate(ctx, p),
        }
    }

    pub fn repr(&self) -> String {
        let (m, c) = match self {
            Condition::If(_) => ("launch.conditions.if_condition", "IfCondition"),
            Condition::Unless(_) => ("launch.conditions.unless_condition", "UnlessCondition"),
            Condition::LcEquals { negate: false, .. } => ("launch.conditions.launch_configuration_equals", "LaunchConfigurationEquals"),
            Condition::LcEquals { negate: true, .. } => {
                ("launch.conditions.launch_configuration_not_equals", "LaunchConfigurationNotEquals")
            }
            Condition::Py(p) => return crate::python::repr(p),
        };
        format!("<{m}.{c} object at {}>", crate::subst::fake_addr(self as *const Condition))
    }
}

/// `evaluate_condition_expression`.
pub fn evaluate_condition_expression(ctx: &mut crate::context::LaunchContext, expr: &[Subst]) -> Result<bool> {
    let v = crate::subst::perform(ctx, expr)?;
    let v = v.trim().to_lowercase();
    match v.as_str() {
        "true" | "1" => Ok(true),
        "false" | "0" => Ok(false),
        _ => crate::fail!(
            "invalid condition expression, expected one of [true, 1, false, 0] but got '{}', expanded from '{}'",
            v,
            expr.iter().map(|s| s.py_repr()).collect::<Vec<_>>().join(" + ")
        ),
    }
}

/// A value that may be a literal or substitutions coerced to a type at
/// runtime (`normalize_typed_substitution` / `perform_typed_substitution`).
#[derive(Clone, Debug)]
pub enum Typed {
    Lit(Val),
    Subs(Subs),
    /// list items: literal or substitutions
    List(Vec<Typed>),
}

impl Typed {
    pub fn describe(&self) -> String {
        match self {
            Typed::Lit(v) => v.py_repr(),
            Typed::Subs(s) => format!("[{}]", s.iter().map(|x| x.py_repr()).collect::<Vec<_>>().join(", ")),
            Typed::List(l) => format!("[{}]", l.iter().map(|x| x.describe()).collect::<Vec<_>>().join(", ")),
        }
    }
}

#[derive(Clone)]
pub enum Output {
    Subs(Subs),
    /// `{'stdout': 'screen', 'stderr': ['log', 'own_log'], ...}`
    Dict(Vec<(String, Vec<String>)>),
}

#[derive(Clone)]
pub enum OnExit {
    None,
    Entities(Vec<Entity>),
    /// Python callable `(event, context) -> entities`
    Py(PyRef),
}

#[derive(Clone)]
pub enum OpaqueFn {
    Native(Rc<dyn Fn(&mut Executor) -> Result<Vec<Entity>>>),
    Py { function: PyRef, args: Option<PyRef>, kwargs: Option<PyRef> },
}

pub struct DeclareArg {
    pub name: String,
    pub default: Option<Subs>,
    pub description: String,
    pub choices: Option<Vec<String>>,
    pub conditionally_included: Cell<bool>,
    /// `DeclareBooleanLaunchArgument`
    pub boolean: bool,
}

impl DeclareArg {
    pub fn new(name: String, default: Option<Subs>, description: Option<String>, choices: Option<Vec<String>>) -> Result<DeclareArg> {
        if let Some(c) = &choices {
            if c.is_empty() {
                crate::logging::logger("launch.actions.declare_launch_argument")
                    .error("Provided choices arg is empty. Use None to ignore the choice list.");
                crate::fail!("Provided choices arg is empty. Use None to ignore the choice list.");
            }
            if let Some(d) = &default
                && let [Subst::Text(t)] = d.as_slice()
                && !c.contains(t)
            {
                let m = format!("Provided default_value \"{t}\" is not in provided choices \"{}\".", py_str_list(c));
                crate::logging::logger("launch.actions.declare_launch_argument").error(&m);
                crate::fail!("{}", m);
            }
        }
        let description = match (description, &choices) {
            (None, None) => "no description given".to_string(),
            (None, Some(c)) => format!("One of: {}", py_str_list(c)),
            (Some(d), None) => d,
            (Some(mut d), Some(c)) => {
                if !d.ends_with('.') {
                    d.push('.');
                }
                format!("{d} Valid choices are: {}", py_str_list(c))
            }
        };
        Ok(DeclareArg { name, default, description, choices, conditionally_included: Cell::new(false), boolean: false })
    }
}

pub fn py_str_list(v: &[String]) -> String {
    Val::List(v.iter().map(|s| Val::Str(s.clone())).collect()).py_repr()
}

#[derive(Clone)]
pub struct LaunchSource {
    pub location: Subs,
    /// "any" | "python" | "frontend"
    pub kind: &'static str,
    pub preloaded: Option<Rc<LaunchDescription>>,
    pub expanded: RefCell<Option<String>>,
    pub loaded: RefCell<Option<Rc<LaunchDescription>>>,
}

impl LaunchSource {
    /// `LaunchDescriptionSource.location`
    pub fn location_str(&self) -> String {
        match self.expanded.borrow().as_ref() {
            Some(p) => p.clone(),
            None => self.location.iter().map(|s| s.py_repr()).collect::<Vec<_>>().join(" + "),
        }
    }
}

/// Fresh copies of a frontend loop's child entities (`deepcopy(children)`).
pub type LoopBody = Rc<dyn Fn() -> Result<Vec<Entity>>>;

pub struct Include {
    pub source: LaunchSource,
    pub launch_arguments: Vec<(Subs, Subs)>,
}

pub struct Group {
    pub actions: Vec<Entity>,
    pub scoped: bool,
    pub forwarding: bool,
    pub launch_configurations: Vec<(Subs, Subs)>,
    pub cached: RefCell<Option<Vec<Entity>>>,
}

pub struct Timer {
    pub period: Typed,
    pub actions: Vec<Entity>,
    pub cancel_on_shutdown: Typed,
    pub state: RefCell<TimerState>,
}

#[derive(Default)]
pub struct TimerState {
    pub canceled: bool,
    pub started: bool,
    pub done: bool,
    pub saved_locals: Vec<(String, crate::context::LocalVal)>,
    pub saved_lc: OrderedMap<LcVal>,
    pub saved_env: crate::context::Env,
    pub future: Option<usize>,
}

/// `launch_ros.actions.Node` specifics.
pub struct NodeSpec {
    pub package: Option<Subs>,
    pub executable: Subs,
    pub name: Option<Subs>,
    pub namespace: Option<Subs>,
    pub parameters: Vec<ParamEntry>,
    pub remappings: Vec<(Subs, Subs)>,
    pub ros_arguments: Option<Vec<Subs>>,
    pub arguments: Option<Vec<Subs>>,
    pub lifecycle_autostart: Option<Typed>,
    pub composable: Option<Vec<ComposableNode>>,
    /// set when executed
    pub final_node_name: RefCell<Option<String>>,
    pub expanded_namespace: RefCell<Option<String>>,
}

#[derive(Clone)]
pub struct ComposableNode {
    pub package: Subs,
    pub plugin: Subs,
    pub name: Option<Subs>,
    pub namespace: Option<Subs>,
    pub parameters: Option<Vec<ParamEntry>>,
    pub remappings: Option<Vec<(Subs, Subs)>>,
    pub extra_arguments: Option<Vec<ParamEntry>>,
    pub condition: Option<Condition>,
    /// `ComposableLifecycleNode(autostart=...)`; None for a plain ComposableNode
    pub lifecycle_autostart: Option<Typed>,
}

pub enum LoadTarget {
    Subs(Subs),
    Container(Rc<Action>),
}

pub struct Exec {
    pub cmd: RefCell<Vec<Subs>>,
    pub prefix: Option<Subs>,
    pub name: Option<Subs>,
    pub cwd: Option<Subs>,
    pub env: Option<Vec<(Subs, Subs)>>,
    pub additional_env: Option<Vec<(Subs, Subs)>>,
    pub shell: bool,
    pub sigterm_timeout: Subs,
    pub sigkill_timeout: Subs,
    pub emulate_tty: bool,
    pub output: Output,
    pub output_format: String,
    pub cached_output: bool,
    pub log_cmd: bool,
    pub on_exit: OnExit,
    pub respawn: Typed,
    pub respawn_delay: Option<f64>,
    pub respawn_max_retries: i64,
    pub node: Option<NodeSpec>,
    pub state: RefCell<crate::exec::ExecState>,
}

impl Exec {
    pub fn new(cmd: Vec<Subs>) -> Exec {
        Exec {
            cmd: RefCell::new(cmd),
            prefix: None,
            name: None,
            cwd: None,
            env: None,
            additional_env: None,
            shell: false,
            sigterm_timeout: vec![Subst::LaunchConfig { name: crate::subst::text("sigterm_timeout"), default: Some(crate::subst::text("5")) }],
            sigkill_timeout: vec![Subst::LaunchConfig { name: crate::subst::text("sigkill_timeout"), default: Some(crate::subst::text("5")) }],
            emulate_tty: false,
            output: Output::Subs(crate::subst::text("log")),
            output_format: "[{this.process_description.final_name}] {line}".into(),
            cached_output: false,
            log_cmd: false,
            on_exit: OnExit::None,
            respawn: Typed::Lit(Val::Bool(false)),
            respawn_delay: None,
            respawn_max_retries: -1,
            node: None,
            state: RefCell::new(Default::default()),
        }
    }
}

pub enum Kind {
    DeclareArg(DeclareArg),
    SetLaunchConfig { name: Subs, value: Subs },
    UnsetLaunchConfig { name: Subs },
    PushLC,
    PopLC,
    ResetLC(Option<Vec<(Subs, Subs)>>),
    /// TimerAction restores the launch configurations it saw when executed.
    RestoreLC(OrderedMap<LcVal>),
    PushEnv,
    PopEnv,
    ResetEnv,
    ReplaceEnv(Vec<(Subs, Subs)>),
    SetEnv { name: Subs, value: Subs },
    UnsetEnv { name: Subs },
    AppendEnv { name: Subs, value: Subs, prepend: Typed, separator: Subs },
    Group(Group),
    Include(Include),
    /// `index`: the loop variable of the `ForLoop` this one iterates for
    ForEach { values: Subs, body: LoopBody, index: Option<String> },
    ForLoop { len: Subs, name: String, body: LoopBody },
    /// `Log`, `LogInfo`, `LogWarning`, ... (`class` is the Python class name)
    Log { msg: Subs, level: Subs, class: &'static str },
    EmitEvent(Rc<Event>),
    Shutdown { reason: Subs },
    Timer(Timer),
    RegisterEventHandler(Rc<EventHandler>),
    UnregisterEventHandler(Rc<EventHandler>),
    Opaque(OpaqueFn),
    Exec(Exec),
    LoadComposableNodes { nodes: Vec<ComposableNode>, target: LoadTarget },
    LifecycleTransition { node_names: Vec<Subs>, transition_ids: Vec<Subs> },
    PushRosNamespace(Subs),
    SetParameter { name: Subs, value: crate::params::PValue },
    SetParametersFromFile(Subs),
    SetRemap { src: Subs, dst: Subs },
    SetUseSimTime(Typed),
    SetRosLogDir(Subs),
    /// A Python `Action` subclass defined by the launch file.
    Py,
}

pub struct Action {
    pub condition: Option<Condition>,
    pub kind: Kind,
    /// The Python object this action was converted from, if any.
    pub py: Option<PyRef>,
    pub executed: Cell<bool>,
}

impl Action {
    pub fn new(kind: Kind) -> Rc<Action> {
        Rc::new(Action { condition: None, kind, py: None, executed: Cell::new(false) })
    }
    pub fn with_condition(kind: Kind, condition: Option<Condition>) -> Rc<Action> {
        Rc::new(Action { condition, kind, py: None, executed: Cell::new(false) })
    }

    /// Python module + class name.
    pub fn py_class(&self) -> (&'static str, &'static str) {
        match &self.kind {
            Kind::DeclareArg(d) => if d.boolean {
                ("launch.actions.declare_boolean_launch_argument", "DeclareBooleanLaunchArgument")
            } else {
                ("launch.actions.declare_launch_argument", "DeclareLaunchArgument")
            },
            Kind::SetLaunchConfig { .. } => ("launch.actions.set_launch_configuration", "SetLaunchConfiguration"),
            Kind::UnsetLaunchConfig { .. } => ("launch.actions.unset_launch_configuration", "UnsetLaunchConfiguration"),
            Kind::PushLC => ("launch.actions.push_launch_configurations", "PushLaunchConfigurations"),
            Kind::PopLC => ("launch.actions.pop_launch_configurations", "PopLaunchConfigurations"),
            Kind::ResetLC(_) | Kind::RestoreLC(_) => ("launch.actions.reset_launch_configurations", "ResetLaunchConfigurations"),
            Kind::PushEnv => ("launch.actions.push_environment", "PushEnvironment"),
            Kind::PopEnv => ("launch.actions.pop_environment", "PopEnvironment"),
            Kind::ResetEnv => ("launch.actions.reset_environment", "ResetEnvironment"),
            Kind::SetEnv { .. } => ("launch.actions.set_environment_variable", "SetEnvironmentVariable"),
            Kind::UnsetEnv { .. } => ("launch.actions.unset_environment_variable", "UnsetEnvironmentVariable"),
            Kind::AppendEnv { .. } => ("launch.actions.append_environment_variable", "AppendEnvironmentVariable"),
            Kind::Group(_) => ("launch.actions.group_action", "GroupAction"),
            Kind::Include(_) => ("launch.actions.include_launch_description", "IncludeLaunchDescription"),
            Kind::Log { class, .. } => ("launch.actions.log", class),
            Kind::ForEach { .. } => ("launch.actions.for_loop", "ForEach"),
            Kind::ForLoop { .. } => ("launch.actions.for_loop", "ForLoop"),
            Kind::ReplaceEnv(_) => ("launch.actions.replace_environment_variables", "ReplaceEnvironmentVariables"),
            Kind::EmitEvent(_) => ("launch.actions.emit_event", "EmitEvent"),
            Kind::Shutdown { .. } => ("launch.actions.shutdown_action", "Shutdown"),
            Kind::Timer(_) => ("launch.actions.timer_action", "TimerAction"),
            Kind::RegisterEventHandler(_) => ("launch.actions.register_event_handler", "RegisterEventHandler"),
            Kind::UnregisterEventHandler(_) => ("launch.actions.unregister_event_handler", "UnregisterEventHandler"),
            Kind::Opaque(_) => ("launch.actions.opaque_function", "OpaqueFunction"),
            Kind::Exec(e) => match &e.node {
                None => ("launch.actions.execute_process", "ExecuteProcess"),
                Some(n) if n.lifecycle_autostart.is_some() => ("launch_ros.actions.lifecycle_node", "LifecycleNode"),
                Some(n) if n.composable.is_some() => ("launch_ros.actions.composable_node_container", "ComposableNodeContainer"),
                Some(_) => ("launch_ros.actions.node", "Node"),
            },
            Kind::LoadComposableNodes { .. } => ("launch_ros.actions.load_composable_nodes", "LoadComposableNodes"),
            Kind::LifecycleTransition { .. } => ("launch_ros.actions.lifecycle_transition", "LifecycleTransition"),
            Kind::PushRosNamespace(_) => ("launch_ros.actions.push_ros_namespace", "PushROSNamespace"),
            Kind::SetParameter { .. } => ("launch_ros.actions.set_parameter", "SetParameter"),
            Kind::SetParametersFromFile(_) => ("launch_ros.actions.set_parameters_from_file", "SetParametersFromFile"),
            Kind::SetRemap { .. } => ("launch_ros.actions.set_remap", "SetRemap"),
            Kind::SetUseSimTime(_) => ("launch_ros.actions.set_use_sim_time", "SetUseSimTime"),
            Kind::SetRosLogDir(_) => ("launch_ros.actions.set_ros_log_dir", "SetROSLogDir"),
            Kind::Py => ("builtins", "Action"),
        }
    }

    pub fn repr(&self) -> String {
        if let Some(p) = &self.py {
            return crate::python::repr(p);
        }
        if let Kind::Include(i) = &self.kind {
            return format!("IncludeLaunchDescription({})", i.source.location_str());
        }
        let (m, c) = self.py_class();
        format!("<{m}.{c} object at {}>", crate::subst::fake_addr(self as *const Action))
    }

    pub fn exec(&self) -> Option<&Exec> {
        match &self.kind {
            Kind::Exec(e) => Some(e),
            _ => None,
        }
    }

    /// `Action.get_sub_entities()` (used for introspection).
    pub fn get_sub_entities(&self, ctx_for_load: &mut dyn FnMut(&LaunchSource) -> Option<Rc<LaunchDescription>>) -> Vec<Entity> {
        match &self.kind {
            Kind::Group(g) => crate::exec::group_sub_entities(g),
            Kind::Include(i) => match ctx_for_load(&i.source) {
                Some(d) => vec![Entity::Desc(d)],
                None => vec![],
            },
            Kind::Exec(e) => match &e.on_exit {
                OnExit::Entities(v) => v.clone(),
                _ => vec![],
            },
            Kind::Py => self.py.as_ref().map(crate::python::get_sub_entities).unwrap_or_default(),
            _ => vec![],
        }
    }

    /// The `ExecuteProcess(...)` line of `LaunchIntrospector`.
    pub fn describe_exec(&self) -> Option<String> {
        let e = self.exec()?;
        let cmd = e.cmd.borrow();
        Some(format!(
            "ExecuteProcess(cmd=[{}], cwd={}, env={}, shell={})",
            cmd.iter().map(|c| describe_subs(c)).collect::<Vec<_>>().join(", "),
            match &e.cwd {
                None => "None".to_string(),
                Some(c) => format!("'{}'", describe_subs(c)),
            },
            match &e.env {
                None => "None".to_string(),
                Some(env) => format!(
                    "{{{}}}",
                    env.iter().map(|(k, v)| format!("{}: {}", describe_subs(k), describe_subs(v))).collect::<Vec<_>>().join(", ")
                ),
            },
            if e.shell { "True" } else { "False" }
        ))
    }
}
