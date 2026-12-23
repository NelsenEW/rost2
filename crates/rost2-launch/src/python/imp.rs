//! Embedded RustPython: runs `.launch.py` files against the shim modules in
//! `shim/`, converts the descriptions they build into the Rust launch model
//! and calls back into Python for launch-file defined callables
//! (OpaqueFunction, custom substitutions/actions/conditions, handlers).
//!
//! The interpreter is created lazily on first use (only `.launch.py`
//! files and `PythonExpression`s the native evaluator cannot handle need it).

use crate::action::*;
use crate::context::{LaunchContext, LcVal, LocalVal};
use crate::event::*;
use crate::exec::Executor;
use crate::params::{PValue, ParamEntry, VType};
use crate::subst::{Subs, Subst};
use crate::val::Val;
use crate::{LaunchError, Result};
use rustpython_vm::builtins::{PyBaseExceptionRef, PyBytes, PyDict, PyFloat, PyInt, PyList, PyStr, PyTuple};
use rustpython_vm::{AsObject, Interpreter, InterpreterBuilder, PyObjectRef, PyResult, VirtualMachine};
use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::rc::Rc;

/// `&str` view of a Python str (lossy for lone surrogates).
trait AsStrExt {
    fn as_str(&self) -> &str;
}

impl AsStrExt for rustpython_vm::Py<PyStr> {
    fn as_str(&self) -> &str {
        self.to_str().unwrap_or("")
    }
}

/// A Python object handle.
#[derive(Clone)]
pub struct PyRef(pub PyObjectRef);

impl std::fmt::Debug for PyRef {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "<python object {:#x}>", self.0.get_id())
    }
}

// Nothing here is ever dropped: Python objects must not be released after
// the VM's own thread-locals are gone (process exit runs TLS destructors).
type Cache<T> = std::mem::ManuallyDrop<RefCell<HashMap<usize, (PyObjectRef, Rc<T>)>>>;

thread_local! {
    static INTERP: Cell<*const Interpreter> = const { Cell::new(std::ptr::null()) };
    static VM: Cell<*const VirtualMachine> = const { Cell::new(std::ptr::null()) };
    static EXEC: Cell<*mut Executor> = const { Cell::new(std::ptr::null_mut()) };
    static CTX: Cell<*mut LaunchContext> = const { Cell::new(std::ptr::null_mut()) };
    static CORE: std::mem::ManuallyDrop<RefCell<Option<PyObjectRef>>> = const { std::mem::ManuallyDrop::new(RefCell::new(None)) };
    static ACTIONS: Cache<Action> = std::mem::ManuallyDrop::new(RefCell::new(HashMap::new()));
    static HANDLERS: Cache<EventHandler> = std::mem::ManuallyDrop::new(RefCell::new(HashMap::new()));
    static DESCS: Cache<LaunchDescription> = std::mem::ManuallyDrop::new(RefCell::new(HashMap::new()));
    static PFCACHE: Cache<RefCell<Option<String>>> = std::mem::ManuallyDrop::new(RefCell::new(HashMap::new()));
}

const CORE_SRC: &str = include_str!("shim/rost2_launch_core.py");
const AMENT_SRC: &str = include_str!("shim/ament_index_python.py");
const YAML_SRC: &str = include_str!("shim/yaml.py");
const MSG_SRC: &str = include_str!("shim/rost2_msg.py");

const BOOTSTRAP: &str = r#"
import sys, os
import _rost2
for _p in reversed([p for p in os.environ.get('PYTHONPATH', '').split(os.pathsep) if p]):
    if _p not in sys.path:
        sys.path.insert(0, _p)

class _Rost2ShimLoader:
    def __init__(self, name, source, is_pkg):
        self.name, self.source, self.is_pkg = name, source, is_pkg
    def create_module(self, spec):
        return None
    def exec_module(self, module):
        if self.is_pkg:
            module.__path__ = []
        exec(compile(self.source, '<rost2:' + self.name + '>', 'exec'), module.__dict__)

class _Rost2ShimFinder:
    @classmethod
    def find_spec(cls, name, path=None, target=None):
        found = _rost2.shim_source(name)
        if found is None:
            return None
        import importlib.util
        return importlib.util.spec_from_loader(name, _Rost2ShimLoader(name, found[0], found[1]), is_package=found[1])

sys.meta_path.insert(0, _Rost2ShimFinder)
"#;

// ---------------------------------------------------------------------------
// module table

fn reexport(names: &[&str]) -> String {
    format!("from rost2_launch_core import {}\n", names.join(", "))
}

/// `(source, is_package)` for a shimmed module.
fn shim_source(name: &str) -> Option<(String, bool)> {
    let r = |n: &[&str]| Some((reexport(n), false));
    match name {
        "rost2_launch_core" => return Some((CORE_SRC.to_string(), false)),
        "rost2_msg" => return Some((MSG_SRC.to_string(), false)),
        "yaml" => return Some((YAML_SRC.to_string(), false)),
        "ament_index_python" => return Some(("from ament_index_python.packages import *\nfrom ament_index_python.packages import PackageNotFoundError\nfrom ament_index_python.resources import *\n".into(), true)),
        "ament_index_python.packages" | "ament_index_python.resources" | "ament_index_python.search_paths" => {
            return Some((AMENT_SRC.to_string(), false));
        }
        "launch" => {
            let mut s = reexport(&[
                "Action", "Condition", "Event", "EventHandler", "InvalidLaunchFileError", "LaunchContext", "LaunchDescription",
                "LaunchDescriptionEntity", "LaunchDescriptionSource", "LaunchIntrospector", "LaunchService", "SomeEntitiesType",
                "SomeEntitiesType_types_tuple", "SomeSubstitutionsType", "SomeSubstitutionsType_types_tuple", "Substitution",
            ]);
            s.push_str("from . import actions, conditions, descriptions, events, event_handlers, frontend, launch_description_sources, logging, substitutions, utilities\n");
            return Some((s, true));
        }
        "launch.actions" => {
            let names = LAUNCH_ACTIONS.iter().map(|(_, c)| *c).collect::<Vec<_>>();
            return Some((reexport(&names), true));
        }
        "launch.substitutions" => {
            let names = LAUNCH_SUBSTITUTIONS.iter().map(|(_, c)| *c).collect::<Vec<_>>();
            return Some((reexport(&names), true));
        }
        "launch.conditions" => {
            return Some((
                reexport(&["IfCondition", "UnlessCondition", "LaunchConfigurationEquals", "LaunchConfigurationNotEquals", "evaluate_condition_expression", "InvalidConditionExpressionError"]),
                true,
            ));
        }
        "launch.event_handlers" => {
            return Some((
                reexport(&["OnProcessStart", "OnProcessExit", "OnProcessIO", "OnShutdown", "OnExecutionComplete", "OnIncludeLaunchDescription", "event_named"]),
                true,
            ));
        }
        "launch.events" => {
            let mut s = reexport(&["ExecutionComplete", "TimerEvent", "matches_action"]);
            s.push_str("from rost2_launch_core import ShutdownEvent as Shutdown, IncludeLaunchDescriptionEvent as IncludeLaunchDescription\nfrom . import process\n");
            return Some((s, true));
        }
        "launch.events.process" => {
            return Some((
                reexport(&[
                    "ProcessStarted", "ProcessExited", "ProcessIO", "ProcessStdout", "ProcessStderr", "ProcessStdin", "ShutdownProcess",
                    "SignalProcess", "RunningProcessEvent", "ProcessTargetedEvent", "matches_name", "matches_pid", "matches_executable",
                ]),
                true,
            ));
        }
        "launch.launch_description_sources" => {
            return Some((
                reexport(&[
                    "PythonLaunchDescriptionSource", "FrontendLaunchDescriptionSource", "AnyLaunchDescriptionSource",
                    "get_launch_description_from_python_launch_file", "get_launch_description_from_any_launch_file",
                    "get_launch_description_from_frontend_launch_file", "load_python_launch_file_as_module", "InvalidLaunchFileError",
                    "InvalidPythonLaunchFileError", "InvalidFrontendLaunchFileError",
                ]),
                true,
            ));
        }
        "launch.descriptions" => return Some((reexport(&["Executable"]), true)),
        "launch.utilities" => {
            return Some((
                reexport(&[
                    "perform_substitutions", "normalize_to_list_of_substitutions", "ensure_argument_type", "is_a", "is_a_subclass",
                    "isclassinstance", "normalize_to_list_of_entities", "perform_typed_substitution", "normalize_typed_substitution",
                ]) + "from . import type_utils\n",
                true,
            ));
        }
        "launch.utilities.type_utils" => return r(&["perform_typed_substitution", "normalize_typed_substitution"]),
        "launch.logging" => return r(&["get_logger"]),
        "launch.frontend" => {
            return Some((
                "def expose_action(name):\n    return lambda c: c\n\ndef expose_substitution(name):\n    return lambda c: c\n\nclass Entity:\n    pass\n\nclass Parser:\n    pass\n".into(),
                true,
            ));
        }
        "launch.some_substitutions_type" => return r(&["SomeSubstitutionsType", "SomeSubstitutionsType_types_tuple"]),
        "launch.some_entities_type" => return r(&["SomeEntitiesType", "SomeEntitiesType_types_tuple"]),
        "launch.launch_context" => return r(&["LaunchContext"]),
        "launch.launch_description" => return r(&["LaunchDescription"]),
        "launch.launch_description_entity" => return r(&["LaunchDescriptionEntity"]),
        "launch.launch_description_source" => return r(&["LaunchDescriptionSource"]),
        "launch.action" => return r(&["Action"]),
        "launch.substitution" => return r(&["Substitution"]),
        "launch.condition" => return r(&["Condition"]),
        "launch.event" => return r(&["Event"]),
        "launch.event_handler" => return r(&["EventHandler", "BaseEventHandler"]),
        "launch_ros" => {
            return Some((
                "from . import actions, descriptions, event_handlers, events, parameter_descriptions, substitutions, utilities\n".into(),
                true,
            ));
        }
        "launch_ros.actions" => {
            let names = ROS_ACTIONS.iter().map(|(_, c)| *c).collect::<Vec<_>>();
            return Some((reexport(&names) + "from rost2_launch_core import PushROSNamespace as PushRosNamespace, RosTimer as ROSTimer\n", true));
        }
        "launch_ros.substitutions" => {
            return Some((reexport(&["ExecutableInPackage", "FindPackage", "FindPackagePrefix", "FindPackageShare", "Parameter"]), true));
        }
        "launch_ros.descriptions" => {
            return Some((
                reexport(&["ComposableNode", "ComposableLifecycleNode", "ParameterFile", "ParameterValue"])
                    + "from rost2_launch_core import ParameterDescription as Parameter\n",
                true,
            ));
        }
        "launch_ros.parameter_descriptions" => {
            return Some((reexport(&["ParameterFile", "ParameterValue"]) + "from rost2_launch_core import ParameterDescription as Parameter\n", false));
        }
        "launch_ros.event_handlers" => return Some((reexport(&["OnStateTransition"]), true)),
        "launch_ros.events" => return Some((reexport(&["matches_node_name"]) + "from . import lifecycle\n", true)),
        "launch_ros.events.lifecycle" => return Some((reexport(&["ChangeState", "StateTransition", "matches_node_name"]), true)),
        "launch_ros.utilities" => {
            return Some((
                "from rost2_msg import make_namespace_absolute, prefix_namespace, is_namespace_absolute, is_root_namespace\nfrom rost2_launch_core import perform_substitutions\n".into(),
                true,
            ));
        }
        _ => {}
    }
    // submodules like launch.actions.declare_launch_argument
    for (table, prefix) in [(LAUNCH_ACTIONS, "launch.actions."), (LAUNCH_SUBSTITUTIONS, "launch.substitutions."), (ROS_ACTIONS, "launch_ros.actions.")] {
        if let Some(sub) = name.strip_prefix(prefix) {
            let names: Vec<&str> = table.iter().filter(|(m, _)| *m == sub).map(|(_, c)| *c).collect();
            if !names.is_empty() {
                return r(&names);
            }
        }
    }
    let submods: &[(&str, &[&str])] = &[
        ("launch.conditions.if_condition", &["IfCondition"]),
        ("launch.conditions.unless_condition", &["UnlessCondition"]),
        ("launch.event_handlers.on_process_exit", &["OnProcessExit"]),
        ("launch.event_handlers.on_process_start", &["OnProcessStart"]),
        ("launch.event_handlers.on_process_io", &["OnProcessIO"]),
        ("launch.event_handlers.on_shutdown", &["OnShutdown"]),
        ("launch.event_handlers.on_execution_complete", &["OnExecutionComplete"]),
        ("launch.launch_description_sources.python_launch_description_source", &["PythonLaunchDescriptionSource"]),
        ("launch.launch_description_sources.any_launch_description_source", &["AnyLaunchDescriptionSource"]),
        ("launch.launch_description_sources.frontend_launch_description_source", &["FrontendLaunchDescriptionSource"]),
        ("launch_ros.substitutions.find_package", &["FindPackage", "FindPackagePrefix", "FindPackageShare"]),
        ("launch_ros.substitutions.executable_in_package", &["ExecutableInPackage"]),
        ("launch_ros.event_handlers.on_state_transition", &["OnStateTransition"]),
        ("launch_ros.descriptions.composable_node", &["ComposableNode"]),
    ];
    for (m, names) in submods {
        if *m == name {
            return r(names);
        }
    }
    // generated interface modules: <pkg>.msg / <pkg>.srv / <pkg>.action
    if let Some((pkg, kind)) = name.rsplit_once('.')
        && matches!(kind, "msg" | "srv" | "action")
        && !pkg.contains('.')
        && interface_exists(pkg, kind)
    {
        return Some((format!("from rost2_msg import _interface_module as _m\nglobals().update(_m({pkg:?}, {kind:?}))\n"), true));
    }
    None
}

fn interface_exists(pkg: &str, kind: &str) -> bool {
    let prefixes = std::env::var("AMENT_PREFIX_PATH").unwrap_or_default();
    prefixes.split(':').filter(|p| !p.is_empty()).any(|p| std::path::Path::new(p).join("share").join(pkg).join(kind).is_dir())
}

const LAUNCH_ACTIONS: &[(&str, &str)] = &[
    ("append_environment_variable", "AppendEnvironmentVariable"),
    ("declare_launch_argument", "DeclareLaunchArgument"),
    ("emit_event", "EmitEvent"),
    ("execute_local", "ExecuteLocal"),
    ("execute_process", "ExecuteProcess"),
    ("group_action", "GroupAction"),
    ("include_launch_description", "IncludeLaunchDescription"),
    ("log", "Log"),
    ("log", "LogDebug"),
    ("log", "LogError"),
    ("log", "LogInfo"),
    ("log", "LogInterface"),
    ("log", "LogWarning"),
    ("log_info", "LogInfo"),
    ("for_loop", "ForEach"),
    ("for_loop", "ForLoop"),
    ("replace_environment_variables", "ReplaceEnvironmentVariables"),
    ("declare_boolean_launch_argument", "DeclareBooleanLaunchArgument"),
    ("opaque_coroutine", "OpaqueCoroutine"),
    ("opaque_function", "OpaqueFunction"),
    ("pop_environment", "PopEnvironment"),
    ("pop_launch_configurations", "PopLaunchConfigurations"),
    ("push_environment", "PushEnvironment"),
    ("push_launch_configurations", "PushLaunchConfigurations"),
    ("reset_environment", "ResetEnvironment"),
    ("reset_launch_configurations", "ResetLaunchConfigurations"),
    ("register_event_handler", "RegisterEventHandler"),
    ("set_environment_variable", "SetEnvironmentVariable"),
    ("set_launch_configuration", "SetLaunchConfiguration"),
    ("shutdown_action", "Shutdown"),
    ("timer_action", "TimerAction"),
    ("unregister_event_handler", "UnregisterEventHandler"),
    ("unset_environment_variable", "UnsetEnvironmentVariable"),
    ("unset_launch_configuration", "UnsetLaunchConfiguration"),
];

const LAUNCH_SUBSTITUTIONS: &[(&str, &str)] = &[
    ("boolean_substitution", "AllSubstitution"),
    ("boolean_substitution", "AndSubstitution"),
    ("boolean_substitution", "AnySubstitution"),
    ("anon_name", "AnonName"),
    ("command", "Command"),
    ("equals_substitution", "EqualsSubstitution"),
    ("environment_variable", "EnvironmentVariable"),
    ("file_content", "FileContent"),
    ("find_executable", "FindExecutable"),
    ("if_else_substitution", "IfElseSubstitution"),
    ("launch_configuration", "LaunchConfiguration"),
    ("launch_log_dir", "LaunchLogDir"),
    ("local_substitution", "LocalSubstitution"),
    ("boolean_substitution", "NotSubstitution"),
    ("not_equals_substitution", "NotEqualsSubstitution"),
    ("boolean_substitution", "OrSubstitution"),
    ("path_join_substitution", "PathJoinSubstitution"),
    ("path_join_substitution", "PathSubstitution"),
    ("string_join_substitution", "StringJoinSubstitution"),
    ("for_loop_var", "ForEachVar"),
    ("for_loop_var", "ForLoopIndex"),
    ("python_expression", "PythonExpression"),
    ("substitution_failure", "SubstitutionFailure"),
    ("text_substitution", "TextSubstitution"),
    ("this_launch_file", "ThisLaunchFile"),
    ("this_launch_file_dir", "ThisLaunchFileDir"),
];

const ROS_ACTIONS: &[(&str, &str)] = &[
    ("composable_node_container", "ComposableNodeContainer"),
    ("lifecycle_node", "LifecycleNode"),
    ("lifecycle_transition", "LifecycleTransition"),
    ("load_composable_nodes", "LoadComposableNodes"),
    ("node", "Node"),
    ("push_ros_namespace", "PushROSNamespace"),
    ("ros_timer", "RosTimer"),
    ("set_parameter", "SetParameter"),
    ("set_parameters_from_file", "SetParametersFromFile"),
    ("set_remap", "SetRemap"),
    ("set_ros_log_dir", "SetROSLogDir"),
    ("set_use_sim_time", "SetUseSimTime"),
];

// ---------------------------------------------------------------------------
// interpreter

fn build_interpreter() -> Interpreter {
    let builder = InterpreterBuilder::new();
    let defs = rustpython_stdlib::stdlib_module_defs(&builder.ctx);
    let me = _rost2::module_def(&builder.ctx);
    builder
        .add_native_modules(&defs)
        .add_native_module(me)
        .add_frozen_modules(rustpython_pylib::FROZEN_STDLIB)
        .init_hook(|vm| {
            use rustpython_vm::common::rc::PyRc;
            if let Some(state) = PyRc::get_mut(&mut vm.state) {
                state.config.paths.stdlib_dir = Some(rustpython_pylib::LIB_PATH.to_owned());
            }
        })
        .build()
}

/// Run `f` with the VM (creating the interpreter on first use; re-entrant).
fn with_vm<R>(f: impl FnOnce(&VirtualMachine) -> R) -> R {
    let cur = VM.with(|v| v.get());
    if !cur.is_null() {
        return f(unsafe { &*cur });
    }
    INTERP.with(|cell| {
        if cell.get().is_null() {
            cell.set(Box::leak(Box::new(build_interpreter())));
            crate::process::reinstall_signal_handlers();
        }
        let interp = unsafe { &*cell.get() };
        interp.enter(|vm| {
            VM.with(|v| v.set(vm as *const VirtualMachine));
            let r = (|| {
                if CORE.with(|c| c.borrow().is_none()) {
                    let t = std::time::Instant::now();
                    let scope = vm.new_scope_with_builtins();
                    if let Err(e) = vm.run_string(scope, BOOTSTRAP, "<rost2 bootstrap>") {
                        vm.print_exception(&e);
                    }
                    match vm.import("rost2_launch_core", 0) {
                        Ok(m) => CORE.with(|c| *c.borrow_mut() = Some(m)),
                        Err(e) => vm.print_exception(&e),
                    }
                    // importing `signal` (or the VM itself) replaces our handlers
                    crate::process::reinstall_signal_handlers();
                    crate::logging::logger("launch").debug(&format!("embedded Python ready in {:?}", t.elapsed()));
                }
                f(vm)
            })();
            VM.with(|v| v.set(std::ptr::null()));
            r
        })
    })
}

fn core(vm: &VirtualMachine) -> PyResult<PyObjectRef> {
    CORE.with(|c| c.borrow().clone()).ok_or_else(|| vm.new_runtime_error("rost2 launch shim failed to load"))
}

fn core_call(vm: &VirtualMachine, name: &'static str, args: Vec<PyObjectRef>) -> PyResult<PyObjectRef> {
    let f = core(vm)?.get_attr(name, vm)?;
    f.call(rustpython_vm::function::FuncArgs::from(args), vm)
}

fn exc_kind(name: &str) -> &'static str {
    const KNOWN: &[&str] = &[
        "RuntimeError", "ValueError", "TypeError", "KeyError", "AttributeError", "NameError", "SyntaxError", "ImportError",
        "ModuleNotFoundError", "FileNotFoundError", "OSError", "IndexError", "ZeroDivisionError", "AssertionError",
        "NotImplementedError", "SubstitutionFailure", "PackageNotFoundError", "InvalidPythonLaunchFileError",
        "InvalidLaunchFileError", "InvalidFrontendLaunchFileError", "Exception",
    ];
    KNOWN.iter().find(|k| **k == name).copied().unwrap_or_else(|| Box::leak(name.to_string().into_boxed_str()))
}

fn to_err(vm: &VirtualMachine, e: PyBaseExceptionRef) -> LaunchError {
    let kind = exc_kind(&e.class().name());
    let msg = e.as_object().str(vm).map(|s| s.as_str().to_string()).unwrap_or_default();
    if crate::logging::is_debug()
        && let Ok(tb) = core_call(vm, "_format_exc", vec![e.clone().into()])
    {
        crate::logging::logger("launch").debug(&pystr(&tb));
    }
    LaunchError::kind(kind, msg)
}

fn pystr(o: &PyObjectRef) -> String {
    match o.downcast_ref::<PyStr>() {
        Some(s) => s.as_str().to_string(),
        None => String::new(),
    }
}

/// Make `exec`/`ctx` current for natives while running `f`.
fn with_current<R>(exec: Option<*mut Executor>, ctx: Option<*mut LaunchContext>, f: impl FnOnce() -> R) -> R {
    let old_e = EXEC.with(|c| c.get());
    let old_c = CTX.with(|c| c.get());
    if let Some(e) = exec {
        EXEC.with(|c| c.set(e));
        CTX.with(|c| c.set(std::ptr::null_mut()));
    }
    if let Some(c) = ctx {
        CTX.with(|x| x.set(c));
    }
    let r = f();
    EXEC.with(|c| c.set(old_e));
    CTX.with(|c| c.set(old_c));
    r
}

/// The context the natives operate on.
fn cur_ctx<'a>() -> Option<&'a mut LaunchContext> {
    let c = CTX.with(|c| c.get());
    if !c.is_null() {
        return Some(unsafe { &mut *c });
    }
    let e = EXEC.with(|c| c.get());
    if !e.is_null() {
        return Some(unsafe { &mut (*e).ctx });
    }
    None
}

fn cur_exec<'a>() -> Option<&'a mut Executor> {
    let e = EXEC.with(|c| c.get());
    if e.is_null() { None } else { Some(unsafe { &mut *e }) }
}

fn env_in(vm: &VirtualMachine) -> PyResult<()> {
    if let Some(ctx) = cur_ctx() {
        let d = vm.ctx.new_dict();
        for (k, v) in &ctx.env {
            d.set_item(k.as_str(), vm.ctx.new_str(v.as_str()).into(), vm)?;
        }
        core_call(vm, "_env_in", vec![d.into()])?;
    }
    Ok(())
}

fn env_out(vm: &VirtualMachine) -> PyResult<()> {
    if let Some(ctx) = cur_ctx() {
        let d = core_call(vm, "_env_out", vec![])?;
        if let Some(d) = d.downcast_ref::<PyDict>() {
            let mut env = std::collections::BTreeMap::new();
            for (k, v) in d.items_vec() {
                env.insert(pystr(&k), pystr(&v));
            }
            ctx.env = env;
        }
    }
    Ok(())
}

/// Call a Python callable with the launch context current and the
/// environment synchronised both ways.
fn call_with_ctx(vm: &VirtualMachine, f: &PyObjectRef, args: Vec<PyObjectRef>) -> PyResult<PyObjectRef> {
    env_in(vm)?;
    let r = f.call(rustpython_vm::function::FuncArgs::from(args), vm);
    env_out(vm)?;
    r
}

fn context_obj(vm: &VirtualMachine) -> PyResult<PyObjectRef> {
    core_call(vm, "_context", vec![])
}

// ---------------------------------------------------------------------------
// Python -> Rust conversion of description dicts

fn get(vm: &VirtualMachine, d: &PyObjectRef, key: &str) -> PyResult<Option<PyObjectRef>> {
    let Some(dict) = d.downcast_ref::<PyDict>() else { return Ok(None) };
    Ok(dict.get_item_opt(key, vm)?.filter(|v| !vm.is_none(v)))
}

fn get_str(vm: &VirtualMachine, d: &PyObjectRef, key: &str) -> PyResult<Option<String>> {
    Ok(get(vm, d, key)?.map(|v| pystr(&v)))
}

fn get_bool(vm: &VirtualMachine, d: &PyObjectRef, key: &str) -> PyResult<bool> {
    Ok(match get(vm, d, key)? {
        Some(v) => v.is(&vm.ctx.true_value),
        None => false,
    })
}

fn list(o: &PyObjectRef) -> Vec<PyObjectRef> {
    if let Some(l) = o.downcast_ref::<PyList>() {
        return l.borrow_vec().to_vec();
    }
    if let Some(t) = o.downcast_ref::<PyTuple>() {
        return t.as_slice().to_vec();
    }
    vec![]
}

fn rerr(vm: &VirtualMachine, e: LaunchError) -> PyBaseExceptionRef {
    vm.new_runtime_error(e.msg)
}

pub fn to_val(vm: &VirtualMachine, o: &PyObjectRef) -> PyResult<Val> {
    if vm.is_none(o) {
        return Ok(Val::None);
    }
    if o.is(&vm.ctx.true_value) {
        return Ok(Val::Bool(true));
    }
    if o.is(&vm.ctx.false_value) {
        return Ok(Val::Bool(false));
    }
    if let Some(i) = o.downcast_ref::<PyInt>() {
        return Ok(Val::Int(i.try_to_primitive::<i64>(vm)?));
    }
    if let Some(f) = o.downcast_ref::<PyFloat>() {
        return Ok(Val::Float(f.to_f64()));
    }
    if let Some(s) = o.downcast_ref::<PyStr>() {
        return Ok(Val::Str(s.as_str().to_string()));
    }
    if let Some(b) = o.downcast_ref::<PyBytes>() {
        return Ok(Val::Bytes(b.as_bytes().to_vec()));
    }
    if let Some(l) = o.downcast_ref::<PyList>() {
        return Ok(Val::List(l.borrow_vec().iter().map(|x| to_val(vm, x)).collect::<PyResult<_>>()?));
    }
    if let Some(t) = o.downcast_ref::<PyTuple>() {
        return Ok(Val::Tuple(t.as_slice().iter().map(|x| to_val(vm, x)).collect::<PyResult<_>>()?));
    }
    if let Some(d) = o.downcast_ref::<PyDict>() {
        let mut out = vec![];
        for (k, v) in d.items_vec() {
            out.push((to_val(vm, &k)?, to_val(vm, &v)?));
        }
        return Ok(Val::Dict(out));
    }
    // mappings / iterables (e.g. os.environ, dict views)
    if let Ok(items) = o.get_attr("items", vm)
        && let Ok(it) = items.call((), vm)
        && let Ok(l) = vm.ctx.types.list_type.as_object().call((it,), vm)
    {
        let mut out = vec![];
        for pair in list(&l) {
            let p = list(&pair);
            if p.len() == 2 {
                out.push((to_val(vm, &p[0])?, to_val(vm, &p[1])?));
            }
        }
        return Ok(Val::Dict(out));
    }
    Ok(Val::Str(o.str(vm)?.as_str().to_string()))
}

pub fn from_val(vm: &VirtualMachine, v: &Val) -> PyObjectRef {
    match v {
        Val::None => vm.ctx.none(),
        Val::Bool(b) => vm.ctx.new_bool(*b).into(),
        Val::Int(i) => vm.ctx.new_int(*i).into(),
        Val::Float(f) => vm.ctx.new_float(*f).into(),
        Val::Str(s) => vm.ctx.new_str(s.as_str()).into(),
        Val::Bytes(b) => vm.ctx.new_bytes(b.clone()).into(),
        Val::List(l) => vm.ctx.new_list(l.iter().map(|x| from_val(vm, x)).collect()).into(),
        Val::Tuple(l) => vm.ctx.new_tuple(l.iter().map(|x| from_val(vm, x)).collect()).into(),
        Val::Dict(d) => {
            let dict = vm.ctx.new_dict();
            for (k, v) in d {
                let _ = dict.set_item(&*from_val(vm, k), from_val(vm, v), vm);
            }
            dict.into()
        }
    }
}

fn conv_subs(vm: &VirtualMachine, o: &PyObjectRef) -> PyResult<Subs> {
    list(o).iter().map(|s| conv_subst(vm, s)).collect()
}

fn conv_opt_subs(vm: &VirtualMachine, d: &PyObjectRef, key: &str) -> PyResult<Option<Subs>> {
    match get(vm, d, key)? {
        Some(v) => Ok(Some(conv_subs(vm, &v)?)),
        None => Ok(None),
    }
}

fn req_subs(vm: &VirtualMachine, d: &PyObjectRef, key: &str) -> PyResult<Subs> {
    Ok(conv_opt_subs(vm, d, key)?.unwrap_or_default())
}

fn conv_subst(vm: &VirtualMachine, d: &PyObjectRef) -> PyResult<Subst> {
    let k = get_str(vm, d, "k")?.unwrap_or_default();
    Ok(match k.as_str() {
        "Text" => Subst::Text(get_str(vm, d, "text")?.unwrap_or_default()),
        "LaunchConfiguration" => Subst::LaunchConfig { name: req_subs(vm, d, "name")?, default: conv_opt_subs(vm, d, "default")? },
        "Env" => Subst::Env { name: req_subs(vm, d, "name")?, default: conv_opt_subs(vm, d, "default")? },
        "FindPackageShare" => Subst::FindPkgShare(req_subs(vm, d, "pkg")?),
        "FindPackagePrefix" => Subst::FindPkgPrefix(req_subs(vm, d, "pkg")?),
        "ExecInPkg" => Subst::ExecInPkg { exec: req_subs(vm, d, "exec")?, pkg: req_subs(vm, d, "pkg")? },
        "FindExec" => Subst::FindExec(req_subs(vm, d, "name")?),
        "ThisLaunchFile" => Subst::ThisLaunchFile,
        "ThisLaunchFileDir" => Subst::ThisLaunchFileDir,
        "LaunchLogDir" => Subst::LaunchLogDir,
        "PathJoin" => {
            let parts = get(vm, d, "parts")?.map(|p| list(&p)).unwrap_or_default();
            Subst::PathJoin(parts.iter().map(|p| conv_subs(vm, p)).collect::<PyResult<_>>()?)
        }
        "StringJoin" => {
            let parts = get(vm, d, "parts")?.map(|p| list(&p)).unwrap_or_default();
            Subst::StringJoin { parts: parts.iter().map(|p| conv_subs(vm, p)).collect::<PyResult<_>>()?, delimiter: req_subs(vm, d, "delimiter")? }
        }
        "LoopVar" => Subst::LoopVar { name: req_subs(vm, d, "name")?, default: conv_opt_subs(vm, d, "default")?, index: get_bool(vm, d, "index")? },
        "PythonExpr" => Subst::PythonExpr { expr: req_subs(vm, d, "expr")?, modules: req_subs(vm, d, "modules")? },
        "Command" => Subst::Command { cmd: req_subs(vm, d, "cmd")?, on_stderr: req_subs(vm, d, "on_stderr")? },
        "Anon" => Subst::Anon(req_subs(vm, d, "name")?),
        "Equals" => Subst::Equals(req_subs(vm, d, "left")?, req_subs(vm, d, "right")?),
        "NotEquals" => Subst::NotEquals(req_subs(vm, d, "left")?, req_subs(vm, d, "right")?),
        "IfElse" => Subst::IfElse { cond: req_subs(vm, d, "cond")?, then: req_subs(vm, d, "then")?, otherwise: req_subs(vm, d, "else")? },
        "Not" => Subst::Not(req_subs(vm, d, "value")?),
        "And" => Subst::And(req_subs(vm, d, "left")?, req_subs(vm, d, "right")?),
        "Or" => Subst::Or(req_subs(vm, d, "left")?, req_subs(vm, d, "right")?),
        "Any" | "All" => {
            let args = get(vm, d, "args")?.map(|p| list(&p)).unwrap_or_default();
            let a: Vec<Subs> = args.iter().map(|p| conv_subs(vm, p)).collect::<PyResult<_>>()?;
            if k == "Any" { Subst::Any(a) } else { Subst::All(a) }
        }
        "FileContent" => Subst::FileContent(req_subs(vm, d, "path")?),
        "Local" => Subst::Local { expr: get_str(vm, d, "expr")?.unwrap_or_default(), description: get_str(vm, d, "desc")? },
        "Param" => Subst::Param { name: req_subs(vm, d, "name")?, default: conv_opt_subs(vm, d, "default")? },
        _ => Subst::Py(PyRef(get(vm, d, "obj")?.unwrap_or_else(|| d.clone()))),
    })
}

fn conv_typed(vm: &VirtualMachine, d: &PyObjectRef) -> PyResult<Typed> {
    let t = get_str(vm, d, "t")?.unwrap_or_default();
    let v = get(vm, d, "v")?;
    Ok(match t.as_str() {
        "subs" => Typed::Subs(v.map(|v| conv_subs(vm, &v)).transpose()?.unwrap_or_default()),
        "list" => Typed::List(v.map(|v| list(&v)).unwrap_or_default().iter().map(|x| conv_typed(vm, x)).collect::<PyResult<_>>()?),
        _ => Typed::Lit(match v {
            Some(v) => to_val(vm, &v)?,
            None => Val::None,
        }),
    })
}

fn conv_cond(vm: &VirtualMachine, d: Option<PyObjectRef>) -> PyResult<Option<Condition>> {
    let Some(d) = d else { return Ok(None) };
    let k = get_str(vm, &d, "k")?.unwrap_or_default();
    Ok(Some(match k.as_str() {
        "If" => Condition::If(req_subs(vm, &d, "expr")?),
        "Unless" => Condition::Unless(req_subs(vm, &d, "expr")?),
        "LcEquals" => Condition::LcEquals {
            name: get_str(vm, &d, "name")?.unwrap_or_default(),
            expected: conv_opt_subs(vm, &d, "expected")?,
            negate: get_bool(vm, &d, "negate")?,
        },
        _ => Condition::Py(PyRef(get(vm, &d, "obj")?.unwrap_or(d))),
    }))
}

fn vtype(vm: &VirtualMachine, d: &PyObjectRef, key: &str) -> PyResult<Option<VType>> {
    match get_str(vm, d, key)? {
        Some(t) => VType::from_identifier(&t).map_err(|e| rerr(vm, e)),
        None => Ok(None),
    }
}

fn conv_pvalue(vm: &VirtualMachine, d: &PyObjectRef) -> PyResult<PValue> {
    let p = get_str(vm, d, "p")?.unwrap_or_default();
    let v = get(vm, d, "v")?;
    Ok(match p.as_str() {
        "subs" => PValue::Subs(v.map(|v| conv_subs(vm, &v)).transpose()?.unwrap_or_default()),
        "lit" => PValue::Lit(v.map(|v| to_val(vm, &v)).transpose()?.unwrap_or(Val::None)),
        "seq" => PValue::Seq(v.map(|v| list(&v)).unwrap_or_default().iter().map(|x| to_val(vm, x)).collect::<PyResult<_>>()?),
        "subsseq" => PValue::SubsSeq(v.map(|v| list(&v)).unwrap_or_default().iter().map(|x| conv_subs(vm, x)).collect::<PyResult<_>>()?),
        _ => PValue::Desc {
            value: match v {
                Some(v) => conv_typed(vm, &v)?,
                None => Typed::Lit(Val::None),
            },
            vtype: vtype(vm, d, "vtype")?,
        },
    })
}

fn conv_params(vm: &VirtualMachine, o: Option<PyObjectRef>) -> PyResult<Option<Vec<ParamEntry>>> {
    let Some(o) = o else { return Ok(None) };
    let mut out = vec![];
    for p in list(&o) {
        let k = get_str(vm, &p, "k")?.unwrap_or_default();
        out.push(match k.as_str() {
            "dict" => {
                let mut items = vec![];
                for it in get(vm, &p, "items")?.map(|i| list(&i)).unwrap_or_default() {
                    let pair = list(&it);
                    items.push((conv_subs(vm, &pair[0])?, conv_pvalue(vm, &pair[1])?));
                }
                ParamEntry::Dict(items)
            }
            "file" => ParamEntry::File {
                path: req_subs(vm, &p, "path")?,
                allow_substs: match get(vm, &p, "allow")? {
                    Some(a) => conv_typed(vm, &a)?,
                    None => Typed::Lit(Val::Bool(false)),
                },
                cache: match get(vm, &p, "obj")? {
                    Some(o) => Some(PFCACHE.with(|m| {
                        m.borrow_mut().entry(o.get_id()).or_insert_with(|| (o.clone(), Rc::default())).1.clone()
                    })),
                    None => None,
                },
            },
            _ => ParamEntry::Rule {
                name: req_subs(vm, &p, "name")?,
                value: match get(vm, &p, "value")? {
                    Some(v) => conv_typed(vm, &v)?,
                    None => Typed::Lit(Val::None),
                },
                vtype: vtype(vm, &p, "vtype")?,
            },
        });
    }
    Ok(Some(out))
}

fn conv_pairs(vm: &VirtualMachine, o: Option<PyObjectRef>) -> PyResult<Vec<(Subs, Subs)>> {
    let mut out = vec![];
    for it in o.map(|o| list(&o)).unwrap_or_default() {
        let p = list(&it);
        if p.len() == 2 {
            out.push((conv_subs(vm, &p[0])?, conv_subs(vm, &p[1])?));
        }
    }
    Ok(out)
}

fn conv_entities(vm: &VirtualMachine, o: &PyObjectRef) -> PyResult<Vec<Entity>> {
    list(o).iter().map(|e| conv_entity(vm, e)).collect()
}

pub fn conv_entity(vm: &VirtualMachine, d: &PyObjectRef) -> PyResult<Entity> {
    let k = get_str(vm, d, "k")?.unwrap_or_default();
    let obj = get(vm, d, "obj")?;
    match k.as_str() {
        "LaunchDescription" => {
            let id = obj.as_ref().map(|o| o.get_id());
            if let Some(id) = id
                && let Some(ld) = DESCS.with(|m| m.borrow().get(&id).map(|x| x.1.clone()))
            {
                return Ok(Entity::Desc(ld));
            }
            let ents = match get(vm, d, "entities")? {
                Some(e) => conv_entities(vm, &e)?,
                None => vec![],
            };
            let ld = Rc::new(LaunchDescription {
                entities: RefCell::new(ents),
                deprecated: get_str(vm, d, "deprecated")?,
                py: obj.clone().map(PyRef),
            });
            if let (Some(id), Some(o)) = (id, obj) {
                DESCS.with(|m| m.borrow_mut().insert(id, (o, ld.clone())));
            }
            Ok(Entity::Desc(ld))
        }
        "PyEntity" => Ok(Entity::Py(PyRef(obj.unwrap_or_else(|| d.clone())))),
        _ => Ok(Entity::Action(conv_action(vm, d)?)),
    }
}

fn conv_handler(vm: &VirtualMachine, d: &PyObjectRef) -> PyResult<Rc<EventHandler>> {
    let obj = get(vm, d, "obj")?;
    if let Some(o) = &obj
        && let Some(h) = HANDLERS.with(|m| m.borrow().get(&o.get_id()).map(|x| x.1.clone()))
    {
        return Ok(h);
    }
    let k = get_str(vm, d, "k")?.unwrap_or_default();
    let target = |vm: &VirtualMachine| -> PyResult<TargetMatcher> {
        Ok(match get(vm, d, "target")? {
            None => TargetMatcher::Any,
            Some(t) => match get(vm, &t, "action")? {
                Some(a) => TargetMatcher::Action(action_for_obj(vm, &a)?),
                None => TargetMatcher::Py(PyRef(get(vm, &t, "py")?.unwrap_or(t))),
            },
        })
    };
    let body = |vm: &VirtualMachine| -> PyResult<Body> {
        Ok(match get(vm, d, "body")? {
            None => Body::Entities(vec![]),
            Some(b) => match get(vm, &b, "py")? {
                Some(f) => Body::Py(PyRef(f)),
                None => Body::Entities(match get(vm, &b, "entities")? {
                    Some(e) => conv_entities(vm, &e)?,
                    None => vec![],
                }),
            },
        })
    };
    let mut h = match k.as_str() {
        "OnProcessStart" => EventHandler::new(Matcher::ProcessStart(target(vm)?), body(vm)?, "OnProcessStart"),
        "OnProcessExit" => EventHandler::new(Matcher::ProcessExit(target(vm)?), body(vm)?, "OnProcessExit"),
        "OnExecutionComplete" => EventHandler::new(Matcher::ExecutionComplete(target(vm)?), body(vm)?, "OnExecutionComplete"),
        "OnShutdown" => EventHandler::new(Matcher::Shutdown, body(vm)?, "OnShutdown"),
        "OnProcessIO" => EventHandler::new(
            Matcher::ProcessIO(target(vm)?),
            Body::PyIO {
                stdout: get(vm, d, "stdout")?.map(PyRef),
                stderr: get(vm, d, "stderr")?.map(PyRef),
                stdin: get(vm, d, "stdin")?.map(PyRef),
            },
            "OnProcessIO",
        ),
        "EventHandler" => EventHandler::new(
            Matcher::Py(PyRef(get(vm, d, "matcher")?.unwrap_or_else(|| vm.ctx.none()))),
            Body::Entities(match get(vm, d, "entities")? {
                Some(e) => conv_entities(vm, &e)?,
                None => vec![],
            }),
            "EventHandler",
        ),
        "OnStateTransition" => {
            let ents = match get(vm, d, "entities")? {
                Some(e) => conv_entities(vm, &e)?,
                None => vec![],
            };
            let m = match get(vm, d, "matcher")? {
                Some(f) => Matcher::Py(PyRef(f)),
                None => Matcher::StateTransition {
                    target: match get(vm, d, "target")? {
                        Some(t) => Some(action_for_obj(vm, &t)?),
                        None => None,
                    },
                    transition: get_str(vm, d, "transition")?,
                    start: get_str(vm, d, "start")?,
                    goal: get_str(vm, d, "goal")?,
                },
            };
            EventHandler::new(m, Body::Entities(ents), "OnStateTransition")
        }
        _ => {
            // a Python BaseEventHandler subclass: matches()/handle() in Python
            let o = obj.clone().unwrap_or_else(|| d.clone());
            EventHandler::new(Matcher::Py(PyRef(o.get_attr("matches", vm)?)), Body::Py(PyRef(o.get_attr("handle", vm)?)), "EventHandler")
        }
    };
    h.handle_once = get_bool(vm, d, "once")?;
    h.py = obj.clone().map(PyRef);
    let h = Rc::new(h);
    if let Some(o) = obj {
        HANDLERS.with(|m| m.borrow_mut().insert(o.get_id(), (o, h.clone())));
    }
    Ok(h)
}

fn proc_matcher(vm: &VirtualMachine, d: Option<PyObjectRef>) -> PyResult<ProcMatcher> {
    let Some(d) = d else { return Ok(ProcMatcher::All) };
    if let Some(a) = get(vm, &d, "action")? {
        return Ok(ProcMatcher::Action(Rc::as_ptr(&action_for_obj(vm, &a)?) as usize));
    }
    if let Some(n) = get_str(vm, &d, "name")? {
        return Ok(ProcMatcher::Name(n));
    }
    if let Some(p) = get(vm, &d, "pid")? {
        return Ok(ProcMatcher::Pid(to_val(vm, &p).ok().and_then(|v| if let Val::Int(i) = v { Some(i as u32) } else { None }).unwrap_or(0)));
    }
    if let Some(e) = get_str(vm, &d, "executable")? {
        return Ok(ProcMatcher::Executable(e));
    }
    match get(vm, &d, "py")? {
        Some(f) => Ok(ProcMatcher::Py(PyRef(f))),
        None => Ok(ProcMatcher::All),
    }
}

fn conv_event(vm: &VirtualMachine, d: &PyObjectRef) -> PyResult<Rc<Event>> {
    let k = get_str(vm, d, "k")?.unwrap_or_default();
    Ok(Rc::new(match k.as_str() {
        "Shutdown" => Event::Shutdown { reason: get_str(vm, d, "reason")?.unwrap_or_default(), due_to_sigint: get_bool(vm, d, "due_to_sigint")? },
        "ShutdownProcess" => Event::ShutdownProcess(proc_matcher(vm, get(vm, d, "matcher")?)?),
        "SignalProcess" => {
            let sig = get(vm, d, "signal")?.and_then(|s| to_val(vm, &s).ok()).and_then(|v| if let Val::Int(i) = v { Some(i as i32) } else { None }).unwrap_or(9);
            Event::SignalProcess(proc_matcher(vm, get(vm, d, "matcher")?)?, sig)
        }
        "ChangeState" => {
            let m = get(vm, d, "matcher")?.unwrap_or_else(|| vm.ctx.none());
            let nm = if let Some(n) = get_str(vm, &m, "name")? {
                NodeMatcher::Name(n)
            } else if let Some(a) = get(vm, &m, "action")? {
                NodeMatcher::Action(Rc::as_ptr(&action_for_obj(vm, &a)?) as usize)
            } else {
                NodeMatcher::Py(PyRef(get(vm, &m, "py")?.unwrap_or(m)))
            };
            let tid = get(vm, d, "transition_id")?.and_then(|s| to_val(vm, &s).ok()).and_then(|v| if let Val::Int(i) = v { Some(i as u8) } else { None }).unwrap_or(0);
            Event::ChangeState { node_matcher: nm, transition_id: tid }
        }
        _ => Event::Py(PyRef(get(vm, d, "obj")?.unwrap_or_else(|| d.clone()))),
    }))
}

/// The Rust action for a Python action object (converting it if needed).
fn action_for_obj(vm: &VirtualMachine, o: &PyObjectRef) -> PyResult<Rc<Action>> {
    if let Some(a) = ACTIONS.with(|m| m.borrow().get(&o.get_id()).map(|x| x.1.clone())) {
        return Ok(a);
    }
    let d = o.get_attr("_ed", vm)?.call((), vm)?;
    conv_action(vm, &d)
}

fn conv_exec(vm: &VirtualMachine, d: &PyObjectRef) -> PyResult<Exec> {
    let cmd: Vec<Subs> = get(vm, d, "cmd")?.map(|c| list(&c)).unwrap_or_default().iter().map(|c| conv_subs(vm, c)).collect::<PyResult<_>>()?;
    let mut x = Exec::new(cmd);
    x.prefix = conv_opt_subs(vm, d, "prefix")?;
    x.name = conv_opt_subs(vm, d, "name")?;
    x.cwd = conv_opt_subs(vm, d, "cwd")?;
    x.env = get(vm, d, "env")?.map(|e| conv_pairs(vm, Some(e))).transpose()?;
    x.additional_env = get(vm, d, "additional_env")?.map(|e| conv_pairs(vm, Some(e))).transpose()?;
    x.shell = get_bool(vm, d, "shell")?;
    if let Some(s) = conv_opt_subs(vm, d, "sigterm_timeout")? {
        x.sigterm_timeout = s;
    }
    if let Some(s) = conv_opt_subs(vm, d, "sigkill_timeout")? {
        x.sigkill_timeout = s;
    }
    x.emulate_tty = get_bool(vm, d, "emulate_tty")?;
    if let Some(o) = get(vm, d, "output")? {
        if let Some(s) = get(vm, &o, "subs")? {
            x.output = Output::Subs(conv_subs(vm, &s)?);
        } else if let Some(dd) = get(vm, &o, "dict")? {
            let mut v = vec![];
            for it in list(&dd) {
                let p = list(&it);
                v.push((pystr(&p[0]), list(&p[1]).iter().map(pystr).collect()));
            }
            x.output = Output::Dict(v);
        }
    }
    if let Some(f) = get_str(vm, d, "output_format")? {
        x.output_format = f;
    }
    x.cached_output = get_bool(vm, d, "cached_output")?;
    x.log_cmd = get_bool(vm, d, "log_cmd")?;
    if let Some(oe) = get(vm, d, "on_exit")? {
        x.on_exit = match get(vm, &oe, "py")? {
            Some(f) => OnExit::Py(PyRef(f)),
            None => OnExit::Entities(match get(vm, &oe, "entities")? {
                Some(e) => conv_entities(vm, &e)?,
                None => vec![],
            }),
        };
    }
    if let Some(r) = get(vm, d, "respawn")? {
        x.respawn = conv_typed(vm, &r)?;
    }
    if let Some(r) = get(vm, d, "respawn_delay")? {
        x.respawn_delay = to_val(vm, &r).ok().and_then(|v| match v {
            Val::Float(f) => Some(f),
            Val::Int(i) => Some(i as f64),
            _ => None,
        });
    }
    if let Some(r) = get(vm, d, "respawn_max_retries")?
        && let Ok(Val::Int(i)) = to_val(vm, &r)
    {
        x.respawn_max_retries = i;
    }
    if let Some(n) = get(vm, d, "node")? {
        let composable = match get(vm, &n, "composable")? {
            Some(c) => Some(list(&c).iter().map(|c| conv_composable(vm, c)).collect::<PyResult<Vec<_>>>()?),
            None => None,
        };
        crate::ros::make_node(
            &mut x,
            crate::ros::NodeArgs {
                package: conv_opt_subs(vm, &n, "package")?,
                executable: req_subs(vm, &n, "executable")?,
                name: conv_opt_subs(vm, &n, "node_name")?,
                namespace: conv_opt_subs(vm, &n, "namespace")?,
                parameters: conv_params(vm, get(vm, &n, "parameters")?)?.unwrap_or_default(),
                remappings: conv_pairs(vm, get(vm, &n, "remappings")?)?,
                ros_arguments: get(vm, &n, "ros_arguments")?.map(|a| list(&a).iter().map(|s| conv_subs(vm, s)).collect::<PyResult<Vec<_>>>()).transpose()?,
                arguments: get(vm, &n, "arguments")?.map(|a| list(&a).iter().map(|s| conv_subs(vm, s)).collect::<PyResult<Vec<_>>>()).transpose()?,
                lifecycle_autostart: get(vm, &n, "autostart")?.map(|a| conv_typed(vm, &a)).transpose()?,
                composable,
            },
        );
    }
    Ok(x)
}

fn conv_composable(vm: &VirtualMachine, d: &PyObjectRef) -> PyResult<ComposableNode> {
    Ok(ComposableNode {
        package: req_subs(vm, d, "package")?,
        plugin: req_subs(vm, d, "plugin")?,
        name: conv_opt_subs(vm, d, "name")?,
        namespace: conv_opt_subs(vm, d, "namespace")?,
        parameters: conv_params(vm, get(vm, d, "parameters")?)?,
        remappings: match get(vm, d, "remappings")? {
            Some(r) => Some(conv_pairs(vm, Some(r))?),
            None => None,
        },
        extra_arguments: conv_params(vm, get(vm, d, "extra_arguments")?)?,
        condition: conv_cond(vm, get(vm, d, "cond")?)?,
        lifecycle_autostart: get(vm, d, "autostart")?.map(|a| conv_typed(vm, &a)).transpose()?,
    })
}

fn conv_action(vm: &VirtualMachine, d: &PyObjectRef) -> PyResult<Rc<Action>> {
    let obj = get(vm, d, "obj")?;
    if let Some(o) = &obj
        && let Some(a) = ACTIONS.with(|m| m.borrow().get(&o.get_id()).map(|x| x.1.clone()))
    {
        return Ok(a);
    }
    let k = get_str(vm, d, "k")?.unwrap_or_default();
    let cond = conv_cond(vm, get(vm, d, "cond")?)?;
    let e = |r: Result<DeclareArg>| r.map_err(|e| rerr(vm, e));
    let kind = match k.as_str() {
        "DeclareLaunchArgument" => {
            let choices = get(vm, d, "choices")?.map(|c| list(&c).iter().map(pystr).collect());
            let mut da = e(DeclareArg::new(get_str(vm, d, "name")?.unwrap_or_default(), conv_opt_subs(vm, d, "default")?, None, None))?;
            da.description = get_str(vm, d, "description")?.unwrap_or_default();
            da.choices = choices;
            Kind::DeclareArg(da)
        }
        "SetLaunchConfiguration" => Kind::SetLaunchConfig { name: req_subs(vm, d, "name")?, value: req_subs(vm, d, "value")? },
        "UnsetLaunchConfiguration" => Kind::UnsetLaunchConfig { name: req_subs(vm, d, "name")? },
        "PushLaunchConfigurations" => Kind::PushLC,
        "PopLaunchConfigurations" => Kind::PopLC,
        "ResetLaunchConfigurations" => Kind::ResetLC(match get(vm, d, "keep")? {
            Some(k) => Some(conv_pairs(vm, Some(k))?),
            None => None,
        }),
        "PushEnvironment" => Kind::PushEnv,
        "PopEnvironment" => Kind::PopEnv,
        "ResetEnvironment" => Kind::ResetEnv,
        "SetEnvironmentVariable" => Kind::SetEnv { name: req_subs(vm, d, "name")?, value: req_subs(vm, d, "value")? },
        "UnsetEnvironmentVariable" => Kind::UnsetEnv { name: req_subs(vm, d, "name")? },
        "AppendEnvironmentVariable" => Kind::AppendEnv {
            name: req_subs(vm, d, "name")?,
            value: req_subs(vm, d, "value")?,
            prepend: match get(vm, d, "prepend")? {
                Some(p) => conv_typed(vm, &p)?,
                None => Typed::Lit(Val::Bool(false)),
            },
            separator: req_subs(vm, d, "separator")?,
        },
        "GroupAction" => Kind::Group(Group {
            actions: match get(vm, d, "actions")? {
                Some(a) => conv_entities(vm, &a)?,
                None => vec![],
            },
            scoped: get_bool(vm, d, "scoped")?,
            forwarding: get_bool(vm, d, "forwarding")?,
            launch_configurations: conv_pairs(vm, get(vm, d, "lc")?)?,
            cached: Default::default(),
        }),
        "IncludeLaunchDescription" => {
            let src = get(vm, d, "source")?.unwrap_or_else(|| vm.ctx.none());
            let kind = match get_str(vm, &src, "kind")?.as_deref() {
                Some("python") => "python",
                Some("frontend") => "frontend",
                _ => "any",
            };
            let preloaded = match get(vm, &src, "preloaded")? {
                Some(p) => match conv_entity(vm, &p)? {
                    Entity::Desc(ld) => Some(ld),
                    other => Some(LaunchDescription::new(vec![other])),
                },
                None => None,
            };
            Kind::Include(Include {
                source: LaunchSource { location: req_subs(vm, &src, "location")?, kind, preloaded, expanded: Default::default(), loaded: Default::default() },
                launch_arguments: conv_pairs(vm, get(vm, d, "args")?)?,
            })
        }
        "Log" => Kind::Log {
            msg: req_subs(vm, d, "msg")?,
            level: req_subs(vm, d, "level")?,
            class: if get_bool(vm, d, "info")? { "LogInfo" } else { "Log" },
        },
        "ReplaceEnvironmentVariables" => Kind::ReplaceEnv(conv_pairs(vm, get(vm, d, "env")?)?),
        "OpaqueFunction" => Kind::Opaque(OpaqueFn::Py {
            function: PyRef(get(vm, d, "function")?.unwrap_or_else(|| vm.ctx.none())),
            args: get(vm, d, "args")?.map(PyRef),
            kwargs: get(vm, d, "kwargs")?.map(PyRef),
        }),
        "TimerAction" => Kind::Timer(Timer {
            period: match get(vm, d, "period")? {
                Some(p) => conv_typed(vm, &p)?,
                None => Typed::Lit(Val::Float(0.0)),
            },
            actions: match get(vm, d, "actions")? {
                Some(a) => conv_entities(vm, &a)?,
                None => vec![],
            },
            cancel_on_shutdown: match get(vm, d, "cancel_on_shutdown")? {
                Some(c) => conv_typed(vm, &c)?,
                None => Typed::Lit(Val::Bool(true)),
            },
            state: Default::default(),
        }),
        "EmitEvent" => Kind::EmitEvent(conv_event(vm, &get(vm, d, "event")?.unwrap_or_else(|| vm.ctx.none()))?),
        "Shutdown" => Kind::Shutdown { reason: req_subs(vm, d, "reason")? },
        "RegisterEventHandler" => Kind::RegisterEventHandler(conv_handler(vm, &get(vm, d, "handler")?.unwrap_or_else(|| vm.ctx.none()))?),
        "UnregisterEventHandler" => Kind::UnregisterEventHandler(conv_handler(vm, &get(vm, d, "handler")?.unwrap_or_else(|| vm.ctx.none()))?),
        "ExecuteProcess" | "Node" | "LifecycleNode" | "ComposableNodeContainer" => Kind::Exec(conv_exec(vm, d)?),
        "LoadComposableNodes" => {
            let nodes = get(vm, d, "nodes")?.map(|n| list(&n)).unwrap_or_default().iter().map(|c| conv_composable(vm, c)).collect::<PyResult<_>>()?;
            let t = get(vm, d, "target")?.unwrap_or_else(|| vm.ctx.none());
            let target = match get(vm, &t, "container")? {
                Some(c) => LoadTarget::Container(action_for_obj(vm, &c)?),
                None => LoadTarget::Subs(req_subs(vm, &t, "subs")?),
            };
            Kind::LoadComposableNodes { nodes, target }
        }
        "LifecycleTransition" => Kind::LifecycleTransition {
            node_names: get(vm, d, "names")?.map(|n| list(&n)).unwrap_or_default().iter().map(|s| conv_subs(vm, s)).collect::<PyResult<_>>()?,
            transition_ids: get(vm, d, "ids")?.map(|n| list(&n)).unwrap_or_default().iter().map(|s| conv_subs(vm, s)).collect::<PyResult<_>>()?,
        },
        "PushROSNamespace" => Kind::PushRosNamespace(req_subs(vm, d, "namespace")?),
        "SetParameter" => Kind::SetParameter {
            name: req_subs(vm, d, "name")?,
            value: conv_pvalue(vm, &get(vm, d, "value")?.unwrap_or_else(|| vm.ctx.none()))?,
        },
        "SetParametersFromFile" => Kind::SetParametersFromFile(req_subs(vm, d, "filename")?),
        "SetRemap" => Kind::SetRemap { src: req_subs(vm, d, "src")?, dst: req_subs(vm, d, "dst")? },
        "SetUseSimTime" => Kind::SetUseSimTime(conv_typed(vm, &get(vm, d, "value")?.unwrap_or_else(|| vm.ctx.none()))?),
        "SetROSLogDir" => Kind::SetRosLogDir(req_subs(vm, d, "dir")?),
        _ => Kind::Py,
    };
    let a = Rc::new(Action { condition: cond, kind, py: obj.clone().map(PyRef), executed: Cell::new(false) });
    if let Some(o) = obj {
        ACTIONS.with(|m| m.borrow_mut().insert(o.get_id(), (o, a.clone())));
    }
    Ok(a)
}

// ---------------------------------------------------------------------------
// Rust -> Python events

fn action_obj(vm: &VirtualMachine, a: &Rc<Action>) -> PyObjectRef {
    a.py.as_ref().map(|p| p.0.clone()).unwrap_or_else(|| vm.ctx.none())
}

fn event_obj(vm: &VirtualMachine, ev: &Rc<Event>) -> PyResult<PyObjectRef> {
    if let Event::Py(p) = &**ev {
        return Ok(p.0.clone());
    }
    let d = vm.ctx.new_dict();
    let s = |x: &str| -> PyObjectRef { vm.ctx.new_str(x).into() };
    let set = |k: &str, v: PyObjectRef| d.set_item(k, v, vm);
    let proc = |p: &ProcInfo| -> PyResult<()> {
        set("action", action_obj(vm, &p.action))?;
        set("name", s(&p.name))?;
        set("cmd", vm.ctx.new_list(p.cmd.iter().map(|c| s(c)).collect()).into())?;
        set("cwd", p.cwd.as_deref().map(s).unwrap_or_else(|| vm.ctx.none()))?;
        let env = vm.ctx.new_dict();
        for (k, v) in &p.env {
            env.set_item(k.as_str(), s(v), vm)?;
        }
        set("env", env.into())?;
        set("pid", vm.ctx.new_int(p.pid).into())?;
        Ok(())
    };
    match &**ev {
        Event::ProcessStarted(p) => {
            set("k", s("ProcessStarted"))?;
            proc(p)?;
        }
        Event::ProcessExited(p, code) => {
            set("k", s("ProcessExited"))?;
            proc(p)?;
            set("returncode", vm.ctx.new_int(*code).into())?;
        }
        Event::ProcessStdout(p, t) | Event::ProcessStderr(p, t) | Event::ProcessStdin(p, t) => {
            let k = match &**ev {
                Event::ProcessStdout(..) => "ProcessStdout",
                Event::ProcessStderr(..) => "ProcessStderr",
                _ => "ProcessStdin",
            };
            set("k", s(k))?;
            proc(p)?;
            set("text", vm.ctx.new_bytes(t.clone()).into())?;
        }
        Event::Shutdown { reason, due_to_sigint } => {
            set("k", s("Shutdown"))?;
            set("reason", s(reason))?;
            set("due_to_sigint", vm.ctx.new_bool(*due_to_sigint).into())?;
        }
        Event::ExecutionComplete(a) => {
            set("k", s("ExecutionComplete"))?;
            set("action", action_obj(vm, a))?;
        }
        Event::TimerEvent(a) => {
            set("k", s("TimerEvent"))?;
            set("timer_action", action_obj(vm, a))?;
        }
        Event::StateTransition(st) => {
            set("k", s("StateTransition"))?;
            set("action", action_obj(vm, &st.action))?;
            set("transition", s(&st.transition))?;
            set("start_state", s(&st.start_state))?;
            set("goal_state", s(&st.goal_state))?;
            set("timestamp", vm.ctx.new_int(st.timestamp).into())?;
        }
        Event::IncludeLaunchDescription(e) => {
            set("k", s("IncludeLaunchDescription"))?;
            let ld = match e {
                Entity::Desc(d) => d.py.as_ref().map(|p| p.0.clone()).unwrap_or_else(|| vm.ctx.none()),
                _ => vm.ctx.none(),
            };
            set("launch_description", ld)?;
        }
        Event::ChangeState { transition_id, .. } => {
            set("k", s("ChangeState"))?;
            set("lifecycle_node_matcher", vm.ctx.none())?;
            set("transition_id", vm.ctx.new_int(*transition_id).into())?;
        }
        Event::ShutdownProcess(_) => {
            set("k", s("ShutdownProcess"))?;
            set("process_matcher", vm.ctx.none())?;
        }
        Event::SignalProcess(_, sig) => {
            set("k", s("SignalProcess"))?;
            set("signal_number", vm.ctx.new_int(*sig).into())?;
            set("process_matcher", vm.ctx.none())?;
        }
        Event::Py(_) => unreachable!(),
    }
    core_call(vm, "_make_event", vec![d.into()])
}

// ---------------------------------------------------------------------------
// public API used by the launch implementation

fn guard<R>(vm: &VirtualMachine, r: PyResult<R>) -> Result<R> {
    r.map_err(|e| to_err(vm, e))
}

fn returned_entities(vm: &VirtualMachine, ret: PyObjectRef) -> PyResult<Vec<Entity>> {
    let ds = core_call(vm, "_ents", vec![ret])?;
    conv_entities(vm, &ds)
}

pub fn repr(p: &PyRef) -> String {
    with_vm(|vm| p.0.repr(vm).map(|s| s.as_str().to_string()).unwrap_or_else(|_| "<object>".into()))
}

pub fn str(p: &PyRef) -> String {
    with_vm(|vm| p.0.str(vm).map(|s| s.as_str().to_string()).unwrap_or_else(|_| "<object>".into()))
}

pub fn describe(p: &PyRef) -> String {
    with_vm(|vm| {
        p.0.get_attr("describe", vm)
            .and_then(|f| f.call((), vm))
            .map(|s| pystr(&s))
            .unwrap_or_else(|_| repr(p))
    })
}

/// `handler.describe()` of a Python event handler: text and entities.
pub fn describe_handler(p: &PyRef) -> Option<(String, Vec<Entity>)> {
    with_vm(|vm| {
        let r = core_call(vm, "_describe_handler", vec![p.0.clone()]).ok()?;
        let parts = list(&r);
        let text = pystr(parts.first()?);
        let ents = returned_entities(vm, parts.get(1)?.clone()).ok()?;
        Some((text, ents))
    })
}

pub fn event_name(p: &PyRef) -> String {
    with_vm(|vm| p.0.get_attr("name", vm).map(|s| pystr(&s)).unwrap_or_else(|_| "launch.event.Event".into()))
}

pub fn perform_subst(ctx: &mut LaunchContext, p: &PyRef) -> Result<String> {
    with_current(None, Some(ctx as *mut _), || {
        with_vm(|vm| {
            guard(vm, (|| {
                let c = context_obj(vm)?;
                let r = call_with_ctx(vm, &p.0.get_attr("perform", vm)?, vec![c])?;
                Ok(r.str(vm)?.as_str().to_string())
            })())
        })
    })
}

pub fn local_lookup(p: &PyRef, key: Option<&str>) -> Result<String> {
    with_vm(|vm| {
        guard(vm, (|| {
            let v = match key {
                Some(k) => p.0.get_item(k, vm)?,
                None => p.0.clone(),
            };
            Ok(v.str(vm)?.as_str().to_string())
        })())
    })
}

pub fn condition_evaluate(ctx: &mut LaunchContext, p: &PyRef) -> Result<bool> {
    with_current(None, Some(ctx as *mut _), || {
        with_vm(|vm| {
            guard(vm, (|| {
                let c = context_obj(vm)?;
                let r = call_with_ctx(vm, &p.0.get_attr("evaluate", vm)?, vec![c])?;
                r.try_to_bool(vm)
            })())
        })
    })
}

pub fn call_action_matcher(p: &PyRef, a: &Rc<Action>) -> Result<bool> {
    with_vm(|vm| guard(vm, (|| p.0.call((action_obj(vm, a),), vm)?.try_to_bool(vm))()))
}

pub fn call_event_matcher(p: &PyRef, ev: &Rc<Event>) -> Result<bool> {
    with_vm(|vm| {
        guard(vm, (|| {
            let e = event_obj(vm, ev)?;
            p.0.call((e,), vm)?.try_to_bool(vm)
        })())
    })
}

pub fn call_handler(ex: &mut Executor, p: &PyRef, ev: &Rc<Event>) -> Result<Vec<Entity>> {
    with_current(Some(ex as *mut _), None, || {
        with_vm(|vm| {
            guard(vm, (|| {
                let e = event_obj(vm, ev)?;
                let c = context_obj(vm)?;
                let r = call_with_ctx(vm, &p.0, vec![e, c])?;
                returned_entities(vm, r)
            })())
        })
    })
}

pub fn call_io_handler(ex: &mut Executor, p: &PyRef, ev: &Rc<Event>) -> Result<Vec<Entity>> {
    with_current(Some(ex as *mut _), None, || {
        with_vm(|vm| {
            guard(vm, (|| {
                let e = event_obj(vm, ev)?;
                let r = call_with_ctx(vm, &p.0, vec![e])?;
                returned_entities(vm, r)
            })())
        })
    })
}

pub fn call_opaque(ex: &mut Executor, f: &PyRef, args: Option<&PyRef>, kwargs: Option<&PyRef>) -> Result<Vec<Entity>> {
    with_current(Some(ex as *mut _), None, || {
        with_vm(|vm| {
            guard(vm, (|| {
                let c = context_obj(vm)?;
                let mut a = vec![c];
                if let Some(x) = args {
                    a.extend(list(&x.0));
                }
                let mut fa = rustpython_vm::function::FuncArgs::from(a);
                if let Some(kw) = kwargs
                    && let Some(d) = kw.0.downcast_ref::<PyDict>()
                {
                    for (k, v) in d.items_vec() {
                        fa.kwargs.insert(pystr(&k).into(), v);
                    }
                }
                env_in(vm)?;
                let r = f.0.call(fa, vm);
                env_out(vm)?;
                returned_entities(vm, r?)
            })())
        })
    })
}

pub fn visit_entity(ex: &mut Executor, p: &PyRef) -> Result<Vec<Entity>> {
    with_current(Some(ex as *mut _), None, || {
        with_vm(|vm| {
            guard(vm, (|| {
                let c = context_obj(vm)?;
                let r = call_with_ctx(vm, &p.0.get_attr("visit", vm)?, vec![c])?;
                returned_entities(vm, r)
            })())
        })
    })
}

pub fn execute_action(ex: &mut Executor, a: &Rc<Action>) -> Result<Vec<Entity>> {
    let Some(p) = a.py.clone() else { return Ok(vec![]) };
    with_current(Some(ex as *mut _), None, || {
        with_vm(|vm| {
            guard(vm, (|| {
                let c = context_obj(vm)?;
                let r = call_with_ctx(vm, &p.0.get_attr("execute", vm)?, vec![c])?;
                returned_entities(vm, r)
            })())
        })
    })
}

fn py_entities_of(p: &PyRef, method: &'static str) -> Vec<Entity> {
    with_vm(|vm| {
        (|| -> PyResult<Vec<Entity>> {
            let r = p.0.get_attr(method, vm)?.call((), vm)?;
            returned_entities(vm, r)
        })()
        .unwrap_or_default()
    })
}

pub fn get_sub_entities(p: &PyRef) -> Vec<Entity> {
    py_entities_of(p, "get_sub_entities")
}

pub fn describe_sub_entities(p: &PyRef) -> Vec<Entity> {
    py_entities_of(p, "describe_sub_entities")
}

pub fn describe_conditional_sub_entities(p: &PyRef) -> Vec<Vec<Entity>> {
    with_vm(|vm| {
        (|| -> PyResult<Vec<Vec<Entity>>> {
            let r = p.0.get_attr("describe_conditional_sub_entities", vm)?.call((), vm)?;
            let mut out = vec![];
            for pair in list(&r) {
                let p = list(&pair);
                if p.len() == 2 {
                    out.push(returned_entities(vm, p[1].clone())?);
                }
            }
            Ok(out)
        })()
        .unwrap_or_default()
    })
}

pub fn eval_expression(ctx: &mut LaunchContext, expr: &str, modules: &[String]) -> Result<String> {
    with_current(None, Some(ctx as *mut _), || {
        with_vm(|vm| {
            guard(vm, (|| {
                let m = vm.ctx.new_list(modules.iter().map(|m| vm.ctx.new_str(m.as_str()).into()).collect());
                let r = core_call(vm, "_eval", vec![vm.ctx.new_str(expr).into(), m.into()])?;
                Ok(pystr(&r))
            })())
        })
    })
}

pub fn load_python_launch_file(path: &str) -> Result<Rc<LaunchDescription>> {
    with_vm(|vm| {
        guard(vm, (|| {
            env_in(vm)?;
            let d = core_call(vm, "_load", vec![vm.ctx.new_str(path).into()]);
            env_out(vm)?;
            match conv_entity(vm, &d?)? {
                Entity::Desc(ld) => Ok(ld),
                other => Ok(LaunchDescription::new(vec![other])),
            }
        })())
    })
}

// ---------------------------------------------------------------------------
// natives

fn lc_to_py(vm: &VirtualMachine, v: &LcVal) -> PyObjectRef {
    match v {
        LcVal::Str(s) => vm.ctx.new_str(s.as_str()).into(),
        LcVal::Params(p) => vm
            .ctx
            .new_list(
                p.borrow()
                    .iter()
                    .map(|g| match g {
                        crate::context::GlobalParam::Value(k, v) => vm.ctx.new_tuple(vec![vm.ctx.new_str(k.as_str()).into(), from_val(vm, v)]).into(),
                        crate::context::GlobalParam::File(f) => vm.ctx.new_str(f.as_str()).into(),
                    })
                    .collect(),
            )
            .into(),
        LcVal::Remaps(r) => vm
            .ctx
            .new_list(r.borrow().iter().map(|(a, b)| vm.ctx.new_tuple(vec![vm.ctx.new_str(a.as_str()).into(), vm.ctx.new_str(b.as_str()).into()]).into()).collect())
            .into(),
        LcVal::Py(p) => p.0.clone(),
    }
}

fn local_to_py(vm: &VirtualMachine, v: &LocalVal) -> PyResult<PyObjectRef> {
    Ok(match v {
        LocalVal::Str(s) => vm.ctx.new_str(s.as_str()).into(),
        LocalVal::StrDict(d) => {
            let dict = vm.ctx.new_dict();
            for (k, v) in d {
                dict.set_item(k.as_str(), vm.ctx.new_str(v.as_str()).into(), vm)?;
            }
            dict.into()
        }
        LocalVal::Event(e) => event_obj(vm, e)?,
        LocalVal::Py(p) => p.0.clone(),
    })
}

fn no_ctx(vm: &VirtualMachine) -> PyBaseExceptionRef {
    vm.new_runtime_error("no launch context is active")
}

#[rustpython_vm::pymodule]
mod _rost2 {
    use super::*;

    #[pyfunction]
    fn shim_source(name: PyObjectRef, vm: &VirtualMachine) -> PyResult<PyObjectRef> {
        Ok(match super::shim_source(&pystr(&name)) {
            Some((src, pkg)) => vm.ctx.new_tuple(vec![vm.ctx.new_str(src).into(), vm.ctx.new_bool(pkg).into()]).into(),
            None => vm.ctx.none(),
        })
    }

    #[pyfunction]
    fn perform(desc: PyObjectRef, vm: &VirtualMachine) -> PyResult<String> {
        let s = conv_subst(vm, &desc)?;
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        env_out(vm)?;
        s.perform(ctx).map_err(|e| vm.new_runtime_error(e.msg))
    }

    #[pyfunction]
    fn describe(subs: PyObjectRef, vm: &VirtualMachine) -> PyResult<String> {
        Ok(crate::subst::describe_subs(&conv_subs(vm, &subs)?))
    }

    #[pyfunction]
    fn perform_typed(desc: PyObjectRef, type_id: PyObjectRef, vm: &VirtualMachine) -> PyResult<PyObjectRef> {
        let t = conv_typed(vm, &desc)?;
        let vt = if vm.is_none(&type_id) { None } else { VType::from_identifier(&pystr(&type_id)).map_err(|e| rerr(vm, e))? };
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        let v = crate::params::perform_typed(ctx, &t, vt).map_err(|e| vm.new_value_error(e.msg))?;
        Ok(from_val(vm, &v))
    }

    #[pyfunction]
    fn eval_condition(desc: PyObjectRef, vm: &VirtualMachine) -> PyResult<bool> {
        let c = conv_cond(vm, Some(desc))?.ok_or_else(|| vm.new_runtime_error("bad condition"))?;
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        c.evaluate(ctx).map_err(|e| vm.new_runtime_error(e.msg))
    }

    #[pyfunction]
    fn lc_get(k: PyObjectRef, vm: &VirtualMachine) -> PyResult<PyObjectRef> {
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        match ctx.lc_get(&pystr(&k)) {
            Some(v) => Ok(lc_to_py(vm, v)),
            None => Err(vm.new_key_error(k)),
        }
    }

    #[pyfunction]
    fn lc_set(k: PyObjectRef, v: PyObjectRef, vm: &VirtualMachine) -> PyResult<()> {
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        let val = if let Some(s) = v.downcast_ref::<PyStr>() { LcVal::Str(s.as_str().to_string()) } else { LcVal::Py(PyRef(v.clone())) };
        ctx.lc_set(&pystr(&k), val);
        Ok(())
    }

    #[pyfunction]
    fn lc_del(k: PyObjectRef, vm: &VirtualMachine) -> PyResult<()> {
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        match ctx.lc.remove(&pystr(&k)) {
            Some(_) => Ok(()),
            None => Err(vm.new_key_error(k)),
        }
    }

    #[pyfunction]
    fn lc_keys(vm: &VirtualMachine) -> PyResult<PyObjectRef> {
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        Ok(vm.ctx.new_list(ctx.lc.keys().into_iter().map(|k| vm.ctx.new_str(k).into()).collect()).into())
    }

    #[pyfunction]
    fn get_locals(vm: &VirtualMachine) -> PyResult<PyObjectRef> {
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        let d = vm.ctx.new_dict();
        for (k, v) in ctx.locals_snapshot() {
            d.set_item(k.as_str(), local_to_py(vm, &v)?, vm)?;
        }
        Ok(d.into())
    }

    #[pyfunction]
    fn extend_locals(d: PyObjectRef, global: PyObjectRef, vm: &VirtualMachine) -> PyResult<()> {
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        let g = global.is(&vm.ctx.true_value);
        if let Some(dict) = d.downcast_ref::<PyDict>() {
            for (k, v) in dict.items_vec() {
                let lv = if let Some(s) = v.downcast_ref::<PyStr>() { LocalVal::Str(s.as_str().to_string()) } else { LocalVal::Py(PyRef(v.clone())) };
                if g {
                    ctx.extend_globals(&pystr(&k), lv);
                } else {
                    ctx.extend_locals(&pystr(&k), lv);
                }
            }
        }
        Ok(())
    }

    #[pyfunction]
    fn argv(vm: &VirtualMachine) -> PyResult<PyObjectRef> {
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        Ok(vm.ctx.new_list(ctx.argv.iter().map(|a| vm.ctx.new_str(a.as_str()).into()).collect()).into())
    }

    #[pyfunction]
    fn noninteractive(vm: &VirtualMachine) -> PyResult<bool> {
        Ok(cur_ctx().ok_or_else(|| no_ctx(vm))?.noninteractive)
    }

    #[pyfunction]
    fn is_shutdown(vm: &VirtualMachine) -> PyResult<bool> {
        Ok(cur_ctx().ok_or_else(|| no_ctx(vm))?.is_shutdown)
    }

    #[pyfunction]
    fn register_event_handler(hd: PyObjectRef, append: PyObjectRef, vm: &VirtualMachine) -> PyResult<()> {
        let h = conv_handler(vm, &hd)?;
        let ex = cur_exec().ok_or_else(|| no_ctx(vm))?;
        if append.is(&vm.ctx.true_value) {
            ex.register_handler_append(h);
        } else {
            ex.register_handler(h);
        }
        Ok(())
    }

    #[pyfunction]
    fn unregister_event_handler(obj: PyObjectRef, vm: &VirtualMachine) -> PyResult<()> {
        let h = HANDLERS.with(|m| m.borrow().get(&obj.get_id()).map(|x| x.1.clone()));
        let ex = cur_exec().ok_or_else(|| no_ctx(vm))?;
        match h {
            Some(h) => ex.unregister_handler(&h).map_err(|e| vm.new_value_error(e.msg)),
            None => Err(vm.new_value_error("deque.remove(x): x not in deque")),
        }
    }

    #[pyfunction]
    fn emit_event(evd: PyObjectRef, vm: &VirtualMachine) -> PyResult<()> {
        let ev = conv_event(vm, &evd)?;
        let ex = cur_exec().ok_or_else(|| no_ctx(vm))?;
        ex.emit(ev);
        Ok(())
    }

    #[pyfunction]
    fn cancel_timer(obj: PyObjectRef, vm: &VirtualMachine) -> PyResult<()> {
        if let Some(a) = ACTIONS.with(|m| m.borrow().get(&obj.get_id()).map(|x| x.1.clone()))
            && let Some(ex) = cur_exec()
        {
            ex.cancel_timer(&a);
        }
        let _ = vm;
        Ok(())
    }

    #[pyfunction]
    fn process_detail(obj: PyObjectRef, what: PyObjectRef, vm: &VirtualMachine) -> PyResult<PyObjectRef> {
        let Some(a) = ACTIONS.with(|m| m.borrow().get(&obj.get_id()).map(|x| x.1.clone())) else { return Ok(vm.ctx.none()) };
        let Some(x) = a.exec() else { return Ok(vm.ctx.none()) };
        let st = x.state.borrow();
        let s = |v: &str| -> PyObjectRef { vm.ctx.new_str(v).into() };
        Ok(match pystr(&what).as_str() {
            "name" => st.final_name.as_deref().map(s).unwrap_or_else(|| vm.ctx.none()),
            "cmd" if !st.final_cmd.is_empty() => vm.ctx.new_list(st.final_cmd.iter().map(|c| s(c)).collect()).into(),
            "returncode" => st.returncode.map(|c| vm.ctx.new_int(c).into()).unwrap_or_else(|| vm.ctx.none()),
            "stdout" => s(&st.stdout_cache),
            "stderr" => s(&st.stderr_cache),
            "node_name" => x.node.as_ref().and_then(|n| n.final_node_name.borrow().clone()).map(|n| s(&n)).unwrap_or_else(|| vm.ctx.none()),
            "node_namespace" => x.node.as_ref().and_then(|n| n.expanded_namespace.borrow().clone()).map(|n| s(&n)).unwrap_or_else(|| vm.ctx.none()),
            "details" if st.final_name.is_some() => {
                let d = vm.ctx.new_dict();
                d.set_item("name", s(st.final_name.as_deref().unwrap_or("")), vm)?;
                d.set_item("cmd", vm.ctx.new_list(st.final_cmd.iter().map(|c| s(c)).collect()).into(), vm)?;
                d.set_item("cwd", st.final_cwd.as_deref().map(s).unwrap_or_else(|| vm.ctx.none()), vm)?;
                d.set_item("pid", st.pid.map(|p| vm.ctx.new_int(p).into()).unwrap_or_else(|| vm.ctx.none()), vm)?;
                d.into()
            }
            _ => vm.ctx.none(),
        })
    }

    #[pyfunction]
    fn evaluate_param_file(fd: PyObjectRef, vm: &VirtualMachine) -> PyResult<String> {
        let p = conv_params(vm, Some(vm.ctx.new_list(vec![fd]).into()))?.unwrap_or_default();
        let ctx = cur_ctx().ok_or_else(|| no_ctx(vm))?;
        match crate::params::evaluate(ctx, &p).map_err(|e| vm.new_runtime_error(e.msg))?.pop() {
            Some(crate::params::Evaluated::File(f)) => Ok(f),
            _ => Ok(String::new()),
        }
    }

    #[pyfunction]
    fn log(name: PyObjectRef, level: PyObjectRef, msg: PyObjectRef, vm: &VirtualMachine) -> PyResult<()> {
        let lvl = match to_val(vm, &level)? {
            Val::Int(10) => crate::logging::Level::Debug,
            Val::Int(30) => crate::logging::Level::Warning,
            Val::Int(40) => crate::logging::Level::Error,
            Val::Int(50) => crate::logging::Level::Critical,
            _ => crate::logging::Level::Info,
        };
        crate::logging::logger(&pystr(&name)).log(lvl, &pystr(&msg));
        Ok(())
    }

    #[pyfunction]
    fn yaml_load(text: PyObjectRef, vm: &VirtualMachine) -> PyResult<PyObjectRef> {
        match crate::val::yaml_load(&pystr(&text)) {
            Ok(v) => Ok(from_val(vm, &v)),
            Err(e) => {
                let yaml_mod = vm.import("yaml", 0)?;
                let cls = yaml_mod.get_attr("YAMLError", vm)?;
                Err(vm.new_exception_msg(cls.downcast().map_err(|_| vm.new_runtime_error("yaml"))?, e.into()))
            }
        }
    }

    #[pyfunction]
    fn yaml_dump(obj: PyObjectRef, vm: &VirtualMachine) -> PyResult<String> {
        Ok(crate::val::yaml_dump(&to_val(vm, &obj)?))
    }

    #[pyfunction]
    fn yaml_dump_full(obj: PyObjectRef, flow: PyObjectRef, sort_keys: PyObjectRef, unicode: PyObjectRef, width: PyObjectRef, safe: PyObjectRef, vm: &VirtualMachine) -> PyResult<String> {
        let opts = crate::val::DumpOpts {
            default_flow_style: flow.is(&vm.ctx.true_value),
            sort_keys: !sort_keys.is(&vm.ctx.false_value),
            allow_unicode: unicode.is(&vm.ctx.true_value),
            width: match to_val(vm, &width)? {
                Val::Int(w) if w > 1 => w as usize,
                _ => 80,
            },
            // SafeDumper keeps its own representers
            quote_strings: !safe.is(&vm.ctx.true_value) && crate::val::quoted_strings_registered(),
        };
        Ok(crate::val::yaml_dump_opts(&to_val(vm, &obj)?, opts))
    }

    #[pyfunction]
    fn interface(pkg: PyObjectRef, kind: PyObjectRef, vm: &VirtualMachine) -> PyResult<PyObjectRef> {
        super::interface_module(vm, &pystr(&pkg), &pystr(&kind))
    }

    #[pyfunction]
    fn package_prefix(pkg: PyObjectRef, vm: &VirtualMachine) -> PyResult<PyObjectRef> {
        let mut ctx = LaunchContext::bare();
        Ok(match ctx.package_prefix(&pystr(&pkg)) {
            Ok(p) => vm.ctx.new_str(p.display().to_string()).into(),
            Err(_) => vm.ctx.none(),
        })
    }
}

/// `{TypeName: {'constants': {...}, 'fields': [(name, default)...]}}` for a package's interfaces.
fn interface_module(vm: &VirtualMachine, pkg: &str, kind: &str) -> PyResult<PyObjectRef> {
    let out = vm.ctx.new_dict();
    let prefixes = std::env::var("AMENT_PREFIX_PATH").unwrap_or_default();
    let Some(dir) = prefixes.split(':').map(|p| std::path::Path::new(p).join("share").join(pkg).join(kind)).find(|d| d.is_dir()) else {
        return Ok(out.into());
    };
    let Ok(rd) = std::fs::read_dir(&dir) else { return Ok(out.into()) };
    let ext = format!(".{kind}");
    for e in rd.flatten() {
        let n = e.file_name().to_string_lossy().to_string();
        let Some(ty) = n.strip_suffix(&ext) else { continue };
        let Ok(text) = std::fs::read_to_string(e.path()) else { continue };
        let consts = vm.ctx.new_dict();
        let fields = vm.ctx.new_list(vec![]);
        // only the first section (message / request) matters for constants and fields
        for line in text.lines() {
            let line = line.split('#').next().unwrap_or("").trim();
            if line == "---" {
                break;
            }
            let mut parts = line.split_whitespace();
            let (Some(t), Some(rest)) = (parts.next(), parts.next()) else { continue };
            if let Some((name, value)) = line[t.len()..].trim().split_once('=') {
                let value = value.trim();
                let v = if t == "string" || t.starts_with("string<") {
                    Val::Str(value.trim_matches(['\'', '"']).to_string())
                } else if t.starts_with("float") {
                    Val::Float(value.parse().unwrap_or(0.0))
                } else if t == "bool" {
                    Val::Bool(matches!(value, "true" | "True" | "1"))
                } else {
                    Val::Int(value.parse().unwrap_or(0))
                };
                consts.set_item(name.trim(), from_val(vm, &v), vm)?;
            } else {
                fields.borrow_vec_mut().push(vm.ctx.new_str(rest).into());
            }
        }
        let d = vm.ctx.new_dict();
        d.set_item("constants", consts.into(), vm)?;
        d.set_item("fields", fields.into(), vm)?;
        out.set_item(ty, d.into(), vm)?;
    }
    Ok(out.into())
}
