//! `.launch.py` support. With the `python` feature an embedded RustPython
//! interpreter runs launch files against shim `launch`/`launch_ros` modules;
//! without it, Python launch files are reported as unsupported.

#[cfg(feature = "python")]
mod imp;
#[cfg(feature = "python")]
pub use imp::*;

#[cfg(not(feature = "python"))]
mod stub {
    use crate::action::{Action, Entity, LaunchDescription};
    use crate::context::LaunchContext;
    use crate::event::Event;
    use crate::exec::Executor;
    use crate::{LaunchError, Result};
    use std::rc::Rc;

    /// A Python object (uninhabited without the `python` feature).
    #[derive(Clone, Debug)]
    pub enum PyRef {}

    pub fn repr(p: &PyRef) -> String {
        match *p {}
    }
    pub fn str(p: &PyRef) -> String {
        match *p {}
    }
    pub fn describe(p: &PyRef) -> String {
        match *p {}
    }
    pub fn event_name(p: &PyRef) -> String {
        match *p {}
    }
    pub fn describe_handler(p: &PyRef) -> Option<(String, Vec<Entity>)> {
        match *p {}
    }
    pub fn perform_subst(_: &mut LaunchContext, p: &PyRef) -> Result<String> {
        match *p {}
    }
    pub fn local_lookup(p: &PyRef, _: Option<&str>) -> Result<String> {
        match *p {}
    }
    pub fn condition_evaluate(_: &mut LaunchContext, p: &PyRef) -> Result<bool> {
        match *p {}
    }
    pub fn call_action_matcher(p: &PyRef, _: &Rc<Action>) -> Result<bool> {
        match *p {}
    }
    pub fn call_event_matcher(p: &PyRef, _: &Rc<Event>) -> Result<bool> {
        match *p {}
    }
    pub fn call_handler(_: &mut Executor, p: &PyRef, _: &Rc<Event>) -> Result<Vec<Entity>> {
        match *p {}
    }
    pub fn call_io_handler(_: &mut Executor, p: &PyRef, _: &Rc<Event>) -> Result<Vec<Entity>> {
        match *p {}
    }
    pub fn call_opaque(_: &mut Executor, p: &PyRef, _: Option<&PyRef>, _: Option<&PyRef>) -> Result<Vec<Entity>> {
        match *p {}
    }
    pub fn visit_entity(_: &mut Executor, p: &PyRef) -> Result<Vec<Entity>> {
        match *p {}
    }
    pub fn execute_action(_: &mut Executor, a: &Rc<Action>) -> Result<Vec<Entity>> {
        match a.py.as_ref() {
            Some(p) => match *p {},
            None => Ok(vec![]),
        }
    }
    pub fn get_sub_entities(p: &PyRef) -> Vec<Entity> {
        match *p {}
    }
    pub fn describe_sub_entities(p: &PyRef) -> Vec<Entity> {
        match *p {}
    }
    pub fn describe_conditional_sub_entities(p: &PyRef) -> Vec<Vec<Entity>> {
        match *p {}
    }
    pub fn eval_expression(_: &mut LaunchContext, expr: &str, _: &[String]) -> Result<String> {
        Err(LaunchError::kind("NotImplementedError", format!("Python expression '{expr}' needs the embedded Python interpreter (rost2 built without the `python` feature)")))
    }
    pub fn load_python_launch_file(path: &str) -> Result<Rc<LaunchDescription>> {
        Err(LaunchError::kind(
            "InvalidPythonLaunchFileError",
            format!("cannot load '{path}': rost2 was built without Python launch file support"),
        ))
    }
}
#[cfg(not(feature = "python"))]
pub use stub::*;
