//! `launch.LaunchContext`: launch configurations, environment and locals,
//! with the same push/pop/reset scoping rules.

use crate::python::PyRef;
use crate::val::Val;
use crate::{Result, fail};
use std::cell::RefCell;
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::rc::Rc;

/// `launch_ros` keeps global parameters as a list of `(name, value)` tuples
/// and parameter file paths.
#[derive(Clone, Debug)]
pub enum GlobalParam {
    Value(String, Val),
    File(String),
}

/// A launch configuration value. Python stores arbitrary objects; launch
/// itself only stores strings, plus the two lists launch_ros keeps (which
/// are shared, not copied, by `PushLaunchConfigurations` - a launch_ros
/// quirk we reproduce).
#[derive(Clone, Debug)]
pub enum LcVal {
    Str(String),
    Params(Rc<RefCell<Vec<GlobalParam>>>),
    Remaps(Rc<RefCell<Vec<(String, String)>>>),
    Py(PyRef),
}

impl LcVal {
    pub fn to_py_str(&self) -> String {
        match self {
            LcVal::Str(s) => s.clone(),
            LcVal::Params(p) => format!(
                "[{}]",
                p.borrow()
                    .iter()
                    .map(|g| match g {
                        GlobalParam::Value(k, v) => format!("({}, {})", Val::Str(k.clone()).py_repr(), v.py_repr()),
                        GlobalParam::File(f) => Val::Str(f.clone()).py_repr(),
                    })
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
            LcVal::Remaps(r) => format!(
                "[{}]",
                r.borrow()
                    .iter()
                    .map(|(a, b)| format!("({}, {})", Val::Str(a.clone()).py_repr(), Val::Str(b.clone()).py_repr()))
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
            LcVal::Py(p) => crate::python::str(p),
        }
    }
}

/// A value in `context.locals`.
#[derive(Clone)]
pub enum LocalVal {
    Str(String),
    StrDict(Vec<(String, String)>),
    Event(Rc<crate::event::Event>),
    Py(PyRef),
}

impl LocalVal {
    pub fn py_str(&self) -> String {
        match self {
            LocalVal::Str(s) => s.clone(),
            LocalVal::StrDict(d) => Val::Dict(d.iter().map(|(k, v)| (Val::Str(k.clone()), Val::Str(v.clone()))).collect()).py_repr(),
            LocalVal::Event(e) => e.repr(),
            LocalVal::Py(p) => crate::python::str(p),
        }
    }
}

/// Insertion-ordered string map (Python dict semantics).
#[derive(Clone, Debug)]
pub struct OrderedMap<V> {
    pub items: Vec<(String, V)>,
}

impl<V> Default for OrderedMap<V> {
    fn default() -> Self {
        OrderedMap { items: vec![] }
    }
}

impl<V: Clone> OrderedMap<V> {
    pub fn get(&self, k: &str) -> Option<&V> {
        self.items.iter().find(|(a, _)| a == k).map(|(_, v)| v)
    }
    pub fn set(&mut self, k: &str, v: V) {
        match self.items.iter_mut().find(|(a, _)| a == k) {
            Some(slot) => slot.1 = v,
            None => self.items.push((k.to_string(), v)),
        }
    }
    pub fn remove(&mut self, k: &str) -> Option<V> {
        let i = self.items.iter().position(|(a, _)| a == k)?;
        Some(self.items.remove(i).1)
    }
    pub fn contains(&self, k: &str) -> bool {
        self.get(k).is_some()
    }
    pub fn keys(&self) -> Vec<String> {
        self.items.iter().map(|(k, _)| k.clone()).collect()
    }
    pub fn clear(&mut self) {
        self.items.clear();
    }
}

pub type Env = BTreeMap<String, String>;

pub struct LaunchContext {
    pub argv: Vec<String>,
    pub noninteractive: bool,
    pub lc: OrderedMap<LcVal>,
    lc_stack: Vec<OrderedMap<LcVal>>,
    pub env: Env,
    env_stack: Vec<Env>,
    env_reset: Env,
    globals: OrderedMap<LocalVal>,
    locals: OrderedMap<LocalVal>,
    locals_stack: Vec<OrderedMap<LocalVal>>,
    pub is_shutdown: bool,
    index: Option<rost2_core::idl::index::AmentIndex>,
    /// `launch_ros.utilities.add_node_name` bookkeeping.
    pub node_names: BTreeMap<String, usize>,
    /// True while loading launch descriptions "without context" (introspection).
    pub without_context: bool,
}

impl LaunchContext {
    pub fn new(argv: Vec<String>, noninteractive: bool) -> LaunchContext {
        let env: Env = std::env::vars_os().map(|(k, v)| (k.to_string_lossy().into_owned(), v.to_string_lossy().into_owned())).collect();
        LaunchContext {
            argv,
            noninteractive,
            lc: OrderedMap::default(),
            lc_stack: vec![],
            env_reset: env.clone(),
            env,
            env_stack: vec![],
            globals: OrderedMap::default(),
            locals: OrderedMap::default(),
            locals_stack: vec![],
            is_shutdown: false,
            index: None,
            node_names: BTreeMap::new(),
            without_context: false,
        }
    }

    /// A throw-away context (`LaunchContext()`), used by introspection.
    pub fn bare() -> LaunchContext {
        let mut c = LaunchContext::new(vec![], false);
        c.without_context = true;
        c
    }

    // ---- launch configurations
    pub fn lc_get(&self, k: &str) -> Option<&LcVal> {
        self.lc.get(k)
    }
    pub fn lc_str(&self, k: &str) -> Option<String> {
        self.lc.get(k).map(LcVal::to_py_str)
    }
    pub fn lc_set(&mut self, k: &str, v: LcVal) {
        self.lc.set(k, v)
    }
    pub fn push_lc(&mut self) {
        self.lc_stack.push(self.lc.clone());
    }
    pub fn pop_lc(&mut self) -> Result<()> {
        match self.lc_stack.pop() {
            Some(l) => {
                self.lc = l;
                Ok(())
            }
            None => fail!("launch_configurations stack unexpectedly empty"),
        }
    }

    // ---- environment
    pub fn push_env(&mut self) {
        self.env_stack.push(self.env.clone());
    }
    pub fn pop_env(&mut self) -> Result<()> {
        match self.env_stack.pop() {
            Some(e) => {
                self.env = e;
                Ok(())
            }
            None => fail!("environment stack unexpectedly empty"),
        }
    }
    pub fn reset_env(&mut self) {
        self.env = self.env_reset.clone();
    }

    // ---- locals
    pub fn push_locals(&mut self) {
        self.locals_stack.push(self.locals.clone());
    }
    pub fn pop_locals(&mut self) {
        if let Some(l) = self.locals_stack.pop() {
            self.locals = l;
        }
    }
    pub fn extend_locals(&mut self, k: &str, v: LocalVal) {
        self.locals.set(k, v);
    }
    pub fn extend_globals(&mut self, k: &str, v: LocalVal) {
        self.globals.set(k, v);
    }
    pub fn local(&self, k: &str) -> Option<LocalVal> {
        self.locals.get(k).or_else(|| self.globals.get(k)).cloned()
    }
    pub fn local_str(&self, k: &str) -> Option<String> {
        match self.local(k)? {
            LocalVal::Str(s) => Some(s),
            o => Some(o.py_str()),
        }
    }
    pub fn local_names(&self) -> Vec<String> {
        let mut n = self.globals.keys();
        for k in self.locals.keys() {
            if !n.contains(&k) {
                n.push(k);
            }
        }
        n
    }
    pub fn locals_snapshot(&self) -> Vec<(String, LocalVal)> {
        let mut m = self.globals.clone();
        for (k, v) in &self.locals.items {
            m.set(k, v.clone());
        }
        m.items
    }
    pub fn set_locals(&mut self, items: Vec<(String, LocalVal)>) {
        for (k, v) in items {
            self.locals.set(&k, v);
        }
    }

    // ---- ament index
    pub fn package_prefix(&mut self, pkg: &str) -> Result<PathBuf> {
        let prefixes: String = self.env.get("AMENT_PREFIX_PATH").cloned().unwrap_or_default();
        if self.index.is_none() {
            let ps: Vec<PathBuf> = prefixes.split(':').filter(|s| !s.is_empty()).map(PathBuf::from).collect();
            self.index = Some(rost2_core::idl::index::AmentIndex::with_prefixes(ps));
        }
        if prefixes.is_empty() {
            fail!("Package '{}' not found, searching: []", pkg);
        }
        match self.index.as_ref().unwrap().package_prefix(pkg) {
            Some(p) => Ok(p),
            None => {
                let list: Vec<String> = prefixes.split(':').filter(|s| !s.is_empty()).map(|s| format!("'{s}'")).collect();
                fail!("\"package '{}' not found, searching: [{}]\"", pkg, list.join(", "))
            }
        }
    }
}
