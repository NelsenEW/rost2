//! Substitutions (`launch.substitutions`, `launch_ros.substitutions`).

use crate::context::{LaunchContext, LcVal, LocalVal};
use crate::python::PyRef;
use crate::{LaunchError, Result, fail};
use std::path::Path;

/// A list of substitutions whose results are concatenated
/// (`normalize_to_list_of_substitutions`).
pub type Subs = Vec<Subst>;

#[derive(Clone, Debug)]
pub enum Subst {
    Text(String),
    LaunchConfig { name: Subs, default: Option<Subs> },
    Env { name: Subs, default: Option<Subs> },
    FindPkgShare(Subs),
    FindPkgPrefix(Subs),
    ExecInPkg { exec: Subs, pkg: Subs },
    FindExec(Subs),
    ThisLaunchFile,
    ThisLaunchFileDir,
    LaunchLogDir,
    PathJoin(Vec<Subs>),
    StringJoin { parts: Vec<Subs>, delimiter: Subs },
    /// `ForEachVar` / `ForLoopIndex` (`index`)
    LoopVar { name: Subs, default: Option<Subs>, index: bool },
    PythonExpr { expr: Subs, modules: Subs },
    Command { cmd: Subs, on_stderr: Subs },
    Anon(Subs),
    Equals(Subs, Subs),
    NotEquals(Subs, Subs),
    IfElse { cond: Subs, then: Subs, otherwise: Subs },
    Not(Subs),
    And(Subs, Subs),
    Or(Subs, Subs),
    Any(Vec<Subs>),
    All(Vec<Subs>),
    FileContent(Subs),
    /// `LocalSubstitution`: `context.locals.<expr>`
    Local { expr: String, description: Option<String> },
    /// `launch_ros.substitutions.Parameter`
    Param { name: Subs, default: Option<Subs> },
    /// A Python `Substitution` subclass defined by the launch file.
    Py(PyRef),
}

pub fn text(s: impl Into<String>) -> Subs {
    vec![Subst::Text(s.into())]
}

/// Fake but stable `id()`-like addresses for Python-style reprs.
pub fn fake_addr<T: ?Sized>(p: *const T) -> String {
    format!("0x{:012x}", (p as *const u8 as usize) | 0x7f00_0000_0000)
}

impl Subst {
    /// Python module path + class name, for `repr()`.
    pub fn py_class(&self) -> (&'static str, &'static str) {
        match self {
            Subst::Text(_) => ("launch.substitutions.text_substitution", "TextSubstitution"),
            Subst::LaunchConfig { .. } => ("launch.substitutions.launch_configuration", "LaunchConfiguration"),
            Subst::Env { .. } => ("launch.substitutions.environment_variable", "EnvironmentVariable"),
            Subst::FindPkgShare(_) => ("launch_ros.substitutions.find_package", "FindPackageShare"),
            Subst::FindPkgPrefix(_) => ("launch_ros.substitutions.find_package", "FindPackagePrefix"),
            Subst::ExecInPkg { .. } => ("launch_ros.substitutions.executable_in_package", "ExecutableInPackage"),
            Subst::FindExec(_) => ("launch.substitutions.find_executable", "FindExecutable"),
            Subst::ThisLaunchFile => ("launch.substitutions.this_launch_file", "ThisLaunchFile"),
            Subst::ThisLaunchFileDir => ("launch.substitutions.this_launch_file_dir", "ThisLaunchFileDir"),
            Subst::LaunchLogDir => ("launch.substitutions.launch_log_dir", "LaunchLogDir"),
            Subst::PathJoin(_) => ("launch.substitutions.path_join_substitution", "PathJoinSubstitution"),
            Subst::StringJoin { .. } => ("launch.substitutions.string_join_substitution", "StringJoinSubstitution"),
            Subst::LoopVar { index: false, .. } => ("launch.substitutions.for_loop_var", "ForEachVar"),
            Subst::LoopVar { index: true, .. } => ("launch.substitutions.for_loop_var", "ForLoopIndex"),
            Subst::PythonExpr { .. } => ("launch.substitutions.python_expression", "PythonExpression"),
            Subst::Command { .. } => ("launch.substitutions.command", "Command"),
            Subst::Anon(_) => ("launch.substitutions.anon_name", "AnonName"),
            Subst::Equals(..) => ("launch.substitutions.equals_substitution", "EqualsSubstitution"),
            Subst::NotEquals(..) => ("launch.substitutions.not_equals_substitution", "NotEqualsSubstitution"),
            Subst::IfElse { .. } => ("launch.substitutions.if_else_substitution", "IfElseSubstitution"),
            Subst::Not(_) => ("launch.substitutions.boolean_substitution", "NotSubstitution"),
            Subst::And(..) => ("launch.substitutions.boolean_substitution", "AndSubstitution"),
            Subst::Or(..) => ("launch.substitutions.boolean_substitution", "OrSubstitution"),
            Subst::Any(_) => ("launch.substitutions.boolean_substitution", "AnySubstitution"),
            Subst::All(_) => ("launch.substitutions.boolean_substitution", "AllSubstitution"),
            Subst::FileContent(_) => ("launch.substitutions.file_content", "FileContent"),
            Subst::Local { .. } => ("launch.substitutions.local_substitution", "LocalSubstitution"),
            Subst::Param { .. } => ("launch_ros.substitutions.parameter", "Parameter"),
            Subst::Py(_) => ("builtins", "Substitution"),
        }
    }

    /// Python `repr(sub)` (default object repr).
    pub fn py_repr(&self) -> String {
        if let Subst::PathJoin(parts) = self {
            let comps: Vec<String> = parts.iter().map(|c| describe_subs(c)).collect();
            return format!("PathJoinSubstitution('{}')", comps.join(", "));
        }
        if let Subst::Py(p) = self {
            return crate::python::repr(p);
        }
        if let Subst::StringJoin { .. } = self {
            return self.describe();
        }
        // subclasses of PathSubstitution, joined from themselves
        if matches!(self, Subst::ThisLaunchFileDir | Subst::LaunchLogDir | Subst::FindPkgShare(_) | Subst::FindPkgPrefix(_) | Subst::ExecInPkg { .. }) {
            return format!("PathJoinSubstitution('{}')", self.describe());
        }
        let (m, c) = self.py_class();
        format!("<{m}.{c} object at {}>", fake_addr(self as *const Subst))
    }

    /// `Substitution.describe()`.
    pub fn describe(&self) -> String {
        let j = |s: &Subs| describe_subs(s);
        let lst = |s: &Subs| format!("[{}]", s.iter().map(|x| x.py_repr()).collect::<Vec<_>>().join(", "));
        match self {
            Subst::Text(t) => format!("'{t}'"),
            Subst::LaunchConfig { name, .. } => format!("LaunchConfig({})", j(name)),
            Subst::Env { name, .. } => format!("EnvVar({})", j(name)),
            Subst::FindPkgShare(p) => format!("FindPackageShare(pkg={})", j(p)),
            Subst::FindPkgPrefix(p) => format!("FindPackagePrefix(pkg={})", j(p)),
            Subst::ExecInPkg { exec, pkg } => format!("ExecInPkg(pkg={}, exec={})", j(pkg), j(exec)),
            Subst::FindExec(n) => format!("FindExec({})", j(n)),
            Subst::ThisLaunchFile => "ThisLaunchFile()".into(),
            Subst::ThisLaunchFileDir => "ThisLaunchFileDir()".into(),
            Subst::LaunchLogDir => "LaunchLogDir()".into(),
            Subst::PathJoin(_) => self.py_repr(),
            Subst::StringJoin { parts, delimiter } => {
                format!("StringJoinSubstitution([{}], delimiter={})", parts.iter().map(j).collect::<Vec<_>>().join(", "), j(delimiter))
            }
            Subst::LoopVar { name, default, .. } => {
                format!("{}(name={}, default_value={})", self.py_class().1, j(name), default.as_ref().map(j).unwrap_or_default())
            }
            Subst::PythonExpr { expr, modules } => format!(
                "PythonExpr({}, [{}])",
                j(expr),
                modules.iter().map(|m| m.describe()).collect::<Vec<_>>().join(", ")
            ),
            Subst::Command { cmd, .. } => format!("Command({})", j(cmd)),
            Subst::Anon(n) => format!("AnonName({})", j(n)),
            Subst::Equals(l, r) => format!("EqualsSubstitution({} {})", lst(l), lst(r)),
            Subst::NotEquals(l, r) => format!("NotEqualsSubstitution({} {})", lst(l), lst(r)),
            Subst::IfElse { cond, then, otherwise } => {
                format!("IfElseSubstitution({}, {}, {})", lst(cond), lst(then), lst(otherwise))
            }
            Subst::Not(v) => format!("NotSubstitution({})", lst(v)),
            Subst::And(l, r) | Subst::Or(l, r) => format!("{}({} {})", self.py_class().1, lst(l), lst(r)),
            Subst::Any(a) => format!("AnySubstitution({})", a.iter().map(lst).collect::<Vec<_>>().join(" ")),
            Subst::All(a) => format!("AllSubstitution({})", a.iter().map(lst).collect::<Vec<_>>().join(" ")),
            Subst::FileContent(p) => format!("FileContent({})", p.iter().map(|s| s.describe()).collect::<Vec<_>>().join(", ")),
            Subst::Local { expr, description } => format!("LocalVar('{}')", description.as_deref().unwrap_or(expr)),
            Subst::Param { name, .. } => format!("Parameter(name={})", j(name)),
            Subst::Py(p) => crate::python::describe(p),
        }
    }

    pub fn perform(&self, ctx: &mut LaunchContext) -> Result<String> {
        match self {
            Subst::Text(t) => Ok(t.clone()),
            Subst::LaunchConfig { name, default } => {
                let n = perform(ctx, name)?;
                match ctx.lc_get(&n) {
                    Some(v) => Ok(v.to_py_str()),
                    None => match default {
                        Some(d) => perform(ctx, d),
                        None => fail!("launch configuration '{}' does not exist", n),
                    },
                }
            }
            Subst::Env { name, default } => {
                let d = match default {
                    Some(d) => Some(perform(ctx, d)?),
                    None => None,
                };
                let n = perform(ctx, name)?;
                match ctx.env.get(&n).cloned().or(d) {
                    Some(v) => Ok(v),
                    None => fail!("environment variable '{}' does not exist", n),
                }
            }
            Subst::FindPkgShare(p) => {
                let p = perform(ctx, p)?;
                Ok(ctx.package_prefix(&p)?.join("share").join(&p).display().to_string())
            }
            Subst::FindPkgPrefix(p) => {
                let p = perform(ctx, p)?;
                Ok(ctx.package_prefix(&p)?.display().to_string())
            }
            Subst::ExecInPkg { exec, pkg } => {
                let exe = perform(ctx, exec)?;
                let pkg = perform(ctx, pkg)?;
                let prefix = ctx.package_prefix(&pkg)?;
                let libexec = prefix.join("lib").join(&pkg);
                if !libexec.exists() {
                    fail!(
                        "package '{}' found at '{}', but libexec directory '{}' does not exist",
                        pkg,
                        prefix.display(),
                        libexec.display()
                    );
                }
                match which(&exe, Some(&libexec.display().to_string())) {
                    Some(p) => Ok(p),
                    None => fail!("executable '{}' not found on the libexec directory '{}' ", exe, libexec.display()),
                }
            }
            Subst::FindExec(n) => {
                let name = perform(ctx, n)?;
                let path = ctx.env.get("PATH").cloned();
                match which(&name, path.as_deref()) {
                    Some(p) => Ok(p),
                    None => fail!("executable '{}' not found on the PATH", format!("[{}]", n.iter().map(|s| s.py_repr()).collect::<Vec<_>>().join(", "))),
                }
            }
            Subst::ThisLaunchFile => match ctx.local_str("current_launch_file_path") {
                Some(p) => Ok(p),
                None => fail!("ThisLaunchFile used outside of a launch file (in a script)"),
            },
            Subst::ThisLaunchFileDir => match ctx.local_str("current_launch_file_directory") {
                Some(p) => Ok(p),
                None => fail!("ThisLaunchFileDir used outside of a launch file (in a script)"),
            },
            Subst::LaunchLogDir => Ok(crate::logging::log_dir().display().to_string()),
            Subst::PathJoin(parts) => {
                let mut p = std::path::PathBuf::new();
                for c in parts {
                    let s = perform(ctx, c)?;
                    p.push(s);
                }
                Ok(py_path_str(&p))
            }
            Subst::StringJoin { parts, delimiter } => {
                let parts = parts.iter().map(|p| perform(ctx, p)).collect::<Result<Vec<_>>>()?;
                Ok(parts.join(&perform(ctx, delimiter)?))
            }
            Subst::LoopVar { name, default, .. } => {
                let log = crate::logging::logger("launch.substitutions.for_loop_var");
                let n = perform(ctx, name)?;
                log.debug(&format!("name={n}"));
                let v = match (ctx.local_str(&loop_var_local(&n)), default) {
                    (Some(v), _) => v,
                    (None, Some(d)) => perform(ctx, d)?,
                    (None, None) => fail!("No value available for {} '{}' and no default value provided", self.py_class().1, n),
                };
                log.debug(&format!("{n}={v}"));
                Ok(v)
            }
            Subst::PythonExpr { expr, modules } => {
                let mods: Vec<String> = modules.iter().map(|m| m.perform(ctx)).collect::<Result<_>>()?;
                let e = perform(ctx, expr)?;
                crate::pyexpr::eval_to_str(ctx, &e, &mods)
            }
            Subst::Command { cmd, on_stderr } => {
                let command_str = perform(ctx, cmd)?;
                let on_stderr = perform(ctx, on_stderr)?;
                run_command(ctx, &command_str, &on_stderr)
            }
            Subst::Anon(n) => {
                let name = perform(ctx, n)?;
                let key = format!("anon{name}");
                if ctx.lc_get(&key).is_none() {
                    let host = hostname();
                    let r: u64 = u64::from_le_bytes(crate::random_bytes::<8>()) & (i64::MAX as u64);
                    let v = format!("{name}_{host}_{}_{r}", std::process::id()).replace(['.', '-', ':'], "_");
                    ctx.lc_set(&key, LcVal::Str(v));
                }
                Ok(ctx.lc_get(&key).unwrap().to_py_str())
            }
            Subst::Equals(l, r) => {
                let l = perform(ctx, l)?;
                let r = perform(ctx, r)?;
                Ok(py_bool(equals(&l, &r)))
            }
            Subst::NotEquals(l, r) => {
                let l = perform(ctx, l)?;
                let r = perform(ctx, r)?;
                Ok(py_bool(!equals(&l, &r)))
            }
            Subst::IfElse { cond, then, otherwise } => {
                if perform_bool_subst(ctx, cond)? {
                    perform(ctx, then)
                } else {
                    perform(ctx, otherwise)
                }
            }
            Subst::Not(v) => Ok(py_bool(!perform_bool_subst(ctx, v)?)),
            Subst::And(l, r) => {
                let a = perform_bool_subst(ctx, l)?;
                let b = perform_bool_subst(ctx, r)?;
                Ok(py_bool(a && b))
            }
            Subst::Or(l, r) => {
                let a = perform_bool_subst(ctx, l)?;
                let b = perform_bool_subst(ctx, r)?;
                Ok(py_bool(a || b))
            }
            Subst::Any(args) => {
                let mut out = vec![];
                for a in args {
                    out.push(perform_bool_subst(ctx, a)?);
                }
                Ok(py_bool(out.iter().any(|x| *x)))
            }
            Subst::All(args) => {
                let mut out = vec![];
                for a in args {
                    out.push(perform_bool_subst(ctx, a)?);
                }
                Ok(py_bool(out.iter().all(|x| *x)))
            }
            Subst::FileContent(p) => {
                let path = perform(ctx, p)?;
                std::fs::read_to_string(&path).map_err(|_| LaunchError::msg(format!("File not found: {path}")))
            }
            Subst::Local { expr, .. } => perform_local(ctx, expr),
            Subst::Param { name, default } => {
                let n = perform(ctx, name)?;
                if let Some(LcVal::Params(ps)) = ctx.lc_get("global_params") {
                    for p in ps.borrow().iter() {
                        if let crate::context::GlobalParam::Value(k, v) = p
                            && *k == n
                        {
                            return Ok(v.py_str());
                        }
                    }
                }
                match default {
                    Some(d) => perform(ctx, d),
                    None => fail!("parameter '{}' not found", n),
                }
            }
            Subst::Py(p) => crate::python::perform_subst(ctx, p),
        }
    }
}

/// `ForEachVar.get_local_arg_name(name)`
pub fn loop_var_local(name: &str) -> String {
    format!("ForEachVar__{name}")
}

/// `perform_substitutions(context, subs)`.
pub fn perform(ctx: &mut LaunchContext, subs: &[Subst]) -> Result<String> {
    let mut out = String::new();
    for s in subs {
        out.push_str(&s.perform(ctx)?);
    }
    Ok(out)
}

pub fn describe_subs(subs: &[Subst]) -> String {
    subs.iter().map(|s| s.describe()).collect::<Vec<_>>().join(" + ")
}

pub fn py_bool(b: bool) -> String {
    if b { "true" } else { "false" }.into()
}

/// `str(pathlib.Path(...))`: collapses duplicate separators and `.` parts.
pub fn py_path_str(p: &Path) -> String {
    let s = p.display().to_string();
    if s.is_empty() {
        return ".".into();
    }
    let abs = s.starts_with('/');
    let dbl = s.starts_with("//") && !s.starts_with("///");
    let parts: Vec<&str> = s.split('/').filter(|c| !c.is_empty() && *c != ".").collect();
    let body = parts.join("/");
    if dbl {
        format!("//{body}")
    } else if abs {
        format!("/{body}")
    } else if body.is_empty() {
        ".".into()
    } else {
        body
    }
}

fn str_is_bool(s: &str) -> bool {
    matches!(s.to_lowercase().as_str(), "true" | "false" | "1" | "0")
}

fn equals(l: &str, r: &str) -> bool {
    if str_is_bool(l) && str_is_bool(r) {
        return matches!(l.to_lowercase().as_str(), "true" | "1") == matches!(r.to_lowercase().as_str(), "true" | "1");
    }
    if let (Some(a), Some(b)) = (py_float(l), py_float(r)) {
        // math.isclose(a, b) with rel_tol=1e-9
        if a == b {
            return true;
        }
        if a.is_infinite() || b.is_infinite() {
            return false;
        }
        let diff = (a - b).abs();
        return diff <= 1e-9 * b.abs() || diff <= 1e-9 * a.abs();
    }
    l == r
}

/// Python `float(str)`.
pub fn py_float(s: &str) -> Option<f64> {
    let t = s.trim().replace('_', "");
    let l = t.to_lowercase();
    match l.trim_start_matches(['+', '-']) {
        "inf" | "infinity" => return Some(if l.starts_with('-') { f64::NEG_INFINITY } else { f64::INFINITY }),
        "nan" => return Some(f64::NAN),
        _ => {}
    }
    if t.is_empty() || t.contains(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | 'e' | 'E' | '+' | '-'))) {
        return None;
    }
    t.parse::<f64>().ok()
}

/// Python `int(str)`.
pub fn py_int(s: &str) -> Option<i64> {
    let t = s.trim();
    if t.contains("__") || t.starts_with('_') || t.ends_with('_') {
        return None;
    }
    t.replace('_', "").parse::<i64>().ok()
}

/// `perform_typed_substitution(context, subs, bool)` used by boolean substitutions.
pub fn perform_bool_subst(ctx: &mut LaunchContext, subs: &[Subst]) -> Result<bool> {
    let v = perform(ctx, subs)?;
    coerce_bool(&v)
}

/// `coerce_to_type(value, bool)`.
pub fn coerce_bool(v: &str) -> Result<bool> {
    let vv = match v {
        "1" => "true",
        "0" => "false",
        o => o,
    };
    if vv.is_empty() {
        fail!("Cannot convert value '{}' to '<class 'bool'>'", v);
    }
    match crate::val::yaml_load(vv) {
        Ok(crate::val::Val::Bool(b)) => Ok(b),
        Ok(_) => fail!("Cannot convert value '{}' to '<class 'bool'>'", vv),
        Err(e) => fail!("Failed to convert '{}' to '<class 'bool'>': yaml.safe_load() failed\n{}", vv, e),
    }
}

fn perform_local(ctx: &mut LaunchContext, expr: &str) -> Result<String> {
    // Supports `name` and `name['key']` (what launch itself generates).
    let (name, key) = match expr.find('[') {
        Some(i) => {
            let k = expr[i + 1..].trim_end_matches(']').trim_matches(['\'', '"']);
            (&expr[..i], Some(k.to_string()))
        }
        None => (expr, None),
    };
    match (ctx.local(name), key) {
        (Some(LocalVal::Str(s)), None) => Ok(s),
        (Some(LocalVal::StrDict(d)), Some(k)) => match d.iter().find(|(a, _)| *a == k) {
            Some((_, v)) => Ok(v.clone()),
            None => fail!("'{}'", k),
        },
        (Some(LocalVal::Py(p)), k) => crate::python::local_lookup(&p, k.as_deref()),
        (Some(other), _) => Ok(other.py_str()),
        (None, _) => fail!(
            "context.locals does not contain attribute '{}', it contains: [{}]",
            name,
            ctx.local_names().join(", ")
        ),
    }
}

/// `shutil.which(cmd, path=...)`.
pub fn which(cmd: &str, path: Option<&str>) -> Option<String> {
    use std::os::unix::fs::PermissionsExt;
    let ok = |p: &Path| p.is_file() && std::fs::metadata(p).map(|m| m.permissions().mode() & 0o111 != 0).unwrap_or(false);
    if cmd.contains('/') {
        return if ok(Path::new(cmd)) { Some(cmd.to_string()) } else { None };
    }
    let path = path.map(str::to_string).or_else(|| std::env::var("PATH").ok()).unwrap_or_default();
    for dir in path.split(':') {
        let d = if dir.is_empty() { "." } else { dir };
        let cand = Path::new(d).join(cmd);
        if ok(&cand) {
            return Some(format!("{}/{}", d, cmd));
        }
    }
    None
}

pub fn hostname() -> String {
    let mut buf = [0u8; 256];
    let r = unsafe { libc::gethostname(buf.as_mut_ptr() as *mut libc::c_char, buf.len()) };
    if r != 0 {
        return "localhost".into();
    }
    let n = buf.iter().position(|b| *b == 0).unwrap_or(buf.len());
    String::from_utf8_lossy(&buf[..n]).into_owned()
}

/// `Command` substitution: `subprocess.run(shlex.split(cmd), ...)`.
fn run_command(ctx: &mut LaunchContext, command_str: &str, on_stderr: &str) -> Result<String> {
    let argv = shlex_split(command_str).map_err(LaunchError::msg)?;
    if !matches!(on_stderr, "fail" | "ignore" | "warn" | "capture") {
        fail!("expected 'on_stderr' to be one of: 'fail', 'ignore', 'warn' or 'capture'");
    }
    if argv.is_empty() {
        fail!("executed command failed. Command: {}", command_str);
    }
    let mut c = std::process::Command::new(&argv[0]);
    c.args(&argv[1..]).env_clear().envs(ctx.env.iter()).stdin(std::process::Stdio::inherit());
    c.stdout(std::process::Stdio::piped());
    let out = if on_stderr == "capture" {
        // stderr=STDOUT: interleave through one pipe
        let (r, w) = crate::process::pipe().map_err(|e| LaunchError::msg(e.to_string()))?;
        let w2 = w.try_clone().map_err(|e| LaunchError::msg(e.to_string()))?;
        c.stdout(w).stderr(w2);
        let mut child = match c.spawn() {
            Ok(ch) => ch,
            Err(e) => fail!("file not found: [Errno 2] No such file or directory: '{}' ({e})", argv[0]),
        };
        drop(c);
        let mut s = String::new();
        use std::io::Read;
        let mut r = r;
        let _ = r.read_to_string(&mut s);
        let st = child.wait().map_err(|e| LaunchError::msg(e.to_string()))?;
        if !st.success() {
            fail!("executed command failed. Command: {}", command_str);
        }
        return Ok(s);
    } else {
        c.stderr(std::process::Stdio::piped());
        match c.output() {
            Ok(o) => o,
            Err(_) => fail!("file not found: [Errno 2] No such file or directory: '{}'", argv[0]),
        }
    };
    let stdout = String::from_utf8_lossy(&out.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&out.stderr).into_owned();
    if !out.status.success() {
        let mut m = format!("executed command failed. Command: {command_str}");
        if !stderr.is_empty() {
            m.push_str(&format!("\nCaptured stderr output: {stderr}"));
        }
        return Err(LaunchError::msg(m));
    }
    if !stderr.is_empty() {
        let m = format!("executed command showed stderr output. Command: {command_str}\nCaptured stderr output:\n{stderr}");
        if on_stderr == "fail" {
            return Err(LaunchError::msg(m));
        } else if on_stderr == "warn" {
            crate::logging::logger("root").warning(&m);
        }
    }
    Ok(stdout)
}

/// `shlex.split` (POSIX mode).
pub fn shlex_split(s: &str) -> std::result::Result<Vec<String>, String> {
    let mut out = vec![];
    let mut cur = String::new();
    let mut in_tok = false;
    let mut chars = s.chars().peekable();
    while let Some(c) = chars.next() {
        match c {
            c if c.is_whitespace() => {
                if in_tok {
                    out.push(std::mem::take(&mut cur));
                    in_tok = false;
                }
            }
            '\'' => {
                in_tok = true;
                loop {
                    match chars.next() {
                        Some('\'') => break,
                        Some(x) => cur.push(x),
                        None => return Err("No closing quotation".into()),
                    }
                }
            }
            '"' => {
                in_tok = true;
                loop {
                    match chars.next() {
                        Some('"') => break,
                        Some('\\') => match chars.next() {
                            Some(x @ ('"' | '\\' | '$' | '`' | '\n')) => cur.push(x),
                            Some(x) => {
                                cur.push('\\');
                                cur.push(x);
                            }
                            None => return Err("No closing quotation".into()),
                        },
                        Some(x) => cur.push(x),
                        None => return Err("No closing quotation".into()),
                    }
                }
            }
            '\\' => {
                in_tok = true;
                match chars.next() {
                    Some(x) => cur.push(x),
                    None => return Err("No escaped character".into()),
                }
            }
            '#' if !in_tok => {
                // comments=False in shlex.split: '#' is a word character
                in_tok = true;
                cur.push('#');
            }
            c => {
                in_tok = true;
                cur.push(c);
            }
        }
    }
    if in_tok {
        out.push(cur);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shlex() {
        assert_eq!(shlex_split("a 'b c' \"d\\\"e\" f\\ g").unwrap(), vec!["a", "b c", "d\"e", "f g"]);
        assert_eq!(shlex_split("  ").unwrap(), Vec::<String>::new());
    }

    #[test]
    fn eq() {
        assert!(equals("True", "1"));
        assert!(equals("1.0", "1"));
        assert!(!equals("a", "b"));
    }

    #[test]
    fn paths() {
        assert_eq!(py_path_str(Path::new("/a//b/./c/")), "/a/b/c");
        assert_eq!(py_path_str(Path::new("a/b")), "a/b");
    }
}
