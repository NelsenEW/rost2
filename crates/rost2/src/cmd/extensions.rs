//! `ros2 extensions`, `ros2 extension_points` and `ros2 plugin list`.
//!
//! ros2cli lists Python entry points. rost2 reads the same installed metadata
//! (`*.dist-info` / `*.egg-info` `entry_points.txt` on the interpreter's
//! `sys.path`, in `importlib.metadata` order) and takes the class docstrings
//! from the Python sources, so no Python interpreter is needed.

use crate::ctx::{Ctx, println};
use anyhow::{Result, bail};
use clap::{Args, Subcommand};
use rost2_core::pyexpr::{self, Py};
use std::collections::{BTreeMap, HashSet};
use std::path::{Path, PathBuf};

#[derive(Args)]
pub struct ExtArgs {
    /// Also show entries which failed to load (prefixed with `- `)
    #[arg(long, short = 'a')]
    all: bool,
    /// Show more information for each entry
    #[arg(long, short = 'v')]
    verbose: bool,
}

#[derive(Subcommand)]
pub enum PluginCmd {
    /// Output a list of plugins
    List(PluginListArgs),
}

#[derive(Args)]
pub struct PluginListArgs {
    /// List the packages that register plugins
    #[arg(long)]
    packages: bool,
    /// Name of the package to list plugins from
    #[arg(long)]
    package: Option<String>,
}

// ------------------------------------------------------------ sys.path -----

/// The `sys.path` the `ros2` script would run with.
pub fn sys_path() -> Vec<PathBuf> {
    let mut out = Vec::new();
    // sys.path[0]: directory of the `ros2` console script.
    if let Some(ros2) = find_ros2_script() {
        if let Some(d) = ros2.parent() {
            out.push(d.to_path_buf());
        }
    }
    if let Some(pp) = std::env::var_os("PYTHONPATH") {
        out.extend(std::env::split_paths(&pp).filter(|p| !p.as_os_str().is_empty()));
    }
    let ver = python_version();
    out.push(PathBuf::from(format!("/usr/lib/python{}.zip", ver.replace('.', ""))));
    out.push(PathBuf::from(format!("/usr/lib/python{ver}")));
    out.push(PathBuf::from(format!("/usr/lib/python{ver}/lib-dynload")));
    if std::env::var_os("PYTHONNOUSERSITE").is_none()
        && let Some(home) = std::env::var_os("HOME")
    {
        let user = Path::new(&home).join(format!(".local/lib/python{ver}/site-packages"));
        if user.is_dir() {
            out.push(user);
        }
    }
    out.push(PathBuf::from(format!("/usr/local/lib/python{ver}/dist-packages")));
    out.push(PathBuf::from("/usr/lib/python3/dist-packages"));
    let extra = PathBuf::from(format!("/usr/lib/python{ver}/dist-packages"));
    if extra.is_dir() {
        out.push(extra);
    }
    let mut seen = HashSet::new();
    out.retain(|p| seen.insert(p.clone()));
    out
}

pub fn find_ros2_script() -> Option<PathBuf> {
    let distro = std::env::var("ROS_DISTRO").unwrap_or_else(|_| "jazzy".into());
    for prefix in rost2_core::idl::AmentIndex::from_env().prefixes {
        let p = prefix.join("bin/ros2");
        if p.is_file() {
            return Some(p);
        }
    }
    let p = PathBuf::from(format!("/opt/ros/{distro}/bin/ros2"));
    p.is_file().then_some(p)
}

/// `3.12` from the interpreter the ros2 script runs with.
fn python_version() -> String {
    let parse = |name: &str| -> Option<String> {
        let v = name.strip_prefix("python")?;
        (v.split('.').count() == 2 && v.split('.').all(|x| !x.is_empty() && x.chars().all(|c| c.is_ascii_digit()))).then(|| v.to_string())
    };
    if let Ok(t) = std::fs::read_link("/usr/bin/python3")
        && let Some(v) = t.file_name().and_then(|n| parse(&n.to_string_lossy()))
    {
        return v;
    }
    // Highest /usr/lib/python3.N
    let mut best: Option<(u32, String)> = None;
    if let Ok(rd) = std::fs::read_dir("/usr/lib") {
        for e in rd.flatten() {
            if let Some(v) = parse(&e.file_name().to_string_lossy())
                && let Some(minor) = v.split('.').nth(1).and_then(|m| m.parse::<u32>().ok())
                && best.as_ref().is_none_or(|(b, _)| minor > *b)
            {
                best = Some((minor, v));
            }
        }
    }
    best.map(|b| b.1).unwrap_or_else(|| "3.12".into())
}

// ------------------------------------------------------- entry points ------

/// One `name = module:attr` line from an `entry_points.txt`.
#[derive(Debug, Clone)]
pub struct EntryPoint {
    pub group: String,
    pub name: String,
    pub module: String,
    pub attr: Option<String>,
}

/// Distribution metadata directories in `importlib.metadata.distributions()` order.
fn distributions(path: &[PathBuf]) -> Vec<PathBuf> {
    let mut out = Vec::new();
    for dir in path {
        let Ok(rd) = std::fs::read_dir(dir) else { continue };
        for e in rd.flatten() {
            let low = e.file_name().to_string_lossy().to_lowercase();
            if low.ends_with(".dist-info") || low.ends_with(".egg-info") {
                out.push(e.path());
            }
        }
    }
    out
}

/// Normalized distribution name (`PathDistribution._normalized_name`: from
/// the metadata directory name).
fn dist_name(dist: &Path) -> String {
    let stem = dist.file_name().unwrap_or_default().to_string_lossy().into_owned();
    let filename = stem.rsplit_once('.').map(|x| x.0).unwrap_or(&stem);
    normalize(filename.split('-').next().unwrap_or(""))
}

fn normalize(n: &str) -> String {
    let mut out = String::new();
    let mut sep = false;
    for c in n.chars() {
        if c == '-' || c == '_' || c == '.' {
            sep = true;
        } else {
            if sep && !out.is_empty() {
                out.push('_');
            }
            sep = false;
            out.extend(c.to_lowercase());
        }
    }
    out
}

fn parse_entry_points(dist: &Path) -> Vec<EntryPoint> {
    let Ok(text) = std::fs::read_to_string(dist.join("entry_points.txt")) else { return vec![] };
    let mut group = String::new();
    let mut out = Vec::new();
    for line in text.lines() {
        let l = line.trim();
        if l.is_empty() || l.starts_with('#') || l.starts_with(';') {
            continue;
        }
        if l.starts_with('[') && l.ends_with(']') {
            group = l[1..l.len() - 1].trim().to_string();
            continue;
        }
        let Some((name, value)) = l.split_once('=') else { continue };
        let value = value.trim();
        // `module:attr [extras]`
        let value = value.split('[').next().unwrap_or("").trim();
        let (module, attr) = match value.split_once(':') {
            Some((m, a)) => (m.trim().to_string(), Some(a.trim().to_string())),
            None => (value.to_string(), None),
        };
        out.push(EntryPoint { group: group.clone(), name: name.trim().to_string(), module, attr });
    }
    out
}

/// `importlib.metadata.entry_points().select(group=...)` as ros2cli's
/// `get_entry_points` sees it: unique distributions (first on the path wins),
/// later entry points with the same name replace earlier ones.
pub fn entry_points(group: &str) -> Vec<EntryPoint> {
    let mut seen = HashSet::new();
    let mut out: Vec<EntryPoint> = Vec::new();
    for dist in distributions(&sys_path()) {
        if !seen.insert(dist_name(&dist)) {
            continue;
        }
        for ep in parse_entry_points(&dist) {
            if ep.group != group {
                continue;
            }
            if let Some(i) = out.iter().position(|e| e.name == ep.name) {
                out.remove(i);
            }
            out.push(ep);
        }
    }
    out
}

/// ros2cli `get_all_entry_points`: group -> name -> entry point, for every
/// registered extension point (all distributions, last one wins).
fn all_entry_points() -> BTreeMap<String, BTreeMap<String, EntryPoint>> {
    let groups: HashSet<String> = entry_points(EXTENSION_POINT_GROUP).into_iter().map(|e| e.name).collect();
    let mut out: BTreeMap<String, BTreeMap<String, EntryPoint>> = BTreeMap::new();
    for dist in distributions(&sys_path()) {
        for ep in parse_entry_points(&dist) {
            if groups.contains(&ep.group) {
                out.entry(ep.group.clone()).or_default().insert(ep.name.clone(), ep);
            }
        }
    }
    out
}

const EXTENSION_POINT_GROUP: &str = "ros2cli.extension_point";

// ------------------------------------------- static Python source lookup ---

/// What `entry_point.load()` would have produced, as far as we need it.
#[derive(Debug, Default, Clone)]
struct ClassInfo {
    doc: Option<String>,
    /// Class-level `NAME = 'literal'` assignments (own and inherited).
    attrs: BTreeMap<String, String>,
}

fn module_file(path: &[PathBuf], module: &str) -> Result<PathBuf, String> {
    let parts: Vec<&str> = module.split('.').collect();
    for depth in 1..=parts.len() {
        let rel: PathBuf = parts[..depth].iter().collect();
        let last = depth == parts.len();
        let mut found = None;
        for dir in path {
            let pkg = dir.join(&rel).join("__init__.py");
            let file = dir.join(&rel).with_extension("py");
            if pkg.is_file() {
                found = Some(pkg);
                break;
            }
            if file.is_file() {
                found = Some(file);
                break;
            }
            if !last && dir.join(&rel).is_dir() {
                // namespace package
                found = Some(dir.join(&rel));
                break;
            }
        }
        match found {
            Some(f) if last => return Ok(f),
            Some(_) => {}
            None => return Err(format!("No module named '{}'", parts[..depth].join("."))),
        }
    }
    Err(format!("No module named '{module}'"))
}

/// Top-level logical lines of a Python source: (indent, text), with
/// continuation lines (open brackets, triple-quoted strings, `\`) joined.
fn logical_lines(src: &str) -> Vec<(usize, String)> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut indent = 0;
    let mut depth: i32 = 0;
    let mut in_str: Option<&str> = None;
    for line in src.lines() {
        if cur.is_empty() && in_str.is_none() {
            let t = line.trim_start();
            if t.is_empty() || t.starts_with('#') {
                continue;
            }
            indent = line.len() - t.len();
        }
        let mut i = 0;
        let b = line.as_bytes();
        while i < b.len() {
            if let Some(q) = in_str {
                // bytes: `i` can be inside a non-ASCII character
                if b[i..].starts_with(q.as_bytes()) {
                    in_str = None;
                    i += q.len();
                    continue;
                }
                if b[i] == b'\\' {
                    i += 2;
                    continue;
                }
                i += 1;
                continue;
            }
            match b[i] {
                b'#' => break,
                b'"' | b'\'' => {
                    let q = if line[i..].starts_with("\"\"\"") {
                        "\"\"\""
                    } else if line[i..].starts_with("'''") {
                        "'''"
                    } else if b[i] == b'"' {
                        "\""
                    } else {
                        "'"
                    };
                    in_str = Some(q);
                    i += q.len();
                    continue;
                }
                b'(' | b'[' | b'{' => depth += 1,
                b')' | b']' | b'}' => depth -= 1,
                _ => {}
            }
            i += 1;
        }
        // single-quoted strings end at the line end
        if matches!(in_str, Some("\"") | Some("'")) {
            in_str = None;
        }
        if !cur.is_empty() {
            cur.push('\n');
        }
        let piece = if cur.is_empty() { line.trim_start() } else { line };
        cur.push_str(piece);
        let continued = in_str.is_some() || depth > 0 || line.trim_end().ends_with('\\');
        if !continued {
            out.push((indent, std::mem::take(&mut cur)));
            depth = 0;
        }
    }
    if !cur.is_empty() {
        out.push((indent, cur));
    }
    out
}

fn string_literal(text: &str) -> Option<String> {
    let t = text.trim();
    let first = t.chars().next()?;
    if !(first == '"' || first == '\'' || (t.len() > 1 && "rRuUbB".contains(first) && t[1..].starts_with(['"', '\'']))) {
        return None;
    }
    match pyexpr::eval(t, Py::None) {
        Ok(Py::Str(s)) => Some(s.to_string()),
        _ => None,
    }
}

fn ident(s: &str) -> &str {
    let end = s.find(|c: char| !(c.is_alphanumeric() || c == '_')).unwrap_or(s.len());
    &s[..end]
}

fn resolve_relative(module: &str, is_pkg: bool, target: &str) -> String {
    let dots = target.chars().take_while(|c| *c == '.').count();
    if dots == 0 {
        return target.to_string();
    }
    let mut base: Vec<&str> = module.split('.').collect();
    if !is_pkg {
        base.pop();
    }
    for _ in 1..dots {
        base.pop();
    }
    let rest = &target[dots..];
    if rest.is_empty() { base.join(".") } else { format!("{}.{rest}", base.join(".")) }
}

/// Find class `name` in `module` (following simple re-exports and bases).
fn find_class(path: &[PathBuf], module: &str, name: &str, depth: usize) -> Result<ClassInfo, String> {
    if depth > 8 {
        return Ok(ClassInfo::default());
    }
    let file = module_file(path, module)?;
    let is_pkg = file.file_name().is_some_and(|f| f == "__init__.py");
    let src = std::fs::read_to_string(&file).unwrap_or_default();
    let lines = logical_lines(&src);
    let mut found: Option<Result<ClassInfo, String>> = None;
    let mut imports: BTreeMap<String, (String, String)> = BTreeMap::new(); // local -> (module, name)
    let mut i = 0;
    while i < lines.len() {
        let (ind, text) = &lines[i];
        if *ind != 0 {
            i += 1;
            continue;
        }
        if let Some(rest) = text.strip_prefix("from ")
            && let Some((m, names)) = rest.split_once(" import ")
        {
            let m = resolve_relative(module, is_pkg, m.trim());
            let names = names.replace(['(', ')', '\n', '\\'], " ");
            for n in names.split(',') {
                let n = n.trim();
                if n.is_empty() {
                    continue;
                }
                let (orig, local) = match n.split_once(" as ") {
                    Some((o, l)) => (o.trim(), l.trim()),
                    None => (n, n),
                };
                imports.insert(local.to_string(), (m.clone(), orig.to_string()));
            }
        } else if let Some(rest) = text.strip_prefix("class ")
            && ident(rest) == name
        {
            let mut info = ClassInfo::default();
            // bases first, so own attributes override inherited ones
            let after = &rest[name.len()..];
            if let Some(b) = after.trim_start().strip_prefix('(')
                && let Some(b) = b.rsplit_once(')').map(|x| x.0)
            {
                for base in b.split(',') {
                    let base = base.trim();
                    if base.is_empty() || base.contains('=') {
                        continue;
                    }
                    let (bm, bn) = match base.rsplit_once('.') {
                        Some((q, n)) => match imports.get(q) {
                            Some((m, o)) => (format!("{m}.{o}"), n.to_string()),
                            None => (q.to_string(), n.to_string()),
                        },
                        None => match imports.get(base) {
                            Some((m, o)) => (m.clone(), o.clone()),
                            None => (module.to_string(), base.to_string()),
                        },
                    };
                    if bn == "object" {
                        continue;
                    }
                    if let Ok(bi) = find_class(path, &bm, &bn, depth + 1) {
                        info.attrs.extend(bi.attrs);
                    }
                }
            }
            // class body
            let mut first = true;
            let mut body_indent = None;
            let mut j = i + 1;
            while j < lines.len() && lines[j].0 > 0 {
                let (bi, bt) = &lines[j];
                let bi_expected = *body_indent.get_or_insert(*bi);
                if *bi == bi_expected {
                    if first {
                        info.doc = string_literal(bt);
                    }
                    first = false;
                    if let Some((lhs, rhs)) = bt.split_once('=')
                        && !lhs.contains(['(', '[', '!', '<', '>'])
                        && !rhs.starts_with('=')
                        && let Some(v) = string_literal(rhs)
                    {
                        info.attrs.insert(lhs.trim().to_string(), v);
                    }
                }
                j += 1;
            }
            found = Some(Ok(info));
            i = j;
            continue;
        } else if let Some((lhs, rhs)) = text.split_once('=')
            && lhs.trim() == name
            && !rhs.starts_with('=')
        {
            // `Name = Other`
            let rhs = rhs.trim();
            if !rhs.is_empty() && ident(rhs) == rhs {
                let r = match imports.get(rhs) {
                    Some((m, o)) => find_class(path, m, o, depth + 1),
                    None => find_class(path, module, rhs, depth + 1),
                };
                found = Some(r);
            }
        }
        i += 1;
    }
    if let Some(f) = found {
        return f;
    }
    if let Some((m, o)) = imports.get(name) {
        // `from .x import Name` re-export, or a submodule import
        return match find_class(path, m, o, depth + 1) {
            Ok(c) => Ok(c),
            Err(e) if e.starts_with("No module named") => Err(e),
            Err(_) => find_class(path, &format!("{m}.{o}"), o, depth + 1).map_err(|_| format!("cannot import name '{o}' from '{m}'")),
        };
    }
    Err(format!("module '{module}' has no attribute '{name}'"))
}

/// Load an entry point "statically": `Ok(class info)` or the exception text.
fn load(path: &[PathBuf], ep: &EntryPoint) -> Result<ClassInfo, String> {
    match &ep.attr {
        None => {
            // A module: its docstring
            let file = module_file(path, &ep.module)?;
            let src = std::fs::read_to_string(&file).unwrap_or_default();
            let doc = logical_lines(&src).first().and_then(|(i, t)| if *i == 0 { string_literal(t) } else { None });
            Ok(ClassInfo { doc, attrs: BTreeMap::new() })
        }
        Some(attr) => {
            let mut parts = attr.split('.');
            let first = parts.next().unwrap_or("");
            let info = find_class(path, &ep.module, first, 0)?;
            Ok(info)
        }
    }
}

/// ros2cli `get_first_line_doc`.
fn first_line(doc: Option<&str>) -> String {
    let Some(doc) = doc.filter(|d| !d.is_empty()) else { return String::new() };
    let lines: Vec<&str> = doc.lines().collect();
    let line = match lines.first() {
        None => return String::new(),
        Some(l) if !l.is_empty() => *l,
        _ => lines.get(1).copied().unwrap_or(""),
    };
    line.trim().trim_end_matches('.').to_string()
}

/// First line of the docstring of the class an entry point refers to.
pub fn first_line_doc(ep: &EntryPoint) -> String {
    let path = sys_path();
    load(&path, ep).map(|c| first_line(c.doc.as_deref())).unwrap_or_default()
}

// ------------------------------------------------------------- verbs -------

/// Python 3.10+ `importlib.metadata.EntryPoint` has no `module_name`, so
/// ros2cli's `--verbose` raises after the first entry's line. We mirror it.
fn verbose_crash() -> anyhow::Error {
    anyhow::anyhow!(
        "Traceback (most recent call last):\n  ...\nAttributeError: 'EntryPoint' object has no attribute 'module_name'"
    )
}

pub fn run_extensions(_ctx: &Ctx, a: ExtArgs) -> Result<i32> {
    let path = sys_path();
    for (group, eps) in all_entry_points() {
        println(&group);
        for ep in eps.values() {
            let (prefix, doc, reason) = match load(&path, ep) {
                Ok(c) => (" ", first_line(c.doc.as_deref()), None),
                Err(e) if a.all => ("-", String::new(), Some(e)),
                Err(_) => continue,
            };
            println(&format!("{prefix} {}: {doc}", ep.name));
            if a.verbose {
                return Err(verbose_crash());
            }
            if let Some(r) = reason {
                println(&format!("{prefix}   reason: {r}"));
            }
        }
    }
    Ok(0)
}

pub fn run_extension_points(_ctx: &Ctx, a: ExtArgs) -> Result<i32> {
    let path = sys_path();
    let mut eps = entry_points(EXTENSION_POINT_GROUP);
    eps.sort_by(|x, y| x.name.cmp(&y.name));
    for ep in eps {
        let (prefix, doc, reason) = match load(&path, &ep) {
            Ok(c) => ("", first_line(c.doc.as_deref()), None),
            Err(e) if a.all => ("- ", String::new(), Some(e)),
            Err(_) => continue,
        };
        println(&format!("{prefix}{}: {doc}", ep.name));
        if a.verbose {
            return Err(verbose_crash());
        }
        if let Some(r) = reason {
            println(&format!("{prefix}   reason: {r}"));
        }
    }
    Ok(0)
}

// ------------------------------------------------------- plugin list -------

const PLUGIN_RESOURCE_TYPE: &str = "__pluginlib__plugin";

/// (package, [relative plugin xml paths]) as ros2plugin's
/// `get_registered_plugin_resources` (a package registering into several
/// plugin resource types appears once per type).
fn plugin_resources(index: &rost2_core::idl::AmentIndex) -> Vec<(String, Vec<String>)> {
    let mut types: Vec<String> = Vec::new();
    for prefix in &index.prefixes {
        if let Ok(rd) = std::fs::read_dir(prefix.join("share/ament_index/resource_index")) {
            for e in rd.flatten() {
                let n = e.file_name().to_string_lossy().into_owned();
                if n.contains(PLUGIN_RESOURCE_TYPE) && !types.contains(&n) {
                    types.push(n);
                }
            }
        }
    }
    types.sort();
    let mut packages = Vec::new();
    for t in &types {
        packages.extend(index.resources(t).into_keys());
    }
    packages
        .into_iter()
        .map(|pkg| {
            let mut res = Vec::new();
            for t in &types {
                if let Some((_, content)) = index.resource(t, &pkg) {
                    res.extend(content.lines().map(|l| l.split(';').next().unwrap_or("").to_string()));
                }
            }
            (pkg, res)
        })
        .collect()
}

#[derive(Debug)]
struct XmlClass {
    name: Option<String>,
    ty: Option<String>,
    base: Option<String>,
}

fn xml_unescape(v: &str) -> String {
    let mut out = String::new();
    let mut rest = v;
    while let Some(i) = rest.find('&') {
        out.push_str(&rest[..i]);
        let r = &rest[i..];
        let Some(end) = r.find(';') else {
            out.push_str(r);
            return out;
        };
        let ent = &r[1..end];
        let c = match ent {
            "amp" => Some('&'),
            "lt" => Some('<'),
            "gt" => Some('>'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            _ if ent.starts_with("#x") => u32::from_str_radix(&ent[2..], 16).ok().and_then(char::from_u32),
            _ if ent.starts_with('#') => ent[1..].parse().ok().and_then(char::from_u32),
            _ => None,
        };
        match c {
            Some(c) => out.push(c),
            None => out.push_str(&r[..=end]),
        }
        rest = &r[end + 1..];
    }
    out.push_str(rest);
    // attribute value normalization
    out.replace(['\n', '\t', '\r'], " ")
}

/// All `<class>` elements (document order) of a plugin manifest.
fn xml_classes(text: &str) -> Result<Vec<XmlClass>, String> {
    let mut out = Vec::new();
    let mut rest = text;
    let mut depth = 0i32;
    while let Some(i) = rest.find('<') {
        rest = &rest[i..];
        if let Some(r) = rest.strip_prefix("<!--") {
            let end = r.find("-->").ok_or("unclosed comment")?;
            rest = &r[end + 3..];
            continue;
        }
        if let Some(r) = rest.strip_prefix("<![CDATA[") {
            let end = r.find("]]>").ok_or("unclosed CDATA section")?;
            rest = &r[end + 3..];
            continue;
        }
        if rest.starts_with("<?") || rest.starts_with("<!") {
            let end = rest.find('>').ok_or("unclosed token")?;
            rest = &rest[end + 1..];
            continue;
        }
        // tag: find the closing '>' outside quotes
        let b = rest.as_bytes();
        let mut j = 1;
        let mut q: Option<u8> = None;
        while j < b.len() {
            match (q, b[j]) {
                (None, b'"') | (None, b'\'') => q = Some(b[j]),
                (Some(x), c) if c == x => q = None,
                (None, b'>') => break,
                _ => {}
            }
            j += 1;
        }
        if j >= b.len() {
            return Err("unclosed token".into());
        }
        let tag = &rest[1..j];
        rest = &rest[j + 1..];
        if let Some(_close) = tag.strip_prefix('/') {
            depth -= 1;
            continue;
        }
        let self_closing = tag.ends_with('/');
        let tag = tag.trim_end_matches('/');
        let name_end = tag.find(|c: char| c.is_whitespace()).unwrap_or(tag.len());
        let tname = &tag[..name_end];
        if !self_closing {
            depth += 1;
        }
        if tname != "class" {
            continue;
        }
        // attributes
        let mut attrs: BTreeMap<String, String> = BTreeMap::new();
        let mut a = tag[name_end..].trim_start();
        while !a.is_empty() {
            let Some(eq) = a.find('=') else { break };
            let key = a[..eq].trim().to_string();
            let v = a[eq + 1..].trim_start();
            let Some(qc) = v.chars().next().filter(|c| *c == '"' || *c == '\'') else {
                return Err("not well-formed (invalid token)".into());
            };
            let Some(end) = v[1..].find(qc) else { return Err("not well-formed (invalid token)".into()) };
            attrs.insert(key, xml_unescape(&v[1..1 + end]));
            a = v[end + 2..].trim_start();
        }
        out.push(XmlClass { name: attrs.get("name").cloned(), ty: attrs.get("type").cloned(), base: attrs.get("base_class_type").cloned() });
    }
    if depth != 0 {
        return Err("no element found".into());
    }
    Ok(out)
}

pub fn run_plugin(ctx: &Ctx, cmd: PluginCmd) -> Result<i32> {
    let PluginCmd::List(a) = cmd;
    let _ = ctx;
    let index = rost2_core::idl::AmentIndex::from_env();
    let mut resources = plugin_resources(&index);
    resources.sort();
    if a.packages {
        for (pkg, _) in &resources {
            println(pkg);
        }
        return Ok(0);
    }
    if let Some(p) = &a.package {
        resources.retain(|(pkg, _)| pkg == p);
    }
    for (pkg, res) in resources {
        println(&format!("{pkg}:"));
        let mut plugins: Vec<String> = Vec::new();
        for r in res {
            let Some(prefix) = index.package_prefix(&pkg) else {
                println(&format!("Package {pkg} not found."));
                continue;
            };
            let xml = if r.is_empty() { prefix.join("") } else { prefix.join(&r) };
            if !xml.is_file() {
                let base = if r.is_empty() { String::new() } else { xml.file_name().unwrap_or_default().to_string_lossy().into_owned() };
                println(&format!("XML manifest {base} not found."));
                continue;
            }
            let text = std::fs::read_to_string(&xml)?;
            match xml_classes(&text) {
                Ok(classes) => {
                    for c in classes {
                        let (Some(ty), Some(base)) = (c.ty, c.base) else {
                            bail!("KeyError: 'type'");
                        };
                        let name = c.name.unwrap_or_else(|| ty.clone());
                        plugins.push(format!("\t{name} [{ty}] (base: {base})"));
                    }
                }
                Err(e) => println(&format!("Failed to parse plugin XML file: {}\nXML error: {e}", xml.display())),
            }
        }
        if !plugins.is_empty() {
            println(&plugins.join("\n"));
        }
    }
    Ok(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn non_ascii_source() {
        let l = logical_lines("A = 'caf\u{e9} \u{2013} \\\u{b0}'\nclass X:\n    \"\"\"D\u{e9}j\u{e0} vu.\"\"\"\n");
        assert_eq!(l.iter().map(|(i, _)| *i).collect::<Vec<_>>(), [0, 0, 4]);
    }

    #[test]
    fn docstrings_from_source() {
        let src = "import x\n\n\nclass Foo(Bar):\n    \"\"\"\n    The extension point for 'x'.\n\n    More.\n    \"\"\"\n\n    NAME = None\n    EXTENSION_POINT_VERSION = '0.1'\n\n    def f(self):\n        pass\n";
        let lines = logical_lines(src);
        assert_eq!(lines[0], (0, "import x".to_string()));
        assert!(lines[1].1.starts_with("class Foo"));
        assert_eq!(lines[2].0, 4);
        let doc = string_literal(&lines[2].1);
        assert_eq!(first_line(doc.as_deref()), "The extension point for 'x'");
        assert_eq!(first_line(Some("List extensions.")), "List extensions");
    }

    #[test]
    fn plugin_xml() {
        let x = r#"<?xml version="1.0"?>
<!-- <class name="hidden" type="a" base_class_type="b"/> -->
<library path="lib">
  <class name="mcap" type="rosbag2_storage_plugins::MCAPStorage"
         base_class_type="rosbag2_storage::storage_interfaces::ReadWriteInterface">
    <description>x &amp; y</description>
  </class>
  <class type="t&lt;1&gt;" base_class_type="b"/>
</library>"#;
        let c = xml_classes(x).unwrap();
        assert_eq!(c.len(), 2);
        assert_eq!(c[0].name.as_deref(), Some("mcap"));
        assert_eq!(c[1].ty.as_deref(), Some("t<1>"));
        assert!(c[1].name.is_none());
    }

    #[test]
    fn normalize_names() {
        assert_eq!(normalize("ros2cli"), "ros2cli");
        assert_eq!(normalize("Foo.Bar-baz__x"), "foo_bar_baz_x");
    }
}
