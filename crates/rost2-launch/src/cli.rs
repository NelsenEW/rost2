//! `ros2 launch` (ros2launch.command.launch / ros2launch.api).

use crate::action::*;
use crate::context::LaunchContext;
use crate::exec::Executor;
use crate::subst::text;
use crate::Result;
use std::io::IsTerminal;
use std::rc::Rc;
use std::sync::Arc;

pub use crate::ros::RosClient;

#[derive(Default)]
struct Opts {
    noninteractive: bool,
    debug: bool,
    print: bool,
    show_args: bool,
    show_all: bool,
    log_file_name: String,
    launch_prefix: Option<String>,
    launch_prefix_filter: Option<String>,
    positionals: Vec<String>,
}

/// Read the canonical command line made by rost2's argparse front end (long
/// options, `--option=value`, positionals after `--`). Help, usage errors and
/// other spellings are handled there.
fn parse_args(args: &[String]) -> std::result::Result<Opts, String> {
    let mut o = Opts { noninteractive: !std::io::stdin().is_terminal(), log_file_name: "launch".into(), ..Default::default() };
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let (flag, value) = match a.split_once('=') {
            Some((f, v)) if f.starts_with("--") => (f, v.to_string()),
            _ => (a.as_str(), String::new()),
        };
        match flag {
            "--" => {
                o.positionals.extend(it.by_ref().cloned());
            }
            "--noninteractive" => o.noninteractive = true,
            "--debug" => o.debug = true,
            "--print" => o.print = true,
            "--show-args" => o.show_args = true,
            "--show-all-subprocesses-output" => o.show_all = true,
            "--log-file-name" => o.log_file_name = value,
            "--launch-prefix" => o.launch_prefix = Some(value),
            "--launch-prefix-filter" => o.launch_prefix_filter = Some(value),
            f if f.starts_with('-') => return Err(format!("ros2: error: unrecognized arguments: {a}")),
            _ => o.positionals.push(a.clone()),
        }
    }
    if o.positionals.is_empty() {
        return Err("ros2 launch: error: the following arguments are required: package_name".into());
    }
    Ok(o)
}

/// `get_share_file_path_from_package`.
fn share_file_path(pkg: &str, file: Option<&str>) -> std::result::Result<String, String> {
    let mut ctx = LaunchContext::bare();
    let prefix = match ctx.package_prefix(pkg) {
        Ok(p) => p,
        Err(e) => return Err(format!("Package '{pkg}' not found: {}", e.msg)),
    };
    let share = prefix.join("share").join(pkg);
    let file = file.unwrap_or("None");
    let mut found = vec![];
    let mut stack = vec![share.clone()];
    while let Some(d) = stack.pop() {
        let Ok(rd) = std::fs::read_dir(&d) else { continue };
        let mut entries: Vec<_> = rd.flatten().collect();
        entries.sort_by_key(|e| e.file_name());
        let mut dirs = vec![];
        for e in entries {
            let p = e.path();
            let is_dir = std::fs::metadata(&p).map(|m| m.is_dir()).unwrap_or(false);
            if is_dir {
                dirs.push(p);
            } else if e.file_name().to_string_lossy() == file {
                found.push(p.display().to_string());
            }
        }
        for d in dirs.into_iter().rev() {
            stack.push(d);
        }
    }
    match found.len() {
        0 => Err(format!(
            "file '{file}' was not found in the share directory of package '{pkg}' which is at '{}'",
            share.display()
        )),
        1 => Ok(found.remove(0)),
        _ => Err(format!(
            "file '{file}' was found more than once in the share directory of package '{pkg}': [{}]",
            found.iter().map(|p| format!("'{p}'")).collect::<Vec<_>>().join(", ")
        )),
    }
}

/// `get_launch_description_from_any_launch_file` (and the python/frontend variants).
pub fn load_launch_file(path: &str, kind: &str) -> Result<Rc<LaunchDescription>> {
    let frontend = |p: &str| -> Result<Rc<LaunchDescription>> {
        let root = crate::frontend::load_file(p)?;
        crate::frontend::parse::parse_description(&root)
    };
    let python = |p: &str| -> Result<Rc<LaunchDescription>> { crate::python::load_python_launch_file(p) };
    match kind {
        "python" => return python(path),
        "frontend" => return frontend(path),
        _ => {}
    }
    let name = path.rsplit('/').next().unwrap_or(path);
    let ext = match name.rsplit_once('.') {
        Some((_, e)) => e.to_string(),
        None => String::new(),
    };
    let py_first = ext == "py";
    let mut errors = vec![];
    let order: [bool; 2] = if py_first { [true, false] } else { [false, true] };
    for is_py in order {
        let r = if is_py { python(path) } else { frontend(path) };
        match r {
            Ok(d) => return Ok(d),
            Err(e) => errors.push(format!("{}: {}", e.kind, e.msg)),
        }
    }
    let ext = if py_first || crate::frontend::is_frontend_file(name) { ext } else { String::new() };
    Err(crate::launch_file_error(&ext, &errors))
}

fn parse_launch_arguments(args: &[String]) -> std::result::Result<Vec<(String, String)>, String> {
    let mut out: Vec<(String, String)> = vec![];
    for a in args {
        let count = a.matches(":=").count();
        if count == 0 || a.starts_with(":=") || (count == 1 && a.ends_with(":=")) {
            return Err(format!("malformed launch argument '{a}', expected format '<name>:=<value>'"));
        }
        let (n, v) = a.split_once(":=").unwrap();
        match out.iter_mut().find(|(k, _)| k == n) {
            Some(slot) => slot.1 = v.to_string(),
            None => out.push((n.to_string(), v.to_string())),
        }
    }
    Ok(out)
}

fn fail_msg(m: &str) -> i32 {
    eprintln!("{m}");
    1
}

/// Entry point: `ros2 launch <args>`; returns the process exit code.
pub fn run_cli(args: &[String], ros: Option<Arc<dyn RosClient>>) -> i32 {
    let o = match parse_args(args) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("{e}");
            return 2;
        }
    };
    crate::logging::set_debug(o.debug);
    crate::logging::init_formats();
    let first = &o.positionals[0];
    let mut launch_arguments: Vec<String> = vec![];
    let path;
    if std::path::Path::new(first).is_file() {
        path = first.clone();
        launch_arguments.extend(o.positionals[1..].iter().cloned());
    } else {
        // pkg file mode
        if first.contains('/') || first.is_empty() {
            eprintln!("Traceback (most recent call last):");
            eprintln!("ValueError: '{first}' is not a valid package name");
            return 1;
        }
        path = match share_file_path(first, o.positionals.get(1).map(String::as_str)) {
            Ok(p) => p,
            Err(e) => return fail_msg(&e),
        };
        launch_arguments.extend(o.positionals.iter().skip(2).cloned());
    }
    if o.launch_prefix.is_none() && o.launch_prefix_filter.is_some() {
        return fail_msg("--launch-prefix must be specified if --launch-prefix-filter is provided");
    }
    if o.show_all {
        // ros2launch sets this in os.environ, so children inherit it
        unsafe { std::env::set_var("OVERRIDE_LAUNCH_PROCESS_OUTPUT", "both") };
    }
    if o.print || o.show_args {
        crate::logging::disable_files();
        let ld = match load_launch_file(&path, "any") {
            Ok(d) => d,
            Err(e) => return fail_msg(&format!("{}: {}", e.kind, e.msg)),
        };
        if o.print {
            println!("{}", crate::introspect::format_launch_description(&ld));
        } else {
            print!("{}", crate::introspect::format_arguments(&ld));
        }
        // may hold Python objects: never drop them at process exit
        std::mem::forget(ld);
        return 0;
    }
    // an empty prefix, filter or log file name counts as not given
    if !o.log_file_name.is_empty() {
        crate::logging::set_log_file_name(&o.log_file_name);
    }
    if let Some(p) = o.launch_prefix.as_ref().filter(|p| !p.is_empty()) {
        launch_arguments.push(format!("launch-prefix:={p}"));
    }
    if let Some(f) = o.launch_prefix_filter.as_ref().filter(|f| !f.is_empty()) {
        launch_arguments.push(format!("launch-prefix-filter:={f}"));
    }
    let parsed = match parse_launch_arguments(&launch_arguments) {
        Ok(p) => p,
        Err(e) => return fail_msg(&e),
    };
    let ctx = LaunchContext::new(launch_arguments.clone(), o.noninteractive);
    let mut ex = Executor::new(ctx, ros);
    crate::process::install_signal_handlers(ex.tx.clone());
    let include = Action::new(Kind::Include(Include {
        source: crate::frontend::parse::any_source(text(path)),
        launch_arguments: parsed.into_iter().map(|(n, v)| (text(n), text(v))).collect(),
    }));
    ex.include_launch_description(Entity::Desc(LaunchDescription::new(vec![Entity::Action(include)])));
    let rc = ex.run();
    // a cancelled run (SIGTERM/SIGQUIT) leaves children behind like asyncio would kill them on loop close
    for pid in ex.running_pids() {
        let _ = crate::process::send_signal(pid, libc::SIGKILL);
    }
    std::mem::forget(ex);
    rc
}

