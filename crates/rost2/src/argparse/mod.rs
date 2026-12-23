//! argparse-compatible front end.
//!
//! ros2cli is a tree of Python `argparse` parsers. This module carries a static
//! copy of that tree (`spec.rs`, generated from the installed ros2cli by
//! `tools/gen_cli_spec.py`) and a port of argparse's parser and help formatter, so
//! `-h`, usage errors, abbreviations (`--no-d`), combined short flags and
//! multi-char short options (`-rf`) behave exactly like Python `ros2`.
//!
//! On success the command line is rewritten into a canonical form (every option
//! as its first `--long` spelling, values attached with `=`, positionals after
//! `--`), which the clap definitions of the native verbs then parse.

pub mod format;
pub mod parse;
#[allow(clippy::all)]
mod spec;
pub mod types;

use crate::plugins;
use parse::{Ctx, Ev, Stop};
pub use spec::PARSERS;
use types::*;

/// Verbs that read the canonical argv without clap (`rost2-launch`).
#[cfg(test)]
const WITHOUT_CLAP: &[&str] = &["launch"];

/// Commands whose `main` runs without a verb (all others print their help).
const RUN_WITHOUT_VERB: &[&str] = &["doctor", "wtf"];

pub enum Front {
    /// Hand this argv (without program name) to clap.
    Run(Vec<String>),
    /// Already handled (help printed, or usage error); exit with this code.
    Exit(i32),
}

#[allow(dead_code)]
pub fn find(path: &str) -> Option<usize> {
    PARSERS.iter().position(|p| p.path == path)
}

/// `parser.format_help()` at the current terminal width.
pub fn help_text(pi: usize) -> String {
    let mut f = format::HelpFormatter::new(&PARSERS[pi], format::default_width());
    if pi == 0 {
        f.commands_description = installed_commands_description();
    }
    let added = added(pi);
    if !added.is_empty() {
        let p = &PARSERS[pi];
        let builtin = p.groups.iter().find(|g| g.actions.iter().any(|&i| p.actions[i].kind == Kind::SubParsers));
        let list = f.commands_description.take().or(builtin.and_then(|g| g.description).map(String::from));
        f.commands_description = Some(plugins::merge_list(&list.unwrap_or_default(), added));
    }
    f.format_help()
}

/// Built-in commands or verbs of parser `pi` (empty for a verb).
fn builtin(pi: usize) -> Vec<&'static str> {
    PARSERS[pi].actions.iter().filter(|a| a.kind == Kind::SubParsers).flat_map(|a| a.sub.iter().map(|s| s.0)).collect()
}

/// Commands or verbs of parser `pi` that plugins add, with their descriptions.
fn added(pi: usize) -> std::collections::BTreeMap<String, String> {
    let builtin = builtin(pi);
    if builtin.is_empty() {
        return Default::default();
    }
    let parents: Vec<&str> = PARSERS.iter().enumerate().filter(|(i, _)| *i != 0 && has_subparsers(*i)).map(|(_, p)| p.path).collect();
    plugins::added(PARSERS[pi].path, &builtin, &parents)
}

/// A command or verb that is not built in: a plugin, or argparse's error.
fn unknown(pi: usize, word: &str, msg: &str, args: &[String]) -> Front {
    // The options before the word are flags, so the first plain argument is the command.
    let command = args.iter().position(|a| !a.starts_with('-')).unwrap_or(0);
    let from = if pi == 0 { command } else { command + 1 };
    let at = from + args[from..].iter().position(|a| a == word).unwrap_or(0);
    let help = |a: &[String]| a.iter().any(|a| a == "-h" || a == "--help");
    let added = added(pi);
    if added.contains_key(word) {
        // `ros2 -h hello` asks about ros2, not about the program (a Python extension gets
        // the whole command line, so the Python ros2 answers that itself)
        if help(&args[..at]) && plugins::program(PARSERS[pi].path, word).is_some() {
            print_help(if help(&args[..command]) { 0 } else { pi });
            return Front::Exit(0);
        }
        if let Some(code) = plugins::run(PARSERS[pi].path, word, args, at) {
            return Front::Exit(code);
        }
    }
    if added.is_empty() {
        return Front::Exit(error(pi, msg));
    }
    let mut all = builtin(pi);
    let choices = |all: &[&str]| {
        let quoted = |s: &&str| if format::python_minor() >= 13 { s.to_string() } else { format!("'{s}'") };
        format!("(choose from {})", all.iter().map(quoted).collect::<Vec<_>>().join(", "))
    };
    let static_choices = choices(&all);
    all.extend(added.keys().map(String::as_str));
    all.sort_unstable();
    Front::Exit(error(pi, &msg.replace(&static_choices, &choices(&all))))
}

/// `ros2 -h` lists the installed `ros2cli.command` extensions with the first
/// line of their docstring (ros2cli's `add_subparsers_on_demand`), hiding
/// `extension_points` and `extensions`. None when nothing is found on disk.
fn installed_commands_description() -> Option<String> {
    use crate::cmd::extensions::{entry_points, first_line_doc};
    let mut eps = entry_points("ros2cli.command");
    eps.sort_by(|a, b| a.name.cmp(&b.name));
    eps.dedup_by(|a, b| a.name == b.name);
    let shown: Vec<_> = eps.iter().filter(|e| e.name != "extension_points" && e.name != "extensions").collect();
    let width = shown.iter().map(|e| e.name.len()).max()?;
    let mut out = String::new();
    for e in shown {
        out.push_str(&format!("{:width$}  {}\n", e.name, first_line_doc(e)));
    }
    Some(out)
}

pub fn usage_text(pi: usize) -> String {
    format::HelpFormatter::new(&PARSERS[pi], format::default_width()).format_usage()
}

/// Print `parser.error(msg)` and return argparse's exit code.
pub fn error(pi: usize, msg: &str) -> i32 {
    use std::io::Write;
    let mut e = std::io::stderr().lock();
    let _ = write!(e, "{}", usage_text(pi));
    let _ = writeln!(e, "{}: error: {}", PARSERS[pi].prog, msg);
    2
}

fn print_help(pi: usize) {
    print_text(&help_text(pi));
}

fn print_text(text: &str) {
    use std::io::Write;
    let _ = write!(std::io::stdout().lock(), "{text}");
}

fn stop(s: Stop, args: &[String]) -> Front {
    match s {
        Stop::Unknown(pi, word, m) => unknown(pi, &word, &m, args),
        Stop::Help(pi) => {
            print_help(pi);
            Front::Exit(0)
        }
        Stop::Error(pi, m) => Front::Exit(error(pi, &m)),
        Stop::Crash(m) => {
            eprintln!("Traceback (most recent call last):\n{m}");
            Front::Exit(1)
        }
    }
}

/// The chain of selected sub-parsers: [(parser index, events of that parser)].
fn selected(events: &[Ev]) -> Vec<usize> {
    let mut out = Vec::new();
    let mut evs = events;
    loop {
        let next = evs.iter().find_map(|e| match e {
            Ev::Sub { child, events, .. } => Some((*child, events)),
            _ => None,
        });
        match next {
            Some((c, e)) => {
                out.push(c);
                evs = e;
            }
            None => return out,
        }
    }
}

fn has_subparsers(pi: usize) -> bool {
    PARSERS[pi].actions.iter().any(|a| a.kind == Kind::SubParsers)
}

/// Run the argparse front end on `args` (argv without the program name).
pub fn front(args: &[String]) -> Front {
    // `ros2` has no such option; bug reports need it
    if args.first().is_some_and(|a| a == "--version") {
        println!("rost2 {}", env!("CARGO_PKG_VERSION"));
        return Front::Exit(0);
    }
    // rost2-internal verbs (`daemon __run`, spawned by rost2 itself) are not ros2cli's
    if args.first().is_some_and(|c| c == "daemon") && args.get(1).is_some_and(|v| v == "__run") {
        return Front::Run(args.to_vec());
    }
    // ros2cli pre-parses with `parse_known_args` at every on-demand level before
    // the selected extension adds its arguments (help suppressed, errors fatal).
    let mut limit = 0;
    let mut selected_paths: Vec<&'static str>;
    loop {
        let ctx = Ctx { limit, help_exits: false, swap: None };
        let events = match parse::parse_known(0, args, &ctx) {
            Ok((ev, _)) => ev,
            Err(s @ (Stop::Error(..) | Stop::Unknown(..) | Stop::Crash(_))) => return stop(s, args),
            Err(Stop::Help(_)) => unreachable!(),
        };
        let chain = selected(&events);
        selected_paths = chain.iter().map(|&pi| PARSERS[pi].path).collect();
        match chain.get(limit) {
            Some(&pi) if has_subparsers(pi) => limit += 1,
            _ => break,
        }
    }
    let swap = match storage_variant(args, &selected_paths) {
        Ok(s) => s,
        Err(f) => return f,
    };
    let ctx = Ctx { limit: usize::MAX, help_exits: true, swap };
    let (events, extras) = match parse::parse_known(0, args, &ctx) {
        Ok(r) => r,
        Err(Stop::Help(pi)) if selected_paths.len() > parse::depth(pi) => {
            // `ros2 -h topic`: ros2cli lists the commands only when none is selected
            let mut f = format::HelpFormatter::new(&PARSERS[pi], format::default_width());
            f.commands_description = Some(String::new());
            print_text(&f.format_help());
            return Front::Exit(0);
        }
        Err(s) => return stop(s, args),
    };
    if !extras.is_empty() {
        return Front::Exit(error(0, &format!("unrecognized arguments: {}", extras.join(" "))));
    }
    let chain = selected(&events);
    let Some(&last) = chain.last() else {
        // `ros2` without a command
        print_help(0);
        return Front::Exit(0);
    };
    let path = PARSERS[last].path;
    if chain.len() == 1 && has_subparsers(last) && !RUN_WITHOUT_VERB.contains(&path) {
        // `ros2 topic`: the command's main prints its help
        print_help(last);
        return Front::Exit(0);
    }
    let mut out = Vec::new();
    canonical(&events, &mut out);
    Front::Run(out)
}

static REMAINDER: std::sync::OnceLock<Vec<String>> = std::sync::OnceLock::new();

/// Values of an `nargs=REMAINDER` positional (`ros2 run`'s ARGV), verbatim.
pub fn remainder() -> Option<&'static [String]> {
    REMAINDER.get().map(Vec::as_slice)
}

/// `ros2 bag record` parses `-s/--storage` from the whole command line with a
/// parser of its own (`ros2bag.api._parse_cli_storage_plugin`, prog `ros2`)
/// while adding its arguments; the chosen plugin decides some options
/// (`--storage-preset-profile` choices). Returns the parser variant to use.
fn storage_variant(args: &[String], selected: &[&str]) -> Result<Option<(usize, usize)>, Front> {
    if selected.last() != Some(&"bag record") {
        return Ok(None);
    }
    let (Some(aux), Some(record)) = (find("@bag storage"), find("bag record")) else { return Ok(None) };
    let ctx = Ctx { limit: usize::MAX, help_exits: false, swap: None };
    let events = match parse::parse_known(aux, args, &ctx) {
        Ok((ev, _)) => ev,
        Err(s) => return Err(stop(s, args)),
    };
    let chosen = events.iter().rev().find_map(|e| match e {
        Ev::Opt { values, .. } => values.first().cloned(),
        _ => None,
    });
    Ok(chosen.and_then(|id| find(&format!("bag record@{id}"))).map(|v| (record, v)))
}

/// First `--long` spelling of an option (argparse's canonical name for clap).
pub fn canonical_name(a: &A) -> &'static str {
    a.opts.iter().find(|o| o.starts_with("--")).copied().unwrap_or(a.opts[0])
}

/// Command-level options that a verb reads from the shared namespace
/// (`ros2 topic --include-hidden-topics type /t`): handed to that verb. Other
/// command-level options do nothing once a verb is selected (`ros2 doctor -r
/// hello`, or a verb defining the same dest, whose default then wins).
const HOIST: &[(&str, &str)] = &[
    ("topic type", "include_hidden_topics"),
    ("topic info", "include_hidden_topics"),
    ("topic hz", "include_hidden_topics"),
    ("topic bw", "include_hidden_topics"),
    ("service type", "include_hidden_services"),
    ("service info", "include_hidden_services"),
];

fn canonical(events: &[Ev], out: &mut Vec<String>) {
    canonical_at(events, out, Vec::new());
}

fn canonical_at(events: &[Ev], out: &mut Vec<String>, inherited: Vec<String>) {
    let mut pos: Vec<String> = Vec::new();
    let mut rest: Vec<String> = Vec::new();
    let mut own: Vec<(usize, &'static A, Vec<String>)> = Vec::new();
    let mut sub = None;
    for ev in events {
        match ev {
            Ev::Opt { parser, action, values } => {
                let a = &PARSERS[*parser].actions[*action];
                let name = canonical_name(a);
                let toks = match (a.nargs, values.len()) {
                    (Nargs::Exactly(0), _) | (Nargs::Optional, 0) => vec![name.to_string()],
                    (Nargs::None | Nargs::Optional | Nargs::Exactly(1), 1) => vec![format!("{name}={}", values[0])],
                    _ => std::iter::once(name.to_string()).chain(values.iter().cloned()).collect(),
                };
                own.push((*parser, a, toks));
            }
            Ev::Pos { values, remainder: false } => pos.extend(values.iter().cloned()),
            Ev::Pos { values, remainder: true } => rest.extend(values.iter().cloned()),
            Ev::Sub { name, child, events } => sub = Some((name, *child, events)),
        }
    }
    match sub {
        Some((name, child, events)) => {
            let mut hoisted = Vec::new();
            for (pi, a, toks) in own {
                if pi == 0 {
                    out.extend(toks);
                } else if HOIST.contains(&(PARSERS[child].path, a.dest)) {
                    hoisted.extend(toks);
                }
            }
            out.extend(inherited);
            out.push(name.clone());
            canonical_at(events, out, hoisted);
        }
        None => {
            out.extend(own.into_iter().flat_map(|(_, _, t)| t));
            out.extend(inherited);
            if !rest.is_empty() {
                // `ros2 run pkg exe ARGV...`: clap cannot keep a literal `--` inside
                // ARGV, so the verbatim values are handed over through `remainder()`
                let _ = REMAINDER.set(rest);
            }
            if !pos.is_empty() {
                out.push("--".into());
                out.extend(pos);
            }
        }
    }
}

#[cfg(test)]
mod tests;
