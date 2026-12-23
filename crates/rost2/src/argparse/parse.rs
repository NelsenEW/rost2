//! Port of CPython 3.12 `ArgumentParser._parse_known_args` over the static spec.

use super::spec::PARSERS;
use super::types::*;
use std::collections::{BTreeMap, HashSet};

/// Why parsing stopped early.
pub enum Stop {
    /// `-h`: print the help of this parser and exit 0.
    Help(usize),
    /// `parser.error(msg)`: usage of this parser + "prog: error: msg", exit 2.
    Error(usize, String),
    /// A command or verb that is not built in: parser, word, `Error` message.
    Unknown(usize, String, String),
    /// Uncaught Python exception in a type function (traceback, exit 1).
    Crash(String),
}

/// One `take_action` call, kept to rebuild a canonical argv for clap.
pub enum Ev {
    Opt { parser: usize, action: usize, values: Vec<String> },
    /// `remainder`: an `nargs=REMAINDER` positional (taken verbatim, `--` included)
    Pos { values: Vec<String>, remainder: bool },
    Sub { name: String, child: usize, events: Vec<Ev> },
}

pub struct Ctx {
    /// Parsers deeper than this are still "bare" (ros2cli's on-demand loading
    /// before the selected extension's `add_arguments` ran): only `-h`.
    pub limit: usize,
    /// `-h` prints and exits (false during ros2cli's pre-parse).
    pub help_exits: bool,
    /// Use parser `.1` wherever sub-parser `.0` is selected (argv-dependent
    /// variants, e.g. `bag record` with `-s sqlite3`).
    pub swap: Option<(usize, usize)>,
}

pub fn depth(pi: usize) -> usize {
    let p = PARSERS[pi].path;
    if p.is_empty() { 0 } else { p.split(' ').count() }
}

/// Actions visible in parser `pi` under `ctx` (bare parsers only have `-h`).
fn visible(pi: usize, ctx: &Ctx) -> Vec<usize> {
    let p = &PARSERS[pi];
    if depth(pi) > ctx.limit {
        p.actions.iter().enumerate().filter(|(_, a)| a.kind == Kind::Help).map(|(i, _)| i).collect()
    } else {
        (0..p.actions.len()).collect()
    }
}

/// `_get_action_name`
pub fn action_name(a: &A) -> Option<String> {
    if !a.opts.is_empty() {
        Some(a.opts.join("/"))
    } else if let Metavar::Str(m) = a.metavar {
        Some(m.to_string())
    } else if let Metavar::Tuple(t) = a.metavar {
        Some(format!("({})", t.iter().map(|s| py_repr(s)).collect::<Vec<_>>().join(", ")))
    } else if !a.dest.is_empty() {
        Some(a.dest.to_string())
    } else {
        a.choices.as_ref().map(|c| format!("{{{}}}", c.str.join(",")))
    }
}

fn arg_error(a: &A, msg: &str) -> String {
    match action_name(a) {
        Some(n) => format!("argument {n}: {msg}"),
        None => msg.to_string(),
    }
}

type OptTuple = (Option<usize>, String, Option<String>, Option<String>);

struct Parser {
    pi: usize,
    p: &'static P,
    acts: Vec<usize>,
}

impl Parser {
    fn lookup(&self, s: &str) -> Option<usize> {
        self.acts.iter().copied().find(|&i| self.p.actions[i].opts.contains(&s))
    }

    fn all_option_strings(&self) -> Vec<(&'static str, usize)> {
        // dict insertion order of `_option_string_actions`
        let mut v = Vec::new();
        for &i in &self.acts {
            for o in self.p.actions[i].opts {
                v.push((*o, i));
            }
        }
        v
    }

    fn is_prefix_char(&self, c: char) -> bool {
        self.p.prefix_chars.contains(c)
    }

    /// `_parse_optional`
    fn parse_optional(&self, arg: &str) -> Result<Option<OptTuple>, Stop> {
        let Some(first) = arg.chars().next() else { return Ok(None) };
        if !self.is_prefix_char(first) {
            return Ok(None);
        }
        if let Some(a) = self.lookup(arg) {
            return Ok(Some((Some(a), arg.to_string(), None, None)));
        }
        if arg.chars().count() == 1 {
            return Ok(None);
        }
        if let Some((o, rest)) = arg.split_once('=')
            && let Some(a) = self.lookup(o)
        {
            return Ok(Some((Some(a), o.to_string(), Some("=".into()), Some(rest.to_string()))));
        }
        let tuples = self.get_option_tuples(arg)?;
        if tuples.len() > 1 {
            let opts = tuples.iter().map(|t| t.1.clone()).collect::<Vec<_>>().join(", ");
            return Err(Stop::Error(self.pi, format!("ambiguous option: {arg} could match {opts}")));
        } else if tuples.len() == 1 {
            return Ok(Some(tuples.into_iter().next().unwrap()));
        }
        if is_negative_number(arg) && !self.p.neg_num_opts {
            return Ok(None);
        }
        if arg.contains(' ') {
            return Ok(None);
        }
        Ok(Some((None, arg.to_string(), None, None)))
    }

    /// `_get_option_tuples`
    fn get_option_tuples(&self, option_string: &str) -> Result<Vec<OptTuple>, Stop> {
        let mut result = Vec::new();
        let ch: Vec<char> = option_string.chars().collect();
        if self.is_prefix_char(ch[0]) && self.is_prefix_char(ch[1]) {
            if self.p.allow_abbrev {
                let (prefix, sep, explicit) = match option_string.split_once('=') {
                    Some((a, b)) => (a, Some("=".to_string()), Some(b.to_string())),
                    None => (option_string, None, None),
                };
                for (o, a) in self.all_option_strings() {
                    if o.starts_with(prefix) {
                        result.push((Some(a), o.to_string(), sep.clone(), explicit.clone()));
                    }
                }
            }
        } else if self.is_prefix_char(ch[0]) && !self.is_prefix_char(ch[1]) {
            let short_prefix: String = ch[..2].iter().collect();
            let short_explicit: String = ch[2..].iter().collect();
            for (o, a) in self.all_option_strings() {
                if o == short_prefix {
                    result.push((Some(a), o.to_string(), Some(String::new()), Some(short_explicit.clone())));
                } else if o.starts_with(option_string) {
                    result.push((Some(a), o.to_string(), None, None));
                }
            }
        } else {
            return Err(Stop::Error(self.pi, format!("unexpected option string: {option_string}")));
        }
        Ok(result)
    }
}

fn is_negative_number(s: &str) -> bool {
    // ^-\d+$|^-\d*\.\d+$
    let Some(rest) = s.strip_prefix('-') else { return false };
    let dig = |t: &str| !t.is_empty() && t.chars().all(|c| c.is_ascii_digit());
    dig(rest) || rest.split_once('.').is_some_and(|(a, b)| (a.is_empty() || dig(a)) && dig(b))
}

/// One element of an nargs pattern: a character class with a quantifier.
#[derive(Clone, Copy)]
struct El {
    set: &'static str,
    q: Q,
}
#[derive(Clone, Copy, PartialEq)]
enum Q {
    One,
    Opt,
    Star,
}

/// `_get_nargs_pattern` as a sequence of elements (one regex group).
fn nargs_pattern(a: &A) -> Vec<El> {
    let dash = El { set: "-", q: Q::Star };
    let one = El { set: "A", q: Q::One };
    let mut v = match a.nargs {
        Nargs::None => vec![dash, one, dash],
        Nargs::Optional => vec![dash, El { set: "A", q: Q::Opt }, dash],
        Nargs::ZeroOrMore => vec![dash, El { set: "A-", q: Q::Star }],
        Nargs::OneOrMore => vec![dash, one, El { set: "A-", q: Q::Star }],
        Nargs::Remainder => vec![El { set: "-AO", q: Q::Star }],
        Nargs::Parser => vec![dash, one, El { set: "-AO", q: Q::Star }],
        Nargs::Suppress => vec![dash, dash],
        Nargs::Exactly(n) => {
            let mut v = vec![dash];
            for _ in 0..n {
                v.push(one);
                v.push(dash);
            }
            v
        }
    };
    if !a.opts.is_empty() {
        // options never take '--': drop '-*' and the '-' from classes
        v.retain(|e| e.set != "-");
        for e in v.iter_mut() {
            e.set = match e.set {
                "A-" => "A",
                "-AO" => "AO",
                s => s,
            };
        }
    }
    v
}

/// Anchored, greedy, backtracking match of consecutive groups (like `re.match`
/// on the concatenated `(...)` patterns). Returns each group's length.
fn match_groups(groups: &[Vec<El>], input: &[u8]) -> Option<Vec<usize>> {
    fn go(groups: &[Vec<El>], g: usize, e: usize, input: &[u8], pos: usize, starts: &mut Vec<usize>) -> Option<usize> {
        if g == groups.len() {
            return Some(pos);
        }
        if e == 0 {
            starts.push(pos);
        }
        let res = if e == groups[g].len() {
            go(groups, g + 1, 0, input, pos, starts)
        } else {
            let el = groups[g][e];
            let ok = |i: usize| i < input.len() && el.set.as_bytes().contains(&input[i]);
            let max = match el.q {
                Q::One | Q::Opt => usize::from(ok(pos)),
                Q::Star => {
                    let mut k = 0;
                    while ok(pos + k) {
                        k += 1;
                    }
                    k
                }
            };
            let min = if el.q == Q::One { 1 } else { 0 };
            let mut r = None;
            let mut k = max as isize;
            while k >= min as isize {
                if let Some(end) = go(groups, g, e + 1, input, pos + k as usize, starts) {
                    r = Some(end);
                    break;
                }
                k -= 1;
            }
            r
        };
        if res.is_none() && e == 0 {
            starts.pop();
        }
        res
    }
    let mut starts = Vec::new();
    let end = go(groups, 0, 0, input, 0, &mut starts)?;
    let mut lens = Vec::with_capacity(groups.len());
    for i in 0..groups.len() {
        let next = if i + 1 < groups.len() { starts[i + 1] } else { end };
        lens.push(next - starts[i]);
    }
    Some(lens)
}

/// `_match_argument`
fn match_argument(a: &A, pattern: &str) -> Result<usize, String> {
    match match_groups(&[nargs_pattern(a)], pattern.as_bytes()) {
        Some(l) => Ok(l[0]),
        None => Err(match a.nargs {
            Nargs::None => "expected one argument".into(),
            Nargs::Optional => "expected at most one argument".into(),
            Nargs::OneOrMore => "expected at least one argument".into(),
            Nargs::Exactly(1) => "expected 1 argument".into(),
            Nargs::Exactly(n) => format!("expected {n} arguments"),
            _ => "expected one argument".into(),
        }),
    }
}

/// `_match_arguments_partial`
fn match_arguments_partial(p: &P, positionals: &[usize], pattern: &str) -> Vec<usize> {
    for i in (1..=positionals.len()).rev() {
        let groups: Vec<Vec<El>> = positionals[..i].iter().map(|&a| nargs_pattern(&p.actions[a])).collect();
        if let Some(mut l) = match_groups(&groups, pattern.as_bytes()) {
            // Before an option, positionals that matched nothing stay
            // available for what follows it (`echo TOPIC --once TYPE`).
            if pattern.as_bytes().get(l.iter().sum::<usize>()) == Some(&b'O') {
                while l.last() == Some(&0) {
                    l.pop();
                }
            }
            return l;
        }
    }
    Vec::new()
}

/// The effective arity of an action, as argparse sees it (nargs=0 for flags).
fn effective_nargs(a: &A) -> Nargs {
    a.nargs
}

/// Converted value, for choices checks and identity-with-default checks.
#[derive(Clone, Debug, PartialEq)]
pub enum PyVal {
    Str(String),
    Int(i64),
    Float(f64),
}

/// Python `int(s)` for base 10.
pub fn py_int(s: &str) -> Option<i64> {
    let t = s.trim();
    let (neg, digits) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    if digits.is_empty() || digits.starts_with('_') || digits.ends_with('_') || digits.contains("__") {
        return None;
    }
    let clean: String = digits.chars().filter(|&c| c != '_').collect();
    if !clean.chars().all(|c| c.is_ascii_digit()) {
        return None;
    }
    let v: i64 = clean.parse().ok()?;
    Some(if neg { -v } else { v })
}

/// Python `float(s)`.
pub fn py_float(s: &str) -> Option<f64> {
    let t = s.trim();
    let lower = t.to_ascii_lowercase();
    let body = lower.trim_start_matches(['+', '-']);
    if matches!(body, "inf" | "infinity" | "nan") {
        let v: f64 = if body == "nan" { f64::NAN } else { f64::INFINITY };
        return Some(if lower.starts_with('-') { -v } else { v });
    }
    // underscores only between digits
    let cs: Vec<char> = t.chars().collect();
    for (i, &c) in cs.iter().enumerate() {
        if c == '_' {
            let ok = i > 0 && i + 1 < cs.len() && cs[i - 1].is_ascii_digit() && cs[i + 1].is_ascii_digit();
            if !ok {
                return None;
            }
        }
    }
    let clean: String = cs.iter().filter(|&&c| c != '_').collect();
    if clean.is_empty() || !clean.chars().all(|c| c.is_ascii_digit() || "+-.eE".contains(c)) {
        return None;
    }
    clean.parse().ok()
}

/// Python `repr(str)`.
pub fn py_repr(s: &str) -> String {
    let q = if s.contains('\'') && !s.contains('"') { '"' } else { '\'' };
    let mut out = String::new();
    out.push(q);
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c == q => {
                out.push('\\');
                out.push(c);
            }
            c if (c as u32) < 0x20 || c as u32 == 0x7f => out.push_str(&format!("\\x{:02x}", c as u32)),
            c if (0x80..0xa0).contains(&(c as u32)) => out.push_str(&format!("\\x{:02x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push(q);
    out
}

fn py_float_repr(f: f64) -> String {
    if f.is_nan() {
        return "nan".into();
    }
    if f.is_infinite() {
        return if f > 0.0 { "inf".into() } else { "-inf".into() };
    }
    let s = format!("{f:?}");
    s
}

fn val_repr(v: &PyVal) -> String {
    match v {
        PyVal::Str(s) => py_repr(s),
        PyVal::Int(i) => i.to_string(),
        PyVal::Float(f) => py_float_repr(*f),
    }
}

fn errno_text(e: &std::io::Error) -> String {
    let code = e.raw_os_error().unwrap_or(0);
    let txt = match code {
        2 => "No such file or directory",
        13 => "Permission denied",
        20 => "Not a directory",
        21 => "Is a directory",
        _ => "Input/output error",
    };
    format!("[Errno {code}] {txt}")
}

/// `_get_value`: run the action's `type` callable.
fn get_value(a: &A, s: &str) -> Result<PyVal, Stop2> {
    let Some(t) = &a.ty else { return Ok(PyVal::Str(s.to_string())) };
    let invalid = || Stop2::Arg(format!("invalid {} value: {}", t.name, py_repr(s)));
    let te = |m: String| Stop2::Arg(m);
    match t.qual {
        "builtins.str" | "pathlib.Path" => Ok(PyVal::Str(s.to_string())),
        "builtins.int" => py_int(s).map(PyVal::Int).ok_or_else(invalid),
        "builtins.float" => py_float(s).map(PyVal::Float).ok_or_else(invalid),
        q if q.starts_with("argparse.FileType") => {
            if s == "-" {
                return Ok(PyVal::Str(s.into()));
            }
            match std::fs::File::open(s).and_then(|f| {
                if f.metadata()?.is_dir() { Err(std::io::Error::from_raw_os_error(21)) } else { Ok(()) }
            }) {
                Ok(()) => Ok(PyVal::Str(s.into())),
                Err(e) => Err(te(format!("can't open {}: {}: {}", py_repr(s), errno_text(&e), py_repr(s)))),
            }
        }
        "ros2doctor.verb.hello.positive.<locals>._coerce[float]" => match py_float(s) {
            Some(v) if v > 0.0 => Ok(PyVal::Float(v)),
            _ => Err(te("value must be a positive {type_.__name__}".into())),
        },
        "ros2doctor.verb.hello.positive.<locals>._coerce[int]" => match py_int(s) {
            Some(v) if v > 0 => Ok(PyVal::Int(v)),
            _ => Err(te("value must be a positive {type_.__name__}".into())),
        },
        "ros2bag.api.check_path_exists" => {
            if std::path::Path::new(s).exists() {
                Ok(PyVal::Str(s.into()))
            } else {
                Err(te(format!("Bag path '{s}' does not exist!")))
            }
        }
        "ros2topic.api.positive_float" => match py_float(s) {
            None => Err(te("Expects a floating point number".into())),
            Some(v) if v <= 0.0 => Err(te("Value must be positive".into())),
            Some(v) => Ok(PyVal::Float(v)),
        },
        "ros2multicast.verb.positive_int" | "ros2topic.api.positive_int" => match py_int(s) {
            Some(v) if v > 0 => Ok(PyVal::Int(v)),
            _ => Err(te("value must be a positive integer".into())),
        },
        "ros2bag.api.check_not_negative_float" => match py_float(s) {
            None => Err(te(format!("{s} is not the valid type (float)"))),
            Some(v) if v < 0.0 => Err(te(format!("Value {s} is less than zero."))),
            Some(v) => Ok(PyVal::Float(v)),
        },
        "ros2bag.api.check_positive_float" => match py_float(s) {
            None => Err(te(format!("{s} is not the valid type (float)"))),
            Some(v) if v <= 0.0 => Err(te(format!("{s} is not in the valid range (> 0.0)"))),
            Some(v) => Ok(PyVal::Float(v)),
        },
        "ros2bag.api.check_not_negative_int" => match py_int(s) {
            None => Err(Stop2::Crash(
                "UnboundLocalError: cannot access local variable 'value' where it is not associated with a value".into(),
            )),
            Some(v) if v < 0 => Err(te(format!("Value {v} is less than zero."))),
            Some(v) => Ok(PyVal::Int(v)),
        },
        "ros2bag.verb.play.positive_float" => match py_float(s) {
            Some(v) if v > 0.0 => Ok(PyVal::Float(v)),
            _ => Err(invalid()),
        },
        "ros2cli.helpers.unsigned_int" => match py_int(s) {
            Some(v) if v >= 0 => Ok(PyVal::Int(v)),
            _ => Err(te("value must be non-negative integer".into())),
        },
        "ros2topic.verb.pub.nonnegative_int" => match py_int(s) {
            Some(v) if v >= 0 => Ok(PyVal::Int(v)),
            _ => Err(invalid()),
        },
        "ros2action.verb.send_goal.non_negative_int" => match py_int(s) {
            Some(v) if v >= 0 => Ok(PyVal::Int(v)),
            _ => Err(te("value must not be a negative integer".into())),
        },
        _ => Ok(PyVal::Str(s.to_string())),
    }
}

/// Spelling of a converted number that Rust's parsers accept (Python's int()
/// and float() also take `1_000`, ` 5 `, `Infinity`).
fn normalized(v: &PyVal, orig: &str) -> String {
    match v {
        PyVal::Int(i) if orig.parse::<i64>().ok() != Some(*i) => i.to_string(),
        PyVal::Float(f) if orig.parse::<f64>().is_err() => {
            if f.is_nan() {
                "NaN".into()
            } else {
                format!("{f:?}")
            }
        }
        _ => orig.to_string(),
    }
}

enum Stop2 {
    Arg(String),
    Crash(String),
}

/// `_check_value`
fn check_value(a: &A, v: &PyVal) -> Result<(), String> {
    if let Some(c) = &a.choices {
        let r = val_repr(v);
        if !c.repr.contains(&r.as_str()) {
            return Err(format!("invalid choice: {r} (choose from {})", if super::format::python_minor() >= 13 { c.str.join(", ") } else { c.repr.join(", ") }));
        }
    }
    Ok(())
}

/// Parse `args` with parser `pi` (`parse_known_args`). Returns events and extras.
pub fn parse_known(pi: usize, args: &[String], ctx: &Ctx) -> Result<(Vec<Ev>, Vec<String>), Stop> {
    let p = &PARSERS[pi];
    let me = Parser { pi, p, acts: visible(pi, ctx) };
    let fail = |a: &A, m: String| Stop::Error(pi, arg_error(a, &m));

    // mutex conflicts
    let mut conflicts: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    if depth(pi) <= ctx.limit {
        for g in p.mutex {
            for (i, &ma) in g.actions.iter().enumerate() {
                let e = conflicts.entry(ma).or_default();
                e.extend(&g.actions[..i]);
                e.extend(&g.actions[i + 1..]);
            }
        }
    }

    // option indices + pattern
    let mut opt_idx: BTreeMap<usize, OptTuple> = BTreeMap::new();
    let mut pattern = String::new();
    let mut it = args.iter().enumerate();
    while let Some((i, a)) = it.next() {
        if a == "--" {
            pattern.push('-');
            for _ in it.by_ref() {
                pattern.push('A');
            }
            break;
        }
        match me.parse_optional(a)? {
            None => pattern.push('A'),
            Some(t) => {
                opt_idx.insert(i, t);
                pattern.push('O');
            }
        }
    }

    let mut seen: HashSet<usize> = HashSet::new();
    let mut seen_non_default: HashSet<usize> = HashSet::new();
    let mut events: Vec<Ev> = Vec::new();
    let mut extras: Vec<String> = Vec::new();

    // take_action
    let take_action = |ai: usize,
                           mut strs: Vec<String>,
                           events: &mut Vec<Ev>,
                           extras: &mut Vec<String>,
                           seen: &mut HashSet<usize>,
                           seen_nd: &mut HashSet<usize>|
     -> Result<(), Stop> {
        let a = &p.actions[ai];
        seen.insert(ai);
        // _get_values
        if a.opts.is_empty()
            && !matches!(a.nargs, Nargs::Parser | Nargs::Remainder)
            && let Some(k) = strs.iter().position(|s| s == "--")
        {
            strs.remove(k);
        }
        let mut is_default = false;
        let conv = |s: &str| -> Result<PyVal, Stop> {
            get_value(a, s).map_err(|e| match e {
                Stop2::Arg(m) => fail(a, m),
                Stop2::Crash(m) => Stop::Crash(m),
            })
        };
        let check = |v: &PyVal| check_value(a, v).map_err(|m| fail(a, m));
        let nargs = effective_nargs(a);
        let takes_zero = nargs == Nargs::Exactly(0);
        if strs.is_empty() && nargs == Nargs::Optional {
            // value = const (optional) or default (positional); `is default`?
            is_default = a.const_is_default || a.opts.is_empty();
        } else if strs.is_empty() && nargs == Nargs::ZeroOrMore && a.opts.is_empty() {
            // value = action.default if not None (then `is default`), else a new []
            is_default = !a.default_none;
        } else if strs.len() == 1 && matches!(nargs, Nargs::None | Nargs::Optional) {
            let v = conv(&strs[0])?;
            check(&v)?;
            strs[0] = normalized(&v, &strs[0]);
            if let (PyVal::Int(i), Some(d)) = (&v, a.small_int_default)
                && *i == d
            {
                is_default = true;
            }
        } else if nargs == Nargs::Remainder {
            for s in &strs {
                conv(s)?;
            }
        } else if nargs == Nargs::Parser {
            let mut vals = Vec::new();
            for s in &strs {
                vals.push(conv(s)?);
            }
            if let Err(m) = check_value(a, &vals[0]) {
                return Err(match fail(a, m) {
                    Stop::Error(pi, m) if a.kind == Kind::SubParsers => Stop::Unknown(pi, strs[0].clone(), m),
                    s => s,
                });
            }
        } else if nargs == Nargs::Suppress {
        } else if !takes_zero {
            for s in strs.iter_mut() {
                let v = conv(s)?;
                check(&v)?;
                *s = normalized(&v, s);
            }
        }
        if !is_default {
            seen_nd.insert(ai);
            if let Some(cs) = conflicts.get(&ai) {
                for &c in cs {
                    if seen_nd.contains(&c) {
                        let name = action_name(&p.actions[c]).unwrap_or_default();
                        return Err(fail(a, format!("not allowed with argument {name}")));
                    }
                }
            }
        }
        // the action itself
        match a.kind {
            Kind::Help => {
                if ctx.help_exits {
                    return Err(Stop::Help(pi));
                }
            }
            Kind::SubParsers => {
                let name = strs[0].clone();
                let Some(&(_, child)) = a.sub.iter().find(|(n, _)| *n == name) else {
                    return Err(fail(a, format!("unknown parser {} (choices: {})", py_repr(&name), a.sub.iter().map(|s| s.0).collect::<Vec<_>>().join(", "))));
                };
                let child = match ctx.swap {
                    Some((from, to)) if from == child as usize => to,
                    _ => child as usize,
                };
                let (evs, ex) = parse_known(child, &strs[1..], ctx)?;
                events.push(Ev::Sub { name, child, events: evs });
                extras.extend(ex);
            }
            _ => {
                if a.custom == Some("ReadStdinPipe") && ctx.help_exits && !(strs.is_empty() && a.nargs == Nargs::Optional) {
                    let mut v = strs.first().cloned().unwrap_or_default();
                    // Only what comes from the pipe is checked here; an empty
                    // argument is the verb's business.
                    if v == "-" {
                        if unsafe { isatty(0) } == 1 {
                            return Err(Stop::Error(pi, "expected stdin pipe".into()));
                        }
                        let mut line = String::new();
                        let _ = std::io::stdin().read_line(&mut line);
                        v = line.trim().to_string();
                        if v.is_empty() {
                            return Err(Stop::Error(pi, "the passed value is empty".into()));
                        }
                    }
                    strs = vec![v];
                }
                if a.opts.is_empty() {
                    events.push(Ev::Pos { values: strs, remainder: a.nargs == Nargs::Remainder });
                } else {
                    events.push(Ev::Opt { parser: pi, action: ai, values: strs });
                }
            }
        }
        Ok(())
    };

    let mut positionals: Vec<usize> = me.acts.iter().copied().filter(|&i| p.actions[i].opts.is_empty()).collect();

    // consume_optional
    let consume_optional = |start: usize,
                            take: &mut dyn FnMut(usize, Vec<String>) -> Result<(), Stop>,
                            extras: &mut Vec<String>|
     -> Result<usize, Stop> {
        let (mut action, mut option_string, mut sep, mut explicit) = opt_idx[&start].clone();
        let mut tuples: Vec<(usize, Vec<String>)> = Vec::new();
        let stop;
        loop {
            let Some(ai) = action else {
                extras.push(args[start].clone());
                return Ok(start + 1);
            };
            let a = &p.actions[ai];
            if let Some(ex) = explicit.clone() {
                let arg_count = match_argument(a, "A").map_err(|m| fail(a, m))?;
                let osc: Vec<char> = option_string.chars().collect();
                if arg_count == 0 && !me.is_prefix_char(osc[1]) && !ex.is_empty() {
                    if sep.as_deref().is_some_and(|s| !s.is_empty()) || me.is_prefix_char(ex.chars().next().unwrap()) {
                        return Err(fail(a, format!("ignored explicit argument {}", py_repr(&ex))));
                    }
                    tuples.push((ai, vec![]));
                    let ch = osc[0];
                    let exc: Vec<char> = ex.chars().collect();
                    option_string = format!("{ch}{}", exc[0]);
                    if let Some(na) = me.lookup(&option_string) {
                        action = Some(na);
                        let rest: String = exc[1..].iter().collect();
                        if rest.is_empty() {
                            sep = None;
                            explicit = None;
                        } else if let Some(r) = rest.strip_prefix('=') {
                            sep = Some("=".into());
                            explicit = Some(r.to_string());
                        } else {
                            sep = Some(String::new());
                            explicit = Some(rest);
                        }
                    } else {
                        extras.push(format!("{ch}{ex}"));
                        stop = start + 1;
                        break;
                    }
                } else if arg_count == 1 {
                    stop = start + 1;
                    tuples.push((ai, vec![ex]));
                    break;
                } else {
                    return Err(fail(a, format!("ignored explicit argument {}", py_repr(&ex))));
                }
            } else {
                let s = start + 1;
                let sel = &pattern[s.min(pattern.len())..];
                let arg_count = match_argument(a, sel).map_err(|m| fail(a, m))?;
                stop = s + arg_count;
                tuples.push((ai, args[s..stop].to_vec()));
                break;
            }
        }
        for (ai, v) in tuples {
            take(ai, v)?;
        }
        Ok(stop)
    };

    let mut start_index = 0usize;
    let max_opt = opt_idx.keys().max().map(|&m| m as isize).unwrap_or(-1);
    let consume_positionals = |start: usize,
                                   positionals: &mut Vec<usize>,
                                   take: &mut dyn FnMut(usize, Vec<String>) -> Result<(), Stop>|
     -> Result<usize, Stop> {
        let sel = &pattern[start.min(pattern.len())..];
        let counts = match_arguments_partial(p, positionals, sel);
        let mut idx = start;
        for (k, &c) in counts.iter().enumerate() {
            let ai = positionals[k];
            let mut v = args[idx..idx + c].to_vec();
            // `ros2 topic -- list`: the first '--' before a verb is dropped.
            if p.actions[ai].nargs == Nargs::Parser && pattern.as_bytes()[idx] == b'-' {
                v.remove(0);
            }
            idx += c;
            take(ai, v)?;
        }
        positionals.drain(..counts.len());
        Ok(idx)
    };

    {
        let mut take = |ai: usize, v: Vec<String>| -> Result<(), Stop> {
            take_action(ai, v, &mut events, &mut extras, &mut seen, &mut seen_non_default)
        };
        let mut extras_local: Vec<String> = Vec::new();
        while (start_index as isize) <= max_opt {
            let next_opt = *opt_idx.keys().find(|&&k| k >= start_index).unwrap();
            if start_index != next_opt {
                let pend = consume_positionals(start_index, &mut positionals, &mut take)?;
                if pend > start_index {
                    start_index = pend;
                    continue;
                } else {
                    start_index = pend;
                }
            }
            if !opt_idx.contains_key(&start_index) {
                extras_local.extend(args[start_index..next_opt].iter().cloned());
                start_index = next_opt;
            }
            start_index = consume_optional(start_index, &mut take, &mut extras_local)?;
        }
        let stop_index = consume_positionals(start_index, &mut positionals, &mut take)?;
        extras_local.extend(args[stop_index..].iter().cloned());
        drop(take);
        // keep argparse's order: extras collected here come before subparser extras?
        // (argparse appends subparser extras via the namespace after these)
        let mut all = extras_local;
        all.append(&mut extras);
        extras = all;
    }

    // required actions
    let mut required = Vec::new();
    for &ai in &me.acts {
        let a = &p.actions[ai];
        if !seen.contains(&ai) && a.required {
            required.push(action_name(a).unwrap_or_default());
        }
    }
    if !required.is_empty() {
        return Err(Stop::Error(pi, format!("the following arguments are required: {}", required.join(", "))));
    }
    if depth(pi) <= ctx.limit {
        for g in p.mutex {
            if g.required && !g.actions.iter().any(|a| seen_non_default.contains(a)) {
                let names: Vec<String> = g
                    .actions
                    .iter()
                    .filter(|&&a| !p.actions[a].help_suppressed())
                    .map(|&a| action_name(&p.actions[a]).unwrap_or_default())
                    .collect();
                return Err(Stop::Error(pi, format!("one of the arguments {} is required", names.join(" "))));
            }
        }
    }
    Ok((events, extras))
}

unsafe extern "C" {
    fn isatty(fd: std::ffi::c_int) -> std::ffi::c_int;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nargs_matching_like_re() {
        let one = vec![El { set: "-", q: Q::Star }, El { set: "A", q: Q::One }, El { set: "-", q: Q::Star }];
        let opt = vec![El { set: "-", q: Q::Star }, El { set: "A", q: Q::Opt }, El { set: "-", q: Q::Star }];
        let star = vec![El { set: "-", q: Q::Star }, El { set: "A-", q: Q::Star }];
        assert_eq!(match_groups(&[one.clone(), one.clone()], b"AAO"), Some(vec![1, 1]));
        assert_eq!(match_groups(&[one.clone(), opt.clone()], b"A"), Some(vec![1, 0]));
        assert_eq!(match_groups(&[one.clone(), one.clone()], b"A"), None);
        assert_eq!(match_groups(&[star.clone(), one.clone()], b"AAA"), Some(vec![2, 1]));
        assert_eq!(match_groups(&[one.clone(), opt.clone()], b"-AA"), Some(vec![2, 1]));
    }

    #[test]
    fn py_number_parsing() {
        assert_eq!(py_int(" 1_000 "), Some(1000));
        assert_eq!(py_int("1__0"), None);
        assert_eq!(py_int("-3"), Some(-3));
        assert_eq!(py_float("1e3"), Some(1000.0));
        assert_eq!(py_float("x"), None);
        assert!(py_float("-inf").unwrap().is_infinite());
        assert_eq!(py_repr("it's"), "\"it's\"");
        assert_eq!(py_repr("a"), "'a'");
        assert!(is_negative_number("-1") && is_negative_number("-.5") && !is_negative_number("-x"));
    }
}
