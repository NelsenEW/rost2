//! A small Python value model (what launch's parameter and type utilities
//! traffic in) with PyYAML-compatible `yaml.safe_load` / `yaml.dump`.

use rost2_core::format::py::{float_repr, yaml_float};
use yaml_rust2::Yaml;

#[derive(Clone, Debug, PartialEq)]
pub enum Val {
    None,
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(String),
    Bytes(Vec<u8>),
    List(Vec<Val>),
    Tuple(Vec<Val>),
    Dict(Vec<(Val, Val)>),
}

impl Val {
    pub fn type_name(&self) -> &'static str {
        match self {
            Val::None => "NoneType",
            Val::Bool(_) => "bool",
            Val::Int(_) => "int",
            Val::Float(_) => "float",
            Val::Str(_) => "str",
            Val::Bytes(_) => "bytes",
            Val::List(_) => "list",
            Val::Tuple(_) => "tuple",
            Val::Dict(_) => "dict",
        }
    }

    /// Python `str(value)`.
    pub fn py_str(&self) -> String {
        match self {
            Val::Str(s) => s.clone(),
            other => other.py_repr(),
        }
    }

    /// Python `repr(value)`.
    pub fn py_repr(&self) -> String {
        match self {
            Val::None => "None".into(),
            Val::Bool(b) => if *b { "True" } else { "False" }.into(),
            Val::Int(i) => i.to_string(),
            Val::Float(f) => float_repr(*f),
            Val::Str(s) => rost2_core::format::py::str_repr(s),
            Val::Bytes(b) => rost2_core::format::py::bytes_repr(b),
            Val::List(v) => format!("[{}]", v.iter().map(Val::py_repr).collect::<Vec<_>>().join(", ")),
            Val::Tuple(v) if v.len() == 1 => format!("({},)", v[0].py_repr()),
            Val::Tuple(v) => format!("({})", v.iter().map(Val::py_repr).collect::<Vec<_>>().join(", ")),
            Val::Dict(d) => format!(
                "{{{}}}",
                d.iter().map(|(k, v)| format!("{}: {}", k.py_repr(), v.py_repr())).collect::<Vec<_>>().join(", ")
            ),
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Val::Str(s) => Some(s),
            _ => None,
        }
    }

    pub fn is_scalar(&self) -> bool {
        matches!(self, Val::Bool(_) | Val::Int(_) | Val::Float(_) | Val::Str(_))
    }

    pub fn truthy(&self) -> bool {
        match self {
            Val::None => false,
            Val::Bool(b) => *b,
            Val::Int(i) => *i != 0,
            Val::Float(f) => *f != 0.0,
            Val::Str(s) => !s.is_empty(),
            Val::Bytes(b) => !b.is_empty(),
            Val::List(v) | Val::Tuple(v) => !v.is_empty(),
            Val::Dict(d) => !d.is_empty(),
        }
    }
}

// --- yaml.safe_load -----------------------------------------------------------

pub fn from_yaml(y: &Yaml) -> Val {
    match y {
        Yaml::Null | Yaml::BadValue => Val::None,
        Yaml::Boolean(b) => Val::Bool(*b),
        Yaml::Integer(i) => Val::Int(*i),
        Yaml::Real(r) => Val::Float(match r.as_str() {
            ".nan" => f64::NAN,
            ".inf" => f64::INFINITY,
            "-.inf" => f64::NEG_INFINITY,
            s => s.parse().unwrap_or(f64::NAN),
        }),
        Yaml::String(s) => Val::Str(s.clone()),
        Yaml::Array(a) => Val::List(a.iter().map(from_yaml).collect()),
        Yaml::Hash(h) => Val::Dict(h.iter().map(|(k, v)| (from_yaml(k), from_yaml(v))).collect()),
        Yaml::Alias(_) => Val::None,
    }
}

/// `yaml.safe_load(text)`.
pub fn yaml_load(text: &str) -> Result<Val, String> {
    match rost2_core::yaml11::load(text) {
        Ok(docs) => match docs.len() {
            0 => Ok(Val::None),
            1 => Ok(from_yaml(&docs[0])),
            _ => Err("expected a single document in the stream\n  but found another document".into()),
        },
        Err(e) => Err(e.to_string()),
    }
}

// --- yaml.dump (PyYAML Dumper defaults) ---------------------------------------

#[derive(Clone, Copy)]
pub struct DumpOpts {
    pub default_flow_style: bool,
    pub allow_unicode: bool,
    pub width: usize,
    pub sort_keys: bool,
    /// every string in double quotes
    pub quote_strings: bool,
}

impl Default for DumpOpts {
    fn default() -> Self {
        DumpOpts { default_flow_style: false, allow_unicode: false, width: 80, sort_keys: true, quote_strings: false }
    }
}

/// launch_ros registers a quoting `str` representer on PyYAML's default
/// `Dumper` when it writes the first parameter file; every later `yaml.dump()`
/// in the process quotes its strings too.
static QUOTE_STRINGS: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

pub fn register_quoted_strings() {
    QUOTE_STRINGS.store(true, std::sync::atomic::Ordering::Relaxed);
}

pub fn quoted_strings_registered() -> bool {
    QUOTE_STRINGS.load(std::sync::atomic::Ordering::Relaxed)
}

/// `yaml.dump(value)` with PyYAML's default `Dumper` (python/tuple tags,
/// sorted keys, width 80, ASCII-only).
pub fn yaml_dump(v: &Val) -> String {
    yaml_dump_opts(v, DumpOpts { quote_strings: quoted_strings_registered(), ..Default::default() })
}

pub fn yaml_dump_opts(v: &Val, opts: DumpOpts) -> String {
    let mut e = Emitter {
        out: String::new(),
        column: 0,
        whitespace: true,
        indention: true,
        open_ended: false,
        indent: None,
        indents: vec![],
        flow_level: 0,
        opts,
    };
    e.document(v);
    e.out
}

fn is_break(c: char) -> bool {
    matches!(c, '\n' | '\u{85}' | '\u{2028}' | '\u{2029}')
}

fn is_ws_or_end(c: Option<char>) -> bool {
    match c {
        None => true,
        Some(c) => matches!(c, '\0' | ' ' | '\t' | '\r' | '\n' | '\u{85}' | '\u{2028}' | '\u{2029}'),
    }
}

struct Analysis {
    empty: bool,
    multiline: bool,
    allow_flow_plain: bool,
    allow_block_plain: bool,
    allow_single_quoted: bool,
}

/// `yaml.emitter.Emitter.analyze_scalar`.
fn analyze(s: &str, allow_unicode: bool) -> Analysis {
    if s.is_empty() {
        return Analysis { empty: true, multiline: false, allow_flow_plain: false, allow_block_plain: true, allow_single_quoted: true };
    }
    let chars: Vec<char> = s.chars().collect();
    let n = chars.len();
    let (mut block_ind, mut flow_ind, mut line_breaks, mut special) = (false, false, false, false);
    let (mut leading_space, mut leading_break, mut trailing_space, mut trailing_break) = (false, false, false, false);
    let (mut break_space, mut space_break) = (false, false);
    if s.starts_with("---") || s.starts_with("...") {
        block_ind = true;
        flow_ind = true;
    }
    let mut preceded_ws = true;
    let mut followed_ws = n == 1 || is_ws_or_end(chars.get(1).copied());
    let (mut prev_space, mut prev_break) = (false, false);
    for (i, &ch) in chars.iter().enumerate() {
        if i == 0 {
            if "#,[]{}&*!|>'\"%@`".contains(ch) {
                flow_ind = true;
                block_ind = true;
            }
            if ch == '?' || ch == ':' {
                flow_ind = true;
                if followed_ws {
                    block_ind = true;
                }
            }
            if ch == '-' && followed_ws {
                flow_ind = true;
                block_ind = true;
            }
        } else {
            if ",?[]{}".contains(ch) {
                flow_ind = true;
            }
            if ch == ':' {
                flow_ind = true;
                if followed_ws {
                    block_ind = true;
                }
            }
            if ch == '#' && preceded_ws {
                flow_ind = true;
                block_ind = true;
            }
        }
        if is_break(ch) {
            line_breaks = true;
        }
        if !(ch == '\n' || ('\x20'..='\x7e').contains(&ch)) {
            let cp = ch as u32;
            let unicode = (ch == '\u{85}' || (0xa0..=0xd7ff).contains(&cp) || (0xe000..=0xfffd).contains(&cp) || (0x10000..0x10ffff).contains(&cp))
                && ch != '\u{feff}';
            if !unicode || !allow_unicode {
                special = true;
            }
        }
        if ch == ' ' {
            if i == 0 {
                leading_space = true;
            }
            if i == n - 1 {
                trailing_space = true;
            }
            if prev_break {
                break_space = true;
            }
            prev_space = true;
            prev_break = false;
        } else if is_break(ch) {
            if i == 0 {
                leading_break = true;
            }
            if i == n - 1 {
                trailing_break = true;
            }
            if prev_space {
                space_break = true;
            }
            prev_space = false;
            prev_break = true;
        } else {
            prev_space = false;
            prev_break = false;
        }
        preceded_ws = is_ws_or_end(Some(ch));
        followed_ws = i + 2 >= n || is_ws_or_end(chars.get(i + 2).copied());
    }
    let mut a = Analysis { empty: false, multiline: line_breaks, allow_flow_plain: true, allow_block_plain: true, allow_single_quoted: true };
    if leading_space || leading_break || trailing_space || trailing_break {
        a.allow_flow_plain = false;
        a.allow_block_plain = false;
    }
    if trailing_space {
        // PyYAML: allow_block = False (only matters for literal/folded styles)
    }
    if break_space {
        a.allow_flow_plain = false;
        a.allow_block_plain = false;
        a.allow_single_quoted = false;
    }
    if space_break || special {
        a.allow_flow_plain = false;
        a.allow_block_plain = false;
        a.allow_single_quoted = false;
    }
    if line_breaks {
        a.allow_flow_plain = false;
        a.allow_block_plain = false;
    }
    if flow_ind {
        a.allow_flow_plain = false;
    }
    if block_ind {
        a.allow_block_plain = false;
    }
    a
}

/// Would this text, written plain, load back as the same string?
pub fn plain_is_str(s: &str) -> bool {
    match rost2_core::yaml11::resolve_plain(s) {
        Yaml::String(_) => !is_timestamp(s) && s != "<<" && s != "=",
        _ => false,
    }
}

fn is_timestamp(s: &str) -> bool {
    let b = s.as_bytes();
    let d = |i: usize| b.get(i).is_some_and(|c| c.is_ascii_digit());
    if b.len() == 10 && (0..4).all(d) && b[4] == b'-' && d(5) && d(6) && b[7] == b'-' && d(8) && d(9) {
        return true;
    }
    if b.len() > 10 && (0..4).all(d) && b.get(4) == Some(&b'-') {
        let rest = &s[5..];
        if let Some(t) = rest.find(['T', 't', ' ', '\t']) {
            let date = &rest[..t];
            let mut dp = date.split('-');
            let ok_date = matches!((dp.next(), dp.next(), dp.next()), (Some(m), Some(dd), None)
                if (1..=2).contains(&m.len()) && m.bytes().all(|c| c.is_ascii_digit())
                && (1..=2).contains(&dd.len()) && dd.bytes().all(|c| c.is_ascii_digit()));
            let time = rest[t..].trim_start_matches(['T', 't', ' ', '\t']);
            let tb = time.as_bytes();
            let td = |i: usize| tb.get(i).is_some_and(|c| c.is_ascii_digit());
            let h = if td(1) { 2 } else { 1 };
            let ok_time =
                td(0) && tb.get(h) == Some(&b':') && td(h + 1) && td(h + 2) && tb.get(h + 3) == Some(&b':') && td(h + 4) && td(h + 5);
            return ok_date && ok_time;
        }
    }
    false
}

struct Emitter {
    out: String,
    column: usize,
    whitespace: bool,
    indention: bool,
    open_ended: bool,
    indent: Option<usize>,
    indents: Vec<Option<usize>>,
    flow_level: usize,
    opts: DumpOpts,
}

#[derive(PartialEq, Clone, Copy)]
enum Style {
    Plain,
    Single,
    Double,
}

const BEST_INDENT: usize = 2;

impl Emitter {
    fn write_raw(&mut self, s: &str) {
        self.column += s.chars().count();
        self.out.push_str(s);
    }

    fn write_indicator(&mut self, ind: &str, need_ws: bool, whitespace: bool, indention: bool) {
        let data = if self.whitespace || !need_ws { ind.to_string() } else { format!(" {ind}") };
        self.whitespace = whitespace;
        self.indention = self.indention && indention;
        self.open_ended = false;
        self.write_raw(&data);
    }

    fn write_line_break(&mut self, br: Option<char>) {
        self.whitespace = true;
        self.indention = true;
        self.column = 0;
        self.out.push(br.unwrap_or('\n'));
    }

    fn write_indent(&mut self) {
        let indent = self.indent.unwrap_or(0);
        if !self.indention || self.column > indent || (self.column == indent && !self.whitespace) {
            self.write_line_break(None);
        }
        if self.column < indent {
            self.whitespace = true;
            let pad = " ".repeat(indent - self.column);
            self.write_raw(&pad);
        }
    }

    fn increase_indent(&mut self, flow: bool, indentless: bool) {
        self.indents.push(self.indent);
        match self.indent {
            None => self.indent = Some(if flow { BEST_INDENT } else { 0 }),
            Some(i) if !indentless => self.indent = Some(i + BEST_INDENT),
            _ => {}
        }
    }

    fn pop_indent(&mut self) {
        self.indent = self.indents.pop().flatten();
    }

    fn document(&mut self, v: &Val) {
        // implicit document start, root node
        self.node(v, true, false, false, false);
        self.write_line_break(None);
        if self.open_ended {
            self.write_indicator("...", true, false, false);
            self.write_indent();
        }
    }

    fn sorted_items<'a>(&self, d: &'a [(Val, Val)]) -> Vec<&'a (Val, Val)> {
        let mut items: Vec<&(Val, Val)> = d.iter().collect();
        if self.opts.sort_keys {
            items.sort_by(|a, b| py_cmp(&a.0, &b.0));
        }
        items
    }

    /// `expect_node`.
    fn node(&mut self, v: &Val, root: bool, sequence: bool, mapping: bool, simple_key: bool) {
        match v {
            Val::List(items) | Val::Tuple(items) => {
                if let Val::Tuple(_) = v {
                    self.write_indicator("!!python/tuple", true, false, false);
                }
                let flow = self.flow_level > 0 || self.opts.default_flow_style || items.is_empty();
                if flow {
                    self.flow_sequence(items);
                } else {
                    self.block_sequence(items, mapping);
                }
            }
            Val::Dict(d) => {
                let flow = self.flow_level > 0 || self.opts.default_flow_style || d.is_empty();
                if flow {
                    self.flow_mapping(d);
                } else {
                    self.block_mapping(d);
                }
            }
            leaf => {
                let _ = (root, sequence);
                self.increase_indent(true, false);
                self.scalar(leaf, simple_key, root);
                self.pop_indent();
            }
        }
    }

    fn block_sequence(&mut self, items: &[Val], mapping: bool) {
        let indentless = mapping && !self.indention;
        self.increase_indent(false, indentless);
        for it in items {
            self.write_indent();
            self.write_indicator("-", true, false, true);
            self.node(it, false, true, false, false);
        }
        self.pop_indent();
    }

    fn block_mapping(&mut self, d: &[(Val, Val)]) {
        self.increase_indent(false, false);
        for (k, v) in self.sorted_items(d) {
            self.write_indent();
            // simple keys only (keys are short scalars in practice)
            self.node(k, false, false, true, true);
            self.write_indicator(":", false, false, false);
            self.node(v, false, false, true, false);
        }
        self.pop_indent();
    }

    fn flow_sequence(&mut self, items: &[Val]) {
        self.write_indicator("[", true, true, false);
        self.flow_level += 1;
        self.increase_indent(true, false);
        for (i, it) in items.iter().enumerate() {
            if i > 0 {
                self.write_indicator(",", false, false, false);
            }
            if self.column > self.opts.width {
                self.write_indent();
            }
            self.node(it, false, true, false, false);
        }
        self.pop_indent();
        self.flow_level -= 1;
        self.write_indicator("]", false, false, false);
    }

    fn flow_mapping(&mut self, d: &[(Val, Val)]) {
        self.write_indicator("{", true, true, false);
        self.flow_level += 1;
        self.increase_indent(true, false);
        for (i, (k, v)) in self.sorted_items(d).into_iter().enumerate() {
            if i > 0 {
                self.write_indicator(",", false, false, false);
            }
            if self.column > self.opts.width {
                self.write_indent();
            }
            self.node(k, false, false, true, true);
            self.write_indicator(":", false, false, false);
            self.node(v, false, false, true, false);
        }
        self.pop_indent();
        self.flow_level -= 1;
        self.write_indicator("}", false, false, false);
    }

    fn scalar(&mut self, v: &Val, simple_key: bool, root: bool) {
        let (text, is_str) = match v {
            Val::None => ("null".to_string(), false),
            Val::Bool(b) => (if *b { "true" } else { "false" }.to_string(), false),
            Val::Int(i) => (i.to_string(), false),
            Val::Float(f) => (yaml_float(*f), false),
            Val::Str(s) => (s.clone(), true),
            Val::Bytes(b) => {
                self.write_indicator("!!binary", true, false, false);
                (base64(b), false)
            }
            _ => unreachable!(),
        };
        let style = if !is_str {
            Style::Plain
        } else if self.opts.quote_strings {
            Style::Double
        } else {
            let a = analyze(&text, self.opts.allow_unicode);
            if plain_is_str(&text)
                && !(simple_key && (a.empty || a.multiline))
                && ((self.flow_level > 0 && a.allow_flow_plain) || (self.flow_level == 0 && a.allow_block_plain))
            {
                Style::Plain
            } else if a.allow_single_quoted && !(simple_key && a.multiline) {
                Style::Single
            } else {
                Style::Double
            }
        };
        let split = !simple_key;
        match style {
            Style::Plain => self.write_plain(&text, split, root),
            Style::Single => self.write_single(&text, split),
            Style::Double => self.write_double(&text, split),
        }
    }

    fn write_plain(&mut self, text: &str, split: bool, root: bool) {
        if root {
            self.open_ended = true;
        }
        if text.is_empty() {
            return;
        }
        if !self.whitespace {
            self.write_raw(" ");
        }
        self.whitespace = false;
        self.indention = false;
        let chars: Vec<char> = text.chars().collect();
        let (mut spaces, mut breaks) = (false, false);
        let (mut start, mut end) = (0usize, 0usize);
        while end <= chars.len() {
            let ch = chars.get(end).copied();
            if spaces {
                if ch != Some(' ') {
                    if start + 1 == end && self.column > self.opts.width && split {
                        self.write_indent();
                        self.whitespace = false;
                        self.indention = false;
                    } else {
                        let data: String = chars[start..end].iter().collect();
                        self.write_raw(&data);
                    }
                    start = end;
                }
            } else if breaks {
                if ch.is_none_or(|c| !is_break(c)) {
                    if chars[start] == '\n' {
                        self.write_line_break(None);
                    }
                    for &br in &chars[start..end] {
                        if br == '\n' {
                            self.write_line_break(None);
                        } else {
                            self.write_line_break(Some(br));
                        }
                    }
                    self.write_indent();
                    self.whitespace = false;
                    self.indention = false;
                    start = end;
                }
            } else if ch.is_none_or(|c| c == ' ' || is_break(c)) {
                let data: String = chars[start..end].iter().collect();
                self.write_raw(&data);
                start = end;
            }
            if let Some(c) = ch {
                spaces = c == ' ';
                breaks = is_break(c);
            }
            end += 1;
        }
    }

    fn write_single(&mut self, text: &str, split: bool) {
        self.write_indicator("'", true, false, false);
        let chars: Vec<char> = text.chars().collect();
        let (mut spaces, mut breaks) = (false, false);
        let (mut start, mut end) = (0usize, 0usize);
        while end <= chars.len() {
            let ch = chars.get(end).copied();
            if spaces {
                if ch != Some(' ') {
                    if start + 1 == end && self.column > self.opts.width && split && start != 0 && end != chars.len() {
                        self.write_indent();
                    } else {
                        let data: String = chars[start..end].iter().collect();
                        self.write_raw(&data);
                    }
                    start = end;
                }
            } else if breaks {
                if ch.is_none_or(|c| !is_break(c)) {
                    if chars[start] == '\n' {
                        self.write_line_break(None);
                    }
                    for &br in &chars[start..end] {
                        if br == '\n' {
                            self.write_line_break(None);
                        } else {
                            self.write_line_break(Some(br));
                        }
                    }
                    self.write_indent();
                    start = end;
                }
            } else if ch.is_none_or(|c| c == ' ' || is_break(c) || c == '\'') && start < end {
                let data: String = chars[start..end].iter().collect();
                self.write_raw(&data);
                start = end;
            }
            if ch == Some('\'') {
                self.write_raw("''");
                start = end + 1;
            }
            if let Some(c) = ch {
                spaces = c == ' ';
                breaks = is_break(c);
            }
            end += 1;
        }
        self.write_indicator("'", false, false, false);
    }

    fn write_double(&mut self, text: &str, split: bool) {
        self.write_indicator("\"", true, false, false);
        let chars: Vec<char> = text.chars().collect();
        let (mut start, mut end) = (0usize, 0usize);
        let allow_unicode = self.opts.allow_unicode;
        while end <= chars.len() {
            let ch = chars.get(end).copied();
            let needs_escape = match ch {
                None => true,
                Some(c) => {
                    let cp = c as u32;
                    matches!(c, '"' | '\\' | '\u{85}' | '\u{2028}' | '\u{2029}' | '\u{feff}')
                        || !(('\x20'..='\x7e').contains(&c)
                            || (allow_unicode && ((0xa0..=0xd7ff).contains(&cp) || (0xe000..=0xfffd).contains(&cp))))
                }
            };
            if needs_escape {
                if start < end {
                    let data: String = chars[start..end].iter().collect();
                    self.write_raw(&data);
                    start = end;
                }
                if let Some(c) = ch {
                    let data = match c {
                        '\0' => "\\0".to_string(),
                        '\x07' => "\\a".into(),
                        '\x08' => "\\b".into(),
                        '\t' => "\\t".into(),
                        '\n' => "\\n".into(),
                        '\x0b' => "\\v".into(),
                        '\x0c' => "\\f".into(),
                        '\r' => "\\r".into(),
                        '\x1b' => "\\e".into(),
                        '"' => "\\\"".into(),
                        '\\' => "\\\\".into(),
                        '\u{85}' => "\\N".into(),
                        '\u{a0}' => "\\_".into(),
                        '\u{2028}' => "\\L".into(),
                        '\u{2029}' => "\\P".into(),
                        c if (c as u32) <= 0xff => format!("\\x{:02X}", c as u32),
                        c if (c as u32) <= 0xffff => format!("\\u{:04X}", c as u32),
                        c => format!("\\U{:08X}", c as u32),
                    };
                    self.write_raw(&data);
                    start = end + 1;
                }
            }
            if end > 0
                && end + 1 < chars.len()
                && (ch == Some(' ') || start >= end)
                && self.column + (end.saturating_sub(start)) > self.opts.width
                && split
            {
                let mut data: String = if start < end { chars[start..end].iter().collect() } else { String::new() };
                data.push('\\');
                if start < end {
                    start = end;
                }
                self.write_raw(&data);
                self.write_indent();
                self.whitespace = false;
                self.indention = false;
                if chars.get(start) == Some(&' ') {
                    self.write_raw("\\");
                }
            }
            end += 1;
        }
        self.write_indicator("\"", false, false, false);
    }
}

fn base64(b: &[u8]) -> String {
    const T: &[u8] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::new();
    for c in b.chunks(3) {
        let n = (c[0] as u32) << 16 | (*c.get(1).unwrap_or(&0) as u32) << 8 | *c.get(2).unwrap_or(&0) as u32;
        out.push(T[(n >> 18) as usize & 63] as char);
        out.push(T[(n >> 12) as usize & 63] as char);
        out.push(if c.len() > 1 { T[(n >> 6) as usize & 63] as char } else { '=' });
        out.push(if c.len() > 2 { T[n as usize & 63] as char } else { '=' });
    }
    out
}

/// Python ordering for sortable dict keys.
fn py_cmp(a: &Val, b: &Val) -> std::cmp::Ordering {
    use std::cmp::Ordering;
    match (a, b) {
        (Val::Str(x), Val::Str(y)) => x.cmp(y),
        (Val::Int(x), Val::Int(y)) => x.cmp(y),
        (Val::Float(x), Val::Float(y)) => x.partial_cmp(y).unwrap_or(Ordering::Equal),
        (Val::Int(x), Val::Float(y)) => (*x as f64).partial_cmp(y).unwrap_or(Ordering::Equal),
        (Val::Float(x), Val::Int(y)) => x.partial_cmp(&(*y as f64)).unwrap_or(Ordering::Equal),
        (Val::Bool(x), Val::Bool(y)) => x.cmp(y),
        _ => Ordering::Equal,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(x: &str) -> Val {
        Val::Str(x.into())
    }

    #[test]
    fn dump_scalars() {
        assert_eq!(yaml_dump(&s("hello")), "hello\n...\n");
        assert_eq!(yaml_dump(&s("1")), "'1'\n");
        assert_eq!(yaml_dump(&Val::Int(5)), "5\n...\n");
        assert_eq!(yaml_dump(&Val::Bool(true)), "true\n...\n");
        assert_eq!(yaml_dump(&s("")), "''\n");
        assert_eq!(yaml_dump(&Val::Float(1.0)), "1.0\n...\n");
    }

    #[test]
    fn dump_param_file() {
        let params = Val::Dict(vec![
            (s("b"), s("hello")),
            (s("a"), Val::Tuple(vec![Val::Int(1), Val::Int(2)])),
            (s("g.i"), s("yes")),
            (s("longstr"), s(&format!("{} {}", "x".repeat(100), "y".repeat(100)))),
            (s("uni"), s("héllo")),
            (s("empty"), Val::Tuple(vec![])),
        ]);
        let doc = Val::Dict(vec![(s("/ns/t"), Val::Dict(vec![(s("ros__parameters"), params)]))]);
        let out = yaml_dump(&doc);
        let expect = format!(
            "/ns/t:\n  ros__parameters:\n    a: !!python/tuple\n    - 1\n    - 2\n    b: hello\n    empty: !!python/tuple []\n    g.i: 'yes'\n    longstr: {}\n      {}\n    uni: \"h\\xE9llo\"\n",
            "x".repeat(100),
            "y".repeat(100)
        );
        assert_eq!(out, expect);
    }

    #[test]
    fn dump_multiline_double() {
        let v = Val::Dict(vec![(s("k"), s("<robot>\n  <link name=\"a\"/>\n</robot>"))]);
        assert_eq!(yaml_dump(&v), "k: \"<robot>\\n  <link name=\\\"a\\\"/>\\n</robot>\"\n");
    }

    #[test]
    fn load_basic() {
        assert_eq!(yaml_load("[1, 2]").unwrap(), Val::List(vec![Val::Int(1), Val::Int(2)]));
        assert_eq!(yaml_load("'1'").unwrap(), s("1"));
        assert_eq!(yaml_load("yes").unwrap(), Val::Bool(true));
    }
}
