//! A YAML emitter that reproduces PyYAML's `yaml.dump(..., allow_unicode=True,
//! width=sys.maxsize)` output byte for byte for the node shapes produced by
//! `rosidl_runtime_py.message_to_ordereddict`.

use super::py::yaml_float;
use std::fmt::Write;

/// Intermediate document tree (what Python's OrderedDict conversion yields).
#[derive(Debug, Clone, PartialEq)]
pub enum Node {
    Map(Vec<(String, Node)>),
    Seq(Vec<Node>),
    Str(String),
    Int(i128),
    Float(f64),
    Bool(bool),
}

/// Characters PyYAML treats as line breaks.
fn is_break(c: char) -> bool {
    matches!(c, '\n' | '\u{85}' | '\u{2028}' | '\u{2029}')
}

fn is_ws_or_end(c: Option<char>) -> bool {
    match c {
        None => true,
        Some(c) => matches!(c, '\0' | ' ' | '\t' | '\r' | '\n' | '\u{85}' | '\u{2028}' | '\u{2029}'),
    }
}

#[derive(Debug, Default)]
struct Analysis {
    empty: bool,
    multiline: bool,
    allow_flow_plain: bool,
    allow_block_plain: bool,
    allow_single_quoted: bool,
}

/// Port of `yaml.emitter.Emitter.analyze_scalar` with `allow_unicode=True`.
fn analyze(s: &str) -> Analysis {
    if s.is_empty() {
        return Analysis {
            empty: true,
            multiline: false,
            allow_flow_plain: false,
            allow_block_plain: true,
            allow_single_quoted: true,
        };
    }
    let chars: Vec<char> = s.chars().collect();
    let n = chars.len();
    let mut block_ind = false;
    let mut flow_ind = false;
    let mut line_breaks = false;
    let mut special = false;
    let mut leading_space = false;
    let mut leading_break = false;
    let mut trailing_space = false;
    let mut trailing_break = false;
    let mut break_space = false;
    let mut space_break = false;
    if s.starts_with("---") || s.starts_with("...") {
        block_ind = true;
        flow_ind = true;
    }
    let mut preceded_ws = true;
    let mut followed_ws = n == 1 || is_ws_or_end(chars.get(1).copied());
    let mut prev_space = false;
    let mut prev_break = false;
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
            let unicode_ok = (ch == '\u{85}' || (0xa0..=0xd7ff).contains(&cp) || (0xe000..=0xfffd).contains(&cp) || (0x10000..0x10ffff).contains(&cp)) && ch != '\u{feff}';
            if !unicode_ok {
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
    let mut a = Analysis {
        empty: false,
        multiline: line_breaks,
        allow_flow_plain: true,
        allow_block_plain: true,
        allow_single_quoted: true,
    };
    if leading_space || leading_break || trailing_space || trailing_break {
        a.allow_flow_plain = false;
        a.allow_block_plain = false;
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

// --- YAML 1.1 implicit resolvers (yaml.resolver.Resolver) -------------------

fn all_digits_us(s: &str, radix: u32) -> bool {
    !s.is_empty() && s.chars().all(|c| c == '_' || c.is_digit(radix))
}

fn strip_sign(s: &str) -> &str {
    s.strip_prefix(['-', '+']).unwrap_or(s)
}

fn is_sexagesimal_tail(s: &str) -> bool {
    // (?::[0-5]?[0-9])+
    if s.is_empty() {
        return false;
    }
    s.split(':').skip(1).all(|p| {
        let b = p.as_bytes();
        match b.len() {
            1 => b[0].is_ascii_digit(),
            2 => (b'0'..=b'5').contains(&b[0]) && b[1].is_ascii_digit(),
            _ => false,
        }
    }) && s.starts_with(':')
}

pub(crate) fn resolves_int(s: &str) -> bool {
    let b = strip_sign(s);
    if let Some(r) = b.strip_prefix("0b") {
        return all_digits_us(r, 2);
    }
    if let Some(r) = b.strip_prefix("0x") {
        return all_digits_us(r, 16);
    }
    if b == "0" {
        return true;
    }
    if b.len() > 1 && b.starts_with('0') {
        return all_digits_us(&b[1..], 8);
    }
    if b.starts_with(|c: char| ('1'..='9').contains(&c)) {
        if all_digits_us(b, 10) {
            return true;
        }
        // [1-9][0-9_]*(?::[0-5]?[0-9])+
        if let Some(i) = b.find(':') {
            return all_digits_us(&b[..i], 10) && is_sexagesimal_tail(&b[i..]);
        }
    }
    false
}

fn exp_ok(e: &str) -> bool {
    // [eE][-+][0-9]+
    let mut c = e.chars();
    matches!(c.next(), Some('e' | 'E')) && matches!(c.next(), Some('-' | '+')) && {
        let rest = c.as_str();
        !rest.is_empty() && rest.chars().all(|c| c.is_ascii_digit())
    }
}

pub(crate) fn resolves_float(s: &str) -> bool {
    if matches!(s, ".nan" | ".NaN" | ".NAN") {
        return true;
    }
    let b = strip_sign(s);
    if matches!(b, ".inf" | ".Inf" | ".INF") {
        return true;
    }
    // \.[0-9][0-9_]*(?:[eE][-+][0-9]+)?   (unsigned only)
    if let Some(r) = s.strip_prefix('.') {
        let end = r.find(['e', 'E']).unwrap_or(r.len());
        let (m, e) = r.split_at(end);
        return m.starts_with(|c: char| c.is_ascii_digit()) && all_digits_us(m, 10) && (e.is_empty() || exp_ok(e));
    }
    // [-+]?[0-9][0-9_]*\.[0-9_]*(?:[eE][-+][0-9]+)?
    if b.starts_with(|c: char| c.is_ascii_digit()) {
        if let Some(dot) = b.find('.') {
            let int = &b[..dot];
            let rest = &b[dot + 1..];
            if all_digits_us(int, 10) {
                let end = rest.find(['e', 'E']).unwrap_or(rest.len());
                let (frac, e) = rest.split_at(end);
                if (frac.is_empty() || frac.chars().all(|c| c == '_' || c.is_ascii_digit())) && (e.is_empty() || exp_ok(e)) {
                    return true;
                }
            }
            // [-+]?[0-9][0-9_]*(?::[0-5]?[0-9])+\.[0-9_]*
            let head = &b[..dot];
            if let Some(i) = head.find(':') {
                return all_digits_us(&head[..i], 10)
                    && is_sexagesimal_tail(&head[i..])
                    && rest.chars().all(|c| c == '_' || c.is_ascii_digit());
            }
        }
    }
    false
}

fn resolves_timestamp(s: &str) -> bool {
    let b = s.as_bytes();
    let d = |i: usize| b.get(i).is_some_and(|c| c.is_ascii_digit());
    // YYYY-MM-DD
    if b.len() == 10 && (0..4).all(d) && b[4] == b'-' && d(5) && d(6) && b[7] == b'-' && d(8) && d(9) {
        return true;
    }
    // YYYY-M?M-D?D(T| )H?H:MM:SS(.f*)?(tz)?  -- simplified but conservative
    if b.len() > 10 && (0..4).all(d) && b.get(4) == Some(&b'-') {
        let rest = &s[5..];
        let tsep = rest.find(['T', 't', ' ', '\t']);
        if let Some(t) = tsep {
            let date = &rest[..t];
            let mut dp = date.split('-');
            let ok_date = matches!((dp.next(), dp.next(), dp.next()), (Some(m), Some(dd), None)
                if (1..=2).contains(&m.len()) && m.bytes().all(|c| c.is_ascii_digit())
                && (1..=2).contains(&dd.len()) && dd.bytes().all(|c| c.is_ascii_digit()));
            let time = rest[t..].trim_start_matches(['T', 't', ' ', '\t']);
            let tb = time.as_bytes();
            let td = |i: usize| tb.get(i).is_some_and(|c| c.is_ascii_digit());
            let h = if td(1) { 2 } else { 1 };
            let ok_time = td(0) && tb.get(h) == Some(&b':') && td(h + 1) && td(h + 2) && tb.get(h + 3) == Some(&b':') && td(h + 4) && td(h + 5);
            return ok_date && ok_time;
        }
    }
    false
}

/// Would a plain scalar with this text resolve back to a string?
fn plain_is_str(s: &str) -> bool {
    if s.is_empty() || matches!(s, "~" | "null" | "Null" | "NULL") {
        return false;
    }
    if matches!(
        s,
        "yes" | "Yes" | "YES" | "no" | "No" | "NO" | "true" | "True" | "TRUE" | "false" | "False" | "FALSE" | "on" | "On" | "ON" | "off" | "Off" | "OFF"
    ) {
        return false;
    }
    if s == "<<" || s == "=" {
        return false;
    }
    !(resolves_int(s) || resolves_float(s) || resolves_timestamp(s))
}

// --- emitter -----------------------------------------------------------------

struct Emitter {
    out: String,
    column: usize,
    flow_level: usize,
    /// sequences in flow style although mappings are in block style
    flow_seqs: bool,
}

#[derive(PartialEq)]
enum Style {
    Plain,
    Single,
    Double,
}

impl Emitter {
    fn write(&mut self, s: &str) {
        self.out.push_str(s);
        self.column += s.chars().count();
    }

    fn line_break(&mut self) {
        self.out.push('\n');
        self.column = 0;
    }

    fn write_indent(&mut self, indent: usize) {
        if self.column > indent {
            self.line_break();
        }
        if self.column < indent {
            let pad = indent - self.column;
            self.out.extend(std::iter::repeat_n(' ', pad));
            self.column = indent;
        }
    }

    fn choose_style(&self, s: &str, is_str: bool, simple_key: bool) -> Style {
        if !is_str {
            return Style::Plain;
        }
        let a = analyze(s);
        if plain_is_str(s)
            && !(simple_key && (a.empty || a.multiline))
            && ((self.flow_level > 0 && a.allow_flow_plain) || (self.flow_level == 0 && a.allow_block_plain))
        {
            return Style::Plain;
        }
        if a.allow_single_quoted && !(simple_key && a.multiline) {
            return Style::Single;
        }
        Style::Double
    }

    fn scalar(&mut self, text: &str, is_str: bool, indent: usize, simple_key: bool) {
        match self.choose_style(text, is_str, simple_key) {
            Style::Plain => self.write(text),
            Style::Single => self.single_quoted(text, indent),
            Style::Double => self.double_quoted(text),
        }
    }

    fn single_quoted(&mut self, text: &str, indent: usize) {
        self.write("'");
        let chars: Vec<char> = text.chars().collect();
        let mut spaces = false;
        let mut breaks = false;
        let mut start = 0usize;
        let mut end = 0usize;
        while end <= chars.len() {
            let ch = chars.get(end).copied();
            if spaces {
                if ch != Some(' ') {
                    let data: String = chars[start..end].iter().collect();
                    self.write(&data);
                    start = end;
                }
            } else if breaks {
                if ch.is_none_or(|c| !is_break(c)) {
                    if chars[start] == '\n' {
                        self.line_break();
                    }
                    for &br in &chars[start..end] {
                        if br == '\n' {
                            self.line_break();
                        } else {
                            self.out.push(br);
                            self.column = 0;
                        }
                    }
                    self.write_indent(indent);
                    start = end;
                }
            } else if (ch.is_none_or(|c| c == ' ' || is_break(c) || c == '\'')) && start < end {
                let data: String = chars[start..end].iter().collect();
                self.write(&data);
                start = end;
            }
            if ch == Some('\'') {
                self.write("''");
                start = end + 1;
            }
            if let Some(c) = ch {
                spaces = c == ' ';
                breaks = is_break(c);
            }
            end += 1;
        }
        self.write("'");
    }

    fn double_quoted(&mut self, text: &str) {
        self.write("\"");
        for ch in text.chars() {
            let cp = ch as u32;
            let plain_ok = !matches!(ch, '"' | '\\' | '\u{85}' | '\u{2028}' | '\u{2029}' | '\u{feff}')
                && (('\x20'..='\x7e').contains(&ch) || (0xa0..=0xd7ff).contains(&cp) || (0xe000..=0xfffd).contains(&cp));
            if plain_ok {
                let mut b = [0u8; 4];
                self.write(ch.encode_utf8(&mut b));
                continue;
            }
            let esc = match ch {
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
            self.write(&esc);
        }
        self.write("\"");
    }

    fn leaf(&mut self, node: &Node, indent: usize) {
        match node {
            Node::Str(s) => self.scalar(s, true, indent, false),
            Node::Int(i) => self.write(&i.to_string()),
            Node::Float(f) => self.write(&yaml_float(*f)),
            Node::Bool(b) => self.write(if *b { "true" } else { "false" }),
            _ => unreachable!(),
        }
    }

    // ---- block style ----
    fn block_map(&mut self, items: &[(String, Node)], indent: usize, inline_first: bool) {
        for (i, (k, v)) in items.iter().enumerate() {
            if i > 0 || !inline_first {
                self.write_indent(indent);
            }
            self.scalar(k, true, indent + 2, true);
            self.write(":");
            self.block_value(v, indent, true);
        }
    }

    /// Emit a mapping value / sequence item that follows `key:` or `-`.
    fn block_value(&mut self, v: &Node, indent: usize, in_mapping: bool) {
        match v {
            Node::Map(m) if !m.is_empty() => {
                if in_mapping {
                    self.block_map(m, indent + 2, false);
                } else {
                    self.write(" ");
                    self.block_map(m, indent + 2, true);
                }
            }
            Node::Seq(s) if !s.is_empty() && !self.flow_seqs => {
                if in_mapping {
                    self.block_seq(s, indent); // indentless
                } else {
                    self.write(" ");
                    self.block_seq_inline(s, indent + 2);
                }
            }
            n @ (Node::Map(_) | Node::Seq(_)) => {
                self.write(" ");
                self.flow(n, indent);
            }
            leaf => {
                self.write(" ");
                self.leaf(leaf, indent + 2);
            }
        }
    }

    fn block_seq(&mut self, items: &[Node], indent: usize) {
        for item in items {
            self.write_indent(indent);
            self.write("-");
            self.block_value(item, indent, false);
        }
    }

    fn block_seq_inline(&mut self, items: &[Node], indent: usize) {
        for (i, item) in items.iter().enumerate() {
            if i > 0 {
                self.write_indent(indent);
            }
            self.write("-");
            self.block_value(item, indent, false);
        }
    }

    // ---- flow style ----
    /// Flow-style node. `parent` is the enclosing indentation; PyYAML gives
    /// every container and scalar `parent + 2`.
    fn flow(&mut self, node: &Node, parent: usize) {
        let me = parent + 2;
        match node {
            Node::Map(m) => {
                self.write("{");
                self.flow_level += 1;
                for (i, (k, v)) in m.iter().enumerate() {
                    if i > 0 {
                        self.write(", ");
                    }
                    self.scalar(k, true, me + 2, true);
                    self.write(": ");
                    self.flow(v, me);
                }
                self.flow_level -= 1;
                self.write("}");
            }
            Node::Seq(s) => {
                self.write("[");
                self.flow_level += 1;
                for (i, v) in s.iter().enumerate() {
                    if i > 0 {
                        self.write(", ");
                    }
                    self.flow(v, me);
                }
                self.flow_level -= 1;
                self.write("]");
            }
            leaf => self.leaf(leaf, me),
        }
    }
}

/// `yaml.dump` of a message's `OrderedDict` as rosidl_runtime_py and
/// ros2cli do it: their representer fixes no flow style for mappings, so
/// `default_flow_style=True` only affects sequences (and what is in them).
pub fn dump_message(node: &Node, flow_style: bool) -> String {
    match node {
        Node::Map(m) if !m.is_empty() => {
            let mut e = Emitter { out: String::new(), column: 0, flow_level: 0, flow_seqs: flow_style };
            e.block_map(m, 0, true);
            e.out.push('\n');
            e.out
        }
        _ => dump(node, flow_style),
    }
}

/// `yaml.dump(node, allow_unicode=True, width=maxsize, default_flow_style=flow)`
pub fn dump(node: &Node, flow_style: bool) -> String {
    let mut e = Emitter {
        out: String::new(),
        column: 0,
        flow_level: 0,
        flow_seqs: false,
    };
    match node {
        Node::Map(m) if !m.is_empty() && !flow_style => e.block_map(m, 0, true),
        Node::Seq(s) if !s.is_empty() && !flow_style => e.block_seq_inline(s, 0),
        Node::Map(_) | Node::Seq(_) => e.flow(node, 0),
        leaf => {
            e.leaf(leaf, 0);
            // PyYAML terminates documents of a plain root scalar with "\n...".
            if matches!(leaf, Node::Str(_)) {
                let _ = write!(e.out, "\n...");
            }
        }
    }
    e.out.push('\n');
    e.out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(x: &str) -> Node {
        Node::Str(x.into())
    }

    #[test]
    fn quoting_rules() {
        let cases = [
            ("", "''"),
            ("hello", "hello"),
            ("yes", "'yes'"),
            ("123", "'123'"),
            ("1e3", "1e3"),
            ("0o17", "0o17"),
            (".5", "'.5'"),
            ("Hello World: 3", "'Hello World: 3'"),
            ("a #b", "'a #b'"),
            ("#hash", "'#hash'"),
            ("it's", "it's"),
            ("tab\there", "\"tab\\there\""),
            ("trail ", "'trail '"),
            ("日本語", "日本語"),
            ("2026-12-04", "'2026-12-04'"),
            ("12:30", "'12:30'"),
            ("...", "'...'"),
            ("- dash", "'- dash'"),
        ];
        for (input, want) in cases {
            let out = dump(&Node::Map(vec![("data".into(), s(input))]), false);
            assert_eq!(out, format!("data: {want}\n"), "input {input:?}");
        }
    }

    #[test]
    fn multiline_single_quoted() {
        let out = dump(&Node::Map(vec![("data".into(), Node::Seq(vec![s("\n")]))]), false);
        assert_eq!(out, "data:\n- '\n\n  '\n");
    }
}
