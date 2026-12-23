//! Port of CPython 3.12 `argparse.HelpFormatter` (+ the `textwrap` pieces it
//! uses), so `-h` and usage errors are laid out exactly like ros2cli's.

use super::types::*;

/// `textwrap.TextWrapper._split` with `break_on_hyphens=True`: the chunks
/// matched by `wordsep_re`.
fn split_chunks(text: &[char]) -> Vec<String> {
    let n = text.len();
    let ws = |i: usize| i < n && is_ws(text[i]);
    let word = |c: char| c.is_alphanumeric() || c == '_';
    let letter = |i: usize| i < n && word(text[i]) && !text[i].is_numeric();
    let wp = |i: usize| i < n && (word(text[i]) || "!\"'&.,?".contains(text[i]));
    // `(?<=wp) (?=-{2,}\w)` / `(?<=wp) -{2,} (?=\w)` helpers
    let dashes_then_word = |j: usize| {
        let mut k = j;
        while k < n && text[k] == '-' {
            k += 1;
        }
        if k - j >= 2 && k < n && word(text[k]) { Some(k) } else { None }
    };
    let mut out = Vec::new();
    let mut i = 0;
    while i < n {
        let start = i;
        if ws(i) {
            while ws(i) {
                i += 1;
            }
        } else if i > 0 && wp(i - 1) && dashes_then_word(i).is_some() {
            i = dashes_then_word(i).unwrap();
        } else {
            // nws+? followed by one of: hyphen break, end of word, em-dash
            let mut j = i + 1;
            loop {
                if j > n {
                    // cannot happen: end of text always ends a word
                    i = n;
                    break;
                }
                // hyphenated word: -(?: (?<=lt{2}-) | (?<=lt-lt-)) (?= lt -? lt)
                if j < n && text[j] == '-' && j > i {
                    let lb = (j >= 2 && letter(j - 2) && letter(j - 1))
                        || (j >= 3 && letter(j - 3) && text[j - 2] == '-' && letter(j - 1));
                    let la = letter(j + 1) && (letter(j + 2) || (j + 2 < n && text[j + 2] == '-' && letter(j + 3)));
                    if lb && la {
                        i = j + 1;
                        break;
                    }
                }
                if j == n || ws(j) {
                    i = j;
                    break;
                }
                if wp(j - 1) && dashes_then_word(j).is_some() {
                    i = j;
                    break;
                }
                if ws(j) {
                    i = j;
                    break;
                }
                j += 1;
            }
        }
        out.push(text[start..i].iter().collect());
    }
    out
}

fn is_ws(c: char) -> bool {
    matches!(c, '\t' | '\n' | '\x0b' | '\x0c' | '\r' | ' ')
}

fn clen(s: &str) -> usize {
    s.chars().count()
}

/// `textwrap.wrap(text, width, initial_indent, subsequent_indent)`.
pub fn wrap(text: &str, width: usize, initial_indent: &str, subsequent_indent: &str) -> Vec<String> {
    // _munge_whitespace: expandtabs + whitespace -> ' '
    let mut munged = String::new();
    let mut col = 0;
    for c in text.chars() {
        if c == '\t' {
            let sp = 8 - col % 8;
            munged.extend(std::iter::repeat_n(' ', sp));
            col += sp;
        } else if c == '\n' || c == '\r' {
            munged.push(' ');
            col = 0;
        } else if is_ws(c) {
            munged.push(' ');
            col += 1;
        } else {
            munged.push(c);
            col += 1;
        }
    }
    let chars: Vec<char> = munged.chars().collect();
    let mut chunks = split_chunks(&chars);
    chunks.reverse();
    let mut lines: Vec<String> = Vec::new();
    while !chunks.is_empty() {
        let mut cur_line: Vec<String> = Vec::new();
        let mut cur_len = 0usize;
        let indent = if lines.is_empty() { initial_indent } else { subsequent_indent };
        let w = width as isize - clen(indent) as isize;
        if chunks.last().unwrap().trim_matches(is_ws).is_empty() && !lines.is_empty() {
            chunks.pop();
        }
        while let Some(c) = chunks.last() {
            let l = clen(c);
            if (cur_len + l) as isize <= w {
                cur_len += l;
                cur_line.push(chunks.pop().unwrap());
            } else {
                break;
            }
        }
        if let Some(c) = chunks.last()
            && clen(c) as isize > w
        {
            // _handle_long_word
            let space_left = if w < 1 { 1 } else { (w - cur_len as isize).max(0) as usize };
            let chunk: Vec<char> = c.chars().collect();
            // No room left: the word starts on the next line.
            if space_left > 0 {
            let mut end = space_left;
            if chunk.len() > space_left {
                let hyphen = chunk[..space_left.min(chunk.len())].iter().rposition(|&ch| ch == '-');
                if let Some(h) = hyphen
                    && h > 0
                    && chunk[..h].iter().any(|&ch| ch != '-')
                {
                    end = h + 1;
                }
            }
            let end = end.min(chunk.len());
            cur_line.push(chunk[..end].iter().collect());
            let rest: String = chunk[end..].iter().collect();
            *chunks.last_mut().unwrap() = rest;
            }
            cur_len = cur_line.iter().map(|s| clen(s)).sum();
        }
        if let Some(last) = cur_line.last()
            && last.trim_matches(is_ws).is_empty()
        {
            cur_len -= clen(last);
            cur_line.pop();
        }
        let _ = cur_len;
        if !cur_line.is_empty() {
            lines.push(format!("{indent}{}", cur_line.concat()));
        }
        // drop exhausted empty chunk left by a long-word split
        if chunks.last().is_some_and(|c| c.is_empty()) {
            chunks.pop();
        }
    }
    lines
}

/// `shutil.get_terminal_size().columns - 2`, as argparse computes its width.
pub fn default_width() -> usize {
    let cols = std::env::var("COLUMNS").ok().and_then(|v| v.trim().parse::<i64>().ok()).filter(|&c| c > 0);
    let cols = cols.unwrap_or_else(|| {
        // os.get_terminal_size(sys.__stdout__.fileno())
        let mut ws: libc_winsize = libc_winsize::default();
        let r = unsafe { ioctl(1, TIOCGWINSZ, &mut ws) };
        if r == 0 && ws.ws_col > 0 { ws.ws_col as i64 } else { 80 }
    });
    (cols - 2).max(0) as usize
}

#[repr(C)]
#[derive(Default)]
#[allow(non_camel_case_types)]
struct libc_winsize {
    ws_row: u16,
    ws_col: u16,
    ws_xpixel: u16,
    ws_ypixel: u16,
}
const TIOCGWINSZ: std::ffi::c_ulong = 0x5413;
unsafe extern "C" {
    fn ioctl(fd: std::ffi::c_int, req: std::ffi::c_ulong, ...) -> std::ffi::c_int;
}

/// Python's `re.sub(r'\s+', ' ', text).strip()` (ASCII whitespace).
fn collapse_ws(text: &str) -> String {
    text.split(is_ws).filter(|s| !s.is_empty()).collect::<Vec<_>>().join(" ")
}

enum Item {
    Usage,
    Text(String),
    Section(Section),
    Action(&'static A),
}

struct Section {
    heading: Option<String>,
    items: Vec<Item>,
}

pub struct HelpFormatter<'p> {
    p: &'p P,
    prog: &'p str,
    indent_increment: usize,
    max_help_position: usize,
    width: usize,
    current_indent: usize,
    action_max_length: usize,
    /// Replaces the description of the group holding the sub-parsers action
    /// (ros2cli fills it at run time from the installed extensions).
    pub commands_description: Option<String>,
}

impl<'p> HelpFormatter<'p> {
    pub fn new(p: &'p P, width: usize) -> Self {
        let indent_increment = 2;
        let max_help_position = 24usize.min((width as isize - 20).max(indent_increment as isize * 2) as usize);
        HelpFormatter { p, prog: p.prog, indent_increment, max_help_position, width, current_indent: 0, action_max_length: 0, commands_description: None }
    }

    fn indent(&mut self) {
        self.current_indent += self.indent_increment;
    }
    fn dedent(&mut self) {
        self.current_indent -= self.indent_increment;
    }

    /// `parser.format_usage()`
    pub fn format_usage(mut self) -> String {
        let s = self.format_usage_item("usage: ");
        finish(s)
    }

    /// `parser.format_help()`
    pub fn format_help(mut self) -> String {
        let p = self.p;
        let mut root = Vec::new();
        root.push(Item::Usage);
        if let Some(d) = p.description {
            root.push(Item::Text(d.to_string()));
        }
        for g in p.groups {
            // start_section indents; add_argument measures at the section indent
            self.indent();
            let mut items = Vec::new();
            let holds_sub = g.actions.iter().any(|&i| p.actions[i].kind == Kind::SubParsers);
            match (&self.commands_description, g.description) {
                (Some(d), _) if holds_sub => items.push(Item::Text(d.clone())),
                (_, Some(d)) => items.push(Item::Text(d.to_string())),
                _ => {}
            }
            for &ai in g.actions {
                let a = &p.actions[ai];
                self.add_argument(a);
                items.push(Item::Action(a));
            }
            self.dedent();
            root.push(Item::Section(Section { heading: g.title.map(String::from), items }));
        }
        if let Some(e) = p.epilog {
            root.push(Item::Text(e.to_string()));
        }
        let s = self.format_items(&root, true);
        finish(s)
    }

    fn add_argument(&mut self, a: &'static A) {
        if a.help_suppressed() {
            return;
        }
        let mut invs = vec![self.format_action_invocation(a)];
        self.indent();
        for sub in a.pseudo {
            invs.push(self.format_action_invocation(sub));
        }
        self.dedent();
        let inv_len = invs.iter().map(|s| clen(s)).max().unwrap_or(0);
        self.action_max_length = self.action_max_length.max(inv_len + self.current_indent);
    }

    fn format_items(&mut self, items: &[Item], _root: bool) -> String {
        let mut out = String::new();
        for it in items {
            let s = match it {
                Item::Usage => self.format_usage_item("usage: "),
                Item::Text(t) => self.format_text(t),
                Item::Action(a) => {
                    if a.help_suppressed() {
                        String::new()
                    } else {
                        self.format_action(a)
                    }
                }
                Item::Section(sec) => {
                    self.indent();
                    let item_help = self.format_items(&sec.items, false);
                    self.dedent();
                    if item_help.is_empty() {
                        String::new()
                    } else {
                        let heading = match &sec.heading {
                            Some(h) => format!("{}{}:\n", " ".repeat(self.current_indent), h),
                            None => String::new(),
                        };
                        format!("\n{heading}{item_help}\n")
                    }
                }
            };
            out.push_str(&s);
        }
        out
    }

    fn format_text(&self, text: &str) -> String {
        let text_width = (self.width as isize - self.current_indent as isize).max(11) as usize;
        let indent = " ".repeat(self.current_indent);
        format!("{}\n\n", self.fill_text(text, text_width, &indent))
    }

    fn fill_text(&self, text: &str, width: usize, indent: &str) -> String {
        match self.p.formatter {
            Formatter::RawDescriptionHelpFormatter | Formatter::RawTextHelpFormatter => {
                let mut out = String::new();
                for line in split_keepends(text) {
                    out.push_str(indent);
                    out.push_str(line);
                }
                out
            }
            _ => wrap(&collapse_ws(text), width, indent, indent).join("\n"),
        }
    }

    fn split_lines(&self, text: &str, width: usize) -> Vec<String> {
        match self.p.formatter {
            Formatter::RawTextHelpFormatter => split_lines_py(text),
            Formatter::SplitLineFormatter => {
                split_lines_py(text).iter().flat_map(|l| wrap(&collapse_ws(l), width, "", "")).collect()
            }
            _ => wrap(&collapse_ws(text), width, "", ""),
        }
    }

    fn format_action(&mut self, a: &A) -> String {
        let help_position = (self.action_max_length + 2).min(self.max_help_position);
        let help_width = (self.width as isize - help_position as isize).max(11) as usize;
        let action_width = help_position as isize - self.current_indent as isize - 2;
        let header = self.format_action_invocation(a);
        let ind = " ".repeat(self.current_indent);
        let help_text = match a.help {
            Help::Text(t) => Some(t),
            _ => None,
        };
        let mut parts = Vec::new();
        let indent_first;
        if help_text.is_none() {
            parts.push(format!("{ind}{header}\n"));
            indent_first = 0;
        } else if clen(&header) as isize <= action_width {
            parts.push(format!("{ind}{header:<w$}  ", w = action_width.max(0) as usize));
            indent_first = 0;
        } else {
            parts.push(format!("{ind}{header}\n"));
            indent_first = help_position;
        }
        let mut wrote_help = false;
        if let Some(t) = help_text
            && !t.trim().is_empty()
            && !t.is_empty()
        {
            let lines = self.split_lines(t, help_width);
            if !lines.is_empty() {
                parts.push(format!("{}{}\n", " ".repeat(indent_first), lines[0]));
                for l in &lines[1..] {
                    parts.push(format!("{}{}\n", " ".repeat(help_position), l));
                }
            }
            wrote_help = true;
        }
        if !wrote_help && !parts[0].ends_with('\n') {
            parts.push("\n".into());
        }
        self.indent();
        for sub in a.pseudo {
            parts.push(self.format_action(sub));
        }
        self.dedent();
        parts.concat()
    }

    fn format_action_invocation(&self, a: &A) -> String {
        if a.opts.is_empty() {
            let mv = metavar_formatter(a, a.dest);
            return mv(1).remove(0);
        }
        if nargs_zero(a) {
            a.opts.join(", ")
        } else {
            let default = a.dest.to_uppercase();
            let args = format_args(a, &default);
            if python_minor() >= 13 {
                // gh-103558: the metavar is shown once
                return format!("{} {args}", a.opts.join(", "));
            }
            a.opts.iter().map(|o| format!("{o} {args}")).collect::<Vec<_>>().join(", ")
        }
    }

    fn format_usage_item(&mut self, prefix: &str) -> String {
        let p = self.p;
        let prog = self.prog.to_string();
        let usage = if let Some(u) = p.usage {
            u.to_string()
        } else if p.actions.is_empty() {
            prog.clone()
        } else {
            let optionals: Vec<usize> = (0..p.actions.len()).filter(|&i| !p.actions[i].opts.is_empty()).collect();
            let positionals: Vec<usize> = (0..p.actions.len()).filter(|&i| p.actions[i].opts.is_empty()).collect();
            let mut all = optionals.clone();
            all.extend(&positionals);
            let modern = (python_minor() >= 13).then(|| actions_usage_parts(p));
            let action_usage = match &modern {
                Some((o, q)) => o.iter().chain(q).cloned().collect::<Vec<_>>().join(" "),
                None => format_actions_usage(p, &all),
            };
            let usage = [prog.as_str(), action_usage.as_str()].iter().filter(|s| !s.is_empty()).cloned().collect::<Vec<_>>().join(" ");
            let text_width = self.width as isize - self.current_indent as isize;
            if (clen(prefix) + clen(&usage)) as isize > text_width {
                let (opt_parts, pos_parts) = modern.unwrap_or_else(|| {
                    (usage_parts(&format_actions_usage(p, &optionals)), usage_parts(&format_actions_usage(p, &positionals)))
                });
                let get_lines = |parts: &[String], indent: &str, prefix: Option<&str>| -> Vec<String> {
                    let mut lines = Vec::new();
                    let mut line: Vec<&str> = Vec::new();
                    let indent_length = clen(indent) as isize;
                    let mut line_len = match prefix {
                        Some(pf) => clen(pf) as isize - 1,
                        None => indent_length - 1,
                    };
                    for part in parts {
                        if line_len + 1 + clen(part) as isize > text_width && !line.is_empty() {
                            lines.push(format!("{indent}{}", line.join(" ")));
                            line.clear();
                            line_len = indent_length - 1;
                        }
                        line.push(part);
                        line_len += clen(part) as isize + 1;
                    }
                    if !line.is_empty() {
                        lines.push(format!("{indent}{}", line.join(" ")));
                    }
                    if prefix.is_some() && !lines.is_empty() {
                        lines[0] = lines[0].chars().skip(indent_length as usize).collect();
                    }
                    lines
                };
                let lines: Vec<String> = if (clen(prefix) + clen(&prog)) as f64 <= 0.75 * text_width as f64 {
                    let indent = " ".repeat(clen(prefix) + clen(&prog) + 1);
                    if !opt_parts.is_empty() {
                        let mut v = vec![prog.clone()];
                        v.extend(opt_parts.iter().cloned());
                        let mut lines = get_lines(&v, &indent, Some(prefix));
                        lines.extend(get_lines(&pos_parts, &indent, None));
                        lines
                    } else if !pos_parts.is_empty() {
                        let mut v = vec![prog.clone()];
                        v.extend(pos_parts.iter().cloned());
                        get_lines(&v, &indent, Some(prefix))
                    } else {
                        vec![prog.clone()]
                    }
                } else {
                    let indent = " ".repeat(clen(prefix));
                    let mut parts = opt_parts.clone();
                    parts.extend(pos_parts.iter().cloned());
                    let mut lines = get_lines(&parts, &indent, None);
                    if lines.len() > 1 {
                        lines = get_lines(&opt_parts, &indent, None);
                        lines.extend(get_lines(&pos_parts, &indent, None));
                    }
                    let mut v = vec![prog.clone()];
                    v.extend(lines);
                    v
                };
                lines.join("\n")
            } else {
                usage
            }
        };
        format!("{prefix}{usage}\n\n")
    }
}

/// `format_help()` post-processing: collapse 3+ newlines, strip, add "\n".
fn finish(s: String) -> String {
    if s.is_empty() {
        return s;
    }
    let mut out = String::with_capacity(s.len());
    let mut nl = 0;
    for c in s.chars() {
        if c == '\n' {
            nl += 1;
        } else {
            if nl > 0 {
                out.push_str(if nl >= 3 { "\n\n" } else if nl == 2 { "\n\n" } else { "\n" });
                nl = 0;
            }
            out.push(c);
        }
    }
    if nl > 0 {
        out.push_str(if nl >= 2 { "\n\n" } else { "\n" });
    }
    let trimmed = out.trim_matches('\n');
    format!("{trimmed}\n")
}

fn split_keepends(text: &str) -> Vec<&str> {
    // str.splitlines(keepends=True) for the line breaks that matter here
    let mut out = Vec::new();
    let mut start = 0;
    let b = text.as_bytes();
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'\n' || b[i] == b'\r' {
            let mut end = i + 1;
            if b[i] == b'\r' && i + 1 < b.len() && b[i + 1] == b'\n' {
                end += 1;
            }
            out.push(&text[start..end]);
            start = end;
            i = end;
        } else {
            i += 1;
        }
    }
    if start < text.len() {
        out.push(&text[start..]);
    }
    out
}

fn split_lines_py(text: &str) -> Vec<String> {
    split_keepends(text).into_iter().map(|l| l.trim_end_matches(['\n', '\r']).to_string()).collect()
}

fn nargs_zero(a: &A) -> bool {
    a.nargs == Nargs::Exactly(0)
}

fn metavar_formatter(a: &A, default: &str) -> impl Fn(usize) -> Vec<String> {
    let result: Result<String, Vec<String>> = match &a.metavar {
        Metavar::Str(s) => Ok(s.to_string()),
        Metavar::Tuple(t) => Err(t.iter().map(|s| s.to_string()).collect()),
        Metavar::None => match &a.choices {
            Some(c) => Ok(format!("{{{}}}", c.str.join(","))),
            None => Ok(default.to_string()),
        },
    };
    move |n| match &result {
        Ok(s) => vec![s.clone(); n],
        Err(t) => t.clone(),
    }
}

fn format_args(a: &A, default: &str) -> String {
    let mv = metavar_formatter(a, default);
    match a.nargs {
        Nargs::None => mv(1).remove(0),
        Nargs::Optional => format!("[{}]", mv(1)[0]),
        Nargs::ZeroOrMore => {
            let m = mv(1);
            if m.len() == 2 { format!("[{} [{} ...]]", m[0], m[1]) } else { format!("[{} ...]", m[0]) }
        }
        Nargs::OneOrMore => {
            let m = mv(2);
            format!("{} [{} ...]", m[0], m.get(1).unwrap_or(&m[0]))
        }
        Nargs::Remainder => "...".into(),
        Nargs::Parser => format!("{} ...", mv(1)[0]),
        Nargs::Suppress => String::new(),
        Nargs::Exactly(n) => mv(n).join(" "),
    }
}

/// `HelpFormatter._format_actions_usage(actions, groups)`.
/// Minor version of the Python that the sourced ROS install uses
/// (`<prefix>/lib/python3.X`): argparse's layout depends on it. Without one,
/// the Python of ROS 2 Lyrical's own packages.
pub fn python_minor() -> u32 {
    static MINOR: std::sync::OnceLock<u32> = std::sync::OnceLock::new();
    *MINOR.get_or_init(|| {
        let prefixes = std::env::var("AMENT_PREFIX_PATH").unwrap_or_default();
        prefixes
            .split(':')
            .rev() // the underlay, i.e. ros2cli itself, comes last
            .filter(|p| !p.is_empty())
            .filter_map(|p| std::fs::read_dir(std::path::Path::new(p).join("lib")).ok())
            .find_map(|dir| dir.flatten().find_map(|e| e.file_name().to_str()?.strip_prefix("python3.")?.parse().ok()))
            .unwrap_or(14)
    })
}

/// `_get_actions_usage_parts` (Python >= 3.13): usage parts of the optionals
/// and of the positionals; a mutually exclusive group stays together, at the
/// place of its positional if it has one.
fn actions_usage_parts(p: &P) -> (Vec<String>, Vec<String>) {
    let shown: Vec<usize> = (0..p.actions.len()).filter(|&i| !p.actions[i].help_suppressed()).collect();
    let is_opt = |i: usize| !p.actions[i].opts.is_empty();
    let mut left: Vec<usize> = shown.clone();
    let group_of = |i: usize| p.mutex.iter().rev().find(|g| g.actions.contains(&i));
    let mut take = |i: usize, positional: bool| -> Option<(Option<bool>, Vec<usize>)> {
        let at = left.iter().position(|&x| x == i)?;
        left.remove(at);
        let Some(g) = group_of(i) else { return Some((None, vec![i])) };
        let mut others = vec![];
        for &o in g.actions.iter().filter(|&&o| is_opt(o)) {
            if let Some(at) = left.iter().position(|&x| x == o) {
                left.remove(at);
                others.push(o);
            }
        }
        if positional {
            others.push(i);
        } else {
            others.insert(0, i);
        }
        Some((Some(g.required), others))
    };
    let positionals: Vec<_> = shown.iter().filter(|&&i| !is_opt(i)).filter_map(|&i| take(i, true)).collect();
    let optionals: Vec<_> = shown.iter().filter(|&&i| is_opt(i)).filter_map(|&i| take(i, false)).collect();
    let render = |entries: Vec<(Option<bool>, Vec<usize>)>| {
        let mut parts: Vec<String> = vec![];
        for (required, group) in entries {
            let start = parts.len();
            let in_group = group.len() > 1;
            for i in group {
                let a = &p.actions[i];
                parts.push(if a.opts.is_empty() {
                    let part = format_args(a, a.dest);
                    match part.strip_prefix('[').and_then(|s| s.strip_suffix(']')) {
                        Some(inner) if in_group => inner.to_string(),
                        _ => part,
                    }
                } else {
                    let os = a.opts[0];
                    let part = if nargs_zero(a) { os.to_string() } else { format!("{os} {}", format_args(a, &a.dest.to_uppercase())) };
                    if a.required || in_group { part } else { format!("[{part}]") }
                });
            }
            if in_group {
                let (open, close) = if required == Some(true) { ('(', ')') } else { ('[', ']') };
                parts[start].insert(0, open);
                let last = parts.len() - 1;
                for part in &mut parts[start..last] {
                    part.push_str(" |");
                }
                parts[last].push(close);
            }
        }
        parts
    };
    (render(optionals), render(positionals))
}

fn format_actions_usage(p: &P, actions: &[usize]) -> String {
    use std::collections::{BTreeMap, HashSet};
    let mut group_actions: HashSet<usize> = HashSet::new();
    let mut inserts: BTreeMap<usize, String> = BTreeMap::new();
    for g in p.mutex {
        if g.actions.is_empty() {
            continue;
        }
        let Some(start) = actions.iter().position(|&a| a == g.actions[0]) else { continue };
        let count = g.actions.len();
        let end = start + count;
        if end <= actions.len() && actions[start..end] == *g.actions {
            let mut suppressed = 0;
            for &a in g.actions {
                group_actions.insert(a);
                if p.actions[a].help_suppressed() {
                    suppressed += 1;
                }
            }
            let exposed = count - suppressed;
            if exposed == 0 {
                continue;
            }
            let (open, close) = if !g.required {
                ("[", "]")
            } else if exposed > 1 {
                ("(", ")")
            } else {
                ("", "")
            };
            if !open.is_empty() {
                match inserts.get_mut(&start) {
                    Some(s) => {
                        s.push(' ');
                        s.push_str(open);
                    }
                    None => {
                        inserts.insert(start, open.into());
                    }
                }
                match inserts.get_mut(&end) {
                    Some(s) => s.push_str(close),
                    None => {
                        inserts.insert(end, close.into());
                    }
                }
            }
            for i in start + 1..end {
                inserts.insert(i, "|".into());
            }
        }
    }
    let mut parts: Vec<Option<String>> = Vec::new();
    for (i, &ai) in actions.iter().enumerate() {
        let a = &p.actions[ai];
        if a.help_suppressed() {
            parts.push(None);
            if inserts.get(&i).map(String::as_str) == Some("|") {
                inserts.remove(&i);
            } else if inserts.get(&(i + 1)).map(String::as_str) == Some("|") {
                inserts.remove(&(i + 1));
            }
        } else if a.opts.is_empty() {
            let mut part = format_args(a, a.dest);
            if group_actions.contains(&ai) && part.starts_with('[') && part.ends_with(']') {
                part = part[1..part.len() - 1].to_string();
            }
            parts.push(Some(part));
        } else {
            let os = a.opts[0];
            let mut part = if nargs_zero(a) {
                // action.format_usage() == option_strings[0]
                os.to_string()
            } else {
                format!("{os} {}", format_args(a, &a.dest.to_uppercase()))
            };
            if !a.required && !group_actions.contains(&ai) {
                part = format!("[{part}]");
            }
            parts.push(Some(part));
        }
    }
    for (i, s) in inserts.iter().rev() {
        parts.insert(*i, Some(s.clone()));
    }
    let text = parts.into_iter().flatten().collect::<Vec<_>>().join(" ");
    // clean up separators for mutually exclusive groups
    let text = regex_open_space(&text);
    let text = regex_space_close(&text);
    let text = regex_empty_group(&text);
    text.trim().to_string()
}

// re.sub(r'([\[(]) ', r'\1', text)
fn regex_open_space(t: &str) -> String {
    let c: Vec<char> = t.chars().collect();
    let mut out = String::new();
    let mut i = 0;
    while i < c.len() {
        out.push(c[i]);
        if (c[i] == '[' || c[i] == '(') && i + 1 < c.len() && c[i + 1] == ' ' {
            i += 2;
        } else {
            i += 1;
        }
    }
    out
}

// re.sub(r' ([\])])', r'\1', text)
fn regex_space_close(t: &str) -> String {
    let c: Vec<char> = t.chars().collect();
    let mut out = String::new();
    let mut i = 0;
    while i < c.len() {
        if c[i] == ' ' && i + 1 < c.len() && (c[i + 1] == ']' || c[i + 1] == ')') {
            i += 1;
            continue;
        }
        out.push(c[i]);
        i += 1;
    }
    out
}

// re.sub(r'[\[(] *[\])]', r'', text)
fn regex_empty_group(t: &str) -> String {
    let c: Vec<char> = t.chars().collect();
    let mut out = String::new();
    let mut i = 0;
    while i < c.len() {
        if c[i] == '[' || c[i] == '(' {
            let mut j = i + 1;
            while j < c.len() && c[j] == ' ' {
                j += 1;
            }
            if j < c.len() && (c[j] == ']' || c[j] == ')') {
                i = j + 1;
                continue;
            }
        }
        out.push(c[i]);
        i += 1;
    }
    out
}

/// `re.findall(r'\(.*?\)+(?=\s|$)|\[.*?\]+(?=\s|$)|\S+', text)`
fn usage_parts(text: &str) -> Vec<String> {
    let c: Vec<char> = text.chars().collect();
    let n = c.len();
    let at_boundary = |k: usize| k == n || c[k].is_whitespace();
    let mut out = Vec::new();
    let mut i = 0;
    while i < n {
        if c[i].is_whitespace() {
            i += 1;
            continue;
        }
        let mut matched = None;
        for (open, close) in [('(', ')'), ('[', ']')] {
            if c[i] != open {
                continue;
            }
            // lazy .*? then close+ then lookahead; '.' does not match '\n'
            let mut j = i + 1;
            while j < n && c[j] != '\n' {
                if c[j] == close {
                    // close+ (greedy, with backtracking for the lookahead)
                    let mut k = j;
                    while k < n && c[k] == close {
                        k += 1;
                    }
                    let mut kk = k;
                    while kk > j {
                        if at_boundary(kk) {
                            matched = Some(kk);
                            break;
                        }
                        kk -= 1;
                    }
                    if matched.is_some() {
                        break;
                    }
                }
                j += 1;
            }
            if matched.is_some() {
                break;
            }
        }
        let end = match matched {
            Some(e) => e,
            None => {
                let mut k = i;
                while k < n && !c[k].is_whitespace() {
                    k += 1;
                }
                k
            }
        };
        out.push(c[i..end].iter().collect());
        i = end;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn textwrap_hyphens() {
        let t = "Look, goof-ball -- use the -b option!";
        let ch: Vec<char> = t.chars().collect();
        assert_eq!(
            split_chunks(&ch),
            vec!["Look,", " ", "goof-", "ball", " ", "--", " ", "use", " ", "the", " ", "-b", " ", "option!"]
        );
        assert_eq!(wrap("aaa bbb ccc", 7, "", ""), vec!["aaa bbb", "ccc"]);
    }

    #[test]
    fn usage_part_split() {
        assert_eq!(usage_parts("[-h] [-a | -b] (x | y) z"), vec!["[-h]", "[-a | -b]", "(x | y)", "z"]);
    }
}
