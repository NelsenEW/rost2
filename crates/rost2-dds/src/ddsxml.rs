//! A small, tolerant XML reader for DDS vendor configuration (Cyclone DDS
//! `CYCLONEDDS_URI`, Fast DDS profiles).
//!
//! Cyclone's own parser (`ddsrt_xmlp`) accepts more than XML 1.0 for inline
//! configuration: an anonymous close tag `</>` closes the innermost element and
//! a missing close tag at the end of the input closes everything still open
//! (`DDSRT_XMLP_ANONYMOUS_CLOSE_TAG | DDSRT_XMLP_MISSING_CLOSE_AS_EOF`).
//! Inline XML also ends where the top-level element closes, after which the
//! next `,`-separated source starts. This reader implements those rules;
//! namespaces prefixes are dropped (`<dds:profiles>` is `profiles`).

use anyhow::{Result, bail};

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Element {
    pub name: String,
    pub attrs: Vec<(String, String)>,
    pub children: Vec<Element>,
    pub text: String,
}

impl Element {
    /// Attribute value, name compared case-insensitively.
    pub fn attr(&self, name: &str) -> Option<&str> {
        self.attrs.iter().find(|(k, _)| k.eq_ignore_ascii_case(name)).map(|(_, v)| v.as_str())
    }
    /// Children with the given (case-insensitive) name.
    pub fn children_named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Element> + 'a {
        self.children.iter().filter(move |c| c.name.eq_ignore_ascii_case(name))
    }
    pub fn child(&self, name: &str) -> Option<&Element> {
        self.children.iter().find(|c| c.name.eq_ignore_ascii_case(name))
    }
    /// Trimmed text of a child element.
    pub fn child_text(&self, name: &str) -> Option<&str> {
        self.child(name).map(|c| c.text.trim())
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Options {
    /// `</>` closes the innermost open element.
    pub anonymous_close: bool,
    /// End of input closes every open element instead of being an error.
    pub missing_close_as_eof: bool,
}

pub const STRICT: Options = Options { anonymous_close: false, missing_close_as_eof: false };
pub const CYCLONE_INLINE: Options = Options { anonymous_close: true, missing_close_as_eof: true };

fn local_name(n: &str) -> String {
    n.rsplit(':').next().unwrap_or(n).to_string()
}

fn unescape(s: &str) -> String {
    if !s.contains('&') {
        return s.to_string();
    }
    let mut out = String::with_capacity(s.len());
    let mut rest = s;
    while let Some(i) = rest.find('&') {
        out.push_str(&rest[..i]);
        rest = &rest[i..];
        let Some(end) = rest.find(';') else {
            out.push_str(rest);
            return out;
        };
        let ent = &rest[1..end];
        let ch = match ent {
            "lt" => Some('<'),
            "gt" => Some('>'),
            "amp" => Some('&'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            _ if ent.starts_with("#x") => u32::from_str_radix(&ent[2..], 16).ok().and_then(char::from_u32),
            _ if ent.starts_with('#') => ent[1..].parse::<u32>().ok().and_then(char::from_u32),
            _ => None,
        };
        match ch {
            Some(c) => out.push(c),
            None => out.push_str(&rest[..=end]),
        }
        rest = &rest[end + 1..];
    }
    out.push_str(rest);
    out
}

/// Parse one top-level element from `input`. Returns it with the number of
/// bytes consumed (the position just after its close tag).
pub fn parse_one(input: &str, opts: Options) -> Result<(Element, usize)> {
    let b = input.as_bytes();
    let mut i = 0usize;
    let mut stack: Vec<Element> = Vec::new();
    let mut root: Option<Element> = None;
    let line_of = |pos: usize| input[..pos.min(input.len())].matches('\n').count() + 1;
    while i < b.len() {
        if b[i] == b'<' {
            if input[i..].starts_with("<!--") {
                let Some(e) = input[i + 4..].find("-->") else { bail!("unterminated comment (line {})", line_of(i)) };
                i += 4 + e + 3;
                continue;
            }
            if input[i..].starts_with("<![CDATA[") {
                let Some(e) = input[i + 9..].find("]]>") else { bail!("unterminated CDATA (line {})", line_of(i)) };
                if let Some(top) = stack.last_mut() {
                    top.text.push_str(&input[i + 9..i + 9 + e]);
                }
                i += 9 + e + 3;
                continue;
            }
            if input[i..].starts_with("<?") || input[i..].starts_with("<!") {
                let Some(e) = input[i..].find('>') else { bail!("unterminated declaration (line {})", line_of(i)) };
                i += e + 1;
                continue;
            }
            if input[i..].starts_with("</") {
                let Some(e) = input[i..].find('>') else { bail!("unterminated close tag (line {})", line_of(i)) };
                let name = input[i + 2..i + e].trim();
                if name.is_empty() && !opts.anonymous_close {
                    bail!("empty close tag (line {})", line_of(i));
                }
                let Some(el) = stack.pop() else { bail!("close tag without open element (line {})", line_of(i)) };
                if !name.is_empty() && local_name(name) != el.name {
                    bail!("close tag </{name}> does not match <{}> (line {})", el.name, line_of(i));
                }
                i += e + 1;
                match stack.last_mut() {
                    Some(parent) => parent.children.push(el),
                    None => {
                        root = Some(el);
                        break;
                    }
                }
                continue;
            }
            // open tag
            let mut j = i + 1;
            while j < b.len() && !b[j].is_ascii_whitespace() && b[j] != b'>' && b[j] != b'/' {
                j += 1;
            }
            let name = local_name(&input[i + 1..j]);
            if name.is_empty() {
                bail!("malformed tag (line {})", line_of(i));
            }
            let mut el = Element { name, ..Default::default() };
            // attributes
            loop {
                while j < b.len() && b[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j >= b.len() {
                    bail!("unterminated tag <{}> (line {})", el.name, line_of(i));
                }
                if b[j] == b'>' {
                    j += 1;
                    stack.push(el);
                    break;
                }
                if b[j] == b'/' && j + 1 < b.len() && b[j + 1] == b'>' {
                    j += 2;
                    match stack.last_mut() {
                        Some(parent) => parent.children.push(el),
                        None => {
                            root = Some(el);
                        }
                    }
                    break;
                }
                let k0 = j;
                while j < b.len() && b[j] != b'=' && !b[j].is_ascii_whitespace() && b[j] != b'>' {
                    j += 1;
                }
                let key = local_name(&input[k0..j]);
                while j < b.len() && b[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j >= b.len() || b[j] != b'=' {
                    bail!("attribute {key} without value (line {})", line_of(k0));
                }
                j += 1;
                while j < b.len() && b[j].is_ascii_whitespace() {
                    j += 1;
                }
                if j >= b.len() || (b[j] != b'"' && b[j] != b'\'') {
                    bail!("unquoted attribute {key} (line {})", line_of(k0));
                }
                let q = b[j];
                let v0 = j + 1;
                let Some(e) = input[v0..].find(q as char) else { bail!("unterminated attribute {key} (line {})", line_of(k0)) };
                let val = unescape(&input[v0..v0 + e]);
                j = v0 + e + 1;
                // xmlns declarations are not configuration
                if key != "xmlns" && !input[k0..].starts_with("xmlns:") && !input[k0..].starts_with("xsi:") {
                    el.attrs.push((key, val));
                }
            }
            i = j;
            if root.is_some() {
                break;
            }
            continue;
        }
        // text
        let e = input[i..].find('<').map(|e| i + e).unwrap_or(b.len());
        let t = &input[i..e];
        match stack.last_mut() {
            Some(top) => top.text.push_str(&unescape(t)),
            None => {
                if !t.trim().is_empty() {
                    bail!("text outside of an element (line {})", line_of(i));
                }
            }
        }
        i = e;
    }
    if root.is_none() {
        if stack.is_empty() {
            bail!("no element");
        }
        if !opts.missing_close_as_eof {
            bail!("missing close tag for <{}>", stack.last().map(|e| e.name.as_str()).unwrap_or(""));
        }
        while let Some(el) = stack.pop() {
            match stack.last_mut() {
                Some(parent) => parent.children.push(el),
                None => root = Some(el),
            }
        }
        i = b.len();
    }
    Ok((root.expect("root"), i))
}

/// Expand `${VAR}`, `${VAR:-default}`, `${VAR:+alt}` and `${VAR:?msg}` like
/// Cyclone's `ddsrt_expand_envvars` (not `$VAR`). `extra` supplies variables
/// that take precedence over the environment (`CYCLONEDDS_DOMAIN_ID`).
pub fn expand_env(s: &str, extra: &[(&str, String)]) -> Result<String> {
    if !s.contains("${") {
        return Ok(s.to_string());
    }
    let get = |k: &str| -> Option<String> {
        extra.iter().find(|(n, _)| *n == k).map(|(_, v)| v.clone()).or_else(|| std::env::var(k).ok())
    };
    let mut out = String::new();
    let mut rest = s;
    while let Some(i) = rest.find("${") {
        out.push_str(&rest[..i]);
        let after = &rest[i + 2..];
        // find the matching close brace (nesting allowed in the alternative)
        let mut depth = 1;
        let mut end = None;
        let bytes = after.as_bytes();
        let mut k = 0;
        while k < bytes.len() {
            if after[k..].starts_with("${") {
                depth += 1;
                k += 2;
                continue;
            }
            if bytes[k] == b'}' {
                depth -= 1;
                if depth == 0 {
                    end = Some(k);
                    break;
                }
            }
            k += 1;
        }
        let Some(end) = end else { bail!("unterminated ${{ in {s:?}") };
        let body = &after[..end];
        let (name, op, arg) = match body.find(':') {
            Some(p) if p + 1 < body.len() => (&body[..p], body.as_bytes()[p + 1], &body[p + 2..]),
            _ => (body, 0u8, ""),
        };
        let val = get(name).filter(|v| !v.is_empty());
        match op {
            b'-' => out.push_str(&match val {
                Some(v) => v,
                None => expand_env(arg, extra)?,
            }),
            b'+' => {
                if val.is_some() {
                    out.push_str(&expand_env(arg, extra)?)
                }
            }
            b'?' => match val {
                Some(v) => out.push_str(&v),
                None => bail!("{name}: {}", expand_env(arg, extra)?),
            },
            _ => out.push_str(&val.unwrap_or_default()),
        }
        rest = &after[end + 1..];
    }
    out.push_str(rest);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strict_document() {
        let x = r#"<?xml version="1.0"?>
<!-- c -->
<CycloneDDS xmlns="https://cdds.io/config" xmlns:xsi="x" xsi:schemaLocation="y">
  <Domain id="any"><General><Interfaces>
    <NetworkInterface address="10.42.0.2" priority="default" multicast="default"/>
  </Interfaces><AllowMulticast>spdp</AllowMulticast></General></Domain>
</CycloneDDS>"#;
        let (e, _) = parse_one(x, STRICT).unwrap();
        assert_eq!(e.name, "CycloneDDS");
        assert!(e.attrs.is_empty());
        let d = e.child("domain").unwrap();
        assert_eq!(d.attr("Id"), Some("any"));
        let g = d.child("General").unwrap();
        assert_eq!(g.child_text("AllowMulticast"), Some("spdp"));
        let ni = g.child("Interfaces").unwrap().child("NetworkInterface").unwrap();
        assert_eq!(ni.attr("address"), Some("10.42.0.2"));
    }

    #[test]
    fn inline_relaxed() {
        let x = "<General><AllowMulticast>false</><Interfaces><NetworkInterface name=\"lo\"/></></>,<Discovery><Peers><Peer address='a'/>";
        let (e, n) = parse_one(x, CYCLONE_INLINE).unwrap();
        assert_eq!(e.name, "General");
        assert_eq!(&x[n..n + 1], ",");
        let (e2, n2) = parse_one(&x[n + 1..], CYCLONE_INLINE).unwrap();
        assert_eq!(n + 1 + n2, x.len());
        assert_eq!(e2.child("Peers").unwrap().child("Peer").unwrap().attr("Address"), Some("a"));
        assert!(parse_one("<a><b></a>", STRICT).is_err());
    }

    #[test]
    fn env_expansion() {
        let extra = [("CYCLONEDDS_DOMAIN_ID", "7".to_string())];
        assert_eq!(expand_env("d${CYCLONEDDS_DOMAIN_ID}", &extra).unwrap(), "d7");
        assert_eq!(expand_env("${ROST2_NO_SUCH_VAR:-x${CYCLONEDDS_DOMAIN_ID}}", &extra).unwrap(), "x7");
        assert_eq!(expand_env("${ROST2_NO_SUCH_VAR:+y}z", &extra).unwrap(), "z");
        assert!(expand_env("${ROST2_NO_SUCH_VAR:?unset}", &extra).is_err());
        assert_eq!(expand_env("$HOME", &extra).unwrap(), "$HOME");
    }
}
