//! A small mutable XML tree with lxml-compatible parsing (whitespace-only
//! text stripped, as the sros2 stylesheets' `xsl:strip-space` does, plus
//! XInclude) and `etree.tostring(pretty_print=True)` serialization.

use anyhow::{Context, Result, bail};
use std::path::Path;

pub const XINCLUDE_NS: &str = "http://www.w3.org/2001/XInclude";
const XML_NS: &str = "http://www.w3.org/XML/1998/namespace";

#[derive(Debug, Clone, PartialEq)]
pub enum XNode {
    Elem(Elem),
    Text(String),
    Comment(String),
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Elem {
    /// Qualified name (`prefix:local` or `local`).
    pub name: String,
    /// Namespace URI of the element (not serialized; used for XInclude).
    pub uri: Option<String>,
    /// Namespace declarations made on this element: (prefix, uri), "" = default.
    pub ns_decls: Vec<(String, String)>,
    pub attrs: Vec<(String, String)>,
    pub children: Vec<XNode>,
}

impl Elem {
    pub fn new(name: &str) -> Elem {
        Elem { name: name.to_string(), ..Default::default() }
    }

    pub fn with_attr(mut self, k: &str, v: &str) -> Elem {
        self.set_attr(k, v);
        self
    }

    pub fn with_text(mut self, t: &str) -> Elem {
        self.children.push(XNode::Text(t.to_string()));
        self
    }

    pub fn with_child(mut self, c: Elem) -> Elem {
        self.children.push(XNode::Elem(c));
        self
    }

    pub fn attr(&self, k: &str) -> Option<&str> {
        self.attrs.iter().find(|(n, _)| n == k).map(|(_, v)| v.as_str())
    }

    pub fn set_attr(&mut self, k: &str, v: &str) {
        match self.attrs.iter_mut().find(|(n, _)| n == k) {
            Some(a) => a.1 = v.to_string(),
            None => self.attrs.push((k.to_string(), v.to_string())),
        }
    }

    pub fn elems(&self) -> impl Iterator<Item = &Elem> {
        self.children.iter().filter_map(|c| if let XNode::Elem(e) = c { Some(e) } else { None })
    }

    pub fn elems_mut(&mut self) -> impl Iterator<Item = &mut Elem> {
        self.children.iter_mut().filter_map(|c| if let XNode::Elem(e) = c { Some(e) } else { None })
    }

    pub fn child(&self, name: &str) -> Option<&Elem> {
        self.elems().find(|e| e.name == name)
    }

    pub fn child_mut(&mut self, name: &str) -> Option<&mut Elem> {
        self.elems_mut().find(|e| e.name == name)
    }

    pub fn push(&mut self, e: Elem) {
        self.children.push(XNode::Elem(e));
    }

    /// XPath string value: all descendant text.
    pub fn string_value(&self) -> String {
        let mut s = String::new();
        for c in &self.children {
            match c {
                XNode::Text(t) => s.push_str(t),
                XNode::Elem(e) => s.push_str(&e.string_value()),
                XNode::Comment(_) => {}
            }
        }
        s
    }

    /// First text child (XPath `text()` as a string).
    pub fn first_text(&self) -> String {
        self.children
            .iter()
            .find_map(|c| if let XNode::Text(t) = c { Some(t.clone()) } else { None })
            .unwrap_or_default()
    }

    pub fn has_text(&self) -> bool {
        self.children.iter().any(|c| matches!(c, XNode::Text(_)))
    }
}

fn convert(n: roxmltree::Node, parent_ns: &[(String, String)]) -> Elem {
    let in_scope: Vec<(String, String)> = n
        .namespaces()
        .filter(|ns| ns.name() != Some("xml"))
        .map(|ns| (ns.name().unwrap_or("").to_string(), ns.uri().to_string()))
        .collect();
    let ns_decls: Vec<(String, String)> = in_scope.iter().filter(|d| !parent_ns.contains(d)).cloned().collect();
    let qual = |uri: Option<&str>, local: &str| -> String {
        match uri {
            Some(XML_NS) => format!("xml:{local}"),
            Some(u) => match n.lookup_prefix(u) {
                Some(p) if !p.is_empty() => format!("{p}:{local}"),
                _ => local.to_string(),
            },
            None => local.to_string(),
        }
    };
    let tag = n.tag_name();
    let mut e = Elem {
        name: qual(tag.namespace(), tag.name()),
        uri: tag.namespace().map(String::from),
        ns_decls,
        attrs: n.attributes().map(|a| (qual(a.namespace(), a.name()), a.value().to_string())).collect(),
        children: vec![],
    };
    for c in n.children() {
        if c.is_element() {
            e.children.push(XNode::Elem(convert(c, &in_scope)));
        } else if c.is_text() {
            let t = c.text().unwrap_or("");
            if t.chars().any(|ch| !matches!(ch, ' ' | '\t' | '\n' | '\r')) {
                // Adjacent text (e.g. around CDATA) merges like libxml2.
                if let Some(XNode::Text(prev)) = e.children.last_mut() {
                    prev.push_str(t);
                } else {
                    e.children.push(XNode::Text(t.to_string()));
                }
            }
        } else if c.is_comment() {
            e.children.push(XNode::Comment(c.text().unwrap_or("").to_string()));
        }
    }
    e
}

/// Parse an XML document; whitespace-only text nodes are dropped.
pub fn parse_str(text: &str) -> Result<Elem> {
    let opts = roxmltree::ParsingOptions { allow_dtd: true, ..Default::default() };
    let doc = roxmltree::Document::parse_with_options(text, opts)?;
    Ok(convert(doc.root_element(), &[]))
}

/// Parse a file and resolve `xi:include` elements (lxml `xinclude()`).
pub fn parse_file(path: &Path) -> Result<Elem> {
    parse_file_at(path, 0)
}

/// `depth` counts nested inclusions (guards against include cycles).
fn parse_file_at(path: &Path, depth: usize) -> Result<Elem> {
    let text = std::fs::read_to_string(path).with_context(|| format!("unable to read '{}'", path.display()))?;
    let mut root = parse_str(&text).with_context(|| format!("{}", path.display()))?;
    let dir = path.parent().map(|p| p.to_path_buf()).unwrap_or_default();
    xinclude(&mut root, &dir, depth)?;
    Ok(root)
}

fn select_xpointer(root: &Elem, xp: &str) -> Result<Vec<XNode>> {
    let inner = xp.trim().strip_prefix("xpointer(").and_then(|s| s.strip_suffix(')')).unwrap_or(xp.trim());
    let Some(path) = inner.strip_prefix('/') else { bail!("unsupported xpointer '{xp}'") };
    let steps: Vec<&str> = path.split('/').collect();
    if steps.is_empty() || (steps[0] != root.name && steps[0] != "*") {
        return Ok(vec![]);
    }
    let mut cur: Vec<&Elem> = vec![root];
    for (i, s) in steps.iter().enumerate().skip(1) {
        let last = i == steps.len() - 1;
        if *s == "*" && last {
            return Ok(cur.iter().flat_map(|e| e.elems().cloned().map(XNode::Elem)).collect());
        }
        cur = cur.iter().flat_map(|e| e.elems().filter(|c| *s == "*" || c.name == *s)).collect();
    }
    Ok(cur.into_iter().cloned().map(XNode::Elem).collect())
}

fn xinclude(e: &mut Elem, dir: &Path, depth: usize) -> Result<()> {
    if depth > 32 {
        bail!("XInclude recursion too deep");
    }
    let mut out = Vec::with_capacity(e.children.len());
    for c in std::mem::take(&mut e.children) {
        match c {
            XNode::Elem(inc) if inc.uri.as_deref() == Some(XINCLUDE_NS) && inc.name.ends_with("include") => {
                let href = inc.attr("href").unwrap_or("").to_string();
                let target = dir.join(&href);
                if inc.attr("parse") == Some("text") {
                    out.push(XNode::Text(std::fs::read_to_string(&target).with_context(|| format!("could not load {href}"))?));
                    continue;
                }
                let sub = parse_file_at(&target, depth + 1).with_context(|| format!("could not load {href}, and no fallback was found"))?;
                let mut nodes = match inc.attr("xpointer") {
                    Some(xp) => select_xpointer(&sub, xp)?,
                    None => vec![XNode::Elem(sub)],
                };
                if href.contains('/') {
                    for n in nodes.iter_mut() {
                        if let XNode::Elem(el) = n
                            && el.attr("xml:base").is_none()
                        {
                            el.set_attr("xml:base", &href);
                        }
                    }
                }
                out.extend(nodes);
            }
            XNode::Elem(mut child) => {
                xinclude(&mut child, dir, depth)?;
                out.push(XNode::Elem(child));
            }
            other => out.push(other),
        }
    }
    e.children = out;
    Ok(())
}

fn escape(s: &str, attr: bool, out: &mut String) {
    for c in s.chars() {
        match c {
            '&' => out.push_str("&amp;"),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '"' if attr => out.push_str("&quot;"),
            '\n' if attr => out.push_str("&#10;"),
            '\t' if attr => out.push_str("&#9;"),
            '\r' => out.push_str("&#13;"),
            c if (c as u32) > 0x7f => out.push_str(&format!("&#{};", c as u32)),
            c => out.push(c),
        }
    }
}

fn ser(e: &Elem, depth: usize, format: bool, out: &mut String) {
    out.push('<');
    out.push_str(&e.name);
    for (p, u) in &e.ns_decls {
        if p.is_empty() {
            out.push_str(" xmlns=\"");
        } else {
            out.push_str(&format!(" xmlns:{p}=\""));
        }
        escape(u, true, out);
        out.push('"');
    }
    for (k, v) in &e.attrs {
        out.push_str(&format!(" {k}=\""));
        escape(v, true, out);
        out.push('"');
    }
    if e.children.is_empty() {
        out.push_str("/>");
        return;
    }
    out.push('>');
    let fmt = format && !e.has_text();
    if fmt {
        out.push('\n');
    }
    for c in &e.children {
        if fmt {
            out.push_str(&"  ".repeat(depth + 1));
        }
        match c {
            XNode::Elem(ce) => ser(ce, depth + 1, fmt, out),
            XNode::Text(t) => escape(t, false, out),
            XNode::Comment(t) => out.push_str(&format!("<!--{t}-->")),
        }
        if fmt {
            out.push('\n');
        }
    }
    if fmt {
        out.push_str(&"  ".repeat(depth));
    }
    out.push_str(&format!("</{}>", e.name));
}

/// `etree.tostring(root, pretty_print=True)`.
pub fn to_string_pretty(root: &Elem) -> String {
    let mut out = String::new();
    ser(root, 0, true, &mut out);
    out.push('\n');
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_pretty() {
        let e = parse_str("<?xml version=\"1.0\"?>\n<a xmlns:xi=\"http://www.w3.org/2001/XInclude\" k=\"v&amp;\">\n  <b>t</b><c/>\n</a>").unwrap();
        assert_eq!(e.ns_decls, vec![("xi".to_string(), XINCLUDE_NS.to_string())]);
        assert_eq!(to_string_pretty(&e), "<a xmlns:xi=\"http://www.w3.org/2001/XInclude\" k=\"v&amp;\">\n  <b>t</b>\n  <c/>\n</a>\n");
    }

    #[test]
    fn xinclude_xpointer_and_cycles() {
        let dir = std::env::temp_dir().join(format!("rost2-xi-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("sub")).unwrap();
        std::fs::write(dir.join("sub/p.xml"), "<profile><topics><topic>x</topic></topics></profile>").unwrap();
        let inc = |href: &str| format!("<r xmlns:xi=\"{XINCLUDE_NS}\"><xi:include href=\"{href}\" xpointer=\"xpointer(/profile/*)\"/></r>");
        std::fs::write(dir.join("main.xml"), inc("sub/p.xml")).unwrap();
        let r = parse_file(&dir.join("main.xml")).unwrap();
        let t = r.child("topics").unwrap();
        assert_eq!(t.attr("xml:base"), Some("sub/p.xml"));
        assert_eq!(t.string_value(), "x");
        std::fs::write(dir.join("loop.xml"), inc("loop.xml")).unwrap();
        assert!(parse_file(&dir.join("loop.xml")).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
