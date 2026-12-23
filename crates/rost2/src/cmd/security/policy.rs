//! sros2 policy handling: `load_policy` (XInclude + policy.xsd checks),
//! the `permissions.xsl` transform (policy → DDS permissions XML) and the
//! `policy.xsl` canonical dump, ported to Rust with the same output bytes.

use super::xml::{self, Elem, XNode};
use anyhow::{Result, bail};
use std::path::Path;

pub const POLICY_VERSION: &str = "0.2.0";
pub const DEFAULT_POLICY: &str = include_str!("../../../templates/sros2/default_policy.xml");

/// `sros2.policy.load_policy`.
pub fn load_policy(path: &Path) -> Result<Elem> {
    if !path.is_file() {
        bail!("policy file '{}' does not exist", path.display());
    }
    let p = xml::parse_file(path)?;
    validate_policy(&p)?;
    Ok(p)
}

fn invalid(e: &Elem, msg: &str) -> anyhow::Error {
    anyhow::anyhow!("Element '{}': {msg}", e.name)
}

fn check_attrs(e: &Elem, allowed: &[&str], required: &[&str], qualifiers: &[&str]) -> Result<()> {
    for (k, v) in &e.attrs {
        if !allowed.contains(&k.as_str()) {
            return Err(invalid(e, &format!("The attribute '{k}' is not allowed.")));
        }
        if qualifiers.contains(&k.as_str()) && v != "ALLOW" && v != "DENY" {
            return Err(invalid(e, &format!("[facet 'enumeration'] The value '{v}' is not an element of the set {{'ALLOW', 'DENY'}}.")));
        }
    }
    for r in required {
        if e.attr(r).is_none() {
            return Err(invalid(e, &format!("The attribute '{r}' is required but missing.")));
        }
    }
    Ok(())
}

fn element_only(e: &Elem) -> Result<()> {
    if e.has_text() {
        return Err(invalid(e, "Character content other than whitespace is not allowed because the content type is 'element-only'."));
    }
    Ok(())
}

/// The structural rules of `sros2/policy/schemas/policy.xsd`.
pub fn validate_policy(p: &Elem) -> Result<()> {
    if p.name != "policy" {
        return Err(invalid(p, "No matching global declaration available for the validation root."));
    }
    check_attrs(p, &["version"], &["version"], &[])?;
    if p.attr("version") != Some(POLICY_VERSION) {
        return Err(invalid(p, &format!("The attribute 'version': The actual value does not match the fixed value constraint '{POLICY_VERSION}'.")));
    }
    element_only(p)?;
    let kids: Vec<&Elem> = p.elems().collect();
    if kids.len() != 1 || kids[0].name != "enclaves" {
        return Err(invalid(p, "Missing child element(s). Expected is ( enclaves )."));
    }
    let enclaves = kids[0];
    check_attrs(enclaves, &[], &[], &[])?;
    element_only(enclaves)?;
    if enclaves.elems().next().is_none() {
        return Err(invalid(enclaves, "Missing child element(s). Expected is ( enclave )."));
    }
    for enc in enclaves.elems() {
        if enc.name != "enclave" {
            return Err(invalid(enc, "This element is not expected. Expected is ( enclave )."));
        }
        check_attrs(enc, &["path"], &["path"], &[])?;
        element_only(enc)?;
        if enc.elems().next().is_none() {
            return Err(invalid(enc, "Missing child element(s). Expected is ( profiles )."));
        }
        for profiles in enc.elems() {
            if profiles.name != "profiles" {
                return Err(invalid(profiles, "This element is not expected. Expected is ( profiles )."));
            }
            check_attrs(profiles, &["type"], &[], &[])?;
            element_only(profiles)?;
            let items: Vec<&Elem> = profiles.elems().collect();
            let n_profile = items.iter().take_while(|e| e.name == "profile").count();
            if n_profile == 0 {
                return Err(invalid(profiles, "Missing child element(s). Expected is ( profile )."));
            }
            let rest = &items[n_profile..];
            if rest.len() > 1 || rest.first().is_some_and(|e| e.name != "metadata") {
                return Err(invalid(rest[0], "This element is not expected."));
            }
            for profile in &items[..n_profile] {
                check_attrs(profile, &["ns", "node", "xml:base"], &["ns", "node"], &[])?;
                element_only(profile)?;
                for list in profile.elems() {
                    let (item, quals): (&str, &[&str]) = match list.name.as_str() {
                        "topics" => ("topic", &["publish", "subscribe"]),
                        "services" => ("service", &["reply", "request"]),
                        "actions" => ("action", &["call", "execute"]),
                        _ => return Err(invalid(list, "This element is not expected. Expected is one of ( topics, services, actions ).")),
                    };
                    let mut allowed = quals.to_vec();
                    allowed.push("xml:base");
                    check_attrs(list, &allowed, &[], quals)?;
                    element_only(list)?;
                    if list.elems().next().is_none() {
                        return Err(invalid(list, &format!("Missing child element(s). Expected is ( {item} ).")));
                    }
                    for x in list.elems() {
                        if x.name != item {
                            return Err(invalid(x, &format!("This element is not expected. Expected is ( {item} ).")));
                        }
                        if !x.attrs.is_empty() || x.elems().next().is_some() {
                            return Err(invalid(x, "Element content is not allowed, because the type definition is simple."));
                        }
                    }
                }
            }
        }
    }
    Ok(())
}

/// `_policy.get_policy_from_tree`: a policy holding only enclave `name`.
pub fn get_policy_from_tree(name: &str, tree: &Elem) -> Result<Elem> {
    let Some(enc) = tree.child("enclaves").and_then(|es| es.elems().find(|e| e.name == "enclave" && e.attr("path") == Some(name)))
    else {
        bail!("unable to find enclave \"{name}\"");
    };
    Ok(Elem::new("policy").with_child(Elem::new("enclaves").with_child(enc.clone())))
}

/// The default wildcard policy (`policy/defaults/policy.xml`) for `enclave`.
pub fn default_policy(enclave: &str) -> Result<Elem> {
    let tree = xml::parse_str(DEFAULT_POLICY)?;
    let mut p = get_policy_from_tree("/", &tree)?;
    if let Some(e) = p.child_mut("enclaves").and_then(|es| es.child_mut("enclave")) {
        e.set_attr("path", enclave);
    }
    Ok(p)
}

// ---------------------------------------------------------------- permissions.xsl

fn delimit_ns(ns: &str) -> String {
    if ns.ends_with('/') { ns.to_string() } else { format!("{ns}/") }
}

/// `<xsl:template match="topic | service | action">`: expand `~`/relative names.
fn fqn(expr: &Elem, profile: &Elem) -> String {
    let ns = profile.attr("ns").unwrap_or("");
    let node = profile.attr("node").unwrap_or("");
    let name = expr.string_value();
    if name.starts_with('/') {
        name
    } else if let Some(rest) = name.strip_prefix('~') {
        format!("{}{node}{rest}", delimit_ns(ns))
    } else {
        format!("{}{name}", delimit_ns(ns))
    }
}

fn topics(prefix_suffix: &[(&str, &str)], exprs: &[String]) -> Elem {
    let mut t = Elem::new("topics");
    for f in exprs {
        for (p, s) in prefix_suffix {
            t.push(Elem::new("topic").with_text(&format!("{p}{f}{s}")));
        }
    }
    t
}

const ACTION_REQ: &[(&str, &str)] =
    &[("rq", "/_action/cancel_goalRequest"), ("rq", "/_action/get_resultRequest"), ("rq", "/_action/send_goalRequest")];
const ACTION_REP: &[(&str, &str)] = &[
    ("rr", "/_action/cancel_goalReply"),
    ("rr", "/_action/get_resultReply"),
    ("rr", "/_action/send_goalReply"),
    ("rt", "/_action/feedback"),
    ("rt", "/_action/status"),
];

/// `TranslatePermissions` for one expression list.
fn translate(list: &Elem, profile: &Elem, q: &str, out: &mut Vec<Elem>) {
    let item = match list.name.as_str() {
        "topics" => "topic",
        "services" => "service",
        "actions" => "action",
        _ => return,
    };
    let exprs: Vec<String> = list.elems().filter(|e| e.name == item).map(|e| fqn(e, profile)).collect();
    let pubsub = |p: &[(&str, &str)], s: &[(&str, &str)]| {
        [Elem::new("publish").with_child(topics(p, &exprs)), Elem::new("subscribe").with_child(topics(s, &exprs))]
    };
    for mode in ["publish", "subscribe", "request", "reply", "call", "execute"] {
        if list.attr(mode) != Some(q) {
            continue;
        }
        match (item, mode) {
            ("topic", "publish") => out.push(Elem::new("publish").with_child(topics(&[("rt", "")], &exprs))),
            ("topic", "subscribe") => out.push(Elem::new("subscribe").with_child(topics(&[("rt", "")], &exprs))),
            ("service", "request") => out.extend(pubsub(&[("rq", "Request")], &[("rr", "Reply")])),
            ("service", "reply") => out.extend(pubsub(&[("rr", "Reply")], &[("rq", "Request")])),
            ("action", "call") => out.extend(pubsub(ACTION_REQ, ACTION_REP)),
            ("action", "execute") => out.extend(pubsub(ACTION_REP, ACTION_REQ)),
            _ => {}
        }
    }
}

fn domains(id: &str) -> Elem {
    Elem::new("domains").with_child(Elem::new("id").with_text(id))
}

/// `mode="sort"` for allow_rule/deny_rule, then `mode="prune"`.
fn sort_rule(rule: Elem) -> Elem {
    let mut out = Elem::new(&rule.name);
    for d in rule.elems().filter(|e| e.name == "domains") {
        out.push(d.clone());
    }
    for kind in ["publish", "subscribe"] {
        let mut lists: Vec<&Elem> = rule.elems().filter(|e| e.name == kind).flat_map(|p| p.elems().filter(|t| t.name == "topics")).collect();
        if rule.elems().all(|e| e.name != kind) {
            continue;
        }
        lists.sort_by_key(|t| t.child("topic").map(|x| x.string_value()).unwrap_or_default());
        let mut t = Elem::new("topics");
        let mut seen: Vec<String> = vec![];
        for l in lists {
            for c in &l.children {
                if let XNode::Elem(e) = c
                    && e.name == "topic"
                {
                    let v = e.string_value();
                    if seen.contains(&v) {
                        continue;
                    }
                    seen.push(v);
                }
                t.children.push(c.clone());
            }
        }
        out.push(Elem::new(kind).with_child(t));
    }
    out
}

/// `permissions.xsl` applied to a policy, with domain ids set; returns the
/// serialized `permissions.xml`.
pub fn permissions_xml(policy: &Elem, not_before: &str, not_after: &str, ros_discovery: bool, domain: &str) -> String {
    let mut perms = Elem::new("permissions");
    let enclaves: Vec<&Elem> = if policy.name == "policy" { policy.elems().filter(|e| e.name == "enclaves").collect() } else { vec![] };
    for enclaves in enclaves {
        for enc in enclaves.elems().filter(|e| e.name == "enclave") {
            let cn = enc.attr("path").unwrap_or("");
            for profiles in enc.elems().filter(|e| e.name == "profiles") {
                let mut grant = Elem::new("grant").with_attr("name", cn);
                grant.push(Elem::new("subject_name").with_text(&format!("CN={cn}")));
                grant.push(
                    Elem::new("validity")
                        .with_child(Elem::new("not_before").with_text(not_before))
                        .with_child(Elem::new("not_after").with_text(not_after)),
                );
                for (q, tag) in [("DENY", "deny_rule"), ("ALLOW", "allow_rule")] {
                    let lists: Vec<(&Elem, &Elem)> = profiles
                        .elems()
                        .filter(|p| p.name == "profile")
                        .flat_map(|p| p.elems().map(move |l| (p, l)))
                        .filter(|(_, l)| l.attrs.iter().any(|(_, v)| v == q))
                        .collect();
                    if lists.is_empty() {
                        continue;
                    }
                    let mut rule = Elem::new(tag).with_child(domains(domain));
                    let mut items = vec![];
                    for (p, l) in lists {
                        translate(l, p, q, &mut items);
                    }
                    for i in items {
                        rule.push(i);
                    }
                    grant.push(sort_rule(rule));
                }
                if ros_discovery {
                    let t = || Elem::new("topics").with_child(Elem::new("topic").with_text("ros_discovery_info"));
                    grant.push(
                        Elem::new("allow_rule")
                            .with_child(domains(domain))
                            .with_child(Elem::new("publish").with_child(t()))
                            .with_child(Elem::new("subscribe").with_child(t())),
                    );
                }
                grant.push(Elem::new("default").with_text("DENY"));
                perms.push(grant);
            }
        }
    }
    let mut dds = Elem::new("dds").with_attr(
        "xsi:noNamespaceSchemaLocation",
        "http://www.omg.org/spec/DDS-SECURITY/20170901/omg_shared_ca_permissions.xsd",
    );
    dds.ns_decls.push(("xsi".into(), "http://www.w3.org/2001/XMLSchema-instance".into()));
    // An empty permissions element has no children to format.
    dds.push(perms);
    xml::to_string_pretty(&dds)
}

// ---------------------------------------------------------------- policy.xsl

fn sort_key(n: &XNode) -> (String, String, String, String) {
    match n {
        XNode::Elem(e) => (
            e.name.clone(),
            e.first_text(),
            format!("{}{}", e.attr("ns").unwrap_or(""), e.attr("node").unwrap_or("")),
            e.attr("path").unwrap_or("").to_string(),
        ),
        _ => Default::default(),
    }
}

fn canonical(e: &Elem) -> Elem {
    let mut attrs = e.attrs.clone();
    attrs.sort_by(|a, b| a.0.cmp(&b.0));
    let mut out = Elem { name: e.name.clone(), uri: e.uri.clone(), ns_decls: e.ns_decls.clone(), attrs, children: vec![] };
    let mut kids: Vec<(usize, &XNode)> = e.children.iter().enumerate().collect();
    kids.sort_by_key(|(_, n)| sort_key(n));
    for (i, n) in kids {
        match n {
            XNode::Elem(c) => {
                if matches!(c.name.as_str(), "topic" | "service" | "action") {
                    let v = c.string_value();
                    let dup = e.children[..i].iter().any(|p| matches!(p, XNode::Elem(pe) if pe.name == c.name && pe.string_value() == v));
                    if dup {
                        continue;
                    }
                }
                out.push(canonical(c));
            }
            other => out.children.push(other.clone()),
        }
    }
    out
}

/// `sros2.policy.dump_policy`.
pub fn dump_policy(policy: &Elem) -> Result<String> {
    let p = canonical(policy);
    validate_policy(&p)?;
    Ok(xml::to_string_pretty(&p))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_permissions_shape() {
        let p = default_policy("/talker").unwrap();
        let x = permissions_xml(&p, "2026-12-03T14:01:41", "2036-12-01T14:01:41", true, "80");
        assert!(x.starts_with("<dds xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" xsi:noNamespaceSchemaLocation="));
        let pub_block = "        <publish>\n          <topics>\n            <topic>rq/*/_action/cancel_goalRequest</topic>\n            <topic>rq/*/_action/get_resultRequest</topic>\n            <topic>rq/*/_action/send_goalRequest</topic>\n            <topic>rq/*Request</topic>\n            <topic>rr/*/_action/cancel_goalReply</topic>\n            <topic>rr/*/_action/get_resultReply</topic>\n            <topic>rr/*/_action/send_goalReply</topic>\n            <topic>rt/*/_action/feedback</topic>\n            <topic>rt/*/_action/status</topic>\n            <topic>rr/*Reply</topic>\n            <topic>rt/*</topic>\n          </topics>\n        </publish>\n";
        assert!(x.contains(pub_block), "{x}");
        assert!(x.contains("<grant name=\"/talker\">\n      <subject_name>CN=/talker</subject_name>"));
        assert!(x.ends_with("      <default>DENY</default>\n    </grant>\n  </permissions>\n</dds>\n"));
    }

    #[test]
    fn fqn_rules() {
        let prof = Elem::new("profile").with_attr("ns", "/ns").with_attr("node", "n");
        assert_eq!(fqn(&Elem::new("topic").with_text("~/x"), &prof), "/ns/n/x");
        assert_eq!(fqn(&Elem::new("topic").with_text("x"), &prof), "/ns/x");
        assert_eq!(fqn(&Elem::new("topic").with_text("/x"), &prof), "/x");
        let root = Elem::new("profile").with_attr("ns", "/").with_attr("node", "n");
        assert_eq!(fqn(&Elem::new("topic").with_text("~x"), &root), "/nx");
    }
}
