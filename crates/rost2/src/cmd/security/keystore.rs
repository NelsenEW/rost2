//! `sros2.keystore`: keystore layout, enclaves and permissions.

use super::pki::{self, Cert};
use super::policy;
use crate::cmd::pypath;
use anyhow::{Context, Result};
use std::path::{Path, PathBuf};

/// An `SROS2Error`: the verbs print `Unable to <verb>: <msg>` for these.
#[derive(Debug)]
pub struct SrosError(pub String);

impl std::fmt::Display for SrosError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for SrosError {}

fn sros(msg: String) -> anyhow::Error {
    anyhow::Error::new(SrosError(msg))
}

const GOVERNANCE_TEMPLATE: &str = include_str!("../../../templates/sros2/governance.xml");
const RMW_WITH_ROS_GRAPH_INFO_TOPIC: &[&str] = &["rmw_connextdds", "rmw_cyclonedds_cpp", "rmw_fastrtps_cpp", "rmw_fastrtps_dynamic_cpp"];

/// `_utilities.domain_id()`.
pub fn domain_id() -> String {
    std::env::var("ROS_DOMAIN_ID").unwrap_or_else(|_| "0".into())
}

fn rmw_identifier() -> String {
    match std::env::var("RMW_IMPLEMENTATION") {
        Ok(s) if !s.is_empty() => s,
        _ => "rmw_fastrtps_cpp".into(),
    }
}

fn p(root: &str, parts: &[&str]) -> PathBuf {
    let mut b = PathBuf::from(root);
    for x in parts {
        if *x != "." && !x.is_empty() {
            b.push(x);
        }
    }
    b
}

pub fn is_valid_keystore(root: &str) -> bool {
    p(root, &["public", "permissions_ca.cert.pem"]).is_file()
        && p(root, &["public", "identity_ca.cert.pem"]).is_file()
        && p(root, &["private", "permissions_ca.key.pem"]).is_file()
        && p(root, &["private", "identity_ca.key.pem"]).is_file()
        && p(root, &["enclaves", "governance.p7s"]).is_file()
}

fn same_file(a: &Path, b: &Path) -> bool {
    use std::os::unix::fs::MetadataExt;
    match (std::fs::metadata(a), std::fs::metadata(b)) {
        (Ok(x), Ok(y)) => x.dev() == y.dev() && x.ino() == y.ino(),
        _ => false,
    }
}

/// `_utilities.create_symlink`.
fn create_symlink(src: &str, dst: &Path) -> Result<()> {
    if dst.exists() {
        let target = dst.parent().unwrap_or(Path::new(".")).join(src);
        if same_file(dst, &target) {
            return Ok(());
        }
        std::fs::remove_file(dst)?;
    }
    std::os::unix::fs::symlink(src, dst).with_context(|| format!("[Errno 17] File exists: '{src}' -> '{}'", dst.display()))
}

fn write(path: &Path, data: impl AsRef<[u8]>) -> Result<()> {
    std::fs::write(path, data).with_context(|| format!("[Errno 2] No such file or directory: '{}'", path.display()))
}

/// Write a private key that only this user can read.
fn write_key(path: &Path, pem: &str) -> Result<()> {
    use std::io::Write;
    use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
    let write = || {
        let mut f = std::fs::OpenOptions::new().write(true).create(true).truncate(true).mode(0o600).open(path)?;
        f.set_permissions(std::fs::Permissions::from_mode(0o600))?; // an existing file keeps its mode
        f.write_all(pem.as_bytes())
    };
    write().with_context(|| format!("[Errno 2] No such file or directory: '{}'", path.display()))
}

/// `create_keystore`.
pub fn create_keystore(root: &str) -> Result<()> {
    if is_valid_keystore(root) {
        return Err(sros(format!("keystore '{}' already exists", pypath::pathlib_str(root))));
    }
    for d in [p(root, &[]), p(root, &["public"]), p(root, &["private"]), p(root, &["enclaves"])] {
        std::fs::create_dir_all(&d).with_context(|| format!("creating {}", d.display()))?;
    }
    let required = [
        p(root, &["public", "permissions_ca.cert.pem"]),
        p(root, &["private", "permissions_ca.key.pem"]),
        p(root, &["public", "identity_ca.cert.pem"]),
        p(root, &["private", "identity_ca.key.pem"]),
    ];
    if !required.iter().all(|f| f.is_file()) {
        let (cert, key) = pki::build_key_and_cert(&pki::name_cn("sros2CA"), true, None)?;
        write_key(&p(root, &["private", "ca.key.pem"]), &pki::key_pem(&key)?)?;
        write(&p(root, &["public", "ca.cert.pem"]), cert.pem())?;
        create_symlink("ca.cert.pem", &required[0])?;
        create_symlink("ca.cert.pem", &required[2])?;
        create_symlink("ca.key.pem", &required[1])?;
        create_symlink("ca.key.pem", &required[3])?;
    }
    let gov = p(root, &["enclaves", "governance.xml"]);
    if !gov.is_file() {
        let d = domain_id();
        if d.trim().parse::<u32>().is_err() {
            return Err(sros(format!(
                "invalid governance XML: Element 'id': '{d}' is not a valid value of the atomic type 'DomainId'."
            )));
        }
        let mut esc = String::new();
        for c in d.chars() {
            match c {
                '&' => esc.push_str("&amp;"),
                '<' => esc.push_str("&lt;"),
                '>' => esc.push_str("&gt;"),
                c => esc.push(c),
            }
        }
        write(&gov, GOVERNANCE_TEMPLATE.replace("@DOMAIN_ID@", &esc))?;
    }
    let signed = p(root, &["enclaves", "governance.p7s"]);
    if !signed.is_file() {
        pki::sign_file(&required[0], &required[1], &gov, &signed)?;
    }
    Ok(())
}

/// rmw namespace validation as used by `rclpy.validate_namespace`:
/// `None` if valid, else (message, index).
pub fn namespace_error(ns: &str) -> Option<(&'static str, usize)> {
    let b = ns.as_bytes();
    if b.is_empty() {
        return Some(("namespace must not be empty", 0));
    }
    if ns == "/" {
        return None;
    }
    if b[0] != b'/' {
        return Some(("namespace must be absolute, it must lead with a '/'", 0));
    }
    if b[b.len() - 1] == b'/' {
        return Some(("namespace must not end with a '/', unless only a '/'", b.len() - 1));
    }
    if let Some(i) = b.iter().position(|c| !(c.is_ascii_alphanumeric() || *c == b'_' || *c == b'/')) {
        return Some(("namespace must not contain characters other than alphanumerics, '_', or '/'", i));
    }
    for i in 0..b.len() - 1 {
        if b[i] == b'/' {
            if b[i + 1] == b'/' {
                return Some(("namespace must not contain repeated '/'", i + 1));
            }
            if b[i + 1].is_ascii_digit() {
                return Some(("namespace must not have a token that starts with a number", i + 1));
            }
        }
    }
    if b.len() > 245 {
        return Some(("namespace should not exceed 'RMW_NAMESPACE_MAX_NAME_LENGTH'", 244));
    }
    None
}

fn key_dir(root: &str, identity: &str) -> PathBuf {
    let rel = pypath::normpath(identity.trim_start_matches('/'));
    let mut d = p(root, &["enclaves"]);
    for part in rel.split('/') {
        if part != "." && !part.is_empty() {
            d.push(part);
        }
    }
    d
}

fn create_permission_file(path: &Path, domain: &str, policy: &crate::cmd::security::xml::Elem) -> Result<()> {
    let cert = Cert::load(&path.parent().unwrap_or(Path::new(".")).join("cert.pem"))?;
    let allow_discovery = RMW_WITH_ROS_GRAPH_INFO_TOPIC.contains(&rmw_identifier().as_str());
    let xml = policy::permissions_xml(policy, &cert.not_before.iso(), &cert.not_after.iso(), allow_discovery, domain);
    write(path, xml)
}

fn sign_permissions(root: &str, dir: &Path) -> Result<()> {
    pki::sign_file(
        &p(root, &["public", "permissions_ca.cert.pem"]),
        &p(root, &["private", "permissions_ca.key.pem"]),
        &dir.join("permissions.xml"),
        &dir.join("permissions.p7s"),
    )
}

/// `create_enclave`.
pub fn create_enclave(root: &str, identity: &str) -> Result<()> {
    if !is_valid_keystore(root) {
        return Err(sros(format!("'{}' is not a valid keystore", pypath::pathlib_str(root))));
    }
    if let Some((msg, idx)) = namespace_error(identity) {
        // rclpy's InvalidNamespaceException, printed by _is_enclave_name_valid.
        crate::ctx::println(&format!("Invalid namespace: {msg}:\n  '{identity}'\n   {}^", " ".repeat(idx)));
        return Err(sros(format!("'{identity}' is not a valid enclave name")));
    }
    let dir = key_dir(root, identity);
    std::fs::create_dir_all(&dir).with_context(|| format!("creating {}", dir.display()))?;
    let dir_s = dir.to_string_lossy().into_owned();
    for cert in ["identity_ca.cert.pem", "permissions_ca.cert.pem"] {
        let target = p(root, &["public", cert]);
        create_symlink(&pypath::relpath(&target.to_string_lossy(), &dir_s), &dir.join(cert))?;
    }
    let gov = p(root, &["enclaves", "governance.p7s"]);
    create_symlink(&pypath::relpath(&gov.to_string_lossy(), &dir_s), &dir.join("governance.p7s"))?;
    let cert_path = dir.join("cert.pem");
    let key_path = dir.join("key.pem");
    if !cert_path.is_file() || !key_path.is_file() {
        let ca = Cert::load(&p(root, &["public", "identity_ca.cert.pem"]))?;
        let ca_key = pki::load_key(&p(root, &["private", "identity_ca.key.pem"]))?;
        let (cert, key) = pki::build_key_and_cert(&pki::name_cn(identity), false, Some((&ca.subject, &ca_key)))?;
        write_key(&key_path, &pki::key_pem(&key)?)?;
        write(&cert_path, cert.pem())?;
    }
    let pol = policy::default_policy(identity)?;
    create_permission_file(&dir.join("permissions.xml"), &domain_id(), &pol)?;
    sign_permissions(root, &dir)
}

/// `create_permissions_from_policy_element`.
pub fn create_permissions_from_policy(root: &str, identity: &str, pol: &crate::cmd::security::xml::Elem) -> Result<()> {
    let dir = key_dir(root, identity);
    create_permission_file(&dir.join("permissions.xml"), &domain_id(), pol)?;
    sign_permissions(root, &dir)
}

/// `create_permission`.
pub fn create_permission(root: &str, identity: &str, policy_file: &str) -> Result<()> {
    let tree = policy::load_policy(Path::new(policy_file))?;
    let pol = policy::get_policy_from_tree(identity, &tree)?;
    create_permissions_from_policy(root, identity, &pol)
}

/// `get_enclaves`.
pub fn get_enclaves(root: &str) -> Result<Vec<String>> {
    if !is_valid_keystore(root) {
        return Err(sros(format!("'{}' is not a valid keystore", pypath::pathlib_str(root))));
    }
    let base = p(root, &["enclaves"]);
    let mut out = std::collections::BTreeSet::new();
    let mut stack = vec![base.clone()];
    while let Some(d) = stack.pop() {
        let Ok(rd) = std::fs::read_dir(&d) else { continue };
        for e in rd.flatten() {
            let path = e.path();
            let is_link = e.file_type().map(|t| t.is_symlink()).unwrap_or(false);
            if e.file_name() == "key.pem" {
                let rel = d.strip_prefix(&base).map(|r| r.to_string_lossy().into_owned()).unwrap_or_default();
                out.insert(if rel.is_empty() { "/.".to_string() } else { format!("/{rel}") });
            }
            if path.is_dir() && !is_link {
                stack.push(path);
            }
        }
    }
    Ok(out.into_iter().collect())
}

/// `generate_artifacts`.
pub fn generate_artifacts(root: Option<&str>, identities: &[String], policy_files: &[String]) -> Result<()> {
    let root = match root {
        Some(r) => r.to_string(),
        None => match std::env::var("ROS_SECURITY_KEYSTORE") {
            Ok(r) => r,
            Err(_) => return Err(sros("'ROS_SECURITY_KEYSTORE' isn't pointing at a valid keystore".into())),
        },
    };
    if !is_valid_keystore(&root) {
        crate::ctx::println(&format!("{} is not a valid keystore, creating new keystore", pypath::pathlib_str(&root)));
        create_keystore(&root)?;
    }
    for id in identities {
        create_enclave(&root, id)?;
    }
    for pf in policy_files {
        let tree = policy::load_policy(Path::new(pf))?;
        let paths: Vec<String> = tree
            .child("enclaves")
            .map(|es| es.elems().map(|e| e.attr("path").unwrap_or("").to_string()).collect())
            .unwrap_or_default();
        for id in paths {
            if !identities.contains(&id) {
                create_enclave(&root, &id)?;
            }
            let pol = policy::get_policy_from_tree(&id, &tree)?;
            create_permissions_from_policy(&root, &id, &pol)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn namespaces() {
        assert_eq!(namespace_error("/"), None);
        assert_eq!(namespace_error("/a/b_c"), None);
        assert_eq!(namespace_error("a").unwrap().1, 0);
        assert_eq!(namespace_error("/a/").unwrap().1, 2);
        assert_eq!(namespace_error("/a-b").unwrap().1, 2);
        assert_eq!(namespace_error("/a//b").unwrap().1, 3);
        assert_eq!(namespace_error("/a/2b").unwrap().1, 3);
        assert_eq!(namespace_error(&format!("/{}", "a".repeat(244))), None);
        assert_eq!(namespace_error(&format!("/{}", "a".repeat(245))).unwrap().1, 244);
    }

    #[test]
    fn keystore_end_to_end() {
        let dir = std::env::temp_dir().join(format!("rost2-ks-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let root = dir.join("ks").to_string_lossy().into_owned();
        create_keystore(&root).unwrap();
        assert!(is_valid_keystore(&root));
        assert!(create_keystore(&root).is_err());
        create_enclave(&root, "/talker_listener/talker").unwrap();
        create_enclave(&root, "/").unwrap();
        assert_eq!(get_enclaves(&root).unwrap(), vec!["/.".to_string(), "/talker_listener/talker".to_string()]);
        let link = std::fs::read_link(dir.join("ks/enclaves/talker_listener/talker/identity_ca.cert.pem")).unwrap();
        assert_eq!(link, PathBuf::from("../../../public/identity_ca.cert.pem"));
        let perm = std::fs::read_to_string(dir.join("ks/enclaves/talker_listener/talker/permissions.xml")).unwrap();
        assert!(perm.contains("<subject_name>CN=/talker_listener/talker</subject_name>"));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
