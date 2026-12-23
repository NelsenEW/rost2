//! SROS2: `ROS_SECURITY_*` mapped onto RustDDS's DDS-Security plugins
//! (PKI-DH authentication, permissions access control, AES-GCM-GMAC crypto)
//! like rcl `security.c` + rmw_dds_common `security.cpp` do for the DDS rmws.
//!
//! * `ROS_SECURITY_ENABLE` must be exactly `true` to enable security.
//! * `ROS_SECURITY_STRATEGY=Enforce` makes every problem fatal; otherwise
//!   (Permissive) a missing enclave or file falls back to an unsecured
//!   participant.
//! * The enclave is `ROS_SECURITY_ENCLAVE_OVERRIDE`, else the context's
//!   default `/`, looked up as `<ROS_SECURITY_KEYSTORE>/enclaves/<enclave>`.

use anyhow::{Result, bail};
use rustdds::DomainParticipantBuilder;
use std::path::PathBuf;

fn env(k: &str) -> String {
    std::env::var(k).unwrap_or_default()
}

/// What rcl decided for this process.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Decision {
    /// Security off (or permissive fallback).
    Plain,
    /// Use the security files in this enclave directory.
    Secure(PathBuf),
}

/// Files rmw_dds_common requires in an enclave (`.pem`/`.p7s` variants; the
/// PKCS#11 `.p11` alternatives are accepted for the key only).
const REQUIRED: &[&[&str]] = &[
    &["identity_ca.cert.pem"],
    &["cert.pem"],
    &["key.pem", "key.p11"],
    &["permissions_ca.cert.pem"],
    &["governance.p7s"],
    &["permissions.p7s"],
];

pub fn decide() -> Result<Decision> {
    if env("ROS_SECURITY_ENABLE") != "true" {
        return Ok(Decision::Plain);
    }
    let enforce = env("ROS_SECURITY_STRATEGY") == "Enforce";
    let keystore = env("ROS_SECURITY_KEYSTORE");
    let fail = |msg: String| -> Result<Decision> { if enforce { bail!(msg) } else { Ok(Decision::Plain) } };
    if keystore.is_empty() {
        return fail("SECURITY ERROR: ROS_SECURITY_KEYSTORE is not set".into());
    }
    let over = env("ROS_SECURITY_ENCLAVE_OVERRIDE");
    let name = if over.is_empty() { "/".to_string() } else { over };
    let mut root = PathBuf::from(&keystore).join("enclaves");
    if name != "/" {
        root.push(name.trim_start_matches('/'));
    }
    if !root.is_dir() {
        return fail(format!("SECURITY ERROR: directory '{}' does not exist.", root.display()));
    }
    for alts in REQUIRED {
        if !alts.iter().any(|f| root.join(f).is_file()) {
            return fail("couldn't find all security files!".into());
        }
    }
    Ok(Decision::Secure(root))
}

/// A participant builder with the security plugins configured when
/// `ROS_SECURITY_*` asks for them.
pub fn participant_builder(domain: u16) -> Result<DomainParticipantBuilder> {
    let b = DomainParticipantBuilder::new(domain);
    match decide()? {
        Decision::Plain => Ok(b),
        #[cfg(feature = "security")]
        Decision::Secure(dir) => {
            if std::env::var_os("ROST2_DEBUG").is_some() {
                eprintln!("[rost2] DDS security enclave {}", dir.display());
            }
            let mut files = rustdds::DomainParticipantSecurityConfigFiles::with_ros_default_names(&dir, String::new());
            if dir.join("crl.pem").is_file() {
                files.certificate_revocation_list = Some(dir.join("crl.pem"));
            }
            Ok(b.builtin_security(files))
        }
        #[cfg(not(feature = "security"))]
        Decision::Secure(_) => bail!("this rost2 was built without DDS-Security support (cargo feature `security`)"),
    }
}
