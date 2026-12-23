//! `ros2 security ...` (sros2): keystores, enclaves, permissions and policy
//! generation, natively (pure-Rust crypto, no OpenSSL, no Python).

pub mod der;
pub mod keystore;
pub mod pki;
pub mod policy;
pub mod xml;

use crate::StrategyArgs;
use crate::ctx::{Ctx, print};
use anyhow::Result;
use clap::{Args, Subcommand};
use keystore::SrosError;
use std::path::Path;
use xml::Elem;

#[derive(Args)]
pub struct SecurityArgs {
    #[command(subcommand)]
    cmd: SecurityCmd,
}

#[derive(Args)]
pub struct RootArg {
    /// root path of keystore
    #[arg(value_name = "ROOT")]
    root: String,
}

#[derive(Args)]
pub struct EnclaveArgs {
    /// root path of keystore
    #[arg(value_name = "ROOT")]
    root: String,
    /// enclave name
    #[arg(value_name = "NAME", allow_hyphen_values = true)]
    name: String,
}

#[derive(Subcommand)]
#[command(infer_long_args = true)]
pub enum SecurityCmd {
    /// Create enclave
    #[command(name = "create_enclave")]
    CreateEnclave(EnclaveArgs),
    /// DEPRECATED: Create enclave. Use create_enclave instead
    #[command(name = "create_key")]
    CreateKey(EnclaveArgs),
    /// Create keystore
    #[command(name = "create_keystore")]
    CreateKeystore(RootArg),
    /// Create permission
    #[command(name = "create_permission")]
    CreatePermission {
        /// root path of keystore
        #[arg(value_name = "ROOT")]
        root: String,
        /// key name, aka ROS enclave name
        #[arg(value_name = "NAME")]
        name: String,
        /// path of the policy xml file
        #[arg(value_name = "POLICY_FILE_PATH")]
        policy_file_path: String,
    },
    /// Generate keys and permission files from a list of identities and policy files
    #[command(name = "generate_artifacts")]
    GenerateArtifacts {
        /// root path of keystore
        #[arg(short = 'k', long)]
        keystore_root_path: Option<String>,
        /// list of identities, aka ROS security enclave names
        #[arg(short = 'e', long, num_args = 0..)]
        enclaves: Vec<String>,
        /// list of policy xml file paths
        #[arg(short = 'p', long, num_args = 0..)]
        policy_files: Vec<String>,
    },
    /// Generate XML policy file from ROS graph data
    #[command(name = "generate_policy")]
    GeneratePolicy {
        /// path of the policy xml file
        #[arg(value_name = "POLICY_FILE_PATH")]
        policy_file_path: String,
        #[command(flatten)]
        s: StrategyArgs,
    },
    /// List enclaves in keystore
    #[command(name = "list_enclaves")]
    ListEnclaves(RootArg),
    /// DEPRECATED: List enclaves in keystore. Use list_enclaves instead
    #[command(name = "list_keys")]
    ListKeys(RootArg),
}

/// Map an error to ros2cli's behavior: SROS2 errors print
/// `Unable to <what>: <msg>`; anything else is an uncaught Python exception.
fn report(r: Result<()>, what: &str) -> i32 {
    match r {
        Ok(()) => 0,
        Err(e) => {
            match e.downcast_ref::<SrosError>() {
                Some(s) => eprintln!("Unable to {what}: {s}"),
                None => eprintln!("{e:#}"),
            }
            1
        }
    }
}

fn deprecated(old: &str, new: &str) {
    eprintln!("FutureWarning: {old} is deprecated and will be removed in a future release. Use {new} instead.");
}

fn list(root: &str) -> i32 {
    match keystore::get_enclaves(root) {
        Ok(v) => {
            if !v.is_empty() {
                print(&(v.join("\n") + "\n"));
            }
            0
        }
        Err(e) => {
            eprintln!("Unable to list enclaves: {e}");
            1
        }
    }
}

pub fn run(ctx: &Ctx, a: SecurityArgs) -> Result<i32> {
    Ok(match a.cmd {
        SecurityCmd::CreateKeystore(r) => report(keystore::create_keystore(&r.root), "create keystore"),
        SecurityCmd::CreateEnclave(e) => report(keystore::create_enclave(&e.root, &e.name), "create enclave"),
        SecurityCmd::CreateKey(e) => {
            deprecated("create_key", "create_enclave");
            report(keystore::create_enclave(&e.root, &e.name), "create enclave")
        }
        SecurityCmd::CreatePermission { root, name, policy_file_path } => {
            report(keystore::create_permission(&root, &name, &policy_file_path), "create permission")
        }
        SecurityCmd::GenerateArtifacts { keystore_root_path, enclaves, policy_files } => report(
            keystore::generate_artifacts(keystore_root_path.as_deref(), &enclaves, &policy_files),
            "generate artifacts",
        ),
        SecurityCmd::ListEnclaves(r) => list(&r.root),
        SecurityCmd::ListKeys(r) => {
            deprecated("list_keys", "list_enclaves");
            list(&r.root)
        }
        SecurityCmd::GeneratePolicy { policy_file_path, s } => generate_policy(ctx, &policy_file_path, &s)?,
    })
}

// ---------------------------------------------------------------- generate_policy

struct NodeName {
    node: String,
    ns: String,
    fqn: String,
    path: String,
}

fn get_profile<'a>(policy: &'a mut Elem, n: &NodeName) -> &'a mut Elem {
    if policy.child("enclaves").is_none() {
        policy.push(Elem::new("enclaves"));
    }
    let enclaves = policy.child_mut("enclaves").expect("enclaves");
    if !enclaves.elems().any(|e| e.name == "enclave" && e.attr("path") == Some(n.path.as_str())) {
        enclaves.push(Elem::new("enclave").with_attr("path", &n.path).with_child(Elem::new("profiles")));
    }
    let enclave = enclaves.elems_mut().find(|e| e.name == "enclave" && e.attr("path") == Some(n.path.as_str())).expect("enclave");
    let has = |p: &Elem| p.name == "profile" && p.attr("ns") == Some(n.ns.as_str()) && p.attr("node") == Some(n.node.as_str());
    let found = enclave.elems().filter(|e| e.name == "profiles").any(|ps| ps.elems().any(has));
    if !found {
        if enclave.child("profiles").is_none() {
            enclave.push(Elem::new("profiles"));
        }
        let profiles = enclave.child_mut("profiles").expect("profiles");
        profiles.push(Elem::new("profile").with_attr("ns", &n.ns).with_attr("node", &n.node));
    }
    enclave
        .elems_mut()
        .filter(|e| e.name == "profiles")
        .flat_map(|ps| ps.elems_mut())
        .find(|p| has(p))
        .expect("profile")
}

fn add_permission(profile: &mut Elem, ptype: &str, rule: &str, fqns: &[String], n: &NodeName) {
    let list_name = format!("{ptype}s");
    if !profile.elems().any(|e| e.name == list_name && e.attr(rule) == Some("ALLOW")) {
        profile.push(Elem::new(&list_name).with_attr(rule, "ALLOW"));
    }
    let list = profile.elems_mut().find(|e| e.name == list_name && e.attr(rule) == Some("ALLOW")).expect("list");
    for f in fqns {
        let text = if let Some(rest) = f.strip_prefix(&format!("{}/", n.fqn)) {
            format!("~/{rest}")
        } else if let Some(rest) = f.strip_prefix(&format!("{}/", n.ns)) {
            rest.to_string()
        } else if f.matches('/').count() == 1 && n.ns == "/" {
            f[1..].to_string()
        } else {
            f.clone()
        };
        list.push(Elem::new(ptype).with_text(&text));
    }
}

fn generate_policy(ctx: &Ctx, path: &str, s: &StrategyArgs) -> Result<i32> {
    let file = Path::new(path);
    let mut pol = if file.is_file() {
        match policy::load_policy(file) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("{e:#}");
                return Ok(1);
            }
        }
    } else {
        Elem::new("policy").with_attr("version", policy::POLICY_VERSION).with_child(Elem::new("enclaves"))
    };
    let g = ctx.graph(&s.graph_opts())?;
    let nodes: Vec<NodeName> = g
        .nodes
        .iter()
        .filter(|n| !n.name.is_empty() && !n.name.starts_with('_'))
        .map(|n| NodeName {
            node: n.name.clone(),
            ns: n.namespace.clone(),
            fqn: format!("{}{}{}", n.namespace, if n.namespace.ends_with('/') { "" } else { "/" }, n.name),
            // The node's context enclave (participant USER_DATA on DDS).
            path: n.enclave.clone(),
        })
        .collect();
    if nodes.is_empty() {
        eprintln!("No nodes detected in the ROS graph. No policy file was generated.");
        return Ok(1);
    }
    for n in &nodes {
        let Some(ni) = g.node_interfaces(&n.fqn) else { continue };
        let profile = get_profile(&mut pol, n);
        let keys = |m: &std::collections::BTreeMap<String, std::collections::BTreeSet<String>>| m.keys().cloned().collect::<Vec<_>>();
        for (ptype, rule, items) in [
            ("topic", "subscribe", keys(&ni.subscribers)),
            ("topic", "publish", keys(&ni.publishers)),
            ("service", "reply", keys(&ni.service_servers)),
            ("service", "request", keys(&ni.service_clients)),
        ] {
            if !items.is_empty() {
                add_permission(profile, ptype, rule, &items, n);
            }
        }
    }
    let text = match policy::dump_policy(&pol) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("{e:#}");
            return Ok(1);
        }
    };
    std::fs::write(file, text)?;
    Ok(0)
}
