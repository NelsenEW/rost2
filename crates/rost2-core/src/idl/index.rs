//! Ament resource index lookup (`AMENT_PREFIX_PATH`).

use super::types::InterfaceKind;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, Default)]
pub struct AmentIndex {
    /// Prefixes in overlay order (first wins).
    pub prefixes: Vec<PathBuf>,
}

/// One interface file entry from `rosidl_interfaces`.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct InterfaceEntry {
    pub pkg: String,
    pub kind: InterfaceKind,
    pub name: String,
}

impl InterfaceEntry {
    pub fn full_name(&self) -> String {
        format!("{}/{}/{}", self.pkg, self.kind.as_str(), self.name)
    }
}

impl AmentIndex {
    pub fn from_env() -> Self {
        let prefixes = std::env::var_os("AMENT_PREFIX_PATH")
            .map(|v| std::env::split_paths(&v).filter(|p| !p.as_os_str().is_empty()).collect())
            .unwrap_or_default();
        AmentIndex { prefixes }
    }

    pub fn with_prefixes(prefixes: Vec<PathBuf>) -> Self {
        AmentIndex { prefixes }
    }

    fn resource_dir(prefix: &Path, resource_type: &str) -> PathBuf {
        prefix.join("share/ament_index/resource_index").join(resource_type)
    }

    /// All resources of a type: name -> prefix (first prefix wins).
    pub fn resources(&self, resource_type: &str) -> BTreeMap<String, PathBuf> {
        let mut out = BTreeMap::new();
        for prefix in &self.prefixes {
            let Ok(rd) = std::fs::read_dir(Self::resource_dir(prefix, resource_type)) else {
                continue;
            };
            for e in rd.flatten() {
                let name = e.file_name().to_string_lossy().into_owned();
                if name.starts_with('.') {
                    continue;
                }
                out.entry(name).or_insert_with(|| prefix.clone());
            }
        }
        out
    }

    /// Prefix and content of a single resource.
    pub fn resource(&self, resource_type: &str, name: &str) -> Option<(PathBuf, String)> {
        for prefix in &self.prefixes {
            let p = Self::resource_dir(prefix, resource_type).join(name);
            if let Ok(content) = std::fs::read_to_string(&p) {
                return Some((prefix.clone(), content));
            }
        }
        None
    }

    pub fn packages(&self) -> BTreeMap<String, PathBuf> {
        self.resources("packages")
    }

    pub fn package_prefix(&self, pkg: &str) -> Option<PathBuf> {
        self.resource("packages", pkg).map(|(p, _)| p)
    }

    /// Interfaces declared by a package (deduplicated across .msg/.idl).
    pub fn interfaces_of(&self, pkg: &str) -> Vec<InterfaceEntry> {
        let Some((_, content)) = self.resource("rosidl_interfaces", pkg) else {
            return vec![];
        };
        let mut out: Vec<InterfaceEntry> = content
            .lines()
            .filter_map(|l| {
                let l = l.trim();
                let (dir, file) = l.split_once('/')?;
                let kind = InterfaceKind::parse(dir)?;
                let (name, ext) = file.rsplit_once('.')?;
                if !matches!(ext, "msg" | "srv" | "action" | "idl") {
                    return None;
                }
                Some(InterfaceEntry {
                    pkg: pkg.to_string(),
                    kind,
                    name: name.to_string(),
                })
            })
            .collect();
        out.sort();
        out.dedup();
        out
    }

    /// All interfaces from all packages.
    pub fn all_interfaces(&self) -> Vec<InterfaceEntry> {
        let mut out = Vec::new();
        for pkg in self.resources("rosidl_interfaces").keys() {
            out.extend(self.interfaces_of(pkg));
        }
        out
    }

    /// Locate the definition file of an interface. Prefers the original
    /// `.msg`/`.srv`/`.action` file and falls back to `.idl`.
    pub fn interface_file(&self, pkg: &str, kind: InterfaceKind, name: &str) -> Option<PathBuf> {
        let prefix = self.resource("rosidl_interfaces", pkg).map(|(p, _)| p);
        let candidates: Vec<PathBuf> = match prefix {
            Some(p) => vec![p],
            None => self.prefixes.clone(),
        };
        for prefix in candidates {
            let dir = prefix.join("share").join(pkg).join(kind.as_str());
            let native = dir.join(format!("{name}.{}", kind.as_str()));
            if native.is_file() {
                return Some(native);
            }
            let idl = dir.join(format!("{name}.idl"));
            if idl.is_file() {
                return Some(idl);
            }
        }
        None
    }
}
