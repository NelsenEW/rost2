//! A serializable snapshot of the ROS graph and the queries ros2cli verbs
//! need. The daemon ships this snapshot over a Unix socket; all list/info
//! computations then happen locally in the CLI process.

use crate::names::{self, RosName};
use crate::qos::Qos;
use rost2_core::idl::dds_to_ros_type;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub type Gid = [u8; 16];

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Kind {
    Writer,
    Reader,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Endpoint {
    pub gid: Gid,
    pub kind: Kind,
    pub dds_topic: String,
    pub dds_type: String,
    pub qos: Qos,
    /// `RIHS01_...` from USER_DATA (`typehash=...;`), if advertised.
    pub type_hash: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NodeInfo {
    pub namespace: String,
    pub name: String,
    pub participant: Gid,
    /// SROS2 enclave of the node's context (participant USER_DATA
    /// `enclave=...;` on DDS, the liveliness token on Zenoh); "/" if unknown.
    #[serde(default = "default_enclave")]
    pub enclave: String,
    pub readers: Vec<Gid>,
    pub writers: Vec<Gid>,
}

fn default_enclave() -> String {
    "/".into()
}

/// `enclave=<path>;` from a participant's USER_DATA (raw parameter value,
/// possibly with a CDR length prefix), as rmw_dds_common writes it.
pub fn enclave_from_user_data(ud: &[u8]) -> Option<String> {
    let s = String::from_utf8_lossy(ud);
    let i = s.find("enclave=")?;
    let rest = &s[i + "enclave=".len()..];
    let end = rest.find([';', '\0']).unwrap_or(rest.len());
    Some(rest[..end].to_string())
}

impl NodeInfo {
    pub fn fqn(&self) -> String {
        names::node_fqn(&self.namespace, &self.name)
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Graph {
    pub endpoints: Vec<Endpoint>,
    pub nodes: Vec<NodeInfo>,
}

/// One row of `node info` output.
#[derive(Debug, Default, Clone, PartialEq)]
pub struct NodeInterfaces {
    pub subscribers: BTreeMap<String, BTreeSet<String>>,
    pub publishers: BTreeMap<String, BTreeSet<String>>,
    pub service_servers: BTreeMap<String, BTreeSet<String>>,
    pub service_clients: BTreeMap<String, BTreeSet<String>>,
    pub action_servers: BTreeMap<String, BTreeSet<String>>,
    pub action_clients: BTreeMap<String, BTreeSet<String>>,
}

pub fn gid_str(g: &Gid) -> String {
    g.iter().map(|b| format!("{b:02x}")).collect::<Vec<_>>().join(".")
}

fn action_type_from_send_goal(dds_type: &str) -> String {
    let t = dds_to_ros_type(dds_type);
    t.strip_suffix("_SendGoal_Request")
        .or_else(|| t.strip_suffix("_SendGoal_Response"))
        .unwrap_or(&t)
        .to_string()
}

impl Graph {
    /// Topics (ROS names) with their ROS types.
    pub fn topics(&self, include_hidden: bool) -> BTreeMap<String, BTreeSet<String>> {
        let mut out: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        for e in &self.endpoints {
            if let Some(RosName::Topic(t)) = names::demangle(&e.dds_topic) {
                if !include_hidden && names::is_hidden(&t) {
                    continue;
                }
                out.entry(t).or_default().insert(dds_to_ros_type(&e.dds_type));
            }
        }
        out
    }

    /// Services (ROS names) with their ROS types.
    pub fn services(&self, include_hidden: bool) -> BTreeMap<String, BTreeSet<String>> {
        let mut out: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        for e in &self.endpoints {
            let s = match names::demangle(&e.dds_topic) {
                Some(RosName::ServiceRequest(s)) | Some(RosName::ServiceReply(s)) => s,
                _ => continue,
            };
            if !include_hidden && names::is_hidden(&s) {
                continue;
            }
            out.entry(s).or_default().insert(names::service_type_from_dds(&e.dds_type));
        }
        out
    }

    /// Actions inferred from `<name>/_action/send_goal` services.
    pub fn actions(&self) -> BTreeMap<String, BTreeSet<String>> {
        let mut out: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
        for e in &self.endpoints {
            if let Some(RosName::ServiceRequest(s)) = names::demangle(&e.dds_topic)
                && let Some(a) = s.strip_suffix("/_action/send_goal")
            {
                out.entry(a.to_string()).or_default().insert(action_type_from_send_goal(&e.dds_type));
            }
        }
        out
    }

    /// Fully-qualified node names (duplicates preserved, sorted).
    pub fn node_names(&self, include_hidden: bool) -> Vec<String> {
        let mut v: Vec<String> = self
            .nodes
            .iter()
            .filter(|n| include_hidden || !n.name.starts_with('_'))
            .map(|n| n.fqn())
            .collect();
        v.sort();
        v
    }

    fn endpoint(&self, gid: &Gid) -> Option<&Endpoint> {
        self.endpoints.iter().find(|e| &e.gid == gid)
    }

    pub fn find_nodes(&self, fqn: &str) -> Vec<&NodeInfo> {
        self.nodes.iter().filter(|n| n.fqn() == fqn).collect()
    }

    /// Node owning an endpoint gid.
    pub fn node_of(&self, gid: &Gid) -> Option<&NodeInfo> {
        self.nodes.iter().find(|n| n.readers.contains(gid) || n.writers.contains(gid))
    }

    pub fn node_interfaces(&self, fqn: &str) -> Option<NodeInterfaces> {
        let nodes = self.find_nodes(fqn);
        if nodes.is_empty() {
            return None;
        }
        let mut ni = NodeInterfaces::default();
        for node in nodes {
            for (gids, is_writer) in [(&node.readers, false), (&node.writers, true)] {
                for gid in gids {
                    let Some(e) = self.endpoint(gid) else { continue };
                    match names::demangle(&e.dds_topic) {
                        Some(RosName::Topic(t)) => {
                            let ty = dds_to_ros_type(&e.dds_type);
                            if is_writer {
                                ni.publishers.entry(t).or_default().insert(ty);
                            } else {
                                ni.subscribers.entry(t).or_default().insert(ty);
                            }
                        }
                        Some(RosName::ServiceRequest(s)) => {
                            let ty = names::service_type_from_dds(&e.dds_type);
                            // A server reads requests; a client writes them.
                            if is_writer {
                                ni.service_clients.entry(s.clone()).or_default().insert(ty);
                                if let Some(a) = s.strip_suffix("/_action/send_goal") {
                                    ni.action_clients.entry(a.to_string()).or_default().insert(action_type_from_send_goal(&e.dds_type));
                                }
                            } else {
                                ni.service_servers.entry(s.clone()).or_default().insert(ty);
                                if let Some(a) = s.strip_suffix("/_action/send_goal") {
                                    ni.action_servers.entry(a.to_string()).or_default().insert(action_type_from_send_goal(&e.dds_type));
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
        Some(ni)
    }

    pub fn topic_endpoints(&self, topic: &str, kind: Kind) -> Vec<&Endpoint> {
        let dds = names::topic_to_dds(topic);
        self.endpoints.iter().filter(|e| e.dds_topic == dds && e.kind == kind).collect()
    }

    pub fn service_servers(&self, service: &str) -> Vec<&Endpoint> {
        let dds = names::service_request_dds(service);
        self.endpoints.iter().filter(|e| e.dds_topic == dds && e.kind == Kind::Reader).collect()
    }

    /// Topic type(s) for a ROS topic name.
    pub fn topic_types(&self, topic: &str) -> BTreeSet<String> {
        self.topics(true).remove(topic).unwrap_or_default()
    }
}
