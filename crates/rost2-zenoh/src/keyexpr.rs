//! rmw_zenoh_cpp key expressions: data keys and liveliness (graph) tokens.
//!
//! Adapted from ros2-client 0.12.1 `zenoh_backend/keyexpr.rs` (Apache-2.0)
//! and checked against rmw_zenoh_cpp 0.2.x (ROS 2 Jazzy) `liveliness_utils.cpp`.
//!
//! * Data key (topic or service): `<domain>/<name without leading/trailing '/'>/<dds type>/<RIHS01 hash>`.
//! * Liveliness token:
//!   `@ros2_lv/<domain>/<zid>/<node id>/<entity id>/<kind>/<enclave>/<namespace>/<node>`
//!   and, for entities other than nodes, `/<name>/<dds type>/<hash>/<qos>`.
//!   Names inside a token have every `/` replaced by `%`; an empty name is `%`.

/// Admin space prefix of all rmw_zenoh liveliness tokens (`rmw_zenoh_cpp`
/// `liveliness_utils.cpp`: `ADMIN_SPACE = "@ros2_lv"`).
pub const ADMIN_SPACE: &str = "@ros2_lv";

/// Replacement for `/` inside one liveliness key chunk (`SLASH_REPLACEMENT`).
pub const SLASH_REPLACEMENT: char = '%';

/// Chunk indices of a liveliness token split on `/` (rmw_zenoh_cpp
/// `liveliness_utils.cpp`, `Entity::make`).
mod idx {
    pub const ADMIN: usize = 0;
    pub const DOMAIN: usize = 1;
    pub const ZID: usize = 2;
    pub const NODE_ID: usize = 3;
    pub const ENTITY_ID: usize = 4;
    pub const KIND: usize = 5;
    pub const ENCLAVE: usize = 6;
    pub const NAMESPACE: usize = 7;
    pub const NODE_NAME: usize = 8;
    pub const NAME: usize = 9;
    pub const TYPE: usize = 10;
    pub const HASH: usize = 11;
    pub const QOS: usize = 12;
    /// Optional.
    pub const BACKENDS: usize = 13;
    /// Number of chunks of a node token / of an entity token.
    pub const NODE_LEN: usize = NODE_NAME + 1;
    pub const ENTITY_LEN: usize = QOS + 1;
}

/// Entity kinds and their two-letter token codes (`EntityType` in rmw_zenoh_cpp).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EntityKind {
    Node,
    Publisher,
    Subscription,
    ServiceServer,
    ServiceClient,
}

impl EntityKind {
    pub fn code(self) -> &'static str {
        match self {
            EntityKind::Node => "NN",
            EntityKind::Publisher => "MP",
            EntityKind::Subscription => "MS",
            EntityKind::ServiceServer => "SS",
            EntityKind::ServiceClient => "SC",
        }
    }

    pub fn from_code(code: &str) -> Option<EntityKind> {
        Some(match code {
            "NN" => EntityKind::Node,
            "MP" => EntityKind::Publisher,
            "MS" => EntityKind::Subscription,
            "SS" => EntityKind::ServiceServer,
            "SC" => EntityKind::ServiceClient,
            _ => return None,
        })
    }
}

/// Zenoh key-expression wildcard for exactly one chunk.
pub const ANY_CHUNK: &str = "*";

pub fn mangle(name: &str) -> String {
    if name.is_empty() { SLASH_REPLACEMENT.to_string() } else { name.replace('/', &SLASH_REPLACEMENT.to_string()) }
}

pub fn demangle(chunk: &str) -> String {
    chunk.replace(SLASH_REPLACEMENT, "/")
}

/// Key expression carrying a topic's samples or a service's queries.
pub fn data_keyexpr(domain: u16, ros_name: &str, dds_type: &str, type_hash: &str) -> String {
    format!("{domain}/{}/{dds_type}/{type_hash}", ros_name.trim_matches('/'))
}

/// Key expression matching every liveliness token of a domain.
pub fn graph_keyexpr(domain: u16) -> String {
    format!("{ADMIN_SPACE}/{domain}/**")
}

/// Identity of the node owning a token.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NodeIds<'a> {
    pub zid: &'a str,
    pub node_id: u64,
    pub enclave: &'a str,
    pub namespace: &'a str,
    pub name: &'a str,
}

fn token_prefix(domain: u16, n: &NodeIds, entity_id: u64, kind: EntityKind) -> String {
    format!(
        "{ADMIN_SPACE}/{domain}/{zid}/{nid}/{entity_id}/{kind}/{enclave}/{ns}/{name}",
        zid = n.zid,
        nid = n.node_id,
        kind = kind.code(),
        enclave = mangle(n.enclave),
        ns = mangle(n.namespace),
        name = mangle(n.name),
    )
}

/// A node's own token uses its node id as the entity id.
pub fn node_token(domain: u16, n: &NodeIds) -> String {
    token_prefix(domain, n, n.node_id, EntityKind::Node)
}

/// Topic/service endpoint of a token.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Topic {
    pub name: String,
    pub dds_type: String,
    pub type_hash: String,
    pub qos: String,
    /// The endpoint uses the byte-buffer channels Lyrical added for types
    /// with `uint8[]` data (`rosidl::Buffer`).
    pub buffers: bool,
}

/// Token chunk of an endpoint with buffer channels that only knows CPU memory.
const CPU_BACKEND: &str = "backends:cpu:";

pub fn entity_token(domain: u16, n: &NodeIds, entity_id: u64, kind: EntityKind, t: &Topic) -> String {
    let mut token = format!("{}/{}/{}/{}/{}", token_prefix(domain, n, entity_id, kind), mangle(&t.name), t.dds_type, t.type_hash, t.qos);
    if t.buffers {
        token.push('/');
        token.push_str(CPU_BACKEND);
    }
    token
}

/// A parsed liveliness token.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Token {
    pub domain: u16,
    pub zid: String,
    pub node_id: u64,
    pub entity_id: u64,
    pub kind: EntityKind,
    pub enclave: String,
    pub namespace: String,
    pub node_name: String,
    /// `None` for node tokens.
    pub topic: Option<Topic>,
}

pub fn parse_token(key: &str) -> Option<Token> {
    let p: Vec<&str> = key.split('/').collect();
    if p.len() < idx::NODE_LEN || p[idx::ADMIN] != ADMIN_SPACE {
        return None;
    }
    let kind = EntityKind::from_code(p[idx::KIND])?;
    let topic = if kind == EntityKind::Node {
        None
    } else {
        if p.len() < idx::ENTITY_LEN {
            return None;
        }
        Some(Topic {
            name: demangle(p[idx::NAME]),
            dds_type: p[idx::TYPE].to_string(),
            type_hash: p[idx::HASH].to_string(),
            qos: p[idx::QOS].to_string(),
            buffers: p.get(idx::BACKENDS).is_some_and(|b| b.starts_with("backends:")),
        })
    };
    Some(Token {
        domain: p[idx::DOMAIN].parse().ok()?,
        zid: p[idx::ZID].to_string(),
        node_id: p[idx::NODE_ID].parse().ok()?,
        entity_id: p[idx::ENTITY_ID].parse().ok()?,
        kind,
        enclave: demangle(p[idx::ENCLAVE]),
        namespace: demangle(p[idx::NAMESPACE]),
        node_name: demangle(p[idx::NODE_NAME]),
        topic,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    const STRING_HASH: &str = "RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18";
    const ZID: &str = "aac3178e146ba6f1fc6e6a4085e77f21";

    fn ids<'a>(ns: &'a str, name: &'a str, nid: u64) -> NodeIds<'a> {
        NodeIds { zid: ZID, node_id: nid, enclave: "", namespace: ns, name }
    }

    #[test]
    fn data_keys() {
        assert_eq!(
            data_keyexpr(0, "/robot1/chatter", "std_msgs::msg::dds_::String_", STRING_HASH),
            format!("0/robot1/chatter/std_msgs::msg::dds_::String_/{STRING_HASH}")
        );
    }

    #[test]
    fn mangling() {
        assert_eq!(mangle(""), "%");
        assert_eq!(mangle("/"), "%");
        assert_eq!(mangle("/robot1/chatter"), "%robot1%chatter");
        assert_eq!(demangle("%robot1%chatter"), "/robot1/chatter");
    }

    #[test]
    fn tokens_roundtrip() {
        let n = ids("/", "listener", 0);
        assert_eq!(node_token(0, &n), format!("@ros2_lv/0/{ZID}/0/0/NN/%/%/listener"));
        let t = Topic {
            name: "/chatter".into(),
            dds_type: "std_msgs::msg::dds_::String_".into(),
            type_hash: STRING_HASH.into(),
            qos: "::,10:,:,:,,".into(),
            buffers: false,
        };
        let key = entity_token(0, &n, 10, EntityKind::Subscription, &t);
        assert_eq!(key, format!("@ros2_lv/0/{ZID}/0/10/MS/%/%/listener/%chatter/std_msgs::msg::dds_::String_/{STRING_HASH}/::,10:,:,:,,"));
        let p = parse_token(&key).unwrap();
        assert_eq!((p.kind, p.entity_id, p.namespace.as_str(), p.node_name.as_str()), (EntityKind::Subscription, 10, "/", "listener"));
        assert_eq!(p.topic.as_ref(), Some(&t));
        let with_buffers = Topic { buffers: true, ..t };
        let key = entity_token(0, &n, 10, EntityKind::Subscription, &with_buffers);
        assert!(key.ends_with("/::,10:,:,:,,/backends:cpu:"));
        assert_eq!(parse_token(&key).unwrap().topic, Some(with_buffers));
        let p = parse_token(&node_token(3, &ids("/robot1", "talker", 7))).unwrap();
        assert_eq!((p.domain, p.kind, p.node_id, p.namespace.as_str(), p.topic), (3, EntityKind::Node, 7, "/robot1", None));
        assert_eq!(parse_token("@ros2_lv/0/x"), None);
    }
}
