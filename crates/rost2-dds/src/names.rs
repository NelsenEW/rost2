//! ROS 2 ⇄ DDS topic name mangling
//! (<https://design.ros2.org/articles/topic_and_service_names.html>).

/// What a DDS topic name means in ROS terms.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RosName {
    Topic(String),
    ServiceRequest(String),
    ServiceReply(String),
}

/// Demangle a DDS topic name (`rt/chatter` → `/chatter`).
pub fn demangle(dds: &str) -> Option<RosName> {
    if let Some(t) = dds.strip_prefix("rt/") {
        return Some(RosName::Topic(format!("/{t}")));
    }
    if let Some(t) = dds.strip_prefix("rq/") {
        return t.strip_suffix("Request").map(|s| RosName::ServiceRequest(format!("/{s}")));
    }
    if let Some(t) = dds.strip_prefix("rr/") {
        return t.strip_suffix("Reply").map(|s| RosName::ServiceReply(format!("/{s}")));
    }
    None
}

pub fn topic_to_dds(ros: &str) -> String {
    format!("rt{}", ensure_abs(ros))
}

pub fn service_request_dds(ros: &str) -> String {
    format!("rq{}Request", ensure_abs(ros))
}

pub fn service_reply_dds(ros: &str) -> String {
    format!("rr{}Reply", ensure_abs(ros))
}

/// Make a name absolute (`chatter` → `/chatter`).
pub fn ensure_abs(name: &str) -> String {
    if name.starts_with('/') { name.to_string() } else { format!("/{name}") }
}

/// Expand a user-given topic/service name the way rcl does for a node in the
/// root namespace: relative names become absolute, `~` is not supported.
pub fn expand(name: &str) -> String {
    let n = name.trim();
    let n = n.trim_end_matches('/');
    if n.is_empty() { "/".into() } else { ensure_abs(n) }
}

/// Hidden names have a token starting with an underscore (`/_action/...`).
pub fn is_hidden(name: &str) -> bool {
    name.split('/').any(|t| t.starts_with('_'))
}

/// Fully-qualified node name from namespace + name.
pub fn node_fqn(namespace: &str, name: &str) -> String {
    if namespace.ends_with('/') { format!("{namespace}{name}") } else { format!("{namespace}/{name}") }
}

/// Split a fully qualified node name into (namespace, name).
pub fn split_fqn(fqn: &str) -> (String, String) {
    let fqn = ensure_abs(fqn);
    match fqn.rfind('/') {
        Some(0) => ("/".into(), fqn[1..].into()),
        Some(i) => (fqn[..i].into(), fqn[i + 1..].into()),
        None => ("/".into(), fqn),
    }
}

/// Convert a DDS service request/reply type to the ROS service type:
/// `example_interfaces::srv::dds_::AddTwoInts_Request_` → `example_interfaces/srv/AddTwoInts`.
pub fn service_type_from_dds(dds_type: &str) -> String {
    let ros = rost2_core::idl::dds_to_ros_type(dds_type);
    ros.strip_suffix("_Request")
        .or_else(|| ros.strip_suffix("_Response"))
        .unwrap_or(&ros)
        .to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mangling() {
        assert_eq!(demangle("rt/chatter"), Some(RosName::Topic("/chatter".into())));
        assert_eq!(demangle("rq/add_two_intsRequest"), Some(RosName::ServiceRequest("/add_two_ints".into())));
        assert_eq!(demangle("rr/a/b/_action/send_goalReply"), Some(RosName::ServiceReply("/a/b/_action/send_goal".into())));
        assert_eq!(demangle("ros_discovery_info"), None);
        assert_eq!(topic_to_dds("/chatter"), "rt/chatter");
        assert_eq!(service_request_dds("/add_two_ints"), "rq/add_two_intsRequest");
        assert!(is_hidden("/fib/_action/status"));
        assert_eq!(split_fqn("/ns/talker"), ("/ns".into(), "talker".into()));
        assert_eq!(split_fqn("/talker"), ("/".into(), "talker".into()));
        assert_eq!(service_type_from_dds("example_interfaces::srv::dds_::AddTwoInts_Request_"), "example_interfaces/srv/AddTwoInts");
    }
}
