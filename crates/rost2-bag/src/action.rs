//! Action interfaces in bags (`<action>/_action/...`), as
//! `rosbag2_cpp::action_utils`: three service event topics, feedback, status.

use crate::service_event::SERVICE_EVENT_SUFFIX;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Interface {
    SendGoal,
    CancelGoal,
    GetResult,
    Feedback,
    Status,
}

impl Interface {
    pub const ALL: [Interface; 5] = [Interface::SendGoal, Interface::CancelGoal, Interface::GetResult, Interface::Feedback, Interface::Status];

    /// Name below `<action>/_action/`.
    pub fn name(self) -> &'static str {
        match self {
            Interface::SendGoal => "send_goal",
            Interface::CancelGoal => "cancel_goal",
            Interface::GetResult => "get_result",
            Interface::Feedback => "feedback",
            Interface::Status => "status",
        }
    }

    pub fn is_service(self) -> bool {
        !matches!(self, Interface::Feedback | Interface::Status)
    }

    pub fn topic(self, action: &str) -> String {
        format!("{action}/_action/{}{}", self.name(), if self.is_service() { SERVICE_EVENT_SUFFIX } else { "" })
    }

    fn accepts(self, ty: &str) -> bool {
        // regexes of rosbag2: ".+/action/.+SendGoal_Event$" etc.
        let action_part = |suffix: &str| ty.strip_suffix(suffix).and_then(|b| b.split_once("/action/")).is_some_and(|(p, n)| !p.is_empty() && !n.is_empty());
        match self {
            Interface::SendGoal => action_part("SendGoal_Event"),
            Interface::GetResult => action_part("GetResult_Event"),
            Interface::Feedback => action_part("_FeedbackMessage"),
            Interface::CancelGoal => ty == "action_msgs/srv/CancelGoal_Event",
            Interface::Status => ty == "action_msgs/msg/GoalStatusArray",
        }
    }
}

/// The action and interface of a topic, if it belongs to an action.
pub fn parse_topic(topic: &str, ty: &str) -> Option<(String, Interface)> {
    Interface::ALL.into_iter().find_map(|i| {
        let action = topic.strip_suffix(i.topic("").as_str())?;
        (!action.is_empty() && i.accepts(ty)).then(|| (action.to_string(), i))
    })
}

/// `get_action_type_for_info`: empty for the cancel and status interfaces,
/// whose types do not name the action.
pub fn action_type(ty: &str) -> &str {
    ["_SendGoal_Event", "_GetResult_Event", "_FeedbackMessage"].iter().find_map(|s| ty.strip_suffix(s)).filter(|t| t.contains("/action/")).unwrap_or("")
}

/// All interface topics of the given actions.
pub fn interface_topics(actions: &[String]) -> Vec<String> {
    actions.iter().filter(|a| !a.is_empty()).flat_map(|a| Interface::ALL.map(|i| i.topic(a))).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn topics_and_types() {
        let p = |t: &str, ty: &str| parse_topic(t, ty);
        assert_eq!(p("/fib/_action/send_goal/_service_event", "a/action/Fib_SendGoal_Event"), Some(("/fib".into(), Interface::SendGoal)));
        assert_eq!(p("/fib/_action/cancel_goal/_service_event", "action_msgs/srv/CancelGoal_Event"), Some(("/fib".into(), Interface::CancelGoal)));
        assert_eq!(p("/ns/fib/_action/feedback", "a/action/Fib_FeedbackMessage"), Some(("/ns/fib".into(), Interface::Feedback)));
        assert_eq!(p("/fib/_action/status", "std_msgs/msg/String"), None);
        assert_eq!(p("/_action/status", "action_msgs/msg/GoalStatusArray"), None);
        assert_eq!(action_type("a/action/Fib_GetResult_Event"), "a/action/Fib");
        assert_eq!(action_type("action_msgs/msg/GoalStatusArray"), "");
        assert_eq!(interface_topics(&["/f".into()]).len(), 5);
    }
}
