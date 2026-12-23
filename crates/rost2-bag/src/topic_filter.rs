//! `rosbag2_transport::TopicFilter`: which discovered (or bag) topics a
//! recorder / converter takes, from `RecordOptions`.

use crate::{action, service_event};
use regex::Regex;
use std::cell::Cell;

/// The topic-selection part of `rosbag2_transport::RecordOptions`.
#[derive(Debug, Clone, Default)]
pub struct RecordFilter {
    pub all_topics: bool,
    pub all_services: bool,
    pub all_actions: bool,
    pub topics: Vec<String>,
    pub topic_types: Vec<String>,
    /// Service event topic names (`<service>/_service_event`).
    pub services: Vec<String>,
    /// Interface topic names of the selected actions.
    pub action_interfaces: Vec<String>,
    /// `--static-topics-path`: names recorded whether published or not.
    pub static_topics: Vec<String>,
    pub exclude_topics: Vec<String>,
    pub exclude_topic_types: Vec<String>,
    /// Service event topic names.
    pub exclude_service_events: Vec<String>,
    /// Interface topic names.
    pub exclude_action_interfaces: Vec<String>,
    pub regex: String,
    pub exclude_regex: String,
    pub include_hidden_topics: bool,
    pub include_unpublished_topics: bool,
    pub ignore_leaf_topics: bool,
}

/// `rclpy`'s hidden-name rule: any token starting with `_`.
pub fn topic_is_hidden(name: &str) -> bool {
    name.split('/').filter(|t| !t.is_empty()).any(|t| t.starts_with('_'))
}

/// Graph queries the filter needs (absent for `bag convert`).
pub trait GraphView {
    fn has_publishers(&self, topic: &str) -> bool;
    fn has_subscriptions(&self, topic: &str) -> bool;
}

pub struct TopicFilter {
    pub opts: RecordFilter,
    include: Option<Regex>,
    exclude: Option<Regex>,
    warned_hidden: Cell<bool>,
}

impl TopicFilter {
    pub fn new(opts: RecordFilter) -> Result<TopicFilter, regex::Error> {
        let include = (!opts.regex.is_empty()).then(|| Regex::new(&opts.regex)).transpose()?;
        let exclude = (!opts.exclude_regex.is_empty()).then(|| Regex::new(&opts.exclude_regex)).transpose()?;
        Ok(TopicFilter { opts, include, exclude, warned_hidden: Cell::new(false) })
    }

    /// Hidden and `--include-hidden-topics` not given (warns once).
    fn hidden(&self, name: &str) -> bool {
        let hidden = !self.opts.include_hidden_topics && topic_is_hidden(name);
        if hidden && !self.warned_hidden.replace(true) {
            crate::log::warn("rosbag2_transport", "Hidden topics are not recorded. Enable them with --include-hidden-topics");
        }
        hidden
    }

    /// `take_topic` for a topic with exactly one type.
    pub fn take(&self, name: &str, ty: &str, graph: Option<&dyn GraphView>, type_known: &dyn Fn(&str) -> bool) -> bool {
        let o = &self.opts;
        let in_list = |l: &[String], x: &str| l.iter().any(|t| t == x);
        let is_static = in_list(&o.static_topics, name);
        if let Some((action, _)) = action::parse_topic(name, ty) {
            let whole_action = o.all_actions
                || is_static
                || in_list(&o.action_interfaces, name)
                || self.include.as_ref().is_some_and(|re| re.is_match(&action));
            if !whole_action {
                // `--topics` can name a single interface topic; the rules for
                // plain topics then apply to it.
                if !in_list(&o.topics, name) || self.hidden(name) || in_list(&o.exclude_topics, name) || self.exclude.as_ref().is_some_and(|re| re.is_match(name)) {
                    return false;
                }
            }
            if in_list(&o.exclude_action_interfaces, name) || self.exclude.as_ref().is_some_and(|re| re.is_match(&action)) {
                return false;
            }
        } else if !service_event::is_service_event_topic(name, ty) {
            if !o.all_topics && o.topics.is_empty() && o.static_topics.is_empty() && o.topic_types.is_empty() && o.regex.is_empty() && !o.include_hidden_topics {
                return false;
            }
            if !o.all_topics && !is_static && !in_list(&o.topics, name) && !in_list(&o.topic_types, ty) {
                match &self.include {
                    Some(re) if re.is_match(name) => {}
                    _ => return false,
                }
            }
            if in_list(&o.exclude_topic_types, ty) || in_list(&o.exclude_topics, name) {
                return false;
            }
            if self.exclude.as_ref().is_some_and(|re| re.is_match(name)) {
                return false;
            }
            if self.hidden(name) {
                return false;
            }
        } else {
            if !o.all_services && o.services.is_empty() && o.static_topics.is_empty() && o.regex.is_empty() {
                return false;
            }
            let service = service_event::service_name(name);
            if !o.all_services && !is_static && !in_list(&o.services, name) {
                match &self.include {
                    Some(re) if re.is_match(&service) => {}
                    _ => return false,
                }
            }
            if in_list(&o.exclude_service_events, name) {
                return false;
            }
            if self.exclude.as_ref().is_some_and(|re| re.is_match(&service)) {
                return false;
            }
        }
        if !type_known(ty) {
            return false;
        }
        if let Some(g) = graph {
            if !is_static && !o.include_unpublished_topics && !g.has_publishers(name) {
                return false;
            }
            if o.ignore_leaf_topics && !g.has_subscriptions(name) {
                return false;
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn known(_: &str) -> bool {
        true
    }

    #[test]
    fn actions() {
        let (status, ty) = ("/fib/_action/status", "action_msgs/msg/GoalStatusArray");
        let take = |o: RecordFilter| TopicFilter::new(o).unwrap().take(status, ty, None, &known);
        let fib = action::interface_topics(&["/fib".into()]);
        assert!(take(RecordFilter { all_actions: true, ..Default::default() }));
        assert!(!take(RecordFilter { all_topics: true, all_services: true, ..Default::default() }));
        assert!(take(RecordFilter { action_interfaces: fib.clone(), ..Default::default() }));
        assert!(!take(RecordFilter { all_actions: true, exclude_action_interfaces: fib, ..Default::default() }));
        assert!(take(RecordFilter { regex: "^/fib$".into(), ..Default::default() }));
        let one = RecordFilter { topics: vec![status.into()], ..Default::default() };
        assert!(!take(one.clone()));
        assert!(take(RecordFilter { include_hidden_topics: true, ..one }));
    }

    #[test]
    fn selection() {
        let f = TopicFilter::new(RecordFilter { all_topics: true, exclude_topics: vec!["/b".into()], ..Default::default() }).unwrap();
        assert!(f.take("/a", "std_msgs/msg/String", None, &known));
        assert!(!f.take("/b", "std_msgs/msg/String", None, &known));
        assert!(!f.take("/_hidden", "std_msgs/msg/String", None, &known));
        assert!(!f.take("/s/_service_event", "a/srv/B_Event", None, &known));
        let f = TopicFilter::new(RecordFilter { regex: "ch".into(), ..Default::default() }).unwrap();
        assert!(f.take("/chatter", "std_msgs/msg/String", None, &known));
        assert!(!f.take("/other", "std_msgs/msg/String", None, &known));
        assert!(f.take("/chk/_service_event", "a/srv/B_Event", None, &known));
    }
}
