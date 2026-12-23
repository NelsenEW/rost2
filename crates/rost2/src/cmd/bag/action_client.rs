//! `ros2 bag play --send-actions-as-client`: replay the recorded requests of
//! an action as a client (rosbag2_transport's PlayerActionClient). Goals get
//! new ids; cancel and result requests wait until their goal is accepted.

use crate::backend::{Client, PendingCall};
use crate::ctx::{Ctx, random_bytes};
use anyhow::Result;
use rost2_bag::action::Interface;
use rost2_bag::log;
use std::collections::{HashMap, HashSet};
use std::time::Duration;

type GoalId = [u8; 16];

const LOGGER: &str = "rosbag2_player";
/// CDR encapsulation header (little endian); every action service request
/// starts with the goal id right after it.
const CDR_LE: [u8; 4] = [0, 1, 0, 0];
const GOAL_ID: std::ops::Range<usize> = 4..20;

struct Goal {
    /// Id this client gave the goal.
    id: GoalId,
    accepted: bool,
}

pub struct ActionReplayer {
    pub action: String,
    send_goal: Client,
    cancel_goal: Client,
    get_result: Client,
    ready: bool,
    /// By recorded goal id.
    goals: HashMap<GoalId, Goal>,
    sent: Vec<(GoalId, PendingCall)>,
    results: Vec<(GoalId, PendingCall)>,
    cancel_later: HashSet<GoalId>,
    result_later: HashSet<GoalId>,
}

fn goal_request(id: &GoalId, tail: &[u8]) -> Vec<u8> {
    [&CDR_LE[..], id, tail].concat()
}

impl ActionReplayer {
    pub fn new(ctx: &Ctx, action: &str, action_type: &str) -> Result<ActionReplayer> {
        let client = |i: Interface, ty: &str| ctx.service_client(&format!("{action}/_action/{}", i.name()), ty);
        Ok(ActionReplayer {
            action: action.to_string(),
            send_goal: client(Interface::SendGoal, &format!("{action_type}_SendGoal"))?,
            cancel_goal: client(Interface::CancelGoal, "action_msgs/srv/CancelGoal")?,
            get_result: client(Interface::GetResult, &format!("{action_type}_GetResult"))?,
            ready: false,
            goals: HashMap::new(),
            sent: vec![],
            results: vec![],
            cancel_later: HashSet::new(),
            result_later: HashSet::new(),
        })
    }

    pub fn wait_ready(&mut self, ctx: &Ctx, timeout: Duration) -> bool {
        if !self.ready {
            let end = std::time::Instant::now() + timeout;
            self.ready = [&mut self.send_goal, &mut self.cancel_goal, &mut self.get_result]
                .into_iter()
                .all(|c| c.wait_for_service(ctx, Some(end.saturating_duration_since(std::time::Instant::now()))).unwrap_or(false));
        }
        self.ready
    }

    /// Replay one recorded request (CDR of the service's request; `None` when
    /// only its metadata was recorded).
    pub fn replay(&mut self, interface: Interface, request: Option<Vec<u8>>) -> Result<()> {
        let what = match interface {
            Interface::SendGoal => "goal",
            Interface::CancelGoal => "cancel goal",
            _ => "result",
        };
        let Some(mut request) = request.filter(|r| r.len() >= GOAL_ID.end) else {
            log::warn(LOGGER, &format!("Can't send {what} request since the configuration of introspection for '{}' action was metadata !", self.action));
            return Ok(());
        };
        let recorded: GoalId = request[GOAL_ID].try_into()?;
        if interface == Interface::SendGoal {
            let id = random_bytes();
            request[GOAL_ID].copy_from_slice(&id);
            self.sent.push((recorded, self.send_goal.send(&request)?));
            self.goals.insert(recorded, Goal { id, accepted: false });
            return Ok(());
        }
        let Some(goal) = self.goals.get(&recorded) else {
            log::warn(LOGGER, &format!("Can't send {what} request before send goal request for '{}' action !", self.action));
            return Ok(());
        };
        match (interface, goal.accepted) {
            (Interface::CancelGoal, true) => self.cancel(recorded),
            (Interface::CancelGoal, false) => {
                self.cancel_later.insert(recorded);
                Ok(())
            }
            (_, true) => self.request_result(recorded),
            (_, false) => {
                self.result_later.insert(recorded);
                Ok(())
            }
        }
    }

    fn cancel(&mut self, recorded: GoalId) -> Result<()> {
        if let Some(g) = self.goals.get(&recorded) {
            // goal_info: the id and a zero stamp, i.e. exactly this goal
            self.cancel_goal.send(&goal_request(&g.id, &[0; 8]))?;
        }
        Ok(())
    }

    fn request_result(&mut self, recorded: GoalId) -> Result<()> {
        if let Some(g) = self.goals.get(&recorded) {
            let pending = self.get_result.send(&goal_request(&g.id, &[]))?;
            self.results.push((recorded, pending));
        }
        Ok(())
    }

    /// Handle the server's replies that have arrived.
    pub fn poll(&mut self) -> Result<()> {
        for (recorded, pending) in std::mem::take(&mut self.sent) {
            let Some(reply) = self.send_goal.try_reply(&pending)? else {
                self.sent.push((recorded, pending));
                continue;
            };
            // SendGoal_Response: `bool accepted` comes first
            if reply.get(4).is_none_or(|a| *a == 0) {
                self.goals.remove(&recorded);
                self.cancel_later.remove(&recorded);
                self.result_later.remove(&recorded);
                continue;
            }
            if let Some(g) = self.goals.get_mut(&recorded) {
                g.accepted = true;
            }
            if self.result_later.remove(&recorded) {
                self.request_result(recorded)?;
            }
            if self.cancel_later.remove(&recorded) {
                self.cancel(recorded)?;
            }
        }
        for (recorded, pending) in std::mem::take(&mut self.results) {
            match self.get_result.try_reply(&pending)? {
                Some(_) => drop(self.goals.remove(&recorded)),
                None => self.results.push((recorded, pending)),
            }
        }
        Ok(())
    }

    /// Wait (bounded) until the servers have every request.
    pub fn flush(&self) {
        [&self.send_goal, &self.cancel_goal, &self.get_result].into_iter().for_each(Client::flush);
    }

    /// Goals the server has not answered yet.
    pub fn unanswered(&self) -> bool {
        !self.sent.is_empty()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn requests_start_with_the_goal_id() {
        let r = goal_request(&[7; 16], &[0; 8]);
        assert_eq!((r.len(), &r[GOAL_ID]), (28, &[7u8; 16][..]));
    }
}
