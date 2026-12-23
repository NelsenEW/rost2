//! `ros2 action send_goal`: drives the action protocol directly over its
//! three services (`_action/send_goal`, `_action/get_result`,
//! `_action/cancel_goal`) and the `_action/feedback` topic.

use crate::backend::Rmw;
use crate::ctx::{Ctx, print, println};
use anyhow::{Result, anyhow, bail};
use clap::Args;
use rost2_core::cdr;
use rost2_core::format::{self, Options};
use rost2_core::idl::{InterfaceKind, InterfaceName};
use rost2_core::input::{InputOptions, message_from_yaml_str};
use rost2_core::value::{Array, Struct, Value};
use rost2_dds::names;
use rost2_dds::qos::{Qos, Rel};
use rost2_dds::timing;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

/// `unique_identifier_msgs/UUID` length.
const UUID_LEN: usize = 16;

#[derive(Args)]
pub struct SendGoalArgs {
    /// Echo feedback messages for the goal
    #[arg(short = 'f', long)]
    feedback: bool,
    /// Wait for N seconds until server becomes available and goal is completed (default waits indefinitely)
    #[arg(short = 't', long, value_name = "N")]
    timeout: Option<u64>,
    /// Read goal from standard input
    #[arg(long, conflicts_with = "goal")]
    stdin: bool,
    /// Name of the ROS action (e.g. '/fibonacci')
    action_name: String,
    /// Type of the ROS action (e.g. 'example_interfaces/action/Fibonacci')
    action_type: String,
    /// Goal request values in YAML format (e.g. '{order: 10}')
    goal: Option<String>,
}

fn uuid_of(v: Option<&Value>) -> Option<Vec<u8>> {
    match v?.as_struct()?.get("uuid")? {
        Value::Array(Array::U8(b)) => Some(b.clone()),
        _ => None,
    }
}

/// QoS of our feedback subscription. rclpy uses `QoSProfile(depth=10)`
/// (rclpy/action/client.py, `ActionClient.__init__` feedback_sub_qos_profile),
/// i.e. reliable, which is what we use (and advertise) on Zenoh.
///
/// On DDS the reader is best effort: a vendored RustDDS reliable reader
/// withholds every sample from a writer until that writer's first HEARTBEAT,
/// and a Fast DDS feedback writer that already sent feedback for earlier
/// goals can take up to its heartbeat period (3 s) to send one, so a short
/// goal's feedback was never printed (compare.sh send_goal_fb, reproduced
/// with the reliable reader in 1 of 5 runs). Best effort is compatible with
/// the server's reliable writer and delivers immediately.
fn feedback_qos(rmw: &Rmw) -> Qos {
    match rmw {
        Rmw::Dds => Qos { reliability: Rel::BestEffort, ..Qos::default() },
        #[cfg(feature = "zenoh")]
        Rmw::Zenoh => Qos::default(),
    }
}

fn yaml_of(s: &Struct) -> String {
    format::to_yaml(s, &Options::default(), false)
}

pub fn send_goal(ctx: &Ctx, a: SendGoalArgs) -> Result<i32> {
    let n = InterfaceName::parse(&a.action_type)
        .filter(|n| n.kind == InterfaceKind::Action)
        .ok_or_else(|| anyhow!("The passed action type is invalid"))?;
    let base = n.full();
    let reg = ctx.registry();
    let goal_schema = reg.resolve(&format!("{base}_Goal")).map_err(|_| anyhow!("The passed action type is invalid"))?;
    let goal_text = if a.stdin { crate::ctx::read_stdin()? } else { a.goal.clone().unwrap_or_else(|| "{}".into()) };
    let goal = message_from_yaml_str(&goal_schema, &goal_text, &InputOptions::default()).map_err(|e| anyhow!("Failed to populate message fields: {e}"))?;
    let action = names::expand(&a.action_name);
    let timeout = a.timeout.map(Duration::from_secs);
    let mut send = ctx.service_client(&format!("{action}/_action/send_goal"), &format!("{base}_SendGoal"))?;
    let mut get_result = ctx.service_client(&format!("{action}/_action/get_result"), &format!("{base}_GetResult"))?;
    let feedback_schema = reg.resolve(&format!("{base}_FeedbackMessage"))?;
    let mut feedback_sub =
        if a.feedback { Some(ctx.subscribe(&format!("{action}/_action/feedback"), &feedback_schema.full_name, &feedback_qos(&ctx.rmw))?) } else { None };

    println("Waiting for an action server to become available...");
    let wait_start = Instant::now();
    // rclpy's wait_for_server (rcl_action_server_is_available) also requires
    // the feedback subscription to have matched the server's publisher, so
    // no early feedback is lost; we only need that when printing feedback.
    let available = send.wait_for_service(ctx, timeout)?
        && feedback_sub.as_mut().is_none_or(|sub| {
            while sub.publisher_count(ctx) == 0 {
                if timeout.is_some_and(|t| wait_start.elapsed() >= t) {
                    return false;
                }
                std::thread::sleep(timing::PUB_MATCH_POLL);
            }
            true
        });
    if !available {
        println(&format!("Action server is not available after waiting {} seconds.", a.timeout.unwrap_or(0)));
        return Ok(0);
    }
    if !get_result.wait_for_service(ctx, timeout)? {
        get_result.adopt_mapping_from(&send);
    }
    // message_to_yaml() ends with '\n' and print() adds another.
    print(&format!("Sending goal:\n     {}\n", yaml_of(&goal)));

    let goal_id = crate::ctx::random_bytes::<UUID_LEN>();
    let uuid_yaml = format!("{{uuid: [{}]}}", goal_id.iter().map(|b| b.to_string()).collect::<Vec<_>>().join(", "));
    let mut req = message_from_yaml_str(&reg.resolve(&format!("{base}_SendGoal_Request"))?, &format!("{{goal_id: {uuid_yaml}}}"), &InputOptions::default())?;
    if let Some(g) = req.get_mut("goal") {
        *g = Value::Struct(goal.clone());
    }
    let Some(reply) = send.call_within(&cdr::encode(&req)?, a.timeout.map(|t| t as f64))? else {
        println(&format!("Timed out waiting for goal acceptance after {} seconds.", a.timeout.unwrap_or(0)));
        return Ok(0);
    };
    let resp = cdr::decode(&reg.resolve(&format!("{base}_SendGoal_Response"))?, &reply)?;
    if resp.get("accepted") != Some(&Value::Bool(true)) {
        println("Goal was rejected.");
        return Ok(0);
    }
    let hex: String = goal_id.iter().map(|b| format!("{b:02x}")).collect();
    println(&format!("Goal accepted with ID: {hex}\n"));

    // Ctrl-C cancels the goal (like ros2cli) instead of abandoning it; a second one gives up
    // waiting for its result.
    let interrupted = Arc::new(AtomicUsize::new(0));
    {
        let flag = interrupted.clone();
        let _ = ctrlc::set_handler(move || {
            flag.fetch_add(1, Ordering::SeqCst);
        });
    }
    let result_req = message_from_yaml_str(&reg.resolve(&format!("{base}_GetResult_Request"))?, &format!("{{goal_id: {uuid_yaml}}}"), &InputOptions::default())?;
    let pending = get_result.send(&cdr::encode(&result_req)?)?;
    let result_schema = reg.resolve(&format!("{base}_GetResult_Response"))?;
    let status_schema = reg.resolve("action_msgs/msg/GoalStatus")?;
    let start = Instant::now();
    let mut cancel_sent = false;
    loop {
        if let Some(sub) = feedback_sub.as_mut() {
            while let Some(sample) = sub.try_next() {
                if let Ok(fb) = cdr::decode(&feedback_schema, &sample.data)
                    && uuid_of(fb.get("goal_id")).as_deref() == Some(&goal_id[..])
                    && let Some(Value::Struct(inner)) = fb.get("feedback")
                {
                    print(&format!("Feedback:\n    {}\n", yaml_of(inner)));
                }
            }
        }
        if let Some(bytes) = get_result.try_reply(&pending)? {
            let res = cdr::decode(&result_schema, &bytes)?;
            let status = res.get("status").and_then(|v| v.as_i128()).unwrap_or(0);
            if let Some(Value::Struct(r)) = res.get("result") {
                print(&format!("Result:\n    {}\n", yaml_of(r)));
            }
            println(&format!("Goal finished with status: {}", status_schema.constant_name("STATUS_", status).unwrap_or("UNKNOWN")));
            return Ok(0);
        }
        let interrupts = interrupted.load(Ordering::SeqCst);
        if interrupts > 1 && cancel_sent {
            return Ok(130);
        }
        if interrupts > 0 && !cancel_sent {
            cancel_sent = true;
            println("Canceling goal...");
            cancel_goal(ctx, &action, &uuid_yaml)?;
            println("Goal canceled.");
        }
        if let Some(t) = timeout
            && start.elapsed() >= t
        {
            println(&format!("Timed out waiting for result after {} seconds.", t.as_secs()));
            return Ok(0);
        }
        std::thread::sleep(timing::SERVICE_REPLY_POLL);
    }
}

fn cancel_goal(ctx: &Ctx, action: &str, uuid_yaml: &str) -> Result<()> {
    let reg = ctx.registry();
    let req = message_from_yaml_str(
        &reg.resolve("action_msgs/srv/CancelGoal_Request")?,
        &format!("{{goal_info: {{goal_id: {uuid_yaml}}}}}"),
        &InputOptions::default(),
    )?;
    let resp = crate::cmd::service::call_once(ctx, &format!("{action}/_action/cancel_goal"), "action_msgs/srv/CancelGoal", &req, Some(timing::PARAM_SERVICE_WAIT), || {})?;
    match resp.get("goals_canceling") {
        Some(Value::Array(Array::Struct(g))) if g.len() == 1 => Ok(()),
        Some(Value::Array(Array::Struct(g))) if g.is_empty() => bail!("Failed to cancel goal"),
        _ => bail!("More than one goal canceled"),
    }
}
