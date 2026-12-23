//! The node clock of ros2cli verbs: system time, or with `-s/--use-sim-time`
//! the latest `/clock` message (rclpy `TimeSource`: 0 until one arrives).

use crate::backend::Subscription;
use crate::ctx::Ctx;
use anyhow::Result;
use rost2_core::cdr;
use rost2_core::idl::types::Schema;
use rost2_dds::qos::{Qos, Rel};
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

pub struct RosClock {
    sim: Option<(Subscription, Arc<Schema>)>,
    latest: i128,
}

pub fn system_nanos() -> i128 {
    SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_nanos() as i128
}

impl RosClock {
    pub fn new(ctx: &Ctx, use_sim_time: bool) -> Result<RosClock> {
        if !use_sim_time {
            return Ok(RosClock { sim: None, latest: 0 });
        }
        let schema = ctx.registry().resolve("rosgraph_msgs/msg/Clock")?;
        // rclpy TimeSource: depth 1, best effort
        let qos = Qos { reliability: Rel::BestEffort, depth: 1, ..Qos::default() };
        let sub = ctx.subscribe("/clock", &schema.full_name, &qos)?;
        Ok(RosClock { sim: Some((sub, schema)), latest: 0 })
    }

    /// `node.get_clock().now()` in nanoseconds.
    pub fn now(&mut self) -> i128 {
        let Some((sub, schema)) = &mut self.sim else { return system_nanos() };
        while let Some(s) = sub.try_next() {
            if let Ok(m) = cdr::decode(schema, &s.data)
                && let Some(c) = m.get("clock").and_then(|v| v.as_struct())
                && let (Some(sec), Some(ns)) =
                    (c.get("sec").and_then(|v| v.as_i128()), c.get("nanosec").and_then(|v| v.as_i128()))
            {
                self.latest = sec * 1_000_000_000 + ns;
            }
        }
        self.latest
    }
}
