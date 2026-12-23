//! `ros2 topic delay`: age of messages (now − header.stamp), per second.

use crate::StrategyArgs;
use crate::ctx::{Ctx, println};
use crate::defaults;
use anyhow::{Result, anyhow, bail};
use clap::Args;
use rost2_core::cdr;
use rost2_dds::names;
use rost2_dds::timing;
use std::collections::VecDeque;
use std::time::Instant;

const NANOS_PER_SEC: f64 = 1e9;

#[derive(Args)]
pub struct DelayArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[command(flatten)]
    q: crate::cmd::topic::QosFlags,
    /// window size, in # of messages, for calculating rate
    #[arg(long, short = 'w', default_value_t = defaults::DELAY_WINDOW)]
    window: usize,
    /// Name of the ROS topic to listen to (e.g. '/chatter')
    topic: String,
}

fn stamp_nanos(msg: &rost2_core::Struct) -> Option<i128> {
    let header = msg.get("header")?.as_struct()?;
    let stamp = header.get("stamp")?.as_struct()?;
    let sec = stamp.get("sec")?.as_i128()?;
    let nsec = stamp.get("nanosec")?.as_i128()?;
    Some(sec * NANOS_PER_SEC as i128 + nsec)
}

pub fn delay(ctx: &Ctx, a: DelayArgs) -> Result<i32> {
    let topic = names::expand(&a.topic);
    // choose_qos looks at the publishers before the type is waited for
    let qos = crate::cmd::topic::subscription_qos(ctx, &a.s, &a.q, &topic)?;
    let ty = crate::cmd::topic::resolve_topic_type(ctx, &a.s, &topic, None, true)?;
    let schema = crate::remote_types::schema_for_topic(ctx, &a.s.graph_opts(), &topic, &ty)?;
    if schema.field("header").is_none() {
        bail!("msg does not have header");
    }
    let mut sub = ctx.subscribe(&topic, &schema.full_name, &qos)?;
    let mut clock = super::ros_clock::RosClock::new(ctx, a.s.use_sim_time)?;
    let mut delays: VecDeque<i128> = VecDeque::new();
    let mut msg_t0: Option<i128> = None;
    let mut new_since_print = false;
    let mut last_print = Instant::now();
    loop {
        while let Some(sample) = sub.try_next() {
            let msg = cdr::decode(&schema, &sample.data).map_err(|e| anyhow!("{e}"))?;
            let Some(stamp) = stamp_nanos(&msg) else { continue };
            let now = clock.now();
            if now == 0 {
                // sim time without /clock yet, or a time reset
                if !delays.is_empty() {
                    println("time has reset, resetting counters");
                    delays.clear();
                }
                continue;
            }
            // Like ros2cli, the first message (or time going backwards) only
            // starts the measurement.
            if msg_t0.is_none_or(|t0| t0 > now) {
                msg_t0 = Some(now);
                delays.clear();
                continue;
            }
            delays.push_back(now - stamp);
            if delays.len() > a.window {
                delays.pop_front();
            }
            new_since_print = true;
        }
        if last_print.elapsed() >= timing::REPORT_PERIOD {
            last_print = Instant::now();
            if !delays.is_empty() {
                if !new_since_print {
                    println("no new messages");
                } else {
                    let n = delays.len() as f64;
                    let mean = delays.iter().map(|d| *d as f64).sum::<f64>() / n;
                    let std = (delays.iter().map(|d| (*d as f64 - mean).powi(2)).sum::<f64>() / n).sqrt();
                    let min = *delays.iter().min().unwrap() as f64;
                    let max = *delays.iter().max().unwrap() as f64;
                    println(&format!(
                        "average delay: {:.3}\n\tmin: {:.3}s max: {:.3}s std dev: {:.5}s window: {}",
                        mean / NANOS_PER_SEC,
                        min / NANOS_PER_SEC,
                        max / NANOS_PER_SEC,
                        std / NANOS_PER_SEC,
                        delays.len()
                    ));
                    new_since_print = false;
                }
            }
        }
        std::thread::sleep(timing::HZ_POLL);
    }
}

