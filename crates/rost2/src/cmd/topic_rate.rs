//! `ros2 topic hz` and `ros2 topic bw`: receive rate and bandwidth of one or
//! more topics, printed once per second.

use crate::StrategyArgs;
use crate::backend::Subscription;
use crate::cmd::ros_clock::RosClock;
use crate::cmd::select::interactive_select;
use crate::cmd::topic::{QosFlags, resolve_topic_type, subscription_qos};
use crate::ctx::{Ctx, print, println};
use crate::defaults;
use anyhow::{Result, anyhow, bail};
use clap::Args;
use rost2_core::cdr;
use rost2_core::idl::Schema;
use rost2_core::pyexpr::Filter;
use rost2_dds::names;
use rost2_dds::timing;
use std::collections::VecDeque;
use std::sync::Arc;
use std::time::Instant;

/// ros2topic `clear_terminal()`.
pub const CLEAR_TERMINAL: &str = "\x1b[H\x1b[2J";

#[derive(Args)]
pub struct TopicSelection {
    #[command(flatten)]
    s: StrategyArgs,
    #[command(flatten)]
    q: QosFlags,
    /// subscribe to all available topics
    #[arg(long, short = 'a')]
    all: bool,
    /// Consider hidden topics as well (a `ros2 topic` option in ros2cli)
    #[arg(long, hide = true)]
    include_hidden_topics: bool,
    /// Names of the ROS topics to listen to (e.g. '/chatter')
    topic_name: Vec<String>,
}

#[derive(Args)]
pub struct HzArgs {
    #[command(flatten)]
    t: TopicSelection,
    /// window size, in # of messages, for calculating rate
    #[arg(long, short = 'w', default_value_t = defaults::HZ_WINDOW)]
    window: usize,
    /// only measure messages matching the specified Python expression
    #[arg(long = "filter", value_name = "EXPR", allow_hyphen_values = true)]
    filter_expr: Option<String>,
    /// calculates rate using wall time
    #[arg(long)]
    wall_time: bool,
}

#[derive(Args)]
pub struct BwArgs {
    #[command(flatten)]
    t: TopicSelection,
    /// maximum window size, in # of messages, for calculating rate
    #[arg(long, short = 'w', default_value_t = defaults::BW_WINDOW)]
    window: usize,
}

/// The topics to measure; `None` when the interactive selection was left.
fn topics(ctx: &Ctx, t: &TopicSelection, verb: &str) -> Result<Option<Vec<String>>> {
    if t.all && !t.topic_name.is_empty() {
        bail!("Cannot specify both --all/-a and topic names");
    }
    if !t.topic_name.is_empty() {
        return Ok(Some(t.topic_name.clone()));
    }
    let available: Vec<String> = ctx.graph(&t.s.graph_opts())?.topics(t.include_hidden_topics).into_keys().collect();
    if t.all {
        if available.is_empty() {
            println("No topics available");
            return Ok(None);
        }
        println(&format!("Subscribing to all {} available topics...", available.len()));
        return Ok(Some(available));
    }
    if available.is_empty() {
        bail!("No topics available to select from.");
    }
    Ok(interactive_select(&available, &format!("Select topic for {verb}:")).map(|t| vec![t]))
}

fn subscribe(ctx: &Ctx, t: &TopicSelection, topic: &str) -> Result<(Subscription, String)> {
    let full = names::expand(topic);
    let ty = resolve_topic_type(ctx, &t.s, &full, None, true)?;
    let qos = subscription_qos(ctx, &t.s, &t.q, &full)?;
    Ok((ctx.subscribe(&full, &ty, &qos)?, ty))
}

/// ros2topic `_get_ascii_table`: centred headers, left-aligned columns.
fn ascii_table(header: &[&str], rows: &[Vec<String>]) -> String {
    let widths: Vec<usize> = header.iter().enumerate().map(|(i, h)| rows.iter().map(|r| r[i].len()).max().unwrap_or(0).max(h.len())).collect();
    // Python `str.center`: the odd space goes left when the width is odd
    let center = |s: &str, w: usize| {
        let pad = w - s.len();
        let left = pad / 2 + (pad & w & 1);
        format!("{}{s}{}", " ".repeat(left), " ".repeat(pad - left))
    };
    let head: Vec<String> = header.iter().zip(&widths).map(|(h, w)| center(h, *w)).collect();
    let body: Vec<String> = rows
        .iter()
        .map(|r| r.iter().zip(&widths).map(|(c, w)| format!("{c:<w$}", w = *w)).collect::<Vec<_>>().join("   "))
        .collect();
    let line = "=".repeat(widths.iter().sum::<usize>() + 3 * (header.len() - 1));
    format!("{}\n{line}\n{}\n", head.join("   "), body.join("\n"))
}

// ---- hz ----------------------------------------------------------------------

/// `ROSTopicHz` state of one topic (times in ns).
struct Rate {
    topic: String,
    sub: Subscription,
    filter: Option<(Filter, Arc<Schema>)>,
    times: VecDeque<i128>,
    t0: Option<i128>,
    tn: i128,
    printed_tn: i128,
}

/// Rate in Hz; min, max and standard deviation in seconds; window.
struct RateStats(f64, f64, f64, f64, usize);

impl Rate {
    fn receive(&mut self, clock: &mut RosClock, window: usize) -> Result<bool> {
        let mut got = false;
        while let Some(s) = self.sub.try_next() {
            got = true;
            if let Some((f, schema)) = &self.filter {
                let Ok(msg) = cdr::decode(schema, &s.data) else { continue };
                if !f.matches(&rost2_core::Value::Struct(msg), None).map_err(|e| anyhow!(e.traceback()))? {
                    continue;
                }
            }
            let now = clock.now();
            if now == 0 {
                if !self.times.is_empty() {
                    println("time has reset, resetting counters");
                    self.times.clear();
                }
                continue;
            }
            if self.t0.is_none_or(|t0| t0 > now) {
                self.t0 = Some(now);
                self.times.clear();
            } else {
                self.times.push_back(now - self.tn);
            }
            self.tn = now;
            if self.times.len() > window {
                self.times.pop_front();
            }
        }
        Ok(got)
    }

    /// `get_hz`: `None` without a new message since the last report.
    fn stats(&mut self) -> Option<RateStats> {
        if self.times.is_empty() || self.tn == self.printed_tn {
            return None;
        }
        self.printed_tn = self.tn;
        let n = self.times.len() as f64;
        let mean = self.times.iter().map(|&t| t as f64).sum::<f64>() / n;
        let std = (self.times.iter().map(|&t| (t as f64 - mean).powi(2)).sum::<f64>() / n).sqrt();
        let min = *self.times.iter().min()? as f64;
        let max = *self.times.iter().max()? as f64;
        let rate = if mean > 0.0 { 1.0 / mean } else { 0.0 };
        Some(RateStats(rate * 1e9, min * 1e-9, max * 1e-9, std * 1e-9, self.times.len()))
    }
}

pub fn hz(ctx: &Ctx, a: HzArgs) -> Result<i32> {
    let Some(names) = topics(ctx, &a.t, "hz")? else { return Ok(0) };
    let mut rates = vec![];
    for topic in &names {
        let (sub, ty) = subscribe(ctx, &a.t, topic)?;
        // `--filter`: messages are deserialized and only matching ones counted
        let filter = match &a.filter_expr {
            Some(expr) => Some((Filter::new(expr), crate::remote_types::schema_for_topic(ctx, &a.t.s.graph_opts(), &names::expand(topic), &ty)?)),
            None => None,
        };
        rates.push(Rate { topic: topic.clone(), sub, filter, times: VecDeque::new(), t0: None, tn: 0, printed_tn: 0 });
        if names.len() > 1 {
            println(&format!("Subscribed to [{topic}]"));
        }
    }
    // node clock (/clock with -s) unless --wall-time
    let mut clock = RosClock::new(ctx, a.t.s.use_sim_time && !a.wall_time)?;
    let mut last_print = Instant::now();
    loop {
        let mut got = false;
        for r in &mut rates {
            got |= r.receive(&mut clock, a.window)?;
        }
        if last_print.elapsed() >= timing::REPORT_PERIOD {
            last_print = Instant::now();
            if a.t.all {
                println(CLEAR_TERMINAL);
            }
            if let [one] = rates.as_mut_slice() {
                if let Some(RateStats(rate, min, max, std, n)) = one.stats() {
                    println(&format!("average rate: {rate:.3}\n\tmin: {min:.3}s max: {max:.3}s std dev: {std:.5}s window: {n}"));
                }
            } else {
                let rows: Vec<Vec<String>> = rates
                    .iter_mut()
                    .filter_map(|r| {
                        let RateStats(rate, min, max, std, n) = r.stats()?;
                        Some(vec![r.topic.clone(), format!("{rate:.3}"), format!("{min:.3}"), format!("{max:.3}"), format!("{std:.5}"), n.to_string()])
                    })
                    .collect();
                if !rows.is_empty() {
                    println(&ascii_table(&["topic", "rate", "min_delta", "max_delta", "std_dev", "window"], &rows));
                }
            }
        }
        if !got {
            std::thread::sleep(timing::HZ_POLL);
        }
    }
}

// ---- bw ----------------------------------------------------------------------

/// `ROSTopicBandwidth` state of one topic: (receive time in ns, size).
struct Bandwidth {
    topic: String,
    sub: Subscription,
    samples: VecDeque<(i128, usize)>,
    printed_tn: i128,
}

impl Bandwidth {
    /// `get_bw` formatted: bandwidth, window, mean, min and max.
    fn stats(&mut self, clock: &mut RosClock) -> Option<[String; 5]> {
        let n = self.samples.len();
        if n < 2 || self.samples[n - 1].0 == self.printed_tn {
            return None;
        }
        let (t0, tn) = (self.samples[0].0, clock.now());
        if tn <= t0 {
            eprintln!("WARNING: time is reset!");
            self.samples.clear();
            return None;
        }
        self.printed_tn = self.samples[n - 1].0;
        let sizes = || self.samples.iter().map(|s| s.1);
        let total = sizes().sum::<usize>() as f64;
        let rate = total / ((tn - t0) as f64 * 1e-9);
        // the unit of the bandwidth is used for the sizes too
        let unit = |b: f64| {
            if rate < 1000.0 {
                format!("{b:.0} B")
            } else if rate < 1_000_000.0 {
                format!("{:.2} KB", b / 1000.0)
            } else {
                format!("{:.2} MB", b / 1000.0 / 1000.0)
            }
        };
        Some([format!("{}/s", unit(rate)), n.to_string(), unit(total / n as f64), unit(sizes().min()? as f64), unit(sizes().max()? as f64)])
    }
}

pub fn bw(ctx: &Ctx, a: BwArgs) -> Result<i32> {
    let Some(names) = topics(ctx, &a.t, "bw")? else { return Ok(0) };
    let mut all = vec![];
    for topic in &names {
        let (sub, _) = subscribe(ctx, &a.t, topic)?;
        println(&format!("Subscribed to [{topic}]"));
        all.push(Bandwidth { topic: topic.clone(), sub, samples: VecDeque::new(), printed_tn: 0 });
    }
    let mut clock = RosClock::new(ctx, a.t.s.use_sim_time)?;
    let mut last_print = Instant::now();
    loop {
        for b in &mut all {
            while let Some(s) = b.sub.try_next() {
                // ros2 bw measures the serialized size without the encapsulation header
                b.samples.push_back((clock.now(), s.data.len().saturating_sub(cdr::ENCAPSULATION_LEN)));
                if b.samples.len() > a.window {
                    b.samples.pop_front();
                }
            }
        }
        if last_print.elapsed() >= timing::REPORT_PERIOD {
            last_print = Instant::now();
            if a.t.all {
                print(&format!("{CLEAR_TERMINAL}\n"));
            }
            if let [one] = all.as_mut_slice() {
                if let Some([bw, n, mean, min, max]) = one.stats(&mut clock) {
                    println(&format!("{bw} from {n} messages\n\tMessage size mean: {mean} min: {min} max: {max}"));
                }
            } else {
                let rows: Vec<Vec<String>> =
                    all.iter_mut().filter_map(|b| b.stats(&mut clock).map(|s| std::iter::once(b.topic.clone()).chain(s).collect())).collect();
                if !rows.is_empty() {
                    println(&ascii_table(&["topic", "bandwidth", "window", "mean", "min", "max"], &rows));
                }
            }
        }
        std::thread::sleep(timing::BW_POLL);
    }
}

#[cfg(test)]
mod tests {
    use super::ascii_table;

    #[test]
    fn table_layout() {
        // reference: ros2topic.verb.hz._get_ascii_table
        let rows = vec![vec!["/chatter".to_string(), "1.0".to_string()], vec!["/a".to_string(), "10.25".to_string()]];
        assert_eq!(ascii_table(&["topic", "rate"], &rows), " topic      rate\n================\n/chatter   1.0  \n/a         10.25\n");
    }
}
