//! `ros2 doctor hello`: publish/subscribe "hello" std_msgs/String messages
//! and send/receive UDP multicast datagrams, printing a summary table of what
//! arrived from other hosts.

use super::doctor::net;
use super::multicast::{self, DEFAULT_GROUP, DEFAULT_PORT};
use crate::ctx::{Ctx, print};
use anyhow::Result;
use clap::Args;
use rost2_core::format::py;
use rost2_dds::names;
use rost2_dds::qos::Qos;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

#[derive(Args, Debug)]
pub struct HelloArgs {
    /// Name of ROS topic to publish to (default: '/canyouhearme')
    /// (`nargs='?'`: a bare `--topic` means None, which rclpy rejects.)
    #[arg(short = 't', long, num_args = 0..=1, default_value = "/canyouhearme", default_missing_value = "")]
    pub topic: String,
    /// Time period to publish/send one message (default: 0.1s)
    #[arg(long, value_name = "N", default_value_t = 0.1)]
    pub emit_period: f64,
    /// Time period to print summary table (default: 1.0s)
    #[arg(long, value_name = "N", default_value_t = 1.0)]
    pub print_period: f64,
    /// TTL for multicast send (default: None)
    #[arg(long)]
    pub ttl: Option<i64>,
    /// Publish and multicast send for one emit period then exit; used in test case.
    #[arg(short = '1', long)]
    pub once: bool,
}

#[derive(Default)]
struct Summary {
    pub_: u64,
    send: u64,
    sub: Vec<(String, u64)>,
    recv: Vec<(String, u64)>,
}

fn bump(v: &mut Vec<(String, u64)>, host: &str) {
    match v.iter_mut().find(|(h, _)| h == host) {
        Some((_, n)) => *n += 1,
        None => v.push((host.to_string(), 1)),
    }
}

impl Summary {
    fn format(&self, topic: &str, period: f64) -> String {
        let p = py::float_repr(period);
        let table = |rows: &[(String, u64)]| {
            let mut s = format!("{:<15} {:<20} {:<10}\n", "", "Hostname", format!("Msg Count /{p}s"));
            for (h, n) in rows {
                s.push_str(&format!("{:<15} {:<20} {:<10}\n", "", h, n));
            }
            s
        };
        format!(
            "MULTIMACHINE COMMUNICATION SUMMARY\nTopic: {topic}, Published Msg Count: {}\nSubscribed from:\n{}Multicast Group/Port: {DEFAULT_GROUP}/{DEFAULT_PORT}, Sent Msg Count: {}\nReceived from:\n{}{}\n",
            self.pub_,
            table(&self.sub),
            self.send,
            table(&self.recv),
            "-".repeat(60)
        )
    }
}

/// std_msgs/String CDR (little endian).
fn encode_string(s: &str) -> Vec<u8> {
    let mut v = vec![0, 1, 0, 0];
    v.extend_from_slice(&((s.len() + 1) as u32).to_le_bytes());
    v.extend_from_slice(s.as_bytes());
    v.push(0);
    v
}

fn decode_string(d: &[u8]) -> Option<String> {
    if d.len() < 8 {
        return None;
    }
    let le = d[1] & 1 == 1;
    let b: [u8; 4] = d[4..8].try_into().ok()?;
    let n = if le { u32::from_le_bytes(b) } else { u32::from_be_bytes(b) } as usize;
    let body = d.get(8..8 + n)?;
    let body = body.strip_suffix(&[0]).unwrap_or(body);
    Some(String::from_utf8_lossy(body).into_owned())
}

pub fn run(ctx: &Ctx, a: HelloArgs) -> Result<i32> {
    if a.topic.is_empty() {
        // Python: create_publisher(String, None, ...) raises TypeError (exit 1).
        anyhow::bail!("TypeError: topic name must be a str, not None");
    }
    let host = net::hostname();
    let hello = format!("hello, it's me {host}");
    let table = Arc::new(Mutex::new(Summary::default()));
    let stop = Arc::new(AtomicBool::new(false));
    {
        let stop = stop.clone();
        let _ = ctrlc::set_handler(move || stop.store(true, Ordering::SeqCst));
    }

    let qos = Qos::preset("system_default").unwrap_or_default();
    let topic = names::expand(&a.topic);
    let publication = ctx.publisher(&topic, "std_msgs/msg/String", &qos)?;
    let mut sub = ctx.subscribe(&topic, "std_msgs/msg/String", &qos)?;
    let sender = multicast::sender(a.ttl)?;
    let receiver = multicast::receiver(DEFAULT_GROUP, DEFAULT_PORT, Some(rost2_dds::timing::HELLO_RECEIVE_TIMEOUT))?;

    let rx_thread = {
        let table = table.clone();
        let stop = stop.clone();
        let host = host.clone();
        std::thread::spawn(move || {
            let mut buf = [0u8; 4096];
            while !stop.load(Ordering::SeqCst) {
                if let Ok((n, _)) = receiver.recv_from(&mut buf) {
                    let data = String::from_utf8_lossy(&buf[..n]).into_owned();
                    if let Some(sender_host) = data.split_whitespace().last()
                        && sender_host != host
                    {
                        bump(&mut table.lock().unwrap().recv, sender_host);
                    }
                }
            }
            multicast::leave(&receiver, DEFAULT_GROUP);
        })
    };

    let drain = |sub: &mut crate::backend::Subscription| {
        while let Some(s) = sub.try_next() {
            if let Some(text) = decode_string(&s.data)
                && let Some(h) = text.split_whitespace().last()
                && h != host
            {
                bump(&mut table.lock().unwrap().sub, h);
            }
        }
    };

    let period = rost2_dds::timing::seconds(a.emit_period);
    let print_period = rost2_dds::timing::seconds(a.print_period);
    let mut prev = Instant::now();
    let mut next_tick = Instant::now() + period;
    while !stop.load(Ordering::SeqCst) {
        drain(&mut sub);
        let now = Instant::now();
        if now - prev > print_period {
            let mut t = table.lock().unwrap();
            print(&t.format(&a.topic, a.print_period));
            *t = Summary::default();
            prev = now;
        }
        let _ = publication.publish(encode_string(&hello));
        table.lock().unwrap().pub_ += 1;
        if multicast::send_to(&sender, hello.as_bytes(), DEFAULT_GROUP, DEFAULT_PORT).is_ok() {
            table.lock().unwrap().send += 1;
        }
        // rclpy Rate: sleep until the next period boundary, polling the
        // subscription meanwhile (the executor thread in Python).
        while Instant::now() < next_tick && !stop.load(Ordering::SeqCst) {
            drain(&mut sub);
            std::thread::sleep((next_tick - Instant::now()).min(rost2_dds::timing::HELLO_POLL));
        }
        next_tick += period;
        if Instant::now() > next_tick {
            next_tick = Instant::now() + period;
        }
        if a.once {
            drain(&mut sub);
            print(&table.lock().unwrap().format(&a.topic, a.print_period));
            break;
        }
    }
    stop.store(true, Ordering::SeqCst);
    let _ = rx_thread.join();
    Ok(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn string_roundtrip() {
        assert_eq!(decode_string(&encode_string("hello, it's me box")).as_deref(), Some("hello, it's me box"));
    }

    #[test]
    fn summary_format() {
        let mut s = Summary { pub_: 1, send: 1, ..Default::default() };
        bump(&mut s.recv, "other");
        let out = s.format("/canyouhearme", 1.0);
        assert!(out.starts_with("MULTIMACHINE COMMUNICATION SUMMARY\nTopic: /canyouhearme, Published Msg Count: 1\nSubscribed from:\n"));
        assert!(out.contains(&format!("{:<15} {:<20} {:<10}\n", "", "Hostname", "Msg Count /1.0s")));
        assert!(out.contains(&format!("{:15} {:<20} 1         \n", "", "other")));
        assert!(out.ends_with(&format!("{}\n", "-".repeat(60))));
    }
}
