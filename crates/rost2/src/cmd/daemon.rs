//! `ros2 daemon ...` — rost2's own warm graph daemon (Unix socket).

use crate::ctx::{Ctx, println};
use anyhow::Result;
use clap::Subcommand;
use rost2_dds::{daemon, timing};
use std::time::Instant;

#[derive(Subcommand)]
pub enum DaemonCmd {
    /// Start the daemon if it isn't running
    Start {
        /// Print debug messages (accepted for compatibility)
        #[arg(short = 'd', long)]
        debug: bool,
    },
    /// Stop the daemon if it is running
    Stop,
    /// Output the status of the daemon
    Status,
    #[command(hide = true, name = "__run")]
    Run,
}

pub fn run(ctx: &Ctx, cmd: DaemonCmd) -> Result<i32> {
    match cmd {
        DaemonCmd::Start { .. } => {
            if daemon::status(ctx.domain).is_some() {
                println("The daemon is already running");
                return Ok(0);
            }
            daemon::spawn(ctx.domain)?;
            let start = Instant::now();
            while start.elapsed() < timing::DAEMON_SPAWN_WAIT {
                if daemon::status(ctx.domain).is_some() {
                    println("The daemon has been started");
                    return Ok(0);
                }
                std::thread::sleep(timing::DAEMON_SPAWN_POLL);
            }
            println("Failed to start the daemon");
            Ok(1)
        }
        DaemonCmd::Stop => {
            if daemon::stop(ctx.domain) {
                println("The daemon has been stopped");
            } else {
                println("The daemon is not running");
            }
            Ok(0)
        }
        DaemonCmd::Status => match daemon::status(ctx.domain) {
            Some(s) => {
                println(&format!(
                    "The daemon is running (rost2 {}, pid {}, domain {}, up {:.1}s, socket {})",
                    s.version,
                    s.pid,
                    s.domain,
                    s.uptime_ms as f64 / 1000.0,
                    daemon::socket_path(ctx.domain).display()
                ));
                Ok(0)
            }
            None => {
                println("The daemon is not running");
                Ok(1)
            }
        },
        DaemonCmd::Run => {
            daemon::run(ctx.domain)?;
            Ok(0)
        }
    }
}
