//! `ros2 action ...`

use crate::StrategyArgs;
use crate::ctx::{Ctx, println};
use anyhow::{Result, bail};
use clap::{Args, Subcommand};
use rost2_dds::names;

#[derive(Subcommand)]
pub enum ActionCmd {
    /// Output a list of action names
    List(ListArgs),
    /// Echo a action
    Echo(crate::cmd::action_echo::EchoArgs),
    /// Find actions from type
    Find(FindArgs),
    /// Print information about an action
    Info(InfoArgs),
    /// Print a action's type
    Type(TypeArgs),
    /// Send an action goal
    #[command(name = "send_goal")]
    SendGoal(crate::cmd::send_goal::SendGoalArgs),
}

#[derive(Args)]
pub struct ListArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Additionally show the action type
    #[arg(short = 't', long)]
    show_types: bool,
    /// Only display the number of actions discovered
    #[arg(short = 'c', long)]
    count_actions: bool,
}

#[derive(Args)]
pub struct InfoArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Additionally show the action type
    #[arg(short = 't', long)]
    show_types: bool,
    /// Only display the number of action clients and action servers
    #[arg(short = 'c', long)]
    count: bool,
    action_name: String,
}

#[derive(Args)]
pub struct FindArgs {
    /// Only display the number of actions discovered
    #[arg(short = 'c', long)]
    count_actions: bool,
    /// Name of the ROS action type to find (e.g. 'test_msgs/action/Fibonacci')
    action_type: String,
}

#[derive(Args)]
pub struct TypeArgs {
    #[command(flatten)]
    s: StrategyArgs,
    action_name: String,
}

pub fn run(ctx: &Ctx, cmd: ActionCmd) -> Result<i32> {
    match cmd {
        ActionCmd::SendGoal(a) => crate::cmd::send_goal::send_goal(ctx, a),
        ActionCmd::Echo(a) => crate::cmd::action_echo::echo(ctx, a),
        ActionCmd::Find(a) => {
            let g = ctx.graph(&StrategyArgs::default().graph_opts())?;
            let found: Vec<String> = g.actions().into_iter().filter(|(_, t)| t.contains(&a.action_type)).map(|(n, _)| n).collect();
            if a.count_actions {
                println(&found.len().to_string());
            } else {
                for n in found {
                    println(&n);
                }
            }
            Ok(0)
        }
        ActionCmd::List(a) => {
            let g = ctx.graph(&a.s.graph_opts())?;
            let acts = g.actions();
            if a.count_actions {
                println(&acts.len().to_string());
                return Ok(0);
            }
            for (n, t) in acts {
                if a.show_types {
                    println(&format!("{n} [{}]", t.into_iter().collect::<Vec<_>>().join(", ")));
                } else {
                    println(&n);
                }
            }
            Ok(0)
        }
        ActionCmd::Type(a) => {
            let g = ctx.graph(&a.s.graph_opts())?;
            match g.actions().get(&names::expand(&a.action_name)) {
                Some(t) => {
                    for ty in t {
                        println(ty);
                    }
                    Ok(0)
                }
                None => bail!("Unable to find action '{}'", a.action_name),
            }
        }
        ActionCmd::Info(a) => {
            let g = ctx.graph(&a.s.graph_opts())?;
            let name = names::expand(&a.action_name);
            let mut clients = vec![];
            let mut servers = vec![];
            for n in g.node_names(true) {
                if let Some(ni) = g.node_interfaces(&n) {
                    if let Some(t) = ni.action_clients.get(&name) {
                        clients.push((n.clone(), t.clone()));
                    }
                    if let Some(t) = ni.action_servers.get(&name) {
                        servers.push((n.clone(), t.clone()));
                    }
                }
            }
            println(&format!("Action: {}", a.action_name));
            for (label, list) in [("Action clients", &clients), ("Action servers", &servers)] {
                println(&format!("{label}: {}", list.len()));
                if !a.count {
                    for (n, t) in list {
                        if a.show_types {
                            println(&format!("    {n} [{}]", t.iter().cloned().collect::<Vec<_>>().join(", ")));
                        } else {
                            println(&format!("    {n}"));
                        }
                    }
                }
            }
            Ok(0)
        }
    }
}
