//! `ros2 service ...`

use crate::StrategyArgs;
use crate::ctx::{Ctx, print, println};
use anyhow::{Result, anyhow, bail};
use clap::{Args, Subcommand};
use rost2_core::cdr;
use rost2_core::format;
use rost2_core::input::{InputOptions, message_from_yaml_str};
use rost2_dds::names;
use rost2_dds::timing;
use std::time::Duration;

#[derive(Subcommand)]
pub enum ServiceCmd {
    /// Output a list of available services
    List(ListArgs),
    /// Output a service's type
    Type(TypeArgs),
    /// Output a list of available services of a given type
    Find(FindArgs),
    /// Call a service
    Call(CallArgs),
    /// Echo a service
    Echo(crate::cmd::service_echo::EchoArgs),
    /// Print information about a service
    Info(crate::cmd::service_info::InfoArgs),
}

#[derive(Args)]
pub struct ListArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Additionally show the service type
    #[arg(short = 't', long)]
    show_types: bool,
    /// Only display the number of services discovered
    #[arg(short = 'c', long)]
    count_services: bool,
    /// Consider hidden services as well
    #[arg(long)]
    include_hidden_services: bool,
}

#[derive(Args)]
pub struct TypeArgs {
    #[command(flatten)]
    s: StrategyArgs,
    /// Consider hidden services as well
    #[arg(long)]
    include_hidden_services: bool,
    service_name: String,
}

#[derive(Args)]
pub struct FindArgs {
    #[command(flatten)]
    s: StrategyArgs,
    #[arg(short = 'c', long)]
    count_services: bool,
    #[arg(long)]
    include_hidden_services: bool,
    service_type: String,
}

#[derive(Args)]
pub struct CallArgs {
    /// Repeat the call at a specific rate in Hz
    #[arg(short = 'r', long, value_name = "N")]
    rate: Option<f64>,
    /// Maximum time to wait for service response in seconds
    #[arg(long, value_name = "N", allow_hyphen_values = true)]
    timeout: Option<f64>,
    #[command(flatten)]
    q: crate::cmd::topic::QosFlags,
    /// Read values from standard input
    #[arg(long, conflicts_with = "values")]
    stdin: bool,
    /// Name of the ROS service to call to (e.g. '/add_two_ints')
    service_name: String,
    /// Type of the ROS service (e.g. 'std_srvs/srv/Empty')
    service_type: String,
    /// Values to fill the service request with in YAML format
    values: Option<String>,
}

pub fn run(ctx: &Ctx, cmd: ServiceCmd) -> Result<i32> {
    match cmd {
        ServiceCmd::List(a) => {
            let g = ctx.graph(&a.s.graph_opts())?;
            let svcs = g.services(a.include_hidden_services);
            if a.count_services {
                println(&svcs.len().to_string());
                return Ok(0);
            }
            let mut out = String::new();
            for (n, t) in &svcs {
                if a.show_types {
                    out.push_str(&format!("{n} [{}]\n", t.iter().cloned().collect::<Vec<_>>().join(", ")));
                } else {
                    out.push_str(&format!("{n}\n"));
                }
            }
            print(&out);
            Ok(0)
        }
        ServiceCmd::Type(a) => {
            let g = ctx.graph(&a.s.graph_opts())?;
            match g.services(a.include_hidden_services).get(&names::expand(&a.service_name)) {
                Some(t) => {
                    for ty in t {
                        println(ty);
                    }
                    Ok(0)
                }
                None => Ok(1),
            }
        }
        ServiceCmd::Find(a) => {
            let g = ctx.graph(&a.s.graph_opts())?;
            let found: Vec<String> = g
                .services(a.include_hidden_services)
                .into_iter()
                .filter(|(_, t)| t.contains(&a.service_type))
                .map(|(n, _)| n)
                .collect();
            if a.count_services {
                println(&found.len().to_string());
            } else {
                for f in found {
                    println(&f);
                }
            }
            Ok(0)
        }
        ServiceCmd::Call(a) => call(ctx, a),
        ServiceCmd::Echo(a) => crate::cmd::service_echo::echo(ctx, a),
        ServiceCmd::Info(a) => crate::cmd::service_info::info(ctx, a),
    }
}

/// Call a service once and return the decoded response; shared with `param`.
pub fn call_once(
    ctx: &Ctx,
    service: &str,
    srv_type: &str,
    request: &rost2_core::Struct,
    wait: Option<Duration>,
    on_wait: impl FnOnce(),
) -> Result<rost2_core::Struct> {
    let mut client = ctx.service_client(service, srv_type)?;
    if !client.wait_for_service(ctx, Some(timing::SERVICE_QUICK_WAIT))? {
        on_wait();
        if !client.wait_for_service(ctx, wait)? {
            bail!("Wait for service timed out");
        }
    }
    let resp_schema = ctx.registry().resolve(&format!("{srv_type}_Response"))?;
    let bytes = client.call(&cdr::encode(request)?, timing::SERVICE_CALL_TIMEOUT)?;
    Ok(cdr::decode(&resp_schema, &bytes)?)
}

/// Python's `f'{timeout}s'` for a float option.
pub fn py_seconds(t: Option<f64>) -> String {
    t.map(|t| format!("{}s", format::py::float_repr(t))).unwrap_or_else(|| "Nones".into())
}

fn call(ctx: &Ctx, a: CallArgs) -> Result<i32> {
    if a.rate.is_some_and(|r| r <= 0.0) {
        bail!("rate must be greater than zero");
    }
    let service = names::expand(&a.service_name);
    let srv_type = rost2_core::idl::InterfaceName::parse(&a.service_type)
        .filter(|n| n.kind == rost2_core::idl::InterfaceKind::Srv)
        .ok_or_else(|| anyhow!("The passed service type is invalid"))?
        .full();
    let req_schema = ctx.registry().resolve(&format!("{srv_type}_Request"))?;
    let resp_schema = ctx.registry().resolve(&format!("{srv_type}_Response"))?;
    let values = if a.stdin { crate::ctx::read_stdin()? } else { a.values.clone().unwrap_or_default() };
    let request = message_from_yaml_str(&req_schema, &values, &InputOptions::default())
        .map_err(|e| anyhow!("Failed to populate field: {e}"))?;
    // `service call` passes no liveliness options on to the client.
    let qos = rost2_dds::qos::QosArgs { liveliness: None, lease_secs: None, ..a.q.args() };
    let mut client = ctx.service_client_qos(&service, &srv_type, &rost2_dds::qos::qos_from_args(&qos, "services_default"))?;
    if !client.wait_for_service(ctx, Some(timing::SERVICE_QUICK_WAIT))? {
        println("waiting for service to become available...");
        client.wait_for_service(ctx, None)?;
    }
    let period = a.rate.filter(|r| *r > 0.0).map(|r| timing::seconds(1.0 / r));
    loop {
        println(&format!("requester: making request: {}\n", format::to_repr(&request)));
        // Without --timeout, wait for the response indefinitely.
        let Some(bytes) = client.call_within(&cdr::encode(&request)?, a.timeout)? else {
            bail!("Timed out waiting for response from service {} (timeout: {})", a.service_name, py_seconds(a.timeout));
        };
        let resp = cdr::decode(&resp_schema, &bytes)?;
        println(&format!("response:\n{}\n", format::to_repr(&resp)));
        match period {
            Some(p) => std::thread::sleep(p),
            None => return Ok(0),
        }
    }
}
