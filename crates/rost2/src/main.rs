//! rost2 — a fast, drop-in ros2cli replacement written in Rust.

mod agent;
mod argparse;
mod backend;
mod cmd;
mod ctx;
mod defaults;
mod node;
mod plugins;
mod quit;
mod remote_types;

use clap::{Args, Parser, Subcommand};
use ctx::GraphOpts;

#[derive(Parser)]
#[command(
    name = "ros2",
    bin_name = "ros2",
    version,
    about = "ros2 is an extensible command-line tool for ROS 2.\n(rost2: native Rust implementation)",
    allow_external_subcommands = true
)]
pub struct Cli {
    /// Accepted for compatibility (rost2 always line-buffers).
    #[arg(long, global = false)]
    use_python_default_buffering: bool,
    #[command(subcommand)]
    command: Option<Cmd>,
}

#[derive(Subcommand)]
enum Cmd {
    /// Various topic related sub-commands
    #[command(subcommand)]
    Topic(cmd::topic::TopicCmd),
    /// Various node related sub-commands
    #[command(subcommand)]
    Node(cmd::node::NodeCmd),
    /// Various service related sub-commands
    #[command(subcommand)]
    Service(cmd::service::ServiceCmd),
    /// Various param related sub-commands
    #[command(subcommand)]
    Param(cmd::param::ParamCmd),
    /// Show information about ROS interfaces
    #[command(subcommand)]
    Interface(cmd::interface::InterfaceCmd),
    /// Various action related sub-commands
    #[command(subcommand)]
    Action(cmd::action::ActionCmd),
    /// Various package related sub-commands
    #[command(subcommand)]
    Pkg(cmd::pkg::PkgCmd),
    /// Run a package specific executable
    Run(cmd::pkg::RunArgs),
    /// Various daemon related sub-commands
    #[command(subcommand)]
    Daemon(cmd::daemon::DaemonCmd),
    /// Various rosbag related sub-commands
    #[command(subcommand)]
    Bag(cmd::bag::BagCmd),
    /// List extensions
    Extensions(cmd::extensions::ExtArgs),
    /// List extension points
    #[command(name = "extension_points")]
    ExtensionPoints(cmd::extensions::ExtArgs),
    /// Various plugin related sub-commands
    #[command(subcommand)]
    Plugin(cmd::extensions::PluginCmd),
    /// Various security related sub-commands
    Security(cmd::security::SecurityArgs),
    /// Various lifecycle related sub-commands
    #[command(subcommand)]
    Lifecycle(cmd::lifecycle::LifecycleCmd),
    /// Various component related sub-commands
    #[command(subcommand)]
    Component(cmd::component::ComponentCmd),
    /// Check ROS setup and other potential issues
    Doctor(cmd::doctor::DoctorArgs),
    /// Use `wtf` as alias to `doctor`
    Wtf(cmd::doctor::DoctorArgs),
    /// Various multicast related sub-commands
    #[command(subcommand)]
    Multicast(cmd::multicast::MulticastCmd),
    #[command(external_subcommand)]
    External(Vec<String>),
}

/// Graph-related flags shared by most verbs (`ros2cli.node.strategy`).
#[derive(Args, Debug, Clone, Default)]
pub struct StrategyArgs {
    /// Spin time in seconds to wait for discovery (only applies when not using an already running daemon)
    #[arg(long)]
    pub spin_time: Option<f64>,
    /// Enable ROS simulation time
    #[arg(short = 's', long)]
    pub use_sim_time: bool,
    /// Do not spawn nor use an already running daemon
    #[arg(long)]
    pub no_daemon: bool,
}

impl StrategyArgs {
    pub fn graph_opts(&self) -> GraphOpts {
        GraphOpts { no_daemon: self.no_daemon, spin_time: self.spin_time }
    }
}

fn main() {
    rost2_dds::init_dds_log();
    let raw: Vec<String> = match std::env::args_os().map(|a| a.into_string()).collect() {
        Ok(a) => a,
        Err(a) => {
            eprintln!("ros2: error: argument is not valid UTF-8: {}", a.to_string_lossy());
            std::process::exit(2);
        }
    };
    // `diagnose`, `snapshot` and `mcp` are not part of ros2 and its parsers.
    if let Some(code) = agent::front(&raw[1..]) {
        std::process::exit(code);
    }
    // argparse-identical help, usage errors and option spellings; yields a
    // canonical argv for clap and rost2-launch.
    let args = match argparse::front(&raw[1..]) {
        argparse::Front::Run(a) => a,
        argparse::Front::Exit(code) => std::process::exit(code),
    };
    // `ros2 launch` reads the canonical argv itself (rost2-launch).
    if args.first().map(String::as_str) == Some("launch") {
        std::process::exit(cmd::launch::main(&args[1..]));
    }
    let argv = cmd::service_info::normalize_args(std::iter::once("ros2".to_string()).chain(args).collect());
    let cli = match Cli::try_parse_from(argv) {
        Ok(c) => c,
        Err(e) => {
            let _ = e.print();
            std::process::exit(2)
        }
    };
    let code = match cli.command {
        None => {
            use clap::CommandFactory;
            let _ = Cli::command().print_help();
            0
        }
        // Unknown commands are rejected by the argparse front end before clap
        // runs; if one gets here anyway, let the front end print its error.
        Some(Cmd::External(ext)) => match argparse::front(&ext) {
            argparse::Front::Exit(code) => code,
            argparse::Front::Run(_) => {
                eprintln!("ros2: error: unsupported command: {}", ext.join(" "));
                2
            }
        },
        Some(c) => {
            let ctx = ctx::Ctx::new();
            let r = match c {
                Cmd::Topic(c) => cmd::topic::run(&ctx, c),
                Cmd::Node(c) => cmd::node::run(&ctx, c),
                Cmd::Service(c) => cmd::service::run(&ctx, c),
                Cmd::Param(c) => cmd::param::run(&ctx, c),
                Cmd::Interface(c) => cmd::interface::run(&ctx, c),
                Cmd::Action(c) => cmd::action::run(&ctx, c),
                Cmd::Pkg(c) => cmd::pkg::run(&ctx, c),
                Cmd::Run(a) => cmd::pkg::run_exec(&ctx, a),
                Cmd::Daemon(c) => cmd::daemon::run(&ctx, c),
                Cmd::Bag(c) => cmd::bag::run(&ctx, c),
                Cmd::Extensions(a) => cmd::extensions::run_extensions(&ctx, a),
                Cmd::ExtensionPoints(a) => cmd::extensions::run_extension_points(&ctx, a),
                Cmd::Plugin(c) => cmd::extensions::run_plugin(&ctx, c),
                Cmd::Security(c) => cmd::security::run(&ctx, c),
                Cmd::Lifecycle(c) => cmd::lifecycle::run(&ctx, c),
                Cmd::Component(c) => cmd::component::run(&ctx, c),
                Cmd::Doctor(a) | Cmd::Wtf(a) => cmd::doctor::run(&ctx, a),
                Cmd::Multicast(c) => cmd::multicast::run(&ctx, c),
                Cmd::External(_) => unreachable!(),
            };
            // Before `ctx` is dropped: a DDS thread may hold the participant at that moment
            // and drop it later, when the process has already ended without saying goodbye.
            rost2_dds::session::leave_graph();
            match r {
                Ok(code) => code,
                Err(e) => {
                    // ros2cli prints verb errors to stderr and exits 1.
                    eprintln!("{e:#}");
                    1
                }
            }
        }
    };
    std::process::exit(code);
}
