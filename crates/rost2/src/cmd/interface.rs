//! `ros2 interface ...` — served entirely from the ament index; no DDS.

use crate::ctx::{Ctx, println};
use anyhow::{Result, bail};
use clap::{Args, Subcommand};
use rost2_core::format::{Options, yaml};
use rost2_core::idl::{InterfaceKind, InterfaceName, embedded, parser};
use rost2_core::value::Struct;

#[derive(Subcommand)]
pub enum InterfaceCmd {
    /// List all interface types available
    List(ListArgs),
    /// Output a list of packages that provide interfaces
    Packages(PackagesArgs),
    /// Output a list of available interface types within one package
    Package(PackageArgs),
    /// Output the interface definition
    Show(ShowArgs),
    /// Output an interface prototype
    Proto(ProtoArgs),
}

#[derive(Args)]
pub struct PackageArgs {
    /// Print out only the message types
    #[arg(short = 'm', long)]
    only_msgs: bool,
    /// Print out only the service types
    #[arg(short = 's', long)]
    only_srvs: bool,
    /// Print out only the action types
    #[arg(short = 'a', long)]
    only_actions: bool,
    package_name: String,
}

#[derive(Args)]
pub struct ListArgs {
    /// Print out only the message types
    #[arg(short = 'm', long)]
    only_msgs: bool,
    /// Print out only the service types
    #[arg(short = 's', long)]
    only_srvs: bool,
    /// Print out only the action types
    #[arg(short = 'a', long)]
    only_actions: bool,
}

#[derive(Args)]
pub struct PackagesArgs {
    #[arg(short = 'm', long)]
    only_msgs: bool,
    #[arg(short = 's', long)]
    only_srvs: bool,
    #[arg(short = 'a', long)]
    only_actions: bool,
}

#[derive(Args)]
pub struct ShowArgs {
    /// Show all comments, including for nested interface definitions
    #[arg(long, conflicts_with = "no_comments")]
    all_comments: bool,
    /// Show no comments or whitespace
    #[arg(long)]
    no_comments: bool,
    /// Interface type (e.g. 'example_interfaces/msg/String'); '-' reads stdin
    r#type: Option<String>,
}

#[derive(Args)]
pub struct ProtoArgs {
    /// Do not wrap the output in quotes
    #[arg(long)]
    no_quotes: bool,
    /// Show prototype of an interface type
    r#type: String,
}

pub fn run(ctx: &Ctx, cmd: InterfaceCmd) -> Result<i32> {
    match cmd {
        InterfaceCmd::List(a) => list(ctx, a.only_msgs, a.only_srvs, a.only_actions),
        InterfaceCmd::Packages(a) => packages(ctx, a.only_msgs, a.only_srvs, a.only_actions),
        InterfaceCmd::Package(a) => package(ctx, a),
        InterfaceCmd::Show(a) => show(ctx, a),
        InterfaceCmd::Proto(a) => proto(ctx, a),
    }
}

fn list(ctx: &Ctx, m: bool, s: bool, a: bool) -> Result<i32> {
    let all = !(m || s || a);
    let entries = ctx.registry().index.all_interfaces();
    let mut out = String::new();
    for (kind, title, want) in [(InterfaceKind::Msg, "Messages:", m), (InterfaceKind::Srv, "Services:", s), (InterfaceKind::Action, "Actions:", a)] {
        if !(all || want) {
            continue;
        }
        out.push_str(title);
        out.push('\n');
        for e in entries.iter().filter(|e| e.kind == kind) {
            out.push_str(&format!("    {}/{}/{}\n", e.pkg, kind.as_str(), e.name));
        }
    }
    crate::ctx::print(&out);
    Ok(0)
}

fn packages(ctx: &Ctx, m: bool, s: bool, a: bool) -> Result<i32> {
    let all = !(m || s || a);
    let idx = &ctx.registry().index;
    let mut out = String::new();
    for pkg in idx.resources("rosidl_interfaces").keys() {
        let ifs = idx.interfaces_of(pkg);
        let has = |k| ifs.iter().any(|e| e.kind == k);
        if all || (m && has(InterfaceKind::Msg)) || (s && has(InterfaceKind::Srv)) || (a && has(InterfaceKind::Action)) {
            out.push_str(pkg);
            out.push('\n');
        }
    }
    crate::ctx::print(&out);
    Ok(0)
}

fn package(ctx: &Ctx, a: PackageArgs) -> Result<i32> {
    let pkg = a.package_name.as_str();
    let idx = &ctx.registry().index;
    if idx.package_prefix(pkg).is_none() {
        bail!("Unknown package '{pkg}'");
    }
    let all = idx.interfaces_of(pkg);
    // ros2interface: get_interfaces() without filters, else the per-kind lists in
    // msgs, srvs, actions order
    let kinds: Vec<&str> = if !a.only_msgs && !a.only_srvs && !a.only_actions {
        vec![]
    } else {
        [(a.only_msgs, "msg"), (a.only_srvs, "srv"), (a.only_actions, "action")]
            .iter()
            .filter(|(on, _)| *on)
            .map(|(_, k)| *k)
            .collect()
    };
    let mut out = String::new();
    let mut emit = |e: &rost2_core::idl::index::InterfaceEntry| {
        out.push_str(&format!("{}/{}/{}\n", e.pkg, e.kind.as_str(), e.name));
    };
    if kinds.is_empty() {
        all.iter().for_each(&mut emit);
    } else {
        for k in kinds {
            all.iter().filter(|e| e.kind.as_str() == k).for_each(&mut emit);
        }
    }
    crate::ctx::print(&out);
    Ok(0)
}

/// One line of an interface file, classified like ros2interface's
/// `InterfaceTextLine`.
struct Line<'a> {
    raw: &'a str,
    nested: Option<String>,
    trailing_comment_at: Option<usize>,
}

fn classify<'a>(pkg: &str, raw: &'a str) -> Line<'a> {
    if raw == "---" || raw.trim_start().starts_with('#') || raw.trim().is_empty() {
        return Line { raw, nested: None, trailing_comment_at: None };
    }
    let code = parser::strip_comment(raw);
    let trailing_comment_at = if code.len() < raw.len() { Some(code.len()) } else { None };
    let nested = parser::parse_message(pkg, "Line", code).ok().and_then(|m| {
        let f = m.fields.first()?;
        match &f.base {
            rost2_core::idl::BaseType::Named { pkg, name } => Some(format!("{pkg}/msg/{name}")),
            _ => None,
        }
    });
    Line { raw, nested, trailing_comment_at }
}

fn interface_text(ctx: &Ctx, ident: &str) -> Result<(String, String)> {
    let parts: Vec<&str> = ident.split('/').collect();
    if parts.len() != 3 {
        bail!("Invalid name '{ident}'. Expected three parts separated by '/'");
    }
    let (pkg, kind, name) = (parts[0], parts[1], parts[2]);
    let idx = &ctx.registry().index;
    let known_pkg = idx.package_prefix(pkg).is_some() || embedded::all().any(|(p, _, _)| p == pkg);
    if !known_pkg {
        bail!("Unknown package '{pkg}'");
    }
    let Some(k) = InterfaceKind::parse(kind) else {
        bail!("Interface '{kind}/{name}' not found in package '{pkg}'");
    };
    match ctx.registry().interface_text(pkg, k, name) {
        Ok(t) => Ok((pkg.to_string(), t.to_string())),
        Err(_) => bail!("Interface '{kind}/{name}' not found in package '{pkg}'"),
    }
}

fn show_rec(ctx: &Ctx, ident: &str, show_comments: bool, nested_comments: bool, indent: usize, out: &mut String) -> Result<()> {
    let (pkg, text) = interface_text(ctx, ident)?;
    for raw in text.lines() {
        let raw = raw.trim_end();
        let line = classify(&pkg, raw);
        let mut t = line.raw.to_string();
        let mut skip = false;
        if !show_comments {
            if t.is_empty() || t.trim_start().starts_with('#') {
                skip = true;
            } else if let Some(i) = line.trailing_comment_at {
                // ros2interface: `text[:text.find(comment) - 1].strip()` where
                // `comment` is the stripped text after '#'. With the usual
                // "# text" spacing this keeps the '#'; an empty comment is not
                // treated as a trailing comment at all.
                // rosidl_adapter moves a single bracketed unit out of the
                // comment (`(\s*\[([^,\]]+)\])`, exactly one match). When the
                // remainder no longer occurs verbatim, find() returns -1 and
                // Python's slice becomes text[:-2].
                let mut comment = line.raw[i + 1..].trim().to_string();
                let unit = regex::Regex::new(r"(\s*\[([^,\]]+)\])").expect("valid regex");
                let found: Vec<String> = unit.find_iter(&comment).map(|m| m.as_str().to_string()).collect();
                if let [only] = found.as_slice() {
                    comment = comment.replace(only.as_str(), "");
                }
                if !comment.is_empty() {
                    t = match line.raw.find(&comment) {
                        Some(idx) => line.raw[..idx.saturating_sub(1)].trim().to_string(),
                        None => {
                            let chars: Vec<char> = line.raw.chars().collect();
                            chars[..chars.len().saturating_sub(2)].iter().collect::<String>().trim().to_string()
                        }
                    };
                }
            }
        }
        if !skip {
            if t.is_empty() {
                out.push('\n');
            } else {
                out.push_str(&"\t".repeat(indent));
                out.push_str(&t);
                out.push('\n');
            }
        }
        if let Some(n) = &line.nested {
            show_rec(ctx, n, nested_comments, nested_comments, indent + 1, out)?;
        }
    }
    Ok(())
}

fn show(ctx: &Ctx, a: ShowArgs) -> Result<i32> {
    let ty = match a.r#type.as_deref() {
        Some("-") => {
            let mut s = String::new();
            std::io::stdin().read_line(&mut s)?;
            s.trim().to_string()
        }
        Some(t) => t.to_string(),
        None => {
            let all = ctx.registry().index.all_interfaces();
            let names: Vec<String> = all.iter().map(|e| format!("{}/{}/{}", e.pkg, e.kind.as_str(), e.name)).collect();
            if names.is_empty() {
                anyhow::bail!("No interfaces available to select from.");
            }
            match crate::cmd::select::interactive_select(&names, "Select interface to show:") {
                Some(t) => t,
                None => anyhow::bail!("No interface selected"),
            }
        }
    };
    let mut out = String::new();
    show_rec(ctx, &ty, !a.no_comments, a.all_comments, 0, &mut out)?;
    crate::ctx::print(&out);
    Ok(0)
}

fn proto(ctx: &Ctx, a: ProtoArgs) -> Result<i32> {
    let n = InterfaceName::parse(&a.r#type).ok_or_else(|| anyhow::anyhow!("The passed interface type is invalid"))?;
    let name = match n.kind {
        InterfaceKind::Msg => n.full(),
        InterfaceKind::Srv => format!("{}_Request", n.full()),
        InterfaceKind::Action => format!("{}_Goal", n.full()),
    };
    let schema = ctx.registry().resolve(&name)?;
    let msg = Struct::default_for(&schema);
    let y = yaml::dump(&rost2_core::format::struct_node(&msg, &Options::default()), false);
    if a.no_quotes {
        crate::ctx::print(&y);
    } else {
        println(&format!("\"{y}\""));
    }
    Ok(0)
}
