//! `ros2 pkg ...` and `ros2 run`.

use crate::ctx::{Ctx, print, println};
use anyhow::{Result, bail};
use clap::{Args, Subcommand};
use std::path::PathBuf;

#[derive(Subcommand)]
pub enum PkgCmd {
    /// Create a new ROS 2 package
    Create(super::pkg_create::CreateArgs),
    /// Output a list of available packages
    List,
    /// Output the prefix path of a package
    Prefix {
        /// Show share directory for the package
        #[arg(long)]
        share: bool,
        package_name: String,
    },
    /// Output a list of package specific executables
    Executables {
        /// Output the full path of the executables
        #[arg(long)]
        full_path: bool,
        package_name: Option<String>,
    },
    /// Output the XML of the package manifest or a specific tag
    Xml {
        /// The XML tag to output (e.g. 'version')
        #[arg(short = 't', long)]
        tag: Option<String>,
        package_name: String,
    },
}

#[derive(Args)]
pub struct RunArgs {
    /// Prefix command, which should go before the executable
    #[arg(long)]
    prefix: Option<String>,
    /// Name of the ROS package
    package_name: Option<String>,
    /// Name of the executable
    executable_name: Option<String>,
    /// Pass arbitrary arguments to the executable
    #[arg(trailing_var_arg = true, allow_hyphen_values = true)]
    argv: Vec<String>,
}

/// `ros2pkg.api.get_executable_paths`: `os.walk(prefix/lib/pkg)` order (files of a
/// directory sorted, then its non-hidden sub-directories sorted; symlinked
/// directories are not entered), keeping files that are executable.
fn executables(prefix: &std::path::Path, pkg: &str) -> Vec<PathBuf> {
    fn walk(dir: &std::path::Path, out: &mut Vec<PathBuf>) {
        let Ok(rd) = std::fs::read_dir(dir) else { return };
        let mut files = Vec::new();
        let mut dirs = Vec::new();
        for e in rd.flatten() {
            let name = e.file_name().to_string_lossy().into_owned();
            let p = e.path();
            let is_dir = std::fs::metadata(&p).map(|m| m.is_dir()).unwrap_or(false);
            if is_dir {
                let is_link = e.file_type().map(|t| t.is_symlink()).unwrap_or(false);
                if !name.starts_with('.') && !is_link {
                    dirs.push(name);
                }
            } else {
                files.push(name);
            }
        }
        files.sort();
        dirs.sort();
        for f in files {
            let p = dir.join(&f);
            let c = std::ffi::CString::new(p.as_os_str().as_encoded_bytes()).unwrap_or_default();
            if unsafe { libc::access(c.as_ptr(), libc::X_OK) } == 0 {
                out.push(p);
            }
        }
        for d in dirs {
            walk(&dir.join(d), out);
        }
    }
    let mut out = vec![];
    walk(&prefix.join("lib").join(pkg), &mut out);
    out
}

pub fn run(ctx: &Ctx, cmd: PkgCmd) -> Result<i32> {
    let cmd = match cmd {
        PkgCmd::Create(a) => return super::pkg_create::run(a),
        c => c,
    };
    let idx = &ctx.registry().index;
    match cmd {
        PkgCmd::Create(_) => unreachable!(),
        PkgCmd::List => {
            let mut out = String::new();
            for p in idx.packages().keys() {
                out.push_str(p);
                out.push('\n');
            }
            print(&out);
            Ok(0)
        }
        PkgCmd::Prefix { share, package_name } => match idx.package_prefix(&package_name) {
            Some(p) if share => {
                println(&p.join("share").join(&package_name).display().to_string());
                Ok(0)
            }
            Some(p) => {
                println(&p.display().to_string());
                Ok(0)
            }
            None => bail!("Package not found"),
        },
        PkgCmd::Executables { full_path, package_name } => {
            let pkgs: Vec<(String, PathBuf)> = match &package_name {
                Some(p) => match idx.package_prefix(p) {
                    Some(pre) => vec![(p.clone(), pre)],
                    None => bail!("Package '{p}' not found"),
                },
                None => idx.packages().into_iter().collect(),
            };
            let mut out = String::new();
            for (pkg, prefix) in pkgs {
                // `sorted(paths)`: plain string order
                let mut paths: Vec<String> =
                    executables(&prefix, &pkg).into_iter().map(|p| p.to_string_lossy().into_owned()).collect();
                paths.sort();
                for e in paths.iter().map(std::path::Path::new) {
                    if full_path {
                        out.push_str(&format!("{}\n", e.display()));
                    } else {
                        out.push_str(&format!("{pkg} {}\n", e.file_name().unwrap().to_string_lossy()));
                    }
                }
            }
            print(&out);
            Ok(0)
        }
        PkgCmd::Xml { tag, package_name } => {
            let Some(prefix) = idx.package_prefix(&package_name) else { bail!("Package not found") };
            let xml = std::fs::read_to_string(prefix.join("share").join(&package_name).join("package.xml"))?;
            match tag {
                None => print(&xml),
                Some(t) => {
                    let open = format!("<{t}");
                    let close = format!("</{t}>");
                    let mut rest = xml.as_str();
                    while let Some(i) = rest.find(&open) {
                        let after = &rest[i..];
                        let Some(gt) = after.find('>') else { break };
                        let Some(end) = after.find(&close) else { break };
                        println(after[gt + 1..end].trim());
                        rest = &after[end + close.len()..];
                    }
                }
            }
            Ok(0)
        }
    }
}

pub fn run_exec(ctx: &Ctx, a: RunArgs) -> Result<i32> {
    use crate::cmd::select::interactive_select;
    let idx = &ctx.registry().index;
    let package = match a.package_name {
        Some(p) => p,
        None => {
            let mut packages: Vec<String> = idx.packages().into_iter().map(|(name, _)| name).collect();
            packages.sort();
            if packages.is_empty() {
                bail!("No packages found");
            }
            interactive_select(&packages, "Select package:").ok_or_else(|| anyhow::anyhow!("No package selected"))?
        }
    };
    let Some(prefix) = idx.package_prefix(&package) else {
        bail!("Package '{package}' not found");
    };
    let available = executables(&prefix, &package);
    let executable = match a.executable_name {
        Some(e) => e,
        None => {
            let mut names: Vec<String> = available.iter().filter_map(|p| Some(p.file_name()?.to_string_lossy().into_owned())).collect();
            names.sort();
            if names.is_empty() {
                bail!("No executables found in package '{package}'");
            }
            interactive_select(&names, "Select executable:").ok_or_else(|| anyhow::anyhow!("No executable selected"))?
        }
    };
    let matches: Vec<PathBuf> = available
        .into_iter()
        .filter(|p| p.file_name().is_some_and(|f| f == executable.as_str()))
        .collect();
    let exe = match matches.as_slice() {
        [] => bail!("No executable found"),
        [one] => one.clone(),
        many => bail!(
            "Multiple executables found:\n{}",
            many.iter().map(|p| format!("- {}", p.display())).collect::<Vec<_>>().join("\n")
        ),
    };
    let argv = crate::argparse::remainder().unwrap_or(&a.argv);
    Ok(super::run::run_executable(&exe, argv, a.prefix.as_deref()))
}
