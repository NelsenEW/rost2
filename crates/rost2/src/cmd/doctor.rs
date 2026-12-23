//! `ros2 doctor` / `ros2 wtf` (ros2doctor): setup checks, reports and the
//! `hello` multi-machine connectivity verb.
//!
//! The checks and reports run in the order of ros2doctor's entry points and
//! print exactly what the Python implementation prints. Warnings go to stderr
//! in Python's `warnings` format (`<file>: <line>: UserWarning: <msg>`), with
//! the ros2doctor source locations of the Lyrical release and Python's
//! "print once per location and text" filtering.

use crate::ctx::{Ctx, GraphOpts, print};
use anyhow::Result;
use clap::{Args, Subcommand};
use rost2_core::format::py;
use rost2_dds::graph::{Endpoint, Graph, Kind};
use rost2_dds::qos::{Dur, Live, Nanos, Qos, Rel};
use std::cell::RefCell;
use std::collections::HashSet;
use std::fmt::Write as _;

#[derive(Args, Debug)]
pub struct DoctorArgs {
    /// Print all reports.
    #[arg(long, short = 'r')]
    pub report: bool,
    /// Print reports of failed checks only.
    #[arg(long)]
    pub report_failed: bool,
    /// Exclude package checks or report.
    #[arg(long)]
    pub exclude_packages: bool,
    /// Include warnings as failed checks. Warnings are ignored by default.
    #[arg(long)]
    pub include_warnings: bool,
    #[command(subcommand)]
    pub verb: Option<DoctorVerb>,
}

#[derive(Subcommand, Debug)]
pub enum DoctorVerb {
    /// Check network connectivity between multiple hosts
    Hello(super::doctor_hello::HelloArgs),
}

pub fn run(ctx: &Ctx, a: DoctorArgs) -> Result<i32> {
    if let Some(DoctorVerb::Hello(h)) = a.verb {
        return super::doctor_hello::run(ctx, h);
    }
    let mut d = Doctor::new(ctx);
    if a.report {
        let reports = d.generate_reports(None, a.exclude_packages);
        for r in &reports {
            print(&r.format());
        }
        print(&warning_notice());
        return Ok(0);
    }
    let (fail_categories, fail, total) = d.run_checks(a.include_warnings, a.exclude_packages);
    if fail > 0 {
        print(&format!("\n{fail}/{total} check(s) failed\n\nFailed modules: {}\n", fail_categories.join(" ")));
    } else {
        print(&format!("\nAll {total} checks passed\n\n"));
    }
    if a.report_failed && fail != 0 {
        let reports = d.generate_reports(Some(&fail_categories), false);
        for r in &reports {
            print(&r.format());
        }
    }
    Ok(0)
}

// ---------------------------------------------------------------------------
// warnings

/// Python `warnings.warn` with ros2doctor's custom format; repeated warnings
/// with the same text from the same source line are printed once (Python's
/// "default" warning action).
pub struct Warner {
    prefix: String,
    seen: RefCell<HashSet<(&'static str, u32, String)>>,
}

impl Warner {
    pub fn new() -> Warner {
        Warner { prefix: ros2doctor_dir(), seen: RefCell::new(HashSet::new()) }
    }

    pub fn warn(&self, file: &'static str, line: u32, msg: &str) {
        if !self.seen.borrow_mut().insert((file, line, msg.to_string())) {
            return;
        }
        eprintln!("{}/{file}: {line}: UserWarning: {msg}", self.prefix);
    }

    /// Python clears every `__warningregistry__` whenever the warning filters
    /// change; ros2doctor's PlatformReport does that (platform.processor()
    /// runs a subprocess, whose exec-path lookup uses catch_warnings).
    pub fn reset(&self) {
        self.seen.borrow_mut().clear();
    }

    pub fn error(&self, file: &'static str, line: u32, msg: &str) {
        self.warn(file, line, &format!("ERROR: {msg}"));
    }
}

/// Directory of the installed `ros2doctor` Python package (where Python's
/// warnings point), or the standard location of the sourced distro.
fn ros2doctor_dir() -> String {
    if let Some(pp) = std::env::var_os("PYTHONPATH") {
        for dir in std::env::split_paths(&pp) {
            let cand = dir.join("ros2doctor");
            if cand.join("api").is_dir() {
                return cand.to_string_lossy().into_owned();
            }
        }
    }
    let distro = std::env::var("ROS_DISTRO").unwrap_or_else(|_| "lyrical".into());
    format!("/opt/ros/{distro}/lib/python3.14/site-packages/ros2doctor")
}

/// A Python exception inside a check/report: the caller reports
/// "Fail to call <entry point> class functions.".
struct Raised;
type PyResult<T> = std::result::Result<T, Raised>;

// ---------------------------------------------------------------------------
// reports

pub struct Report {
    name: String,
    items: Vec<(String, String)>,
}

impl Report {
    fn new(name: &str) -> Report {
        Report { name: name.into(), items: vec![] }
    }

    fn add(&mut self, name: &str, value: impl Into<String>) {
        self.items.push((name.into(), value.into()));
    }

    /// `format_print`.
    fn format(&self) -> String {
        let mut s = format!("\n   {}\n", self.name);
        let max = self.items.iter().map(|(n, _)| n.chars().count()).max().unwrap_or(0);
        let pad = if max >= 8 { max + 4 } else { 8 };
        for (n, v) in &self.items {
            let _ = writeln!(s, "{n:<pad$}: {v}");
        }
        s
    }
}

#[derive(Default)]
struct CheckResult {
    error: u32,
    warning: u32,
}

const CHECKS: &[(&str, &str)] = &[
    ("NetworkCheck", "network"),
    ("PackageCheck", "package"),
    ("PlatformCheck", "platform"),
    ("QoSCompatibilityCheck", "middleware"),
    ("TopicCheck", "topic"),
];

const REPORTS: &[(&str, &str)] = &[
    ("ActionReport", "action"),
    ("EnvironmentReport", "environment"),
    ("NetworkReport", "network"),
    ("PackageReport", "package"),
    ("PlatformReport", "platform"),
    ("QoSCompatibilityReport", "middleware"),
    ("RMWReport", "middleware"),
    ("RosdistroReport", "platform"),
    ("ServiceReport", "service"),
    ("TopicReport", "topic"),
];

const SKIP_TOPICS: &[&str] = &["/parameter_events", "/rosout"];

struct Doctor<'a> {
    ctx: &'a Ctx,
    w: Warner,
    graph: Option<Option<Graph>>,
    rosdistro: Option<PyResult<Option<Rosdistro>>>,
}

impl<'a> Doctor<'a> {
    fn new(ctx: &'a Ctx) -> Doctor<'a> {
        Doctor { ctx, w: Warner::new(), graph: None, rosdistro: None }
    }

    fn run_checks(&mut self, include_warnings: bool, exclude_packages: bool) -> (Vec<String>, u32, u32) {
        let mut cats: Vec<String> = vec![];
        let (mut fail, mut total) = (0, 0);
        for (name, cat) in CHECKS {
            if exclude_packages && *name == "PackageCheck" {
                continue;
            }
            let r = match *name {
                "NetworkCheck" => Ok(self.network_check()),
                "PackageCheck" => self.package_check(),
                "PlatformCheck" => self.platform_check(),
                "QoSCompatibilityCheck" => self.qos_check(),
                _ => self.topic_check(),
            };
            match r {
                Ok(r) => {
                    if r.error > 0 || (include_warnings && r.warning > 0) {
                        fail += 1;
                        if !cats.iter().any(|c| c == cat) {
                            cats.push(cat.to_string());
                        }
                    }
                    total += 1;
                }
                Err(Raised) => self.w.warn("api/__init__.py", 220, &format!("Fail to call {name} class functions.")),
            }
        }
        (cats, fail, total)
    }

    fn generate_reports(&mut self, categories: Option<&[String]>, exclude_packages: bool) -> Vec<Report> {
        let mut out = vec![];
        for (name, cat) in REPORTS {
            if exclude_packages && *name == "PackageReport" {
                continue;
            }
            let r = match *name {
                "ActionReport" => self.action_report(),
                "EnvironmentReport" => Ok(environment_report()),
                "ServiceReport" => self.service_report(),
                "NetworkReport" => Ok(network_report()),
                "PackageReport" => self.package_report(),
                "PlatformReport" => {
                    self.w.reset();
                    Ok(platform_report())
                }
                "QoSCompatibilityReport" => self.qos_report(),
                "RMWReport" => Ok(rmw_report()),
                "RosdistroReport" => self.rosdistro_report(),
                _ => self.topic_report(),
            };
            match r {
                Ok(r) => {
                    if categories.is_none_or(|c| c.is_empty() || c.iter().any(|x| x == cat)) {
                        out.push(r);
                    }
                }
                Err(Raised) => self.w.warn("api/__init__.py", 260, &format!("Fail to call {name} class functions.")),
            }
        }
        out
    }

    // ---- graph ------------------------------------------------------------

    fn graph(&mut self) -> PyResult<&Graph> {
        if self.graph.is_none() {
            self.graph = Some(self.ctx.graph(&GraphOpts::default()).ok());
        }
        self.graph.as_ref().unwrap().as_ref().ok_or(Raised)
    }

    /// `get_topic_names(skip_topics)`.
    fn topic_names(&mut self, skip: &[&str]) -> PyResult<Vec<String>> {
        Ok(self.graph()?.topics(true).into_keys().filter(|t| !skip.contains(&t.as_str())).collect())
    }

    fn endpoints(g: &Graph, topic: &str, kind: Kind) -> Vec<Endpoint> {
        // rmw_dds_common's graph cache keeps endpoints in a map keyed by GID.
        let mut v: Vec<Endpoint> = g.topic_endpoints(topic, kind).into_iter().cloned().collect();
        v.sort_by(|a, b| a.gid.cmp(&b.gid));
        v
    }

    // ---- topic ------------------------------------------------------------

    fn topic_check(&mut self) -> PyResult<CheckResult> {
        let mut r = CheckResult::default();
        let topics = self.topic_names(SKIP_TOPICS)?;
        let g = self.graph()?;
        let counts: Vec<(String, usize, usize)> = topics
            .into_iter()
            .map(|t| {
                let p = g.topic_endpoints(&t, Kind::Writer).len();
                let s = g.topic_endpoints(&t, Kind::Reader).len();
                (t, p, s)
            })
            .collect();
        for (t, p, s) in counts {
            if p > 0 && s == 0 {
                self.w.warn("api/topic.py", 42, &format!("Publisher without subscriber detected on {t}."));
                r.warning += 1;
            } else if s > 0 && p == 0 {
                self.w.warn("api/topic.py", 45, &format!("Subscriber without publisher detected on {t}."));
                r.warning += 1;
            }
        }
        Ok(r)
    }

    fn topic_report(&mut self) -> PyResult<Report> {
        let mut rep = Report::new("TOPIC LIST");
        let topics = self.topic_names(SKIP_TOPICS)?;
        if topics.is_empty() {
            rep.add("topic", "none");
            rep.add("publisher count", "0");
            rep.add("subscriber count", "0");
        }
        let g = self.graph()?;
        for t in topics {
            rep.add("topic", t.clone());
            rep.add("publisher count", g.topic_endpoints(&t, Kind::Writer).len().to_string());
            rep.add("subscriber count", g.topic_endpoints(&t, Kind::Reader).len().to_string());
        }
        Ok(rep)
    }

    // ---- actions, services ------------------------------------------------

    fn action_report(&mut self) -> PyResult<Report> {
        let mut rep = Report::new("ACTION LIST");
        let g = self.graph()?;
        let actions = g.actions();
        if actions.is_empty() {
            rep.add("action", "none");
            rep.add("action server count", "0");
            rep.add("action client count", "0");
        }
        let nodes: std::collections::BTreeSet<String> = g.node_names(true).into_iter().collect();
        let infos: Vec<_> = nodes.iter().filter_map(|n| g.node_interfaces(n)).collect();
        for a in actions.into_keys() {
            let clients = infos.iter().filter(|i| i.action_clients.contains_key(&a)).count();
            let servers = infos.iter().filter(|i| i.action_servers.contains_key(&a)).count();
            // ros2doctor labels the two counts the wrong way round.
            rep.add("action", a);
            rep.add("action server count", clients.to_string());
            rep.add("action client count", servers.to_string());
        }
        Ok(rep)
    }

    fn service_report(&mut self) -> PyResult<Report> {
        let mut rep = Report::new("SERVICE LIST");
        let g = self.graph()?;
        let services = g.services(true);
        if services.is_empty() {
            rep.add("service", "none");
            rep.add("service count", "0");
            rep.add("client count", "0");
        }
        for s in services.into_keys() {
            let dds = rost2_dds::names::service_request_dds(&s);
            let clients = g.endpoints.iter().filter(|e| e.dds_topic == dds && e.kind == Kind::Writer).count();
            let servers = g.service_servers(&s).len();
            rep.add("service", s);
            rep.add("service count", servers.to_string());
            rep.add("client count", clients.to_string());
        }
        Ok(rep)
    }

    // ---- QoS --------------------------------------------------------------

    fn qos_pairs(&mut self) -> PyResult<Vec<(String, Endpoint, Endpoint)>> {
        let topics = self.topic_names(&[])?;
        let g = self.graph()?;
        let mut out = vec![];
        for t in topics {
            let pubs = Self::endpoints(g, &t, Kind::Writer);
            let subs = Self::endpoints(g, &t, Kind::Reader);
            for p in &pubs {
                for s in &subs {
                    out.push((t.clone(), p.clone(), s.clone()));
                }
            }
        }
        Ok(out)
    }

    fn qos_check(&mut self) -> PyResult<CheckResult> {
        let mut r = CheckResult::default();
        for (t, p, s) in self.qos_pairs()? {
            let (c, reason) = qos_check_compatible(&p.qos, &s.qos);
            let msg = strip_leading_warning_or_error(&reason);
            match c {
                Compat::Warning => {
                    self.w.warn("api/qos_compatibility.py", 47, &format!("QoS compatibility warning found on topic '{t}': {msg}"));
                    r.warning += 1;
                }
                Compat::Error => {
                    self.w.error("api/qos_compatibility.py", 51, &format!("QoS compatibility error found on topic '{t}': {msg}"));
                    r.error += 1;
                }
                Compat::Ok => {}
            }
        }
        Ok(r)
    }

    fn qos_report(&mut self) -> PyResult<Report> {
        let mut rep = Report::new("QOS COMPATIBILITY LIST");
        let pairs = self.qos_pairs()?;
        let g = self.graph()?;
        let node = |e: &Endpoint| g.node_of(&e.gid).map(|n| n.name.clone()).unwrap_or_else(|| "_CREATED_BY_BARE_DDS_APP_".into());
        for (t, p, s) in &pairs {
            let (c, reason) = qos_check_compatible(&p.qos, &s.qos);
            rep.add("topic [type]", format!("{t} [{}]", rost2_core::idl::dds_to_ros_type(&p.dds_type)));
            rep.add("publisher node", node(p));
            rep.add("subscriber node", node(s));
            rep.add("compatibility status", if c == Compat::Ok { "OK".to_string() } else { reason });
        }
        if rep.items.is_empty() {
            rep.add("compatibility status", "No publisher/subscriber pairs found");
        }
        Ok(rep)
    }

    // ---- rosdistro --------------------------------------------------------

    /// The rosdistro index + distribution file of `$ROS_DISTRO`, fetched once.
    /// `Ok(None)`: a message was printed and the caller's helper returned
    /// None. `Err`: Python raised (network/parse failure).
    fn load_rosdistro(&mut self) -> PyResult<Option<Rosdistro>> {
        if self.rosdistro.is_none() {
            self.rosdistro = Some(Rosdistro::load());
        }
        match self.rosdistro.as_ref().unwrap() {
            Ok(r) => Ok(r.clone()),
            Err(Raised) => Err(Raised),
        }
    }

    /// `_check_platform_helper` (api/platform.py).
    fn platform_helper(&mut self) -> PyResult<Option<Rosdistro>> {
        let Some(distro) = std::env::var("ROS_DISTRO").ok().filter(|d| !d.is_empty()) else {
            self.w.error("api/platform.py", 39, "ROS_DISTRO is not set.");
            return Ok(None);
        };
        if index_url().is_empty() {
            self.w.error(
                "api/platform.py",
                44,
                "Unable to access ROSDISTRO_INDEX_URL or DEFAULT_INDEX_URL. Check network setting to make sure machine is connected to internet.",
            );
            return Ok(None);
        }
        let idx = Rosdistro::load_index()?;
        let name = distro.to_lowercase();
        if !idx.distributions.iter().any(|(n, _)| *n == name) {
            self.w.warn("api/platform.py", 51, &format!("Distribution name {name} is not found"));
            return Ok(None);
        }
        let r = self.load_rosdistro()?;
        Ok(r)
    }

    fn platform_check(&mut self) -> PyResult<CheckResult> {
        let mut r = CheckResult::default();
        let Some(rd) = self.platform_helper()? else {
            self.w.error("api/platform.py", 71, "Missing rosdistro info. Unable to check platform.");
            r.error += 1;
            return Ok(r);
        };
        match rd.info_str("distribution_status").as_deref() {
            Some("prerelease") => {
                self.w.warn(
                    "api/platform.py",
                    78,
                    &format!(
                        "Distribution {} is not fully supported or tested. To get more consistent features, download a stable version at https://docs.ros.org",
                        rd.name
                    ),
                );
                r.warning += 1;
            }
            Some("end-of-life") => {
                self.w.warn(
                    "api/platform.py",
                    84,
                    &format!(
                        "Distribution {} is no longer supported or deprecated. To get the latest features, download the new versions at https://docs.ros.org",
                        rd.name
                    ),
                );
                r.warning += 1;
            }
            _ => {}
        }
        Ok(r)
    }

    fn rosdistro_report(&mut self) -> PyResult<Report> {
        let mut rep = Report::new("ROS 2 INFORMATION");
        let Some(rd) = self.platform_helper()? else { return Ok(rep) };
        rep.add("distribution name", rd.name.clone());
        rep.add("distribution type", rd.info_str("distribution_type").unwrap_or_else(|| "None".into()));
        rep.add("distribution status", rd.info_str("distribution_status").unwrap_or_else(|| "None".into()));
        let platforms = rd.release_platforms.as_ref().map(yaml_repr).unwrap_or_else(|| "None".into());
        rep.add("release platforms", platforms);
        Ok(rep)
    }

    // ---- packages ---------------------------------------------------------

    /// `get_distro_package_versions` (api/package.py).
    fn distro_package_versions(&mut self) -> PyResult<Option<Vec<(String, Option<String>)>>> {
        let Some(distro) = std::env::var("ROS_DISTRO").ok().filter(|d| !d.is_empty()) else {
            self.w.error("api/package.py", 40, "ROS_DISTRO is not set.");
            return Ok(None);
        };
        if index_url().is_empty() {
            self.w.error(
                "api/package.py",
                45,
                "Unable to access ROSDISTRO_INDEX_URL or DEFAULT_INDEX_URL. Check network setting to make sure machine is connected to internet.",
            );
            return Ok(None);
        }
        let idx = Rosdistro::load_index()?;
        let name = distro.to_lowercase();
        if !idx.distributions.iter().any(|(n, _)| *n == name) {
            // rosdistro.get_distribution raises RuntimeError("Unknown release")
            return Err(Raised);
        }
        let rd = self.load_rosdistro()?.ok_or(Raised)?;
        Ok(Some(rd.package_versions.clone()))
    }

    fn package_check(&mut self) -> PyResult<CheckResult> {
        let mut r = CheckResult::default();
        let distro = self.distro_package_versions()?;
        if distro.as_ref().is_none_or(|d| d.is_empty()) {
            self.w.error("api/package.py", 160, "distro packages info is not found.");
            r.error += 1;
        }
        let local = local_package_versions()?;
        if local.is_empty() {
            self.w.error("api/package.py", 164, "local package info is not found.");
            r.error += 1;
        }
        if r.error != 0 {
            return Ok(r);
        }
        self.compare_versions(&mut r, &local, &distro.unwrap())?;
        Ok(r)
    }

    fn compare_versions(&mut self, r: &mut CheckResult, local: &[(String, String)], distro: &[(String, Option<String>)]) -> PyResult<()> {
        let lookup = |name: &str| -> String { distro.iter().rev().find(|(n, _)| n == name).and_then(|(_, v)| v.clone()).unwrap_or_default() };
        let mut missing_req = vec![];
        let mut missing_local = vec![];
        let (mut local_ver, mut latest_ver): (Option<String>, Option<String>) = (None, None);
        for (name, local_str) in local {
            if local_str.is_empty() {
                missing_local.push(name.clone());
            }
            let latest_str = lookup(name);
            if latest_str.is_empty() {
                missing_req.push(name.clone());
            }
            if local_str.is_empty() || latest_str.is_empty() {
                continue;
            }
            match pep440_base_version(local_str) {
                Some(v) => local_ver = Some(v),
                None => self.w.warn("api/package.py", 122, &format!("Failed to parse local version '{local_str}' of package '{name}'")),
            }
            match pep440_base_version(&latest_str) {
                Some(v) => latest_ver = Some(v),
                None => self.w.warn("api/package.py", 126, &format!("Failed to parse latest version '{latest_str}' of package '{name}'")),
            }
            // UnboundLocalError in Python when the first parse ever failed.
            let (Some(lv), Some(tv)) = (&local_ver, &latest_ver) else { return Err(Raised) };
            if lv < tv {
                self.w.warn("api/package.py", 129, &format!("{name} has been updated to a new version. local: {lv} < latest: {tv}"));
                r.warning += 1;
            }
        }
        if !missing_req.is_empty() {
            self.w.warn(
                "api/package.py",
                137,
                &format!(
                    "Cannot find the latest versions of packages: {}. Use `ros2 doctor --report` to see full list.",
                    textwrap_shorten(&missing_req.join(" "), 100)
                ),
            );
        }
        if !missing_local.is_empty() {
            self.w.warn(
                "api/package.py",
                143,
                &format!(
                    "Cannot find local versions of packages: {}. Use `ros2 doctor --report` to see full list.",
                    textwrap_shorten(&missing_local.join(" "), 100)
                ),
            );
        }
        Ok(())
    }

    fn package_report(&mut self) -> PyResult<Report> {
        let mut rep = Report::new("PACKAGE VERSIONS");
        let local = local_package_versions()?;
        let distro = self.distro_package_versions()?;
        let Some(distro) = distro.filter(|d| !d.is_empty()) else { return Ok(rep) };
        if local.is_empty() {
            return Ok(rep);
        }
        for (name, local_ver) in &local {
            let latest = distro.iter().rev().find(|(n, _)| n == name).and_then(|(_, v)| v.clone()).unwrap_or_default();
            let local_ver = if local_ver.is_empty() { String::new() } else { pep440_base_version(local_ver).ok_or(Raised)? };
            let latest = if latest.is_empty() { "N/A".to_string() } else { pep440_base_version(&latest).ok_or(Raised)? };
            rep.add(name, format!("latest={latest}, local={local_ver}"));
        }
        Ok(rep)
    }

    // ---- network ----------------------------------------------------------

    fn network_check(&mut self) -> CheckResult {
        let mut r = CheckResult::default();
        let (mut lo, mut non_lo, mut mc) = (false, false, false);
        for ifc in net::interfaces() {
            if let Some(f) = net::if_flags(&ifc.name) {
                if f & net::IFF_LOOPBACK != 0 {
                    lo = true;
                } else {
                    non_lo = true;
                }
                if f & net::IFF_MULTICAST != 0 {
                    mc = true;
                }
            }
        }
        if !lo {
            self.w.error("api/network.py", 103, "No loopback IP address is found.");
            r.error += 1;
        }
        if !non_lo {
            self.w.warn("api/network.py", 106, "Only loopback IP address is found.");
            r.warning += 1;
        }
        if !mc {
            self.w.warn("api/network.py", 109, "No multicast IP address is found.");
            r.warning += 1;
        }
        r
    }
}

/// `print_warning_notice`.
fn warning_notice() -> String {
    let bar = "=".repeat(80);
    // str.center(80): with an odd margin the extra space goes to the right.
    let center = |t: &str| {
        let left = (80usize.saturating_sub(t.len())) / 2;
        format!("{:<80}", format!("{}{t}", " ".repeat(left)))
    };
    format!(
        "\n{bar}\n{}\n{bar}\n{}\n{}\n{bar}\n\n",
        center("!!! WARNING !!!"),
        center("The report includes all ROS 2 endpoint information and system platform information."),
        center("Please review the report before sharing, as it may contain sensitive or private data."),
    )
}

const ROS_ENV: &[&str] = &[
    "RCL_LOGGING_SPDLOG_EXPERIMENTAL_OLD_FLUSHING_BEHAVIOR",
    "ROS_AUTOMATIC_DISCOVERY_RANGE",
    "ROS_DISABLE_LOANED_MESSAGES",
    "ROS_DOMAIN_ID",
    "ROS_DISTRO",
    "ROS_HOME",
    "ROS_LOG_DIR",
    "ROS_SECURITY_ENABLE",
    "ROS_SECURITY_ENCLAVE_OVERRIDE",
    "ROS_SECURITY_KEYSTORE",
    "ROS_SECURITY_LOG_FILE",
    "ROS_SECURITY_LOG_PUBLISH",
    "ROS_SECURITY_LOG_VERBOSITY",
    "ROS_SECURITY_STRATEGY",
    "ROS_STATIC_PEERS",
    "ROS_TRACE_DIR",
    "RMW_IMPLEMENTATION",
    "TRACETOOLS_RUNTIME_DISABLE",
];

const RCUTILS_ENV: &[&str] = &[
    "RCUTILS_COLORIZED_OUTPUT",
    "RCUTILS_CONSOLE_OUTPUT_FORMAT",
    "RCUTILS_CONSOLE_STDOUT_LINE_BUFFERED",
    "RCUTILS_LOGGING_BUFFERED_STREAM",
    "RCUTILS_LOGGING_USE_STDOUT",
];

/// `RMW_ENVIRONMENT_VARIABLES`.
fn rmw_env(rmw: &str) -> &'static [&'static str] {
    match rmw {
        "rmw_connextdds" => &[
            "RMW_CONNEXT_CYCLONE_COMPATIBILITY_MODE",
            "RMW_CONNEXT_DISABLE_RELIABILITY_OPTIMIZATIONS",
            "RMW_CONNEXT_DISABLE_FAST_ENDPOINT_DISCOVERY",
            "RMW_CONNEXT_DISABLE_LARGE_DATA_OPTIMIZATIONS",
            "RMW_CONNEXT_ENDPOINT_QOS_OVERRIDE_POLICY",
            "RMW_CONNEXT_INITIAL_PEERS",
            "RMW_CONNEXT_LEGACY_RMW_COMPATIBILITY_MODE",
            "RMW_CONNEXT_PARTICIPANT_QOS_OVERRIDE_POLICY",
            "RMW_CONNEXT_REQUEST_REPLY_MAPPING",
            "RMW_CONNEXT_USER_TOPICS_PUBLISH_MODE",
            "RMW_CONNEXT_USE_DEFAULT_PUBLISH_MODE",
        ],
        "rmw_cyclonedds_cpp" => &["CYCLONEDDS_URI"],
        "rmw_fastrtps_cpp" | "rmw_fastrtps_dynamic_cpp" => &[
            "FASTDDS_BUILTIN_TRANSPORTS",
            "FASTDDS_DEFAULT_PROFILES_FILE",
            "FASTRTPS_DEFAULT_PROFILES_FILE",
            "RMW_FASTRTPS_PUBLICATION_MODE",
            "RMW_FASTRTPS_USE_QOS_FROM_XML",
        ],
        "rmw_zenoh_cpp" => &["RUST_LOG", "ZENOH_CONFIG_OVERRIDE", "ZENOH_ROUTER_CHECK_ATTEMPTS", "ZENOH_ROUTER_CONFIG_URI", "ZENOH_SESSION_CONFIG_URI"],
        _ => &[],
    }
}

fn environment_report() -> Report {
    let mut env: Vec<(String, String)> =
        std::env::vars_os().map(|(k, v)| (k.to_string_lossy().into_owned(), v.to_string_lossy().into_owned())).collect();
    env.sort();
    let pick = |names: &[&str]| env.iter().filter(|(k, _)| names.contains(&k.as_str())).map(|(k, v)| format!("{k}={v}")).collect::<Vec<_>>().join(", ");
    let mut rep = Report::new("ROS ENVIRONMENT");
    rep.add("ROS environment variables", pick(ROS_ENV));
    rep.add("rcutils environment variables", pick(RCUTILS_ENV));
    let rmw = rmw_env(&rmw_identifier());
    if !rmw.is_empty() {
        rep.add("rmw environment variables", pick(rmw));
    }
    rep
}

fn network_report() -> Report {
    let mut rep = Report::new("NETWORK CONFIGURATION");
    for ifc in net::interfaces() {
        let list = |v: &[String]| format!("[{}]", v.iter().map(|s| py::str_repr(s)).collect::<Vec<_>>().join(", "));
        if let Some(a) = &ifc.inet {
            rep.add("inet", a.clone());
        }
        if !ifc.inet4.is_empty() {
            rep.add("inet4", list(&ifc.inet4));
        }
        if let Some(e) = &ifc.ether {
            rep.add("ether", e.clone());
        }
        if !ifc.inet6.is_empty() {
            rep.add("inet6", list(&ifc.inet6));
        }
        if let Some(m) = &ifc.netmask {
            rep.add("netmask", m.clone());
        }
        rep.add("device", ifc.name.clone());
        if let Some(f) = net::if_flags(&ifc.name) {
            rep.add("flags", net::flags_str(f));
        }
        if let Some(m) = net::if_mtu(&ifc.name).filter(|m| *m != 0) {
            rep.add("mtu", m.to_string());
        }
        if let Some(b) = &ifc.broadcast {
            rep.add("broadcast", b.clone());
        }
    }
    rep
}

fn platform_report() -> Report {
    let u = net::uname();
    let mut rep = Report::new("PLATFORM INFORMATION");
    rep.add("system", u.sysname.clone());
    rep.add("platform info", python_platform(&u));
    rep.add("release", u.release.clone());
    rep.add("processor", python_processor());
    rep
}

/// Python `platform.processor()`: `uname -p`, with "unknown" as "".
fn python_processor() -> String {
    let out = std::process::Command::new("uname").arg("-p").stderr(std::process::Stdio::null()).output();
    let p = out.map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string()).unwrap_or_default();
    if p == "unknown" { String::new() } else { p }
}

fn rmw_report() -> Report {
    let mut rep = Report::new("RMW MIDDLEWARE");
    rep.add("middleware name", rmw_identifier());
    rep
}

/// `rclpy.utilities.get_rmw_implementation_identifier()`.
pub fn rmw_identifier() -> String {
    std::env::var("RMW_IMPLEMENTATION").ok().filter(|s| !s.is_empty()).unwrap_or_else(|| "rmw_fastrtps_cpp".into())
}

/// Python `platform.platform()` on Linux:
/// `<system>-<release>-<machine>-with-<libc><version>`.
fn python_platform(u: &net::Uname) -> String {
    let libc = net::libc_version().map(|v| format!("glibc{v}")).unwrap_or_default();
    let parts = [u.sysname.as_str(), u.release.as_str(), u.machine.as_str(), "with", libc.as_str()];
    let mut p = parts.iter().filter(|s| !s.is_empty()).map(|s| s.trim()).collect::<Vec<_>>().join("-");
    for c in [' '] {
        p = p.replace(c, "_");
    }
    for c in ['/', '\\', ':', ';', '"', '(', ')'] {
        p = p.replace(c, "-");
    }
    p = p.replace("unknown", "");
    while p.contains("--") {
        p = p.replace("--", "-");
    }
    while p.ends_with('-') {
        p.pop();
    }
    p
}

// ---------------------------------------------------------------------------
// QoS compatibility (rmw_dds_common::qos_profile_check_compatible)

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Compat {
    Ok,
    Warning,
    Error,
}

/// `None` (infinite) is a real value; `Some(0)` is the rmw "default"/unspecified.
fn is_default(n: Nanos) -> bool {
    n == Some(0)
}

fn total(n: Nanos) -> i128 {
    n.map(i128::from).unwrap_or(i64::MAX as i128)
}

fn rel_str(r: Rel) -> &'static str {
    match r {
        Rel::SystemDefault => "system_default",
        Rel::Reliable => "reliable",
        Rel::BestEffort => "best_effort",
        Rel::BestAvailable => "best_available",
        Rel::Unknown => "unknown",
    }
}

fn dur_str(d: Dur) -> &'static str {
    match d {
        Dur::SystemDefault => "system_default",
        Dur::TransientLocal => "transient_local",
        Dur::Volatile => "volatile",
        Dur::BestAvailable => "best_available",
        Dur::Unknown => "unknown",
    }
}

fn live_str(l: Live) -> &'static str {
    match l {
        Live::SystemDefault => "system_default",
        Live::Automatic => "automatic",
        Live::ManualByTopic => "manual_by_topic",
        Live::BestAvailable => "best_available",
        Live::Unknown => "unknown",
    }
}

pub fn qos_check_compatible(p: &Qos, s: &Qos) -> (Compat, String) {
    let mut c = Compat::Ok;
    let mut reason = String::new();
    let mut err = |m: &str, reason: &mut String| {
        c = Compat::Error;
        reason.push_str(m);
    };
    if p.reliability == Rel::BestEffort && s.reliability == Rel::Reliable {
        err("ERROR: Best effort publisher and reliable subscription;", &mut reason);
    }
    if p.durability == Dur::Volatile && s.durability == Dur::TransientLocal {
        err("ERROR: Volatile publisher and transient local subscription;", &mut reason);
    }
    if is_default(p.deadline) && !is_default(s.deadline) {
        err("ERROR: Subscription has a deadline, but publisher does not;", &mut reason);
    }
    if !is_default(p.deadline) && !is_default(s.deadline) && total(s.deadline) < total(p.deadline) {
        err("ERROR: Subscription deadline is less than publisher deadline;", &mut reason);
    }
    if p.liveliness == Live::Automatic && s.liveliness == Live::ManualByTopic {
        err("ERROR: Publisher's liveliness is automatic and subscription's is manual by topic;", &mut reason);
    }
    if is_default(p.lease) && !is_default(s.lease) {
        err("ERROR: Subscription has a liveliness lease duration, but publisher does not;", &mut reason);
    }
    if !is_default(p.lease) && !is_default(s.lease) && total(s.lease) < total(p.lease) {
        err("ERROR: Subscription liveliness lease duration is less than publisher;", &mut reason);
    }
    if c == Compat::Ok {
        let rel_unk = |r: Rel| matches!(r, Rel::SystemDefault | Rel::Unknown);
        let dur_unk = |d: Dur| matches!(d, Dur::SystemDefault | Dur::Unknown);
        let live_unk = |l: Live| matches!(l, Live::SystemDefault | Live::Unknown);
        let mut warn = |m: String| {
            c = Compat::Warning;
            reason.push_str(&m);
        };
        let (pr, sr) = (rel_str(p.reliability), rel_str(s.reliability));
        if rel_unk(p.reliability) && rel_unk(s.reliability) {
            warn(format!("WARNING: Publisher reliability is {pr} and subscription reliability is {sr};"));
        } else if rel_unk(p.reliability) && s.reliability == Rel::Reliable {
            warn(format!("WARNING: Reliable subscription, but publisher is {pr};"));
        } else if p.reliability == Rel::BestEffort && rel_unk(s.reliability) {
            warn(format!("WARNING: Best effort publisher, but subscription is {sr};"));
        }
        let (pd, sd) = (dur_str(p.durability), dur_str(s.durability));
        if dur_unk(p.durability) && dur_unk(s.durability) {
            warn(format!("WARNING: Publisher durabilty is {pd} and subscription durability is {sd};"));
        } else if dur_unk(p.durability) && s.durability == Dur::TransientLocal {
            warn(format!("WARNING: Transient local subscription, but publisher is {pd};"));
        } else if p.durability == Dur::Volatile && dur_unk(s.durability) {
            warn(format!("WARNING: Volatile publisher, but subscription is {sd};"));
        }
        let (pl, sl) = (live_str(p.liveliness), live_str(s.liveliness));
        if live_unk(p.liveliness) && live_unk(s.liveliness) {
            warn(format!("WARNING: Publisher liveliness is {pl} and subscription liveliness is {sl};"));
        } else if live_unk(p.liveliness) && s.liveliness == Live::ManualByTopic {
            warn(format!("WARNING: Subscription's liveliness is manual by topic, but publisher's is {pl};"));
        } else if p.liveliness == Live::Automatic && live_unk(s.liveliness) {
            warn(format!("WARNING: Publisher's liveliness is automatic, but subscription's is {sl};"));
        }
    }
    (c, reason)
}

/// `^(?i:warning|error): (.*)` → the captured rest.
fn strip_leading_warning_or_error(s: &str) -> String {
    let lower = s.to_ascii_lowercase();
    for p in ["warning: ", "error: "] {
        if lower.starts_with(p) {
            // `.` does not match newlines.
            let rest = &s[p.len()..];
            return rest.split('\n').next().unwrap_or("").to_string();
        }
    }
    s.to_string()
}

// ---------------------------------------------------------------------------
// local packages, versions

/// `get_local_package_versions`: ament index `packages` resources in
/// `AMENT_PREFIX_PATH` order (directory order within a prefix, like
/// `os.listdir`), first prefix wins; version from `share/<pkg>/package.xml`.
fn local_package_versions() -> PyResult<Vec<(String, String)>> {
    let app = std::env::var("AMENT_PREFIX_PATH").map_err(|_| Raised)?;
    let mut seen = HashSet::new();
    let mut out = vec![];
    for prefix in app.split(':').filter(|p| !p.is_empty()) {
        let dir = std::path::Path::new(prefix).join("share/ament_index/resource_index/packages");
        let Ok(rd) = std::fs::read_dir(&dir) else { continue };
        for e in rd.flatten() {
            let name = e.file_name().to_string_lossy().into_owned();
            if name.starts_with('.') || e.path().is_dir() || !seen.insert(name.clone()) {
                continue;
            }
            let dir = std::path::Path::new(prefix).join("share").join(&name);
            let file = dir.join("package.xml");
            let dir = dir.display();
            let version = match std::fs::read_to_string(&file) {
                Err(_) => {
                    print(&format!(
                        "Warning: Could not read package at {dir}: Path \"{dir}\" is neither a directory containing a \"package.xml\" file nor a file\n"
                    ));
                    String::new()
                }
                Ok(xml) => package_xml_version(&xml).unwrap_or_else(|e| {
                    print(&format!("Error parsing {dir}: Error(s) in package '{}':\n{e}\n", file.display()));
                    String::new()
                }),
            };
            out.push((name, version));
        }
    }
    Ok(out)
}

/// `<version>` of a package.xml; `Err` is catkin_pkg's complaint.
fn package_xml_version(xml: &str) -> std::result::Result<String, String> {
    let re = regex::Regex::new(r"(?s)<version(?:\s[^>]*)?>(.*?)</version>").expect("valid regex");
    let mut found = re.captures_iter(xml);
    let (Some(c), None) = (found.next(), found.next()) else {
        return Err("The manifest must contain exactly one \"version\" tag".into());
    };
    let v = c[1].trim().to_string();
    let ok = regex::Regex::new(r"^[0-9]+\.[0-9]+\.[0-9]+$").expect("valid regex").is_match(&v);
    if ok { Ok(v) } else { Err(format!("Package version \"{v}\" does not follow version conventions")) }
}

/// `packaging.version.parse(s).base_version` (PEP 440), None if invalid.
pub fn pep440_base_version(s: &str) -> Option<String> {
    let re = regex::Regex::new(
        r"(?ix)^\s*v?
        (?:(?P<epoch>[0-9]+)!)?
        (?P<release>[0-9]+(?:\.[0-9]+)*)
        (?P<pre>[-_\.]?(?:a|b|c|rc|alpha|beta|pre|preview)[-_\.]?[0-9]*)?
        (?P<post>(?:-[0-9]+)|(?:[-_\.]?(?:post|rev|r)[-_\.]?[0-9]*))?
        (?P<dev>[-_\.]?dev[-_\.]?[0-9]*)?
        (?:\+[a-z0-9]+(?:[-_\.][a-z0-9]+)*)?
        \s*$",
    )
    .ok()?;
    let c = re.captures(s)?;
    let release = c.name("release")?.as_str().split('.').map(|p| p.trim_start_matches('0')).map(|p| if p.is_empty() { "0" } else { p }).collect::<Vec<_>>().join(".");
    let epoch = c.name("epoch").map(|e| e.as_str().trim_start_matches('0')).filter(|e| !e.is_empty());
    Some(match epoch {
        Some(e) => format!("{e}!{release}"),
        None => release,
    })
}

/// `textwrap.shorten(text, width)` with the default `' [...]'` placeholder.
pub fn textwrap_shorten(text: &str, width: usize) -> String {
    let words: Vec<&str> = text.split_whitespace().collect();
    let joined = words.join(" ");
    if joined.chars().count() <= width {
        return joined;
    }
    let mut k = words.len();
    while k > 0 {
        let s = words[..k].join(" ");
        if s.chars().count() + 6 <= width {
            return format!("{s} [...]");
        }
        k -= 1;
    }
    "[...]".into()
}

/// Python `repr()` of a PyYAML-loaded value.
fn yaml_repr(y: &yaml_rust2::Yaml) -> String {
    use yaml_rust2::Yaml;
    match y {
        Yaml::String(s) => py::str_repr(s),
        Yaml::Integer(i) => i.to_string(),
        Yaml::Real(r) => r.parse::<f64>().map(py::float_repr).unwrap_or_else(|_| r.clone()),
        Yaml::Boolean(b) => if *b { "True" } else { "False" }.into(),
        Yaml::Array(a) => format!("[{}]", a.iter().map(yaml_repr).collect::<Vec<_>>().join(", ")),
        Yaml::Hash(h) => format!("{{{}}}", h.iter().map(|(k, v)| format!("{}: {}", yaml_repr(k), yaml_repr(v))).collect::<Vec<_>>().join(", ")),
        _ => "None".into(),
    }
}

// ---------------------------------------------------------------------------
// rosdistro

const DEFAULT_INDEX_URL: &str = "https://raw.githubusercontent.com/ros/rosdistro/master/index-v4.yaml";

/// `rosdistro.get_index_url()`: env, user config, site config, default.
fn index_url() -> String {
    if let Ok(u) = std::env::var("ROSDISTRO_INDEX_URL") {
        return u;
    }
    let read = |p: std::path::PathBuf| -> Option<String> {
        let text = std::fs::read_to_string(p).ok()?;
        let docs = rost2_core::yaml11::load(&text).ok()?;
        docs.first()?["index_url"].as_str().map(str::to_string)
    };
    let home = std::env::var("HOME").unwrap_or_default();
    let user = std::env::var("XDG_CONFIG_HOME").ok().filter(|s| !s.is_empty()).unwrap_or_else(|| format!("{home}/.config"));
    if let Some(u) = read(std::path::Path::new(&user).join("rosdistro/config.yaml")) {
        return u;
    }
    let site = std::env::var("XDG_CONFIG_DIRS").ok().filter(|s| !s.is_empty()).unwrap_or_else(|| "/etc/xdg".into());
    for d in site.split(':') {
        if let Some(u) = read(std::path::Path::new(d).join("rosdistro/config.yaml")) {
            return u;
        }
    }
    DEFAULT_INDEX_URL.into()
}

/// `rosdistro.loader.load_url`: file:// directly, http(s) through curl or
/// wget (no TLS stack in rost2). Any failure is an exception in Python.
fn load_url(url: &str) -> PyResult<String> {
    if let Some(path) = url.strip_prefix("file://") {
        let path = path.split('?').next().unwrap_or(path);
        return std::fs::read_to_string(path).map_err(|_| Raised);
    }
    if !(url.starts_with("http://") || url.starts_with("https://")) {
        return Err(Raised);
    }
    let tries: [(&str, &[&str]); 2] = [("curl", &["-fsSL", "--max-time", "10", "--retry", "2"]), ("wget", &["-q", "-T", "10", "-O", "-"])];
    for (prog, args) in tries {
        match std::process::Command::new(prog).args(args).arg(url).stdin(std::process::Stdio::null()).stderr(std::process::Stdio::null()).output() {
            Ok(o) if o.status.success() => return String::from_utf8(o.stdout).map_err(|_| Raised),
            Ok(_) => return Err(Raised),
            Err(_) => continue, // not installed
        }
    }
    Err(Raised)
}

struct Index {
    /// Distributions sorted by name, with their raw entries.
    distributions: Vec<(String, yaml_rust2::Yaml)>,
    base_url: String,
    query: String,
}

#[derive(Clone)]
struct Rosdistro {
    name: String,
    info: yaml_rust2::Yaml,
    release_platforms: Option<yaml_rust2::Yaml>,
    package_versions: Vec<(String, Option<String>)>,
}

thread_local! {
    static INDEX: RefCell<Option<Option<std::rc::Rc<Index>>>> = const { RefCell::new(None) };
}

impl Rosdistro {
    fn load_index() -> PyResult<std::rc::Rc<Index>> {
        if let Some(i) = INDEX.with(|c| c.borrow().clone()) {
            return i.ok_or(Raised);
        }
        let r = Self::fetch_index();
        INDEX.with(|c| *c.borrow_mut() = Some(r.as_ref().ok().cloned()));
        r
    }

    fn fetch_index() -> PyResult<std::rc::Rc<Index>> {
        use yaml_rust2::Yaml;
        let url = index_url();
        let text = load_url(&url)?;
        let doc = rost2_core::yaml11::load(&text).map_err(|_| Raised)?.into_iter().next().ok_or(Raised)?;
        if doc["type"].as_str() != Some("index") {
            return Err(Raised);
        }
        let version = doc["version"].as_i64().ok_or(Raised)?;
        if !(2..=4).contains(&version) {
            return Err(Raised);
        }
        let mut distributions = vec![];
        if let Yaml::Hash(h) = &doc["distributions"] {
            for (k, v) in h {
                distributions.push((k.as_str().ok_or(Raised)?.to_string(), v.clone()));
            }
        } else if !matches!(doc["distributions"], Yaml::Null | Yaml::BadValue) {
            return Err(Raised);
        }
        distributions.sort_by(|a, b| a.0.cmp(&b.0));
        let (base, query) = match url.split_once('?') {
            Some((b, q)) => (b.to_string(), q.to_string()),
            None => (url.clone(), String::new()),
        };
        let base_url = match url.rfind('/') {
            Some(i) => url[..i].to_string(),
            None => String::new(),
        };
        let _ = base;
        Ok(std::rc::Rc::new(Index { distributions, base_url, query }))
    }

    /// Index entry + distribution file(s) of `$ROS_DISTRO`. Python checks
    /// the index membership before calling this.
    fn load() -> PyResult<Option<Rosdistro>> {
        use yaml_rust2::Yaml;
        let name = std::env::var("ROS_DISTRO").unwrap_or_default().to_lowercase();
        let idx = Self::load_index()?;
        let Some((_, info)) = idx.distributions.iter().find(|(n, _)| *n == name) else { return Ok(None) };
        let urls: Vec<String> = match &info["distribution"] {
            Yaml::Array(a) => a.iter().filter_map(|u| u.as_str().map(str::to_string)).collect(),
            Yaml::String(s) => vec![s.clone()],
            _ => return Err(Raised),
        };
        let mut release_platforms = None;
        let mut package_versions: Vec<(String, Option<String>)> = vec![];
        for u in urls {
            let full = if u.contains("://") {
                u
            } else if idx.query.is_empty() {
                format!("{}/{u}", idx.base_url)
            } else {
                format!("{}/{u}?{}", idx.base_url, idx.query)
            };
            let text = load_url(&full)?;
            let doc = rost2_core::yaml11::load(&text).map_err(|_| Raised)?.into_iter().next().ok_or(Raised)?;
            if !matches!(doc["release_platforms"], Yaml::BadValue) {
                release_platforms = Some(doc["release_platforms"].clone());
            }
            if let Yaml::Hash(repos) = &doc["repositories"] {
                for (rname, info) in repos {
                    let Some(rname) = rname.as_str() else { continue };
                    let rel = &info["release"];
                    if matches!(rel, Yaml::BadValue) {
                        continue;
                    }
                    let ver = scalar_str(&rel["version"]);
                    if let Yaml::Array(pkgs) = &rel["packages"] {
                        for p in pkgs {
                            if let Some(p) = p.as_str() {
                                package_versions.push((p.to_string(), ver.clone()));
                            }
                        }
                    } else {
                        package_versions.push((rname.to_string(), ver.clone()));
                    }
                }
            } else {
                return Err(Raised);
            }
        }
        Ok(Some(Rosdistro { name, info: info.clone(), release_platforms, package_versions }))
    }

    fn info_str(&self, key: &str) -> Option<String> {
        self.info[key].as_str().map(str::to_string)
    }
}

fn scalar_str(y: &yaml_rust2::Yaml) -> Option<String> {
    use yaml_rust2::Yaml;
    match y {
        Yaml::String(s) => Some(s.clone()),
        Yaml::Integer(i) => Some(i.to_string()),
        Yaml::Real(r) => Some(r.clone()),
        _ => None,
    }
}

// ---------------------------------------------------------------------------
// host network/platform info (psutil / platform equivalents)

pub mod net {
    use std::ffi::CStr;

    pub const IFF_LOOPBACK: u32 = 1 << 3;
    pub const IFF_MULTICAST: u32 = 1 << 12;

    const FLAG_NAMES: &[(&str, u32)] = &[
        ("UP", 0),
        ("BROADCAST", 1),
        ("DEBUG", 2),
        ("LOOPBACK", 3),
        ("POINTOPOINT", 4),
        ("NOTRAILERS", 5),
        ("RUNNING", 6),
        ("NOARP", 7),
        ("PROMISC", 8),
        ("ALLMULTI", 9),
        ("MASTER", 10),
        ("SLAVE", 11),
        ("MULTICAST", 12),
        ("PORTSEL", 13),
        ("AUTOMEDIA", 14),
        ("DYNAMIC", 15),
    ];

    /// `InterfaceFlags.__str__`: psutil's flag names, upper case, in bit order.
    pub fn flags_str(f: u32) -> String {
        let names: Vec<&str> = FLAG_NAMES.iter().filter(|(_, b)| f & (1 << b) != 0).map(|(n, _)| *n).collect();
        names.join(",")
    }

    #[derive(Default, Debug)]
    pub struct Iface {
        pub name: String,
        pub inet: Option<String>,
        pub inet4: Vec<String>,
        pub ether: Option<String>,
        pub inet6: Vec<String>,
        pub netmask: Option<String>,
        pub broadcast: Option<String>,
    }

    fn sa_to_string(sa: *const libc::sockaddr, ifname: &str) -> Option<String> {
        if sa.is_null() {
            return None;
        }
        unsafe {
            match (*sa).sa_family as i32 {
                libc::AF_INET => {
                    let a = &*(sa as *const libc::sockaddr_in);
                    Some(std::net::Ipv4Addr::from(u32::from_be(a.sin_addr.s_addr)).to_string())
                }
                libc::AF_INET6 => {
                    let a = &*(sa as *const libc::sockaddr_in6);
                    let ip = std::net::Ipv6Addr::from(a.sin6_addr.s6_addr);
                    let mut s = ip.to_string();
                    if a.sin6_scope_id != 0 {
                        let _ = ifname;
                        let mut buf = [0 as libc::c_char; libc::IF_NAMESIZE];
                        let p = libc::if_indextoname(a.sin6_scope_id, buf.as_mut_ptr());
                        if !p.is_null() {
                            s.push('%');
                            s.push_str(&CStr::from_ptr(p).to_string_lossy());
                        }
                    }
                    Some(s)
                }
                libc::AF_PACKET => {
                    let a = &*(sa as *const libc::sockaddr_ll);
                    let n = a.sll_halen as usize;
                    if n == 0 {
                        return None;
                    }
                    Some(a.sll_addr[..n.min(8)].iter().map(|b| format!("{b:02x}")).collect::<Vec<_>>().join(":"))
                }
                _ => None,
            }
        }
    }

    /// `psutil.net_if_addrs()` digested the way ros2doctor's NetworkReport
    /// does, in getifaddrs order of first appearance.
    pub fn interfaces() -> Vec<Iface> {
        let mut out: Vec<Iface> = vec![];
        unsafe {
            let mut head: *mut libc::ifaddrs = std::ptr::null_mut();
            if libc::getifaddrs(&mut head) != 0 {
                return out;
            }
            let mut cur = head;
            while !cur.is_null() {
                let ifa = &*cur;
                cur = ifa.ifa_next;
                if ifa.ifa_addr.is_null() {
                    continue;
                }
                let name = CStr::from_ptr(ifa.ifa_name).to_string_lossy().into_owned();
                let idx = match out.iter().position(|i| i.name == name) {
                    Some(i) => i,
                    None => {
                        out.push(Iface { name: name.clone(), ..Default::default() });
                        out.len() - 1
                    }
                };
                let i = &mut out[idx];
                let fam = (*ifa.ifa_addr).sa_family as i32;
                let addr = sa_to_string(ifa.ifa_addr, &name);
                match fam {
                    libc::AF_INET => {
                        i.inet = addr.clone();
                        if let Some(a) = addr {
                            i.inet4.push(a);
                        }
                        i.netmask = sa_to_string(ifa.ifa_netmask, &name);
                        i.broadcast = if ifa.ifa_flags & libc::IFF_BROADCAST as u32 != 0 {
                            sa_to_string(ifa.ifa_ifu, &name)
                        } else {
                            None
                        };
                    }
                    libc::AF_INET6 => {
                        if let Some(a) = addr {
                            i.inet6.push(a);
                        }
                    }
                    libc::AF_PACKET => {
                        i.ether = addr.filter(|a| a != "00:00:00:00:00:00");
                    }
                    _ => {}
                }
            }
            libc::freeifaddrs(head);
        }
        out
    }

    fn ifreq_ioctl(name: &str, req: libc::c_ulong) -> Option<libc::ifreq> {
        unsafe {
            let fd = libc::socket(libc::AF_INET, libc::SOCK_DGRAM, 0);
            if fd < 0 {
                return None;
            }
            let mut ifr: libc::ifreq = std::mem::zeroed();
            for (d, s) in ifr.ifr_name.iter_mut().zip(name.bytes().take(libc::IF_NAMESIZE - 1)) {
                *d = s as libc::c_char;
            }
            let r = libc::ioctl(fd, req as _, &mut ifr);
            libc::close(fd);
            (r >= 0).then_some(ifr)
        }
    }

    /// SIOCGIFFLAGS (16-bit `ifr_flags`).
    pub fn if_flags(name: &str) -> Option<u32> {
        ifreq_ioctl(name, libc::SIOCGIFFLAGS).map(|r| unsafe { r.ifr_ifru.ifru_flags } as u16 as u32)
    }

    /// SIOCGIFMTU (`psutil.net_if_stats()[name].mtu`).
    pub fn if_mtu(name: &str) -> Option<i32> {
        ifreq_ioctl(name, libc::SIOCGIFMTU).map(|r| unsafe { r.ifr_ifru.ifru_mtu })
    }

    pub struct Uname {
        pub sysname: String,
        pub release: String,
        pub machine: String,
        pub nodename: String,
    }

    pub fn uname() -> Uname {
        unsafe {
            let mut u: libc::utsname = std::mem::zeroed();
            libc::uname(&mut u);
            let s = |b: &[libc::c_char]| CStr::from_ptr(b.as_ptr()).to_string_lossy().into_owned();
            Uname { sysname: s(&u.sysname), release: s(&u.release), machine: s(&u.machine), nodename: s(&u.nodename) }
        }
    }

    /// `socket.gethostname()`.
    pub fn hostname() -> String {
        let mut buf = [0u8; 256];
        unsafe {
            if libc::gethostname(buf.as_mut_ptr() as *mut libc::c_char, buf.len()) != 0 {
                return uname().nodename;
            }
        }
        let n = buf.iter().position(|b| *b == 0).unwrap_or(buf.len());
        String::from_utf8_lossy(&buf[..n]).into_owned()
    }

    /// Runtime glibc version (`os.confstr('CS_GNU_LIBC_VERSION')`).
    pub fn libc_version() -> Option<String> {
        #[cfg(all(target_os = "linux", target_env = "gnu"))]
        unsafe {
            let p = libc::gnu_get_libc_version();
            if !p.is_null() {
                return Some(CStr::from_ptr(p).to_string_lossy().into_owned());
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn base_version() {
        assert_eq!(pep440_base_version("5.3.8-1").as_deref(), Some("5.3.8"));
        assert_eq!(pep440_base_version("1.02.3").as_deref(), Some("1.2.3"));
        assert_eq!(pep440_base_version("2!1.0rc1.post2.dev3+abc").as_deref(), Some("2!1.0"));
        assert_eq!(pep440_base_version("v8.2.7"), Some("8.2.7".into()));
        assert_eq!(pep440_base_version("1.0-2jammy"), None);
    }

    #[test]
    fn shorten() {
        assert_eq!(textwrap_shorten("a b  c", 100), "a b c");
        let words = (0..40).map(|i| format!("pkg{i}")).collect::<Vec<_>>().join(" ");
        let s = textwrap_shorten(&words, 100);
        assert!(s.ends_with(" [...]") && s.len() <= 100, "{s}");
    }

    #[test]
    fn qos_compat() {
        let mut p = Qos::default();
        p.liveliness = Live::Automatic;
        let mut s = p;
        assert_eq!(qos_check_compatible(&p, &s), (Compat::Ok, String::new()));
        p.reliability = Rel::BestEffort;
        s.durability = Dur::TransientLocal;
        let (c, r) = qos_check_compatible(&p, &s);
        assert_eq!(c, Compat::Error);
        assert_eq!(r, "ERROR: Best effort publisher and reliable subscription;ERROR: Volatile publisher and transient local subscription;");
        assert_eq!(strip_leading_warning_or_error(&r), "Best effort publisher and reliable subscription;ERROR: Volatile publisher and transient local subscription;");
        let (c, r) = qos_check_compatible(&Qos { reliability: Rel::SystemDefault, ..Qos::default() }, &Qos::default());
        assert_eq!(c, Compat::Warning);
        assert_eq!(r, "WARNING: Reliable subscription, but publisher is system_default;WARNING: Publisher liveliness is system_default and subscription liveliness is system_default;");
    }

    #[test]
    fn report_format() {
        let mut r = Report::new("X");
        r.add("a", "1");
        r.add("longer name", "2");
        assert_eq!(r.format(), "\n   X\na              : 1\nlonger name    : 2\n");
        assert_eq!(Report::new("E").format(), "\n   E\n");
    }

    #[test]
    fn flags() {
        assert_eq!(net::flags_str(73), "UP,LOOPBACK,RUNNING");
    }
}
