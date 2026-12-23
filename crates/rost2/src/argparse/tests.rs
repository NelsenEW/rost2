use super::*;

#[test]
fn spec_tree_is_consistent() {
    assert_eq!(PARSERS[0].path, "");
    for p in PARSERS {
        for a in p.actions {
            for (name, child) in a.sub {
                let c = &PARSERS[*child as usize];
                assert_eq!(c.path, format!("{} {name}", p.path).trim());
            }
        }
    }
}

fn is_without_clap(path: &str) -> bool {
    let cmd = path.split(' ').next().unwrap_or("");
    WITHOUT_CLAP.contains(&path) || WITHOUT_CLAP.contains(&cmd)
}

fn sample(a: &A) -> String {
    if let Some(c) = &a.choices
        && let Some(first) = c.str.first()
    {
        return first.to_string();
    }
    match a.ty.as_ref().map(|t| t.qual) {
        None | Some("builtins.str") | Some("pathlib.Path") => "x".into(),
        Some(q) if q.starts_with("argparse.FileType") => "/dev/null".into(),
        Some("ros2bag.api.check_path_exists") => "/".into(),
        _ => "1".into(),
    }
}

/// Parity audit: every argparse option and positional of every native verb is
/// accepted by the clap definitions after canonicalisation.
#[test]
fn every_python_flag_is_accepted_natively() {
    use clap::CommandFactory;
    let mut problems = Vec::new();
    let (mut verbs, mut flags) = (0, 0);
    for p in PARSERS.iter() {
        let has_verbs = p.actions.iter().any(|a| a.kind == Kind::SubParsers);
        if p.path.is_empty() || p.path.contains('@') || (has_verbs && !RUN_WITHOUT_VERB.contains(&p.path)) {
            continue;
        }
        // verbs owned by other work packages: only the argparse side is checked here
        let foreign = is_without_clap(p.path);
        verbs += 1;
        let path: Vec<String> = p.path.split(' ').map(String::from).collect();
        let root = crate::Cli::command();
        let mut cmd = Some(&root);
        for seg in &path {
            cmd = cmd.and_then(|c| c.find_subcommand(seg));
        }
        if cmd.is_none() && !foreign {
            problems.push(format!("{}: no native implementation", p.path));
            continue;
        }
        let positionals: Vec<String> = p
            .actions
            .iter()
            .filter(|a| a.opts.is_empty() && a.required && a.nargs != Nargs::Remainder)
            .map(sample)
            .collect();
        let mut cases: Vec<(String, Vec<String>)> = vec![("<positionals>".into(), vec![])];
        let opt_tokens = |a: &A| {
            let mut v = vec![a.opts[0].to_string()];
            match a.nargs {
                Nargs::Exactly(0) | Nargs::Optional | Nargs::ZeroOrMore => {}
                Nargs::Exactly(n) => v.extend(std::iter::repeat_n(sample(a), n)),
                _ => v.push(sample(a)),
            }
            v
        };
        // required options go into every case
        let required_opts: Vec<String> =
            p.actions.iter().filter(|a| !a.opts.is_empty() && a.required).flat_map(opt_tokens).collect();
        for a in p.actions.iter().filter(|a| !a.opts.is_empty() && a.kind != Kind::Help) {
            flags += 1;
            if a.choices.as_ref().is_some_and(|c| c.str.is_empty()) || a.required {
                continue; // no valid value exists (e.g. `-f {}`), or covered by every case
            }
            let opt = canonical_name(a).to_string();
            let mut v = vec![a.opts[0].to_string()];
            match a.nargs {
                Nargs::Exactly(0) | Nargs::Optional | Nargs::ZeroOrMore => {}
                Nargs::Exactly(n) => v.extend(std::iter::repeat_n(sample(a), n)),
                _ => v.push(sample(a)),
            }
            cases.push((opt.clone(), v.clone()));
            if has_verbs {
                continue;
            }
            if a.nargs == Nargs::Optional {
                cases.push((format!("{opt} <value>"), vec![a.opts[0].to_string(), sample(a)]));
            }
        }
        // command-level options handed to this verb (`topic --include-hidden-topics type`)
        let mut prefix_cases = Vec::new();
        if let Some(cmd) = path.first().and_then(|c| find(c)) {
            for a in PARSERS[cmd].actions.iter().filter(|a| !a.opts.is_empty() && a.kind != Kind::Help) {
                if HOIST.contains(&(p.path, a.dest)) {
                    flags += 1;
                    prefix_cases.push((format!("{} {}", PARSERS[cmd].path, a.opts[0]), a.opts[0].to_string()));
                }
            }
        }
        let prefixed = prefix_cases.into_iter().map(|(what, opt)| {
            let mut args = vec![path[0].clone(), opt];
            args.extend(path[1..].iter().cloned());
            (what, args)
        });
        let cases = cases.into_iter().map(|(what, opt_args)| {
            let mut args = path.clone();
            args.extend(opt_args);
            (what, args)
        });
        for (what, mut args) in prefixed.chain(cases) {
            args.extend(required_opts.iter().cloned());
            if p.actions.iter().any(|a| a.nargs == Nargs::Remainder) {
                args.extend(positionals.iter().cloned());
            } else {
                // before the options, so `--topics A B` cannot swallow them
                let after_verb = args.iter().position(|x| Some(x) == path.last()).map_or(args.len(), |i| i + 1);
                let at = if p.path.starts_with("wtf") || p.path.starts_with("doctor") { args.len() } else { after_verb };
                args.splice(at..at, positionals.iter().cloned());
            }
            let canon = match front(&args) {
                Front::Run(c) => c,
                Front::Exit(code) => {
                    problems.push(format!("{}: {what}: argparse rejected {args:?} ({code})", p.path));
                    continue;
                }
            };
            if foreign {
                continue;
            }
            let argv = std::iter::once("ros2".to_string()).chain(canon.iter().cloned());
            if let Err(e) = crate::Cli::command().try_get_matches_from(argv) {
                let first = e.to_string().lines().next().unwrap_or("").to_string();
                problems.push(format!("{}: {what}: clap rejected {canon:?}: {first}", p.path));
            }
        }
    }
    eprintln!("audited {verbs} verbs, {flags} options; {} problems", problems.len());
    for pr in &problems {
        eprintln!("  {pr}");
    }
    assert!(problems.is_empty(), "{} argparse/clap mismatches", problems.len());
}

/// `ros2 run pkg exe <anything>` reaches the executable verbatim (REMAINDER),
/// including a literal `--` and option-looking arguments.
#[test]
fn run_remainder_survives_canonicalisation() {
    use clap::CommandFactory;
    let args: Vec<String> =
        ["run", "--prefix", "gdb -ex run", "pkg", "exe", "a", "--", "-x", "--ros-args", "-p", "a:=1"].map(String::from).to_vec();
    let Front::Run(canon) = front(&args) else { panic!("argparse rejected") };
    let m = crate::Cli::command().try_get_matches_from(std::iter::once("ros2".to_string()).chain(canon)).unwrap();
    let (_, run) = m.subcommand().unwrap();
    assert_eq!(run.get_many::<String>("package_name").unwrap().collect::<Vec<_>>(), ["pkg"]);
    assert_eq!(remainder().unwrap(), ["a", "--", "-x", "--ros-args", "-p", "a:=1"]);
    assert_eq!(run.get_one::<String>("prefix").unwrap(), "gdb -ex run");
}

/// Startup cost of the front end (`cargo test --release -- --ignored front_cost --nocapture`).
#[test]
#[ignore]
fn front_cost() {
    let args: Vec<String> =
        ["topic", "echo", "--qos-reliability", "reliable", "--once", "--field", "data", "/chatter"].map(String::from).to_vec();
    let n = 2000;
    let t = std::time::Instant::now();
    for _ in 0..n {
        assert!(matches!(front(&args), Front::Run(_)));
    }
    eprintln!("front(): {:.1} us per call", t.elapsed().as_secs_f64() * 1e6 / n as f64);
}

#[test]
fn canonical_forms() {
    let canon = |a: &[&str]| match front(&a.iter().map(|s| s.to_string()).collect::<Vec<_>>()) {
        Front::Run(c) => c,
        Front::Exit(c) => panic!("exit {c}"),
    };
    // abbreviation, attached short value, negative number value
    assert_eq!(canon(&["topic", "echo", "--qos-dep", "3", "/x"]), ["topic", "echo", "--qos-depth=3", "--", "/x"]);
    assert_eq!(canon(&["topic", "pub", "-r5", "/t", "std_msgs/msg/Int8", "data: -1"]),
        ["topic", "pub", "--rate=5", "--", "/t", "std_msgs/msg/Int8", "data: -1"]);
    // Python int() spellings normalised for clap
    assert_eq!(canon(&["topic", "pub", "-t", " 1_0", "/t", "std_msgs/msg/Empty"]),
        ["topic", "pub", "--times=10", "--", "/t", "std_msgs/msg/Empty"]);
    // command-level option handed to the verb that reads it
    assert_eq!(canon(&["topic", "--include-hidden-topics", "type", "/t"]),
        ["topic", "type", "--include-hidden-topics", "--", "/t"]);
}
