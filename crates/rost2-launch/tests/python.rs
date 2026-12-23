//! `.launch.py` loading on the embedded interpreter (no ROS installation needed).
#![cfg(feature = "python")]

use rost2_launch::cli::load_launch_file;
use rost2_launch::introspect::{format_arguments, format_launch_description};

#[test]
fn python_launch_file() {
    // the unoptimised interpreter needs more than a test thread's 2 MiB of stack
    std::thread::Builder::new().stack_size(256 << 20).spawn(run).unwrap().join().unwrap();
}

fn run() {
    let f = format!("{}/../../tools/e2e/launch_fixtures/features.launch.py", env!("CARGO_MANIFEST_DIR"));
    let ld = load_launch_file(&f, "any").unwrap();
    let out = format_launch_description(&ld);
    assert!(out.contains("LogInfo('who: ' + LaunchConfig('who') + ' upper: ' + Upper())"), "{out}");
    assert!(out.contains("RegisterEventHandler('<launch.event_handlers.on_process_exit.OnProcessExit object at"), "{out}");
    let args = format_arguments(&ld);
    assert!(args.contains("    'flag':\n        One of: ['true', 'false']\n        (default: 'true')"), "{args}");
    assert!(args.contains("    'who':\n        who is launching\n        (default: 'python')"), "{args}");
}
