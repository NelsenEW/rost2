//! Frontend parsing of the e2e fixtures (no ROS installation needed).

use rost2_launch::cli::load_launch_file;
use rost2_launch::introspect::{format_arguments, format_launch_description};

fn fixture(name: &str) -> String {
    format!("{}/../../tools/e2e/launch_fixtures/{name}", env!("CARGO_MANIFEST_DIR"))
}

fn addr_free(s: &str) -> String {
    regex::Regex::new("0x[0-9a-f]+").unwrap().replace_all(s, "ADDR").into_owned()
}

#[test]
fn xml_print_description() {
    let ld = load_launch_file(&fixture("features.launch.xml"), "any").unwrap();
    let out = addr_free(&format_launch_description(&ld));
    assert!(out.starts_with("<launch.launch_description.LaunchDescription object at ADDR>\n"));
    // `<log>` is launch.actions.Log since Lyrical, printed as a plain action
    assert!(out.contains("├── Action('<launch.actions.log.Log object at ADDR>')"));
    assert!(out.contains("Action('IncludeLaunchDescription(PathJoinSubstitution('ThisLaunchFileDir()') + <launch.substitutions.text_substitution.TextSubstitution object at ADDR>)')"));
    assert!(out.contains("├── ExecuteProcess(cmd=['echo', 'both', LaunchConfig('greeting')], cwd=None, env=None, shell=False)"));
    assert!(out.ends_with("└── Action('<launch.actions.log.Log object at ADDR>')"));
}

#[test]
fn xml_show_args_with_choices() {
    let ld = load_launch_file(&fixture("nodes.launch.xml"), "any").unwrap();
    let out = format_arguments(&ld);
    assert!(out.contains("    'use_listener':\n        start the listener. Valid choices are: ['true', 'false']\n        (default: 'true')"));
}

#[test]
fn yaml_frontend() {
    let ld = load_launch_file(&fixture("features.launch.yaml"), "any").unwrap();
    let out = addr_free(&format_launch_description(&ld));
    assert!(out.contains("Action('<launch.actions.log.Log object at ADDR>')"));
    assert!(out.contains("ExecuteProcess(cmd=['echo', 'yaml', 'executable', LaunchConfig('name')]"));
}

#[test]
fn node_command_line() {
    let ld = load_launch_file(&fixture("nodes.launch.xml"), "any").unwrap();
    let out = format_launch_description(&ld);
    assert!(out.contains(
        "ExecuteProcess(cmd=[ExecInPkg(pkg='demo_nodes_cpp', exec='talker'), '--extra-arg', '--ros-args', '--log-level', 'info', '--ros-args', '-r', LocalVar('node name')], cwd=None, env=None, shell=False)"
    ));
}

#[test]
fn lyrical_actions_and_substitutions() {
    let ld = load_launch_file(&fixture("lyrical.launch.xml"), "any").unwrap();
    let out = addr_free(&format_launch_description(&ld));
    assert!(out.contains("StringJoinSubstitution(['a', LaunchConfig('num'), 'c'], delimiter=',')"), "{out}");
    assert!(out.contains("Action('<launch.actions.for_loop.ForLoop object at ADDR>')"));
    assert!(format_arguments(&ld).contains("a flag. Valid choices are: ['true', 'false', 'True', 'False', 'TRUE', 'FALSE']"));
}

#[test]
fn unknown_tag_is_an_error() {
    let dir = std::env::temp_dir().join(format!("rost2-launch-test-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let f = dir.join("bad.launch.xml");
    std::fs::write(&f, "<launch><nonsense/></launch>").unwrap();
    let e = load_launch_file(f.to_str().unwrap(), "frontend").err().unwrap();
    assert_eq!(e.msg, "Unrecognized entity of the type: nonsense");
    let _ = std::fs::remove_dir_all(&dir);
}
