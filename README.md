<h1 align="center">rost2</h1>
<p align="center"><b>The <code>ros2</code> CLI was made for humans. <code>rost2</code> is made for AI agents.</b><br>
One call finds what is wrong with a robot. Every <code>ros2</code> command is still there for you, without the wait. One Rust binary.</p>

<p align="center"><img src="docs/benchmark/time.svg" alt="Time per command, ros2 against rost2" width="760"></p>

```console
$ time ros2 topic list      # 0.52 s
$ time rost2 topic list     # 0.006 s
```

Every `ros2` call loads a large Python stack before it does anything. `rost2` talks to the ROS graph
directly (Fast DDS, Cyclone DDS and Zenoh networks) and needs no Python, rclpy or rcl.

* **Drop-in.** All 20 commands of ROS 2 Lyrical: `topic`, `node`, `service`, `param`, `action`, `bag`,
  `launch`, `run`, `doctor`, `security`, `pkg create`, ... down to the help text and error messages.
* **Light.** Recording 1 MB images at 30 Hz: 26 MB of memory instead of 92 MB.
* **Made for agents too.** `rost2 diagnose` checks a whole robot in one call, and `rost2 mcp` connects Claude,
  Codex and others, [read-only](#for-ai-agents).
* **Checked, not claimed.** 2,889 checks against the real `ros2` ([how](#is-it-really-the-same)).

## Switch to it

```console
$ curl -fsSL https://raw.githubusercontent.com/NelsenEW/rost2/main/install.sh | sh
```

That puts one file in `~/.local/bin` (x86-64 and ARM64; Ubuntu 22.04, Debian 12 or newer). Or build it, with Rust 1.96 or newer:

```console
$ sudo apt install build-essential perl libffi-dev
$ cargo install --locked --git https://github.com/NelsenEW/rost2 rost2
```

Try it next to the original; nothing changes until you want it to:

```console
$ rost2 topic echo /scan --once
```

**Make `ros2` mean `rost2`** in your shell. Add this to `~/.bashrc` or `~/.zshrc`:

```bash
alias ros2=rost2
```

Tab completion keeps working. To switch back:

| | |
|---|---|
| for one command | `command ros2 topic list` |
| for this terminal | `unalias ros2` |
| for good | delete the line |

<details><summary>In scripts and Makefiles too</summary>

An alias only applies to what you type. To replace `ros2` for programs as well, put a link in a directory
of its own, **after** the line that sources ROS (sourcing puts its own `ros2` first):

```bash
source /opt/ros/lyrical/setup.bash
mkdir -p ~/.local/share/rost2/bin && ln -sf "$(which rost2)" ~/.local/share/rost2/bin/ros2
export PATH="$HOME/.local/share/rost2/bin:$PATH"
```

`rost2` has no tab completion of its own yet, so with this one `ros2 <Tab>` completes nothing.
</details>

## For AI agents

With `ros2`, an agent asks one small question after another, and some commands never return. `rost2` has three commands for it:

```console
$ rost2 diagnose
9 nodes, 12 topics, watched for 3.0 s (rmw_cyclonedds_cpp, domain 0)

PROBLEMS
ERROR /scan [qos_incompatible] no messages pass /lidar_driver -> /obstacle_detector: publisher is BEST_EFFORT, subscriber wants RELIABLE
      next: make the QoS of the two sides match; topic info -v /scan
```

| | |
|---|---|
| `rost2 diagnose` | what is wrong: QoS and type mismatches, wrong topic names, silent sensors, frozen, crashed or duplicate nodes, a split transform tree, wrong clocks, NaN, inactive lifecycle nodes, error logs, diagnostics |
| `rost2 snapshot --save ok.json`, later `rost2 diagnose --since ok.json` | what changed since the robot worked: parameters, rates, nodes, QoS, transforms |
| `rost2 mcp` | both, and every `ros2` command that only looks, as a [Model Context Protocol](https://modelcontextprotocol.io) server |

```console
$ claude mcp add rost2 -- rost2 mcp                # Claude Code
$ codex mcp add rost2 -- rost2 mcp                 # Codex
```

* **It looks, it does not touch.** The server offers no command that publishes, sets a parameter, sends a goal or starts
  anything, so an agent cannot move the robot with it. It subscribes, and asks nodes for their parameters and state.
* **It ends by itself.** `topic echo` and `topic hz` stop after a time limit, and long answers are cut.
* **It spares the robot.** Images and point clouds are not subscribed to unless you name them; the report says which.

**Does it help?** The same model looked for 12 planted faults on a simulated robot, 3 times each
([details and limits](docs/benchmark/AGENTS.md)):

| | found | median | slowest |
|---|---:|---:|---:|
| `ros2` in a shell | 36 of 36 | 79 s | 851 s |
| `rost2 mcp` | 36 of 36 | **26 s** | **129 s** |

`diagnose` finds the faults it has a rule for. "None found" does not mean that a robot is fine.

## Without ROS installed

`rost2` is one file and speaks the network protocols itself, so a Linux machine with no ROS and no Python can look at a
robot: `topic list`, `topic echo`, `topic hz`, `param get`, `bag record`, `bag info`, ...

```console
$ ls /opt/ros
ls: cannot access '/opt/ros': No such file or directory
$ rost2 topic echo /odom --field pose.pose.position
```

Message definitions that are not installed come from the node that publishes the topic (`get_type_description`), and are
used only if they match the type hash it advertises. That needs nodes from ROS 2 Jazzy or later. The robot itself still
runs ROS, and `run`, `launch` and `pkg` work on installed packages as before. To reach a robot on another network, set
the same variables as for `ros2` (`ROS_STATIC_PEERS`, `ROS_DISCOVERY_SERVER`, `ZENOH_CONFIG_OVERRIDE`).

## Add your own commands

Put a program called `rost2-<name>` on your `PATH` and it is a command. Any language, no ROS package:

```console
$ cat ~/.local/bin/rost2-topic-count
#!/bin/sh
"$ROST2" topic list | wc -l
$ rost2 topic count
12
```

`rost2-hello` becomes `rost2 hello`, and `rost2-topic-count` becomes `rost2 topic count`. `-h` lists them. The
program gets the remaining arguments, and `$ROST2` is the path of `rost2`.

Commands and verbs that Python packages add to `ros2` keep working too: `rost2` hands those to the installed `ros2`,
at its usual speed. Built-in commands always come first.

## Benchmark

<p align="center"><img src="docs/benchmark/memory.svg" alt="Peak memory, ros2 against rost2" width="760"></p>
<p align="center"><img src="docs/benchmark/cpu.svg" alt="CPU time, ros2 against rost2" width="760"></p>

14 common commands and 4 streams, on both DDS vendors, with ranges: [docs/benchmark/RESULTS.md](docs/benchmark/RESULTS.md).
Run it yourself (needs Docker, Python 3 and a Rust build):

```console
$ cargo build --release && tools/bench/run.sh
```

Commands that only ask about the graph answer from a small background daemon, like `ros2` has one.
Commands that open a connection (`echo`, `service call`, `param get`) also wait for the other side to
answer, so they gain less.

## Is it really the same?

Almost every check runs the same command through both tools on the same live graph and compares output, exit
code and effect. The rest test behaviour, such as leaving the network cleanly.

| What is compared | checks |
|---|---:|
| Every command, option, help text and error message | 1,248 |
| Topics, nodes, services, parameters, actions and `interface show` for every installed type, on Fast DDS and Cyclone DDS | 172 |
| Bags: record, play, convert, reindex, info, on both | 396 |
| Launch files (XML, YAML, Python) | 100 |
| Lifecycle, components and doctor, on Fast DDS, Cyclone DDS and Zenoh | 315 |
| Package creation and security (SROS 2) | 155 |
| Zenoh | 46 |
| Discovery ranges, static peers, discovery server, vendor XML files, two computers | 203 |
| New in Lyrical | 75 |
| Leaving the network, single-computer robots, no network, exit and pipes, throughput | 70 |
| A machine without ROS | 33 |
| Python plugins and `rost2-<name>` programs | 40 |
| Planted robot faults found by `diagnose`, and none on a healthy robot, on Fast DDS, Cyclone DDS and Zenoh | 36 |
| **Total** | **2,889** |

It covers interop both ways: what one tool records, publishes, calls or launches is read back by the other.
[docs/PARITY.md](docs/PARITY.md) lists every argument. **If the two differ, that is a bug:
[tell me](https://github.com/NelsenEW/rost2/issues/new?template=different-output.yml).**

### Where rost2 differs on purpose

Comparing everything turned up bugs in `ros2` itself. rost2 does what was meant:

| ROS 2 Lyrical | rost2 |
|---|---|
| `interface show sensor_msgs/msg/Image` prints `CompressedImage` (it takes the first name that *ends* in `Image`) | prints `Image` |
| Ctrl-C on `action send_goal` crashes with "Executor is already spinning"; the goal keeps running | cancels the goal |
| `bag reindex` can list the files of a split bag out of order | keeps them in order |
| `topic echo` of a type that is not installed here fails | asks the publisher for the definition |
| `component load --log-level` crashes | works, with a number or a name |
| `security` leaves private keys readable by every user | only by their owner |
| Ctrl-C twice on `action send_goal` keeps waiting for a server that does not answer | stops |
| has no `--version` | `rost2 --version` |
| With Fast DDS, a publisher of `uint8[]` data stops serving other subscribers after a Lyrical one has left | still receives the data |

## Limits

* The output follows **ROS 2 Lyrical**. On older distros it works, but help texts, `doctor` and bag file names
  look like Lyrical's.
* Linux. DDS traffic goes over UDP, also on one machine (no shared memory).
* `launch`: Python launch files run in a built-in interpreter, so ones that import `rclpy` or `numpy` do not load.
* Python packages can add commands and verbs, but not checks for `doctor`; those are skipped.
* Playing or converting an MCAP bag whose recorder was killed loads its messages into memory first.
* `topic echo` does not report lost messages. `--filter` has no `lambda`, f-strings or dict literals.
* Packages that ship only `.idl` files (no `.msg`) are not supported.

[The complete list](docs/PARITY.md#behaviour-differences-that-are-not-about-arguments).

## How it works

Message definitions are read at run time from your workspace, so custom messages work without generating code.

```
crates/rost2         commands (src/agent: diagnose, snapshot, mcp), and an argparse work-alike for identical help and errors
crates/rost2-core    message types, CDR, and Python's exact YAML / repr formatting
crates/rost2-dds     the ROS graph over RustDDS, and the daemon
crates/rost2-zenoh   the same for rmw_zenoh
crates/rost2-bag     rosbag2 files: MCAP and SQLite, compression, splitting
crates/rost2-launch  XML, YAML and Python launch files
third_party/rustdds  RustDDS with fixes (ROST2_PATCHES.md)
```

## License

Apache-2.0. [NOTICE](NOTICE) lists bundled ROS definitions and third-party code. The default build contains the
LGPL-3.0 `malachite` crates (through RustPython, for `.launch.py`); build with
`--no-default-features --features zenoh,security` for a binary without them. Not affiliated with Open Robotics.
