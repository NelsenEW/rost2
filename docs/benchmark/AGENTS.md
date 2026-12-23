# Does an AI agent find a robot fault faster with rost2?

The same model (Claude Sonnet) got the same complaint about the same simulated robot, for example "The robot does not
react to obstacles", and had to find the cause: 12 faults, 3 runs each.

| Setup | right | median | slowest | over 5 minutes |
|---|---:|---:|---:|---:|
| `ros2` in a shell | 36 of 36 | 79 s | 851 s | 8 |
| `rost2 mcp`, no shell | 36 of 36 | **26 s** | **129 s** | **0** |

* **Both found every fault.** The difference is time, not correctness.
* **The long runs are commands that never return**, such as `param dump` of a frozen node, or `topic echo --once` on a
  silent topic. The agent waits with them until its own limit (10 minutes in Claude Code). Every call of `rost2 mcp` has
  a time limit.

Median seconds per fault:

| Fault | `ros2` | `rost2 mcp` |
|---|---:|---:|
| QoS mismatch | 72 | 18 |
| Wrong topic name | 84 | 23 |
| Different message types | 38 | 23 |
| Silent sensor | 732 | 47 |
| Frozen node | 769 | 47 |
| Split transform tree | 52 | 26 |
| Unknown frame | 30 | 18 |
| Old time stamps | 68 | 29 |
| Simulated time without a clock | 66 | 18 |
| NaN in the odometry | 127 | 27 |
| Speed limit set to 0 (no rule in `diagnose`) | 88 | 26 |
| Blocked lidar (no rule in `diagnose`) | 45 | 29 |

## Is it the speed, `diagnose` or MCP?

An earlier series on the same day compared four setups, 36 runs each. The computer was overloaded by other work, so
compare only within this table:

| Setup | right | median | slowest | over 5 minutes |
|---|---:|---:|---:|---:|
| `ros2` in a shell | 36 of 36 | 86 s | 852 s | 8 |
| `rost2` in place of `ros2`, same shell | 36 of 36 | 51 s | 780 s | 4 |
| `rost2` in a shell, told about `rost2 diagnose` | 36 of 36 | 47 s | 746 s | 9 |
| `rost2 mcp`, no shell | 36 of 36 | 28 s | 62 s | 0 |

A shell with `rost2` still gets stuck: it does what `ros2` does, and waits where `ros2` waits.

What to keep in mind:

* The robot is simulated and small (9 nodes), and the faults were written by the author of `rost2`. Two of them are faults
  that `diagnose` has no rule for; on the blocked lidar, `rost2 mcp` gained least.
* Other work ran on the computer in both series. The order of the runs was random, so this affected all setups.
* In the earlier series one more `ros2` run passed the limit of 15 minutes, and was repeated. The table has the repeat.
* A second model call compared each answer with the planted fault, without knowing the setup.

Run it yourself (needs Docker and Claude Code; it uses your Claude account): `tools/agent/benchmark.py target/release/rost2 OUT_DIR`.
