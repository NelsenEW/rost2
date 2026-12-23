# Contributing

The rule: **`rost2` does what `ros2` does.** Same output, same exit code, same effect on the
graph. A difference is a bug, unless `ros2` itself is wrong; then it goes on the list in the
README with proof.

```console
$ cargo test --workspace --exclude rustdds
$ cargo build --release
$ docker build -t rost2-test:lyrical-full -f tools/e2e/Dockerfile tools/e2e
$ docker run --rm -v $PWD/target/release/rost2:/rost2:ro -v $PWD/tools:/tools:ro \
    rost2-test:lyrical-full bash /tools/e2e/compare.sh      # one suite
$ tools/e2e/run-all.sh target/release/rost2                 # all of them
```

* A fix comes with a check that runs both tools and compares them (`tools/e2e/`).
* No guessed waits. Decide from what the protocol says; a bound that must exist goes into
  `crates/rost2-dds/src/timing.rs` with its reason.
* Changes to the vendored RustDDS are described in `third_party/rustdds/ROST2_PATCHES.md`.
* Versions follow [semantic versioning](https://semver.org): fixes raise the last number, new features
  or breaking changes the middle one while we are at `0.x`. To release, set `version` in `Cargo.toml` and
  push the tag `v<version>`; GitHub builds and publishes the binaries.
* CI runs the unit tests and four suites; run the rest yourself before a larger change.
* A performance claim comes from `tools/bench/run.sh`, one about agents from `tools/agent/benchmark.py`.
* A new rule of `diagnose` comes with a fault in `tools/agent/robot.py`; `tools/agent/faults.sh` must stay silent on the
  healthy robot. `rost2 mcp` only ever offers commands that cannot change the robot.
