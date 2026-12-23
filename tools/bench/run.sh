#!/usr/bin/env bash
# Benchmark ros2 against rost2 and render tables and charts.
#   tools/bench/run.sh [path/to/rost2]     (needs docker and python3)
# Results: docs/benchmark/<rmw>.json, RESULTS.md, *.svg. Use an idle machine.
set -euo pipefail
cd "$(dirname "$0")/../.."
BIN=$(readlink -f "${1:-target/release/rost2}")
IMG=${IMG:-rost2-test:lyrical-full}
OUT=${OUT:-$PWD/docs/benchmark}; mkdir -p "$OUT"
docker image inspect "$IMG" >/dev/null 2>&1 || docker build -t "$IMG" -f tools/e2e/Dockerfile tools/e2e
for rmw in rmw_fastrtps_cpp rmw_cyclonedds_cpp; do
  echo "== $rmw"
  docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/tmp/log -e RMW_IMPLEMENTATION=$rmw -e ROS_DOMAIN_ID=${DOMAIN:-88} \
    -v "$BIN":/rost2:ro -v "$PWD/tools/bench":/bench:ro -v "$OUT":/out \
    "$IMG" python3 /bench/benchmark.py --runs "${RUNS:-20}" --out /out/$rmw.json
done
python3 tools/bench/render.py "$OUT"
