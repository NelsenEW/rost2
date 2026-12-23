#!/usr/bin/env bash
# Run every rost2 e2e suite on every RMW against one binary.
#
#   tools/e2e/run-all.sh <rost2-binary> [only-regex]
#   e.g. cp target/release/rost2 /tmp/rost2-all && tools/e2e/run-all.sh /tmp/rost2-all
#
# Functional suites run 3 at a time (each in its own ROS_DOMAIN_ID); the
# timing-sensitive transport/echo suites then run one at a time. Logs go to
# $OUT (default /tmp/rost2-e2e-all); one summary line per suite on stdout.
# Exit status is non-zero if any suite failed.
set -u
BIN=$(readlink -f "$1"); ONLY=${2:-.}
REPO=$(cd "$(dirname "$0")/../.." && pwd)
OUT=${OUT:-/tmp/rost2-e2e-all}; mkdir -p "$OUT"
IMG=${IMG:-rost2-test:lyrical-full}
DOMAIN0=${DOMAIN0:-101}
C=rmw_cyclonedds_cpp; Z=rmw_zenoh_cpp

run() {  # name domain [docker-args...] -- script
  local name=$1 dom=$2; shift 2
  local dargs=(); while [ "$1" != "--" ]; do dargs+=("$1"); shift; done; shift
  docker run --rm -e ROS_DOMAIN_ID="$dom" "${dargs[@]}" -v "$BIN":/rost2:ro -v "$REPO/tools":/tools:ro "$IMG" bash "$@" > "$OUT/$name.txt" 2>&1
  local s; s=$(grep -E '^SUMMARY|PASS echo regression|FAIL echo regression' "$OUT/$name.txt" | tail -1)
  if [ -z "$s" ]; then  # scripts without a summary line: count PASS/FAIL lines
    local p f; p=$(grep -c '^PASS' "$OUT/$name.txt"); f=$(grep -c '^FAIL' "$OUT/$name.txt")
    [ "$p" -gt 0 ] && s="SUMMARY: $p passed, $f failed"
  fi
  echo "$name: ${s:-NO SUMMARY (see $OUT/$name.txt)}"
}
export -f run; export BIN REPO OUT IMG

d=$DOMAIN0; bad=0
functional=(
  "compare_fastdds -- /tools/e2e/compare.sh"
  "compare_cyclone -e RMW_IMPLEMENTATION=$C -- /tools/e2e/compare.sh"
  "zenoh -e RMW_IMPLEMENTATION=$Z -- /tools/e2e/zenoh.sh"
  "security_fastdds -- /tools/e2e/security.sh"
  "security_cyclone -e RMW_IMPLEMENTATION=$C -- /tools/e2e/security.sh"
  "lifecycle_fastdds -- /tools/e2e/lifecycle_component.sh"
  "lifecycle_cyclone -e RMW_IMPLEMENTATION=$C -- /tools/e2e/lifecycle_component.sh"
  "lifecycle_zenoh -e RMW_IMPLEMENTATION=$Z -e RUST_LOG=error -- /tools/e2e/lifecycle_component.sh"
  "bag_fastdds -- /tools/e2e/bag.sh"
  "bag_cyclone -e RMW_IMPLEMENTATION=$C -- /tools/e2e/bag.sh"
  "bag_zenoh -e RMW_IMPLEMENTATION=$Z -- /tools/e2e/bag.sh"
  "cli_parity --cap-add SYS_ADMIN -- /tools/e2e/cli_parity.sh"
  "pkg_security -- /tools/e2e/pkg_security.sh"
  "launch -- /tools/e2e/launch.sh"
  "single_host -e RMW_IMPLEMENTATION=$C -- /tools/e2e/single_host.sh"
  "offline --network none -e RMW_IMPLEMENTATION=$C -- /tools/e2e/offline.sh"
  "extend -- /tools/e2e/extend.sh"
  "leave_fastdds -- /tools/e2e/leave.sh"
  "leave_cyclone -e RMW_IMPLEMENTATION=$C -- /tools/e2e/leave.sh"
  "lyrical_fastdds -- /tools/e2e/lyrical.sh"
  "lyrical_cyclone -e RMW_IMPLEMENTATION=$C -- /tools/e2e/lyrical.sh"
)
timing=(
  "transport_fastdds --cpus 3 -- /tools/e2e/transport.sh"
  "transport_cyclone --cpus 3 -e RMW_IMPLEMENTATION=$C -- /tools/e2e/transport.sh"
  "echo_fastdds -- /tools/bench/echo/check.sh"
  "echo_fastdds_udp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 -- /tools/bench/echo/check.sh"
  "echo_cyclone -e RMW_IMPLEMENTATION=$C -- /tools/bench/echo/check.sh"
)
with_domains() { for c in "$@"; do set -- $c; local n=$1; shift; echo "$n $d $*"; d=$((d+2)); done; }  # +2: cli_parity uses two

{ with_domains "${functional[@]}" | grep -E "^($ONLY)" | xargs -r -P 3 -L 1 bash -c 'run "$@"' _; } | tee "$OUT/summary.txt"
if echo discovery | grep -qE "^($ONLY)"; then
  DOMAIN=$d bash "$REPO/tools/e2e/discovery.sh" "$BIN" > "$OUT/discovery.txt" 2>&1 || bad=1
  echo "discovery: $(grep -E '^SUMMARY' "$OUT/discovery.txt" | tr '\n' ' ')" | tee -a "$OUT/summary.txt"
  d=$((d+2))
fi
if echo vendor | grep -qE "^($ONLY)"; then
  # CYCLONEDDS_URI / Fast DDS XML on a two-computer robot LAN (10.42.0.0/24,
  # multicast blocked between the computers); one at a time (fixed subnet).
  # Its own networks, so any domain works; it must stay below 101: the
  # well-known ports of higher domains fall into the kernel's ephemeral range,
  # where a ParticipantIndex=none socket can land on one of the ports the
  # other computer probes and so "discover" it by chance.
  DOMAIN=${VENDOR_DOMAIN:-41} OUTDIR="$OUT/vendor" bash "$REPO/tools/e2e/vendor_config.sh" "$BIN" > "$OUT/vendor.txt" 2>&1 || bad=1
  echo "vendor: $(grep -E '^(SUMMARY|FAIL multicast|FAIL could|FAIL second)' "$OUT/vendor.txt" | tr '\n' ' ')" | tee -a "$OUT/summary.txt"
  d=$((d+2))
fi
if echo no_ros | grep -qE "^($ONLY)"; then
  DOMAIN=74 bash "$REPO/tools/e2e/no_ros.sh" "$BIN" > "$OUT/no_ros.txt" 2>&1 || bad=1
  echo "no_ros: $(grep -E '^SUMMARY' "$OUT/no_ros.txt")" | tee -a "$OUT/summary.txt"
fi
{ with_domains "${timing[@]}" | grep -E "^($ONLY)" | xargs -r -P 1 -L 1 bash -c 'run "$@"' _; } | tee -a "$OUT/summary.txt"
[ $bad = 0 ] && ! grep -qE ': (SUMMARY: [0-9]+ passed, [1-9]|FAIL|NO SUMMARY)' "$OUT/summary.txt"
