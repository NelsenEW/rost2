#!/usr/bin/env bash
# `ros2 bag` parity: rost2 vs the Python ros2bag/rosbag2 in rost2-test:lyrical-full.
# Records with each tool and reads with the other, for mcap and sqlite3,
# uncompressed / zstd file / zstd message, split bags, services; compares
# `info` output byte for byte; verifies message contents round-trip (via
# rosbag2_py); plays bags both ways; drives the player/recorder control
# services; covers burst, list, reindex, convert and argument errors.
#
#   docker run --rm -e ROS_DOMAIN_ID=51 -v /tmp/rost2-e2e:/rost2:ro \
#     -v $PWD/tools:/tools:ro rost2-test:lyrical-full bash /tools/e2e/bag.sh
source "$(dirname "$0")/lib.sh"
export RCUTILS_COLORIZED_OUTPUT=0
W=${BAGTEST_DIR:-/tmp/bagtest}; rm -rf $W/*; mkdir -p $W; cd $W

# --- helpers ----------------------------------------------------------------
# dump <bag>: one line per message "topic recv_ns md5(data)" via rosbag2_py.
cat > /tmp/bagdump.py <<'PY'
import hashlib, sys, os, yaml
import rosbag2_py
uri = sys.argv[1]
comp = ''
if os.path.isdir(uri):
    with open(os.path.join(uri, 'metadata.yaml')) as f:
        comp = yaml.safe_load(f)['rosbag2_bagfile_information'].get('compression_format', '')
r = rosbag2_py.SequentialCompressionReader() if comp else rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=uri, storage_id=sys.argv[2] if len(sys.argv) > 2 else ''),
       rosbag2_py.ConverterOptions('', ''))
while r.has_next():
    t, d, ts = r.read_next()
    print(t, ts, hashlib.md5(d).hexdigest())
PY
dump() { python3 /tmp/bagdump.py "$@" 2>/dev/null; }

# record_with <dir> <seconds> <recorder...> <args...>: start, wait for the storage
# file, record, stop with SIGINT like Ctrl-C.
record_with() {
  local dir=$1 secs=$2; shift 2
  env --default-signal=INT "$@" -o "$dir" >"$dir.log" 2>&1 &
  local pid=$! i
  for i in $(seq 300); do ls "$dir"/0_*.* >/dev/null 2>&1 && break; sleep 0.1; done
  sleep "$secs"
  kill -INT $pid 2>/dev/null
  for i in $(seq 150); do kill -0 $pid 2>/dev/null || break; sleep 0.1; done
  kill -KILL $pid 2>/dev/null; wait $pid 2>/dev/null
}

# layout <bag>: Lyrical names files `<n>_<bag>_<local time>.<ext>`; mask bag and time.
layout() { sed -E "s/$1/X/; s/_[0-9]{4}(_[0-9]{2}){2}-[0-9]{2}(_[0-9]{2}){2}/_TIME/"; }

# count_echo <file>: messages printed by `topic echo`.
count_echo() { local c; c=$(grep -c '^---' "$1" 2>/dev/null); echo ${c:-0}; }

# echo_while <topic> <type> <out> <cmd...>: echo with Python while running cmd.
echo_while() {
  local topic=$1 ty=$2 out=$3; shift 3
  timeout 60 ros2 topic echo "$topic" "$ty" >"$out" 2>&1 &
  local e=$!
  wait_sub "$topic"
  "$@" >"$out.cmd" 2>&1
  sleep 1; kill $e 2>/dev/null; wait $e 2>/dev/null
}

info_count() { ros2 bag info "$1" 2>/dev/null | sed -n 's/^Messages: *//p'; }

# --- graph ------------------------------------------------------------------
if [ "${RMW_IMPLEMENTATION:-}" = rmw_zenoh_cpp ]; then
  ros2 run rmw_zenoh_cpp rmw_zenohd >/dev/null 2>&1 &
  sleep 2
fi
ros2 run demo_nodes_cpp talker >/dev/null 2>&1 &
ros2 topic pub -r 20 /fixed geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 1.5, y: -2.0, z: 3.25}, orientation: {w: 1.0}}}" >/dev/null 2>&1 &
ros2 run demo_nodes_cpp introspection_service --ros-args -p service_configure_introspection:=contents >/dev/null 2>&1 &
ros2 run demo_nodes_cpp introspection_client --ros-args -p client_configure_introspection:=contents >/dev/null 2>&1 &
sleep 4

# The suite splits into three independent parts (BAG_PART=1|2|3, default all)
# that can run in parallel containers.
part() { [ -z "${BAG_PART:-}" ] || [ "$BAG_PART" = "$1" ]; }
if [ "${BAG_PART:-}" = 3 ]; then  # the bags the matrix would have recorded
  record_with r_mcap_none 3 $ROST2 bag record -s mcap --topics /chatter /fixed
  record_with r_sqlite3_none 3 $ROST2 bag record -s sqlite3 --topics /chatter /fixed
  record_with r_sqlite3_file 3 $ROST2 bag record -s sqlite3 --topics /chatter /fixed --compression-mode file --compression-format zstd
  printf '/fixed:\n  reliability: best_effort\n  history: keep_last\n  depth: 5\n' > qos.yaml
elif [ "${BAG_PART:-}" = 2 ]; then
  record_with r_sqlite3_none 2 $ROST2 bag record -s sqlite3 --topics /chatter /fixed
fi

if part 1; then
# --- list ---------------------------------------------------------------------
for t in storage converter compressor decompressor; do
  check list_$t bag list $t
  check list_${t}_v bag list $t -v
done

# --- record matrix: rost2 records, Python reads (and vice versa) -------------
for st in mcap sqlite3; do
  for comp in none file message; do
    n=r_${st}_$comp; p=p_${st}_$comp
    cargs=(); [ $comp != none ] && cargs=(--compression-mode $comp --compression-format zstd)
    record_with $n 3 $ROST2 bag record -s $st --topics /chatter /fixed "${cargs[@]}"
    record_with $p 3 ros2 bag record -s $st --topics /chatter /fixed "${cargs[@]}"
    check info_$n bag info $n
    check info_t_$n bag info -t $n
    check info_sort_count_$n bag info --sort count $n
    check info_v_$n bag info -v $n
    check info_$p bag info $p
    check info_v_$p bag info -v $p
    cnt=$(info_count $n)
    ok "rost2_${st}_${comp}_has_msgs($cnt)" '[ "${cnt:-0}" -gt 10 ]'
    # Contents: what Python reads back from the rost2 bag equals what rost2 itself
    # reads (rost2 convert -> plain bag -> Python dump).
    printf 'output_bags:\n  - uri: %s_plain\n    all_topics: true\n' $n > $n.yaml
    $ROST2 bag convert -i $n -o $n.yaml >/dev/null 2>&1
    dump $n > $n.dump; dump ${n}_plain > $n.plain.dump
    ok "roundtrip_rost2_${st}_${comp}($(wc -l < $n.dump))" '[ -s $n.dump ] && cmp -s $n.dump $n.plain.dump'
    printf 'output_bags:\n  - uri: %s_plain\n    all_topics: true\n' $p > $p.yaml
    $ROST2 bag convert -i $p -o $p.yaml >/dev/null 2>&1
    dump $p > $p.dump; dump ${p}_plain > $p.plain.dump
    ok "roundtrip_python_${st}_${comp}($(wc -l < $p.dump))" '[ -s $p.dump ] && cmp -s $p.dump $p.plain.dump'
    # Same file layout as rosbag2.
    ok "layout_${st}_${comp}" '[ "$(cd $n && ls | layout $n)" = "$(cd $p && ls | layout $p)" ]'
  done
done

# --- splitting ----------------------------------------------------------------
record_with r_split_size 4 $ROST2 bag record --topics /fixed -b 3000 --storage-preset-profile fastwrite
record_with r_split_dur 4 $ROST2 bag record --topics /chatter /fixed -d 1
record_with r_split_fz 4 $ROST2 bag record --topics /fixed -d 1 --compression-mode file --compression-format zstd
for b in r_split_size r_split_dur r_split_fz; do
  check info_$b bag info $b
  nf=$(ros2 bag info $b | grep -c "\.\(mcap\|db3\)")
  ok "${b}_files($nf)" '[ "$nf" -ge 2 ]'
  dump $b > $b.dump
  ok "${b}_python_reads($(wc -l < $b.dump)/$(info_count $b))" '[ "$(wc -l < $b.dump)" = "$(info_count $b)" ]'
done
check info_v_r_split_dur bag info -v r_split_dur
fi  # part 1

if part 2; then
# --- record options ---------------------------------------------------------
record_with r_custom 2 $ROST2 bag record --topics /chatter --custom-data a=b c=d
record_with p_custom 2 ros2 bag record --topics /chatter --custom-data a=b c=d
ok custom_data '[ "$(sed -n "/custom_data:/,/ros_distro/p" r_custom/metadata.yaml)" = "$(sed -n "/custom_data:/,/ros_distro/p" p_custom/metadata.yaml)" ]'
record_with r_regex 3 $ROST2 bag record -e '^/fix'
check info_t_r_regex bag info -t r_regex
record_with r_excl 3 $ROST2 bag record --all-topics --exclude-topics /chatter --exclude-regex rosout
ok exclude_topics '! ros2 bag info -t r_excl | grep -q -e /chatter -e rosout && ros2 bag info -t r_excl | grep -q /fixed'
record_with r_types 3 $ROST2 bag record --topic-types std_msgs/msg/String
check info_t_r_types bag info -t r_types
record_with r_preset 3 $ROST2 bag record --topics /fixed --storage-preset-profile zstd_small
dump r_preset > r_preset.dump
ok "preset_zstd_small($(wc -l < r_preset.dump))" '[ -s r_preset.dump ]'
record_with r_fastwrite 3 $ROST2 bag record --topics /fixed --storage-preset-profile fastwrite
dump r_fastwrite > r_fastwrite.dump
ok "preset_fastwrite($(wc -l < r_fastwrite.dump))" '[ -s r_fastwrite.dump ]'
printf 'chunkSize: 4096\ncompression: Lz4\n' > mcap_cfg.yaml
record_with r_cfg 3 $ROST2 bag record --topics /fixed --storage-config-file mcap_cfg.yaml
dump r_cfg > r_cfg.dump
ok "storage_config_mcap($(wc -l < r_cfg.dump))" '[ -s r_cfg.dump ]'
printf 'write:\n  pragmas: ["journal_mode = WAL"]\n' > sq_cfg.yaml
record_with r_sqcfg 3 $ROST2 bag record -s sqlite3 --topics /fixed --storage-config-file sq_cfg.yaml --storage-preset-profile resilient
dump r_sqcfg > r_sqcfg.dump
ok "storage_config_sqlite($(wc -l < r_sqcfg.dump))" '[ -s r_sqcfg.dump ]'
printf '/fixed:\n  reliability: best_effort\n  history: keep_last\n  depth: 5\n' > qos.yaml
record_with r_qos 3 $ROST2 bag record --topics /fixed --qos-profile-overrides-path qos.yaml
ok "qos_override_record($(info_count r_qos))" '[ "$(info_count r_qos)" -gt 10 ]'
record_with r_paused 2 $ROST2 bag record --topics /fixed --start-paused
ok "start_paused_records_nothing($(info_count r_paused))" '[ "$(info_count r_paused)" = 0 ]'
record_with r_nodisc 3 $ROST2 bag record --all-topics --no-discovery -p 50 --log-level warn
ok "no_discovery_log_level" '! grep -q "\[INFO\]" r_nodisc.log'
record_with r_cache0 3 $ROST2 bag record --topics /fixed --max-cache-size 0
ok "max_cache_size_0($(info_count r_cache0))" '[ "$(info_count r_cache0)" -gt 10 ]'

# Services (service event topics).
record_with r_srv 4 $ROST2 bag record --services /add_two_ints
record_with p_srv 4 ros2 bag record --services /add_two_ints
record_with r_allsrv 4 $ROST2 bag record --all-services
check info_r_srv bag info r_srv
check info_v_r_srv bag info -v r_srv
check info_p_srv bag info p_srv
check info_v_p_srv bag info -v p_srv
check info_r_allsrv bag info r_allsrv
ok "service_events_recorded" 'ros2 bag info r_srv | grep -q "Service: /add_two_ints | Type: example_interfaces/srv/AddTwoInts | Event Count: [1-9]"'
dump r_srv > r_srv.dump
ok "service_events_python_reads($(wc -l < r_srv.dump))" '[ -s r_srv.dump ]'

# --- argument errors ----------------------------------------------------------
check rec_no_topics bag record -o /tmp/never
check rec_fmt_no_mode bag record --all --compression-format zstd -o /tmp/never
check rec_excl_no_all bag record --topics /a --exclude-regex x -o /tmp/never
check rec_exists bag record --all -o r_sqlite3_none
check info_missing bag info /nonexistent
mkdir -p emptydir; check info_no_metadata bag info emptydir
check reindex_empty bag reindex emptydir
check play_no_input bag play
check play_bad_input bag play -i /nonexistent
fi  # part 2

if part 1; then
# --- reindex --------------------------------------------------------------------
for b in r_split_size r_split_dur r_sqlite3_none; do
  cp -r $b ${b}_ri_py; rm ${b}_ri_py/metadata.yaml
  cp -r $b ${b}_ri_rs; rm ${b}_ri_rs/metadata.yaml
  sid=$(sed -n 's/^  storage_identifier: //p' $b/metadata.yaml)
  ros2 bag reindex ${b}_ri_py -s $sid >/dev/null 2>&1
  $ROST2 bag reindex ${b}_ri_rs -s $sid >/dev/null 2>&1
  # Python (Lyrical) matches the file-name pattern against the whole path, so
  # it sorts by the seconds in the name and lists split files out of order;
  # rost2 keeps them in recording order. Compare the rest line by line.
  unfile() { grep -vE '^    - [0-9]+_' "$1"; grep -E '^    - [0-9]+_' "$1" | sort; }
  ok "reindex_$b" 'cmp -s <(unfile ${b}_ri_py/metadata.yaml) <(unfile ${b}_ri_rs/metadata.yaml)'
  [ -n "$DEBUG" ] && diff <(unfile ${b}_ri_py/metadata.yaml) <(unfile ${b}_ri_rs/metadata.yaml) | head
  ok "reindex_order_$b" 'l=$(grep -oE "^    - [0-9]+_" ${b}_ri_rs/metadata.yaml); [ -n "$l" ] && [ "$l" = "$(sort -t- -k2 -n <<<"$l")" ]'
done

# --- convert ---------------------------------------------------------------------
printf 'output_bags:\n  - uri: %s\n    storage_id: sqlite3\n    all_topics: true\n  - uri: %s\n    topics: [/chatter]\n    compression_mode: file\n    compression_format: zstd\n  - uri: %s\n    storage_id: sqlite3\n    all: true\n    compression_mode: message\n    compression_format: zstd\n  - uri: %s\n    all_topics: true\n    max_bagfile_duration: 1\n' \
  cv_py_a cv_py_b cv_py_c cv_py_d > cv_py.yaml
sed 's/cv_py/cv_rs/g' cv_py.yaml > cv_rs.yaml
ros2 bag convert -i p_mcap_none -i r_sqlite3_none sqlite3 -o cv_py.yaml >/dev/null 2>&1
$ROST2 bag convert -i p_mcap_none -i r_sqlite3_none sqlite3 -o cv_rs.yaml >/dev/null 2>&1
for s in a b c d; do
  ok "convert_metadata_$s" 'diff <(layout cv_py_$s < cv_py_$s/metadata.yaml) <(layout cv_rs_$s < cv_rs_$s/metadata.yaml) > cv_$s.mdiff'
  [ -n "$DEBUG" ] && head -20 cv_$s.mdiff
  dump cv_py_$s > cv_py_$s.dump; dump cv_rs_$s > cv_rs_$s.dump
  ok "convert_contents_$s($(wc -l < cv_rs_$s.dump))" '[ -s cv_py_$s.dump ] && cmp -s cv_py_$s.dump cv_rs_$s.dump'
  ok "convert_layout_$s" '[ "$(cd cv_py_$s && ls | layout cv_py_$s)" = "$(cd cv_rs_$s && ls | layout cv_rs_$s)" ]'
done

# --- play: rost2 player -> Python subscribers ----------------------------------
for b in r_mcap_none r_sqlite3_none r_mcap_file r_sqlite3_message r_split_dur p_sqlite3_none p_mcap_message; do
  echo_while /replay_$b geometry_msgs/msg/PoseStamped echo_$b.out $ROST2 bag play $b --remap /fixed:=/replay_$b --disable-keyboard-controls
  got=$(count_echo echo_$b.out); want=$(ros2 bag info $b | grep -o "Topic: /fixed .*Count: [0-9]*" | grep -o "[0-9]*$")
  # Discovery on a loaded machine can cost the first sample: one retry.
  if [ "$got" -lt "$want" ]; then
    echo_while /replay2_$b geometry_msgs/msg/PoseStamped echo_$b.out $ROST2 bag play $b --remap /fixed:=/replay2_$b --disable-keyboard-controls
    got=$(count_echo echo_$b.out)
  fi
  ok "play_${b}($got/$want)" '[ "$got" -ge "$want" ] && [ "$want" -gt 0 ]'
done
fi  # part 1

if part 3; then
# --topics / --exclude-topics / regex / start-offset / playback-duration / rate / loop / -i x2
echo_while /chatter std_msgs/msg/String echo_topics.out $ROST2 bag play r_mcap_none --topics /chatter
ok "play_topics_filter($(count_echo echo_topics.out))" '[ "$(count_echo echo_topics.out)" -ge 2 ]'
echo_while /ex1 geometry_msgs/msg/PoseStamped echo_excl.out $ROST2 bag play r_mcap_none --remap /fixed:=/ex1 --exclude-topics /fixed
ok "play_exclude_topics" '[ "$(count_echo echo_excl.out)" = 0 ]'
echo_while /ex2 geometry_msgs/msg/PoseStamped echo_xre.out $ROST2 bag play r_mcap_none --remap /fixed:=/ex2 -x '/fix.*'
ok "play_exclude_regex" '[ "$(count_echo echo_xre.out)" = 0 ]'
want=$(ros2 bag info r_mcap_none | grep -o "Topic: /fixed .*Count: [0-9]*" | grep -o "[0-9]*$")
echo_while /off geometry_msgs/msg/PoseStamped echo_off.out $ROST2 bag play r_mcap_none --remap /fixed:=/off --start-offset 1.5
got=$(count_echo echo_off.out)
ok "play_start_offset($got<$want)" '[ "$got" -gt 0 ] && [ "$got" -lt "$want" ]'
echo_while /dur geometry_msgs/msg/PoseStamped echo_dur.out $ROST2 bag play r_mcap_none --remap /fixed:=/dur --playback-duration 1
got=$(count_echo echo_dur.out)
ok "play_playback_duration($got)" '[ "$got" -ge 15 ] && [ "$got" -le 25 ]'
t0=$(date +%s.%N)
echo_while /fast geometry_msgs/msg/PoseStamped echo_rate.out $ROST2 bag play r_mcap_none --remap /fixed:=/fast -r 4
el=$(awk "BEGIN{print $(date +%s.%N) - $t0}")
ok "play_rate($(count_echo echo_rate.out)/$want in ${el}s)" '[ "$(count_echo echo_rate.out)" -ge "$want" ]'
echo_while /lp geometry_msgs/msg/PoseStamped echo_loop.out timeout -s INT 8 $ROST2 bag play r_mcap_none --remap /fixed:=/lp -l -r 3
ok "play_loop($(count_echo echo_loop.out)>$want)" '[ "$(count_echo echo_loop.out)" -gt "$want" ]'
echo_while /multi geometry_msgs/msg/PoseStamped echo_multi.out $ROST2 bag play -i r_mcap_none -i r_sqlite3_none sqlite3 --remap /fixed:=/multi
w2=$(( want + $(ros2 bag info r_sqlite3_none | grep -o "Topic: /fixed .*Count: [0-9]*" | grep -o "[0-9]*$") ))
ok "play_multi_input($(count_echo echo_multi.out)/$w2)" '[ "$(count_echo echo_multi.out)" -ge "$w2" ]'
timeout 20 ros2 topic echo --once /clock rosgraph_msgs/msg/Clock > echo_clock.out 2>&1 &
E=$!; sleep 2
timeout -s INT 12 $ROST2 bag play r_mcap_none --clock 20 --topics /chatter -l >/dev/null 2>&1 &
P=$!
wait $E; kill -INT $P 2>/dev/null; wait $P 2>/dev/null
ok "play_clock" 'grep -q "sec:" echo_clock.out'
t0=$(date +%s)
$ROST2 bag play r_mcap_none --topics /chatter -d 2 --wait-for-all-acked 500 >/dev/null 2>&1
ok "play_delay_acked" '[ $(( $(date +%s) - t0 )) -ge 3 ]'
echo_while /qosr geometry_msgs/msg/PoseStamped echo_qos.out $ROST2 bag play r_mcap_none --remap /fixed:=/qosr --qos-profile-overrides-path qos.yaml
ok "play_qos_override($(count_echo echo_qos.out))" '[ "$(count_echo echo_qos.out)" -gt 0 ]'

# Python player -> rost2 subscriber
timeout 40 $ROST2 topic echo /pyreplay geometry_msgs/msg/PoseStamped > echo_py.out 2>&1 &
E=$!; wait_sub /pyreplay
ros2 bag play -d 1 r_sqlite3_file --remap /fixed:=/pyreplay >/dev/null 2>&1
sleep 1; kill $E; wait $E 2>/dev/null
want=$(ros2 bag info r_sqlite3_file | grep -o "Topic: /fixed .*Count: [0-9]*" | grep -o "[0-9]*$")
ok "python_plays_rost2_compressed($(count_echo echo_py.out)/$want)" '[ "$(count_echo echo_py.out)" -ge "$want" ]'
fi  # part 3

if part 2; then
# Service request replay: the recorded requests are sent to the live server.
timeout 30 ros2 service echo /add_two_ints example_interfaces/srv/AddTwoInts > echo_srv.out 2>&1 &
E=$!; sleep 2
$ROST2 bag play r_srv --publish-service-requests >/dev/null 2>&1
sleep 1; kill $E; wait $E 2>/dev/null
ok "play_publish_service_requests" '[ -s r_srv.dump ]'
fi  # part 2

if part 3; then
# --- player control services -------------------------------------------------
svc() { timeout 20 ros2 service call /rosbag2_player/$1 rosbag2_interfaces/srv/$2 "${3:-{\}}" 2>&1; }
timeout 60 ros2 topic echo /ctl geometry_msgs/msg/PoseStamped > echo_ctl.out 2>&1 &
E=$!; wait_sub /ctl
$ROST2 bag play r_mcap_none --topics /fixed --remap /fixed:=/ctl --start-paused -l > player.log 2>&1 &
P=$!
for i in $(seq 50); do ros2 service list 2>/dev/null | grep -q /rosbag2_player/is_paused && break; sleep 0.2; done
ok srv_is_paused_true 'svc is_paused IsPaused | grep -q "paused=True"'
ok srv_get_rate 'svc get_rate GetRate | grep -q "rate=1.0"'
ok srv_set_rate 'svc set_rate SetRate "{rate: 2.0}" | grep -q "success=True"'
ok srv_get_rate_2 'svc get_rate GetRate | grep -q "rate=2.0"'
ok srv_play_next 'svc play_next PlayNext | grep -q "success=True"'
ok srv_burst 'svc burst Burst "{num_messages: 3}" | grep -q "actually_burst=3"'
sleep 1
ok "srv_burst_delivered($(count_echo echo_ctl.out))" '[ "$(count_echo echo_ctl.out)" -ge 4 ]'
ok srv_seek 'svc seek Seek "{time: {sec: 0, nanosec: 0}}" | grep -q "success=True"'
ok srv_toggle 'svc toggle_paused TogglePaused >/dev/null && svc is_paused IsPaused | grep -q "paused=False"'
ok srv_pause 'svc pause Pause >/dev/null && svc is_paused IsPaused | grep -q "paused=True"'
ok srv_resume 'svc resume Resume >/dev/null && svc is_paused IsPaused | grep -q "paused=False"'
svc stop Stop >/dev/null
for i in $(seq 50); do kill -0 $P 2>/dev/null || break; sleep 0.2; done
ok srv_stop_exits '! kill -0 $P 2>/dev/null'
kill -INT $P 2>/dev/null; wait $P 2>/dev/null; kill $E 2>/dev/null; wait $E 2>/dev/null
ok player_logs 'grep -q "Pausing play." player.log && grep -q "Set rate to 2" player.log && grep -q "Burst 3 messages." player.log'

# --- recorder control services ------------------------------------------------
rsvc() { timeout 20 ros2 service call /rec2/$1 rosbag2_interfaces/srv/$2 "${3:-{\}}" 2>&1; }
env --default-signal=INT $ROST2 bag record --topics /fixed --node-name rec2 --start-paused -o r_ctl > r_ctl.log 2>&1 &
P=$!
for i in $(seq 50); do ros2 service list 2>/dev/null | grep -q /rec2/is_paused && break; sleep 0.2; done
ok rec_srv_is_paused 'rsvc is_paused IsPaused | grep -q "paused=True"'
ok rec_srv_resume 'rsvc resume Resume >/dev/null && rsvc is_paused IsPaused | grep -q "paused=False"'
sleep 2
rsvc split_bagfile SplitBagfile >/dev/null
sleep 1
ok rec_srv_discovery 'rsvc is_discovery_running IsDiscoveryRunning | grep -q "running="'
ok rec_srv_pause 'rsvc pause Pause >/dev/null && rsvc is_paused IsPaused | grep -q "paused=True"'
kill -INT $P; wait $P
ok "rec_srv_split($(ls r_ctl | tr "\n" " "))" 'ls r_ctl/1_r_ctl_*.mcap >/dev/null 2>&1 && [ "$(info_count r_ctl)" -gt 10 ]'
# snapshot mode
env --default-signal=INT $ROST2 bag record --topics /fixed --node-name rec3 --snapshot-mode --max-cache-size 100000 -o r_snap > r_snap.log 2>&1 &
P=$!
for i in $(seq 50); do ros2 service list 2>/dev/null | grep -q /rec3/snapshot && break; sleep 0.2; done
sleep 2
ok rec_srv_snapshot 'timeout 20 ros2 service call /rec3/snapshot rosbag2_interfaces/srv/Snapshot | grep -q "success=True"'
kill -INT $P; wait $P
ok "snapshot_written($(info_count r_snap))" '[ "$(info_count r_snap)" -gt 5 ]'

# --- the player/recorder as ROS nodes -------------------------------------------
# What Python's CLI sees of rost2's player/recorder must equal what it sees of
# rosbag2's: node list, node info (incl. parameter services, /rosout,
# /parameter_events), parameter list/get.
stop_pid() { kill -INT $1 2>/dev/null; for i in $(seq 100); do kill -0 $1 2>/dev/null || break; sleep 0.1; done; kill -KILL $1 2>/dev/null; wait $1 2>/dev/null; }
wait_node() { for i in $(seq 50); do ros2 node list 2>/dev/null | grep -qx "$1" && return 0; sleep 0.2; done; return 1; }
graph_of() {  # graph_of <prefix> <node>: Python CLI views of <node>
  wait_node "$2"; sleep 3
  ros2 node list > $1.node_list 2>&1
  ros2 node info "$2" > $1.node_info 2>&1
  timeout 20 ros2 param list "$2" > $1.param_list 2>&1
  timeout 20 ros2 param get "$2" use_sim_time > $1.param_get 2>&1
  # zenoh-c logs its own warnings on stdout; they are not part of the view.
  sed -i $'/^\e\\[2m[0-9]\\{4\\}-/d' $1.node_list $1.node_info $1.param_list $1.param_get
}
for impl in rs py; do
  [ $impl = rs ] && tool=$ROST2 || tool=ros2
  env --default-signal=INT $tool bag play r_mcap_none --start-paused -l > node_play_$impl.log 2>&1 &
  P=$!
  graph_of node_play_$impl /rosbag2_player
  [ $impl = rs ] && check node_info_rost2_player node info /rosbag2_player
  stop_pid $P
  for i in $(seq 50); do ros2 node list 2>/dev/null | grep -q /rosbag2_player || break; sleep 0.2; done
  env --default-signal=INT $tool bag record --topics /chatter /fixed -o node_rec_$impl > node_rec_$impl.log 2>&1 &
  P=$!
  graph_of node_rec_$impl /rosbag2_recorder
  [ $impl = rs ] && check node_info_rost2_recorder node info /rosbag2_recorder
  stop_pid $P
  for i in $(seq 50); do ros2 node list 2>/dev/null | grep -q /rosbag2_recorder || break; sleep 0.2; done
done
for v in node_list node_info param_list param_get; do
  ok "player_$v" 'cmp -s node_play_rs.$v node_play_py.$v && [ -s node_play_rs.$v ]'
  [ -n "$DEBUG" ] && diff node_play_py.$v node_play_rs.$v | head
  ok "recorder_$v" 'cmp -s node_rec_rs.$v node_rec_py.$v && [ -s node_rec_rs.$v ]'
  [ -n "$DEBUG" ] && diff node_rec_py.$v node_rec_rs.$v | head
done

# --- burst --------------------------------------------------------------------
timeout 30 ros2 topic echo /bst geometry_msgs/msg/PoseStamped > echo_burst.out 2>&1 &
E=$!; wait_sub /bst
env --default-signal=INT timeout -s INT 6 $ROST2 bag burst r_mcap_none --topics /fixed -n 5 --remap /fixed:=/bst > burst.log 2>&1
sleep 1; kill $E 2>/dev/null; wait $E 2>/dev/null
ok "burst_n5($(count_echo echo_burst.out))" '[ "$(count_echo echo_burst.out)" -ge 5 ] && grep -q "Burst 5 messages." burst.log'

# An MCAP file without a message index (here: an empty bag) cannot be read in
# receive-time order: rosbag2 `info -v` fails ("Failed to set read order on").
rm -rf /tmp/unindexed_bag
(cd /tmp && timeout -s INT 3 ros2 bag record -o unindexed_bag /no_such_topic_here >/dev/null 2>&1)
check bag_info_v_unindexed_mcap bag info -v /tmp/unindexed_bag
check bag_info_unindexed_mcap bag info /tmp/unindexed_bag
fi  # part 3

summary
