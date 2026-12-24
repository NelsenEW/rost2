#!/usr/bin/env bash
# ros2cli features new in ROS 2 Lyrical: rost2 vs Python ros2.
#   docker run --rm -e ROS_DOMAIN_ID=71 -v $PWD/target/release/rost2:/rost2:ro \
#     -v $PWD/tools:/tools:ro rost2-test:lyrical-full bash /tools/e2e/lyrical.sh [action|topic|service|param|timeout|bag|bagopts ...]
# Each section starts its own nodes, so sections can run in parallel containers.
source "$(dirname "$0")/lib.sh"
HERE=$(cd "$(dirname "$0")" && pwd)
SECTIONS=${*:-${SECTIONS_ONLY:-action topic service param timeout bag bagopts}}
want() { [[ " $SECTIONS " == *" $1 "* ]]; }
daemons() { ros2 daemon start >/dev/null 2>&1; $ROST2 daemon start >/dev/null 2>&1; sleep 4; }

# both <name> <seconds> <args...>: run both tools at the same time for a while
# and compare stdout after FILTER (for streams that never end by themselves).
both() {
  local name=$1 secs=$2; shift 2
  python3 $HERE/run_for.py "$secs" ros2 "$@" >"$OUT/$name.ros2" 2>/dev/null & STREAMS+=($!)
  python3 $HERE/run_for.py "$secs" $ROST2 "$@" >"$OUT/$name.rost2" 2>"$OUT/$name.rost2.err" & STREAMS+=($!)
  wait_streams
  compare_streams "$name"
}
STREAMS=()
wait_streams() { [ ${#STREAMS[@]} = 0 ] || wait "${STREAMS[@]}" 2>/dev/null; STREAMS=(); }
compare_streams() {
  local name=$1
  sed -i -E "${FILTER:-}" "$OUT/$name.ros2" "$OUT/$name.rost2"
  if [ -n "${UNIQ:-}" ]; then sort -u -o "$OUT/$name.ros2" "$OUT/$name.ros2"; sort -u -o "$OUT/$name.rost2" "$OUT/$name.rost2"; fi
  if [ ! -s "$OUT/$name.ros2" ]; then fail=$((fail+1)); echo "FAIL $name (no output from Python ros2)"
  elif cmp -s "$OUT/$name.ros2" "$OUT/$name.rost2"; then pass=$((pass+1)); echo "PASS $name"
  else fail=$((fail+1)); echo "FAIL $name"; diff "$OUT/$name.ros2" "$OUT/$name.rost2" | head -${DIFF_LINES:-14} | sed 's/^/     /'; fi
}
# err <name> <args...>: compare stderr (last line of a traceback) and exit code.
err() {
  local name=$1; shift
  timeout 20 ros2 "$@" >/dev/null 2>"$OUT/$name.a" </dev/null; local c1=$?
  timeout 20 $ROST2 "$@" >/dev/null 2>"$OUT/$name.b" </dev/null; local c2=$?
  if [ "$(tail -n1 "$OUT/$name.a")" = "$(tail -n1 "$OUT/$name.b")" ] && [ $c1 = $c2 ]; then pass=$((pass+1)); echo "PASS $name"
  else fail=$((fail+1)); echo "FAIL $name (exit ros2=$c1 rost2=$c2)"; echo "     < $(tail -n1 "$OUT/$name.a")"; echo "     > $(tail -n1 "$OUT/$name.b")"; fi
}

fib_server() {
  cat >/tmp/fib.py <<'P'
import time, rclpy
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.service_introspection import ServiceIntrospectionState as S
from rclpy.qos import qos_profile_services_default as Q
from example_interfaces.action import Fibonacci
rclpy.init(); n = rclpy.create_node('fib_server')
def run(gh):
    f = Fibonacci.Feedback(); f.sequence = [0, 1]
    for i in range(1, gh.request.order):
        f.sequence.append(f.sequence[i] + f.sequence[i-1]); gh.publish_feedback(f); time.sleep(0.2)
    gh.succeed(); r = Fibonacci.Result(); r.sequence = f.sequence; return r
s = ActionServer(n, Fibonacci, 'fibonacci', run)
try: s.configure_introspection(n.get_clock(), Q, S.CONTENTS)
except Exception as e: print('no introspection:', e)
e = MultiThreadedExecutor(); e.add_node(n); e.spin()
P
  python3 /tmp/fib.py >/tmp/fib.log 2>&1 &
  sleep 3
}

if want action; then
  fib_server; daemons; cat /tmp/fib.log
  check find action find example_interfaces/action/Fibonacci
  check find_count action find -c example_interfaces/action/Fibonacci
  check find_none action find example_interfaces/action/Nope
  err echo_badiface action echo /fibonacci --interfaces 'GOAL_SERVICE|nope'
  err echo_emptyiface action echo /fibonacci --interfaces ''
  err echo_unknown action echo /nope
  err echo_badtype action echo /fibonacci example_interfaces/action/Nope
  # one goal is sent while both tools listen
  goal() { (sleep 5; ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci '{order: 5}' >/dev/null 2>&1) & }
  ECHO='s/^( *- )[0-9]+$/\1N/; s/(sec|nanosec): [0-9]+/\1: N/; s/, *[0-9]{9,}/,N/g; s/^([A-Z]+),[0-9,]*/\1,/'
  goal; FILTER=$ECHO both echo_feedback 12 action echo /fibonacci --interfaces FEEDBACK_TOPIC
  # accepted and executing are published at almost the same time, and a slow reader gets only the second
  goal; UNIQ=1 FILTER="$ECHO; s/^( +status: )[0-9]+/\1N/" both echo_status 12 action echo /fibonacci -i 'status_topic'
  goal; FILTER=$ECHO both echo_services 12 action echo /fibonacci -i 'GOAL_SERVICE|RESULT_SERVICE' --flow-style
  goal; UNIQ=1 FILTER="$ECHO; s/^( +status: )[0-9]+/\1N/" both echo_all 12 action echo /fibonacci example_interfaces/action/Fibonacci
  goal; UNIQ=1 FILTER='s/[0-9]+/N/g' both echo_csv 12 action echo /fibonacci --csv
fi

if want topic; then
  ros2 topic pub -r 20 /a std_msgs/msg/String '{data: hello}' >/dev/null 2>&1 &
  ros2 topic pub -r 10 /b geometry_msgs/msg/PointStamped '{header: auto, point: {x: 1.0}}' >/dev/null 2>&1 &
  ros2 topic pub -r 5 /arr std_msgs/msg/Float64MultiArray '{layout: {dim: [{label: x, size: 2, stride: 2}]}, data: [1.0, 2.5]}' >/dev/null 2>&1 &
  sleep 3; daemons
  # numbers vary: compare the shape (stats lines, tables), collapsing repeats
  N='s/[0-9]+(\.[0-9]+)?/N/g; s/=+/=/; s/ +/ /g; s/[KM]?B/B/g'
  UNIQ=1 FILTER=$N both hz_one 6 topic hz /a
  UNIQ=1 FILTER=$N both hz_two 6 topic hz /a /b
  UNIQ=1 FILTER=$N both hz_qos 6 topic hz /a --qos-reliability reliable --qos-depth 7
  UNIQ=1 FILTER=$N both bw_one 6 topic bw /a
  UNIQ=1 FILTER=$N both bw_two 6 topic bw /a /b
  UNIQ=1 FILTER=$N both delay_qos 6 topic delay /b --qos-profile default
  # the subscription a tool creates, seen by a third party (depth: Cyclone only)
  sub_qos() { # name args...
    local name=$1; shift; local t
    for t in ros2 $ROST2; do
      python3 $HERE/run_for.py 14 $t "$@" >/dev/null 2>&1 & STREAMS+=($!); sleep 6
      ros2 topic info -v --no-daemon --spin-time 2 "$TOPIC" | sed -n '/^Subscription count/,$p' | grep -E 'Subscription count|Reliability|Durability|Liveliness|History' >"$OUT/$name.$(basename $t)"
      wait_streams
    done
    FILTER='' compare_streams "$name"
  }
  TOPIC=/a sub_qos subqos_hz_default topic hz /a
  TOPIC=/a sub_qos subqos_hz_reliable topic hz /a --qos-reliability reliable
  TOPIC=/a sub_qos subqos_hz_depth topic hz /a --qos-depth 3
  TOPIC=/b sub_qos subqos_delay topic delay /b
  err hz_all_and_name topic hz -a /a
  err hz_no_tty topic hz
  err bw_no_tty topic bw
  err echo_no_tty topic echo
  err show_no_type interface show
  err param_no_tty param get
  err node_no_tty node info
  err topicinfo_no_tty topic info
  err topictype_no_tty topic type
  err run_no_package run
  err run_no_executable run demo_nodes_cpp
  check echo_two_fields topic echo --once /b --field point.x --field header.frame_id
  check echo_index topic echo --once /arr --field 'data.[1]'
  check echo_flow topic echo --once /arr --flow-style
  check echo_clear topic echo --once -c /a
  err echo_badindex topic echo --once /arr --field 'data.[9]'
  printf 'data: one\n---\ndata: two\n---\n' >/tmp/m.yaml
  check pub_yaml topic pub --yaml-file /tmp/m.yaml -w 0 -r 5 /y std_msgs/msg/String
fi

if want topic; then
  # Byte arrays after a Lyrical subscriber has come and gone: Python's
  # publisher then sends them on <topic>/_buf_cpu only.
  ros2 topic pub -r 10 /bytes std_msgs/msg/UInt8MultiArray "{data: [7, 255]}" >/dev/null 2>&1 &
  sleep 3
  for k in 1 2; do CMD_TIMEOUT=10 check bytes_after_ros2_echo_$k topic echo --once /bytes; done
  python3 $HERE/run_for.py 6 $ROST2 topic echo /bytes --field data >"$OUT/bytes_stream" 2>/dev/null
  # 10 Hz, each message once
  n=$(grep -c "7, 255" "$OUT/bytes_stream"); if [ "$n" -ge 30 ] && [ "$n" -le 62 ]; then pass=$((pass+1)); echo "PASS bytes_no_duplicates ($n)"; else fail=$((fail+1)); echo "FAIL bytes_no_duplicates ($n)"; fi
fi

if want service; then
  start_demo_graph; daemons
  REQ=(/add_two_ints example_interfaces/srv/AddTwoInts '{a: 1, b: 2}')
  # (the notice appears when discovery takes over 1 s)
  FILTER='/^waiting for service/d' check call_timeout service call --timeout 5 "${REQ[@]}"
  FILTER='/^waiting for service/d' check call_qos service call --qos-depth 3 --qos-reliability reliable "${REQ[@]}"
  err call_badrate service call -r 0 "${REQ[@]}"
  check info_verbose service info -v /add_two_ints
  check info_plain service info /add_two_ints
  FILTER='/^waiting for service/d' check call_profile service call --qos-profile services_default "${REQ[@]}"
fi

if want param; then
  start_demo_graph; daemons
  P=/parameter_blackboard
  check set_two param set $P aa 1 bb text
  check get_two param get $P aa bb
  check get_two_hide param get $P aa bb --hide-type
  check get_one param get $P aa
  check get_missing param get $P nope
  check get_all_nodes param get use_sim_time
  check get_all_nodes_hide param get use_sim_time --hide-type
  check get_nowhere param get nope
  check set_atomic param set --atomic $P aa 3 bb other
  check get_after_atomic param get $P aa bb
  err set_odd param set $P aa 1 bb
  check list_timeout param list $P --service-timeout 3
  check dump_timeout param dump $P --service-timeout 3
  check describe_timeout param describe $P aa --service-timeout 3
fi

if want timeout; then
  # servers that never answer: a node whose executor stops after discovery
  cat >/tmp/mute.py <<'P'
import rclpy, time
from example_interfaces.srv import AddTwoInts
from lifecycle_msgs.srv import GetState, GetAvailableTransitions, ChangeState
from composition_interfaces.srv import LoadNode, UnloadNode, ListNodes
rclpy.init(); n = rclpy.create_node('mute')
f = lambda q, r: r
n.create_service(AddTwoInts, 'mute_add', f)
n.create_service(GetState, '~/get_state', f)
n.create_service(GetAvailableTransitions, '~/get_available_transitions', f)
n.create_service(ChangeState, '~/change_state', f)
n.create_service(LoadNode, '~/_container/load_node', f)
n.create_service(UnloadNode, '~/_container/unload_node', f)
n.create_service(ListNodes, '~/_container/list_nodes', f)
time.sleep(600)
P
  python3 /tmp/mute.py & sleep 3; daemons
  err t_call service call --timeout 1.5 /mute_add example_interfaces/srv/AddTwoInts '{a: 1}'
  err t_param_get param get /mute x --service-timeout 1
  err t_param_set param set /mute x 1 --service-timeout 1
  err t_param_atomic param set --atomic /mute x 1 --service-timeout 1
  err t_param_describe param describe /mute x --service-timeout 1
  err t_param_delete param delete /mute x --service-timeout 1
  check t_param_list param list /mute --service-timeout 1
  err t_life_get lifecycle get /mute --timeout 1
  err t_life_list lifecycle list /mute --timeout 1
  err t_life_set lifecycle set /mute configure --timeout 1
  err t_comp_list component list /mute --timeout 1
  err t_comp_load component load /mute composition composition::Talker --timeout 1
  err t_comp_unload component unload /mute 1 --timeout 1
fi

if want bag; then
  fib_server; daemons
  ros2 topic pub -r 10 /plain std_msgs/msg/String '{data: x}' >/dev/null 2>&1 &
  cd /tmp; rm -rf by_ros2 by_rost2
  # both tools record the same goal at the same time
  python3 $HERE/run_for.py 14 ros2 bag record --disable-keyboard-controls -o by_ros2 --actions /fibonacci --topics /plain >/tmp/r1.log 2>&1 & STREAMS+=($!)
  python3 $HERE/run_for.py 14 $ROST2 bag record --disable-keyboard-controls -o by_rost2 --actions /fibonacci --topics /plain >/tmp/r2.log 2>&1 & STREAMS+=($!)
  sleep 6; ros2 action send_goal /fibonacci example_interfaces/action/Fibonacci '{order: 5}' >/dev/null 2>&1; wait_streams; sleep 1
  ok recorded_both '[ -f by_ros2/metadata.yaml ] && [ -f by_rost2/metadata.yaml ]'
  # With Fast DDS, Python's recorder often subscribes to one topic of this action and then stops looking
  # (also when rost2 is not running). Then there is nothing to compare with: rost2 must still have all six.
  subs() { grep -c "Subscribed to topic" $1; }
  ok rost2_recorded_all '[ "$(subs /tmp/r2.log)" = 6 ]'
  BAG=by_ros2; STALLED=; [ "$(subs /tmp/r1.log)" = 6 ] || { STALLED=1; BAG=by_rost2; echo "SKIP recorded, meta, schemas: Python ros2 subscribed to $(subs /tmp/r1.log) of 6 topics"; }
  # the readers: same bag, both tools
  for b in by_ros2 by_rost2; do
    check info_$b bag info $b
    check info_v_$b bag info -v $b
    check info_t_$b bag info -t $b
    check info_count_$b bag info --sort count $b
  done
  # the recorders: same actions, counts and types (file sizes differ)
  acts() { ros2 bag info -v $1 | sed -n '/^Actions/,$p' | sed -E 's/Size Contribution: [^|]*\| //'; }
  mcap_topics() { python3 -c "
import yaml,sys
for t in sorted(yaml.safe_load(open(sys.argv[1]+'/metadata.yaml'))['rosbag2_bagfile_information']['topics_with_message_count'],key=lambda t:t['topic_metadata']['name']):
    m=t['topic_metadata']; print(m['name'],m['type'],m['type_description_hash'])" $1; }
  [ -n "$STALLED" ] || {
  acts by_ros2 >"$OUT/recorded.ros2"; acts by_rost2 >"$OUT/recorded.rost2"
  FILTER='' compare_streams recorded
  mcap_topics by_ros2 >"$OUT/meta.ros2"; mcap_topics by_rost2 >"$OUT/meta.rost2"; FILTER='' compare_streams meta
  }
  for l in r1 r2; do grep -iE 'warn|error' /tmp/$l.log | sed -E 's/\[[0-9.]+\] //' | sort -u >/tmp/$l.w; done
  cp /tmp/r1.w "$OUT/warnings.ros2"; cp /tmp/r2.w "$OUT/warnings.rost2"
  ok same_warnings 'cmp -s /tmp/r1.w /tmp/r2.w'; diff /tmp/r1.w /tmp/r2.w | cut -c1-250 | head
  # the stored message definitions (schemas) of every topic
  schemas() { ros2 run rosbag2_py true 2>/dev/null; python3 - $1 <<'P'
import sys, rosbag2_py as r
b = r.SequentialReader(); b.open(r.StorageOptions(uri=sys.argv[1], storage_id='mcap'), r.ConverterOptions('', ''))
for d in sorted(b.get_all_message_definitions(), key=lambda d: d.topic_type):
  # Python's text for these two depends on the order topics are discovered in
  if d.topic_type.startswith('action_msgs/'): continue
  print('#####', d.topic_type, d.encoding); print(d.encoded_message_definition)
P
  }
  [ -n "$STALLED" ] || { schemas by_ros2 >"$OUT/schemas.ros2"; schemas by_rost2 >"$OUT/schemas.rost2"; FILTER='' compare_streams schemas; }
  # selection rules
  sel() { # name args: topics of a short recording by each tool
    local name=$1; shift; rm -rf s1 s2
    python3 $HERE/run_for.py 6 ros2 bag record --disable-keyboard-controls -o s1 "$@" >/dev/null 2>&1 & STREAMS+=($!)
    python3 $HERE/run_for.py 6 $ROST2 bag record --disable-keyboard-controls -o s2 "$@" >/dev/null 2>&1 & STREAMS+=($!)
    sleep 1; wait_streams; sleep 1
    mcap_topics s1 | cut -d' ' -f1 >"$OUT/$name.ros2"; mcap_topics s2 | cut -d' ' -f1 >"$OUT/$name.rost2"
    if [ ! -s "$OUT/$name.ros2" ] && [ -s "$OUT/$name.rost2" ]; then echo "SKIP $name: Python ros2 recorded nothing"; else FILTER='' compare_streams "$name"; fi
  }
  sel sel_all_actions --all-actions
  sel sel_all_but --all --exclude-actions /fibonacci
  sel sel_regex --regex fibo
  printf 'static_topics_and_types_list:\n - [/never, std_msgs/msg/String]\n' >/tmp/static.yaml
  sel sel_static --static-topics-path /tmp/static.yaml
  err rec_exclude_alone bag record --exclude-actions /fibonacci --topics /plain
  err rec_nothing bag record
  printf 'input_bags: [{uri: by_ros2, storage_id: mcap}]\n' >in.yaml
  for t in ros2 $ROST2; do
    n=$(basename $t); rm -rf conv; printf 'output_bags: [{uri: conv, storage_id: sqlite3, all: true}]\n' >outb.yaml
    $t bag convert --input-options in.yaml -o outb.yaml >/dev/null 2>&1; ros2 bag info conv | sed -E '/Bag size/d; s/[0-9_]{10}-[0-9_]{8}\.db3/TIME.db3/' >"$OUT/convert.$n"
  done
  FILTER='' compare_streams convert
  err conv_no_input bag convert -o outb.yaml
  err conv_both bag convert -i by_ros2 --input-options in.yaml -o outb.yaml
  err rec_badrate bag record -a --stats_max_publishing_rate 2000
  # replay as a client: the server must run the recorded goal again
  for t in ros2 $ROST2; do
    n=$(basename $t)
    python3 $HERE/run_for.py 25 ros2 topic echo /fibonacci/_action/feedback example_interfaces/action/Fibonacci_FeedbackMessage --field feedback >"$OUT/replay.$n" 2>/dev/null & STREAMS+=($!)
    sleep 4; timeout 18 $t bag play --disable-keyboard-controls --send-actions-as-client $BAG --actions /fibonacci --topics /none >/tmp/play.$n.log 2>&1
    sleep 1; pkill -INT -f 'topic echo /fibonacci'; wait_streams
  done
  FILTER='' compare_streams replay
  # replay of the raw interface topics
  for t in ros2 $ROST2; do
    n=$(basename $t)
    python3 $HERE/run_for.py 22 ros2 topic echo /other/_action/feedback example_interfaces/action/Fibonacci_FeedbackMessage --field feedback >"$OUT/raw.$n" 2>/dev/null & STREAMS+=($!)
    sleep 4; timeout 16 $t bag play --disable-keyboard-controls $BAG --actions /fibonacci --topics /none --remap /fibonacci/_action/feedback:=/other/_action/feedback >/dev/null 2>&1
    sleep 1; pkill -INT -f 'topic echo /other'; wait_streams
  done
  FILTER='' compare_streams raw
fi

if want bagopts; then
  B=/tmp/bagopts; rm -rf $B; mkdir -p $B; cd $B
  cat >view.py <<'P'
# view.py <bag>: what a recording looks like apart from its times and exact counts
import glob, os, sys, yaml, rosbag2_py
bag = sys.argv[1]
m = yaml.safe_load(open(bag + '/metadata.yaml'))['rosbag2_bagfile_information']
on_disk = sorted(f for f in os.listdir(bag) if f != 'metadata.yaml')
per_file = []
for f in m['relative_file_paths']:
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag + '/' + f, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    msgs = []
    while r.has_next(): msgs.append(r.read_next())
    per_file.append(msgs)
print('files kept:', len(per_file), 'same as on disk:', sorted(m['relative_file_paths']) == on_disk)
print('oldest deleted:', not m['relative_file_paths'][0].startswith('0_'))
print('file counts add up:', sum(f['message_count'] for f in m['files']) == m['message_count'] == sum(map(len, per_file)))
print('topic counts add up:', sum(t['message_count'] for t in m['topics_with_message_count']) == m['message_count'])
print('latched per file:', [sum(t == '/latched' for t, _, _ in f) for f in per_file][:3])
print('latched first:', [bool(f) and f[0][0] == '/latched' for f in per_file][1:3])
for f in per_file:
    if f and 'span' in sys.argv: print('span s:', round((f[-1][2] - f[0][2]) / 1e9))
P
  # each <name> <seconds> <record args...>: both tools record at the same time
  rec() {
    local name=$1 secs=$2 t n; shift 2
    for t in ros2 $ROST2; do n=$(basename $t); timeout -s INT -k 5 $secs env --default-signal=INT $t bag record -o ${name}_$n --node-name rec_$n "$@" >$name.$n.log 2>&1 & STREAMS+=($!); done
  }
  seen() { local name=$1 t n; shift; for t in ros2 $ROST2; do n=$(basename $t); python3 view.py ${name}_$n "$@" >"$OUT/$name.$n" 2>/dev/null; done; compare_streams $name; }
  logs() { local name=$1 re=$2 n; for n in ros2 rost2; do grep -oE "$re" $name.$n.log | sed -E 's/[0-9]+ (bytes|ns)/N \1/g; s/_(ros2|rost2)//; s/[0-9]{4}(_[0-9]{2}){2}-[0-9]{2}(_[0-9]{2}){2}/T/' | sort -u | head -4 >"$OUT/${name}_log.$n"; done; FILTER='' compare_streams ${name}_log; }
  ros2 topic pub -r 20 /fixed std_msgs/msg/String "{data: x}" >/dev/null 2>&1 &
  ros2 topic pub -1 -w 0 --keep-alive 60 --qos-durability transient_local --qos-reliability reliable /latched std_msgs/msg/String "{data: kept}" >/dev/null 2>&1 &
  sleep 4
  rec max_files 9 --topics /fixed -d 1 --max-bag-files 2
  rec uncached 5 --topics /fixed --max-cache-size 0
  rec repeat 6 --topics /latched /fixed -d 1 --repeat-transient-local /latched=1
  rec repeat_all 6 --topics /latched /fixed -d 1 --repeat-all-transient-local
  rec no_repeat 6 --topics /latched /fixed -d 1
  rec cache_time 5 --topics /fixed --max-cache-size 0 --max-cache-duration 1
  rec snap 11 --topics /latched /fixed --snapshot-mode --max-cache-size 0 --max-cache-duration 2 --repeat-transient-local /latched
  sleep 7; for n in ros2 rost2; do timeout 10 ros2 service call /rec_$n/snapshot rosbag2_interfaces/srv/Snapshot >/dev/null 2>&1 & STREAMS+=($!); done
  wait_streams
  for c in uncached repeat repeat_all no_repeat cache_time; do FILTER='s/^files kept: [0-9]+/files kept: N/' seen $c; done
  FILTER='' seen max_files
  FILTER='' seen snap span
  logs max_files 'Deleted oldest bagfile.*'
  logs repeat "Subscribed to topic.*"
  logs repeat_all "Subscribed to topic.*"
  err repeat_notopic bag record -a --repeat-transient-local =3
  err repeat_nodepth bag record -a --repeat-transient-local /x=
  err repeat_baddepth bag record -a --repeat-transient-local /x=a
  err repeat_zero bag record -a --repeat-transient-local /x=0
  err repeat_all_neg bag record -a --repeat-all-transient-local=-1
  # messages received in the opposite order of sending
  python3 - <<'P'
import rosbag2_py
from rclpy.serialization import serialize_message
from std_msgs.msg import String
w = rosbag2_py.SequentialWriter()
w.open(rosbag2_py.StorageOptions(uri='swapped', storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
w.create_topic(rosbag2_py.TopicMetadata(id=0, name='/order', type='std_msgs/msg/String', serialization_format='cdr'))
t0 = 1_700_000_000_000_000_000
for i in range(8):
    w.write('/order', serialize_message(String(data=f'm{i}')), t0 + i * 100_000_000, t0 + (7 - i) * 100_000_000)
w.close()
P
  for o in received sent; do
    for t in ros2 $ROST2; do
      n=$(basename $t)
      python3 $HERE/run_for.py 11 ros2 topic echo /order_${o}_$n std_msgs/msg/String --field data >"$OUT/order_$o.$n" 2>/dev/null & STREAMS+=($!)
      (sleep 4; timeout 8 $t bag play --disable-keyboard-controls -d 1 --message-order $o swapped --remap /order:=/order_${o}_$n >/dev/null 2>&1) &
    done
  done
  wait_streams
  for o in received sent; do FILTER='' compare_streams order_$o; done
fi

ros2 daemon stop >/dev/null 2>&1; $ROST2 daemon stop >/dev/null 2>&1
summary
