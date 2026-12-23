#!/usr/bin/env python3
"""ros2 vs rost2: time, memory and CPU of the same commands on the same graph.

Runs inside a sourced ROS 2 container; use tools/bench/run.sh. Every number is
the kernel's own account of the process (wait4: wall time, peak RSS, CPU time).
Both tools alternate, so a change in machine load hits both.
"""
import argparse, json, os, platform, shutil, signal, statistics, subprocess, sys, tempfile, time

ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument('--rost2', default='/rost2')
ap.add_argument('--runs', type=int, default=20, help='timed runs per command and tool')
ap.add_argument('--stream-seconds', type=float, default=10)
ap.add_argument('--out', default='/out/results.json')
A = ap.parse_args()
TOOLS = {'ros2': 'ros2', 'rost2': A.rost2}
RMW = os.environ.get('RMW_IMPLEMENTATION') or 'rmw_fastrtps_cpp'
WARMUP = 3
STOP_WAIT = 5  # seconds from Ctrl-C to the exit; both normally take well under one
hung = []
W = tempfile.mkdtemp(); os.chdir(W)

COMMANDS = [  # (group, label, arguments)
    ('query', 'topic list', ['topic', 'list']),
    ('query', 'node info', ['node', 'info', '/talker']),
    ('query', 'topic info -v', ['topic', 'info', '-v', '/chatter']),
    ('query', 'service list', ['service', 'list']),
    ('query', 'action list', ['action', 'list']),
    ('query', 'interface show', ['interface', 'show', 'geometry_msgs/msg/PoseStamped']),
    ('query', 'pkg list', ['pkg', 'list']),
    ('query', 'bag info', ['bag', 'info', 'small_bag']),
    ('query', '--help', ['--help']),
    ('graph', 'topic echo --once', ['topic', 'echo', '--once', '/fixed']),
    ('graph', 'topic pub -1', ['topic', 'pub', '-1', '-w', '0', '/bench', 'std_msgs/msg/String', '{data: x}']),
    ('graph', 'service call', ['service', 'call', '/add_two_ints', 'example_interfaces/srv/AddTwoInts', '{a: 1, b: 2}']),
    ('graph', 'param get', ['param', 'get', '/talker', 'use_sim_time']),
    ('graph', 'topic list --no-daemon', ['topic', 'list', '--no-daemon']),
]
STREAMS = [  # long-running, stopped with Ctrl-C
    ('echo, 1000 small msgs/s', ['topic', 'echo', '/fast']),
    ('hz, 1000 small msgs/s', ['topic', 'hz', '/fast']),
    ('echo, 1 MB at 30 Hz', ['topic', 'echo', '/big']),
    ('bag record, 1 MB at 30 Hz', ['bag', 'record', '--topics', '/big', '-o', None]),
]
PUBLISHER = '''
import array, sys, rclpy
from std_msgs.msg import String, UInt8MultiArray
rclpy.init(); n = rclpy.create_node('bench_' + sys.argv[1])
if sys.argv[1] == 'fast': p = n.create_publisher(String, '/fast', 10); m = String(data='x' * 50); hz = 1000
else: p = n.create_publisher(UInt8MultiArray, '/big', 10); m = UInt8MultiArray(data=array.array('B', bytes(1_000_000))); hz = 30
n.create_timer(1 / hz, lambda: p.publish(m)); rclpy.spin(n)
'''
background = []


def start(*cmd):
    background.append(subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True))


def stop_all():
    for p in background:
        try: os.killpg(p.pid, signal.SIGKILL)
        except ProcessLookupError: pass


def run(cmd, seconds=None):
    t = time.perf_counter()
    err = tempfile.TemporaryFile()
    p = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=err,
                         preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
    if seconds:
        time.sleep(seconds)
        if os.waitid(os.P_PID, p.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT):
            sys.exit(f'{cmd} ended by itself: nothing to compare')
        os.kill(p.pid, signal.SIGINT)
        # A tool that ignores Ctrl-C is killed, and reported in the results.
        end = time.time() + STOP_WAIT
        while time.time() < end and not os.waitid(os.P_PID, p.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT):
            time.sleep(.05)
        if not os.waitid(os.P_PID, p.pid, os.WEXITED | os.WNOHANG | os.WNOWAIT):
            hung.append(' '.join(['ros2' if cmd[0] == 'ros2' else 'rost2', *cmd[1:]])); p.kill()
    _, status, ru = os.wait4(p.pid, 0)
    wall = time.perf_counter() - t
    if not seconds and status != 0:
        err.seek(0)
        sys.exit(f'{cmd} failed with status {status}: nothing to compare\n' + err.read().decode(errors='replace')[-2000:])
    return {'ms': wall * 1e3, 'mb': ru.ru_maxrss / 1024, 'cpu_ms': (ru.ru_utime + ru.ru_stime) * 1e3}


def summary(runs):
    out = {}
    for k in runs[0]:
        v = [r[k] for r in runs]
        out[k] = {'median': statistics.median(v), 'min': min(v), 'max': max(v), 'n': len(v)}
    return out


def pair(args, n, warmup, seconds=None, prepare=None):
    runs = {t: [] for t in TOOLS}
    for i in range(warmup + n):
        for t, exe in TOOLS.items():
            a = [prepare(t, i) if x is None else x for x in args] if prepare else args
            r = run([exe, *a], seconds)
            if i >= warmup: runs[t].append(r)
    return {t: summary(r) for t, r in runs.items()}


try:
    open('pub.py', 'w').write(PUBLISHER)
    start('ros2', 'run', 'demo_nodes_cpp', 'talker')
    start('ros2', 'run', 'demo_nodes_cpp', 'add_two_ints_server')
    start('ros2', 'topic', 'pub', '-r', '20', '/fixed', 'geometry_msgs/msg/PoseStamped', '{header: {frame_id: map}}')
    time.sleep(4)
    run(['ros2', 'bag', 'record', '-o', 'small_bag', '--topics', '/chatter', '/fixed'], 4)
    for exe in TOOLS.values(): subprocess.run([exe, 'daemon', 'start'], stdout=subprocess.DEVNULL)
    time.sleep(3)
    commands = []
    for group, label, args in COMMANDS:
        r = pair(args, A.runs, WARMUP); commands.append({'group': group, 'label': label, 'args': args, **r})
        print(f"{label:28} {r['ros2']['ms']['median']:8.1f} ms -> {r['rost2']['ms']['median']:7.1f} ms   "
              f"{r['ros2']['mb']['median']:5.0f} MB -> {r['rost2']['mb']['median']:4.0f} MB", flush=True)
    streams = []
    for label, args in STREAMS:
        topic = '/fast' if '/fast' in args else '/big'
        start('python3', 'pub.py', topic[1:])
        while any(topic not in subprocess.run([t, 'topic', 'list'], capture_output=True, text=True).stdout.split() for t in TOOLS.values()):
            time.sleep(.2)
        time.sleep(1)
        def fresh(tool, i):
            d = f'rec_{tool}'; shutil.rmtree(d, True); return d
        r = pair(args, 3, 0, A.stream_seconds, fresh); streams.append({'label': label, 'args': args, 'seconds': A.stream_seconds, **r})
        os.killpg(background.pop().pid, signal.SIGKILL)
        print(f"{label:28} {r['ros2']['mb']['median']:5.0f} MB -> {r['rost2']['mb']['median']:4.0f} MB   "
              f"cpu {r['ros2']['cpu_ms']['median'] / 1e3:5.2f} s -> {r['rost2']['cpu_ms']['median'] / 1e3:5.2f} s", flush=True)
    cpu = next((l.split(':')[1].strip() for l in open('/proc/cpuinfo') if l.startswith('model name')), platform.machine())
    json.dump({'date': time.strftime('%Y-%m-%d'), 'distro': os.environ.get('ROS_DISTRO'), 'rmw': RMW, 'cpu': cpu, 'cores': os.cpu_count(),
               'load_1min': os.getloadavg()[0], 'ignored_ctrl_c': hung, 'runs': A.runs, 'commands': commands, 'streams': streams}, open(A.out, 'w'), indent=1)
finally:
    stop_all()
