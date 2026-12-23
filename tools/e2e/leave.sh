#!/usr/bin/env bash
# A stopped rost2 leaves the graph at once, and a new subscriber gets no old
# samples even while a crashed one is still around. Run per RMW:
#   docker run --rm -e ROS_DOMAIN_ID=71 -v $PWD/target/release/rost2:/rost2:ro \
#     -v $PWD/tools:/tools:ro rost2-test:lyrical-full bash /tools/e2e/leave.sh
source "$(dirname "$0")/lib.sh"; cd /tmp
cat >leave.py <<'P'
import os, signal, subprocess, sys, time
import rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('watch')
R = sys.argv[1]; big = 'x' * 300_000
def ok(name, cond, note=''): print(('PASS ' if cond else 'FAIL ') + name, note, flush=True)
def wait(cond, secs):
    end = time.time() + secs
    while not cond() and time.time() < end: time.sleep(.02)
    return cond()
def start(t, *args, ignore=False):
    p = n.create_publisher(String, t, 10)
    pr = subprocess.Popen([R, 'topic', 'echo', t, 'std_msgs/msg/String', '--field', 'data', *args], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                          preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_IGN if ignore else signal.SIG_DFL))
    wait(lambda: p.get_subscription_count() > 0, 10); time.sleep(.5)
    return p, pr
for i, how in enumerate(['SIGINT', 'SIGTERM', 'SIGHUP', 'pipe', 'once']):
    p, pr = start(f'/leave{i}', *(['--once'] if how == 'once' else []))
    if how in ('pipe', 'once'):
        if how == 'pipe': pr.stdout.close()
        for _ in range(4): p.publish(String(data='x')); time.sleep(.1)
    else: pr.send_signal(getattr(signal, how))
    try: rc = pr.wait(5)
    except subprocess.TimeoutExpired: rc = 'hung'; pr.kill()
    t0 = time.time(); gone = wait(lambda: n.count_subscribers(f'/leave{i}') == 0, 3)
    want = 0 if how in ('pipe', 'once') else -getattr(signal, how)
    ok(f'leaves_graph_{how}', gone and rc == want, f'rc={rc} gone={gone} after {time.time()-t0:.2f}s')
p, pr = start('/ign', ignore=True); pr.send_signal(signal.SIGINT); time.sleep(1)
ok('ignored_sigint_stays_ignored', pr.poll() is None); pr.terminate(); pr.wait(5)
# crashed subscriber (SIGKILL): the writer keeps its history; ours must not ask for it
p, pr = start('/old'); pr.kill(); pr.wait()
i = 0
for _ in range(15): p.publish(String(data=f'old{i}')); i += 1; time.sleep(.05)
q = subprocess.Popen([R, 'topic', 'echo', '/old', 'std_msgs/msg/String', '--field', 'data'], stdout=open('old.txt', 'w'), stderr=subprocess.DEVNULL)
have = p.get_subscription_count(); wait(lambda: p.get_subscription_count() > have, 10); time.sleep(1)
for k in range(10): p.publish(String(data=f'new{k}')); time.sleep(.05)
time.sleep(1); q.send_signal(signal.SIGINT); q.wait(5)
got = [l for l in open('old.txt').read().split('\n') if l[:3] in ('old', 'new')]
ok('no_history_with_crashed_subscriber', got == [f'new{k}' for k in range(10)], str(got[:12]))
# the first sample after the match is a large, fragmented one
q = subprocess.Popen([R, 'topic', 'echo', '/big', 'std_msgs/msg/String', '--field', 'data', '--full-length', '--once'], stdout=open('big.txt', 'w'), stderr=subprocess.DEVNULL)
p = n.create_publisher(String, '/big', 10)
wait(lambda: p.get_subscription_count() > 0, 10); p.publish(String(data=big))
try: q.wait(8)
except subprocess.TimeoutExpired: q.kill()
ok('first_large_sample_received', len(open('big.txt').read()) >= len(big), str(os.path.getsize('big.txt')))
# SIGTERM ends a recording cleanly
p = n.create_publisher(String, '/rec', 10)
q = subprocess.Popen([R, 'bag', 'record', '-o', 'termbag', '--topics', '/rec'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
wait(lambda: p.get_subscription_count() > 0, 10)
for _ in range(10): p.publish(String(data='x')); time.sleep(.05)
q.terminate(); rc = q.wait(8)
ok('sigterm_finishes_recording', os.path.exists('termbag/metadata.yaml'), f'rc={rc}')
P
python3 leave.py $ROST2 | tee leave.out
pass=$(grep -c ^PASS leave.out); fail=$(grep -c ^FAIL leave.out); [ $((pass+fail)) = 9 ] || fail=$((fail+1))
summary
