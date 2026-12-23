import sys, time, array, rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32MultiArray
kind, rate, secs = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
rclpy.init(); node = Node('benchpub')
if kind == 'small':
    pub = node.create_publisher(String, '/bench', 10); msg = String(data='x' * 64)
else:
    n = {'100k': 25000, '1m': 250000}[kind]
    pub = node.create_publisher(Float32MultiArray, '/bench', 10)
    msg = Float32MultiArray(); msg.data = array.array('f', [1.5] * n)
t0 = time.time()
while pub.get_subscription_count() < 1 and time.time() - t0 < 15:
    time.sleep(0.05)
# The subscription count is our view only; the subscriber matches our writer
# separately (rost2 under load: >1 s), and samples sent before that are lost
# beyond the history depth. Give it time.
time.sleep(2.0)
print("PUB start", flush=True)
total = int(rate * secs); period = 1.0 / rate; nxt = time.perf_counter(); t1 = time.perf_counter()
for i in range(total):
    if kind == 'small':
        msg.data = f'{i:06d}' + 'x' * 58  # same 64 bytes, numbered to locate losses
    pub.publish(msg); nxt += period
    d = nxt - time.perf_counter()
    if d > 0: time.sleep(d)
print(f"PUB sent={total} in {time.perf_counter()-t1:.2f}s", flush=True)
time.sleep(1.5)
