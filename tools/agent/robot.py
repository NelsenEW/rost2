#!/usr/bin/env python3
"""A small simulated robot for testing fault finding: robot.py [FAULT | @FILE].

With @FILE the fault is read from FILE, which is deleted: nothing on the robot names it.

Sensors, odometry, a planner, a motor driver and their transforms, as real ROS 2 nodes.
Without FAULT everything works. Each fault is one that people meet on real robots.
`crowd` is no fault: the healthy robot with 60 more nodes that do nothing.
"""
import math
import multiprocessing as mp
import os
import sys
import time

# fault -> what a correct explanation must contain (for people and graders)
FAULTS = {
    'qos': 'The scan topic /scan is published BEST_EFFORT by lidar_driver but obstacle_detector subscribes RELIABLE, so it receives nothing (QoS reliability mismatch).',
    'topic_name': 'motor_driver subscribes to /cmd_vel_safe but the planner publishes on /cmd_vel; nothing publishes /cmd_vel_safe (topic name mismatch / missing remap).',
    'dead_sensor': 'imu_driver is running and has a publisher on /imu/data but sends no messages.',
    'frozen_node': 'The planner node is frozen: its callback blocks its executor, so it publishes nothing and answers no service or parameter calls.',
    'tf_split': 'The transform odom -> base_link is missing (odometry does not publish it), so the TF tree is split in two.',
    'wrong_frame': 'lidar_driver publishes /scan with frame_id "laser", which does not exist in the TF tree (the frame is called lidar_link).',
    'old_clock': 'The /scan messages of lidar_driver carry stamps about 30 s in the past (wrong clock / stale stamps).',
    'sim_time': 'The planner has use_sim_time set to true but nothing publishes /clock, so its timers never fire.',
    'nan': 'odometry publishes NaN in the pose of /odom.',
    'type': 'motor_driver subscribes to /cmd_vel as geometry_msgs/msg/TwistStamped while the planner publishes geometry_msgs/msg/Twist, so they never connect (type mismatch).',
    'slow_param': 'The parameter publish_rate of lidar_driver was changed from 10.0 to 2.0, so /scan is much slower than normal.',
    # rost2 has no rule for these two: the values are valid, only their meaning is wrong
    'zero_speed': 'The parameter max_speed of the planner is 0.0, so it commands zero velocity on /cmd_vel.',
    'blocked_lidar': 'The lidar returns the same very short range (about 0.05 m, below its range_min of 0.1 m) for every beam: its lens is blocked or it is defective, so an obstacle is always reported.',
}

# what a user would say about it
SYMPTOMS = {
    'qos': 'The robot does not react to obstacles.',
    'topic_name': 'The robot does not move although the planner is running.',
    'dead_sensor': 'The position estimate of the robot is bad.',
    'frozen_node': 'The robot stopped moving.',
    'tf_split': 'The map view cannot show the robot at its position.',
    'wrong_frame': 'The laser scan cannot be displayed in the map view.',
    'old_clock': 'The navigation software rejects the laser data.',
    'sim_time': 'The robot does not move.',
    'nan': 'The robot disappeared from the map view.',
    'type': 'The robot does not move although the planner is running.',
    'slow_param': 'The robot reacts late to obstacles since yesterday.',
    'zero_speed': 'The robot does not move although everything seems to run.',
    'blocked_lidar': 'The robot always thinks that there is an obstacle in front of it.',
}


def node(name, setup, **kw):
    import rclpy
    from rclpy.node import Node
    rclpy.init(args=['--ros-args', '--log-level', 'fatal'])
    n = Node(name, **kw)
    keep = setup(n)  # noqa: F841
    rclpy.spin(n)


def stamp(n, offset=0.0):
    from rclpy.duration import Duration
    return (n.get_clock().now() + Duration(seconds=offset)).to_msg()


def lidar(n, fault):
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import LaserScan
    rate = n.declare_parameter('publish_rate', 2.0 if fault == 'slow_param' else 10.0).value
    n.declare_parameter('range_max', 12.0)
    reliability = ReliabilityPolicy.BEST_EFFORT if fault == 'qos' else ReliabilityPolicy.RELIABLE
    pub = n.create_publisher(LaserScan, '/scan', QoSProfile(depth=5, reliability=reliability))

    def tick():
        m = LaserScan(angle_min=-1.57, angle_max=1.57, angle_increment=0.0314, range_min=0.1, range_max=12.0)
        m.header.stamp = stamp(n, -30.0 if fault == 'old_clock' else 0.0)
        m.header.frame_id = 'laser' if fault == 'wrong_frame' else 'lidar_link'
        m.ranges = [0.05] * 100 if fault == 'blocked_lidar' else [3.0 + math.sin(i / 9) for i in range(100)]
        pub.publish(m)
    return n.create_timer(1 / rate, tick)


def imu(n, fault):
    from sensor_msgs.msg import Imu
    pub = n.create_publisher(Imu, '/imu/data', 10)

    def tick():
        m = Imu()
        m.header.stamp, m.header.frame_id = stamp(n), 'imu_link'
        m.linear_acceleration.z, m.orientation.w = 9.81, 1.0
        if fault != 'dead_sensor':
            pub.publish(m)
    return n.create_timer(0.02, tick)


def odometry(n, fault):
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from tf2_msgs.msg import TFMessage
    pub, tf = n.create_publisher(Odometry, '/odom', 10), n.create_publisher(TFMessage, '/tf', 100)
    n.create_subscription(Imu, '/imu/data', lambda m: None, 10)

    def tick():
        t = time.time() % 60
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp(n), 'odom', 'base_link'
        m.pose.pose.position.x = math.nan if fault == 'nan' else 0.1 * t
        m.pose.pose.orientation.w = 1.0
        pub.publish(m)
        links = [('map', 'odom')] + ([] if fault == 'tf_split' else [('odom', 'base_link')])
        out = TFMessage()
        for parent, child in links:
            x = TransformStamped()
            x.header.stamp, x.header.frame_id, x.child_frame_id = stamp(n), parent, child
            x.transform.rotation.w = 1.0
            out.transforms.append(x)
        tf.publish(out)
    return n.create_timer(0.05, tick)


def description(n, fault):
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from tf2_msgs.msg import TFMessage
    pub = n.create_publisher(TFMessage, '/tf_static', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    out = TFMessage()
    for child in ('lidar_link', 'imu_link', 'camera_link'):
        x = TransformStamped()
        x.header.stamp, x.header.frame_id, x.child_frame_id = stamp(n), 'base_link', child
        x.transform.rotation.w = 1.0
        out.transforms.append(x)
    pub.publish(out)
    return pub


def detector(n, fault):
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32
    pub = n.create_publisher(Float32, '/closest_obstacle', 10)
    return n.create_subscription(LaserScan, '/scan', lambda m: pub.publish(Float32(data=min(m.ranges))), 10)


def planner(n, fault):
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float32
    speed = n.declare_parameter('max_speed', 0.0 if fault == 'zero_speed' else 0.5).value
    pub = n.create_publisher(Twist, '/cmd_vel', 10)
    n.create_subscription(Float32, '/closest_obstacle', lambda m: None, 10)
    n.create_subscription(Odometry, '/odom', lambda m: None, 10)
    n.create_subscription(PoseStamped, '/goal_pose', lambda m: None, 10)

    def tick():
        if fault == 'frozen_node':
            time.sleep(100000)
        m = Twist()
        m.linear.x = speed
        pub.publish(m)
    return n.create_timer(0.1, tick)


def motors(n, fault):
    from geometry_msgs.msg import Twist, TwistStamped
    return n.create_subscription(TwistStamped if fault == 'type' else Twist, '/cmd_vel_safe' if fault == 'topic_name' else '/cmd_vel', lambda m: None, 10)


def battery(n, fault):
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import Header
    pub = n.create_publisher(BatteryState, '/battery', 10)
    return n.create_timer(1.0, lambda: pub.publish(BatteryState(header=Header(stamp=stamp(n)), voltage=24.6, percentage=0.8, present=True)))


def camera(n, fault):
    from sensor_msgs.msg import Image
    pub = n.create_publisher(Image, '/camera/image_raw', 5)
    data = bytes(320 * 240 * 3)

    def tick():
        m = Image(height=240, width=320, encoding='rgb8', step=960, data=data)
        m.header.stamp, m.header.frame_id = stamp(n), 'camera_link'
        pub.publish(m)
    return n.create_timer(0.1, tick)


def crowd():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    rclpy.init(args=['--ros-args', '--log-level', 'fatal'])
    executor = SingleThreadedExecutor()
    for i in range(60):
        executor.add_node(rclpy.create_node(f'extra_{i}'))
    executor.spin()


NODES = {
    'lidar_driver': lidar, 'imu_driver': imu, 'odometry': odometry, 'robot_description': description,
    'obstacle_detector': detector, 'planner': planner, 'motor_driver': motors, 'battery_monitor': battery, 'camera_driver': camera,
}


def main():
    fault = sys.argv[1] if len(sys.argv) > 1 else 'healthy'
    if fault.startswith('@'):
        file = fault[1:]
        with open(file) as f:
            fault = f.read().strip()
        os.remove(file)
    if fault not in ('healthy', 'crowd') and fault not in FAULTS:
        sys.exit(f'unknown fault {fault}; one of: healthy crowd {" ".join(FAULTS)}')
    from rclpy.parameter import Parameter
    for name, make in NODES.items():
        kw = {}
        if fault == 'sim_time' and name == 'planner':
            kw['parameter_overrides'] = [Parameter('use_sim_time', value=True)]
        # fork: the code of the nodes is only in this process once its file is deleted
        mp.get_context('fork').Process(target=node, args=(name, lambda n, m=make: m(n, fault)), kwargs=kw, daemon=True).start()
    if fault == 'crowd':
        mp.get_context('fork').Process(target=crowd, daemon=True).start()
    while True:
        time.sleep(60)


if __name__ == '__main__':
    main()
