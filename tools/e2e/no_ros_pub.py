"""Publish one fixed message per type at 10 Hz (for no_ros.sh)."""
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from example_interfaces.msg import String
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu, LaserScan
from tf2_msgs.msg import TFMessage

rclpy.init()
node = Node('robot')
odom = Odometry(child_frame_id='base_link')
odom.header.frame_id = 'odom'
odom.header.stamp.sec = 7
odom.pose.pose.position.x = 1.25
odom.twist.twist.angular.z = -0.5
tf = TransformStamped(child_frame_id='laser')
tf.header.frame_id = 'base_link'
messages = {
    'text': String(data='hello from a node'),
    'odom': odom,
    'scan': LaserScan(angle_min=-1.5, angle_max=1.5, ranges=[1.0, 2.5, float('inf')]),
    'imu': Imu(),
    'image': Image(height=2, width=2, encoding='mono8', step=2, data=bytes([1, 2, 3, 250])),
    'transforms': TFMessage(transforms=[tf]),
    'diagnostics': DiagnosticArray(status=[DiagnosticStatus(level=b'\x01', name='motor', values=[KeyValue(key='temp', value='41')])]),
}
publishers = [(node.create_publisher(type(m), topic, 10), m) for topic, m in messages.items()]
node.create_timer(0.1, lambda: [p.publish(m) for p, m in publishers])
rclpy.spin(node)
