# Security

Please report a vulnerability privately: on GitHub, **Security → Report a vulnerability**. Do not open a public issue.
Say which command and which input or network setup triggers it. Only the latest release gets fixes.

rost2 reads data from the ROS network and from bag files, so a crash, hang or memory growth caused by such data counts.
Like `ros2`, it trusts everyone on the network unless SROS 2 is enabled (`ROS_SECURITY_ENABLE=true`).
