//! Command-line defaults that mirror ros2cli (ROS 2 Jazzy) so rost2 behaves
//! identically when flags are omitted. Each value cites its origin.

/// `ros2 topic echo --truncate-length` (ros2topic/verb/echo.py, `DEFAULT_TRUNCATE_LENGTH`).
pub const ECHO_TRUNCATE_LENGTH: usize = 128;

/// `ros2 topic hz --window` (ros2topic/verb/hz.py, `DEFAULT_WINDOW_SIZE`).
pub const HZ_WINDOW: usize = 10_000;

/// `ros2 topic delay --window` (ros2topic/verb/delay.py, `DEFAULT_WINDOW_SIZE`).
pub const DELAY_WINDOW: usize = 10_000;

/// `ros2 topic bw --window` (ros2topic/verb/bw.py, `DEFAULT_WINDOW_SIZE`).
pub const BW_WINDOW: usize = 100;

/// `ros2 topic pub --rate` in Hz (ros2topic/verb/pub.py).
pub const PUB_RATE_HZ: f64 = 1.0;

/// `ros2 topic pub --print` (ros2topic/verb/pub.py).
pub const PUB_PRINT_NTH: u64 = 1;

/// `ros2 topic pub --keep-alive` in seconds (ros2topic/verb/pub.py).
pub const PUB_KEEP_ALIVE_S: f64 = 0.1;

/// `ros2 param <verb> --timeout` in seconds (ros2param/api `DEFAULT_TIMEOUT`).
pub const PARAM_NODE_TIMEOUT_S: f64 = 1.0;

/// QoS profile `topic echo`/`hz`/`bw` subscribe with (ros2topic: `sensor_data`).
pub const SUBSCRIBE_QOS_PROFILE: &str = "sensor_data";

/// QoS profile `topic pub` publishes with (ros2topic: `default`).
pub const PUBLISH_QOS_PROFILE: &str = "default";
