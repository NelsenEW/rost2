//! Core of rost2: ROS 2 interface parsing, a dynamic CDR codec and
//! ros2cli-compatible output formatting. No middleware dependencies.

pub mod cdr;
pub mod defaults;
pub mod format;
pub mod idl;
pub mod input;
pub mod value;
pub mod pyexpr;
pub mod yaml11;

pub use value::{Array, Struct, Value};
