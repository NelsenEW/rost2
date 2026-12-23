//! rosbag2-compatible bags for rost2: `metadata.yaml` (format version 9),
//! MCAP and sqlite3 storage, zstd file/message compression, splitting,
//! reindexing and conversion, as rosbag2 (ROS 2 Jazzy) does them.

pub mod action;
pub mod compression;
pub mod convert;
pub mod info;
pub mod keyboard;
pub mod log;
pub mod metadata;
pub mod reader;
pub mod reindex;
pub mod schema;
pub mod service_event;
pub mod storage;
pub mod topic_filter;
pub mod writer;

pub use reader::{Bag, BagMessage, BagReader};
pub use storage::{MessageDefinition, RawMessage};
pub use writer::{SequentialWriter, WriterOptions};
