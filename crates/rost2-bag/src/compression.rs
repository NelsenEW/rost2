//! rosbag2 compression (`rosbag2_compression_zstd`): whole storage files
//! (`<file>.zstd`, FILE mode) or each message payload (MESSAGE mode).

use anyhow::{Context, Result, bail};
use std::fs::File;
use std::io::{BufReader, BufWriter};
use std::path::{Path, PathBuf};

/// The only compression plugin in rosbag2 (Jazzy).
pub const ZSTD: &str = "zstd";
/// `kDefaultZstdCompressionLevel`.
const ZSTD_LEVEL: i32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CompressionMode {
    #[default]
    None,
    File,
    Message,
}

impl CompressionMode {
    /// `compression_mode_from_string` (case-insensitive; unknown = NONE).
    pub fn parse(s: &str) -> CompressionMode {
        match s.to_ascii_uppercase().as_str() {
            "FILE" => CompressionMode::File,
            "MESSAGE" => CompressionMode::Message,
            _ => CompressionMode::None,
        }
    }
    pub fn as_str(self) -> &'static str {
        match self {
            CompressionMode::None => "NONE",
            CompressionMode::File => "FILE",
            CompressionMode::Message => "MESSAGE",
        }
    }
}

pub fn check_format(format: &str) -> Result<()> {
    if format != ZSTD {
        bail!("Compression format '{format}' is not supported.");
    }
    Ok(())
}

/// Compress `path` into `path.zstd` and return the new path.
pub fn compress_file(path: &Path) -> Result<PathBuf> {
    let out = PathBuf::from(format!("{}.{ZSTD}", path.display()));
    let result = compress_to(path, &out);
    if result.is_err() {
        let _ = std::fs::remove_file(&out); // incomplete; the original is still there
    }
    result.map(|()| out)
}

fn compress_to(path: &Path, out: &Path) -> Result<()> {
    let mut input = BufReader::new(File::open(path).with_context(|| format!("opening {}", path.display()))?);
    let output = BufWriter::new(File::create(out).with_context(|| format!("creating {}", out.display()))?);
    let mut enc = zstd::stream::Encoder::new(output, ZSTD_LEVEL)?;
    std::io::copy(&mut input, &mut enc)?;
    // The caller deletes the original, so the copy must have reached the disk.
    enc.finish()?.into_inner().map_err(|e| e.into_error())?.sync_all()?;
    Ok(())
}

/// A decompressed copy of a storage file, deleted on drop.
pub struct TempCopy(PathBuf);

impl TempCopy {
    pub fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for TempCopy {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.0);
    }
}

/// Decompress a `.zstd` storage file next to it (like rosbag2), or into the temporary
/// directory when the bag's directory is read-only.
pub fn decompress_file(path: &Path) -> Result<TempCopy> {
    use std::os::unix::fs::OpenOptionsExt;
    static N: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);
    let create = |dir: &Path| {
        let n = N.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_nanos());
        let p = dir.join(format!(".rost2-{}-{n}-{t:x}.tmp", std::process::id()));
        // create_new: never follows or reuses a file somebody else put there
        std::fs::OpenOptions::new().write(true).create_new(true).mode(0o600).open(&p).map(|f| (TempCopy(p), f))
    };
    let input = BufReader::new(File::open(path).with_context(|| format!("opening {}", path.display()))?);
    let dir = path.parent().filter(|d| !d.as_os_str().is_empty()).unwrap_or(Path::new("."));
    let (copy, file) = create(dir).or_else(|_| create(&std::env::temp_dir())).with_context(|| format!("decompressing {}", path.display()))?;
    let mut out = BufWriter::new(file);
    zstd::stream::copy_decode(input, &mut out).with_context(|| format!("ZSTD decompression error in {}", path.display()))?;
    out.into_inner().map_err(|e| e.into_error())?;
    Ok(copy)
}

pub fn compress_message(data: &[u8]) -> Result<Vec<u8>> {
    Ok(zstd::bulk::compress(data, ZSTD_LEVEL)?)
}

pub fn decompress_message(data: &[u8]) -> Result<Vec<u8>> {
    let mut out = vec![];
    zstd::stream::copy_decode(data, &mut out).context("ZSTD decompression error")?;
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn message_roundtrip() {
        let data: Vec<u8> = (0..1000u32).flat_map(|i| (i % 7).to_le_bytes()).collect();
        let c = compress_message(&data).unwrap();
        assert!(c.len() < data.len());
        assert_eq!(decompress_message(&c).unwrap(), data);
    }
}
