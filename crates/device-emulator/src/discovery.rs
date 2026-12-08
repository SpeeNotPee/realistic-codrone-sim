//! the discovery file: the same json as the ready line, written where the
//! python hook looks for a running simulator, and removed on exit (only if
//! it's still ours, so a second instance's file survives).

use std::io;
use std::path::{Path, PathBuf};

/// a written discovery file, removed on drop
#[derive(Debug)]
pub struct DiscoveryFile {
    path: PathBuf,
    pid: u32,
}

impl DiscoveryFile {
    /// write `json` to `path`, making the folders
    pub fn write(path: &Path, json: &str, pid: u32) -> io::Result<DiscoveryFile> {
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?;
        }
        // write then rename so a reader never sees half a file
        let tmp = path.with_extension(format!("json.{pid}.tmp"));
        std::fs::write(&tmp, format!("{json}\n"))?;
        std::fs::rename(&tmp, path)?;
        Ok(DiscoveryFile {
            path: path.to_path_buf(),
            pid,
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// remove the file if it still names our pid
    pub fn remove(&self) {
        let ours = std::fs::read_to_string(&self.path)
            .ok()
            .and_then(|text| serde_json::from_str::<serde_json::Value>(&text).ok())
            .and_then(|v| v.get("pid").and_then(serde_json::Value::as_u64))
            == Some(u64::from(self.pid));
        if ours {
            let _ = std::fs::remove_file(&self.path);
        }
    }
}

impl Drop for DiscoveryFile {
    fn drop(&mut self) {
        self.remove();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn temp_dir(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!("codrone-sim-test-{}-{name}", std::process::id()))
    }

    fn temp(name: &str) -> PathBuf {
        temp_dir(name).join("nested").join("running.json")
    }

    #[test]
    fn writes_the_json_and_removes_it_on_drop() {
        let path = temp("drop");
        let f = DiscoveryFile::write(&path, r#"{"event":"ready","pid":42}"#, 42).unwrap();
        let text = std::fs::read_to_string(f.path()).unwrap();
        assert_eq!(text, "{\"event\":\"ready\",\"pid\":42}\n");
        drop(f);
        assert!(!path.exists());
        let _ = std::fs::remove_dir_all(temp_dir("drop"));
    }

    #[test]
    fn leaves_another_instances_file_alone() {
        let path = temp("other");
        let f = DiscoveryFile::write(&path, r#"{"pid":1}"#, 1).unwrap();
        std::fs::write(&path, r#"{"pid":2}"#).unwrap();
        drop(f);
        assert!(path.exists());
        let _ = std::fs::remove_dir_all(temp_dir("other"));
    }
}
