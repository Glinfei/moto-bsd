use std::env;
use std::fs::File;
use std::io::Write;
use std::path::PathBuf;

/// Best-effort git describe (e.g. `v1.1.5`, `v1.1.5-dirty`, or a short hash).
/// Returns `None` when git is unavailable (source tarball / CI without git),
/// in which case the firmware falls back to a plain version string.
fn git_describe() -> Option<String> {
    let out = std::process::Command::new("git")
        .args(["describe", "--tags", "--always", "--dirty"])
        .output()
        .ok()?;
    if !out.status.success() {
        return None;
    }
    let s = String::from_utf8(out.stdout).ok()?;
    let s = s.trim();
    if s.is_empty() {
        None
    } else {
        Some(s.to_string())
    }
}

fn main() {
    let out = &PathBuf::from(env::var_os("OUT_DIR").unwrap());
    File::create(out.join("memory.x"))
        .unwrap()
        .write_all(include_bytes!("memory-nrf52840.x"))
        .unwrap();
    println!("cargo:rustc-link-search={}", out.display());

    println!("cargo:rerun-if-changed=memory-nrf52840.x");

    // Inject git build metadata (version suffix + boot log traceability).
    if let Some(desc) = git_describe() {
        println!("cargo:rustc-env=MOTO_BSD_GIT_DESCRIBE={}", desc);
    }
    // Re-run the build script when the git state changes (new commit, dirty
    // tree, new tag). Paths are only declared when they exist.
    for p in [".git/HEAD", ".git/index", ".git/refs/tags", "build.rs"] {
        if std::path::Path::new(p).exists() {
            println!("cargo:rerun-if-changed={}", p);
        }
    }

    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
}
