use std::{env, path::PathBuf, process::Command};
fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    assert!(
        Command::new("cc")
            .args(["-O2", "-c", "memory.c", "-o"])
            .arg(out.join("memory.o"))
            .status()
            .unwrap()
            .success()
    );
    assert!(
        Command::new("ar")
            .arg("rcs")
            .arg(out.join("libstress_memory.a"))
            .arg(out.join("memory.o"))
            .status()
            .unwrap()
            .success()
    );
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=stress_memory");
    println!("cargo:rerun-if-changed=memory.c");
}
