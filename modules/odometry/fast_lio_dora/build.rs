use std::{
    env, fs,
    path::{Path, PathBuf},
    process::{self, Command},
};

const ABI_PROBE: &str = r#"
#include <node_api.h>

#define CHECK_TYPE(function, type) \
    _Static_assert(_Generic(&(function), type: 1, default: 0), #function " signature changed")

_Static_assert(sizeof(DoraEventType) == sizeof(int), "DoraEventType size changed");
_Static_assert(DoraEventType_Stop == 0 && DoraEventType_Input == 1 &&
               DoraEventType_InputClosed == 2 && DoraEventType_Error == 3 &&
               DoraEventType_Unknown == 4, "DoraEventType values changed");

typedef void *(*Init)(void);
typedef void (*Free)(void *);
typedef void *(*Next)(void *);
typedef DoraEventType (*EventType)(void *);
typedef void (*ReadInput)(void *, char **, size_t *);
typedef int (*Send)(void *, const char *, size_t, const char *, size_t);

CHECK_TYPE(init_dora_context_from_env, Init);
CHECK_TYPE(free_dora_context, Free);
CHECK_TYPE(dora_next_event, Next);
CHECK_TYPE(free_dora_event, Free);
CHECK_TYPE(read_dora_event_type, EventType);
CHECK_TYPE(read_dora_input_id, ReadInput);
CHECK_TYPE(read_dora_input_data, ReadInput);
CHECK_TYPE(dora_send_output, Send);
"#;

const ABI_SYMBOLS: &[&str] = &[
    "init_dora_context_from_env",
    "free_dora_context",
    "dora_next_event",
    "free_dora_event",
    "read_dora_event_type",
    "read_dora_input_id",
    "read_dora_input_data",
    "dora_send_output",
];

fn link_arg(arg: &str) {
    println!("cargo:rustc-link-arg-bin=fast_lio_dora_node={arg}");
}

fn build_sdk_facade(
    mut compiler: Command,
    archive: &Path,
    out_dir: &Path,
    library: &Path,
    macos: bool,
) {
    let exports = out_dir.join("dora_sdk_exports");
    let filename = library.file_name().unwrap().to_string_lossy();
    if macos {
        let symbols = ABI_SYMBOLS
            .iter()
            .map(|name| format!("_{name}\n"))
            .collect::<String>();
        fs::write(&exports, symbols).expect("write Dora SDK exports");
        compiler
            .arg("-dynamiclib")
            .args(["-Xlinker", "-install_name", "-Xlinker"])
            .arg(format!("@rpath/{filename}"))
            .args(["-Xlinker", "-exported_symbols_list", "-Xlinker"])
            .arg(&exports);
    } else {
        let script = format!("{{ global: {}; local: *; }};\n", ABI_SYMBOLS.join("; "));
        fs::write(&exports, script).expect("write Dora SDK export map");
        compiler
            .arg("-shared")
            .args([
                "-Xlinker",
                "--no-undefined",
                "-Xlinker",
                "-soname",
                "-Xlinker",
            ])
            .arg(filename.as_ref())
            .args(["-Xlinker", "--version-script", "-Xlinker"])
            .arg(&exports);
    }

    // Force extraction of the C API objects from the static archive. The export
    // list keeps SDK-internal Rust symbols private to this shared library.
    for symbol in ABI_SYMBOLS {
        compiler.args(["-Xlinker", "-u", "-Xlinker"]);
        if macos {
            compiler.arg(format!("_{symbol}"));
        } else {
            compiler.arg(symbol);
        }
    }
    compiler.arg(archive);
    if macos {
        compiler.args([
            "-framework",
            "CoreServices",
            "-framework",
            "Security",
            "-lpthread",
            "-lm",
            "-lc",
            "-lresolv",
        ]);
    } else {
        compiler.args(["-lpthread", "-ldl", "-lrt", "-lm"]);
    }

    let temporary = library.with_file_name(format!(".{filename}.{}.tmp", process::id()));
    let status = compiler
        .arg("-o")
        .arg(&temporary)
        .status()
        .expect("launch C linker for private Dora SDK library");
    if !status.success() {
        let _ = fs::remove_file(&temporary);
        panic!("failed to link the private Dora SDK library");
    }
    fs::rename(&temporary, library).expect("install private Dora SDK library");
}

fn main() {
    if env::var_os("CARGO_FEATURE_DORA_NODE").is_none() {
        return;
    }

    println!("cargo:rerun-if-env-changed=DORA_ROOT");
    println!("cargo:rerun-if-env-changed=CC");
    println!("cargo:rerun-if-env-changed=FAST_LIO_RUNTIME_LIB_DIR");
    println!("cargo:rerun-if-changed=build.rs");
    let root = env::var_os("DORA_ROOT").map_or_else(
        || PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../third_party/dora"),
        PathBuf::from,
    );
    let header = root.join("include/node_api.h");
    let archive = root.join("lib/libdora_node_api_c.a");
    for file in [&header, &archive] {
        println!("cargo:rerun-if-changed={}", file.display());
        assert!(
            file.is_file(),
            "Dora C SDK file missing: {}. Set DORA_ROOT to the SDK install directory.",
            file.display()
        );
    }

    let out_dir = PathBuf::from(env::var_os("OUT_DIR").expect("Cargo sets OUT_DIR"));
    let source = out_dir.join("dora_abi_probe.c");
    fs::write(&source, ABI_PROBE).expect("write Dora ABI probe");
    let compiler = env::var_os("CC").unwrap_or_else(|| "cc".into());
    let status = Command::new(&compiler)
        .arg("-std=c11")
        .arg("-Werror")
        .arg("-I")
        .arg(root.join("include"))
        .arg("-c")
        .arg(source)
        .arg("-o")
        .arg(out_dir.join("dora_abi_probe.o"))
        .status()
        .unwrap_or_else(|e| panic!("could not launch C compiler {:?}: {e}", compiler));
    assert!(status.success(), "Dora C SDK ABI probe failed");

    // Link the official Rust-based C archive into its own shared library.
    // Directly linking it into this Rust binary would introduce a second
    // rust_eh_personality definition on Linux.
    let target = env::var("CARGO_CFG_TARGET_OS").expect("Cargo sets target OS");
    let (filename, relative_rpath, macos) = match target.as_str() {
        "linux" => ("libfast_lio_dora_api.so", "$ORIGIN", false),
        "macos" => ("libfast_lio_dora_api.dylib", "@loader_path", true),
        _ => panic!("the FAST-LIO Dora node supports native Linux and macOS builds"),
    };
    let sidecar_dir = env::var_os("FAST_LIO_RUNTIME_LIB_DIR").map(PathBuf::from);
    let library_dir = sidecar_dir.as_deref().unwrap_or(&out_dir);
    fs::create_dir_all(library_dir).expect("create private Dora SDK library directory");
    let library_dir = library_dir
        .canonicalize()
        .expect("resolve Dora SDK library directory");
    let library = library_dir.join(filename);
    if sidecar_dir.is_some() {
        // If a packaged library goes missing, Cargo must regenerate it when
        // the surrounding build reruns its packaging rule.
        println!("cargo:rerun-if-changed={}", library.display());
    }
    build_sdk_facade(Command::new(&compiler), &archive, &out_dir, &library, macos);

    let rpath = if sidecar_dir.is_some() {
        relative_rpath
    } else {
        library_dir
            .to_str()
            .expect("Dora SDK library directory must be UTF-8")
    };
    link_arg(
        library
            .to_str()
            .expect("Dora SDK library path must be UTF-8"),
    );
    for arg in ["-Xlinker", "-rpath", "-Xlinker", rpath] {
        link_arg(arg);
    }
}
