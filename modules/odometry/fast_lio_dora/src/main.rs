mod runtime;

use fast_lio_dora::{Config, Engine};
use std::{env, fs, path::PathBuf, process::ExitCode};

fn read_config() -> Result<Config, String> {
    let mut args = env::args_os().skip(1);
    let path = args
        .next()
        .map(PathBuf::from)
        .ok_or("usage: fast_lio_dora_node <config.json>")?;
    if args.next().is_some() {
        return Err("usage: fast_lio_dora_node <config.json>".into());
    }

    for name in ["NAV_SOURCE_CONFIG", "NAV_EXECUTION_CONFIG"] {
        if env::var_os(name).is_some() {
            return Err(format!("{name} is unsupported by this node"));
        }
    }

    let bytes = fs::read(&path).map_err(|e| format!("read config {}: {e}", path.display()))?;
    let mut config =
        Config::from_json(&bytes).map_err(|e| format!("parse config {}: {e}", path.display()))?;
    let map_out = env::var_os("NAV_MAP_OUT");
    let map_origin = env::var_os("NAV_MAP_ORIGIN");
    match (map_out, map_origin) {
        (Some(out), origin) => {
            let out = out.to_str().ok_or("NAV_MAP_OUT must be UTF-8")?;
            if out.trim().is_empty() {
                return Err("NAV_MAP_OUT must name a map directory".into());
            }
            let origin = origin.as_deref().unwrap_or(std::ffi::OsStr::new("0,0,0"));
            let origin = origin.to_str().ok_or("NAV_MAP_ORIGIN must be UTF-8")?;
            config
                .apply_mapping_env(out, origin)
                .map_err(|e| format!("NAV_MAP_OUT / NAV_MAP_ORIGIN: {e}"))?;
        }
        (None, Some(_)) => return Err("NAV_MAP_ORIGIN requires NAV_MAP_OUT".into()),
        (None, None) => {}
    }
    Ok(config)
}

fn main() -> ExitCode {
    let result = read_config().and_then(Engine::new).and_then(runtime::run);
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("fast_lio_dora_node: {error}");
            ExitCode::FAILURE
        }
    }
}
