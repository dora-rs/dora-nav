use fast_lio_dora::{Config, Engine, Frame};
use serde_json::json;
use std::{
    env, fs,
    io::{BufWriter, Write},
    path::PathBuf,
    time::{Duration, Instant},
};
unsafe extern "C" {
    fn stress_rss_bytes() -> u64;
    fn stress_peak_rss_bytes() -> u64;
}
// Both C helpers inspect this process only and return plain byte counts (0 on failure).
fn rss() -> u64 {
    unsafe { stress_rss_bytes() }
}
fn peak() -> u64 {
    unsafe { stress_peak_rss_bytes() }
}
fn quantile(xs: &[f64], q: f64) -> f64 {
    xs[((xs.len() - 1) as f64 * q).ceil() as usize]
}
fn points(n: usize) -> Vec<[f32; 4]> {
    let side = ((n as f64 / 3.0).sqrt().ceil() as usize).max(2);
    (0..n)
        .map(|i| {
            let a = (i / 3 % side) as f32 * 0.2 - 4.73;
            let b = (i / 3 / side) as f32 * 0.2 - 3.17;
            match i % 3 {
                0 => [a, b, -1.13, 42.0],
                1 => [8.17, a, b, 73.0],
                _ => [a, 7.43, b, 106.0],
            }
        })
        .collect()
}
fn packet(fmt: &str, points: &[[f32; 4]]) -> Vec<u8> {
    let mut b = if fmt == "MID360" {
        vec![0; 20]
    } else {
        b"FLIO\x01\x00\x01\x03\x28\x00\x18\x00\x07\x00\x00\x00".to_vec()
    };
    if fmt == "MID360" {
        b[16] = 1;
    } else {
        b.extend(0f64.to_le_bytes());
        b.extend((points.len() as u32).to_le_bytes());
        b.extend((points.len() as u32 * 24).to_le_bytes());
        b.extend([3, 0, 0, 0, 0, 0, 0, 0]);
    }
    for (i, p) in points.iter().enumerate() {
        for f in p {
            b.extend(f.to_le_bytes());
        }
        let offset = i as f64 / (points.len() - 1) as f64 * 0.08;
        if fmt == "MID360" {
            b.extend(((offset * 1e9).round() as u32).to_le_bytes());
            b.extend([0x10, (i % 4) as u8, 0, 0]);
        } else {
            b.extend((offset as f32).to_le_bytes());
            b.extend(((i % 16) as u16).to_le_bytes());
            b.extend([0, 0]);
        }
    }
    b
}
fn outputs(
    frames: Vec<Frame>,
    last: &mut Option<f64>,
    count: &mut u64,
    bytes: &mut u64,
) -> Result<(), String> {
    for frame in frames {
        let j: serde_json::Value =
            serde_json::from_slice(&frame.odom).map_err(|e| e.to_string())?;
        let t = j["header"]["timestamp"].as_f64().ok_or("missing stamp")?;
        if last.is_some_and(|p| t <= p) {
            return Err("output time did not advance".into());
        }
        *last = Some(t);
        *count += 1;
        *bytes += (frame.odom.len() + frame.cloud_body.len() + frame.cloud_world.len()) as u64;
    }
    Ok(())
}
fn run() -> Result<(), String> {
    let a: Vec<_> = env::args().collect();
    if a.len() != 8 {
        return Err(
            "usage: fast-lio-long-run FORMAT FRAMES POINTS MODE OUT_DIR PACE CHECKPOINT_FRAMES"
                .into(),
        );
    }
    let fmt = &a[1];
    if !["MID360", "XYZITRR"].contains(&fmt.as_str()) {
        return Err("invalid format".into());
    }
    let frames = a[2].parse::<usize>().map_err(|_| "invalid frames")?;
    let n = a[3].parse::<usize>().map_err(|_| "invalid points")?;
    if frames < 10 || !(64..=250000).contains(&n) {
        return Err("frames>=10; points64..250000".into());
    }
    let mapping = match a[4].as_str() {
        "nav" => false,
        "mapping" => true,
        _ => return Err("invalid mode".into()),
    };
    let dir = PathBuf::from(&a[5]);
    if !dir.is_absolute() {
        return Err("OUT_DIR must be absolute".into());
    }
    if dir.exists()
        && fs::read_dir(&dir)
            .map_err(|e| e.to_string())?
            .next()
            .is_some()
    {
        return Err("OUT_DIR must be empty; refusing to overwrite prior results or maps".into());
    }
    fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let pace = match a[6].as_str() {
        "paced" => true,
        "fast" => false,
        _ => return Err("invalid pace".into()),
    };
    let checkpoint = a[7].parse::<u64>().map_err(|_| "invalid checkpoint")?;
    let mut cfg = Config::from_json(
        serde_json::to_string(&json!({"point_format":fmt,"map_checkpoint_frames":checkpoint}))
            .unwrap()
            .as_bytes(),
    )?;
    if mapping {
        cfg.apply_mapping_env(dir.join("map").to_str().unwrap(), "0,0,0")?;
    }
    let mut engine = Engine::new(cfg)?;
    let mut cloud = packet(fmt, &points(n));
    let mut csv =
        BufWriter::new(fs::File::create(dir.join("samples.csv")).map_err(|e| e.to_string())?);
    writeln!(
        csv,
        "frame,sensor_seconds,wall_seconds,service_ms,rss_bytes,peak_rss_bytes,modeled_queue_delay_ms,outputs"
    )
    .map_err(|e| e.to_string())?;
    let start = Instant::now();
    let mut last = None;
    let mut count = 0;
    let mut outbytes = 0;
    let mut service = Vec::with_capacity(frames);
    let mut queue = 0f64;
    let mut maxqueue = 0f64;
    let mut memory = Vec::new();
    let mut lateness = 0f64;
    for scan in 0..frames {
        let scheduled = start + Duration::from_secs_f64(scan as f64 * 0.1);
        if pace {
            if let Some(wait) = scheduled.checked_duration_since(Instant::now()) {
                std::thread::sleep(wait);
            }
        }
        let stamp = 1_797_000_000.0 + scan as f64 * 0.1;
        let off = if fmt == "MID360" { 8 } else { 16 };
        cloud[off..off + 8].copy_from_slice(&stamp.to_le_bytes());
        // Input generation is outside the service timer; decoding/estimation/output
        // encoding and scheduling asynchronous checkpoints are inside it. Frames are discarded,
        // never accumulated by the benchmark.
        let imus: Vec<_> = (0..20)
            .map(|tick| {
                serde_json::to_vec(&json!({
                    "header": {"timestamp": stamp + tick as f64 * 0.005, "frame_id": "imu"},
                    "linear_acceleration": {"x": 0.0, "y": 0.0, "z": 1.0},
                    "angular_velocity": {"x": 0.0, "y": 0.0, "z": 0.0}
                }))
                .unwrap()
            })
            .collect();
        let begin = Instant::now();
        for imu in imus {
            outputs(
                engine.input_imu(&imu)?,
                &mut last,
                &mut count,
                &mut outbytes,
            )?;
        }
        outputs(
            engine.input_cloud(&cloud)?,
            &mut last,
            &mut count,
            &mut outbytes,
        )?;
        let ms = begin.elapsed().as_secs_f64() * 1000.0;
        service.push(ms);
        queue = (queue + ms - 100.0).max(0.0);
        maxqueue = maxqueue.max(queue);
        if pace {
            lateness = lateness.max(
                Instant::now()
                    .saturating_duration_since(scheduled + Duration::from_millis(100))
                    .as_secs_f64()
                    * 1000.0,
            );
        }
        if scan % 100 == 0 || scan + 1 == frames {
            let resident = rss();
            if resident == 0 {
                return Err("cannot read own resident memory".into());
            }
            memory.push((scan, resident));
            writeln!(
                csv,
                "{scan},{:.3},{:.6},{ms:.6},{resident},{},{queue:.6},{count}",
                scan as f64 * 0.1,
                start.elapsed().as_secs_f64(),
                peak()
            )
            .map_err(|e| e.to_string())?;
            csv.flush().map_err(|e| e.to_string())?;
        }
    }
    let wall = start.elapsed().as_secs_f64();
    let stop = Instant::now();
    if mapping {
        engine.save_map()?;
    }
    let save_ms = stop.elapsed().as_secs_f64() * 1000.0;
    if count < (frames / 2) as u64 {
        return Err(format!("too few outputs: {count}/{frames}"));
    }
    let misses = service.iter().filter(|&&x| x > 100.0).count();
    let total: f64 = service.iter().sum();
    // The slowest frame may fall between the 100-frame RSS samples.
    let slowest_frame = service
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .map(|(index, _)| index);
    service.sort_by(f64::total_cmp);
    let summary = json!({
        "format": fmt,
        "mode": a[4],
        "pacing": a[6],
        "input_frames": frames,
        "raw_points_per_frame": n,
        "sensor_seconds": frames as f64 * 0.1,
        "wall_seconds": wall,
        "outputs": count,
        "output_bytes_discarded": outbytes,
        "service_ms": {
            "mean": total / frames as f64,
            "p50": quantile(&service, 0.5),
            "p95": quantile(&service, 0.95),
            "p99": quantile(&service, 0.99),
            "max": service.last(),
        },
        "slowest_frame": slowest_frame,
        "period_ms": 100,
        "deadline_misses": misses,
        "modeled_max_queue_delay_ms": maxqueue,
        "paced_max_lateness_ms": lateness,
        "final_save_ms": save_ms,
        "rss_bytes": {
            "first": memory.first().map(|(_, bytes)| bytes),
            "last": memory.last().map(|(_, bytes)| bytes),
            "peak": peak(),
            "samples": memory,
        },
        "checkpoint_frames": checkpoint,
        "scope": "synthetic stationary three-plane scene; Engine/wire/output/map path; SDK/coordinator/drivers excluded; arrivals modelled at 10 Hz"
    });
    fs::write(
        dir.join("summary.json"),
        serde_json::to_vec_pretty(&summary).unwrap(),
    )
    .map_err(|e| e.to_string())?;
    println!("{}", serde_json::to_string(&summary["service_ms"]).unwrap());
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("stress failed: {e}");
        std::process::exit(1);
    }
}
