// Actual Engine regressions for scheduling backlog before the first published
// pose. Reuses adapter.rs's wire encoders, stationary fixture and assertions.

fn warmup_engine(label: &str, overrides: Value) -> (Engine, PathBuf) {
    let directory =
        std::env::temp_dir().join(format!("fast-lio-warmup-{label}-{}", std::process::id()));
    let mut settings = json!({"point_filter_num":1});
    for (key, value) in overrides.as_object().unwrap() {
        settings[key] = value.clone();
    }
    let mut cfg = config(settings);
    cfg.apply_mapping_env(directory.to_str().unwrap(), "8,9,90")
        .unwrap();
    (Engine::new(cfg).unwrap(), directory)
}

fn warmup_first_group(engine: &mut Engine) {
    for tick in 0..=13 {
        assert!(
            engine
                .input_imu(&imu(
                    10.0 + f64::from(tick) * 0.005,
                    [0.0, 0.0, 1.0],
                    [0.0; 3]
                ))
                .unwrap()
                .is_empty()
        );
    }
    // Full begin/end coverage, but FAST-LIO's first group only records its
    // start time: IMU initialization has not run and no pose/map exists.
    assert!(
        engine
            .input_cloud(&mid360(10.0, &points()))
            .unwrap()
            .is_empty()
    );
    assert!(engine.save_map().is_err());
}

fn warmup_check_origin_and_map(engine: &Engine, frames: &[Frame], directory: &std::path::Path) {
    assert!(
        !frames.is_empty(),
        "normal input must resume publishing after warmup backlog"
    );
    let first: Value = serde_json::from_slice(&frames[0].odom).unwrap();
    assert_eq!(first["header"]["seq"], 0);
    close(first["pose"]["position"]["x"].as_f64().unwrap(), 8.0, 1e-3);
    close(first["pose"]["position"]["y"].as_f64().unwrap(), 9.0, 1e-3);
    for pair in frames.windows(2) {
        let before: Value = serde_json::from_slice(&pair[0].odom).unwrap();
        let after: Value = serde_json::from_slice(&pair[1].odom).unwrap();
        assert_eq!(
            after["header"]["seq"].as_u64().unwrap(),
            before["header"]["seq"].as_u64().unwrap() + 1
        );
        assert!(
            after["header"]["timestamp"].as_f64().unwrap()
                > before["header"]["timestamp"].as_f64().unwrap()
        );
    }
    let saved = engine.save_map().unwrap().unwrap();
    let map = fs::read_to_string(&saved).unwrap();
    let (_, rows) = map.split_once("DATA ascii\n").unwrap();
    // One stationary map in the requested 90-degree origin; no old-origin
    // points survive an estimator restart before publication.
    assert!(rows.lines().count() >= 32);
    for row in rows.lines() {
        let p: Vec<f64> = row.split_whitespace().map(|v| v.parse().unwrap()).collect();
        assert!(
            (6.0..=8.1).contains(&p[0]) && (10.9..=13.0).contains(&p[1]),
            "{row}"
        );
    }
    fs::remove_dir_all(directory).unwrap();
}

#[test]
fn warmup_lidar_backlog_after_first_group_recovers_without_mixing_map_origins() {
    // Default 16-scan limit; 64 isolates the cross-stream time-gap trigger.
    for cap in [16, 64] {
        let (mut engine, directory) =
            warmup_engine(&format!("lidar-{cap}"), json!({"max_buffered_scans":cap}));
        warmup_first_group(&mut engine);
        for frame in 1..=30 {
            let result = engine.input_cloud(&mid360(10.0 + f64::from(frame) * 0.1, &points()));
            assert!(
                result.is_ok(),
                "LiDAR catch-up frame {frame}, cap {cap}: {}",
                result.err().unwrap()
            );
            assert!(result.unwrap().is_empty());
        }
        assert!(
            !directory.exists(),
            "unpublished warmup must not write a map"
        );
        let mut frames = Vec::new();
        for tick in 14..=800 {
            frames.extend(
                engine
                    .input_imu(&imu(
                        10.0 + f64::from(tick) * 0.005,
                        [0.0, 0.0, 1.0],
                        [0.0; 3],
                    ))
                    .unwrap(),
            );
            if tick >= 620 && tick % 20 == 0 {
                frames.extend(
                    engine
                        .input_cloud(&mid360(10.0 + f64::from(tick) * 0.005, &points()))
                        .unwrap(),
                );
            }
        }
        warmup_check_origin_and_map(&engine, &frames, &directory);
    }
}

#[test]
fn warmup_imu_backlog_after_first_group_recovers_without_mixing_map_origins() {
    // Default cap exercises cross-stream time lead; 32 exercises IMU capacity.
    for cap in [4000, 32] {
        let (mut engine, directory) =
            warmup_engine(&format!("imu-{cap}"), json!({"max_buffered_imu":cap}));
        warmup_first_group(&mut engine);
        for tick in 14..=600 {
            let result = engine.input_imu(&imu(
                10.0 + f64::from(tick) * 0.005,
                [0.0, 0.0, 1.0],
                [0.0; 3],
            ));
            assert!(
                result.is_ok(),
                "IMU catch-up tick {tick}, cap {cap}: {}",
                result.err().unwrap()
            );
            assert!(result.unwrap().is_empty());
        }
        assert!(
            !directory.exists(),
            "unpublished warmup must not write a map"
        );
        // IMUs captured before this scan must survive recapture; startup's
        // small cap rolls forward and can still bracket a recent complete scan.
        let mut frames = Vec::new();
        // Deliver the LiDAR thread's backlog in order too: preserve the same-
        // stream gap check rather than jumping its timestamp straight to 12.9.
        for index in 1..=29 {
            frames.extend(
                engine
                    .input_cloud(&mid360(10.0 + f64::from(index) * 0.1, &points()))
                    .unwrap(),
            );
        }
        for index in 0..10 {
            let begin = 13.0 + f64::from(index) * 0.1;
            for tick in 1..=20 {
                frames.extend(
                    engine
                        .input_imu(&imu(
                            begin + f64::from(tick) * 0.005,
                            [0.0, 0.0, 1.0],
                            [0.0; 3],
                        ))
                        .unwrap(),
                );
            }
            frames.extend(engine.input_cloud(&mid360(begin, &points())).unwrap());
        }
        // A full history can initialize from the early backlog; a small cap
        // starts at its recent overlap. Losing retained history delays both.
        let first_end = if cap == 4000 { 10.463 } else { 13.263 };
        close(cloud(&frames[0].cloud_body).0, first_end, 2e-8);
        warmup_check_origin_and_map(&engine, &frames, &directory);
    }
}

#[test]
fn warmup_recapture_preserves_same_stream_timestamp_checks() {
    for sensor in ["imu", "lidar"] {
        for (label, invalid, expected) in [
            ("rollback", 10.1, "did not advance"),
            ("gap", 13.0, "gap exceeded"),
        ] {
            let (mut engine, directory) = warmup_engine(
                &format!("{sensor}-{label}"),
                json!({"max_buffered_imu":16,"max_buffered_scans":1}),
            );
            warmup_first_group(&mut engine);
            let error = if sensor == "imu" {
                for tick in 14..=40 {
                    engine
                        .input_imu(&imu(
                            10.0 + f64::from(tick) * 0.005,
                            [0.0, 0.0, 1.0],
                            [0.0; 3],
                        ))
                        .unwrap();
                }
                engine
                    .input_imu(&imu(invalid, [0.0, 0.0, 1.0], [0.0; 3]))
                    .unwrap_err()
            } else {
                for begin in [10.1, 10.2, 10.3] {
                    engine.input_cloud(&mid360(begin, &points())).unwrap();
                }
                engine.input_cloud(&mid360(invalid, &points())).unwrap_err()
            };
            assert!(error.contains(expected), "{error}");
            assert!(
                engine
                    .input_cloud(&mid360(13.1, &points()))
                    .unwrap_err()
                    .contains("stopped after failure")
            );
            assert!(!directory.exists());
        }
    }
}

#[test]
fn warmup_recapture_does_not_weaken_published_mapping_limits() {
    for (label, kind) in [
        ("steady-cloud", 0),
        ("steady-imu-cap", 1),
        ("steady-imu-gap", 2),
    ] {
        let (mut engine, directory) = warmup_engine(
            label,
            json!({"max_buffered_scans":2,"max_buffered_imu":if kind == 2 {4000} else {32}}),
        );
        assert!(!static_run(&mut engine, mid360, [0.0, 0.0, 1.0], 0.0).is_empty());
        let error = match kind {
            0 => {
                engine.input_cloud(&mid360(10.6, &points())).unwrap();
                engine.input_cloud(&mid360(10.7, &points())).unwrap();
                engine.input_cloud(&mid360(10.8, &points())).unwrap_err()
            }
            1 => {
                let mut error = None;
                for tick in 0..40 {
                    if let Err(e) = engine.input_imu(&imu(
                        10.6 + f64::from(tick) * 0.005,
                        [0.0, 0.0, 1.0],
                        [0.0; 3],
                    )) {
                        error = Some(e);
                        break;
                    }
                }
                error.expect("published IMU capacity must remain strict")
            }
            _ => {
                let mut error = None;
                for tick in 0..500 {
                    if let Err(e) = engine.input_imu(&imu(
                        10.6 + f64::from(tick) * 0.005,
                        [0.0, 0.0, 1.0],
                        [0.0; 3],
                    )) {
                        error = Some(e);
                        break;
                    }
                }
                error.expect("published input lead must remain strict")
            }
        };
        let expected = if kind == 2 {
            "LiDAR stream stopped"
        } else {
            "buffer limit exceeded"
        };
        assert!(error.contains(expected), "{error}");
        assert!(
            engine
                .input_cloud(&mid360(13.1, &points()))
                .unwrap_err()
                .contains("stopped after failure")
        );
        drop(engine); // Wait for the asynchronous checkpoint before deleting its target.
        fs::remove_dir_all(directory).unwrap();
    }
}

#[test]
fn warmup_detects_silent_imu_before_and_after_first_sync() {
    for synced in [false, true] {
        let (mut engine, _) = warmup_engine("stalled-imu", json!({}));
        if synced {
            warmup_first_group(&mut engine);
        } else {
            engine.input_imu(&imu(10.0, [0., 0., 1.], [0.; 3])).unwrap();
        }
        for i in 1..=50 {
            let scan = mid360(10.0 + f64::from(i) * 0.1, &points());
            assert!(engine.input_cloud(&scan).unwrap().is_empty());
        }
        let error = engine.input_cloud(&mid360(15.1, &points())).unwrap_err();
        assert!(error.contains("IMU stream stopped"), "{error}");
    }
}

#[test]
fn warmup_detects_silent_lidar_before_and_after_first_sync() {
    let sample = |t| imu(t, [0., 0., 1.], [0.; 3]);
    for synced in [false, true] {
        let (mut engine, _) = warmup_engine("stalled-lidar", json!({}));
        if synced {
            warmup_first_group(&mut engine);
        } else {
            engine.input_cloud(&mid360(10.0, &points())).unwrap();
        }
        // The first scan ends at 10.063. A later IMU cannot cover its prefix.
        for i in 1..=50 {
            assert!(
                engine
                    .input_imu(&sample(10.0 + f64::from(i) * 0.1))
                    .unwrap()
                    .is_empty()
            );
        }
        let error = engine.input_imu(&sample(15.1)).unwrap_err();
        assert!(error.contains("LiDAR stream stopped"), "{error}");
    }
}

#[test]
fn warmup_gap_uses_corrected_imu_time_and_accepts_late_sensor_start() {
    assert!(Config::from_json(br#"{"max_warmup_gap_s":0}"#).is_err());
    let cfg = config(json!({"max_warmup_gap_s":0.5,"imu_time_offset_s":1.0}));
    let mut engine = Engine::new(cfg).unwrap();
    for i in 0..80 {
        let scan = mid360(2.0 + f64::from(i) * 0.1, &points());
        assert!(engine.input_cloud(&scan).unwrap().is_empty());
    }
    engine.input_imu(&imu(9.0, [0., 0., 1.], [0.; 3])).unwrap();
    assert!(
        engine
            .input_cloud(&mid360(10.5, &points()))
            .unwrap()
            .is_empty()
    );
    let error = engine.input_cloud(&mid360(10.6, &points())).unwrap_err();
    assert!(error.contains("IMU stream stopped"), "{error}");
}
