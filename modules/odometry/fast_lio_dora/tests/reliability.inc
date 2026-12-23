#[test]
fn reliability_parameters_are_positive_and_backwards_compatible() {
    assert!(Config::from_json(b"{}").is_ok());
    assert!(Config::from_json(br#"{"max_map_voxels":64,"map_checkpoint_frames":1,"max_consecutive_unmatched_scans":2}"#).is_ok());
    for key in [
        "max_map_voxels",
        "map_checkpoint_frames",
        "max_consecutive_unmatched_scans",
    ] {
        assert!(
            Config::from_json(serde_json::to_string(&json!({key:0})).unwrap().as_bytes()).is_err()
        );
    }
}

#[test]
fn capacity_keeps_publishing_but_never_replaces_a_complete_map() {
    let dir = std::env::temp_dir().join(format!("fast-lio-checkpoint-{}", std::process::id()));
    let mut cfg = config(
        json!({"point_format":"XYZITRR", "imu_accel_unit":"mps2", "point_filter_num":1,
        "max_map_voxels":64, "map_checkpoint_frames":1,"map_voxel_size":0.21}),
    );
    // Keep stationary points away from voxel faces; tiny valid estimator
    // motion must not make this exact-cap fixture occupy adjacent cells.
    cfg.apply_mapping_env(dir.to_str().unwrap(), "8,9,90")
        .unwrap();
    let mut engine = Engine::new(cfg).unwrap();
    assert!(!static_run(&mut engine, xyzitrr, [0.0, 0.0, 9.81], 0.0).is_empty());
    let partial = dir.join("map.partial.pcd");
    fs::create_dir_all(&dir).unwrap();
    fs::write(dir.join("map.pcd"), b"completed earlier").unwrap();
    for tick in 0..20 {
        engine
            .input_imu(&imu(10.6 + tick as f64 * 0.005, [0.0, 0.0, 9.81], [0.0; 3]))
            .unwrap();
    }
    let shifted: Vec<_> = points()
        .into_iter()
        .map(|mut p| {
            p.x += 0.11;
            p.y += 0.11;
            p
        })
        .collect();
    let frames = engine.input_cloud(&xyzitrr(10.6, &shifted)).unwrap();
    assert_eq!(frames.len(), 1);
    assert_eq!(engine.save_map().unwrap(), Some(partial.clone()));
    assert_eq!(partial_pcd(&partial).1.len(), 64);
    assert_eq!(fs::read(dir.join("map.pcd")).unwrap(), b"completed earlier");
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn configured_high_ring_counts_work_in_both_wire_formats() {
    for n in [32, 64, 128] {
        for (format, encode) in [
            ("MID360", mid360 as Encoder),
            ("XYZITRR", xyzitrr as Encoder),
        ] {
            let mut engine = Engine::new(config(
                json!({"point_format":format,"n_scans":n,"point_filter_num":1}),
            ))
            .unwrap();
            let mut fixture = points();
            for p in &mut fixture {
                p.ring = (n - 1) as u16;
            }
            let mut frames = Vec::new();
            for i in 0..6 {
                let begin = 10.0 + i as f64 * 0.1;
                for tick in 0..20 {
                    frames.extend(
                        engine
                            .input_imu(&imu(begin + tick as f64 * 0.005, [0.0, 0.0, 1.0], [0.0; 3]))
                            .unwrap(),
                    );
                }
                frames.extend(engine.input_cloud(&encode(begin, &fixture)).unwrap());
            }
            assert!(
                !frames.is_empty(),
                "{format} {n} rings must work when configured"
            );
            let mut limited_engine =
                Engine::new(config(json!({"point_format":format,"n_scans":16}))).unwrap();
            let error = limited_engine
                .input_cloud(&encode(10.0, &fixture))
                .err()
                .unwrap();
            assert!(
                error.contains("n_scans") && error.contains(&(n - 1).to_string()),
                "{error}"
            );
        }
    }
}

#[test]
fn asymmetric_sensor_startup_recovers_but_steady_queues_remain_strict() {
    for lidar_first in [true, false] {
        let cfg =
            config(json!({"point_filter_num":1,"max_buffered_scans":2,"max_buffered_imu":32}));
        let mut engine = Engine::new(cfg).unwrap();
        if lidar_first {
            for i in 0..24 {
                assert!(
                    engine
                        .input_cloud(&mid360(7.6 + i as f64 * 0.1, &points()))
                        .unwrap()
                        .is_empty()
                );
            }
        } else {
            for i in 0..200 {
                assert!(
                    engine
                        .input_imu(&imu(9.0 + i as f64 * 0.005, [0.0, 0.0, 1.0], [0.0; 3]))
                        .unwrap()
                        .is_empty()
                );
            }
        }
        assert!(!static_run(&mut engine, mid360, [0.0, 0.0, 1.0], 0.0).is_empty());
        engine.input_cloud(&mid360(10.6, &points())).unwrap();
        engine.input_cloud(&mid360(10.7, &points())).unwrap();
        let error = engine.input_cloud(&mid360(10.8, &points())).err().unwrap();
        assert!(error.contains("scan buffer limit exceeded"), "{error}");
    }
}

#[test]
fn failed_checkpoint_does_not_latch_and_periodic_writes_resume() {
    let root = std::env::temp_dir().join(format!("checkpoint-retry-{}", std::process::id()));
    let partial = root.join("map.partial.pcd");
    fs::create_dir_all(&partial).unwrap();
    let mut cfg = tracking_config(json!({"map_checkpoint_frames":1}));
    cfg.apply_mapping_env(root.to_str().unwrap(), "0,0,0").unwrap();
    let mut engine = Engine::new(cfg).unwrap();
    assert!(!static_run(&mut engine, xyzitrr, [0., 0., 9.81], 0.).is_empty());
    // Final saves wait for any in-flight checkpoint. A write error must
    // not disable a normal completion or poison future periodic writes.
    let finished = engine.save_map().unwrap().unwrap();
    assert!(finished.is_file());
    fs::remove_dir(&partial).unwrap();
    assert_eq!(tracking_push_scan(&mut engine, 6, 0.).unwrap().len(), 1);
    drop(engine);
    assert!(!partial_pcd(&partial).1.is_empty());
    fs::remove_dir_all(root).unwrap();
}
