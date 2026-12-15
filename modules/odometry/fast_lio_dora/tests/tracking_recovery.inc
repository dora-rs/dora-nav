// Real-core tracking loss and recovery regressions. Included by adapter.rs so
// the wire-format and stationary-sensor helpers remain shared with that suite.

fn tracking_shifted_points(shift: f32) -> Vec<StdPointMsg> {
    points()
        .into_iter()
        .map(|mut point| {
            point.x += shift;
            point
        })
        .collect()
}

fn tracking_push_scan(engine: &mut Engine, index: u32, shift: f32) -> Result<Vec<Frame>, String> {
    let begin = 10.0 + f64::from(index) * 0.1;
    let mut frames = Vec::new();
    for tick in 0..20 {
        let stamp = begin + f64::from(tick) * 0.005;
        frames.extend(engine.input_imu(&imu(stamp, [0.0, 0.0, 9.81], [0.0; 3]))?);
    }
    frames.extend(engine.input_cloud(&xyzitrr(begin, &tracking_shifted_points(shift)))?);
    Ok(frames)
}

fn tracking_config(overrides: Value) -> Config {
    let mut settings = json!({
        "point_format":"XYZITRR", "imu_accel_unit":"mps2", "point_filter_num":1
    });
    for (key, value) in overrides.as_object().unwrap() {
        settings[key] = value.clone();
    }
    config(settings)
}

// An independent run through the actual algorithm proves that these shifted,
// nonempty point packets reach correspondence matching after initialization.
// Repeating one shifted cloud would be unsuitable for a consecutive-loss test:
// upstream map_incremental adds it, so the next equal cloud can match it.
fn tracking_real_core_outcomes(shifts: &[f32]) -> Vec<Option<usize>> {
    use fast_lio::laser_mapping::{LaserMapping, LioConfig};
    use fast_lio::types::{LidarType, StandardMsg, TimeUnit};

    let mut mapping = LaserMapping::new(&LioConfig {
        lidar_type: LidarType::Oust64,
        timestamp_unit: TimeUnit::Sec,
        point_filter_num: 1,
        extrinsic_est_en: false,
        ..LioConfig::default()
    });
    shifts
        .iter()
        .enumerate()
        .map(|(index, &shift)| {
            let begin = 10.0 + index as f64 * 0.1;
            for tick in 0..20 {
                mapping.add_imu(&ImuRaw {
                    stamp: begin + f64::from(tick) * 0.005,
                    acc: [0.0, 0.0, 9.81],
                    gyr: [0.0; 3],
                });
            }
            let points = tracking_shifted_points(shift);
            let end = begin + f64::from(points.last().unwrap().time);
            mapping
                .add_lidar_standard_with_end(
                    &StandardMsg {
                        stamp: begin,
                        points,
                    },
                    end,
                )
                .unwrap();
            let result = mapping.run_once();
            assert_eq!(mapping.pending_scans(), 0, "consume scan {index}");
            assert!(mapping.kf.get_p().iter().all(|value| value.is_finite()));
            result.map(|result| {
                let frame = mapping.last_processed_frame().unwrap();
                assert_eq!(frame.end_time, end);
                assert!(!frame.points.is_empty(), "scan {index} is not empty/init");
                assert!(result.res_mean.is_finite());
                assert!(result.pos.iter().all(|value| value.is_finite()));
                result.effct_feat_num
            })
        })
        .collect()
}

#[test]
fn tracking_fixture_reaches_real_zero_correspondences_and_recovers() {
    let outcomes =
        tracking_real_core_outcomes(&[0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 50.0, 0.0, 100.0, 150.0]);
    assert!(outcomes[5].unwrap() > 0, "estimator must be initialized");
    assert_eq!(outcomes[6], Some(0), "first shifted cloud has no matches");
    assert!(
        outcomes[7].unwrap() > 0,
        "original geometry recovers next scan"
    );
    assert_eq!(outcomes[8], Some(0));
    assert_eq!(outcomes[9], Some(0), "a new shift still has no map anchors");
}

#[test]
fn one_unmatched_scan_keeps_sequence_origin_and_external_map() {
    let dir =
        std::env::temp_dir().join(format!("fast-lio-tracking-recovery-{}", std::process::id()));
    fs::create_dir_all(&dir).unwrap();
    let mut cfg = tracking_config(json!({}));
    cfg.apply_mapping_env(dir.to_str().unwrap(), "8,9,90")
        .unwrap();
    let mut engine = Engine::new(cfg).unwrap();
    let startup = static_run(&mut engine, xyzitrr, [0.0, 0.0, 9.81], 0.0);
    let before: Value = serde_json::from_slice(&startup.last().unwrap().odom).unwrap();
    let destination = engine.save_map().unwrap().unwrap();
    let map_before = fs::read(&destination).unwrap();

    let skipped = tracking_push_scan(&mut engine, 6, 50.0)
        .expect("one zero-correspondence scan is recoverable, not fatal");
    assert!(
        skipped.is_empty(),
        "publish neither odom nor clouds for loss"
    );
    assert_eq!(engine.save_map().unwrap(), Some(destination.clone()));
    assert_eq!(
        fs::read(&destination).unwrap(),
        map_before,
        "the rejected scan must not enter the external map"
    );

    let recovered = tracking_push_scan(&mut engine, 7, 0.0).unwrap();
    assert_eq!(
        recovered.len(),
        1,
        "resume on the next valid scan, without warming up"
    );
    let after: Value = serde_json::from_slice(&recovered[0].odom).unwrap();
    assert_eq!(
        after["header"]["seq"].as_u64().unwrap(),
        before["header"]["seq"].as_u64().unwrap() + 1
    );
    close(cloud(&recovered[0].cloud_body).0, 10.763, 2e-8);
    for axis in ["x", "y", "z"] {
        close(
            after["pose"]["position"][axis].as_f64().unwrap(),
            before["pose"]["position"][axis].as_f64().unwrap(),
            1e-3,
        );
    }
    for axis in ["x", "y", "z", "w"] {
        close(
            after["pose"]["orientation"][axis].as_f64().unwrap(),
            before["pose"]["orientation"][axis].as_f64().unwrap(),
            1e-3,
        );
    }
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn consecutive_unmatched_scans_fail_at_the_configured_limit() {
    let mut engine = Engine::new(tracking_config(
        json!({"max_consecutive_unmatched_scans":2}),
    ))
    .unwrap();
    static_run(&mut engine, xyzitrr, [0.0, 0.0, 9.81], 0.0);
    assert!(tracking_push_scan(&mut engine, 6, 50.0).unwrap().is_empty());
    assert!(
        tracking_push_scan(&mut engine, 7, 100.0).is_err(),
        "the second consecutive zero-correspondence result must be fatal"
    );
}

#[test]
fn a_valid_scan_restarts_the_consecutive_unmatched_count() {
    let mut engine = Engine::new(tracking_config(
        json!({"max_consecutive_unmatched_scans":2}),
    ))
    .unwrap();
    let startup = static_run(&mut engine, xyzitrr, [0.0, 0.0, 9.81], 0.0);
    let last: Value = serde_json::from_slice(&startup.last().unwrap().odom).unwrap();
    let last_seq = last["header"]["seq"].as_u64().unwrap();
    for (index, shift, expected_seq) in [
        (6, 50.0, None),
        (7, 0.0, Some(last_seq + 1)),
        (8, 100.0, None),
        (9, 0.0, Some(last_seq + 2)),
    ] {
        let frames = tracking_push_scan(&mut engine, index, shift).unwrap();
        if let Some(expected_seq) = expected_seq {
            assert_eq!(frames.len(), 1);
            let output: Value = serde_json::from_slice(&frames[0].odom).unwrap();
            assert_eq!(output["header"]["seq"].as_u64().unwrap(), expected_seq);
        } else {
            assert!(frames.is_empty());
        }
    }
}

#[test]
fn the_default_unmatched_scan_limit_is_ten() {
    let mut engine = Engine::new(tracking_config(json!({}))).unwrap();
    static_run(&mut engine, xyzitrr, [0.0, 0.0, 9.81], 0.0);
    for missed in 1..10 {
        assert!(
            tracking_push_scan(&mut engine, 5 + missed, missed as f32 * 50.0)
                .expect("fewer than ten consecutive unmatched scans remain recoverable")
                .is_empty()
        );
    }
    assert!(
        tracking_push_scan(&mut engine, 15, 500.0).is_err(),
        "the tenth consecutive unmatched scan must be fatal by default"
    );
}
