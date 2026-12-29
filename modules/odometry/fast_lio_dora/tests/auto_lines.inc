#[test]
fn auto_lines_grow_during_tracking_and_keep_outputs_continuous() {
    for (format, encode) in [
        ("MID360", mid360 as Encoder),
        ("XYZITRR", xyzitrr as Encoder),
    ] {
        for auto_config in [
            json!({"point_format":format}),
            json!({"point_format":format,"n_scans":null}),
        ] {
            let mut automatic = Engine::new(config(auto_config)).unwrap();
            let mut automatic_frames = Vec::new();
            for index in 0..14 {
                let begin = 10.0 + index as f64 * 0.1;
                for tick in 0..20 {
                    let sample = imu(begin + tick as f64 * 0.005, [0.0, 0.0, 1.0], [0.0; 3]);
                    automatic_frames.extend(automatic.input_imu(&sample).unwrap());
                }
                // New IDs appear after tracking begins. Sparse IDs express
                // capacity, rather than claiming to count physical beams.
                let max_ring = match index {
                    0..=4 => 15,
                    5 => 31,
                    6 => 3,
                    7 => 63,
                    8 => 127,
                    9 => 3,
                    _ => 255,
                };
                let mut scan = points();
                for point in &mut scan {
                    point.ring = max_ring;
                }
                let packet = encode(begin, &scan);
                automatic_frames.extend(automatic.input_cloud(&packet).unwrap());
            }
            assert!(
                automatic_frames.len() >= 10,
                "{format}: lost tracking during line growth"
            );
            for (index, frame) in automatic_frames.iter().enumerate() {
                let odom: Value = serde_json::from_slice(&frame.odom).unwrap();
                assert_eq!(odom["header"]["seq"], index as u64);
                // This single-plane fixture cannot constrain every pose
                // direction. It exercises continuous tracking, not millimetre
                // accuracy. Exact state preservation is checked separately at
                // the resize boundary without running an estimator update.
                let position = nalgebra::Vector3::from_fn(|i, _| {
                    odom["pose"]["position"][["x", "y", "z"][i]]
                        .as_f64()
                        .unwrap()
                });
                assert!(position.iter().all(|v| v.is_finite()));
                assert!(
                    position.norm() < 1.0,
                    "{format}: unreasonable short-run position {position:?}"
                );
                let q = &odom["pose"]["orientation"];
                let quaternion = nalgebra::Quaternion::new(
                    q["w"].as_f64().unwrap(),
                    q["x"].as_f64().unwrap(),
                    q["y"].as_f64().unwrap(),
                    q["z"].as_f64().unwrap(),
                );
                assert!(quaternion.coords.iter().all(|v| v.is_finite()));
                close(quaternion.norm(), 1.0, 1e-12);
                let rotation = nalgebra::UnitQuaternion::from_quaternion(quaternion);
                let (body_stamp, body) = cloud(&frame.cloud_body);
                let (world_stamp, world) = cloud(&frame.cloud_world);
                close(
                    body_stamp,
                    odom["header"]["timestamp"].as_f64().unwrap(),
                    1e-12,
                );
                assert_eq!(world_stamp, body_stamp);
                assert_eq!(body.len(), if format == "MID360" { 31 } else { 32 });
                assert_eq!(world.len(), body.len());
                for (base, mapped) in body.iter().zip(&world) {
                    assert_eq!(base[3], 123.0);
                    assert_eq!(mapped[3], 123.0);
                    let transformed =
                        rotation * nalgebra::Vector3::new(base[0], base[1], base[2]) + position;
                    for axis in 0..3 {
                        close(transformed[axis], mapped[axis], 2e-6);
                    }
                }
            }
        }
    }
}

#[test]
fn auto_lines_reject_ids_outside_the_supported_wire_capacity() {
    let mut engine = Engine::new(config(json!({"point_format":"XYZITRR"}))).unwrap();
    for id in [256, u16::MAX] {
        let mut scan = points();
        scan[63].ring = id;
        let error = engine.input_cloud(&xyzitrr(10.0, &scan)).unwrap_err();
        assert!(error.contains("ring"), "{error}");
    }
    assert!(engine.input_cloud(&xyzitrr(10.0, &points())).is_ok());
}
