#[test]
fn auto_line_capacity_tracks_only_accepted_scans_and_never_shrinks() {
    use fast_lio::types::{StandardMsg, StdPointMsg};
    let mut engine =
        Engine::new(Config::from_json(br#"{"point_format":"XYZITRR"}"#).unwrap()).unwrap();
    for (index, ring, expected) in [(0, 31, 32), (1, 3, 32), (2, 255, 256)] {
        let begin = 10.0 + index as f64 * 0.1;
        let scan = wire::DecodedCloud {
            cloud: CloudInput::Xyzitrr(StandardMsg {
                stamp: begin,
                points: vec![StdPointMsg {
                    x: 2.0,
                    y: 0.0,
                    z: 0.0,
                    intensity: 1.0,
                    time: 0.05,
                    ring,
                }],
            }),
            raw_begin: begin,
            end: begin + 0.05,
        };
        engine.enqueue_cloud(scan).unwrap();
        assert_eq!(engine.core.preprocess.n_scans, expected);
        assert_eq!(engine.core.pending_scans(), index + 1);
    }
    let mut full = Engine::new(
        Config::from_json(br#"{"point_format":"XYZITRR","max_buffered_scans":1}"#).unwrap(),
    )
    .unwrap();
    for (index, ring) in [(0, 31), (1, 255)] {
        let begin = 10.0 + index as f64 * 0.1;
        let scan = wire::DecodedCloud {
            cloud: CloudInput::Xyzitrr(StandardMsg {
                stamp: begin,
                points: vec![StdPointMsg {
                    x: 2.0,
                    y: 0.0,
                    z: 0.0,
                    intensity: 1.0,
                    time: 0.05,
                    ring,
                }],
            }),
            raw_begin: begin,
            end: begin + 0.05,
        };
        if index == 0 {
            full.enqueue_cloud(scan).unwrap();
        } else {
            assert!(
                full.enqueue_cloud(scan)
                    .unwrap_err()
                    .contains("buffer limit")
            );
        }
    }
    assert_eq!(full.core.preprocess.n_scans, 32);
    assert_eq!(full.core.pending_scans(), 1);

    // A high ID in an otherwise malformed packet must not resize core scratch
    // buffers. Validation covers the whole packet before queue admission.
    let mut packet = b"FLIO\x01\x00\x01\x03\x28\x00\x18\x00\x07\x00\x00\x00".to_vec();
    packet.extend(10.3f64.to_le_bytes());
    packet.extend(1u32.to_le_bytes());
    packet.extend(24u32.to_le_bytes());
    packet.extend([3, 0, 0, 0, 0, 0, 0, 0]);
    for value in [2.0f32, 0.0, 0.0, 1.0, 0.05] {
        packet.extend(value.to_le_bytes());
    }
    packet.extend(255u16.to_le_bytes());
    packet.extend([1, 0]); // Invalid padding after a legal high ring ID.
    let mut pristine =
        Engine::new(Config::from_json(br#"{"point_format":"XYZITRR"}"#).unwrap()).unwrap();
    let capacity = pristine.core.preprocess.n_scans;
    assert!(
        pristine
            .accept_cloud(&packet)
            .unwrap_err()
            .contains("padding")
    );
    assert_eq!(pristine.core.preprocess.n_scans, capacity);
    assert_eq!(pristine.core.pending_scans(), 0);
    assert!(pristine.last_seen_scan.is_none());
}

#[test]
fn auto_line_growth_preserves_running_estimator_reference_and_maps_exactly() {
    use fast_lio::types::{AviaMsg, AviaPointMsg, PointType, StandardMsg, StdPointMsg};
    for format in ["MID360", "XYZITRR"] {
        let mut engine = Engine::new(
            Config::from_json(format!(r#"{{"point_format":"{format}"}}"#).as_bytes()).unwrap(),
        )
        .unwrap();
        let mut state = StateIkfom {
            pos: Vector3::new(11.0, -7.0, 0.3),
            rot: UnitQuaternion::from_euler_angles(0.1, -0.2, 0.7),
            offset_r_l_i: UnitQuaternion::from_euler_angles(0.2, 0.3, -0.1),
            offset_t_l_i: Vector3::new(0.1, -0.04, 0.08),
            vel: Vector3::new(0.4, -0.3, 0.2),
            bg: Vector3::new(0.01, -0.02, 0.03),
            ba: Vector3::new(-0.03, 0.02, 0.01),
            ..StateIkfom::default()
        };
        state.grav.vec = state.rot * state.grav.vec;
        engine.core.kf.change_x(state.clone());
        let mut covariance = *engine.core.kf.get_p();
        for i in 0..23 {
            covariance[(i, i)] = 0.2 + i as f64 * 0.01;
        }
        covariance[(0, 3)] = 0.01;
        covariance[(3, 0)] = 0.01;
        engine.core.kf.change_p(covariance);
        engine.reference =
            Some(OdomReference::new(&state, state.pos, state.rot, [8.0, 9.0, 37.0]).unwrap());
        let reference = engine.reference.as_ref().unwrap();
        let reference_snapshot = (reference.rotation, reference.initial_base, reference.origin);
        let state_snapshot = state.to_dim24();
        engine.sequence = 123;
        let points = vec![
            PointType::new(1.0, 2.0, 3.0),
            PointType::new(4.0, -5.0, 6.0),
            PointType::new(-7.0, 8.0, 9.0),
        ];
        engine.core.ikdtree.build(points.clone());
        engine
            .map
            .insert(&[[1.0, 2.0, 3.0, 42.0], [4.0, -5.0, 6.0, 84.0]], 0.1, 2)
            .unwrap();
        let directory = std::env::temp_dir().join(format!(
            "auto-lines-preservation-{format}-{}",
            std::process::id()
        ));
        let map_file = engine.map.save(&directory).unwrap();
        let map_snapshot = std::fs::read(&map_file).unwrap();

        for (index, line) in [(0, 31), (1, 127), (2, 255)] {
            let begin = 10.0 + index as f64 * 0.1;
            let cloud = if format == "MID360" {
                CloudInput::Mid360(AviaMsg {
                    stamp: begin,
                    points: vec![AviaPointMsg {
                        x: 2.0,
                        y: 0.0,
                        z: 0.0,
                        reflectivity: 42,
                        offset_time: 50_000_000,
                        tag: 0x10,
                        line: line as u8,
                    }],
                })
            } else {
                CloudInput::Xyzitrr(StandardMsg {
                    stamp: begin,
                    points: vec![StdPointMsg {
                        x: 2.0,
                        y: 0.0,
                        z: 0.0,
                        intensity: 42.0,
                        time: 0.05,
                        ring: line,
                    }],
                })
            };
            // Admit/preprocess without drain: resizing must have no estimator,
            // reference or map side effects. Nontrivial values detect resets.
            engine
                .enqueue_cloud(wire::DecodedCloud {
                    cloud,
                    raw_begin: begin,
                    end: begin + 0.05,
                })
                .unwrap();
            assert_eq!(engine.core.preprocess.n_scans, usize::from(line) + 1);
            assert_eq!(engine.core.kf.get_x().to_dim24(), state_snapshot);
            assert_eq!(*engine.core.kf.get_p(), covariance);
            assert_eq!(engine.sequence, 123);
            let reference = engine.reference.as_ref().unwrap();
            assert_eq!(
                (reference.rotation, reference.initial_base, reference.origin),
                reference_snapshot
            );
            assert_eq!(engine.core.ikdtree.validnum(), 3);
            for point in &points {
                let mut nearest = Vec::new();
                let mut distances = Vec::new();
                engine
                    .core
                    .ikdtree
                    .nearest_search(point, 1, &mut nearest, &mut distances, 0.01);
                assert_eq!(distances, [0.0]);
                assert_eq!(
                    [nearest[0].x, nearest[0].y, nearest[0].z],
                    [point.x, point.y, point.z]
                );
            }
            engine.map.save(&directory).unwrap();
            assert_eq!(std::fs::read(&map_file).unwrap(), map_snapshot);
        }
        std::fs::remove_dir_all(directory).unwrap();
    }
}
