//! Feature extraction must handle a smooth plane ending at the scan boundary.
use fast_lio::{
    preprocess::Preprocess,
    types::{AviaMsg, AviaPointMsg, LidarType, PointType, StandardMsg, StdPointMsg, TimeUnit},
};

fn preprocessor(kind: LidarType, lines: usize) -> Preprocess {
    let mut p = Preprocess::new();
    p.set_n_scans(lines);
    p.feature_enabled = true;
    p.lidar_type = kind;
    p.time_unit = TimeUnit::Sec;
    p.point_filter_num = 1;
    p
}
fn avia(count: usize, lines: usize) -> AviaMsg {
    AviaMsg {
        stamp: 1.0,
        points: (0..count)
            .map(|i| AviaPointMsg {
                x: 5.0 + (i / lines) as f32 * 0.01,
                y: (i % lines) as f32 * 0.1,
                z: 0.5,
                reflectivity: 42,
                tag: 0x10,
                line: (i % lines) as u8,
                offset_time: (i * 500) as u32,
            })
            .collect(),
    }
}
fn standard(count: usize, lines: usize) -> StandardMsg {
    StandardMsg {
        stamp: 1.0,
        points: (0..count)
            .map(|i| StdPointMsg {
                x: 5.0 + (i / lines) as f32 * 0.01,
                y: (i % lines) as f32 * 0.1,
                z: 0.5,
                intensity: 42.0,
                ring: (i % lines) as u16,
                time: (i + 1) as f32 * 0.000_000_5,
            })
            .collect(),
    }
}
fn finite(points: &[PointType]) {
    for p in points {
        assert!(
            [
                p.x,
                p.y,
                p.z,
                p.intensity,
                p.curvature,
                p.normal_x,
                p.normal_y,
                p.normal_z
            ]
            .iter()
            .all(|x| x.is_finite())
        );
    }
}
#[test]
fn avia_smooth_planes_can_end_without_a_distant_sentinel() {
    for lines in [16, 128] {
        let mut p = preprocessor(LidarType::Avia, lines);
        let cloud = p.process_avia(&avia(20_000, lines));
        assert!(!cloud.is_empty(), "valid interior planes must be kept");
        finite(&cloud);
    }
}
#[test]
fn ouster_smooth_planes_can_end_without_a_distant_sentinel() {
    let mut p = preprocessor(LidarType::Oust64, 16);
    let cloud = p.process_standard(&standard(20_000, 16));
    assert!(!cloud.is_empty());
    finite(&cloud);
}
#[test]
fn velodyne_smooth_planes_can_end_without_a_distant_sentinel() {
    let mut p = preprocessor(LidarType::Velo16, 16);
    let cloud = p.process_standard(&standard(20_000, 16));
    assert!(!cloud.is_empty());
    finite(&cloud);
}
#[test]
fn short_and_blind_lines_do_not_panic() {
    for count in 0..=24 {
        let mut p = preprocessor(LidarType::Avia, 1);
        finite(&p.process_avia(&avia(count, 1)));
        for kind in [LidarType::Oust64, LidarType::Velo16] {
            let mut p = preprocessor(kind, 1);
            finite(&p.process_standard(&standard(count, 1)));
            let mut blind = standard(count, 1);
            for point in &mut blind.points {
                point.x = 0.0;
                point.y = 0.0;
                point.z = 0.0;
            }
            assert!(p.process_standard(&blind).is_empty());
        }
    }
}
