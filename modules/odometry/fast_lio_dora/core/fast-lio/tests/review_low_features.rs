//! Sparse LiDAR updates must retain all twelve state columns of K*H.
//! References below use a scalar closed form and a 2x2 information posterior,
//! so they do not reproduce the implementation's dynamic matrix operations.
use fast_lio::esekf::{EseKf, STATE_N};
use nalgebra::{DMatrix, DVector};

const R: f64 = 0.001;

fn assert_close(actual: f64, expected: f64, label: &str) {
    assert!(
        (actual - expected).abs() < 1e-9,
        "{label}: got {actual}, expected {expected}"
    );
}

fn zero_residual_posterior(m: usize) {
    let mut kf = EseKf::default();
    let mut solve = 0.0;
    kf.update_iterated_dyn_share_modified(R, &mut solve, |_state, share| {
        share.h = DVector::zeros(m);
        share.h_x = DMatrix::zeros(m, 12);
        for row in 0..m {
            share.h_x[(row, 11)] = 1.0;
        }
    });
    // m independent unit measurements of extrinsic translation z, prior P=I.
    // P_post[11,11] = 1/(1 + m/R); every other entry is unchanged.
    for i in 0..STATE_N {
        for j in 0..STATE_N {
            let expected = if i != j {
                0.0
            } else if i == 11 {
                R / (R + m as f64)
            } else {
                1.0
            };
            assert_close(kf.p[(i, j)], expected, &format!("m={m} P[{i},{j}]"));
        }
    }
}

fn nonzero_residual_batch_posterior(m: usize) {
    let prior = [0.3, -0.2];
    let target = [-0.4, 0.8];
    let mut rows = Vec::new();
    let (mut aa, mut ab, mut bb) = (1.0, 0.0, 1.0);
    let (mut rhs_a, mut rhs_b) = (prior[0], prior[1]);
    for i in 0..m {
        let a = if i % 2 == 0 { 1.0 } else { 0.5 };
        let b = 1.0 + (i % 3) as f64 * 0.25;
        let z = a * target[0] + b * target[1];
        rows.push((a, b, z));
        aa += a * a / R;
        ab += a * b / R;
        bb += b * b / R;
        rhs_a += a * z / R;
        rhs_b += b * z / R;
    }
    // Independent analytic batch posterior for two Euclidean state entries:
    // A = I + sum(h*h^T)/R; mu = inverse(A)*(prior + sum(h*z)/R).
    let det = aa * bb - ab * ab;
    let expected_mean = [
        (bb * rhs_a - ab * rhs_b) / det,
        (aa * rhs_b - ab * rhs_a) / det,
    ];
    let expected_p = [[bb / det, -ab / det], [-ab / det, aa / det]];
    let mut kf = EseKf::default();
    kf.x.offset_t_l_i[0] = prior[0];
    kf.x.offset_t_l_i[2] = prior[1];
    let mut solve = 0.0;
    kf.update_iterated_dyn_share_modified(R, &mut solve, |state, share| {
        share.h = DVector::zeros(m);
        share.h_x = DMatrix::zeros(m, 12);
        for (i, &(a, b, z)) in rows.iter().enumerate() {
            share.h_x[(i, 9)] = a;
            share.h_x[(i, 11)] = b;
            share.h[i] = z - a * state.offset_t_l_i[0] - b * state.offset_t_l_i[2];
        }
    });
    for i in 0..2 {
        assert_close(
            kf.x.offset_t_l_i[[0, 2][i]],
            expected_mean[i],
            &format!("m={m} posterior mean[{i}]"),
        );
        for j in 0..2 {
            assert_close(
                kf.p[([9, 11][i], [9, 11][j])],
                expected_p[i][j],
                &format!("m={m} posterior P[{i},{j}]"),
            );
        }
    }
    assert!((kf.p - kf.p.transpose()).norm() < 1e-9);
}

#[test]
fn five_pose_correspondences_preserve_covariance_symmetry() {
    let mut kf = EseKf::default();
    let mut solve = 0.0;
    kf.update_iterated_dyn_share_modified(R, &mut solve, |_state, share| {
        share.h = DVector::zeros(5);
        share.h_x = DMatrix::zeros(5, 12);
        for row in 0..5 {
            share.h_x[(row, 0)] = 1.0;
            share.h_x[(row, 5)] = 1.0;
        }
    });
    assert!(kf.p.iter().all(|x| x.is_finite()));
    assert!(
        (kf.p - kf.p.transpose()).norm() < 1e-9,
        "finite P must remain symmetric, asymmetry={}",
        (kf.p - kf.p.transpose()).norm()
    );
}

macro_rules! sparse_case {
    ($zero:ident, $nonzero:ident, $m:literal) => {
        #[test]
        fn $zero() {
            zero_residual_posterior($m);
        }
        #[test]
        fn $nonzero() {
            nonzero_residual_batch_posterior($m);
        }
    };
}
sparse_case!(zero_residual_1, nonzero_residual_1, 1);
sparse_case!(zero_residual_5, nonzero_residual_5, 5);
sparse_case!(zero_residual_11, nonzero_residual_11, 11);
sparse_case!(zero_residual_12, nonzero_residual_12, 12);
sparse_case!(zero_residual_22, nonzero_residual_22, 22);

#[test]
fn real_five_point_plane_keeps_covariance_symmetric() {
    use fast_lio::laser_mapping::{LaserMapping, LioConfig};
    use fast_lio::types::{ImuRaw, LidarType, StandardMsg, StdPointMsg, TimeUnit};
    let mut core = LaserMapping::new(&LioConfig {
        lidar_type: LidarType::Oust64,
        timestamp_unit: TimeUnit::Sec,
        point_filter_num: 1,
        extrinsic_est_en: false,
        ..Default::default()
    });
    for scan in 0..7 {
        let begin = 10.0 + scan as f64 * 0.1;
        for tick in 0..20 {
            core.add_imu(&ImuRaw {
                stamp: begin + tick as f64 * 0.005,
                acc: [0.0, 0.0, 9.81],
                gyr: [0.0; 3],
            });
        }
        let yz = if scan < 6 {
            (0..64)
                .map(|i| ((i % 8) as f32 * 0.25, (i / 8) as f32 * 0.25))
                .collect::<Vec<_>>()
        } else {
            vec![
                (0.1, 0.1),
                (0.65, 0.1),
                (1.2, 0.1),
                (0.1, 0.65),
                (0.65, 0.65),
            ]
        };
        let points = yz
            .into_iter()
            .enumerate()
            .map(|(i, (y, z))| StdPointMsg {
                x: 2.0,
                y,
                z,
                intensity: 42.0,
                time: i as f32 * 0.001,
                ring: 0,
            })
            .collect();
        core.add_lidar_standard_with_end(
            &StandardMsg {
                stamp: begin,
                points,
            },
            begin + 0.063,
        )
        .unwrap();
        let result = core.run_once();
        if scan == 6 {
            let result = result.expect("five point scan must reach correspondence update");
            assert_eq!(result.effct_feat_num, 5);
            let asymmetry = (core.kf.p - core.kf.p.transpose()).norm();
            eprintln!("real five-feature LiDAR: covariance asymmetry={asymmetry}");
            assert!(core.kf.p.iter().all(|x| x.is_finite()));
            assert!(
                asymmetry < 1e-9,
                "finite P must remain symmetric: {asymmetry}"
            );
        }
    }
}
