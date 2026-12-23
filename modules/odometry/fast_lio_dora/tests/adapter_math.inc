use super::*;

fn close_vector(actual: Vector3<f64>, expected: Vector3<f64>) {
    assert!(
        (actual - expected).norm() < 1e-12,
        "{actual:?} vs {expected:?}"
    );
}

#[test]
fn base_twist_composes_mount_inverse_and_lever_arm() {
    let state = StateIkfom {
        rot: UnitQuaternion::from_euler_angles(0.0, 0.0, std::f64::consts::FRAC_PI_2),
        vel: Vector3::new(2.0, 0.0, 0.0),
        bg: Vector3::new(0.0, 0.0, 1.0),
        ..StateIkfom::default()
    };
    let mount_rot = state.rot;
    let mount_pos = Vector3::new(1.0, 2.0, 0.0);
    let (linear, angular) = base_twist(&state, mount_rot, mount_pos, Vector3::new(0.0, 0.0, 4.0));
    // World velocity becomes +2 along base x. The base lies at
    // (-1,-2,0) relative to the IMU in base axes. ω × r = (6,-3,0).
    close_vector(linear, Vector3::new(8.0, -3.0, 0.0));
    close_vector(angular, Vector3::new(0.0, 0.0, 3.0));
}

#[test]
fn odom_reference_levels_initial_base_and_rotates_mapping_origin() {
    // In the algorithm's initial IMU axes gravity points along -Y.
    // A +90 degree roll mounts IMU Z along base -Y,
    // and IMU Y along base Z, so base is level again in odom.
    let mut state = StateIkfom::default();
    state.grav.vec = Vector3::new(0.0, -9.81, 0.0);
    let imu_in_base = UnitQuaternion::from_euler_angles(std::f64::consts::FRAC_PI_2, 0.0, 0.0);
    let mount_position = Vector3::new(1.0, 2.0, 3.0);
    let (pos, rot) = base_pose(&state, imu_in_base, mount_position);
    let reference = OdomReference::new(&state, pos, rot, [8.0, 9.0, 90.0]).unwrap();
    close_vector(reference.point(pos), Vector3::new(8.0, 9.0, 0.0));
    close_vector(
        reference.point(pos + Vector3::x()),
        Vector3::new(8.0, 10.0, 0.0),
    );
    close_vector(
        reference.point(pos + Vector3::y()),
        Vector3::new(8.0, 9.0, 1.0),
    );
    close_vector(reference.rotation * (rot * Vector3::z()), Vector3::z());
}
