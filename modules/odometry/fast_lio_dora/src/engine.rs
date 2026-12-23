use std::{collections::VecDeque, path::PathBuf};

use fast_lio::{
    laser_mapping::LaserMapping,
    math::manifold::StateIkfom,
    types::{ImuRaw, PointCloud},
};
use nalgebra::{Matrix3, Rotation3, UnitQuaternion, Vector3};

use crate::{
    config::{Config, Mode},
    map::VoxelMap,
    startup::Startup,
    wire::{self, CloudInput},
};

#[derive(Debug)]
pub struct Frame {
    pub odom: Vec<u8>,
    pub cloud_body: Vec<u8>,
    pub cloud_world: Vec<u8>,
}

pub struct Engine {
    config: Config,
    core: LaserMapping,
    rotation_base_imu: UnitQuaternion<f64>,
    imu_in_base: Vector3<f64>,
    last_scan: Option<(f64, f64)>,
    last_seen_scan: Option<(f64, f64)>,
    last_seen_imu: Option<f64>,
    startup: Option<Startup>,
    warmup_start: Option<f64>,
    warmup_warned: bool,
    fault: Option<String>,
    unmatched_scans: usize,
    scan_ends: VecDeque<f64>,
    imu_samples: VecDeque<ImuRaw>,
    reference: Option<OdomReference>,
    map: VoxelMap,
    sequence: u64,
}

impl Engine {
    pub fn new(config: Config) -> Result<Self, String> {
        config.validate()?;
        let (rotation_base_imu, imu_in_base) = config.imu_mount();
        Ok(Self {
            core: LaserMapping::new(&config.core_config()),
            startup: Some(Startup::new(config.max_buffered_imu)),
            config,
            rotation_base_imu,
            imu_in_base,
            last_scan: None,
            last_seen_scan: None,
            last_seen_imu: None,
            warmup_start: None,
            warmup_warned: false,
            fault: None,
            unmatched_scans: 0,
            scan_ends: VecDeque::new(),
            imu_samples: VecDeque::new(),
            reference: None,
            map: VoxelMap::default(),
            sequence: 0,
        })
    }

    pub fn input_cloud(&mut self, bytes: &[u8]) -> Result<Vec<Frame>, String> {
        self.check_fault()?;
        let result = self.accept_cloud(bytes).and_then(|()| self.drain());
        if let Err(error) = &result {
            self.fail(error);
        }
        result
    }

    pub fn input_imu(&mut self, bytes: &[u8]) -> Result<Vec<Frame>, String> {
        self.check_fault()?;
        let result = self.accept_imu(bytes).and_then(|()| self.drain());
        if let Err(error) = &result {
            self.fail(error);
        }
        result
    }

    pub fn save_map(&self) -> Result<Option<PathBuf>, String> {
        if self.config.mode == Mode::Nav {
            return Ok(None);
        }
        self.check_fault()?;
        let dir = self
            .config
            .map_out
            .as_deref()
            .ok_or("missing map output directory")?;
        self.map.save(dir).map(Some)
    }

    /// Save only accepted map frames, including after a terminal mapping error.
    /// A partial file never replaces a completed map.pcd.
    pub fn save_recovery_map(&self) -> Result<Option<PathBuf>, String> {
        if self.config.mode == Mode::Nav {
            return Ok(None);
        }
        let directory = self
            .config
            .map_out
            .as_deref()
            .ok_or("missing map output directory")?;
        self.map.save_partial(directory).map(Some)
    }

    fn check_fault(&self) -> Result<(), String> {
        if let Some(error) = &self.fault {
            return Err(format!("mapping engine stopped after failure: {error}"));
        }
        Ok(())
    }

    fn fail(&mut self, error: &str) {
        if self.config.mode == Mode::Mapping {
            // Do not mix a newly initialized origin with this retained map.
            self.fault = Some(error.to_owned());
        } else {
            self.reset();
        }
    }

    fn reset(&mut self) {
        self.core = LaserMapping::new(&self.config.core_config());
        self.last_scan = None;
        self.last_seen_scan = None;
        self.last_seen_imu = None;
        self.startup = Some(Startup::new(self.config.max_buffered_imu));
        self.warmup_start = None;
        self.warmup_warned = false;
        self.fault = None;
        self.unmatched_scans = 0;
        self.scan_ends.clear();
        self.imu_samples.clear();
        self.reference = None;
        self.map = VoxelMap::default();
        self.sequence = 0;
    }

    fn recapture_warmup(&mut self) -> bool {
        if self.sequence != 0 || self.startup.is_some() || self.fault.is_some() {
            return false;
        }
        // No frame has been accepted yet, so this estimator's origin is still
        // private and the external map is empty.
        // Keep input timestamp checks and a bounded IMU history across retries.
        let mut startup = Startup::new(self.config.max_buffered_imu);
        for imu in self.imu_samples.drain(..) {
            startup.push_imu(imu);
        }
        self.core = LaserMapping::new(&self.config.core_config());
        self.last_scan = None;
        self.scan_ends.clear();
        self.reference = None;
        self.unmatched_scans = 0;
        self.startup = Some(startup);
        true
    }

    // Wait freely for the other sensor's first packet. Once seen, its last
    // input time survives recapture so a stalled stream cannot wait forever.
    fn check_warmup_gap(&self, peer: &str, lead: Option<f64>) -> Result<(), String> {
        let limit = self.config.max_warmup_gap_s;
        if self.sequence == 0 && lead.is_some_and(|gap| gap > limit) {
            return Err(format!(
                "{peer} stream stopped during warmup (gap exceeded {limit} seconds)"
            ));
        }
        Ok(())
    }

    // Track the slower input across synchronization retries. A short burst
    // on only one input must neither start the timer nor cause a false alarm.
    fn warn_stalled_warmup(&mut self) {
        if self.sequence != 0 || self.warmup_warned {
            return;
        }
        let (Some((_, end)), Some(imu)) = (self.last_seen_scan, self.last_seen_imu) else {
            return;
        };
        let now = end.min(imu);
        if now - *self.warmup_start.get_or_insert(now) > self.config.max_warmup_gap_s {
            self.warmup_warned = true;
            eprintln!(
                "fast_lio_dora_node: both sensors active but no initial odometry; check scan coverage, timestamps and max_buffered_imu ({})",
                self.config.max_buffered_imu
            );
        }
    }

    fn accept_cloud(&mut self, bytes: &[u8]) -> Result<(), String> {
        let previous_end = self.last_scan.map(|(_, end)| end);
        let scan = wire::decode_cloud(bytes, &self.config, previous_end)?;
        if let Some((previous_begin, previous_end)) = self.last_seen_scan {
            check_progress(
                "LiDAR",
                previous_begin,
                scan.raw_begin,
                self.config.max_sensor_gap_s,
            )?;
            if scan.end <= previous_end {
                return Err("LiDAR scan-end timestamp did not advance".into());
            }
        }
        self.check_warmup_gap(
            "IMU",
            self.last_seen_imu.map(|stamp| scan.raw_begin - stamp),
        )?;
        self.last_seen_scan = Some((scan.raw_begin, scan.end));
        if let Some(startup) = &mut self.startup {
            startup.push_cloud(scan);
            return self.try_startup();
        }
        let backlog = self.core.pending_scans() >= self.config.max_buffered_scans
            || self
                .imu_samples
                .back()
                .is_some_and(|imu| scan.raw_begin - imu.stamp > self.config.max_sensor_gap_s);
        if backlog && self.recapture_warmup() {
            // The old estimator's endpoint may have clipped an overlapping
            // packet. A fresh estimator needs its original points and begin.
            let scan = wire::decode_cloud(bytes, &self.config, None)?;
            self.startup.as_mut().unwrap().push_cloud(scan);
            return self.try_startup();
        }
        self.enqueue_cloud(scan)
    }

    fn enqueue_cloud(&mut self, scan: wire::DecodedCloud) -> Result<(), String> {
        let wire::DecodedCloud {
            cloud,
            raw_begin: begin,
            end,
        } = scan;
        if self
            .imu_samples
            .back()
            .is_some_and(|imu| begin - imu.stamp > self.config.max_sensor_gap_s)
        {
            return Err("IMU stream stopped before the incoming LiDAR scan".into());
        }
        if self.core.pending_scans() >= self.config.max_buffered_scans {
            return Err("LiDAR scan buffer limit exceeded".into());
        }
        if self.config.n_scans.is_none() {
            // Decode and admission checks have succeeded for the entire scan.
            // This is observed-ID capacity, not an estimate of physical beams.
            // Resize scratch buffers in place; preserve the running estimator.
            let required = match &cloud {
                CloudInput::Mid360(scan) => scan.points.iter().map(|p| usize::from(p.line)).max(),
                CloudInput::Xyzitrr(scan) => scan.points.iter().map(|p| usize::from(p.ring)).max(),
            }
            .map_or(1, |id| id + 1);
            if required > self.core.preprocess.n_scans {
                self.core.preprocess.set_n_scans(required);
            }
        }
        match cloud {
            CloudInput::Mid360(scan) => self.core.add_lidar_avia_with_end(&scan, end),
            CloudInput::Xyzitrr(scan) => self.core.add_lidar_standard_with_end(&scan, end),
        }
        .map_err(str::to_owned)?;
        self.last_scan = Some((begin, end));
        self.scan_ends.push_back(end);
        Ok(())
    }

    fn accept_imu(&mut self, bytes: &[u8]) -> Result<(), String> {
        let imu = wire::decode_imu(bytes, &self.config)?;
        if let Some(previous) = self.last_seen_imu {
            check_progress("IMU", previous, imu.stamp, self.config.max_sensor_gap_s)?;
        }
        self.check_warmup_gap("LiDAR", self.last_seen_scan.map(|(_, end)| imu.stamp - end))?;
        self.last_seen_imu = Some(imu.stamp);
        if let Some(startup) = &mut self.startup {
            startup.push_imu(imu);
            return self.try_startup();
        }
        let backlog = self.core.pending_imus() >= self.config.max_buffered_imu
            || self
                .last_scan
                .is_some_and(|(_, end)| imu.stamp - end > self.config.max_sensor_gap_s);
        if backlog && self.recapture_warmup() {
            self.startup.as_mut().unwrap().push_imu(imu);
            return self.try_startup();
        }
        if self
            .last_scan
            .is_some_and(|(_, end)| imu.stamp - end > self.config.max_sensor_gap_s)
        {
            return Err("LiDAR stream stopped before the incoming IMU sample".into());
        }
        if self.core.pending_imus() >= self.config.max_buffered_imu {
            return Err("IMU buffer limit exceeded".into());
        }
        self.core.add_imu(&imu);
        self.imu_samples.push_back(imu);
        Ok(())
    }

    fn try_startup(&mut self) -> Result<(), String> {
        let Some((scan, imus)) = self.startup.as_mut().and_then(Startup::take_ready) else {
            return Ok(());
        };
        self.startup = None;
        for imu in &imus {
            self.core.add_imu(imu);
        }
        self.imu_samples = imus;
        self.enqueue_cloud(scan)
    }

    fn drain(&mut self) -> Result<Vec<Frame>, String> {
        let mut frames = Vec::new();
        while let Some(&end) = self.scan_ends.front() {
            if self.imu_samples.back().is_none_or(|imu| imu.stamp < end) {
                break;
            }
            let pending = self.core.pending_scans();
            let tracking = self.reference.is_some();
            let result = self.core.run_once();
            if self.core.pending_scans() == pending {
                break;
            }
            // The first scan, IMU initialization and map seeding all
            // consume synchronized inputs without producing a frame.
            self.scan_ends.pop_front();
            while self.imu_samples.get(1).is_some_and(|imu| imu.stamp <= end) {
                self.imu_samples.pop_front();
            }
            let state = self.core.kf.get_x();
            check_state(state)?;
            if !self.core.kf.get_p().iter().all(|value| value.is_finite()) {
                return Err("nonfinite FAST-LIO estimator covariance".into());
            }
            let (base_position, base_rotation) =
                base_pose(state, self.rotation_base_imu, self.imu_in_base);
            if self.reference.is_none() && self.core.ikdtree.root.is_some() {
                let origin = if self.config.mode == Mode::Mapping {
                    self.config.map_origin
                } else {
                    [0.0; 3]
                };
                self.reference = Some(OdomReference::new(
                    state,
                    base_position,
                    base_rotation,
                    origin,
                )?);
            }
            let Some(result) = result else {
                // After map seeding, empty or undersized scans also consume a
                // synchronized group, but the core returns no LiDAR update.
                if tracking {
                    record_unmatched(
                        &mut self.unmatched_scans,
                        self.config.max_consecutive_unmatched_scans,
                    )?;
                }
                continue;
            };
            if !accept_matches(
                result.effct_feat_num,
                result.res_mean,
                &mut self.unmatched_scans,
                self.config.max_consecutive_unmatched_scans,
            )? {
                continue;
            }
            let processed = self
                .core
                .last_processed_frame()
                .ok_or("FAST-LIO omitted processed frame metadata")?;
            if processed.end_time != end {
                return Err("FAST-LIO processed a different scan endpoint".into());
            }
            let reference = self
                .reference
                .as_ref()
                .ok_or("FAST-LIO odometry origin not initialized")?;
            let imu_gyro = gyro_at_end(&self.imu_samples, end)?;
            let (linear, angular) =
                base_twist(state, self.rotation_base_imu, self.imu_in_base, imu_gyro);
            let position = reference.point(base_position);
            let rotation = reference.rotation * base_rotation;
            let q = rotation.quaternion();
            let odom = wire::encode_odom(
                processed.end_time,
                self.sequence,
                position.into(),
                [q.i, q.j, q.k, q.w],
                linear.into(),
                angular.into(),
            )?;
            let (body, world) = transform_cloud(
                processed.points,
                state,
                self.rotation_base_imu,
                self.imu_in_base,
                rotation,
                position,
            )?;
            if self.config.mode == Mode::Mapping {
                self.map.insert(
                    &world,
                    self.config.map_voxel_size,
                    self.config.max_map_voxels,
                )?;
                if self
                    .sequence
                    .is_multiple_of(self.config.map_checkpoint_frames)
                {
                    if let Some(directory) = &self.config.map_out {
                        self.map.checkpoint(directory);
                    }
                }
            }
            frames.push(Frame {
                odom,
                cloud_body: wire::encode_xyzi(processed.end_time, &body),
                cloud_world: wire::encode_xyzi(processed.end_time, &world),
            });
            self.sequence += 1;
        }
        self.warn_stalled_warmup();
        Ok(frames)
    }
}

// A zero-match update is a recoverable tracking outage, not an input parse
// failure. Never publish its IMU-only prediction as a matched LiDAR pose.
fn accept_matches(
    count: usize,
    residual: f64,
    streak: &mut usize,
    limit: usize,
) -> Result<bool, String> {
    if !residual.is_finite() {
        return Err("nonfinite FAST-LIO correspondence residual".into());
    }
    if count > 0 {
        *streak = 0;
        return Ok(true);
    }
    record_unmatched(streak, limit)?;
    Ok(false)
}

fn record_unmatched(streak: &mut usize, limit: usize) -> Result<(), String> {
    *streak += 1;
    if *streak >= limit {
        return Err(format!(
            "FAST-LIO found no usable LiDAR correspondences for {streak} consecutive scans"
        ));
    }
    if streak.is_power_of_two() {
        eprintln!("fast_lio_dora_node: skipping unmatched scan (consecutive {streak}/{limit})");
    }
    Ok(())
}

fn check_progress(sensor: &str, previous: f64, current: f64, limit: f64) -> Result<(), String> {
    if current <= previous {
        return Err(format!("{sensor} timestamp did not advance"));
    }
    if current - previous > limit {
        return Err(format!("{sensor} timestamp gap exceeded {limit} seconds"));
    }
    Ok(())
}

fn check_state(state: &StateIkfom) -> Result<(), String> {
    if state
        .pos
        .iter()
        .chain(state.vel.iter())
        .chain(state.bg.iter())
        .chain(state.ba.iter())
        .chain(state.grav.vec.iter())
        .chain(state.rot.coords.iter())
        .chain(state.offset_t_l_i.iter())
        .chain(state.offset_r_l_i.coords.iter())
        .any(|value| !value.is_finite())
    {
        return Err("nonfinite FAST-LIO estimator state".into());
    }
    Ok(())
}

fn gyro_at_end(samples: &VecDeque<ImuRaw>, end: f64) -> Result<Vector3<f64>, String> {
    let before = samples
        .front()
        .filter(|sample| sample.stamp <= end)
        .ok_or("missing IMU coverage at processed scan end")?;
    let gyro = Vector3::from(before.gyr);
    let Some(after) = samples.get(1) else {
        return Ok(gyro);
    };
    let ratio = (end - before.stamp) / (after.stamp - before.stamp);
    Ok(gyro.lerp(&Vector3::from(after.gyr), ratio))
}

/// Invert the measured IMU pose in base coordinates before composing it with
/// the estimator's IMU pose in world coordinates.
fn base_pose(
    state: &StateIkfom,
    rotation_base_imu: UnitQuaternion<f64>,
    imu_in_base: Vector3<f64>,
) -> (Vector3<f64>, UnitQuaternion<f64>) {
    let rotation = state.rot * rotation_base_imu.inverse();
    (state.pos - rotation * imu_in_base, rotation)
}

fn base_twist(
    state: &StateIkfom,
    rotation_base_imu: UnitQuaternion<f64>,
    imu_in_base: Vector3<f64>,
    gyro: Vector3<f64>,
) -> (Vector3<f64>, Vector3<f64>) {
    let angular = rotation_base_imu * (gyro - state.bg);
    let imu_velocity = rotation_base_imu * (state.rot.inverse() * state.vel);
    (imu_velocity + angular.cross(&(-imu_in_base)), angular)
}

struct OdomReference {
    rotation: UnitQuaternion<f64>,
    initial_base: Vector3<f64>,
    origin: Vector3<f64>,
}

impl OdomReference {
    fn new(
        state: &StateIkfom,
        initial_base: Vector3<f64>,
        base_rotation: UnitQuaternion<f64>,
        [x, y, yaw]: [f64; 3],
    ) -> Result<Self, String> {
        let up = (-state.grav.vec)
            .try_normalize(1e-6)
            .ok_or("FAST-LIO gravity is degenerate")?;
        let forward = base_rotation * Vector3::x();
        let heading = (forward - up * up.dot(&forward))
            .try_normalize(1e-6)
            .unwrap_or_else(|| (base_rotation * Vector3::y()).cross(&up).normalize());
        let left = up.cross(&heading);
        let world_basis = Matrix3::from_columns(&[heading, left, up]);
        let aligned = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(
            world_basis.transpose(),
        ));
        let origin_yaw = UnitQuaternion::from_euler_angles(0.0, 0.0, yaw.to_radians());
        Ok(Self {
            rotation: origin_yaw * aligned,
            initial_base,
            origin: Vector3::new(x, y, 0.0),
        })
    }

    fn point(&self, world: Vector3<f64>) -> Vector3<f64> {
        self.rotation * (world - self.initial_base) + self.origin
    }
}

type XyziPoints = Vec<[f32; 4]>;

fn transform_cloud(
    points: &PointCloud,
    state: &StateIkfom,
    rotation_base_imu: UnitQuaternion<f64>,
    imu_in_base: Vector3<f64>,
    odom_base_rotation: UnitQuaternion<f64>,
    odom_base_position: Vector3<f64>,
) -> Result<(XyziPoints, XyziPoints), String> {
    let rotation_base_lidar = rotation_base_imu * state.offset_r_l_i;
    let lidar_in_base = rotation_base_imu * state.offset_t_l_i + imu_in_base;
    let mut body = Vec::with_capacity(points.len());
    let mut world = Vec::with_capacity(points.len());
    for p in points {
        let lidar = Vector3::new(f64::from(p.x), f64::from(p.y), f64::from(p.z));
        let base = rotation_base_lidar * lidar + lidar_in_base;
        let odom = odom_base_rotation * base + odom_base_position;
        body.push(xyzi(base, p.intensity)?);
        world.push(xyzi(odom, p.intensity)?);
    }
    Ok((body, world))
}

fn xyzi(point: Vector3<f64>, intensity: f32) -> Result<[f32; 4], String> {
    let coordinates = [point.x as f32, point.y as f32, point.z as f32, intensity];
    if coordinates.iter().any(|v| !v.is_finite()) {
        return Err("nonfinite deskewed cloud".into());
    }
    Ok(coordinates)
}

#[cfg(test)]
mod tests {
    include!("../tests/adapter_math.inc");
    include!("../tests/auto_lines_engine.inc");

    #[test]
    fn initialization_without_output_still_rejects_nonfinite_covariance() {
        use fast_lio::types::{StandardMsg, StdPointMsg};
        let mut engine =
            Engine::new(Config::from_json(br#"{"point_format":"XYZITRR"}"#).unwrap()).unwrap();
        let imu = ImuRaw {
            stamp: 1.1,
            acc: [0.0, 0.0, 9.81],
            gyr: [0.0; 3],
        };
        engine.core.add_imu(&imu);
        engine.imu_samples.push_back(imu);
        engine
            .core
            .add_lidar_standard_with_end(
                &StandardMsg {
                    stamp: 1.0,
                    points: vec![StdPointMsg {
                        x: 2.0,
                        y: 0.0,
                        z: 0.0,
                        intensity: 1.0,
                        time: 0.05,
                        ring: 0,
                    }],
                },
                1.05,
            )
            .unwrap();
        engine.scan_ends.push_back(1.05);
        let mut covariance = *engine.core.kf.get_p();
        covariance[(0, 0)] = f64::NAN;
        engine.core.kf.change_p(covariance);
        let error = engine
            .drain()
            .expect_err("initialization is not permission to retain a corrupt covariance");
        assert!(error.contains("covariance"), "{error}");
        assert_eq!(engine.core.pending_scans(), 0);
    }

    #[test]
    fn nonfinite_residual_is_fatal_even_when_no_matches_exist() {
        for count in [0, 12] {
            for residual in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                let mut streak = 0;
                assert!(super::accept_matches(count, residual, &mut streak, 10).is_err());
                assert_eq!(streak, 0);
            }
        }
    }
}
