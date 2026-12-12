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
            config,
            rotation_base_imu,
            imu_in_base,
            last_scan: None,
            scan_ends: VecDeque::new(),
            imu_samples: VecDeque::new(),
            reference: None,
            map: VoxelMap::default(),
            sequence: 0,
        })
    }

    pub fn input_cloud(&mut self, bytes: &[u8]) -> Result<Vec<Frame>, String> {
        let result = self.accept_cloud(bytes).and_then(|()| self.drain());
        if result.is_err() {
            self.reset();
        }
        result
    }

    pub fn input_imu(&mut self, bytes: &[u8]) -> Result<Vec<Frame>, String> {
        let result = self.accept_imu(bytes).and_then(|()| self.drain());
        if result.is_err() {
            self.reset();
        }
        result
    }

    pub fn save_map(&self) -> Result<Option<PathBuf>, String> {
        if self.config.mode == Mode::Nav {
            return Ok(None);
        }
        let dir = self
            .config
            .map_out
            .as_deref()
            .ok_or("missing map output directory")?;
        self.map.save(dir).map(Some)
    }

    fn reset(&mut self) {
        self.core = LaserMapping::new(&self.config.core_config());
        self.last_scan = None;
        self.scan_ends.clear();
        self.imu_samples.clear();
        self.reference = None;
        self.map = VoxelMap::default();
        self.sequence = 0;
    }

    fn accept_cloud(&mut self, bytes: &[u8]) -> Result<(), String> {
        let previous_end = self.last_scan.map(|(_, end)| end);
        let wire::DecodedCloud {
            cloud,
            raw_begin: begin,
            end,
        } = wire::decode_cloud(bytes, &self.config, previous_end)?;
        let limit = self.config.max_sensor_gap_s;
        if let Some((previous_begin, previous_end)) = self.last_scan {
            check_progress("LiDAR", previous_begin, begin, limit)?;
            if end <= previous_end {
                return Err("LiDAR scan-end timestamp did not advance".into());
            }
        }
        if self
            .imu_samples
            .back()
            .is_some_and(|imu| begin - imu.stamp > limit)
        {
            return Err("IMU stream stopped before the incoming LiDAR scan".into());
        }
        if self.core.pending_scans() >= self.config.max_buffered_scans {
            return Err("LiDAR scan buffer limit exceeded".into());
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
        let limit = self.config.max_sensor_gap_s;
        if let Some(previous) = self.imu_samples.back() {
            check_progress("IMU", previous.stamp, imu.stamp, limit)?;
        }
        if self
            .last_scan
            .is_some_and(|(_, end)| imu.stamp - end > limit)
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

    fn drain(&mut self) -> Result<Vec<Frame>, String> {
        let mut frames = Vec::new();
        while let Some(&end) = self.scan_ends.front() {
            if self.imu_samples.back().is_none_or(|imu| imu.stamp < end) {
                break;
            }
            let pending = self.core.pending_scans();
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
            let Some(result) = result else { continue };
            if result.effct_feat_num == 0 || !result.res_mean.is_finite() {
                return Err("FAST-LIO found no usable LiDAR correspondences".into());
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
                self.map.insert(&world, self.config.map_voxel_size)?;
            }
            frames.push(Frame {
                odom,
                cloud_body: wire::encode_xyzi(processed.end_time, &body),
                cloud_world: wire::encode_xyzi(processed.end_time, &world),
            });
            self.sequence += 1;
        }
        Ok(frames)
    }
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
}
