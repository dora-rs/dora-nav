use std::path::PathBuf;

use fast_lio::{
    laser_mapping::LioConfig,
    types::{LidarType, TimeUnit},
};
use nalgebra::{Matrix3, UnitQuaternion, Vector3};
use serde::Deserialize;

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub enum Mode {
    #[default]
    Nav,
    Mapping,
}

#[derive(Clone, Copy, Debug, Deserialize, Eq, PartialEq)]
pub(crate) enum PointFormat {
    #[serde(rename = "MID360")]
    Mid360,
    #[serde(rename = "XYZITRR")]
    Xyzitrr,
}

#[derive(Clone, Copy, Debug, Deserialize)]
pub(crate) enum AccelUnit {
    #[serde(rename = "g")]
    G,
    #[serde(rename = "mps2")]
    Mps2,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Config {
    #[serde(skip)]
    pub mode: Mode,
    #[serde(skip)]
    pub map_out: Option<PathBuf>,
    /// Mapping-frame x, y (metres) and yaw (degrees).
    #[serde(skip)]
    pub map_origin: [f64; 3],
    _comment: String,
    pub(crate) point_format: PointFormat,
    pub(crate) imu_accel_unit: AccelUnit,
    lidar_imu: [f64; 12],
    imu_in_base: [f64; 6],
    /// None infers capacity from validated line/ring IDs; Some stays strict.
    pub(crate) n_scans: Option<usize>,
    scan_rate: i32,
    point_filter_num: i32,
    blind: f64,
    filter_size_surf: f32,
    filter_size_map: f32,
    cube_len: f64,
    det_range: f32,
    fov_deg: f64,
    gyr_cov: f64,
    acc_cov: f64,
    b_gyr_cov: f64,
    b_acc_cov: f64,
    extrinsic_est_en: bool,
    max_iteration: usize,
    pub(crate) imu_time_offset_s: f64,
    pub(crate) max_buffered_imu: usize,
    pub(crate) max_buffered_scans: usize,
    pub(crate) max_sensor_gap_s: f64,
    pub(crate) max_warmup_gap_s: f64,
    pub(crate) map_voxel_size: f64,
    pub(crate) max_map_voxels: usize,
    pub(crate) map_checkpoint_frames: u64,
    pub(crate) max_consecutive_unmatched_scans: usize,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            mode: Mode::Nav,
            map_out: None,
            map_origin: [0.0; 3],
            _comment: String::new(),
            point_format: PointFormat::Mid360,
            imu_accel_unit: AccelUnit::G,
            lidar_imu: [0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 0., 1.],
            imu_in_base: [0.; 6],
            n_scans: None,
            scan_rate: 10,
            point_filter_num: 2,
            blind: 0.15,
            filter_size_surf: 0.5,
            filter_size_map: 0.5,
            cube_len: 1000.0,
            det_range: 300.0,
            fov_deg: 180.0,
            gyr_cov: 0.1,
            acc_cov: 0.1,
            b_gyr_cov: 0.0001,
            b_acc_cov: 0.0001,
            extrinsic_est_en: false,
            max_iteration: 4,
            imu_time_offset_s: 0.0,
            max_buffered_imu: 4_000,
            max_buffered_scans: 16,
            max_sensor_gap_s: 2.0,
            max_warmup_gap_s: 5.0,
            map_voxel_size: 0.1,
            max_map_voxels: 2_000_000,
            map_checkpoint_frames: 100,
            max_consecutive_unmatched_scans: 10,
        }
    }
}

impl Config {
    pub fn from_json(bytes: &[u8]) -> Result<Self, String> {
        if bytes.iter().find(|byte| !byte.is_ascii_whitespace()) != Some(&b'{') {
            return Err("FAST-LIO config must be a JSON object".into());
        }
        let config: Self = serde_json::from_slice(bytes)
            .map_err(|error| format!("invalid FAST-LIO config: {error}"))?;
        config.validate()?;
        Ok(config)
    }

    pub fn apply_mapping_env(&mut self, out: &str, origin: &str) -> Result<(), String> {
        let directory = PathBuf::from(out);
        if !directory.is_absolute() || out.contains('\0') {
            return Err("NAV_MAP_OUT must name an absolute directory".into());
        }
        let parsed: Result<Vec<_>, _> =
            origin.split(',').map(|v| v.trim().parse::<f64>()).collect();
        let values: [f64; 3] = parsed
            .ok()
            .and_then(|v| v.try_into().ok())
            .filter(|v: &[f64; 3]| v.iter().all(|v| v.is_finite()))
            .ok_or("NAV_MAP_ORIGIN must contain finite x,y,yaw (degrees)")?;
        self.mode = Mode::Mapping;
        self.map_out = Some(directory);
        self.map_origin = values;
        Ok(())
    }

    pub(crate) fn validate(&self) -> Result<(), String> {
        for (key, value) in [
            ("filter_size_surf", f64::from(self.filter_size_surf)),
            ("filter_size_map", f64::from(self.filter_size_map)),
            ("cube_len", self.cube_len),
            ("det_range", f64::from(self.det_range)),
            ("gyr_cov", self.gyr_cov),
            ("acc_cov", self.acc_cov),
            ("b_gyr_cov", self.b_gyr_cov),
            ("b_acc_cov", self.b_acc_cov),
            ("max_sensor_gap_s", self.max_sensor_gap_s),
            ("max_warmup_gap_s", self.max_warmup_gap_s),
            ("map_voxel_size", self.map_voxel_size),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(format!("{key} must be finite and positive"));
            }
        }
        if !self.blind.is_finite() || self.blind < 0.0 || self.blind >= f64::from(self.det_range) {
            return Err("blind must be nonnegative and less than det_range".into());
        }
        if self.fov_deg != 180.0 {
            return Err(
                "fov_deg must be 180; the core does not apply a configurable field of view".into(),
            );
        }
        if self.max_buffered_imu < 2 {
            return Err("max_buffered_imu must be at least 2 to cover both scan endpoints".into());
        }
        if self.n_scans.is_some_and(|n| !(1..=256).contains(&n))
            || self.scan_rate <= 0
            || self.point_filter_num <= 0
            || !(1..=100).contains(&self.max_iteration)
            || self.max_buffered_scans == 0
            || self.max_map_voxels == 0
            || self.map_checkpoint_frames == 0
            || self.max_consecutive_unmatched_scans == 0
        {
            return Err("invalid scan, filter, iteration or buffer size".into());
        }
        if !self
            .lidar_imu
            .iter()
            .chain(&self.imu_in_base)
            .chain(&self.map_origin)
            .all(|v| v.is_finite())
        {
            return Err("sensor and map transforms must contain finite numbers".into());
        }
        if !self.imu_time_offset_s.is_finite() {
            return Err("imu_time_offset_s must be finite".into());
        }
        let r = Matrix3::from_column_slice(&self.lidar_imu[3..]);
        if !((r.transpose() * r - Matrix3::identity()).norm() <= 1e-5
            && (r.determinant() - 1.0).abs() <= 1e-5)
        {
            return Err("lidar_imu must contain a proper column-major rotation matrix".into());
        }
        if self.mode == Mode::Mapping
            && self.map_out.as_ref().is_none_or(|out| {
                !out.is_absolute() || out.as_os_str().as_encoded_bytes().contains(&0)
            })
        {
            return Err("mapping mode requires an absolute map output directory".into());
        }
        Ok(())
    }

    pub(crate) fn core_config(&self) -> LioConfig {
        let (lidar_type, timestamp_unit) = match self.point_format {
            PointFormat::Mid360 => (LidarType::Avia, TimeUnit::Ns),
            // The Oust64 handler consumes declared per-point timing without
            // the angle-based timing inference used by the Velodyne handler.
            PointFormat::Xyzitrr => (LidarType::Oust64, TimeUnit::Sec),
        };
        LioConfig {
            lidar_type,
            timestamp_unit,
            point_filter_num: self.point_filter_num,
            blind: self.blind,
            // Grow from the minimum rather than allocating for all possible IDs.
            n_scans: self.n_scans.unwrap_or(1),
            scan_rate: self.scan_rate,
            filter_size_surf: self.filter_size_surf,
            filter_size_map: self.filter_size_map,
            cube_len: self.cube_len,
            det_range: self.det_range,
            fov_deg: self.fov_deg,
            gyr_cov: self.gyr_cov,
            acc_cov: self.acc_cov,
            b_gyr_cov: self.b_gyr_cov,
            b_acc_cov: self.b_acc_cov,
            extrinsic_est_en: self.extrinsic_est_en,
            extrinsic_t: self.lidar_imu[..3].try_into().unwrap(),
            extrinsic_r: self.lidar_imu[3..].try_into().unwrap(),
            max_iteration: self.max_iteration,
            ..LioConfig::default()
        }
    }

    pub(crate) fn imu_mount(&self) -> (UnitQuaternion<f64>, Vector3<f64>) {
        let [x, y, z, roll, pitch, yaw] = self.imu_in_base;
        (
            UnitQuaternion::from_euler_angles(
                roll.to_radians(),
                pitch.to_radians(),
                yaw.to_radians(),
            ),
            Vector3::new(x, y, z),
        )
    }
}
