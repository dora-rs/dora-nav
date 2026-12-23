use std::fmt;

use fast_lio::{
    consts::G_M_S2,
    types::{AviaMsg, AviaPointMsg, ImuRaw, StandardMsg, StdPointMsg},
};
use serde::{
    Deserialize, Deserializer, Serialize,
    de::{MapAccess, Visitor, value::MapAccessDeserializer},
};

use crate::config::{AccelUnit, Config, PointFormat};

const POINT_BYTES: usize = 24;
// The supported drivers produce far fewer points per scan. Cap allocations
// independently of the number of scans allowed to wait for IMU coverage.
const MAX_POINTS: usize = 250_000;

pub(crate) enum CloudInput {
    Mid360(AviaMsg),
    Xyzitrr(StandardMsg),
}

pub(crate) struct DecodedCloud {
    pub(crate) cloud: CloudInput,
    pub(crate) raw_begin: f64,
    pub(crate) end: f64,
}

pub(crate) fn decode_cloud(
    bytes: &[u8],
    config: &Config,
    previous_end: Option<f64>,
) -> Result<DecodedCloud, String> {
    let limit = config.max_sensor_gap_s;
    let (cloud, raw_begin, end) = match config.point_format {
        PointFormat::Mid360 => {
            let (header, records) = split_cloud(bytes, 20)?;
            if header[4..8] != [0; 4] || header[17..20] != [0; 3] {
                return Err("nonzero MID360 header padding".into());
            }
            let stamp = number_f64(&header[8..16]);
            let mut max_offset = 0.0_f64;
            let mut points = Vec::with_capacity(records.len() / POINT_BYTES);
            for record in records.chunks_exact(POINT_BYTES) {
                let [x, y, z, intensity] = coordinates(record)?;
                let offset_time = number_u32(&record[16..20]);
                let tag = u16::from(record[20]);
                let line = record[21];
                validate_line_id(usize::from(line), "MID360 line", config.n_scans)?;
                if record[22..24] != [0; 2] {
                    return Err("invalid MID360 point padding".into());
                }
                if !(0.0..=255.0).contains(&intensity) {
                    return Err("MID360 intensity outside reflectivity range 0–255".into());
                }
                max_offset = max_offset.max(f64::from(offset_time) * 1e-9);
                points.push(AviaPointMsg {
                    x,
                    y,
                    z,
                    reflectivity: intensity.round() as u8,
                    tag,
                    line,
                    offset_time,
                });
            }
            points.sort_by_key(|point| point.offset_time);
            if max_offset > limit {
                return Err("invalid MID360 scan duration".into());
            }
            let end = stamp + max_offset;
            let begin = deskew_begin(stamp, end, previous_end);
            if begin > stamp {
                points.retain(|point| stamp + f64::from(point.offset_time) * 1e-9 >= begin);
                let shift_ns = (begin - stamp) * 1e9;
                for point in &mut points {
                    point.offset_time =
                        (f64::from(point.offset_time) - shift_ns).max(0.0).round() as u32;
                }
            }
            (
                CloudInput::Mid360(AviaMsg {
                    stamp: begin,
                    points,
                }),
                stamp,
                end,
            )
        }
        PointFormat::Xyzitrr => {
            let (header, records) = split_cloud(bytes, 40)?;
            if &header[..12] != b"FLIO\x01\x00\x01\x03\x28\x00\x18\x00"
                || header[32] != 3
                || header[33..] != [0; 7]
                || number_u32(&header[24..28]) as usize != records.len() / POINT_BYTES
                || number_u32(&header[28..32]) as usize != records.len()
            {
                return Err("invalid XYZITRR FLIO v1 header or payload count".into());
            }
            let stamp = number_f64(&header[16..24]);
            if !valid_stamp(stamp) {
                return Err("invalid XYZITRR reference timestamp".into());
            }
            let mut points = Vec::with_capacity(records.len() / POINT_BYTES);
            for record in records.chunks_exact(POINT_BYTES) {
                let [x, y, z, intensity] = coordinates(record)?;
                let time = number_f32(&record[16..20]);
                let ring = u16::from_le_bytes(record[20..22].try_into().unwrap());
                if !time.is_finite() || f64::from(time).abs() > limit {
                    return Err("invalid XYZITRR relative timestamp".into());
                }
                validate_line_id(usize::from(ring), "XYZITRR ring", config.n_scans)?;
                if record[22..24] != [0; 2] {
                    return Err("invalid XYZITRR point padding".into());
                }
                points.push(StdPointMsg {
                    x,
                    y,
                    z,
                    intensity,
                    time,
                    ring,
                });
            }
            points.sort_by(|left, right| left.time.total_cmp(&right.time));
            // The producer subtracts its frame stamp from each point stamp.
            // The earliest point can precede the frame stamp at a packet split.
            let first = f64::from(points.first().unwrap().time);
            let last = f64::from(points.last().unwrap().time);
            let span = last - first;
            if span > limit || !(span as f32 * 1000.0).is_finite() {
                return Err("invalid XYZITRR scan duration".into());
            }
            let raw_begin = stamp + first;
            let end = stamp + last;
            let begin = deskew_begin(raw_begin, end, previous_end);
            let offset = if begin > raw_begin {
                points.retain(|point| stamp + f64::from(point.time) >= begin);
                begin - stamp
            } else {
                first
            };
            for point in &mut points {
                point.time = (f64::from(point.time) - offset).max(0.0) as f32;
            }
            (
                CloudInput::Xyzitrr(StandardMsg {
                    stamp: begin,
                    points,
                }),
                raw_begin,
                end,
            )
        }
    };
    if !valid_stamp(raw_begin) || !valid_stamp(end) {
        return Err("invalid LiDAR timestamp".into());
    }
    Ok(DecodedCloud {
        cloud,
        raw_begin,
        end,
    })
}

fn validate_line_id(id: usize, label: &str, configured: Option<usize>) -> Result<(), String> {
    if let Some(capacity) = configured {
        if id >= capacity {
            return Err(format!(
                "{label} {id} exceeds configured n_scans={capacity}; set modules.fast_lio.n_scans for your LiDAR or null for automatic capacity"
            ));
        }
    } else if id >= 256 {
        return Err(format!(
            "{label} {id} exceeds supported automatic line/ring ID range 0–255"
        ));
    }
    Ok(())
}

fn deskew_begin(raw_begin: f64, end: f64, previous_end: Option<f64>) -> f64 {
    // Core retains pose history from the preceding scan endpoint onward.
    // Keep wholly old packets intact for the engine's rollback check.
    previous_end
        .filter(|&previous| raw_begin < previous && previous < end)
        .unwrap_or(raw_begin)
}

fn split_cloud(bytes: &[u8], header_length: usize) -> Result<(&[u8], &[u8]), String> {
    let (header, points) = bytes
        .split_at_checked(header_length)
        .ok_or("truncated LiDAR header")?;
    if points.is_empty()
        || points.len() % POINT_BYTES != 0
        || points.len() / POINT_BYTES > MAX_POINTS
    {
        return Err("invalid LiDAR payload length".into());
    }
    Ok((header, points))
}

fn coordinates(bytes: &[u8]) -> Result<[f32; 4], String> {
    let xyzi = std::array::from_fn(|i| number_f32(&bytes[i * 4..i * 4 + 4]));
    let [x, y, z, intensity] = xyzi;
    if !(x * x + y * y + z * z).is_finite() || !intensity.is_finite() {
        return Err("nonfinite LiDAR coordinate, range or intensity".into());
    }
    Ok(xyzi)
}

fn number_f32(bytes: &[u8]) -> f32 {
    f32::from_le_bytes(bytes.try_into().unwrap())
}

fn number_f64(bytes: &[u8]) -> f64 {
    f64::from_le_bytes(bytes.try_into().unwrap())
}

fn number_u32(bytes: &[u8]) -> u32 {
    u32::from_le_bytes(bytes.try_into().unwrap())
}

fn valid_stamp(stamp: f64) -> bool {
    stamp.is_finite() && stamp >= 0.0
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ImuMessage {
    #[serde(deserialize_with = "object")]
    header: ImuHeader,
    #[serde(deserialize_with = "object")]
    linear_acceleration: Vector,
    #[serde(deserialize_with = "object")]
    angular_velocity: Vector,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ImuHeader {
    timestamp: f64,
    #[serde(default, rename = "seq")]
    _seq: u64,
    #[serde(rename = "frame_id")]
    _frame_id: String,
}

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
struct Vector {
    x: f64,
    y: f64,
    z: f64,
}

impl From<[f64; 3]> for Vector {
    fn from([x, y, z]: [f64; 3]) -> Self {
        Self { x, y, z }
    }
}

// Serde-derived structs also accept positional arrays. Enforce objects at
// every JSON level while retaining serde's duplicate key and type checks.
fn object<'de, T: Deserialize<'de>, D: Deserializer<'de>>(de: D) -> Result<T, D::Error> {
    struct Object<T>(std::marker::PhantomData<T>);

    impl<'de, T: Deserialize<'de>> Visitor<'de> for Object<T> {
        type Value = T;

        fn expecting(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
            formatter.write_str("a JSON object")
        }

        fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<T, A::Error> {
            T::deserialize(MapAccessDeserializer::new(map))
        }
    }

    de.deserialize_map(Object(std::marker::PhantomData))
}

pub(crate) fn decode_imu(bytes: &[u8], config: &Config) -> Result<ImuRaw, String> {
    if bytes.len() > 16_384 {
        return Err("IMU JSON exceeds 16 KiB".into());
    }
    let mut de = serde_json::Deserializer::from_slice(bytes);
    let msg: ImuMessage = object(&mut de).map_err(|e| format!("invalid IMU: {e}"))?;
    de.end().map_err(|e| format!("invalid IMU: {e}"))?;

    let stamp = msg.header.timestamp + config.imu_time_offset_s;
    if !valid_stamp(msg.header.timestamp) || !valid_stamp(stamp) {
        return Err("invalid IMU timestamp".into());
    }
    let Vector { x, y, z } = msg.linear_acceleration;
    let scale = match config.imu_accel_unit {
        AccelUnit::G => G_M_S2,
        AccelUnit::Mps2 => 1.0,
    };
    let acc = [x * scale, y * scale, z * scale];
    let Vector { x, y, z } = msg.angular_velocity;
    let gyr = [x, y, z];
    if !acc.iter().map(|v| v * v).sum::<f64>().is_finite()
        || !gyr.iter().map(|v| v * v).sum::<f64>().is_finite()
    {
        return Err("invalid IMU acceleration or angular velocity".into());
    }
    Ok(ImuRaw { stamp, acc, gyr })
}

#[derive(Serialize)]
struct Header {
    timestamp: f64,
    seq: u64,
    frame_id: &'static str,
    child_frame_id: &'static str,
}

#[derive(Serialize)]
struct Orientation {
    x: f64,
    y: f64,
    z: f64,
    w: f64,
}

#[derive(Serialize)]
struct Pose {
    position: Vector,
    orientation: Orientation,
}

#[derive(Serialize)]
struct Twist {
    linear: Vector,
    angular: Vector,
}

#[derive(Serialize)]
struct Odom {
    header: Header,
    pose: Pose,
    twist: Twist,
}

pub(crate) fn encode_odom(
    stamp: f64,
    seq: u64,
    position: [f64; 3],
    orientation: [f64; 4],
    linear: [f64; 3],
    angular: [f64; 3],
) -> Result<Vec<u8>, String> {
    if position
        .iter()
        .chain(&orientation)
        .chain(&linear)
        .chain(&angular)
        .any(|x| !x.is_finite())
    {
        return Err("cannot publish nonfinite odometry".into());
    }
    let [x, y, z, w] = orientation;
    serde_json::to_vec(&Odom {
        header: Header {
            timestamp: stamp,
            seq,
            frame_id: "odom",
            child_frame_id: "base_footprint",
        },
        pose: Pose {
            position: position.into(),
            orientation: Orientation { x, y, z, w },
        },
        twist: Twist {
            linear: linear.into(),
            angular: angular.into(),
        },
    })
    .map_err(|e| format!("cannot serialize odometry: {e}"))
}

pub(crate) fn encode_xyzi(stamp: f64, points: &[[f32; 4]]) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(12 + 16 * points.len());
    bytes.extend(stamp.to_le_bytes());
    bytes.extend((points.len() as u32).to_le_bytes());
    for &point in points {
        for coordinate in point {
            bytes.extend(coordinate.to_le_bytes());
        }
    }
    bytes
}

#[cfg(test)]
mod tests {
    use super::*;

    fn xyzitrr_fixture(stamp: f64, times: &[f32]) -> Vec<u8> {
        let mut packet = b"FLIO\x01\x00\x01\x03\x28\x00\x18\x00\x07\x00\x00\x00".to_vec();
        packet.extend(stamp.to_le_bytes());
        packet.extend((times.len() as u32).to_le_bytes());
        packet.extend((24 * times.len() as u32).to_le_bytes());
        packet.extend([3, 0, 0, 0, 0, 0, 0, 0]);
        for &time in times {
            for v in [1.0_f32, 2.0, 3.0, 4.0, time] {
                packet.extend(v.to_le_bytes());
            }
            packet.extend([0_u8; 4]);
        }
        packet
    }

    #[test]
    fn xyzitrr_rebases_signed_point_times_and_keeps_the_absolute_scan_end() {
        let packet = xyzitrr_fixture(100.0, &[0.08, -0.0002, 0.0]);
        let cfg = Config::from_json(br#"{"point_format":"XYZITRR"}"#).unwrap();
        let DecodedCloud {
            cloud: CloudInput::Xyzitrr(scan),
            end,
            ..
        } = decode_cloud(&packet, &cfg, None).unwrap()
        else {
            panic!("wrong decoded message");
        };
        assert!((scan.stamp - 99.9998).abs() < 1e-11);
        assert!((end - 100.08).abs() < 2e-9);
        assert_eq!(scan.points[0].time, 0.0);
        assert!((scan.points[1].time - 0.0002).abs() < 1e-10);
        assert!((scan.points[2].time - 0.0802).abs() < 1e-8);
    }

    #[test]
    fn xyzitrr_clips_overlap_and_rebases_offsets_from_previous_end() {
        let packet = xyzitrr_fixture(1.1, &[0.05, -0.05, -0.0002, 0.0, 0.025]);
        let cfg = Config::from_json(br#"{"point_format":"XYZITRR"}"#).unwrap();
        let DecodedCloud {
            cloud: CloudInput::Xyzitrr(scan),
            raw_begin,
            end,
        } = decode_cloud(&packet, &cfg, Some(1.1)).unwrap()
        else {
            panic!("wrong decoded message");
        };
        assert!((raw_begin - 1.05).abs() < 2e-9);
        assert_eq!(scan.stamp, 1.1);
        assert!((end - 1.15).abs() < 2e-9);
        assert_eq!(
            scan.points.iter().map(|p| p.time).collect::<Vec<_>>(),
            [0.0, 0.025, 0.05]
        );
    }

    #[test]
    fn mid360_clips_overlap_using_unsigned_nanosecond_offsets() {
        let mut packet = vec![0_u8; 8];
        packet.extend(1.05_f64.to_le_bytes());
        packet.extend([1, 0, 0, 0]);
        for offset in [100_000_000_u32, 0, 49_999_999, 50_000_000, 75_000_000] {
            for value in [1.0_f32, 2.0, 3.0, 4.0] {
                packet.extend(value.to_le_bytes());
            }
            packet.extend(offset.to_le_bytes());
            packet.extend([0x10, 0, 0, 0]);
        }
        let cfg = Config::from_json(b"{}").unwrap();
        let DecodedCloud {
            cloud: CloudInput::Mid360(scan),
            raw_begin,
            end,
        } = decode_cloud(&packet, &cfg, Some(1.1)).unwrap()
        else {
            panic!("wrong decoded message");
        };
        assert_eq!(raw_begin, 1.05);
        assert_eq!(scan.stamp, 1.1);
        assert!((end - 1.15).abs() < 1e-12);
        assert_eq!(
            scan.points
                .iter()
                .map(|p| p.offset_time)
                .collect::<Vec<_>>(),
            [0, 25_000_000, 50_000_000]
        );
    }

    #[test]
    fn imu_conversion_and_time_offset_follow_the_declared_units() {
        let input = br#"{
            "header":{"timestamp":1048576.25,"seq":7,"frame_id":"imu"},
            "linear_acceleration":{"x":1,"y":-0.5,"z":-2},
            "angular_velocity":{"x":0.25,"y":-0.125,"z":0.5}
        }"#;
        let g = Config::from_json(br#"{"imu_accel_unit":"g","imu_time_offset_s":0.125}"#).unwrap();
        let metric =
            Config::from_json(br#"{"imu_accel_unit":"mps2","imu_time_offset_s":-0.125}"#).unwrap();
        let converted = decode_imu(input, &g).unwrap();
        let unchanged = decode_imu(input, &metric).unwrap();
        assert_eq!(converted.stamp, 1048576.375);
        assert_eq!(unchanged.stamp, 1048576.125);
        assert_eq!(converted.acc, [9.81, -4.905, -19.62]);
        assert_eq!(unchanged.acc, [1.0, -0.5, -2.0]);
        assert_eq!(converted.gyr, [0.25, -0.125, 0.5]);
    }
}
