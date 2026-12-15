use std::collections::VecDeque;

use fast_lio::types::ImuRaw;

use crate::wire::DecodedCloud;

/// Wait for a complete scan/IMU overlap without initializing the estimator.
/// Inputs have already passed the engine's timestamp and payload checks.
pub(crate) struct Startup {
    cloud: Option<DecodedCloud>,
    imus: VecDeque<ImuRaw>,
    max_imus: usize,
}

impl Startup {
    pub(crate) fn new(max_imus: usize) -> Self {
        Self {
            cloud: None,
            imus: VecDeque::new(),
            max_imus,
        }
    }

    pub(crate) fn push_cloud(&mut self, cloud: DecodedCloud) {
        // Before IMU arrives only the newest scan is useful. Once IMU input
        // exists, keep a candidate until take_ready either completes it or
        // discards its missing prefix. A newer scan may arrive just before
        // the IMU that covers the current scan's end.
        if self.imus.is_empty() || self.cloud.is_none() {
            self.cloud = Some(cloud);
        }
    }

    pub(crate) fn push_imu(&mut self, imu: ImuRaw) {
        self.imus.push_back(imu);
        while self.imus.len() > self.max_imus {
            self.imus.pop_front();
        }
    }

    pub(crate) fn take_ready(&mut self) -> Option<(DecodedCloud, VecDeque<ImuRaw>)> {
        let cloud = self.cloud.as_ref()?;
        let first = self.imus.front()?;
        if first.stamp > cloud.raw_begin {
            // Later monotonic IMU input cannot recover this missing prefix.
            self.cloud = None;
            return None;
        }
        // Keep the integration predecessor and every later measurement,
        // including samples beyond the scan end needed by subsequent scans.
        while self
            .imus
            .get(1)
            .is_some_and(|imu| imu.stamp <= cloud.raw_begin)
        {
            self.imus.pop_front();
        }
        if self.imus.back()?.stamp < cloud.end {
            return None;
        }
        Some((self.cloud.take()?, std::mem::take(&mut self.imus)))
    }
}

#[cfg(test)]
mod tests {
    use fast_lio::types::{AviaMsg, StandardMsg, StdPointMsg};

    use super::*;
    use crate::{
        config::Config,
        wire::{self, CloudInput},
    };

    fn cloud(begin: f64, end: f64) -> DecodedCloud {
        DecodedCloud {
            cloud: CloudInput::Mid360(AviaMsg {
                stamp: begin,
                points: vec![],
            }),
            raw_begin: begin,
            end,
        }
    }

    fn imu(stamp: f64) -> ImuRaw {
        ImuRaw {
            stamp,
            acc: [0.0, 0.0, 9.809],
            gyr: [0.01, -0.02, 0.03],
        }
    }

    fn stamps(samples: &VecDeque<ImuRaw>) -> Vec<f64> {
        samples.iter().map(|sample| sample.stamp).collect()
    }

    // Losing either endpoint gate would hand a partial scan to the estimator.
    #[test]
    fn handoff_waits_for_end_and_keeps_the_last_begin_predecessor() {
        let mut startup = Startup::new(16);
        for stamp in [0.8, 0.9, 1.0, 1.04] {
            startup.push_imu(imu(stamp));
        }
        startup.push_cloud(cloud(1.0, 1.1));
        assert!(startup.take_ready().is_none());
        for stamp in [1.1, 1.12] {
            startup.push_imu(imu(stamp));
        }

        let (scan, samples) = startup.take_ready().expect("full scan has IMU coverage");
        assert_eq!(scan.raw_begin, 1.0);
        assert_eq!(scan.end, 1.1);
        assert_eq!(stamps(&samples), [1.0, 1.04, 1.1, 1.12]);
        assert_eq!(samples[0].gyr, [0.01, -0.02, 0.03]);
        assert!(startup.take_ready().is_none(), "handoff consumes its data");
    }

    // Buffering every one-sided scan would reach the old 16-scan fatal limit.
    #[test]
    fn lidar_first_keeps_only_the_latest_of_more_than_seventeen_scans() {
        let mut startup = Startup::new(16);
        for index in 0..24 {
            let begin = 10.0 + f64::from(index) * 0.1;
            startup.push_cloud(cloud(begin, begin + 0.05));
            assert!(startup.take_ready().is_none());
        }
        startup.push_imu(imu(12.29));
        assert!(startup.take_ready().is_none());
        startup.push_imu(imu(12.36));

        let (scan, samples) = startup.take_ready().expect("late IMU covers newest scan");
        assert!((scan.raw_begin - 12.3).abs() < 1e-12);
        assert!((scan.end - 12.35).abs() < 1e-12);
        assert_eq!(stamps(&samples), [12.29, 12.36]);
    }

    // The next scan can arrive before the boundary IMU because their floating
    // timestamps sort slightly differently. Replacing the first candidate on
    // every new scan would then postpone startup forever.
    #[test]
    fn an_imu_boundary_after_the_next_scan_still_hands_off_the_waiting_scan() {
        let mut startup = Startup::new(32);
        startup.push_cloud(cloud(1.0, 1.0999));
        for index in 0..20 {
            startup.push_imu(imu(1.0 + f64::from(index) * 0.005));
            assert!(startup.take_ready().is_none());
        }
        startup.push_cloud(cloud(1.1, 1.1999));
        assert!(startup.take_ready().is_none());
        let after_next_scan = f64::from_bits(1.1_f64.to_bits() + 1);
        assert!(after_next_scan > 1.1);
        startup.push_imu(imu(after_next_scan));

        let (scan, samples) = startup
            .take_ready()
            .expect("the boundary IMU completes the original waiting scan");
        assert_eq!(scan.raw_begin, 1.0);
        assert_eq!(scan.end, 1.0999);
        assert_eq!(samples.len(), 21);
        assert_eq!(samples.front().unwrap().stamp, 1.0);
        assert_eq!(samples.back().unwrap().stamp, after_next_scan);
        assert!(startup.take_ready().is_none());
    }

    // An unbounded IMU history would incorrectly make the evicted old scan ready.
    #[test]
    fn imu_first_rolls_at_the_cap_and_hands_off_a_recent_scan() {
        let mut startup = Startup::new(4);
        for index in 0..20 {
            startup.push_imu(imu(10.0 + f64::from(index) * 0.01));
        }
        startup.push_cloud(cloud(10.15, 10.17));
        assert!(
            startup.take_ready().is_none(),
            "begin sample has left the window"
        );
        startup.push_cloud(cloud(10.175, 10.185));

        let (scan, samples) = startup.take_ready().expect("recent scan is fully covered");
        assert_eq!(scan.raw_begin, 10.175);
        assert_eq!(samples.len(), 3);
        for (actual, expected) in stamps(&samples).into_iter().zip([10.17, 10.18, 10.19]) {
            assert!((actual - expected).abs() < 1e-12);
        }
    }

    // An IMU starting inside a candidate scan cannot cover its missing prefix.
    #[test]
    fn a_missing_begin_discards_the_candidate_before_a_later_handoff() {
        let mut startup = Startup::new(8);
        startup.push_cloud(cloud(10.0, 10.1));
        startup.push_imu(imu(10.05));
        assert!(startup.take_ready().is_none());
        startup.push_imu(imu(10.12));
        assert!(startup.take_ready().is_none());
        startup.push_cloud(cloud(10.13, 10.2));
        startup.push_imu(imu(10.21));

        let (scan, samples) = startup.take_ready().expect("later full scan can start");
        assert_eq!(scan.raw_begin, 10.13);
        assert_eq!(scan.end, 10.2);
        assert_eq!(stamps(&samples), [10.12, 10.21]);
    }

    // Taking a scan older than every retained IMU would initialize at a false time.
    #[test]
    fn a_wholly_old_scan_is_discarded_without_losing_recent_imus() {
        let mut startup = Startup::new(4);
        startup.push_imu(imu(11.0));
        startup.push_imu(imu(11.1));
        startup.push_cloud(cloud(10.0, 10.1));
        assert!(startup.take_ready().is_none());
        startup.push_cloud(cloud(11.0, 11.05));

        let (scan, samples) = startup.take_ready().expect("recent IMUs are retained");
        assert_eq!(scan.raw_begin, 11.0);
        assert_eq!(stamps(&samples), [11.0, 11.1]);
    }

    // Pruning all samples before begin would lose the integration predecessor.
    #[test]
    fn waiting_for_the_end_preserves_exactly_one_earlier_imu() {
        let mut startup = Startup::new(4);
        startup.push_cloud(cloud(20.0, 20.1));
        for index in 0..200 {
            startup.push_imu(imu(18.0 + f64::from(index) * 0.01));
            assert!(startup.take_ready().is_none());
        }
        startup.push_imu(imu(20.11));

        let (_, samples) = startup
            .take_ready()
            .expect("begin predecessor was retained");
        assert_eq!(samples.len(), 2);
        assert!((samples[0].stamp - 19.99).abs() < 1e-12);
        assert_eq!(samples[1].stamp, 20.11);
    }

    fn signed_cloud() -> DecodedCloud {
        let points = [
            StdPointMsg {
                x: 2.0,
                y: 0.0,
                z: 0.5,
                intensity: 1.0,
                time: -0.02,
                ring: 0,
            },
            StdPointMsg {
                x: 2.1,
                y: 0.1,
                z: 0.5,
                intensity: 2.0,
                time: 0.08,
                ring: 1,
            },
        ];
        let mut bytes = b"FLIO\x01\x00\x01\x03\x28\x00\x18\x00\x07\x00\x00\x00".to_vec();
        bytes.extend(20.0f64.to_le_bytes());
        bytes.extend(2u32.to_le_bytes());
        bytes.extend(48u32.to_le_bytes());
        bytes.extend([3, 0, 0, 0, 0, 0, 0, 0]);
        for point in points {
            for value in [point.x, point.y, point.z, point.intensity, point.time] {
                bytes.extend(value.to_le_bytes());
            }
            bytes.extend(point.ring.to_le_bytes());
            bytes.extend([0, 0]);
        }
        let config = Config::from_json(br#"{"point_format":"XYZITRR"}"#).unwrap();
        wire::decode_cloud(&bytes, &config, None).unwrap()
    }

    // Using the XYZITRR header stamp (20.0) instead of raw begin (~19.98)
    // would accept the first partial scan in this test.
    #[test]
    fn signed_offsets_require_coverage_before_the_reference_stamp() {
        let mut startup = Startup::new(4);
        startup.push_cloud(signed_cloud());
        startup.push_imu(imu(19.99));
        startup.push_imu(imu(20.1));
        assert!(
            startup.take_ready().is_none(),
            "header coverage is insufficient"
        );

        let mut startup = Startup::new(4);
        startup.push_imu(imu(19.97));
        startup.push_imu(imu(20.1));
        startup.push_cloud(signed_cloud());
        let (scan, samples) = startup.take_ready().expect("raw begin is fully covered");
        assert!((scan.raw_begin - 19.98).abs() < 1e-8);
        assert!((scan.end - 20.08).abs() < 1e-8);
        assert_eq!(stamps(&samples), [19.97, 20.1]);
        let CloudInput::Xyzitrr(StandardMsg { stamp, points }) = scan.cloud else {
            panic!("wire format must survive handoff");
        };
        assert!((stamp - 19.98).abs() < 1e-8);
        assert_eq!(points.len(), 2);
        assert_eq!(points[0].time, 0.0);
    }
}
