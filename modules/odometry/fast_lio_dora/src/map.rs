use std::{
    collections::BTreeMap,
    fs::{self, OpenOptions},
    io::{self, BufWriter, Write},
    path::{Path, PathBuf},
    sync::atomic::{AtomicU64, Ordering},
};

#[derive(Default)]
pub(crate) struct VoxelMap {
    points: BTreeMap<[i64; 3], [f32; 4]>,
}

impl VoxelMap {
    pub(crate) fn insert(&mut self, points: &[[f32; 4]], voxel_size: f64) -> Result<(), String> {
        for &point in points {
            let mut cell = [0; 3];
            for (axis, &coordinate) in point[..3].iter().enumerate() {
                let index = (f64::from(coordinate) / voxel_size).floor();
                if !(i64::MIN as f64..i64::MAX as f64).contains(&index) {
                    return Err("map point outside the voxel coordinate range".into());
                }
                cell[axis] = index as i64;
            }
            self.points.entry(cell).or_insert(point);
        }
        Ok(())
    }

    pub(crate) fn save(&self, directory: &Path) -> Result<PathBuf, String> {
        if self.points.is_empty() {
            return Err("no map points collected from successfully processed scans".into());
        }
        self.write_pcd(directory)
            .map_err(|error| format!("cannot save map in {}: {error}", directory.display()))
    }

    fn write_pcd(&self, directory: &Path) -> io::Result<PathBuf> {
        static TEMP_SEQUENCE: AtomicU64 = AtomicU64::new(0);

        fs::create_dir_all(directory)?;
        let destination = directory.join("map.pcd");
        let (temporary, file) = loop {
            let seq = TEMP_SEQUENCE.fetch_add(1, Ordering::Relaxed);
            let path = directory.join(format!(".map.pcd.{}.{seq}.tmp", std::process::id()));
            match OpenOptions::new().write(true).create_new(true).open(&path) {
                Ok(file) => break (path, file),
                Err(error) if error.kind() == io::ErrorKind::AlreadyExists => continue,
                Err(error) => return Err(error),
            }
        };
        let result = (|| {
            let mut writer = BufWriter::new(file);
            let count = self.points.len();
            writeln!(
                writer,
                "VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {count}\nDATA ascii"
            )?;
            for &[x, y, z, intensity] in self.points.values() {
                writeln!(writer, "{x} {y} {z} {intensity}")?;
            }
            writer.flush()?;
            writer.get_ref().sync_all()?;
            drop(writer);
            fs::rename(&temporary, &destination)
        })();
        if result.is_err() {
            let _ = fs::remove_file(&temporary);
        }
        result.map(|()| destination)
    }
}
