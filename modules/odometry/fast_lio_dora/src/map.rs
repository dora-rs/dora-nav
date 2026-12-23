use std::{
    cell::RefCell,
    collections::{BTreeMap, BTreeSet, VecDeque},
    fs::{self, OpenOptions},
    io::{self, BufWriter, Write},
    path::{Path, PathBuf},
    sync::{
        Arc, Mutex,
        atomic::{AtomicU64, Ordering},
    },
    thread::{self, JoinHandle},
};

#[derive(Default)]
pub(crate) struct VoxelMap {
    cells: BTreeSet<[i64; 3]>,
    snapshot: Snapshot,
    truncated: bool,
    writer: RefCell<Option<JoinHandle<Option<PathBuf>>>>,
    frozen_checkpoint: RefCell<Option<PathBuf>>,
}

// Appending a scan never changes an earlier point. A checkpoint shares sealed
// blocks with the live map and copies at most one 64 KiB tail on the next insert.
const BLOCK_POINTS: usize = 4096;
#[derive(Clone, Default)]
struct Snapshot {
    blocks: Vec<Arc<Vec<[f32; 4]>>>,
    count: usize,
    // A retry (including Stop or error recovery) inherits unsynced parent links.
    pending_directory_syncs: Arc<Mutex<VecDeque<PathBuf>>>,
}

impl Snapshot {
    fn push(&mut self, point: [f32; 4]) {
        if self.blocks.last().is_none_or(|b| b.len() == BLOCK_POINTS) {
            self.blocks.push(Arc::new(Vec::with_capacity(BLOCK_POINTS)));
        }
        Arc::make_mut(self.blocks.last_mut().unwrap()).push(point);
        self.count += 1;
    }

    fn points(&self) -> impl Iterator<Item = &[f32; 4]> {
        self.blocks.iter().flat_map(|block| block.iter())
    }
}

impl Drop for VoxelMap {
    fn drop(&mut self) {
        self.finish_checkpoint();
    }
}

impl VoxelMap {
    pub(crate) fn insert(
        &mut self,
        points: &[[f32; 4]],
        voxel_size: f64,
        max_voxels: usize,
    ) -> Result<(), String> {
        if !voxel_size.is_finite() || voxel_size <= 0.0 {
            return Err("map voxel size must be finite and positive".into());
        }
        if max_voxels == 0 || self.cells.len() > max_voxels {
            return Err("map voxel limit must be positive and cover the existing map".into());
        }
        // Validate the entire scan before changing either the index or snapshot.
        let mut additions = BTreeMap::new();
        let remaining = max_voxels - self.cells.len();
        let mut truncated = self.truncated;
        for &point in points {
            if point.iter().any(|value| !value.is_finite()) {
                return Err("map point must contain finite XYZI values".into());
            }
            let mut cell = [0; 3];
            for (axis, &coordinate) in point[..3].iter().enumerate() {
                let index = (f64::from(coordinate) / voxel_size).floor();
                // The upper endpoint rounds to 2^63 as f64, which must stay
                // exclusive; -2^63 is exactly representable and valid.
                if !(i64::MIN as f64..i64::MAX as f64).contains(&index) {
                    return Err("map point outside the voxel coordinate range".into());
                }
                cell[axis] = index as i64;
            }
            if !truncated && !self.cells.contains(&cell) && !additions.contains_key(&cell) {
                if additions.len() == remaining {
                    truncated = true;
                } else {
                    additions.insert(cell, point);
                }
            }
        }
        for (cell, point) in additions {
            self.cells.insert(cell);
            self.snapshot.push(point);
        }
        if truncated && !self.truncated {
            self.truncated = true;
            eprintln!(
                "fast_lio_dora_node: map voxel limit reached ({max_voxels}), continuing odometry without adding voxels. Only map.partial.pcd will be saved. Increase max_map_voxels or map_voxel_size for the next run."
            );
        }
        Ok(())
    }

    pub(crate) fn checkpoint(&mut self, directory: &Path) {
        // Never queue snapshots behind a slow disk or wait on a busy writer.
        if self
            .writer
            .get_mut()
            .as_ref()
            .is_some_and(|w| !w.is_finished())
        {
            return;
        }
        self.finish_checkpoint();
        if self.frozen_checkpoint.get_mut().as_deref() == Some(directory) {
            return;
        }
        let frozen = self.truncated;
        let snapshot = self.snapshot.clone();
        let directory = directory.to_owned();
        match thread::Builder::new()
            .name("fast-lio-pcd".into())
            .spawn(move || snapshot.write_checkpoint(directory, frozen))
        {
            Ok(worker) => *self.writer.get_mut() = Some(worker),
            Err(error) => eprintln!(
                "fast_lio_dora_node: cannot start checkpoint, will retry next interval: {error}"
            ),
        }
    }

    fn finish_checkpoint(&self) {
        if let Some(writer) = self.writer.take() {
            match writer.join() {
                Ok(saved) => *self.frozen_checkpoint.borrow_mut() = saved,
                Err(_) => eprintln!("fast_lio_dora_node: checkpoint worker panicked"),
            }
        }
    }

    pub(crate) fn save(&self, directory: &Path) -> Result<PathBuf, String> {
        self.save_with_sync(directory, self.truncated, sync_directory)
    }

    pub(crate) fn save_partial(&self, directory: &Path) -> Result<PathBuf, String> {
        self.save_with_sync(directory, true, sync_directory)
    }

    fn save_with_sync(
        &self,
        directory: &Path,
        partial: bool,
        sync_directory: impl FnMut(&Path) -> io::Result<()>,
    ) -> Result<PathBuf, String> {
        // Stop and recovery must not race a rename from an older checkpoint.
        self.finish_checkpoint();
        self.snapshot
            .save_with_sync(directory, partial, sync_directory)
    }
}

impl Snapshot {
    // A failed write leaves the next periodic attempt enabled. Only a
    // completed write of a frozen map can be reused in this directory.
    fn write_checkpoint(self, directory: PathBuf, frozen: bool) -> Option<PathBuf> {
        match self.save_with_sync(&directory, true, sync_directory) {
            Ok(path) => {
                eprintln!(
                    "fast_lio_dora_node: checkpointed incomplete map {}",
                    path.display()
                );
                frozen.then_some(directory)
            }
            Err(error) => {
                eprintln!(
                    "fast_lio_dora_node: checkpoint failed, will retry next interval: {error}"
                );
                None
            }
        }
    }

    fn save_with_sync(
        &self,
        directory: &Path,
        partial: bool,
        mut sync_directory: impl FnMut(&Path) -> io::Result<()>,
    ) -> Result<PathBuf, String> {
        if self.count == 0 {
            return Err("no map points collected from successfully processed scans".into());
        }
        let filename = if partial {
            "map.partial.pcd"
        } else {
            "map.pcd"
        };
        self.write_pcd(directory, filename, partial, &mut sync_directory)
            .map_err(|error| {
                format!(
                    "cannot save map at {}: {error}",
                    directory.join(filename).display()
                )
            })
    }

    fn write_pcd(
        &self,
        directory: &Path,
        filename: &str,
        partial: bool,
        sync_directory: &mut impl FnMut(&Path) -> io::Result<()>,
    ) -> io::Result<PathBuf> {
        static TEMP_SEQUENCE: AtomicU64 = AtomicU64::new(0);

        create_synced_directory(directory, &self.pending_directory_syncs, sync_directory)?;
        let destination = directory.join(filename);
        let (temporary, file) = loop {
            let seq = TEMP_SEQUENCE.fetch_add(1, Ordering::Relaxed);
            let path = directory.join(format!(".{filename}.{}.{seq}.tmp", std::process::id()));
            match OpenOptions::new().write(true).create_new(true).open(&path) {
                Ok(file) => break (path, file),
                Err(error) if error.kind() == io::ErrorKind::AlreadyExists => continue,
                Err(error) => return Err(error),
            }
        };
        let result = (|| {
            let mut writer = BufWriter::new(file);
            if partial {
                writeln!(
                    writer,
                    "# incomplete partial map; collected scans only, not a finished mapping run"
                )?;
            }
            let count = self.count;
            let encoding = if partial { "binary" } else { "ascii" };
            writeln!(
                writer,
                "VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {count}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {count}\nDATA {encoding}"
            )?;
            if partial {
                // Stream fixed-size standard PCD XYZI records. Checkpoints stay
                // bounded to the writer buffer rather than copying the map.
                for point in self.points() {
                    let mut record = [0_u8; 16];
                    for (field, value) in record.chunks_exact_mut(4).zip(point) {
                        field.copy_from_slice(&value.to_le_bytes());
                    }
                    writer.write_all(&record)?;
                }
            } else {
                for &[x, y, z, intensity] in self.points() {
                    writeln!(writer, "{x} {y} {z} {intensity}")?;
                }
            }
            writer.flush()?;
            writer.get_ref().sync_all()?;
            drop(writer);
            fs::rename(&temporary, &destination)?;
            sync_directory(directory).map_err(|error| {
                io::Error::new(
                    error.kind(),
                    format!(
                        "{} was replaced, but durability unconfirmed: cannot sync directory {}: {error}",
                        destination.display(),
                        directory.display(),
                    ),
                )
            })
        })();
        if result.is_err() {
            let _ = fs::remove_file(&temporary);
        }
        result.map(|()| destination)
    }
}

fn sync_directory(directory: &Path) -> io::Result<()> {
    fs::File::open(directory)?.sync_all()
}

fn create_synced_directory(
    directory: &Path,
    pending_directory_syncs: &Mutex<VecDeque<PathBuf>>,
    sync_directory: &mut impl FnMut(&Path) -> io::Result<()>,
) -> io::Result<()> {
    if directory.as_os_str().is_empty() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "empty map output directory",
        ));
    }
    let mut pending = pending_directory_syncs
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    let mut missing = Vec::new();
    let mut ancestor = directory;
    loop {
        match fs::metadata(ancestor) {
            Ok(metadata) if metadata.is_dir() => break,
            Ok(_) => {
                return Err(io::Error::new(
                    io::ErrorKind::NotADirectory,
                    "map output path contains a file",
                ));
            }
            Err(error) if error.kind() == io::ErrorKind::NotFound => {
                missing.push(ancestor.to_path_buf());
                ancestor = ancestor
                    .parent()
                    .filter(|p| !p.as_os_str().is_empty())
                    .unwrap_or(Path::new("."));
            }
            Err(error) => return Err(error),
        }
    }
    // Remember the whole chain before creating anything. A failed create/sync
    // may leave directories visible whose parent links are not yet durable.
    // Register new leaves before retained ancestors, and keep older obligations.
    if !missing.is_empty() {
        let mut required = VecDeque::from(missing);
        required.push_back(ancestor.to_path_buf());
        for path in pending.drain(..) {
            if !required.contains(&path) {
                required.push_back(path);
            }
        }
        *pending = required;
    }
    fs::create_dir_all(directory)?;
    // Only successful syncs retire obligations. Recovery retries must replay
    // the failed path and all unconfirmed parents even if they now exist.
    while let Some(path) = pending.front() {
        sync_directory(path)?;
        pending.pop_front();
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Directory(PathBuf);

    impl Directory {
        fn new() -> Self {
            static SEQUENCE: AtomicU64 = AtomicU64::new(0);
            let path = std::env::temp_dir().join(format!(
                "fast-lio-map-test-{}-{}",
                std::process::id(),
                SEQUENCE.fetch_add(1, Ordering::Relaxed),
            ));
            fs::create_dir(&path).unwrap();
            Self(path)
        }
    }

    impl Drop for Directory {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn populated() -> VoxelMap {
        let mut map = VoxelMap::default();
        map.insert(&[[1.0, 2.0, 3.0, 7.0]], 1.0, 8).unwrap();
        map
    }

    fn no_temporary_files(directory: &Path) {
        for entry in fs::read_dir(directory).unwrap() {
            let name = entry.unwrap().file_name();
            assert!(!name.to_string_lossy().ends_with(".tmp"), "{name:?}");
        }
    }

    // Read only the text header as UTF-8; binary point bytes need not be UTF-8.
    pub(super) fn read_partial(path: &Path) -> (String, Vec<[f32; 4]>) {
        let bytes = fs::read(path).unwrap();
        let marker = b"DATA binary\n";
        let split = bytes
            .windows(marker.len())
            .position(|v| v == marker)
            .expect("checkpoint must use standard PCD binary records")
            + marker.len();
        let header = std::str::from_utf8(&bytes[..split]).unwrap().to_owned();
        assert!(header.contains("incomplete partial"));
        assert!(
            header.contains("FIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n")
        );
        let count: usize = header
            .lines()
            .find_map(|v| v.strip_prefix("POINTS "))
            .unwrap()
            .parse()
            .unwrap();
        assert_eq!(bytes.len() - split, count * 16);
        let points = bytes[split..]
            .chunks_exact(16)
            .map(|record| {
                std::array::from_fn(|i| {
                    f32::from_le_bytes(record[i * 4..i * 4 + 4].try_into().unwrap())
                })
            })
            .collect();
        (header, points)
    }

    #[test]
    fn binary_partial_preserves_exact_little_endian_finite_xyzi() {
        let directory = Directory::new();
        let mut map = VoxelMap::default();
        let points = [
            [-1.5, 2.25, -3.75, 128.5],
            [0.0, -0.0, 0.03125, f32::MIN_POSITIVE],
            [1.5, 2.25, 3.75, 7.125],
        ];
        map.insert(&points, 0.1, 3).unwrap();
        let path = map.save_partial(&directory.0).unwrap();
        let (_, actual) = read_partial(&path);
        assert_eq!(actual.len(), 3);
        for (actual, expected) in actual.iter().zip(points) {
            assert!(actual.iter().all(|v| v.is_finite()));
            assert_eq!(actual.map(f32::to_bits), expected.map(f32::to_bits));
        }
        let bytes = fs::read(&path).unwrap();
        assert_eq!(
            &bytes[bytes.len() - 48..bytes.len() - 32],
            &[
                0x00, 0x00, 0xc0, 0xbf, 0x00, 0x00, 0x10, 0x40, 0x00, 0x00, 0x70, 0xc0, 0x00, 0x80,
                0x00, 0x43,
            ]
        );
        assert!(!directory.0.join("map.pcd").exists());
        no_temporary_files(&directory.0);
    }

    #[test]
    fn cap_accepts_exact_count_and_duplicate_only_batches() {
        let mut map = VoxelMap::default();
        map.insert(&[[0.1, 0.2, 0.3, 1.0], [1.1, 0.2, 0.3, 2.0]], 1.0, 2)
            .unwrap();
        map.insert(&[[0.7, 0.8, 0.9, 99.0], [1.8, 0.1, 0.5, 99.0]], 1.0, 2)
            .unwrap();
        assert_eq!(map.cells.len(), 2);
        assert_eq!(map.snapshot.points().next().unwrap(), &[0.1, 0.2, 0.3, 1.0]);
    }

    #[test]
    fn over_cap_batch_fills_budget_and_only_writes_a_partial_map() {
        let directory = Directory::new();
        let mut map = populated();
        map.insert(&[[4.0, 2.0, 3.0, 4.0], [5.0, 2.0, 3.0, 5.0]], 1.0, 2)
            .unwrap();
        let path = map.save(&directory.0).unwrap();
        assert_eq!(path, directory.0.join("map.partial.pcd"));
        assert_eq!(read_partial(&path).1.len(), 2);
        assert!(!directory.0.join("map.pcd").exists());
        assert!(map.insert(&[[f32::NAN; 4]], 1.0, 2).is_err());
    }

    #[test]
    fn frozen_map_retries_failure_but_does_not_rewrite_a_saved_checkpoint() {
        let directory = Directory::new();
        let path = directory.0.join("map.partial.pcd");
        let mut map = populated();
        map.insert(&[[4., 2., 3., 4.]], 1., 1).unwrap();
        assert!(map.truncated);
        fs::create_dir(&path).unwrap();
        map.checkpoint(&directory.0);
        map.finish_checkpoint();
        fs::remove_dir(&path).unwrap();
        map.checkpoint(&directory.0);
        map.finish_checkpoint();
        assert_eq!(read_partial(&path).1.len(), 1);
        map.checkpoint(&directory.0);
        assert!(map.writer.borrow().is_none());
        let other = Directory::new();
        map.checkpoint(&other.0);
        map.finish_checkpoint();
        assert_eq!(read_partial(&other.0.join("map.partial.pcd")).1.len(), 1);
    }

    #[test]
    fn busy_checkpoint_never_waits_or_overwrites_newer_recovery() {
        let directory = Directory::new();
        let mut map = populated();
        // Hold the directory lock so the writer cannot publish until released.
        let syncs = map.snapshot.pending_directory_syncs.clone();
        let locked = syncs.lock().unwrap();
        map.checkpoint(&directory.0);
        let first = map.writer.borrow().as_ref().unwrap().thread().id();
        map.insert(&[[4.0, 2.0, 3.0, 4.0]], 1.0, 2).unwrap();
        map.checkpoint(&directory.0);
        assert_eq!(map.writer.borrow().as_ref().unwrap().thread().id(), first);
        assert!(!directory.0.join("map.partial.pcd").exists());
        drop(locked);
        let path = map.save_partial(&directory.0).unwrap();
        drop(map);
        assert_eq!(read_partial(&path).1.len(), 2);
        no_temporary_files(&directory.0);
    }

    #[test]
    fn checkpoint_is_an_immutable_snapshot_across_block_boundaries() {
        let directory = Directory::new();
        let mut map = VoxelMap::default();
        let batch: Vec<_> = (0..4100).map(|x| [x as f32, 1., 2., 3.]).collect();
        map.insert(&batch, 1., 4200).unwrap();
        map.checkpoint(&directory.0);
        map.insert(&[[4100., 1., 2., 3.]], 1., 4200).unwrap();
        map.save(&directory.0).unwrap();
        assert_eq!(read_partial(&directory.0.join("map.partial.pcd")).1, batch);
        assert!(
            fs::read_to_string(directory.0.join("map.pcd"))
                .unwrap()
                .contains("POINTS 4101\n")
        );
    }

    #[test]
    fn voxel_dedup_counts_new_keys_once_with_negative_floor() {
        let mut map = VoxelMap::default();
        map.insert(
            &[
                [-0.1, 0.1, 0.1, 1.0],
                [-0.8, 0.2, 0.2, 9.0],
                [0.1, 0.1, 0.1, 2.0],
                [0.8, 0.2, 0.2, 8.0],
            ],
            1.0,
            2,
        )
        .unwrap();
        assert_eq!(map.cells.len(), 2);
        assert_eq!(
            map.snapshot.points().next().unwrap(),
            &[-0.1, 0.1, 0.1, 1.0]
        );
        assert_eq!(map.snapshot.points().nth(1).unwrap(), &[0.1, 0.1, 0.1, 2.0]);
    }

    #[test]
    fn out_of_range_batch_does_not_commit_a_valid_prefix() {
        let mut map = populated();
        let before = map.cells.clone();
        assert!(
            map.insert(&[[4.0, 2.0, 3.0, 4.0], [f32::MAX, 0.0, 0.0, 1.0]], 1.0, 8)
                .is_err()
        );
        assert_eq!(map.cells, before);
    }

    #[test]
    fn finite_validation_includes_intensity_and_is_transactional() {
        for invalid in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
            for axis in 0..4 {
                let mut map = populated();
                let before = map.cells.clone();
                let mut bad = [1.1, 2.1, 3.1, 1.0];
                bad[axis] = invalid;
                assert!(
                    map.insert(&[[4.0, 2.0, 3.0, 4.0], bad], 1.0, 8).is_err(),
                    "axis={axis}"
                );
                assert_eq!(map.cells, before);
            }
        }
    }

    #[test]
    fn rejects_invalid_voxel_sizes_without_changing_map() {
        for size in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut map = populated();
            let before = map.cells.clone();
            assert!(
                map.insert(&[[4.0, 2.0, 3.0, 4.0]], size, 8).is_err(),
                "size={size}"
            );
            assert_eq!(map.cells, before);
        }
    }

    #[test]
    fn rejects_zero_cap_without_changing_map() {
        let mut map = VoxelMap::default();
        assert!(map.insert(&[[0.0, 0.0, 0.0, 1.0]], 1.0, 0).is_err());
        assert!(map.cells.is_empty());
    }

    #[test]
    fn partial_and_finished_maps_have_separate_names_and_partial_header() {
        let directory = Directory::new();
        let map = populated();
        let finished = directory.0.join("map.pcd");
        fs::write(&finished, b"previous finished map").unwrap();
        let partial = map.save_partial(&directory.0).unwrap();
        assert_eq!(partial, directory.0.join("map.partial.pcd"));
        assert_eq!(fs::read(&finished).unwrap(), b"previous finished map");
        let checkpoint = fs::read(&partial).unwrap();
        let (header, points) = read_partial(&partial);
        assert!(header.lines().any(|line| line.starts_with('#')
            && line.contains("incomplete")
            && line.contains("partial")));
        assert_eq!(points, vec![[1.0, 2.0, 3.0, 7.0]]);
        assert_eq!(map.save(&directory.0).unwrap(), finished);
        assert_eq!(fs::read(&partial).unwrap(), checkpoint);
        let complete = fs::read_to_string(&finished).unwrap();
        assert!(!complete.contains("incomplete"));
        assert!(complete.contains("FIELDS x y z intensity\n"));
        assert!(complete.contains("POINTS 1\nDATA ascii\n1 2 3 7\n"));
        no_temporary_files(&directory.0);
    }

    #[test]
    fn empty_map_preserves_finished_and_partial_files_without_making_directories() {
        let directory = Directory::new();
        let map = VoxelMap::default();
        fs::write(directory.0.join("map.pcd"), b"old final").unwrap();
        fs::write(directory.0.join("map.partial.pcd"), b"old partial").unwrap();
        assert!(map.save(&directory.0).is_err());
        assert!(map.save_partial(&directory.0).is_err());
        assert_eq!(fs::read(directory.0.join("map.pcd")).unwrap(), b"old final");
        assert_eq!(
            fs::read(directory.0.join("map.partial.pcd")).unwrap(),
            b"old partial"
        );
        let absent = directory.0.join("not-created");
        assert!(map.save(&absent).is_err());
        assert!(!absent.exists());
        no_temporary_files(&directory.0);
    }

    #[test]
    fn save_creates_nested_directories_and_syncs_new_parent_links() {
        let directory = Directory::new();
        let leaf = directory.0.join("new").join("nested");
        let mut synced = Vec::new();
        let result = populated()
            .save_with_sync(&leaf, false, |path| {
                let final_exists = leaf.join("map.pcd").is_file();
                synced.push((path.to_path_buf(), final_exists));
                fs::File::open(path)?.sync_all()
            })
            .unwrap();
        assert!(result.is_file());
        assert!(
            synced.contains(&(leaf.clone(), false)),
            "new directory inode must be synced"
        );
        assert!(
            synced.contains(&(directory.0.join("new"), false)),
            "new nested entry must be synced"
        );
        assert!(
            synced.contains(&(directory.0.clone(), false)),
            "new parent entry must be synced"
        );
        assert_eq!(
            synced.last(),
            Some(&(leaf.clone(), true)),
            "rename must be followed by directory sync"
        );
        no_temporary_files(&leaf);
    }

    #[test]
    fn ancestor_sync_failure_aborts_before_publishing_a_map() {
        let directory = Directory::new();
        let leaf = directory.0.join("new").join("nested");
        let error = populated()
            .save_with_sync(&leaf, false, |_| {
                Err(io::Error::other("injected ancestor sync failure"))
            })
            .expect_err("directory-link sync failure must be surfaced");
        assert!(error.contains("injected ancestor sync failure"), "{error}");
        assert!(!leaf.join("map.pcd").exists());
        no_temporary_files(&leaf);
    }

    #[test]
    fn recovery_retry_replays_unconfirmed_topology_before_publishing_partial() {
        for failed_index in 0..3 {
            let directory = Directory::new();
            let leaf = directory.0.join("new").join("nested");
            let topology = [leaf.clone(), directory.0.join("new"), directory.0.clone()];
            let map = populated();
            let mut first_attempt = Vec::new();
            let error = map
                .save_with_sync(&leaf, false, |path| {
                    first_attempt.push(path.to_path_buf());
                    if first_attempt.len() - 1 == failed_index {
                        return Err(io::Error::other("injected topology sync failure"));
                    }
                    fs::File::open(path)?.sync_all()
                })
                .expect_err("an unconfirmed new directory chain cannot be published");
            assert!(error.contains("injected topology sync failure"), "{error}");
            assert!(!leaf.join("map.pcd").exists());
            assert!(!leaf.join("map.partial.pcd").exists());
            no_temporary_files(&leaf);

            let partial = leaf.join("map.partial.pcd");
            let mut recovery_syncs = Vec::new();
            assert_eq!(
                map.save_with_sync(&leaf, true, |path| {
                    recovery_syncs.push((path.to_path_buf(), partial.exists()));
                    fs::File::open(path)?.sync_all()
                })
                .unwrap(),
                partial
            );
            let mut expected: Vec<_> = topology[failed_index..]
                .iter()
                .map(|path| (path.clone(), false))
                .collect();
            expected.push((leaf.clone(), true));
            assert_eq!(
                recovery_syncs, expected,
                "recovery must confirm every failed/pending ancestor before rename"
            );
            assert!(!leaf.join("map.pcd").exists());
            assert!(read_partial(&partial).0.contains("incomplete partial"));
            no_temporary_files(&leaf);

            let mut subsequent_syncs = Vec::new();
            map.save_with_sync(&leaf, true, |path| {
                subsequent_syncs.push(path.to_path_buf());
                fs::File::open(path)?.sync_all()
            })
            .unwrap();
            assert_eq!(
                subsequent_syncs,
                vec![leaf],
                "confirmed topology must not be synced at every checkpoint"
            );
        }
    }

    #[test]
    fn postrename_sync_failure_reports_unconfirmed_durability_and_cleans_temp() {
        let directory = Directory::new();
        let finished = directory.0.join("map.pcd");
        fs::write(&finished, b"previous map").unwrap();
        let error = populated()
            .save_with_sync(&directory.0, false, |_| {
                Err(io::Error::other("injected final directory sync failure"))
            })
            .expect_err("post-rename sync failure must be surfaced");
        assert!(error.contains("durability unconfirmed"), "{error}");
        assert!(
            error.contains("injected final directory sync failure"),
            "{error}"
        );
        assert!(fs::read_to_string(finished).unwrap().contains("POINTS 1\n"));
        no_temporary_files(&directory.0);
    }

    #[test]
    fn path_failure_preserves_finished_map() {
        let directory = Directory::new();
        let blocked = directory.0.join("not-a-directory");
        fs::write(&blocked, b"blocker").unwrap();
        fs::write(directory.0.join("map.pcd"), b"previous map").unwrap();
        assert!(populated().save(&blocked.join("child")).is_err());
        assert_eq!(fs::read(&blocked).unwrap(), b"blocker");
        assert_eq!(
            fs::read(directory.0.join("map.pcd")).unwrap(),
            b"previous map"
        );
        no_temporary_files(&directory.0);
    }

    #[test]
    fn rename_failure_cleans_temporary_file() {
        let directory = Directory::new();
        let destination = directory.0.join("map.pcd");
        fs::create_dir(&destination).unwrap();
        fs::write(destination.join("keep"), b"keep").unwrap();
        assert!(populated().save(&directory.0).is_err());
        assert_eq!(fs::read(destination.join("keep")).unwrap(), b"keep");
        no_temporary_files(&directory.0);
    }
}

#[cfg(test)]
mod persistence_regressions {
    use super::*;
    fn fixture() -> (PathBuf, VoxelMap) {
        static SEQUENCE: AtomicU64 = AtomicU64::new(0);
        let root = std::env::temp_dir().join(format!(
            "independent-{}-{}",
            std::process::id(),
            SEQUENCE.fetch_add(1, Ordering::Relaxed)
        ));
        fs::create_dir(&root).unwrap();
        let mut map = VoxelMap::default();
        map.insert(&[[1., 2., 3., 4.]], 1., 8).unwrap();
        (root, map)
    }
    #[test]
    fn exact_signed_endpoint_and_subnormal_size_are_transactional() {
        let mut map = VoxelMap::default();
        map.insert(&[[i64::MIN as f32, 0., 0., 1.]], 1., 4).unwrap();
        assert!(map.cells.contains(&[i64::MIN, 0, 0]));
        let before = map.cells.clone();
        assert!(
            map.insert(&[[3., 0., 0., 1.], [i64::MAX as f32, 0., 0., 1.]], 1., 4)
                .is_err()
        );
        assert_eq!(map.cells, before);
        assert!(
            map.insert(&[[0., 0., 0., 1.], [1., 0., 0., 1.]], f64::from_bits(1), 4)
                .is_err()
        );
        assert_eq!(map.cells, before);
    }
    #[test]
    fn repeated_failures_preserve_all_unconfirmed_parent_links() {
        let (root, map) = fixture();
        let middle = root.join("middle");
        let leaf = middle.join("leaf");
        let topology = [leaf.clone(), middle.clone(), root.clone()];
        for failed_at in 0..3 {
            let mut calls = Vec::new();
            assert!(
                map.save_with_sync(&leaf, false, |p| {
                    calls.push(p.to_path_buf());
                    if p == topology[failed_at] {
                        return Err(io::Error::other("retry fault"));
                    }
                    Ok(())
                })
                .is_err()
            );
            assert_eq!(calls, topology[failed_at.saturating_sub(1)..=failed_at]);
            assert!(!leaf.join("map.pcd").exists());
        }
        let mut calls = Vec::new();
        map.save_with_sync(&leaf, true, |p| {
            calls.push(p.to_path_buf());
            Ok(())
        })
        .unwrap();
        assert_eq!(calls, vec![root.clone(), leaf.clone()]);
        assert!(
            map.snapshot
                .pending_directory_syncs
                .lock()
                .unwrap()
                .is_empty()
        );
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn recovery_after_final_postrename_failure_syncs_both_file_entries() {
        let (root, map) = fixture();
        fs::write(root.join("map.pcd"), b"old final").unwrap();
        let error = map
            .save_with_sync(&root, false, |_| Err(io::Error::other("postrename fault")))
            .unwrap_err();
        assert!(error.contains("durability unconfirmed"));
        let final_bytes = fs::read(root.join("map.pcd")).unwrap();
        assert_ne!(final_bytes, b"old final");
        let mut calls = Vec::new();
        map.save_with_sync(&root, true, |p| {
            assert!(root.join("map.pcd").is_file());
            assert!(root.join("map.partial.pcd").is_file());
            calls.push(p.to_path_buf());
            fs::File::open(p)?.sync_all()
        })
        .unwrap();
        assert_eq!(calls, vec![root.clone()]);
        assert_eq!(fs::read(root.join("map.pcd")).unwrap(), final_bytes);
        assert!(
            super::tests::read_partial(&root.join("map.partial.pcd"))
                .0
                .contains("incomplete partial")
        );
        fs::remove_dir_all(root).unwrap();
    }
    #[test]
    fn partial_rename_failure_preserves_full_map_and_retries_cleanly() {
        let (root, map) = fixture();
        fs::write(root.join("map.pcd"), b"old final").unwrap();
        fs::create_dir(root.join("map.partial.pcd")).unwrap();
        fs::write(root.join("map.partial.pcd/keep"), b"keep").unwrap();
        assert!(map.save_partial(&root).is_err());
        assert_eq!(fs::read(root.join("map.pcd")).unwrap(), b"old final");
        assert_eq!(
            fs::read(root.join("map.partial.pcd/keep")).unwrap(),
            b"keep"
        );
        assert!(
            fs::read_dir(&root).unwrap().all(|e| !e
                .unwrap()
                .file_name()
                .to_string_lossy()
                .ends_with(".tmp"))
        );
        fs::remove_dir_all(root.join("map.partial.pcd")).unwrap();
        map.save_partial(&root).unwrap();
        assert_eq!(fs::read(root.join("map.pcd")).unwrap(), b"old final");
        fs::remove_dir_all(root).unwrap();
    }
}
