//! Single-threaded Dora C API runtime. All SDK pointers are confined to this module.

use fast_lio_dora::{Engine, Frame};
use std::ffi::{c_char, c_int, c_void};
use std::io::Read;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::ptr::{self, NonNull};
use std::slice;

type ReadInput = unsafe extern "C" fn(*mut c_void, *mut *mut c_char, *mut usize);

unsafe extern "C" {
    fn init_dora_context_from_env() -> *mut c_void;
    fn free_dora_context(context: *mut c_void);
    fn dora_next_event(context: *mut c_void) -> *mut c_void;
    fn free_dora_event(event: *mut c_void);
    fn read_dora_event_type(event: *mut c_void) -> c_int;
    fn read_dora_input_id(event: *mut c_void, out: *mut *mut c_char, len: *mut usize);
    fn read_dora_input_data(event: *mut c_void, out: *mut *mut c_char, len: *mut usize);
    fn dora_send_output(
        context: *mut c_void,
        id: *const c_char,
        id_len: usize,
        data: *const c_char,
        data_len: usize,
    ) -> c_int;
}

const STOP: c_int = 0;
const INPUT: c_int = 1;
const INPUT_CLOSED: c_int = 2;
const ERROR: c_int = 3;
// Bound the slice and allocation before reading any bytes from the SDK.
const MAX_ID_BYTES: usize = 256;
const MAX_DATA_BYTES: usize = 64 * 1024 * 1024;

// A token identifies one local odometry origin. Random bytes avoid collisions
// across crash-restarts without a writable state file or wall-clock assumptions.
fn new_odom_session() -> Result<String, String> {
    let mut bytes = [0u8; 16];
    std::fs::File::open("/dev/urandom")
        .and_then(|mut random| random.read_exact(&mut bytes))
        .map_err(|e| format!("cannot create odometry session: {e}"))?;
    Ok(bytes.iter().map(|byte| format!("{byte:02x}")).collect())
}

struct Context(NonNull<c_void>, String);

impl Context {
    fn start() -> Result<Self, String> {
        let session = new_odom_session()?;
        // SAFETY: The SDK creates a new, exclusively owned context.
        NonNull::new(unsafe { init_dora_context_from_env() })
            .map(|pointer| Self(pointer, session))
            .ok_or_else(|| "failed to initialize Dora context".into())
    }

    fn next(&mut self) -> Result<Event, String> {
        // SAFETY: The live context is accessed by this thread only. Each non-null
        // event is independently owned and freed once by Event.
        NonNull::new(unsafe { dora_next_event(self.0.as_ptr()) })
            .map(Event)
            .ok_or_else(|| "Dora event stream ended before Stop".into())
    }

    fn send_frame(&mut self, frame: Frame) -> Result<(), String> {
        // This optional legacy /1 field is added at the process boundary. The
        // estimator library remains independent of Dora process lifetimes.
        let mut odom: std::collections::BTreeMap<String, Box<serde_json::value::RawValue>> =
            serde_json::from_slice(&frame.odom)
                .map_err(|e| format!("cannot tag odometry session: {e}"))?;
        // Retain raw JSON values so tagging cannot round the scan timestamp or
        // change the estimator's numeric output during a parse/encode roundtrip.
        let session = serde_json::value::to_raw_value(&self.1)
            .map_err(|e| format!("cannot encode odometry session: {e}"))?;
        odom.insert("odom_session".into(), session);
        // XYZI/v1 has no session field. Let loc_refine verify an early cloud
        // against this exact frame before retaining it across a restart.
        let checksum = frame
            .cloud_body
            .iter()
            .fold(0xcbf29ce484222325_u64, |h, &b| {
                (h ^ u64::from(b)).wrapping_mul(0x100000001b3)
            });
        odom.insert(
            "cloud_body_fnv1a64".into(),
            serde_json::value::to_raw_value(&checksum)
                .map_err(|e| format!("cannot encode body cloud checksum: {e}"))?,
        );
        let odom = serde_json::to_vec(&odom)
            .map_err(|e| format!("cannot serialize odometry session: {e}"))?;
        for (id, bytes) in [
            ("odom", odom),
            ("cloud_body", frame.cloud_body),
            ("cloud_world", frame.cloud_world),
        ] {
            // SAFETY: Only this thread accesses the live context. Both buffers
            // remain readable across the SDK call, which copies the output.
            let status = unsafe {
                dora_send_output(
                    self.0.as_ptr(),
                    id.as_ptr().cast(),
                    id.len(),
                    bytes.as_ptr().cast(),
                    bytes.len(),
                )
            };
            if status != 0 {
                return Err(format!("failed to send {id} (Dora status {status})"));
            }
        }
        Ok(())
    }
}

impl Drop for Context {
    fn drop(&mut self) {
        // SAFETY: This is the sole owner, and no call may access the context after Drop.
        unsafe { free_dora_context(self.0.as_ptr()) };
    }
}

struct Event(NonNull<c_void>);

enum InputPort {
    PointCloud,
    Imu,
}

enum Message {
    Stop,
    Input(InputPort, Vec<u8>),
}

impl Event {
    fn bytes(&self, read: ReadInput, limit: usize, field: &str) -> Result<Vec<u8>, String> {
        let mut data = ptr::null_mut();
        let mut len = 0;
        // SAFETY: Both out parameters are distinct and writable. The live event
        // outlasts the returned buffer below.
        unsafe { read(self.0.as_ptr(), &mut data, &mut len) };
        if data.is_null() || len == 0 || len > limit {
            return Err(format!("invalid Dora {field} (length {len})"));
        }
        // SAFETY: The SDK guarantees the bytes are valid for the live event.
        // The checked length fits in isize and the allocation is copied here.
        Ok(unsafe { slice::from_raw_parts(data.cast::<u8>(), len) }.to_vec())
    }

    fn into_message(self) -> Result<Message, String> {
        // SAFETY: The SDK reads the type of a live event.
        let kind = unsafe { read_dora_event_type(self.0.as_ptr()) };
        match kind {
            STOP => Ok(Message::Stop),
            INPUT => {
                let id = self.bytes(read_dora_input_id, MAX_ID_BYTES, "input ID")?;
                let id = std::str::from_utf8(&id)
                    .map_err(|_| "invalid Dora input ID (expected UTF-8)")?;
                let port = match id {
                    "pointcloud" => InputPort::PointCloud,
                    "imu" => InputPort::Imu,
                    _ => return Err(format!("unexpected Dora input {id:?}")),
                };
                let bytes = self.bytes(read_dora_input_data, MAX_DATA_BYTES, "input data")?;
                Ok(Message::Input(port, bytes))
            }
            INPUT_CLOSED => Err("Dora input closed before Stop".into()),
            ERROR => Err("received Dora error event".into()),
            _ => Err(format!("received unknown Dora event type {kind}")),
        }
    }
}

impl Drop for Event {
    fn drop(&mut self) {
        // SAFETY: This event uniquely owns the pointer. No borrowed SDK data
        // escapes Event, including on error paths.
        unsafe { free_dora_event(self.0.as_ptr()) };
    }
}

pub fn run(engine: Engine) -> Result<(), String> {
    run_with_recovery(engine, run_loop)
}

fn run_with_recovery(
    mut engine: Engine,
    process: impl FnOnce(&mut Engine) -> Result<(), String>,
) -> Result<(), String> {
    // After an unwind, never resume the estimator. Only the separately
    // accumulated map is used, after any older checkpoint has finished.
    let result = catch_unwind(AssertUnwindSafe(|| process(&mut engine))).unwrap_or_else(|panic| {
        let reason = panic
            .downcast_ref::<&str>()
            .copied()
            .or_else(|| panic.downcast_ref::<String>().map(String::as_str))
            .unwrap_or("unknown cause");
        Err(format!("FAST-LIO runtime panicked: {reason}"))
    });
    match result {
        Ok(()) => Ok(()),
        Err(error) => match engine.save_recovery_map() {
            Ok(Some(path)) => Err(format!(
                "{error}; recovered incomplete map at {}",
                path.display()
            )),
            Ok(None) => Err(error),
            Err(recovery_error) => Err(format!(
                "{error}; incomplete map recovery failed: {recovery_error}"
            )),
        },
    }
}

fn run_loop(engine: &mut Engine) -> Result<(), String> {
    let mut context = Context::start()?;
    loop {
        let frames = match context.next()?.into_message()? {
            Message::Stop => {
                if let Some(path) = engine.save_map()? {
                    if path.ends_with("map.partial.pcd") {
                        eprintln!(
                            "fast_lio_dora_node: saved incomplete map only at {}, map.pcd was not updated",
                            path.display()
                        );
                    } else {
                        eprintln!("fast_lio_dora_node: saved {}", path.display());
                    }
                }
                return Ok(());
            }
            Message::Input(InputPort::PointCloud, data) => engine
                .input_cloud(&data)
                .map_err(|e| format!("invalid pointcloud input: {e}"))?,
            Message::Input(InputPort::Imu, data) => engine
                .input_imu(&data)
                .map_err(|e| format!("invalid imu input: {e}"))?,
        };
        for frame in frames {
            context.send_frame(frame)?;
        }
    }
}

#[cfg(all(test, panic = "unwind"))]
#[test]
fn panic_exits_through_the_mapping_recovery_path() {
    let mut config = fast_lio_dora::Config::default();
    config.apply_mapping_env("/unused", "0,0,0").unwrap();
    let result = run_with_recovery(Engine::new(config).unwrap(), |_| panic!("P/R singular"));
    let error = result.unwrap_err();
    assert!(
        error.contains("P/R singular") && error.contains("no map points"),
        "{error}"
    );
}
