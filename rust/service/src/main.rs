use std::fs;
use std::io::{self, Write, BufWriter};
use std::time::Instant;

#[cfg(target_os = "linux")]
use std::ptr;

use serde::Deserialize;

use ekf_core::ffi::{
    ekf_initialize_with_params, ekf_process_frame, ekf_destroy,
    InterferometerFrameFFI, EKFOutputFFI, AxisFringeDataFFI,
};

#[cfg(target_os = "linux")]
const SHM_SIZE: usize = 64 * 1024 * 1024;
#[cfg(target_os = "linux")]
const RING_BUFFER_CAPACITY: usize = 4096;
#[cfg(target_os = "linux")]
const FRAME_SIZE: usize = std::mem::size_of::<InterferometerFrameFFI>();

#[derive(Deserialize, Clone, Debug)]
#[allow(dead_code)]
struct ServiceConfig {
    pcie: PCIeConfig,
    ekf: EKFConfig,
    service: ServiceParams,
}

#[derive(Deserialize, Clone, Debug)]
#[allow(dead_code)]
struct PCIeConfig {
    vendor_id: u16,
    device_id: u16,
    bar_index: u32,
    bar_size_mb: u32,
    dma_ring_count: u32,
    dma_buffer_mb: u32,
    use_hugepages: bool,
    poll_interval_ns: u32,
    batch_size: u32,
    cpu_affinity: i32,
    sched_priority: i32,
}

#[derive(Deserialize, Clone, Debug)]
struct EKFConfig {
    mass: f64,
    damping: f64,
    vcm_inductance: f64,
    vcm_resistance: f64,
    force_constant: f64,
    moment_inertia_x: f64,
    moment_inertia_y: f64,
    moment_inertia_z: f64,
    angular_damping: f64,
    wavelength_nm: f64,
    lever_arm_x: f64,
    lever_arm_y: f64,
    meas_noise_pos_nm: f64,
    meas_noise_ang_rad: f64,
}

#[derive(Deserialize, Clone, Debug)]
#[allow(dead_code)]
struct ServiceParams {
    shm_name: String,
    output_pipe: String,
    log_level: String,
    max_iterations: u64,
    stats_interval_ms: u64,
}

#[cfg(target_os = "linux")]
struct SharedMemoryReader {
    ptr: *mut u8,
    size: usize,
    fd: i32,
    head_offset: usize,
    tail_offset: usize,
}

#[cfg(target_os = "linux")]
unsafe impl Send for SharedMemoryReader {}
#[cfg(target_os = "linux")]
unsafe impl Sync for SharedMemoryReader {}

#[cfg(target_os = "linux")]
impl SharedMemoryReader {
    fn open(name: &str, size: usize) -> io::Result<Self> {
        let c_name = std::ffi::CString::new(name).unwrap();
        let fd = unsafe { libc::shm_open(c_name.as_ptr(), libc::O_RDWR, 0o666) };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }

        let ptr = unsafe {
            libc::mmap(
                ptr::null_mut(),
                size,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                0,
            )
        };

        if ptr == libc::MAP_FAILED {
            unsafe { libc::close(fd) };
            return Err(io::Error::last_os_error());
        }

        Ok(Self {
            ptr: ptr as *mut u8,
            size,
            fd,
            head_offset: 0,
            tail_offset: 8,
        })
    }

    #[inline]
    fn read_head(&self) -> u64 {
        unsafe {
            let p = self.ptr.add(self.head_offset) as *const u64;
            ptr::read_volatile(p)
        }
    }

    #[inline]
    fn read_tail(&self) -> u64 {
        unsafe {
            let p = self.ptr.add(self.tail_offset) as *const u64;
            ptr::read_volatile(p)
        }
    }

    #[inline]
    fn read_frame(&self, index: u64) -> Option<InterferometerFrameFFI> {
        let data_offset = 128;
        let slot = (index % RING_BUFFER_CAPACITY as u64) as usize;
        let frame_offset = data_offset + slot * FRAME_SIZE;

        if frame_offset + FRAME_SIZE > self.size {
            return None;
        }

        unsafe {
            let frame_ptr = self.ptr.add(frame_offset) as *const InterferometerFrameFFI;
            Some(ptr::read(frame_ptr))
        }
    }

    #[inline]
    fn try_pop(&mut self) -> Option<InterferometerFrameFFI> {
        let tail = self.read_tail();
        let head = self.read_head();

        if tail >= head {
            return None;
        }

        let frame = self.read_frame(tail)?;

        let new_tail = tail + 1;
        unsafe {
            let p = self.ptr.add(self.tail_offset) as *mut u64;
            ptr::write_volatile(p, new_tail);
        }

        Some(frame)
    }
}

#[cfg(target_os = "linux")]
impl Drop for SharedMemoryReader {
    fn drop(&mut self) {
        unsafe {
            libc::munmap(self.ptr as *mut _, self.size);
            libc::close(self.fd);
        }
    }
}

fn load_config(path: &str) -> io::Result<ServiceConfig> {
    let content = fs::read_to_string(path)?;
    toml::from_str(&content).map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))
}

fn init_ekf_from_config(cfg: &EKFConfig) -> i32 {
    ekf_initialize_with_params(
        cfg.mass,
        cfg.damping,
        cfg.vcm_inductance,
        cfg.vcm_resistance,
        cfg.force_constant,
        cfg.moment_inertia_x,
        cfg.moment_inertia_y,
        cfg.moment_inertia_z,
        cfg.angular_damping,
        cfg.wavelength_nm,
        cfg.lever_arm_x,
        cfg.lever_arm_y,
        cfg.meas_noise_pos_nm,
        cfg.meas_noise_ang_rad,
    )
}

fn default_ekf_output() -> EKFOutputFFI {
    EKFOutputFFI {
        state: ekf_core::state::StateVector18::zero().into(),
        p_diag: [0.0; 18],
        timestamp_ns: 0,
        innovation_count: 0,
        nees: 0.0,
    }
}

fn format_output(out: &EKFOutputFFI) -> String {
    format!(
        "t={:.0} x={:.3}nm y={:.3}nm z={:.3}nm tx={:.6}rad ty={:.6}rad tz={:.6}rad vx={:.3} vy={:.3} vz={:.3} nees={:.6}",
        out.timestamp_ns,
        out.state.x * 1e9,
        out.state.y * 1e9,
        out.state.z * 1e9,
        out.state.theta_x,
        out.state.theta_y,
        out.state.theta_z,
        out.state.vx * 1e9,
        out.state.vy * 1e9,
        out.state.vz * 1e9,
        out.nees,
    )
}

fn run_simulation_mode(cfg: &ServiceConfig) -> io::Result<()> {
    log::info!("Running in simulation mode (no PCIe hardware)");

    let mut frame = InterferometerFrameFFI {
        axes: [AxisFringeDataFFI {
            fringe_count: 0,
            phase_raw: 0,
            timestamp_ns: 0,
            axis_id: 0,
            status: 0,
        }; 6],
        frame_index: 0,
        hw_timestamp_ns: 0,
        dma_seq_no: 0,
        crc32: 0,
    };

    let mut output = default_ekf_output();

    let start = Instant::now();
    let max_iter = cfg.service.max_iterations;
    let dt_ns: u64 = 10_000;

    let mut fringe_sim = [0i32; 6];
    let step_fringes = [
        (0.5e-9 / (632.8e-9 / 2.0)) as i32,
        (0.3e-9 / (632.8e-9 / 2.0)) as i32,
        (0.1e-9 / (632.8e-9 / 2.0)) as i32,
        0,
        0,
        0,
    ];

    let stdout = io::stdout();
    let mut writer = BufWriter::new(stdout.lock());

    for i in 0..max_iter {
        let ts = i * dt_ns;

        for axis in 0..6 {
            fringe_sim[axis] += step_fringes[axis];
            frame.axes[axis].fringe_count = fringe_sim[axis];
            frame.axes[axis].axis_id = axis as u16;
            frame.axes[axis].timestamp_ns = ts;
        }
        frame.frame_index = i as u64;
        frame.hw_timestamp_ns = ts;

        let rc = ekf_process_frame(&frame, &mut output);
        if rc != 0 {
            log::error!("EKF process_frame failed with rc={}", rc);
            break;
        }

        if i % 10000 == 0 {
            writeln!(writer, "[SIM] {}", format_output(&output))?;
        }
    }

    let elapsed = start.elapsed();
    let throughput = max_iter as f64 / elapsed.as_secs_f64();
    writeln!(writer, "Simulation complete: {} iterations in {:.3}s, throughput: {:.0} Hz", max_iter, elapsed.as_secs_f64(), throughput)?;
    writer.flush()?;

    Ok(())
}

#[cfg(target_os = "linux")]
fn run_shared_memory_mode(cfg: &ServiceConfig) -> io::Result<()> {
    log::info!("Connecting to shared memory: {}", cfg.service.shm_name);

    let mut shm = SharedMemoryReader::open(&cfg.service.shm_name, SHM_SIZE)?;

    let mut output = default_ekf_output();

    let mut total_frames: u64 = 0;
    let mut last_stats = Instant::now();
    let stats_interval_ms = cfg.service.stats_interval_ms;

    let stdout = io::stdout();
    let mut writer = BufWriter::new(stdout.lock());

    log::info!("EKF service running, polling shared memory...");

    loop {
        match shm.try_pop() {
            Some(frame) => {
                let rc = ekf_process_frame(&frame, &mut output);
                if rc != 0 {
                    log::warn!("EKF process_frame error: rc={}", rc);
                    continue;
                }

                total_frames += 1;

                if total_frames % 10000 == 0 {
                    writeln!(writer, "[LIVE] {}", format_output(&output))?;
                    writer.flush()?;
                }

                if last_stats.elapsed().as_millis() as u64 >= stats_interval_ms {
                    log::info!("Stats: frames={}, innovation_count={}", total_frames, output.innovation_count);
                    last_stats = Instant::now();
                }
            }
            None => {
                std::thread::yield_now();
            }
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn run_shared_memory_mode(_cfg: &ServiceConfig) -> io::Result<()> {
    log::error!("Shared memory live mode is only available on Linux");
    Err(io::Error::new(io::ErrorKind::Unsupported, "Live mode requires Linux POSIX shm"))
}

fn main() {
    env_logger::init();

    let config_path = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "config/default.toml".to_string());

    let cfg = load_config(&config_path).unwrap_or_else(|e| {
        eprintln!("Failed to load config '{}': {}", config_path, e);
        std::process::exit(1);
    });

    log::info!("Initializing EKF with config: {:?}", cfg.ekf);
    let rc = init_ekf_from_config(&cfg.ekf);
    if rc != 0 {
        log::error!("EKF initialization failed: rc={}", rc);
        std::process::exit(1);
    }

    let mode = std::env::args()
        .nth(2)
        .unwrap_or_else(|| "sim".to_string());

    let result = match mode.as_str() {
        "sim" => run_simulation_mode(&cfg),
        "live" => run_shared_memory_mode(&cfg),
        _ => {
            eprintln!("Unknown mode: {}. Use 'sim' or 'live'", mode);
            std::process::exit(1);
        }
    };

    ekf_destroy();

    if let Err(e) = result {
        log::error!("Service error: {}", e);
        std::process::exit(1);
    }
}
