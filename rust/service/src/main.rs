use std::fs;
use std::io::{self, Write, BufWriter};
#[cfg(target_os = "linux")]
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

#[cfg(target_os = "linux")]
use std::ptr;

use serde::Deserialize;

use ekf_core::ffi::{
    ekf_initialize_with_params, ekf_process_frame, ekf_destroy,
    InterferometerFrameFFI, EKFOutputFFI, AxisFringeDataFFI,
};

use ekf_core::ffi::compute_crc32;

#[cfg(target_os = "linux")]
use ekf_core::ffi::verify_frame_seal;

use ekf_core::feedforward::PiezoFeedforward;
use ekf_core::ekf::EKFOutput;

mod dac_encoder;
mod raw_socket;

use dac_encoder::{DACControlFrame, MacAddress, DAC_FRAME_SIZE};
use raw_socket::RawSocket;

#[cfg(target_os = "linux")]
const SHM_SIZE: usize = 64 * 1024 * 1024;
#[cfg(target_os = "linux")]
const RING_BUFFER_CAPACITY: usize = 4096;
#[cfg(target_os = "linux")]
const FRAME_SIZE: usize = std::mem::size_of::<InterferometerFrameFFI>();
#[cfg(target_os = "linux")]
const SHARED_RING_HEADER_SIZE: usize = 4096;
#[cfg(target_os = "linux")]
const SEQLOCK_SLOT_SIZE: usize = 512;
#[cfg(target_os = "linux")]
const SEQLOCK_VERSION_BEGIN_OFFSET: usize = 0;
#[cfg(target_os = "linux")]
const SEQLOCK_FRAME_OFFSET: usize = 112;
#[cfg(target_os = "linux")]
const SEQLOCK_VERSION_END_OFFSET: usize = 504;
#[cfg(target_os = "linux")]
const HEADER_HEAD_OFFSET: usize = 64;
#[cfg(target_os = "linux")]
const HEADER_TAIL_OFFSET: usize = 72;
#[cfg(target_os = "linux")]
const HEADER_TORN_WRITE_OFFSET: usize = 48;
#[cfg(target_os = "linux")]
const HEADER_CRC_MISMATCH_OFFSET: usize = 56;
#[cfg(target_os = "linux")]
const HEADER_OVERFLOW_OFFSET: usize = 40;

#[derive(Deserialize, Clone, Debug)]
#[allow(dead_code)]
struct ServiceConfig {
    pcie: PCIeConfig,
    ekf: EKFConfig,
    service: ServiceParams,
    dac: DACConfig,
}

#[derive(Deserialize, Clone, Debug)]
#[allow(dead_code)]
struct DACConfig {
    enable: bool,
    interface: String,
    target_mac: String,
    prediction_horizon_ns: u64,
}

impl Default for DACConfig {
    fn default() -> Self {
        Self {
            enable: false,
            interface: "eth0".to_string(),
            target_mac: "FF:FF:FF:FF:FF:FF".to_string(),
            prediction_horizon_ns: 10_000,
        }
    }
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
    torn_write_local: u64,
    crc_mismatch_local: u64,
    seqlock_fail_local: u64,
}

#[cfg(target_os = "linux")]
unsafe impl Send for SharedMemoryReader {}
#[cfg(target_os = "linux")]
unsafe impl Sync for SharedMemoryReader {}

#[cfg(target_os = "linux")]
#[inline]
unsafe fn atomic_load_u64(addr: *const u64) -> u64 {
    let a = addr as *const AtomicU64;
    (*a).load(Ordering::Acquire)
}

#[cfg(target_os = "linux")]
#[inline]
unsafe fn atomic_store_u64(addr: *mut u64, value: u64) {
    let a = addr as *const AtomicU64;
    (*(a as *mut AtomicU64)).store(value, Ordering::Release);
}

#[cfg(target_os = "linux")]
#[inline]
fn hint_spin_loop() {
    #[cfg(any(target_arch = "x86", target_arch = "x86_64"))]
    unsafe {
        std::arch::asm!("pause", options(nomem, nostack));
    }
    #[cfg(not(any(target_arch = "x86", target_arch = "x86_64")))]
    std::hint::spin_loop();
}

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
            torn_write_local: 0,
            crc_mismatch_local: 0,
            seqlock_fail_local: 0,
        })
    }

    #[inline]
    fn read_head(&self) -> u64 {
        unsafe {
            Ordering::Acquire.fence();
            let p = self.ptr.add(HEADER_HEAD_OFFSET) as *const u64;
            atomic_load_u64(p)
        }
    }

    #[inline]
    fn read_tail(&self) -> u64 {
        unsafe {
            Ordering::Acquire.fence();
            let p = self.ptr.add(HEADER_TAIL_OFFSET) as *const u64;
            atomic_load_u64(p)
        }
    }

    #[inline]
    unsafe fn slot_base(&self, slot_idx: usize) -> *mut u8 {
        let slot_start = SHARED_RING_HEADER_SIZE + slot_idx * SEQLOCK_SLOT_SIZE;
        self.ptr.add(slot_start)
    }

    #[inline]
    fn read_frame_seqlock(&mut self, index: u64) -> Option<InterferometerFrameFFI> {
        let slot = (index % RING_BUFFER_CAPACITY as u64) as usize;
        if (SHARED_RING_HEADER_SIZE
            + slot * SEQLOCK_SLOT_SIZE
            + SEQLOCK_SLOT_SIZE)
            > self.size
        {
            return None;
        }

        let mut frame: InterferometerFrameFFI = unsafe { std::mem::zeroed() };
        let mut read_ok = false;
        let mut retries: u32 = 0;

        while retries < 1024 {
            Ordering::Acquire.fence();

            let slot_base = unsafe { self.slot_base(slot) };
            let v_begin_0_ptr =
                unsafe { slot_base.add(SEQLOCK_VERSION_BEGIN_OFFSET) } as *const u64;
            let v_begin_0 = unsafe { atomic_load_u64(v_begin_0_ptr) };

            Ordering::Acquire.fence();

            if (v_begin_0 & 1) != 0 {
                hint_spin_loop();
                retries += 1;
                continue;
            }

            let frame_ptr =
                unsafe { slot_base.add(SEQLOCK_FRAME_OFFSET) }
                    as *const InterferometerFrameFFI;
            unsafe {
                ptr::copy_nonoverlapping(
                    frame_ptr,
                    &mut frame,
                    1,
                );
            }

            Ordering::Acquire.fence();

            let v_end_ptr =
                unsafe { slot_base.add(SEQLOCK_VERSION_END_OFFSET) } as *const u64;
            let v_end = unsafe { atomic_load_u64(v_end_ptr) };

            Ordering::Acquire.fence();

            let v_begin_1 = unsafe { atomic_load_u64(v_begin_0_ptr) };

            Ordering::AcqRel.fence();

            if (v_begin_0 & 1) == 0
                && v_begin_0 == v_end
                && v_begin_0 == v_begin_1
            {
                read_ok = true;
                break;
            }

            hint_spin_loop();
            retries += 1;
        }

        if !read_ok {
            self.seqlock_fail_local = self.seqlock_fail_local.wrapping_add(1);
            unsafe {
                let p = self.ptr.add(HEADER_TORN_WRITE_OFFSET) as *mut u64;
                let current = atomic_load_u64(p);
                atomic_store_u64(p, current.wrapping_add(1));
            }
            self.torn_write_local = self.torn_write_local.wrapping_add(1);
            return None;
        }

        if !verify_frame_seal(&frame) {
            self.crc_mismatch_local = self.crc_mismatch_local.wrapping_add(1);
            unsafe {
                let p = self.ptr.add(HEADER_CRC_MISMATCH_OFFSET) as *mut u64;
                let current = atomic_load_u64(p);
                atomic_store_u64(p, current.wrapping_add(1));
            }
            return None;
        }

        Some(frame)
    }

    #[inline]
    fn try_pop(&mut self) -> Option<InterferometerFrameFFI> {
        Ordering::Acquire.fence();
        let tail = self.read_tail();
        let head = self.read_head();
        Ordering::Acquire.fence();

        if tail >= head {
            return None;
        }

        let frame = self.read_frame_seqlock(tail)?;

        let new_tail = tail.wrapping_add(1);
        unsafe {
            let p = self.ptr.add(HEADER_TAIL_OFFSET) as *mut u64;
            Ordering::Release.fence();
            atomic_store_u64(p, new_tail);
            Ordering::SeqCst.fence();
        }

        Some(frame)
    }

    #[inline]
    fn local_counters(&self) -> (u64, u64, u64) {
        (self.torn_write_local, self.crc_mismatch_local, self.seqlock_fail_local)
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
        _reserved: 0,
        nees: 0.0,
    }
}

fn ffi_output_to_ekf_output(ffi: &EKFOutputFFI) -> EKFOutput {
    use ekf_core::state::StateVector18;
    EKFOutput {
        state: StateVector18 {
            x: ffi.state.x,
            y: ffi.state.y,
            z: ffi.state.z,
            vx: ffi.state.vx,
            vy: ffi.state.vy,
            vz: ffi.state.vz,
            ax: ffi.state.ax,
            ay: ffi.state.ay,
            az: ffi.state.az,
            theta_x: ffi.state.theta_x,
            theta_y: ffi.state.theta_y,
            theta_z: ffi.state.theta_z,
            omega_x: ffi.state.omega_x,
            omega_y: ffi.state.omega_y,
            omega_z: ffi.state.omega_z,
            fvcm_x: ffi.state.fvcm_x,
            fvcm_y: ffi.state.fvcm_y,
            fvcm_z: ffi.state.fvcm_z,
        },
        p_diag: ffi.p_diag,
        timestamp_ns: ffi.timestamp_ns,
        innovation_count: ffi.innovation_count,
        nees: ffi.nees,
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
            reserved: 0,
        }; 6],
        frame_index: 0,
        hw_timestamp_ns: 0,
        dma_seq_no: 0,
        reserved: 0,
        magic: 0xDEADBEEF,
        crc32: 0,
    };

    let mut output = default_ekf_output();

    let mut feedforward = PiezoFeedforward::new();
    feedforward.set_prediction_horizon(cfg.dac.prediction_horizon_ns);
    let mut dac_frame = DACControlFrame::new();

    let mut raw_socket = if cfg.dac.enable {
        let mac = MacAddress::from_str(&cfg.dac.target_mac)
            .unwrap_or(MacAddress::BROADCAST);
        match RawSocket::open(&cfg.dac.interface, mac) {
            Ok(sock) => Some(sock),
            Err(e) => {
                log::warn!("Failed to open DAC raw socket: {}", e);
                None
            }
        }
    } else {
        None
    };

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

    let mut compensation_us_total: f64 = 0.0;
    let mut compensation_count: u64 = 0;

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

        frame.crc32 = 0;
        frame.crc32 = compute_crc32(&frame);

        let rc = ekf_process_frame(&frame, &mut output);
        if rc != 0 {
            log::error!("EKF process_frame failed with rc={}", rc);
            break;
        }

        if cfg.dac.enable {
            let t0 = Instant::now();

            let ekf_out = ffi_output_to_ekf_output(&output);
            let voltages = feedforward.compute_compensation(&ekf_out);

            dac_frame.encode(&voltages, output.timestamp_ns, (i & 0xFFFF) as u16, true);

            if let Some(sock) = &mut raw_socket {
                let _ = sock.send_frame(&mut dac_frame, output.timestamp_ns);
            }

            let dt = t0.elapsed().as_secs_f64() * 1e6;
            compensation_us_total += dt;
            compensation_count += 1;

            if i % 10000 == 0 {
                log::debug!(
                    "DAC HEX[{}]: {} | Vx={:+.3}V Vy={:+.3}V Vz={:+.3}V",
                    i,
                    dac_frame.to_hex_string(),
                    voltages[0], voltages[1], voltages[2],
                );
            }
        }

        if i % 10000 == 0 {
            writeln!(writer, "[SIM] {}", format_output(&output))?;
        }

        if i % 100000 == 0 && compensation_count > 0 {
            let avg = compensation_us_total / (compensation_count as f64);
            log::info!("Avg compensation latency: {:.3} μs (count={})", avg, compensation_count);
        }
    }

    let elapsed = start.elapsed();
    let throughput = max_iter as f64 / elapsed.as_secs_f64();
    writeln!(writer, "Simulation complete: {} iterations in {:.3}s, throughput: {:.0} Hz", max_iter, elapsed.as_secs_f64(), throughput)?;

    if compensation_count > 0 {
        let avg = compensation_us_total / (compensation_count as f64);
        log::info!("Final: {} DAC frames sent, avg latency {:.3} μs", compensation_count, avg);
    }

    writer.flush()?;

    Ok(())
}

#[cfg(target_os = "linux")]
fn run_shared_memory_mode(cfg: &ServiceConfig) -> io::Result<()> {
    log::info!("Connecting to shared memory: {}", cfg.service.shm_name);

    let mut shm = SharedMemoryReader::open(&cfg.service.shm_name, SHM_SIZE)?;

    let mut output = default_ekf_output();

    let mut feedforward = PiezoFeedforward::new();
    feedforward.set_prediction_horizon(cfg.dac.prediction_horizon_ns);
    let mut dac_frame = DACControlFrame::new();

    let mut raw_socket = if cfg.dac.enable {
        let mac = MacAddress::from_str(&cfg.dac.target_mac)
            .unwrap_or(MacAddress::BROADCAST);
        match RawSocket::open(&cfg.dac.interface, mac) {
            Ok(sock) => Some(sock),
            Err(e) => {
                log::warn!("Failed to open DAC raw socket: {}", e);
                None
            }
        }
    } else {
        None
    };

    let mut total_frames: u64 = 0;
    let mut last_stats = Instant::now();
    let stats_interval_ms = cfg.service.stats_interval_ms;

    let mut compensation_us_total: f64 = 0.0;
    let mut compensation_count: u64 = 0;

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

                if cfg.dac.enable {
                    let t0 = Instant::now();

                    let ekf_out = ffi_output_to_ekf_output(&output);
                    let voltages = feedforward.compute_compensation(&ekf_out);

                    dac_frame.encode(
                        &voltages,
                        output.timestamp_ns,
                        (total_frames & 0xFFFF) as u16,
                        true,
                    );

                    if let Some(sock) = &mut raw_socket {
                        let _ = sock.send_frame(&mut dac_frame, &voltages, output.timestamp_ns);
                    }

                    let dt = t0.elapsed().as_secs_f64() * 1e6;
                    compensation_us_total += dt;
                    compensation_count += 1;
                }

                if total_frames % 10000 == 0 {
                    writeln!(writer, "[LIVE] {}", format_output(&output))?;
                    writer.flush()?;
                }

                if last_stats.elapsed().as_millis() as u64 >= stats_interval_ms {
                    let (torn, crc_bad, seq_fail) = shm.local_counters();
                    let avg_comp = if compensation_count > 0 {
                        compensation_us_total / (compensation_count as f64)
                    } else {
                        0.0
                    };
                    log::info!(
                        "Stats: frames={}, innovation_count={}, torn_write={}, crc_mismatch={}, seqlock_fail={}, dac_frames={}, avg_dac_latency={:.3}μs",
                        total_frames, output.innovation_count, torn, crc_bad, seq_fail,
                        compensation_count, avg_comp
                    );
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

fn print_help() {
    eprintln!("Litho Interferometer Service - Piezo Feedforward Controller");
    eprintln!();
    eprintln!("Usage: interferometer_service [OPTIONS] [mode]");
    eprintln!();
    eprintln!("Modes:");
    eprintln!("  sim    Simulation mode (default)");
    eprintln!("  live   Live shared memory mode (Linux only)");
    eprintln!();
    eprintln!("Options:");
    eprintln!("  --config <path>        Config file path (default: config/default.toml)");
    eprintln!("  --mode <sim|live>      Operating mode (overrides positional arg)");
    eprintln!("  --dac-enable           Enable piezo DAC output");
    eprintln!("  --dac-disable          Disable piezo DAC output");
    eprintln!("  --dac-mac <MAC>        Target MAC address for DAC (e.g. 00:11:22:33:44:55)");
    eprintln!("  --dac-interface <if>   Network interface name (e.g. eth0)");
    eprintln!("  --dac-horizon <ns>     Prediction horizon in nanoseconds");
    eprintln!("  -h, --help             Show this help");
}

struct ParsedArgs {
    config_path: String,
    mode: Option<String>,
    dac_enable: Option<bool>,
    dac_mac: Option<String>,
    dac_interface: Option<String>,
    dac_horizon: Option<u64>,
    mode_positional: String,
}

fn parse_args() -> ParsedArgs {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut i = 0;
    let mut positional: Vec<String> = Vec::new();

    let mut parsed = ParsedArgs {
        config_path: "config/default.toml".to_string(),
        mode: None,
        dac_enable: None,
        dac_mac: None,
        dac_interface: None,
        dac_horizon: None,
        mode_positional: "sim".to_string(),
    };

    while i < args.len() {
        match args[i].as_str() {
            "--config" => {
                i += 1;
                if i < args.len() {
                    parsed.config_path = args[i].clone();
                }
            }
            "--mode" => {
                i += 1;
                if i < args.len() {
                    parsed.mode = Some(args[i].clone());
                }
            }
            "--dac-enable" => {
                parsed.dac_enable = Some(true);
            }
            "--dac-disable" => {
                parsed.dac_enable = Some(false);
            }
            "--dac-mac" => {
                i += 1;
                if i < args.len() {
                    parsed.dac_mac = Some(args[i].clone());
                }
            }
            "--dac-interface" => {
                i += 1;
                if i < args.len() {
                    parsed.dac_interface = Some(args[i].clone());
                }
            }
            "--dac-horizon" => {
                i += 1;
                if i < args.len() {
                    if let Ok(v) = args[i].parse::<u64>() {
                        parsed.dac_horizon = Some(v);
                    }
                }
            }
            "-h" | "--help" => {
                print_help();
                std::process::exit(0);
            }
            other if other.starts_with("-") => {
                eprintln!("Unknown option: {}", other);
                print_help();
                std::process::exit(1);
            }
            other => {
                positional.push(other.to_string());
            }
        }
        i += 1;
    }

    if positional.len() >= 1 {
        parsed.mode_positional = positional[0].clone();
    }

    parsed
}

fn apply_cli_overrides(mut cfg: ServiceConfig, args: &ParsedArgs) -> ServiceConfig {
    if let Some(enable) = args.dac_enable {
        cfg.dac.enable = enable;
    }
    if let Some(mac) = &args.dac_mac {
        cfg.dac.target_mac = mac.clone();
    }
    if let Some(iface) = &args.dac_interface {
        cfg.dac.interface = iface.clone();
    }
    if let Some(horizon) = args.dac_horizon {
        cfg.dac.prediction_horizon_ns = horizon;
    }
    cfg
}

fn main() {
    env_logger::init();

    let args = parse_args();

    let config_path = args.config_path.clone();

    let mut cfg = load_config(&config_path).unwrap_or_else(|e| {
        eprintln!("Failed to load config '{}': {}", config_path, e);
        eprintln!("Using default configuration...");
        ServiceConfig {
            pcie: PCIeConfig {
                vendor_id: 0x10EE,
                device_id: 0x7011,
                bar_index: 0,
                bar_size_mb: 128,
                dma_ring_count: 1024,
                dma_buffer_mb: 64,
                use_hugepages: true,
                poll_interval_ns: 100,
                batch_size: 64,
                cpu_affinity: 0,
                sched_priority: 99,
            },
            ekf: EKFConfig {
                mass: 5.0,
                damping: 100.0,
                vcm_inductance: 1e-3,
                vcm_resistance: 1.0,
                force_constant: 50.0,
                moment_inertia_x: 1e-3,
                moment_inertia_y: 1e-3,
                moment_inertia_z: 1e-3,
                angular_damping: 0.1,
                wavelength_nm: 632.8,
                lever_arm_x: 0.1,
                lever_arm_y: 0.1,
                meas_noise_pos_nm: 0.1,
                meas_noise_ang_rad: 1e-9,
            },
            service: ServiceParams {
                shm_name: "/litho_interferometer".to_string(),
                output_pipe: "/tmp/litho_output".to_string(),
                log_level: "info".to_string(),
                max_iterations: 10_000_000,
                stats_interval_ms: 1000,
            },
            dac: DACConfig::default(),
        }
    });

    cfg = apply_cli_overrides(cfg, &args);

    log::info!("Initializing EKF with config: {:?}", cfg.ekf);
    if cfg.dac.enable {
        log::info!(
            "DAC enabled: interface={}, target_mac={}, horizon={}ns",
            cfg.dac.interface, cfg.dac.target_mac, cfg.dac.prediction_horizon_ns
        );
    }

    let rc = init_ekf_from_config(&cfg.ekf);
    if rc != 0 {
        log::error!("EKF initialization failed: rc={}", rc);
        std::process::exit(1);
    }

    let mode = args.mode.clone().unwrap_or(args.mode_positional.clone());

    let result = match mode.as_str() {
        "sim" => run_simulation_mode(&cfg),
        "live" => run_shared_memory_mode(&cfg),
        _ => {
            eprintln!("Unknown mode: {}. Use 'sim' or 'live'", mode);
            print_help();
            std::process::exit(1);
        }
    };

    ekf_destroy();

    if let Err(e) = result {
        log::error!("Service error: {}", e);
        std::process::exit(1);
    }
}
