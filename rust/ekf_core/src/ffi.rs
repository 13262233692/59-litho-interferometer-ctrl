use crate::STATE_DIM;
use crate::MEAS_DIM;
use crate::ekf::{ExtendedKalmanFilter, EKFOutput};
use crate::state::StateVector18;
use crate::dynamics::VCMDynamics;
use crate::measurement::InterferometerMeasurement;
use core::ptr;
use core::sync::atomic::{AtomicBool, Ordering};

static mut EKF_INSTANCE: Option<ExtendedKalmanFilter> = None;
static EKF_INITIALIZED: AtomicBool = AtomicBool::new(false);

#[repr(C, packed(1))]
#[derive(Clone, Copy, Debug)]
pub struct AxisFringeDataFFI {
    pub fringe_count: i32,
    pub phase_raw: u32,
    pub timestamp_ns: u64,
    pub axis_id: u16,
    pub status: u16,
    pub reserved: u32,
}

const FRAME_MAGIC_VALUE: u32 = 0xDEADBEEF;

#[inline]
pub fn compute_crc32(frame: &InterferometerFrameFFI) -> u32 {
    let byte_len = core::mem::size_of::<InterferometerFrameFFI>()
        - core::mem::size_of::<u32>();
    let bytes = unsafe {
        core::slice::from_raw_parts(
            frame as *const InterferometerFrameFFI as *const u8,
            byte_len,
        )
    };
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in bytes {
        crc ^= byte as u32;
        for _ in 0..8 {
            let mask = (crc & 1) as i32 as u32;
            crc = (crc >> 1) ^ (0xEDB8_8320u32 & mask);
        }
    }
    !crc
}

#[inline]
pub fn verify_frame_seal(frame: &InterferometerFrameFFI) -> bool {
    if frame.magic != FRAME_MAGIC_VALUE {
        return false;
    }
    let actual = compute_crc32(frame);
    actual == frame.crc32
}

#[repr(C, packed(1))]
#[derive(Clone, Copy, Debug)]
pub struct InterferometerFrameFFI {
    pub axes: [AxisFringeDataFFI; 6],
    pub frame_index: u64,
    pub hw_timestamp_ns: u64,
    pub dma_seq_no: u32,
    pub reserved: u32,
    pub magic: u32,
    pub crc32: u32,
}

const _: () = assert!(core::mem::size_of::<InterferometerFrameFFI>() == 176);

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct EKFState18FFI {
    pub x: f64, pub y: f64, pub z: f64,
    pub vx: f64, pub vy: f64, pub vz: f64,
    pub ax: f64, pub ay: f64, pub az: f64,
    pub theta_x: f64, pub theta_y: f64, pub theta_z: f64,
    pub omega_x: f64, pub omega_y: f64, pub omega_z: f64,
    pub fvcm_x: f64, pub fvcm_y: f64, pub fvcm_z: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct EKFOutputFFI {
    pub state: EKFState18FFI,
    pub p_diag: [f64; STATE_DIM],
    pub timestamp_ns: u64,
    pub innovation_count: u32,
    pub _reserved: u32,
    pub nees: f64,
}

impl From<StateVector18> for EKFState18FFI {
    fn from(s: StateVector18) -> Self {
        Self {
            x: s.x, y: s.y, z: s.z,
            vx: s.vx, vy: s.vy, vz: s.vz,
            ax: s.ax, ay: s.ay, az: s.az,
            theta_x: s.theta_x, theta_y: s.theta_y, theta_z: s.theta_z,
            omega_x: s.omega_x, omega_y: s.omega_y, omega_z: s.omega_z,
            fvcm_x: s.fvcm_x, fvcm_y: s.fvcm_y, fvcm_z: s.fvcm_z,
        }
    }
}

impl From<EKFOutput> for EKFOutputFFI {
    fn from(o: EKFOutput) -> Self {
        Self {
            state: EKFState18FFI::from(o.state),
            p_diag: o.p_diag,
            timestamp_ns: o.timestamp_ns,
            innovation_count: o.innovation_count,
            _reserved: 0,
            nees: o.nees,
        }
    }
}

#[no_mangle]
pub extern "C" fn ekf_initialize() -> i32 {
    unsafe {
        EKF_INSTANCE = Some(ExtendedKalmanFilter::new());
        EKF_INITIALIZED.store(true, Ordering::Release);
    }
    0
}

#[no_mangle]
pub extern "C" fn ekf_initialize_with_params(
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
) -> i32 {
    let dynamics = VCMDynamics {
        mass,
        damping,
        vcm_inductance,
        vcm_resistance,
        force_constant,
        moment_inertia_x,
        moment_inertia_y,
        moment_inertia_z,
        angular_damping,
    };

    let measurement = InterferometerMeasurement {
        wavelength_nm,
        fringe_resolution_nm: wavelength_nm / 2.0,
        lever_arm_x,
        lever_arm_y,
        measurement_noise_pos_nm: meas_noise_pos_nm,
        measurement_noise_ang_rad: meas_noise_ang_rad,
    };

    unsafe {
        EKF_INSTANCE = Some(ExtendedKalmanFilter::with_params(dynamics, measurement));
        EKF_INITIALIZED.store(true, Ordering::Release);
    }
    0
}

#[no_mangle]
pub extern "C" fn ekf_destroy() {
    unsafe {
        EKF_INSTANCE = None;
        EKF_INITIALIZED.store(false, Ordering::Release);
    }
}

#[no_mangle]
pub extern "C" fn ekf_process_frame(frame: *const InterferometerFrameFFI, output: *mut EKFOutputFFI) -> i32 {
    if frame.is_null() || output.is_null() {
        return -1;
    }

    if !EKF_INITIALIZED.load(Ordering::Acquire) {
        return -2;
    }

    let frame_ref = unsafe { &*frame };

    core::sync::atomic::fence(Ordering::Acquire);

    if frame_ref.magic == FRAME_MAGIC_VALUE {
        if !verify_frame_seal(frame_ref) {
            return -4;
        }
    } else {
        return -5;
    }

    let fringe_x = frame_ref.axes[0].fringe_count;
    let fringe_y = frame_ref.axes[1].fringe_count;
    let fringe_z = frame_ref.axes[2].fringe_count;
    let fringe_theta_x = frame_ref.axes[3].fringe_count;
    let fringe_theta_y = frame_ref.axes[4].fringe_count;
    let fringe_theta_z = frame_ref.axes[5].fringe_count;

    unsafe {
        let ekf = match EKF_INSTANCE.as_mut() {
            Some(e) => e,
            None => return -3,
        };

        let z = ekf.measurement.measurement_from_fringes(
            fringe_x, fringe_y, fringe_z,
            fringe_theta_x, fringe_theta_y, fringe_theta_z,
        );

        let result = ekf.step(&z, frame_ref.hw_timestamp_ns);
        *output = EKFOutputFFI::from(result);
    }

    0
}

#[no_mangle]
pub extern "C" fn ekf_process_measurement(z: *const f64, z_len: usize, timestamp_ns: u64, output: *mut EKFOutputFFI) -> i32 {
    if z.is_null() || output.is_null() || z_len != MEAS_DIM {
        return -1;
    }

    if !EKF_INITIALIZED.load(Ordering::Acquire) {
        return -2;
    }

    let z_arr = unsafe {
        let mut arr = [0.0; MEAS_DIM];
        ptr::copy_nonoverlapping(z, arr.as_mut_ptr(), MEAS_DIM);
        arr
    };

    unsafe {
        let ekf = match EKF_INSTANCE.as_mut() {
            Some(e) => e,
            None => return -3,
        };

        let result = ekf.step(&z_arr, timestamp_ns);
        *output = EKFOutputFFI::from(result);
    }

    0
}

#[no_mangle]
pub extern "C" fn ekf_reset() -> i32 {
    if !EKF_INITIALIZED.load(Ordering::Acquire) {
        return -1;
    }

    unsafe {
        if let Some(ekf) = EKF_INSTANCE.as_mut() {
            ekf.reset();
        }
    }
    0
}

#[no_mangle]
pub extern "C" fn ekf_get_state(output: *mut EKFOutputFFI) -> i32 {
    if output.is_null() {
        return -1;
    }

    if !EKF_INITIALIZED.load(Ordering::Acquire) {
        return -2;
    }

    unsafe {
        let ekf = match EKF_INSTANCE.as_mut() {
            Some(e) => e,
            None => return -3,
        };

        let result = ekf.output(ekf.last_timestamp_ns, 0.0);
        *output = EKFOutputFFI::from(result);
    }

    0
}

#[no_mangle]
pub extern "C" fn ekf_process_batch(frames: *const InterferometerFrameFFI, count: usize, outputs: *mut EKFOutputFFI) -> i32 {
    if frames.is_null() || outputs.is_null() || count == 0 {
        return -1;
    }

    if !EKF_INITIALIZED.load(Ordering::Acquire) {
        return -2;
    }

    for i in 0..count {
        let frame_ptr = unsafe { frames.add(i) };
        let output_ptr = unsafe { outputs.add(i) };
        let rc = ekf_process_frame(frame_ptr, output_ptr);
        if rc != 0 {
            return rc;
        }
    }

    0
}
