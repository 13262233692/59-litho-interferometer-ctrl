use crate::STATE_DIM;
use crate::MEAS_DIM;
use crate::state::StateVector18;
use crate::matrix::{Matrix18, Matrix18x6, Matrix6};
use crate::dynamics::VCMDynamics;
use crate::measurement::InterferometerMeasurement;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct EKFOutput {
    pub state: StateVector18,
    pub p_diag: [f64; STATE_DIM],
    pub timestamp_ns: u64,
    pub innovation_count: u32,
    pub nees: f64,
}

pub struct ExtendedKalmanFilter {
    pub state: StateVector18,
    pub covariance: Matrix18,
    pub dynamics: VCMDynamics,
    pub measurement: InterferometerMeasurement,
    pub innovation_count: u32,
    pub last_timestamp_ns: u64,
    initialized: bool,
}

impl ExtendedKalmanFilter {
    pub fn new() -> Self {
        let dynamics = VCMDynamics::default();
        let measurement = InterferometerMeasurement::default();

        let p_diag = [
            1.0e-6, 1.0e-6, 1.0e-6,
            1.0e-3, 1.0e-3, 1.0e-3,
            1.0, 1.0, 1.0,
            1.0e-10, 1.0e-10, 1.0e-10,
            1.0e-6, 1.0e-6, 1.0e-6,
            1.0e-2, 1.0e-2, 1.0e-2,
        ];

        Self {
            state: StateVector18::zero(),
            covariance: Matrix18::diagonal(p_diag),
            dynamics,
            measurement,
            innovation_count: 0,
            last_timestamp_ns: 0,
            initialized: false,
        }
    }

    pub fn with_params(dynamics: VCMDynamics, measurement: InterferometerMeasurement) -> Self {
        let p_diag = [
            1.0e-6, 1.0e-6, 1.0e-6,
            1.0e-3, 1.0e-3, 1.0e-3,
            1.0, 1.0, 1.0,
            1.0e-10, 1.0e-10, 1.0e-10,
            1.0e-6, 1.0e-6, 1.0e-6,
            1.0e-2, 1.0e-2, 1.0e-2,
        ];

        Self {
            state: StateVector18::zero(),
            covariance: Matrix18::diagonal(p_diag),
            dynamics,
            measurement,
            innovation_count: 0,
            last_timestamp_ns: 0,
            initialized: false,
        }
    }

    #[inline]
    pub fn predict(&mut self, dt: f64) {
        let f = self.dynamics.state_transition_matrix(dt);
        let x_arr = self.state.as_array();
        let x_pred = f.mul_vec(&x_arr);
        self.state = StateVector18::from_array(x_pred);

        let ft = f.transpose();
        let p_ft = self.covariance.mul_mat(&ft);
        let f_p_ft = f.mul_mat(&p_ft);
        let q = self.dynamics.process_noise_covariance(dt);
        self.covariance = f_p_ft.add(&q);
    }

    #[inline]
    pub fn update(&mut self, z: &[f64; MEAS_DIM], timestamp_ns: u64) -> f64 {
        let h = self.measurement.observation_matrix();
        let ht = h.transpose();

        let h_x = self.measurement.h_x(&self.state);
        let mut innovation = [0.0; MEAS_DIM];
        for i in 0..MEAS_DIM {
            innovation[i] = z[i] - h_x[i];
        }

        let p_ht: Matrix18x6 = {
            let mut result = Matrix18x6::zero();
            for i in 0..STATE_DIM {
                for k in 0..STATE_DIM {
                    let s = self.covariance.data[i][k];
                    if s == 0.0 { continue; }
                    for j in 0..MEAS_DIM {
                        result.data[i][j] += s * ht.data[i][j];
                    }
                }
            }
            result
        };

        let h_p_ht: Matrix6 = {
            let mut result = Matrix6::zero();
            for i in 0..MEAS_DIM {
                for k in 0..STATE_DIM {
                    let s = h.data[i][k];
                    if s == 0.0 { continue; }
                    for j in 0..MEAS_DIM {
                        result.data[i][j] += s * p_ht.data[k][j];
                    }
                }
            }
            result
        };

        let r = self.measurement.measurement_noise_covariance();
        let s_matrix = h_p_ht.add(&r);

        let s_inv = match s_matrix.invert() {
            Some(inv) => inv,
            None => return f64::NAN,
        };

        let k_gain: Matrix18x6 = p_ht.mul_mat6(&s_inv);

        let k_y = k_gain.mul_vec6(&innovation);
        let x_arr = self.state.as_array();
        let mut x_updated = [0.0; STATE_DIM];
        for i in 0..STATE_DIM {
            x_updated[i] = x_arr[i] + k_y[i];
        }
        self.state = StateVector18::from_array(x_updated);

        let k_h: Matrix18 = {
            let mut result = Matrix18::zero();
            for i in 0..STATE_DIM {
                for k in 0..MEAS_DIM {
                    let s = k_gain.data[i][k];
                    if s == 0.0 { continue; }
                    for j in 0..STATE_DIM {
                        result.data[i][j] += s * h.data[k][j];
                    }
                }
            }
            result
        };

        let i_kh = Matrix18::identity().sub(&k_h);
        self.covariance = i_kh.mul_mat(&self.covariance);

        for i in 0..STATE_DIM {
            self.covariance.data[i][i] = self.covariance.data[i][i].max(0.0);
        }

        let s_y = {
            let mut val = 0.0;
            for i in 0..MEAS_DIM {
                val += innovation[i] * innovation[i];
            }
            val
        };

        self.innovation_count += 1;
        self.last_timestamp_ns = timestamp_ns;

        s_y
    }

    #[inline]
    pub fn step(&mut self, z: &[f64; MEAS_DIM], timestamp_ns: u64) -> EKFOutput {
        if !self.initialized {
            self.state.x = z[0];
            self.state.y = z[1];
            self.state.z = z[2];
            self.state.theta_x = z[3];
            self.state.theta_y = z[4];
            self.state.theta_z = z[5];
            self.last_timestamp_ns = timestamp_ns;
            self.initialized = true;
            return self.output(timestamp_ns, 0.0);
        }

        let dt_ns = timestamp_ns.wrapping_sub(self.last_timestamp_ns) as f64;
        let dt = dt_ns * 1e-9;
        let dt = if dt <= 0.0 || dt > 0.1 { 1e-5 } else { dt };

        self.predict(dt);
        let nees = self.update(z, timestamp_ns);

        self.output(timestamp_ns, nees)
    }

    #[inline]
    pub fn output(&self, timestamp_ns: u64, nees: f64) -> EKFOutput {
        EKFOutput {
            state: self.state,
            p_diag: self.covariance.diagonal_vals(),
            timestamp_ns,
            innovation_count: self.innovation_count,
            nees,
        }
    }

    #[inline]
    pub fn reset(&mut self) {
        self.state = StateVector18::zero();
        self.covariance = Matrix18::diagonal([
            1.0e-6, 1.0e-6, 1.0e-6,
            1.0e-3, 1.0e-3, 1.0e-3,
            1.0, 1.0, 1.0,
            1.0e-10, 1.0e-10, 1.0e-10,
            1.0e-6, 1.0e-6, 1.0e-6,
            1.0e-2, 1.0e-2, 1.0e-2,
        ]);
        self.innovation_count = 0;
        self.last_timestamp_ns = 0;
        self.initialized = false;
    }
}

impl Default for ExtendedKalmanFilter {
    fn default() -> Self {
        Self::new()
    }
}
