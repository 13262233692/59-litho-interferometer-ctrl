use crate::state::StateVector18;
use crate::matrix::Matrix18;

pub struct VCMDynamics {
    pub mass: f64,
    pub damping: f64,
    pub vcm_inductance: f64,
    pub vcm_resistance: f64,
    pub force_constant: f64,
    pub moment_inertia_x: f64,
    pub moment_inertia_y: f64,
    pub moment_inertia_z: f64,
    pub angular_damping: f64,
}

impl VCMDynamics {
    pub fn default_params() -> Self {
        Self {
            mass: 25.0,
            damping: 0.5,
            vcm_inductance: 0.001,
            vcm_resistance: 2.0,
            force_constant: 10.0,
            moment_inertia_x: 0.1,
            moment_inertia_y: 0.1,
            moment_inertia_z: 0.2,
            angular_damping: 0.01,
        }
    }

    #[inline]
    pub fn state_transition_matrix(&self, dt: f64) -> Matrix18 {
        let mut f = Matrix18::identity();

        let dt2 = 0.5 * dt * dt;
        let m = self.mass;
        let c = self.damping;
        let k_vcm = self.force_constant;
        let l_vcm = self.vcm_inductance;
        let r_vcm = self.vcm_resistance;

        let tau_vcm = l_vcm / r_vcm;
        let exp_decay = (-dt / tau_vcm).exp();

        f.data[0][3] = dt;
        f.data[1][4] = dt;
        f.data[2][5] = dt;

        f.data[0][6] = dt2;
        f.data[1][7] = dt2;
        f.data[2][8] = dt2;

        f.data[3][6] = dt;
        f.data[4][7] = dt;
        f.data[5][8] = dt;

        let accel_decay = (-c / m * dt).exp();
        f.data[6][6] = accel_decay;
        f.data[7][7] = accel_decay;
        f.data[8][8] = accel_decay;

        let force_to_accel = k_vcm / m;
        let force_int = if tau_vcm != dt {
            (1.0 - exp_decay) * tau_vcm
        } else {
            dt * exp_decay
        };

        f.data[3][15] = force_to_accel * force_int;
        f.data[4][16] = force_to_accel * force_int;
        f.data[5][17] = force_to_accel * force_int;

        f.data[6][15] = force_to_accel * (1.0 - exp_decay);
        f.data[7][16] = force_to_accel * (1.0 - exp_decay);
        f.data[8][17] = force_to_accel * (1.0 - exp_decay);

        f.data[9][12] = dt;
        f.data[10][13] = dt;
        f.data[11][14] = dt;

        f.data[12][12] = (-self.angular_damping / self.moment_inertia_x * dt).exp();
        f.data[13][13] = (-self.angular_damping / self.moment_inertia_y * dt).exp();
        f.data[14][14] = (-self.angular_damping / self.moment_inertia_z * dt).exp();

        f.data[15][15] = exp_decay;
        f.data[16][16] = exp_decay;
        f.data[17][17] = exp_decay;

        f
    }

    #[inline]
    pub fn predict_state(&self, state: &StateVector18, dt: f64) -> StateVector18 {
        let f = self.state_transition_matrix(dt);
        let x = state.as_array();
        let x_new = f.mul_vec(&x);
        StateVector18::from_array(x_new)
    }

    #[inline]
    pub fn process_noise_covariance(&self, dt: f64) -> Matrix18 {
        let q_pos = (0.1e-9_f64 * 0.1e-9) * dt;
        let q_vel = (1.0e-9_f64 * 1.0e-9) * dt;
        let q_acc = (10.0e-9_f64 * 10.0e-9) * dt;
        let q_ang = (0.01e-9_f64 * 0.01e-9) * dt;
        let q_angvel = (0.1e-9_f64 * 0.1e-9) * dt;
        let q_fvcm = (0.001_f64 * 0.001) * dt;

        let q_diag = [
            q_pos, q_pos, q_pos,
            q_vel, q_vel, q_vel,
            q_acc, q_acc, q_acc,
            q_ang, q_ang, q_ang,
            q_angvel, q_angvel, q_angvel,
            q_fvcm, q_fvcm, q_fvcm,
        ];

        Matrix18::diagonal(q_diag)
    }
}

impl Default for VCMDynamics {
    fn default() -> Self {
        Self::default_params()
    }
}
