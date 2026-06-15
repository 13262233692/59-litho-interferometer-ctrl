use crate::MEAS_DIM;
use crate::state::StateVector18;
use crate::matrix::{Matrix6x18, Matrix6};

pub struct InterferometerMeasurement {
    pub wavelength_nm: f64,
    pub fringe_resolution_nm: f64,
    pub lever_arm_x: f64,
    pub lever_arm_y: f64,
    pub measurement_noise_pos_nm: f64,
    pub measurement_noise_ang_rad: f64,
}

impl InterferometerMeasurement {
    pub fn default_params() -> Self {
        Self {
            wavelength_nm: 632.8,
            fringe_resolution_nm: 632.8 / 2.0,
            lever_arm_x: 0.025,
            lever_arm_y: 0.025,
            measurement_noise_pos_nm: 0.1,
            measurement_noise_ang_rad: 1.0e-7,
        }
    }

    #[inline]
    pub fn observation_matrix(&self) -> Matrix6x18 {
        let mut h = Matrix6x18::zero();

        h.data[0][0] = 1.0;
        h.data[1][1] = 1.0;
        h.data[2][2] = 1.0;

        h.data[3][9] = 1.0;
        h.data[4][10] = 1.0;
        h.data[5][11] = 1.0;

        h
    }

    #[inline]
    pub fn measurement_noise_covariance(&self) -> Matrix6 {
        let sigma_pos = self.measurement_noise_pos_nm * 1e-9;
        let sigma_ang = self.measurement_noise_ang_rad;
        let sigma_pos2 = sigma_pos * sigma_pos;
        let sigma_ang2 = sigma_ang * sigma_ang;

        Matrix6::diagonal([
            sigma_pos2, sigma_pos2, sigma_pos2,
            sigma_ang2, sigma_ang2, sigma_ang2,
        ])
    }

    #[inline]
    pub fn fringe_to_position(&self, fringe_count: i32) -> f64 {
        (fringe_count as f64) * self.fringe_resolution_nm * 1e-9
    }

    #[inline]
    pub fn fringe_to_angle(&self, fringe_count: i32, lever_arm: f64) -> f64 {
        if lever_arm.abs() < 1e-12 {
            return 0.0;
        }
        (fringe_count as f64) * self.fringe_resolution_nm * 1e-9 / lever_arm
    }

    #[inline]
    pub fn h_x(&self, state: &StateVector18) -> [f64; MEAS_DIM] {
        [
            state.x,
            state.y,
            state.z,
            state.theta_x,
            state.theta_y,
            state.theta_z,
        ]
    }

    #[inline]
    pub fn measurement_from_fringes(
        &self,
        fringe_x: i32,
        fringe_y: i32,
        fringe_z: i32,
        fringe_theta_x: i32,
        fringe_theta_y: i32,
        fringe_theta_z: i32,
    ) -> [f64; MEAS_DIM] {
        [
            self.fringe_to_position(fringe_x),
            self.fringe_to_position(fringe_y),
            self.fringe_to_position(fringe_z),
            self.fringe_to_angle(fringe_theta_x, self.lever_arm_y),
            self.fringe_to_angle(fringe_theta_y, self.lever_arm_x),
            self.fringe_to_angle(fringe_theta_z, self.lever_arm_x),
        ]
    }
}

impl Default for InterferometerMeasurement {
    fn default() -> Self {
        Self::default_params()
    }
}
