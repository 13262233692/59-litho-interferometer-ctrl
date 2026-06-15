use crate::ekf::EKFOutput;
use crate::hysteresis::{PreisachModel, PREISACH_AXES, PREISACH_VOLTAGE_MAX, PREISACH_VOLTAGE_MIN};

pub const FEEDFORWARD_DEFAULT_GAIN: f64 = 1.0;
pub const FEEDFORWARD_ACCEL_GAIN: f64 = 0.15;
pub const FEEDFORWARD_JERK_LIMIT: f64 = 1e12;

#[repr(C, align(64))]
#[derive(Clone, Copy)]
pub struct FeedforwardAxisParams {
    pub k_p: f64,
    pub k_v: f64,
    pub k_a: f64,
    pub saturation_nm: f64,
    pub hysteresis_coeff: f64,
    pub gauss_sigma: f64,
}

impl Default for FeedforwardAxisParams {
    fn default() -> Self {
        Self {
            k_p: FEEDFORWARD_DEFAULT_GAIN,
            k_v: 0.001,
            k_a: FEEDFORWARD_ACCEL_GAIN,
            saturation_nm: 1000.0,
            hysteresis_coeff: 0.18,
            gauss_sigma: 6.0,
        }
    }
}

#[repr(C, align(64))]
pub struct PiezoFeedforward {
    params: [FeedforwardAxisParams; PREISACH_AXES],
    preisach: PreisachModel,
    last_predicted_displacement: [f64; PREISACH_AXES],
    last_output_voltage: [f64; PREISACH_AXES],
    last_timestamp_ns: u64,
    prediction_dt_ns: u64,
}

impl Default for PiezoFeedforward {
    fn default() -> Self {
        Self::new()
    }
}

impl PiezoFeedforward {
    pub fn new() -> Self {
        let params = [FeedforwardAxisParams::default(); PREISACH_AXES];
        let mut preisach = PreisachModel::new();
        for i in 0..PREISACH_AXES {
            preisach.set_axis_params(
                i,
                params[i].saturation_nm,
                params[i].hysteresis_coeff,
                params[i].gauss_sigma,
            );
        }
        Self {
            params,
            preisach,
            last_predicted_displacement: [0.0; PREISACH_AXES],
            last_output_voltage: [0.0; PREISACH_AXES],
            last_timestamp_ns: 0,
            prediction_dt_ns: 10_000,
        }
    }

    pub fn with_params(params: &[FeedforwardAxisParams; PREISACH_AXES]) -> Self {
        let mut preisach = PreisachModel::new();
        for i in 0..PREISACH_AXES {
            preisach.set_axis_params(
                i,
                params[i].saturation_nm,
                params[i].hysteresis_coeff,
                params[i].gauss_sigma,
            );
        }
        Self {
            params: *params,
            preisach,
            last_predicted_displacement: [0.0; PREISACH_AXES],
            last_output_voltage: [0.0; PREISACH_AXES],
            last_timestamp_ns: 0,
            prediction_dt_ns: 10_000,
        }
    }

    pub fn set_axis_params(&mut self, axis: usize, params: FeedforwardAxisParams) {
        if axis < PREISACH_AXES {
            self.params[axis] = params;
            self.preisach.set_axis_params(
                axis,
                params.saturation_nm,
                params.hysteresis_coeff,
                params.gauss_sigma,
            );
        }
    }

    pub fn set_prediction_horizon(&mut self, dt_ns: u64) {
        self.prediction_dt_ns = dt_ns.max(1000);
    }

    #[inline]
    fn predict_next_displacement(
        &self,
        pos: f64,
        vel: f64,
        acc: f64,
        dt_sec: f64,
    ) -> f64 {
        let dt_sq = dt_sec * dt_sec;
        pos + vel * dt_sec + 0.5 * acc * dt_sq
    }

    pub fn compute_compensation(
        &mut self,
        ekf_output: &EKFOutput,
    ) -> [f64; PREISACH_AXES] {
        let dt_ns = if ekf_output.timestamp_ns > self.last_timestamp_ns {
            ekf_output.timestamp_ns - self.last_timestamp_ns
        } else {
            self.prediction_dt_ns
        };
        let dt_sec = (dt_ns as f64) * 1e-9;

        let pos_arr = [
            ekf_output.state.x,
            ekf_output.state.y,
            ekf_output.state.z,
            ekf_output.state.theta_x,
            ekf_output.state.theta_y,
            ekf_output.state.theta_z,
        ];
        let vel_arr = [
            ekf_output.state.vx,
            ekf_output.state.vy,
            ekf_output.state.vz,
            ekf_output.state.omega_x,
            ekf_output.state.omega_y,
            ekf_output.state.omega_z,
        ];
        let acc_arr = [
            ekf_output.state.ax,
            ekf_output.state.ay,
            ekf_output.state.az,
            0.0, 0.0, 0.0,
        ];

        let mut voltages = [0.0f64; PREISACH_AXES];
        for i in 0..PREISACH_AXES {
            let p = &self.params[i];
            let predicted_disp = self.predict_next_displacement(
                pos_arr[i],
                vel_arr[i],
                acc_arr[i],
                dt_sec,
            );

            let error = predicted_disp - self.last_predicted_displacement[i];
            let jerk = if dt_sec > 0.0 {
                (acc_arr[i] - if self.last_timestamp_ns > 0 { 0.0 } else { 0.0 }) / dt_sec
            } else {
                0.0
            };
            let jerk_clamped = jerk.clamp(-FEEDFORWARD_JERK_LIMIT, FEEDFORWARD_JERK_LIMIT);

            let target_disp_nm = pos_arr[i] * 1e9
                + p.k_p * error * 1e9
                + p.k_v * vel_arr[i] * 1e9
                + p.k_a * acc_arr[i] * 1e9
                + 0.01 * jerk_clamped * 1e9 * dt_sec;

            let voltage = self.preisach.inverse_axis(
                i,
                target_disp_nm,
                dt_ns,
            );

            let dv = voltage - self.last_output_voltage[i];
            let dv_max = 0.5;
            let dv_clamped = dv.clamp(-dv_max, dv_max);
            let smoothed = self.last_output_voltage[i] + dv_clamped;

            voltages[i] = smoothed.clamp(PREISACH_VOLTAGE_MIN, PREISACH_VOLTAGE_MAX);
            self.last_predicted_displacement[i] = predicted_disp;
            self.last_output_voltage[i] = voltages[i];
        }

        self.last_timestamp_ns = ekf_output.timestamp_ns;
        voltages
    }

    #[inline]
    pub fn last_voltages(&self) -> &[f64; PREISACH_AXES] {
        &self.last_output_voltage
    }
}
