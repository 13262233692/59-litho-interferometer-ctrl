use core::ops::{Deref, DerefMut};

pub const PREISACH_AXES: usize = 6;
pub const PREISACH_GRID_SIZE: usize = 32;
pub const PREISACH_VOLTAGE_MIN: f64 = -10.0;
pub const PREISACH_VOLTAGE_MAX: f64 = 10.0;
pub const PREISACH_DEFAULT_SATURATION_DISP_NM: f64 = 1000.0;

#[inline]
fn preisach_grid_point(i: usize) -> f64 {
    debug_assert!(i < PREISACH_GRID_SIZE);
    let t = (i as f64) / ((PREISACH_GRID_SIZE - 1) as f64);
    let t_sq = t * t;
    PREISACH_VOLTAGE_MIN + (PREISACH_VOLTAGE_MAX - PREISACH_VOLTAGE_MIN)
        * (0.15 * t + 0.85 * t_sq * t)
}

const PREISACH_WEIGHT_SIZE: usize =
    PREISACH_GRID_SIZE * (PREISACH_GRID_SIZE + 1) / 2;

#[repr(C, align(8))]
#[derive(Clone, Copy)]
pub struct PreisachAxisState {
    pub last_voltage: f64,
    pub last_displacement_nm: f64,
    pub hysteresis_memory: [f64; PREISACH_WEIGHT_SIZE],
    pub alpha_grid: [f64; PREISACH_GRID_SIZE],
    pub beta_grid: [f64; PREISACH_GRID_SIZE],
    pub k_up: [f64; PREISACH_GRID_SIZE],
    pub k_down: [f64; PREISACH_GRID_SIZE],
    pub weight: [f64; PREISACH_WEIGHT_SIZE],
}

impl Default for PreisachAxisState {
    fn default() -> Self {
        let mut s = Self {
            last_voltage: 0.0,
            last_displacement_nm: 0.0,
            hysteresis_memory: [0.0; PREISACH_WEIGHT_SIZE],
            alpha_grid: [0.0; PREISACH_GRID_SIZE],
            beta_grid: [0.0; PREISACH_GRID_SIZE],
            k_up: [0.0; PREISACH_GRID_SIZE],
            k_down: [0.0; PREISACH_GRID_SIZE],
            weight: [0.0; PREISACH_WEIGHT_SIZE],
        };
        s.initialize_default();
        s
    }
}

impl PreisachAxisState {
    pub fn initialize_default(&mut self) {
        for i in 0..PREISACH_GRID_SIZE {
            let v = preisach_grid_point(i);
            self.alpha_grid[i] = v;
            self.beta_grid[i] = -v;
            let norm_v = v.abs() / PREISACH_VOLTAGE_MAX;
            let k_base = PREISACH_DEFAULT_SATURATION_DISP_NM / PREISACH_VOLTAGE_MAX;
            let hyst = 0.18 * norm_v * norm_v;
            self.k_up[i] = k_base * (1.0 + hyst);
            self.k_down[i] = k_base * (1.0 - hyst);
        }

        let mut idx = 0usize;
        for i in 0..PREISACH_GRID_SIZE {
            for j in 0..=i {
                if idx >= self.weight.len() { break; }
                let alpha = self.alpha_grid[i];
                let beta = self.beta_grid[j];
                let center = (alpha + beta) * 0.5;
                let width = alpha - beta;
                let sigma = (PREISACH_VOLTAGE_MAX - PREISACH_VOLTAGE_MIN) * 0.3;
                let gauss = (-center * center / (2.0 * sigma * sigma)).exp();
                let width_factor = if width > 0.0 { (width / sigma).min(1.0) } else { 0.0 };
                self.weight[idx] = gauss * width_factor * 1.0 / (PREISACH_GRID_SIZE as f64);
                idx += 1;
            }
        }

        self.last_voltage = 0.0;
        self.last_displacement_nm = 0.0;
        for m in &mut self.hysteresis_memory {
            *m = 0.0;
        }
    }

    pub fn with_params(
        &mut self,
        saturation_disp_nm: f64,
        hysteresis_coeff: f64,
        gauss_sigma: f64,
    ) {
        for i in 0..PREISACH_GRID_SIZE {
            let v = preisach_grid_point(i);
            self.alpha_grid[i] = v;
            self.beta_grid[i] = -v;
            let norm_v = v.abs() / PREISACH_VOLTAGE_MAX;
            let k_base = saturation_disp_nm / PREISACH_VOLTAGE_MAX;
            let hyst = hysteresis_coeff * norm_v * norm_v;
            self.k_up[i] = k_base * (1.0 + hyst);
            self.k_down[i] = k_base * (1.0 - hyst);
        }

        let mut idx = 0usize;
        let sigma = gauss_sigma;
        for i in 0..PREISACH_GRID_SIZE {
            for j in 0..=i {
                if idx >= self.weight.len() { break; }
                let alpha = self.alpha_grid[i];
                let beta = self.beta_grid[j];
                let center = (alpha + beta) * 0.5;
                let width = alpha - beta;
                let gauss = (-center * center / (2.0 * sigma * sigma)).exp();
                let width_factor = if width > 0.0 { (width / sigma).min(1.0) } else { 0.0 };
                self.weight[idx] = gauss * width_factor * 1.0 / (PREISACH_GRID_SIZE as f64);
                self.hysteresis_memory[idx] = 0.0;
                idx += 1;
            }
        }
    }

    #[inline]
    fn relay_output(
        &mut self,
        voltage: f64,
        alpha: f64,
        beta: f64,
        last_v: f64,
    ) -> f64 {
        if voltage >= alpha {
            return 1.0;
        }
        if voltage <= beta {
            return 0.0;
        }
        if last_v >= alpha {
            return 1.0;
        }
        if last_v <= beta {
            return 0.0;
        }
        if voltage > last_v {
            if voltage > (alpha + beta) * 0.5 {
                1.0
            } else {
                0.0
            }
        } else {
            if voltage < (alpha + beta) * 0.5 {
                0.0
            } else {
                1.0
            }
        }
    }

    pub fn forward(&mut self, voltage: f64) -> f64 {
        let last_v = self.last_voltage;
        let mut displacement = 0.0f64;

        let mut idx = 0usize;
        for i in 0..PREISACH_GRID_SIZE {
            for j in 0..=i {
                if idx >= self.weight.len() { break; }
                let alpha = self.alpha_grid[i];
                let beta = self.beta_grid[j];
                let relay = self.relay_output(voltage, alpha, beta, last_v);
                self.hysteresis_memory[idx] = relay;
                let k_avg = (self.k_up[i] + self.k_down[j]) * 0.5;
                displacement += self.weight[idx] * relay * k_avg * (alpha - beta);
                idx += 1;
            }
        }

        displacement = displacement.clamp(
            -PREISACH_DEFAULT_SATURATION_DISP_NM,
            PREISACH_DEFAULT_SATURATION_DISP_NM,
        );

        self.last_voltage = voltage;
        self.last_displacement_nm = displacement;
        displacement
    }

    pub fn inverse(&mut self, target_displacement_nm: f64, dt_ns: u64) -> f64 {
        let target = target_displacement_nm.clamp(
            -PREISACH_DEFAULT_SATURATION_DISP_NM,
            PREISACH_DEFAULT_SATURATION_DISP_NM,
        );

        let mut v_low = PREISACH_VOLTAGE_MIN;
        let mut v_high = PREISACH_VOLTAGE_MAX;

        let mut saved_memory = [0.0f64; PREISACH_WEIGHT_SIZE];
        let saved_last_voltage = self.last_voltage;
        let saved_last_disp = self.last_displacement_nm;
        saved_memory.copy_from_slice(&self.hysteresis_memory);

        for _ in 0..8 {
            self.hysteresis_memory.copy_from_slice(&saved_memory);
            self.last_voltage = saved_last_voltage;
            self.last_displacement_nm = saved_last_disp;
            let v_mid = (v_low + v_high) * 0.5;
            let disp = self.forward(v_mid);
            if disp < target {
                v_low = v_mid;
            } else {
                v_high = v_mid;
            }
        }

        self.hysteresis_memory.copy_from_slice(&saved_memory);
        self.last_voltage = saved_last_voltage;
        self.last_displacement_nm = saved_last_disp;

        let base_voltage = (v_low + v_high) * 0.5;

        let dt_sec = (dt_ns as f64) * 1e-9;
        let delta_disp = target - saved_last_disp;
        let velocity = if dt_sec > 0.0 { delta_disp / dt_sec } else { 0.0 };

        let creep_compensation = if velocity.abs() > 1e-12 {
            let norm_v = (velocity / PREISACH_DEFAULT_SATURATION_DISP_NM).signum()
                * (velocity.abs() / PREISACH_DEFAULT_SATURATION_DISP_NM).sqrt();
            0.08 * norm_v * PREISACH_VOLTAGE_MAX
        } else {
            0.0
        };

        (base_voltage + creep_compensation).clamp(PREISACH_VOLTAGE_MIN, PREISACH_VOLTAGE_MAX)
    }
}

#[repr(C, align(64))]
pub struct PreisachModel {
    axes: [PreisachAxisState; PREISACH_AXES],
}

impl Default for PreisachModel {
    fn default() -> Self {
        Self {
            axes: [PreisachAxisState::default(); PREISACH_AXES],
        }
    }
}

impl Deref for PreisachModel {
    type Target = [PreisachAxisState; PREISACH_AXES];
    fn deref(&self) -> &Self::Target {
        &self.axes
    }
}

impl DerefMut for PreisachModel {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.axes
    }
}

impl PreisachModel {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_axis_params(
        &mut self,
        axis: usize,
        saturation_disp_nm: f64,
        hysteresis_coeff: f64,
        gauss_sigma: f64,
    ) {
        if axis < PREISACH_AXES {
            self.axes[axis].with_params(saturation_disp_nm, hysteresis_coeff, gauss_sigma);
        }
    }

    #[inline]
    pub fn forward_axis(&mut self, axis: usize, voltage: f64) -> f64 {
        debug_assert!(axis < PREISACH_AXES);
        self.axes[axis].forward(voltage)
    }

    #[inline]
    pub fn inverse_axis(&mut self, axis: usize, target_disp_nm: f64, dt_ns: u64) -> f64 {
        debug_assert!(axis < PREISACH_AXES);
        self.axes[axis].inverse(target_disp_nm, dt_ns)
    }

    pub fn forward_all(&mut self, voltages: &[f64; PREISACH_AXES]) -> [f64; PREISACH_AXES] {
        let mut out = [0.0f64; PREISACH_AXES];
        for i in 0..PREISACH_AXES {
            out[i] = self.axes[i].forward(voltages[i]);
        }
        out
    }

    pub fn inverse_all(
        &mut self,
        target_displacements_nm: &[f64; PREISACH_AXES],
        dt_ns: u64,
    ) -> [f64; PREISACH_AXES] {
        let mut voltages = [0.0f64; PREISACH_AXES];
        for i in 0..PREISACH_AXES {
            voltages[i] = self.axes[i].inverse(target_displacements_nm[i], dt_ns);
        }
        voltages
    }
}
