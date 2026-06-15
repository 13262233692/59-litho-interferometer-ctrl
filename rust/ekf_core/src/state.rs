use crate::STATE_DIM;

#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct StateVector18 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub vx: f64,
    pub vy: f64,
    pub vz: f64,
    pub ax: f64,
    pub ay: f64,
    pub az: f64,
    pub theta_x: f64,
    pub theta_y: f64,
    pub theta_z: f64,
    pub omega_x: f64,
    pub omega_y: f64,
    pub omega_z: f64,
    pub fvcm_x: f64,
    pub fvcm_y: f64,
    pub fvcm_z: f64,
}

impl StateVector18 {
    #[inline]
    pub fn zero() -> Self {
        Self {
            x: 0.0, y: 0.0, z: 0.0,
            vx: 0.0, vy: 0.0, vz: 0.0,
            ax: 0.0, ay: 0.0, az: 0.0,
            theta_x: 0.0, theta_y: 0.0, theta_z: 0.0,
            omega_x: 0.0, omega_y: 0.0, omega_z: 0.0,
            fvcm_x: 0.0, fvcm_y: 0.0, fvcm_z: 0.0,
        }
    }

    #[inline]
    pub fn as_array(&self) -> [f64; STATE_DIM] {
        [
            self.x, self.y, self.z,
            self.vx, self.vy, self.vz,
            self.ax, self.ay, self.az,
            self.theta_x, self.theta_y, self.theta_z,
            self.omega_x, self.omega_y, self.omega_z,
            self.fvcm_x, self.fvcm_y, self.fvcm_z,
        ]
    }

    #[inline]
    pub fn from_array(arr: [f64; STATE_DIM]) -> Self {
        Self {
            x: arr[0], y: arr[1], z: arr[2],
            vx: arr[3], vy: arr[4], vz: arr[5],
            ax: arr[6], ay: arr[7], az: arr[8],
            theta_x: arr[9], theta_y: arr[10], theta_z: arr[11],
            omega_x: arr[12], omega_y: arr[13], omega_z: arr[14],
            fvcm_x: arr[15], fvcm_y: arr[16], fvcm_z: arr[17],
        }
    }

    #[inline]
    pub fn position(&self) -> [f64; 3] {
        [self.x, self.y, self.z]
    }

    #[inline]
    pub fn velocity(&self) -> [f64; 3] {
        [self.vx, self.vy, self.vz]
    }

    #[inline]
    pub fn acceleration(&self) -> [f64; 3] {
        [self.ax, self.ay, self.az]
    }

    #[inline]
    pub fn angles(&self) -> [f64; 3] {
        [self.theta_x, self.theta_y, self.theta_z]
    }

    #[inline]
    pub fn angular_velocity(&self) -> [f64; 3] {
        [self.omega_x, self.omega_y, self.omega_z]
    }

    #[inline]
    pub fn vcm_forces(&self) -> [f64; 3] {
        [self.fvcm_x, self.fvcm_y, self.fvcm_z]
    }
}

impl Default for StateVector18 {
    fn default() -> Self {
        Self::zero()
    }
}
