use crate::STATE_DIM;
use crate::MEAS_DIM;

#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct Matrix18 {
    pub data: [[f64; STATE_DIM]; STATE_DIM],
}

impl Matrix18 {
    #[inline]
    pub fn zero() -> Self {
        Self { data: [[0.0; STATE_DIM]; STATE_DIM] }
    }

    #[inline]
    pub fn identity() -> Self {
        let mut m = Self::zero();
        for i in 0..STATE_DIM {
            m.data[i][i] = 1.0;
        }
        m
    }

    #[inline]
    pub fn diagonal(vals: [f64; STATE_DIM]) -> Self {
        let mut m = Self::zero();
        for i in 0..STATE_DIM {
            m.data[i][i] = vals[i];
        }
        m
    }

    #[inline]
    pub fn mul_mat(&self, rhs: &Self) -> Self {
        let mut result = Self::zero();
        for i in 0..STATE_DIM {
            for k in 0..STATE_DIM {
                let s = self.data[i][k];
                if s == 0.0 { continue; }
                for j in 0..STATE_DIM {
                    result.data[i][j] += s * rhs.data[k][j];
                }
            }
        }
        result
    }

    #[inline]
    pub fn mul_vec(&self, v: &[f64; STATE_DIM]) -> [f64; STATE_DIM] {
        let mut result = [0.0; STATE_DIM];
        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                result[i] += self.data[i][j] * v[j];
            }
        }
        result
    }

    #[inline]
    pub fn add(&self, rhs: &Self) -> Self {
        let mut result = Self::zero();
        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                result.data[i][j] = self.data[i][j] + rhs.data[i][j];
            }
        }
        result
    }

    #[inline]
    pub fn sub(&self, rhs: &Self) -> Self {
        let mut result = Self::zero();
        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                result.data[i][j] = self.data[i][j] - rhs.data[i][j];
            }
        }
        result
    }

    #[inline]
    pub fn scale(&self, s: f64) -> Self {
        let mut result = Self::zero();
        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                result.data[i][j] = self.data[i][j] * s;
            }
        }
        result
    }

    #[inline]
    pub fn transpose(&self) -> Self {
        let mut result = Self::zero();
        for i in 0..STATE_DIM {
            for j in 0..STATE_DIM {
                result.data[i][j] = self.data[j][i];
            }
        }
        result
    }

    #[inline]
    pub fn diagonal_vals(&self) -> [f64; STATE_DIM] {
        let mut vals = [0.0; STATE_DIM];
        for i in 0..STATE_DIM {
            vals[i] = self.data[i][i];
        }
        vals
    }
}

#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct Matrix6x18 {
    pub data: [[f64; STATE_DIM]; MEAS_DIM],
}

impl Matrix6x18 {
    #[inline]
    pub fn zero() -> Self {
        Self { data: [[0.0; STATE_DIM]; MEAS_DIM] }
    }

    #[inline]
    pub fn mul_mat18(&self, rhs: &Matrix18) -> Matrix6x18 {
        let mut result = Self::zero();
        for i in 0..MEAS_DIM {
            for k in 0..STATE_DIM {
                let s = self.data[i][k];
                if s == 0.0 { continue; }
                for j in 0..STATE_DIM {
                    result.data[i][j] += s * rhs.data[k][j];
                }
            }
        }
        result
    }

    #[inline]
    pub fn mul_vec18(&self, v: &[f64; STATE_DIM]) -> [f64; MEAS_DIM] {
        let mut result = [0.0; MEAS_DIM];
        for i in 0..MEAS_DIM {
            for j in 0..STATE_DIM {
                result[i] += self.data[i][j] * v[j];
            }
        }
        result
    }

    #[inline]
    pub fn transpose(&self) -> Matrix18x6 {
        let mut result = Matrix18x6::zero();
        for i in 0..MEAS_DIM {
            for j in 0..STATE_DIM {
                result.data[j][i] = self.data[i][j];
            }
        }
        result
    }
}

#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct Matrix18x6 {
    pub data: [[f64; MEAS_DIM]; STATE_DIM],
}

impl Matrix18x6 {
    #[inline]
    pub fn zero() -> Self {
        Self { data: [[0.0; MEAS_DIM]; STATE_DIM] }
    }

    #[inline]
    pub fn mul_mat6(&self, rhs: &Matrix6) -> Matrix18x6 {
        let mut result = Self::zero();
        for i in 0..STATE_DIM {
            for k in 0..MEAS_DIM {
                let s = self.data[i][k];
                if s == 0.0 { continue; }
                for j in 0..MEAS_DIM {
                    result.data[i][j] += s * rhs.data[k][j];
                }
            }
        }
        result
    }

    #[inline]
    pub fn mul_vec6(&self, v: &[f64; MEAS_DIM]) -> [f64; STATE_DIM] {
        let mut result = [0.0; STATE_DIM];
        for i in 0..STATE_DIM {
            for j in 0..MEAS_DIM {
                result[i] += self.data[i][j] * v[j];
            }
        }
        result
    }
}

#[repr(C, align(64))]
#[derive(Clone, Copy, Debug)]
pub struct Matrix6 {
    pub data: [[f64; MEAS_DIM]; MEAS_DIM],
}

impl Matrix6 {
    #[inline]
    pub fn zero() -> Self {
        Self { data: [[0.0; MEAS_DIM]; MEAS_DIM] }
    }

    #[inline]
    pub fn identity() -> Self {
        let mut m = Self::zero();
        for i in 0..MEAS_DIM {
            m.data[i][i] = 1.0;
        }
        m
    }

    #[inline]
    pub fn diagonal(vals: [f64; MEAS_DIM]) -> Self {
        let mut m = Self::zero();
        for i in 0..MEAS_DIM {
            m.data[i][i] = vals[i];
        }
        m
    }

    #[inline]
    pub fn add(&self, rhs: &Self) -> Self {
        let mut result = Self::zero();
        for i in 0..MEAS_DIM {
            for j in 0..MEAS_DIM {
                result.data[i][j] = self.data[i][j] + rhs.data[i][j];
            }
        }
        result
    }

    #[inline]
    pub fn invert(&self) -> Option<Self> {
        let mut a = self.data;
        let n = MEAS_DIM;

        for col in 0..n {
            let mut max_row = col;
            let mut max_val = a[col][col].abs();
            for row in (col + 1)..n {
                if a[row][col].abs() > max_val {
                    max_val = a[row][col].abs();
                    max_row = row;
                }
            }

            if max_val < 1e-15 {
                return None;
            }

            if max_row != col {
                for j in 0..n {
                    let tmp = a[col][j];
                    a[col][j] = a[max_row][j];
                    a[max_row][j] = tmp;
                }
            }

            let pivot = a[col][col];
            for j in 0..n {
                a[col][j] /= pivot;
            }

            for row in 0..n {
                if row == col { continue; }
                let factor = a[row][col];
                for j in 0..n {
                    a[row][j] -= factor * a[col][j];
                }
            }
        }

        Some(Self { data: a })
    }
}
