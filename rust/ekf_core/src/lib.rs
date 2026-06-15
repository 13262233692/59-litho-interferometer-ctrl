pub mod state;
pub mod matrix;
pub mod dynamics;
pub mod measurement;
pub mod ekf;
pub mod ffi;
pub mod hysteresis;
pub mod feedforward;

pub const STATE_DIM: usize = 18;
pub const MEAS_DIM: usize = 6;

pub use state::StateVector18;
pub use matrix::Matrix18;
pub use dynamics::VCMDynamics;
pub use measurement::InterferometerMeasurement;
pub use ekf::ExtendedKalmanFilter;
pub use hysteresis::{PreisachModel, PreisachAxisState, PREISACH_AXES};
pub use feedforward::{PiezoFeedforward, FeedforwardAxisParams};
