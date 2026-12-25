pub mod common;
pub mod frame;
pub mod models;
pub mod motion1d;
pub mod motion2d;
pub mod motion3d;
pub mod trajectory;

pub use common::{
    MotionError, MotionResult, Occurrence, TimeRange, DEFAULT_TOL,
};
pub use frame::{Frame1D, Frame2D, Frame3D};
pub use models::{Model1D, Model2D, Model3D, DEFAULT_GRAVITY};
pub use motion1d::{Motion1D, State1D};
pub use motion2d::{Motion2D, State2D};
pub use motion3d::{Motion3D, State3D};
pub use trajectory::{Trajectory1D, Trajectory2D, Trajectory3D};