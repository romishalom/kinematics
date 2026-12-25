use crate::common::{validate_finite, validate_time, validate_tol, MotionError, MotionResult, DEFAULT_TOL};
use crate::motion1d::Motion1D;
use crate::motion2d::Motion2D;
use crate::motion3d::Motion3D;

pub const DEFAULT_GRAVITY: f64 = 9.80665;

/// Common 1D constant-acceleration motion models.
pub struct Model1D;

impl Model1D {
    /// Uniform motion at constant velocity (`accel = 0.0`).
    pub fn uniform(initial_pos: f64, vel: f64) -> MotionResult<Motion1D> {
        Motion1D::linear(initial_pos, vel)
    }

    /// 1D vertical free fall where `accel = -gravity` (positive axis points upward).
    pub fn free_fall_up(initial_height: f64, initial_vel_up: f64, gravity: f64) -> MotionResult<Motion1D> {
        let g = validate_finite(gravity)?;
        Motion1D::new(initial_height, initial_vel_up, -g)
    }

    /// 1D vertical drop starting from rest (`initial_vel = 0.0`) with downward acceleration `accel`.
    pub fn drop(initial_pos: f64, accel: f64) -> MotionResult<Motion1D> {
        Motion1D::at_rest(initial_pos, accel)
    }

    /// Constant deceleration bringing an object with `initial_vel` to rest at `stopping_dist >= 0.0`.
    pub fn braking_over_distance(
        initial_pos: f64,
        initial_vel: f64,
        stopping_dist: f64,
        tol: f64,
    ) -> MotionResult<Motion1D> {
        let v0 = validate_finite(initial_vel)?;
        let d = validate_time(stopping_dist)?;
        let tol = validate_tol(tol)?;

        if d <= tol {
            if v0.abs() <= tol {
                return Motion1D::new(initial_pos, 0.0, 0.0);
            }
            return Err(MotionError::InvalidTimeRange);
        }

        // v^2 = v0^2 + 2 * a * d => a = -v0^2 / (2 * d)
        let accel = -(v0.powi(2)) / (2.0 * d);
        Motion1D::new(initial_pos, v0, accel)
    }
}

/// Common 2D constant-acceleration motion models.
pub struct Model2D;

impl Model2D {
    /// Uniform 2D motion at constant velocity (`accel = [0.0, 0.0]`).
    pub fn uniform(initial_pos: [f64; 2], vel: [f64; 2]) -> MotionResult<Motion2D> {
        Motion2D::linear(initial_pos, vel)
    }

    /// 2D projectile motion in the `(x, y)` plane with `y` upward and gravity `g` downward.
    pub fn projectile(
        initial_pos: [f64; 2],
        launch_speed: f64,
        angle_rad: f64,
        gravity: f64,
    ) -> MotionResult<Motion2D> {
        let speed = validate_finite(launch_speed)?;
        let angle = validate_finite(angle_rad)?;
        let g = validate_finite(gravity)?;

        let vx = speed * angle.cos();
        let vy = speed * angle.sin();
        Motion2D::new(initial_pos, [vx, vy], [0.0, -g])
    }

    /// 2D projectile motion initialized directly from a velocity vector.
    pub fn projectile_from_vel(
        initial_pos: [f64; 2],
        initial_vel: [f64; 2],
        gravity: f64,
    ) -> MotionResult<Motion2D> {
        let g = validate_finite(gravity)?;
        Motion2D::new(initial_pos, initial_vel, [0.0, -g])
    }
}

/// Common 3D constant-acceleration motion models.
pub struct Model3D;

impl Model3D {
    /// Uniform 3D motion at constant velocity (`accel = [0.0, 0.0, 0.0]`).
    pub fn uniform(initial_pos: [f64; 3], vel: [f64; 3]) -> MotionResult<Motion3D> {
        Motion3D::linear(initial_pos, vel)
    }

    /// 3D projectile motion where `z` is vertical (upward positive) and gravity acts along `-z`.
    pub fn projectile(
        initial_pos: [f64; 3],
        initial_vel: [f64; 3],
        gravity: f64,
    ) -> MotionResult<Motion3D> {
        let g = validate_finite(gravity)?;
        Motion3D::new(initial_pos, initial_vel, [0.0, 0.0, -g])
    }

    /// 3D constant-acceleration model with explicit acceleration vector.
    pub fn constant_accel(
        initial_pos: [f64; 3],
        initial_vel: [f64; 3],
        accel: [f64; 3],
    ) -> MotionResult<Motion3D> {
        Motion3D::new(initial_pos, initial_vel, accel)
    }
}

/// Helper to create a standard gravity projectile model using `DEFAULT_TOL` where needed.
pub fn default_gravity_projectile_2d(
    initial_pos: [f64; 2],
    launch_speed: f64,
    angle_rad: f64,
) -> MotionResult<Motion2D> {
    let _ = DEFAULT_TOL;
    Model2D::projectile(initial_pos, launch_speed, angle_rad, DEFAULT_GRAVITY)
}