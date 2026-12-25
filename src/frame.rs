use crate::common::{validate_time, MotionError, MotionResult};
use crate::motion1d::{Motion1D, State1D};
use crate::motion2d::{Motion2D, State2D};
use crate::motion3d::{Motion3D, State3D};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame1D {
    pub origin: Motion1D,
}

impl Frame1D {
    pub fn new(origin: Motion1D) -> Self {
        Self { origin }
    }

    pub fn stationary(pos: f64) -> MotionResult<Self> {
        Ok(Self {
            origin: Motion1D::linear(pos, 0.0)?,
        })
    }

    pub fn inertial(pos: f64, vel: f64) -> MotionResult<Self> {
        Ok(Self {
            origin: Motion1D::linear(pos, vel)?,
        })
    }

    /// Converts a state expressed in the base frame into this frame at `state.time`.
    pub fn state_from_base(&self, state: State1D) -> MotionResult<State1D> {
        let t = validate_time(state.time)?;
        let f_pos = self.origin.pos_at(t)?;
        let f_vel = self.origin.vel_at(t)?;
        Ok(State1D {
            pos: state.pos - f_pos,
            vel: state.vel - f_vel,
            accel: state.accel - self.origin.accel,
            time: t,
        })
    }

    /// Converts a state expressed in this frame back into the base frame at `state.time`.
    pub fn state_to_base(&self, state: State1D) -> MotionResult<State1D> {
        let t = validate_time(state.time)?;
        let f_pos = self.origin.pos_at(t)?;
        let f_vel = self.origin.vel_at(t)?;
        Ok(State1D {
            pos: state.pos + f_pos,
            vel: state.vel + f_vel,
            accel: state.accel + self.origin.accel,
            time: t,
        })
    }

    /// Expresses a base-frame motion inside this frame.
    pub fn motion_from_base(&self, motion: Motion1D) -> MotionResult<Motion1D> {
        Motion1D::new(
            motion.initial_pos - self.origin.initial_pos,
            motion.initial_vel - self.origin.initial_vel,
            motion.accel - self.origin.accel,
        )
    }

    /// Expresses a motion defined in this frame back in the base frame.
    pub fn motion_to_base(&self, motion: Motion1D) -> MotionResult<Motion1D> {
        Motion1D::new(
            motion.initial_pos + self.origin.initial_pos,
            motion.initial_vel + self.origin.initial_vel,
            motion.accel + self.origin.accel,
        )
    }

    /// Returns the motion of `target` as observed from `observer` in the same base frame.
    pub fn relative_motion(observer: &Motion1D, target: &Motion1D) -> MotionResult<Motion1D> {
        Motion1D::new(
            target.initial_pos - observer.initial_pos,
            target.initial_vel - observer.initial_vel,
            target.accel - observer.accel,
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame2D {
    pub origin: Motion2D,
}

impl Frame2D {
    pub fn new(origin: Motion2D) -> Self {
        Self { origin }
    }

    pub fn stationary(pos: [f64; 2]) -> MotionResult<Self> {
        Ok(Self {
            origin: Motion2D::linear(pos, [0.0, 0.0])?,
        })
    }

    pub fn inertial(pos: [f64; 2], vel: [f64; 2]) -> MotionResult<Self> {
        Ok(Self {
            origin: Motion2D::linear(pos, vel)?,
        })
    }

    pub fn state_from_base(&self, state: State2D) -> MotionResult<State2D> {
        let t = validate_time(state.time)?;
        let f_pos = self.origin.pos_at(t)?;
        let f_vel = self.origin.vel_at(t)?;
        Ok(State2D {
            pos: sub2(state.pos, f_pos),
            vel: sub2(state.vel, f_vel),
            accel: sub2(state.accel, self.origin.accel),
            time: t,
        })
    }

    pub fn state_to_base(&self, state: State2D) -> MotionResult<State2D> {
        let t = validate_time(state.time)?;
        let f_pos = self.origin.pos_at(t)?;
        let f_vel = self.origin.vel_at(t)?;
        Ok(State2D {
            pos: add2(state.pos, f_pos),
            vel: add2(state.vel, f_vel),
            accel: add2(state.accel, self.origin.accel),
            time: t,
        })
    }

    pub fn motion_from_base(&self, motion: Motion2D) -> MotionResult<Motion2D> {
        Motion2D::new(
            sub2(motion.initial_pos, self.origin.initial_pos),
            sub2(motion.initial_vel, self.origin.initial_vel),
            sub2(motion.accel, self.origin.accel),
        )
    }

    pub fn motion_to_base(&self, motion: Motion2D) -> MotionResult<Motion2D> {
        Motion2D::new(
            add2(motion.initial_pos, self.origin.initial_pos),
            add2(motion.initial_vel, self.origin.initial_vel),
            add2(motion.accel, self.origin.accel),
        )
    }

    pub fn relative_motion(observer: &Motion2D, target: &Motion2D) -> MotionResult<Motion2D> {
        Motion2D::new(
            sub2(target.initial_pos, observer.initial_pos),
            sub2(target.initial_vel, observer.initial_vel),
            sub2(target.accel, observer.accel),
        )
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame3D {
    pub origin: Motion3D,
}

impl Frame3D {
    pub fn new(origin: Motion3D) -> Self {
        Self { origin }
    }

    pub fn stationary(pos: [f64; 3]) -> MotionResult<Self> {
        Ok(Self {
            origin: Motion3D::linear(pos, [0.0, 0.0, 0.0])?,
        })
    }

    pub fn inertial(pos: [f64; 3], vel: [f64; 3]) -> MotionResult<Self> {
        Ok(Self {
            origin: Motion3D::linear(pos, vel)?,
        })
    }

    pub fn state_from_base(&self, state: State3D) -> MotionResult<State3D> {
        let t = validate_time(state.time)?;
        let f_pos = self.origin.pos_at(t)?;
        let f_vel = self.origin.vel_at(t)?;
        Ok(State3D {
            pos: sub3(state.pos, f_pos),
            vel: sub3(state.vel, f_vel),
            accel: sub3(state.accel, self.origin.accel),
            time: t,
        })
    }

    pub fn state_to_base(&self, state: State3D) -> MotionResult<State3D> {
        let t = validate_time(state.time)?;
        let f_pos = self.origin.pos_at(t)?;
        let f_vel = self.origin.vel_at(t)?;
        Ok(State3D {
            pos: add3(state.pos, f_pos),
            vel: add3(state.vel, f_vel),
            accel: add3(state.accel, self.origin.accel),
            time: t,
        })
    }

    pub fn motion_from_base(&self, motion: Motion3D) -> MotionResult<Motion3D> {
        Motion3D::new(
            sub3(motion.initial_pos, self.origin.initial_pos),
            sub3(motion.initial_vel, self.origin.initial_vel),
            sub3(motion.accel, self.origin.accel),
        )
    }

    pub fn motion_to_base(&self, motion: Motion3D) -> MotionResult<Motion3D> {
        Motion3D::new(
            add3(motion.initial_pos, self.origin.initial_pos),
            add3(motion.initial_vel, self.origin.initial_vel),
            add3(motion.accel, self.origin.accel),
        )
    }

    pub fn relative_motion(observer: &Motion3D, target: &Motion3D) -> MotionResult<Motion3D> {
        Motion3D::new(
            sub3(target.initial_pos, observer.initial_pos),
            sub3(target.initial_vel, observer.initial_vel),
            sub3(target.accel, observer.accel),
        )
    }
}

pub fn ensure_consistent_time(t1: f64, t2: f64) -> MotionResult<f64> {
    let a = validate_time(t1)?;
    let b = validate_time(t2)?;
    if (a - b).abs() > crate::common::DEFAULT_TOL {
        return Err(MotionError::InvalidTimeRange);
    }
    Ok(a)
}

fn add2(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] + b[0], a[1] + b[1]]
}

fn sub2(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}