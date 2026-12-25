use crate::common::{
    validate_finite, validate_tol, MotionError, MotionResult, Occurrence, TimeRange,
    DEFAULT_TOL,
};
use crate::motion1d::{Motion1D, State1D};
use crate::motion2d::{Motion2D, State2D};
use crate::motion3d::{Motion3D, State3D};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Trajectory1D {
    pub motion: Motion1D,
    pub range: TimeRange,
}

impl Trajectory1D {
    pub fn new(motion: Motion1D, range: TimeRange) -> Self {
        Self { motion, range }
    }

    pub fn from_duration(motion: Motion1D, duration: f64) -> MotionResult<Self> {
        let range = TimeRange::new(0.0, duration)?;
        Ok(Self { motion, range })
    }

    pub fn start_state(&self) -> MotionResult<State1D> {
        self.motion.state_at(self.range.start)
    }

    pub fn end_state(&self) -> MotionResult<State1D> {
        self.motion.state_at(self.range.end)
    }

    pub fn sample_states(&self, steps: usize) -> MotionResult<Vec<State1D>> {
        if steps == 0 {
            return Err(MotionError::InvalidTimeRange);
        }
        let mut out = Vec::with_capacity(steps + 1);
        let dt = self.range.duration() / (steps as f64);
        for i in 0..=steps {
            let t = if i == steps {
                self.range.end
            } else {
                self.range.start + dt * (i as f64)
            };
            out.push(self.motion.state_at(t)?);
        }
        Ok(out)
    }

    /// Total distance traveled along the path within `self.range` (includes turnaround if inside).
    pub fn arc_length_with_tol(&self, tol: f64) -> MotionResult<f64> {
        let tol = validate_tol(tol)?;
        let p_start = self.motion.pos_at(self.range.start)?;
        let p_end = self.motion.pos_at(self.range.end)?;

        if let Ok(Occurrence::Once(t_stop)) = self.motion.time_to_stop_with_tol(tol) {
            if self.range.contains(t_stop) {
                let p_turn = self.motion.pos_at(t_stop)?;
                return Ok((p_turn - p_start).abs() + (p_end - p_turn).abs());
            }
        }

        Ok((p_end - p_start).abs())
    }

    pub fn arc_length(&self) -> MotionResult<f64> {
        self.arc_length_with_tol(DEFAULT_TOL)
    }

    pub fn times_for_pos_with_tol(&self, pos: f64, tol: f64) -> MotionResult<Occurrence> {
        self.motion.times_for_pos_in_with_tol(pos, self.range, tol)
    }

    pub fn times_for_pos(&self, pos: f64) -> MotionResult<Occurrence> {
        self.times_for_pos_with_tol(pos, DEFAULT_TOL)
    }

    pub fn times_for_vel_with_tol(&self, vel: f64, tol: f64) -> MotionResult<Occurrence> {
        let occ = self.motion.times_for_vel_with_tol(vel, tol)?;
        Ok(occ.filter(|t| self.range.contains(t)))
    }

    pub fn times_for_vel(&self, vel: f64) -> MotionResult<Occurrence> {
        self.times_for_vel_with_tol(vel, DEFAULT_TOL)
    }

    /// Returns the time in `self.range` where `pos_at(t)` is closest to `target_pos`.
    pub fn closest_pos_time(&self, target_pos: f64) -> MotionResult<f64> {
        let target = validate_finite(target_pos)?;
        let mut best_t = self.range.start;
        let mut best_dist = (self.motion.pos_at(best_t)? - target).abs();

        // Check endpoints
        let end_dist = (self.motion.pos_at(self.range.end)? - target).abs();
        if end_dist < best_dist {
            best_dist = end_dist;
            best_t = self.range.end;
        }

        // Check turnaround inside range if present
        if let Ok(Occurrence::Once(t_stop)) = self.motion.time_to_stop() {
            if self.range.contains(t_stop) {
                let d = (self.motion.pos_at(t_stop)? - target).abs();
                if d < best_dist {
                    best_dist = d;
                    best_t = t_stop;
                }
            }
        }

        // Check exact hits if any
        match self.times_for_pos(target)? {
            Occurrence::Once(t) => return Ok(t),
            Occurrence::Twice(t1, t2) => {
                let d1 = (self.motion.pos_at(t1)? - target).abs();
                let d2 = (self.motion.pos_at(t2)? - target).abs();
                if d1 <= d2 && d1 <= best_dist {
                    return Ok(t1);
                } else if d2 <= best_dist {
                    return Ok(t2);
                }
            }
            Occurrence::Always => return Ok(self.range.start),
            Occurrence::Never => {}
        }

        Ok(best_t)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Trajectory2D {
    pub motion: Motion2D,
    pub range: TimeRange,
}

impl Trajectory2D {
    pub fn new(motion: Motion2D, range: TimeRange) -> Self {
        Self { motion, range }
    }

    pub fn from_duration(motion: Motion2D, duration: f64) -> MotionResult<Self> {
        let range = TimeRange::new(0.0, duration)?;
        Ok(Self { motion, range })
    }

    pub fn start_state(&self) -> MotionResult<State2D> {
        self.motion.state_at(self.range.start)
    }

    pub fn end_state(&self) -> MotionResult<State2D> {
        self.motion.state_at(self.range.end)
    }

    pub fn sample_states(&self, steps: usize) -> MotionResult<Vec<State2D>> {
        if steps == 0 {
            return Err(MotionError::InvalidTimeRange);
        }
        let mut out = Vec::with_capacity(steps + 1);
        let dt = self.range.duration() / (steps as f64);
        for i in 0..=steps {
            let t = if i == steps {
                self.range.end
            } else {
                self.range.start + dt * (i as f64)
            };
            out.push(self.motion.state_at(t)?);
        }
        Ok(out)
    }

    /// Approximates arc length over `self.range` using composite Simpson's rule on speed.
    pub fn arc_length_with_steps(&self, steps: usize) -> MotionResult<f64> {
        if steps == 0 || steps % 2 != 0 {
            return Err(MotionError::InvalidTimeRange);
        }
        let a = self.range.start;
        let b = self.range.end;
        if (b - a) == 0.0 {
            return Ok(0.0);
        }
        let h = (b - a) / (steps as f64);
        let mut sum = self.motion.speed_at(a)? + self.motion.speed_at(b)?;
        for i in 1..steps {
            let t = a + h * (i as f64);
            let coeff = if i % 2 == 0 { 2.0 } else { 4.0 };
            sum += coeff * self.motion.speed_at(t)?;
        }
        Ok(sum * h / 3.0)
    }

    pub fn arc_length(&self) -> MotionResult<f64> {
        self.arc_length_with_steps(200)
    }

    pub fn times_for_pos_with_tol(&self, pos: [f64; 2], tol: f64) -> MotionResult<Occurrence> {
        self.motion.times_for_pos_in_with_tol(pos, self.range, tol)
    }

    pub fn times_for_pos(&self, pos: [f64; 2]) -> MotionResult<Occurrence> {
        self.times_for_pos_with_tol(pos, DEFAULT_TOL)
    }

    pub fn times_for_vel_with_tol(&self, vel: [f64; 2], tol: f64) -> MotionResult<Occurrence> {
        let occ = self.motion.times_for_vel_with_tol(vel, tol)?;
        Ok(occ.filter(|t| self.range.contains(t)))
    }

    pub fn times_for_vel(&self, vel: [f64; 2]) -> MotionResult<Occurrence> {
        self.times_for_vel_with_tol(vel, DEFAULT_TOL)
    }

    pub fn times_for_speed_with_tol(&self, speed: f64, tol: f64) -> MotionResult<Occurrence> {
        let occ = self.motion.times_for_speed_with_tol(speed, tol)?;
        Ok(occ.filter(|t| self.range.contains(t)))
    }

    pub fn times_for_speed(&self, speed: f64) -> MotionResult<Occurrence> {
        self.times_for_speed_with_tol(speed, DEFAULT_TOL)
    }

    pub fn closest_pos_time(&self, target_pos: [f64; 2], samples: usize) -> MotionResult<f64> {
        validate_finite(target_pos[0])?;
        validate_finite(target_pos[1])?;
        if samples == 0 {
            return Err(MotionError::InvalidTimeRange);
        }

        let mut best_t = self.range.start;
        let mut best_dist_sq = dist_sq_2d(self.motion.pos_at(best_t)?, target_pos);
        let dt = self.range.duration() / (samples as f64);

        for i in 1..=samples {
            let t = if i == samples {
                self.range.end
            } else {
                self.range.start + dt * (i as f64)
            };
            let d_sq = dist_sq_2d(self.motion.pos_at(t)?, target_pos);
            if d_sq < best_dist_sq {
                best_dist_sq = d_sq;
                best_t = t;
            }
        }
        Ok(best_t)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Trajectory3D {
    pub motion: Motion3D,
    pub range: TimeRange,
}

impl Trajectory3D {
    pub fn new(motion: Motion3D, range: TimeRange) -> Self {
        Self { motion, range }
    }

    pub fn from_duration(motion: Motion3D, duration: f64) -> MotionResult<Self> {
        let range = TimeRange::new(0.0, duration)?;
        Ok(Self { motion, range })
    }

    pub fn start_state(&self) -> MotionResult<State3D> {
        self.motion.state_at(self.range.start)
    }

    pub fn end_state(&self) -> MotionResult<State3D> {
        self.motion.state_at(self.range.end)
    }

    pub fn sample_states(&self, steps: usize) -> MotionResult<Vec<State3D>> {
        if steps == 0 {
            return Err(MotionError::InvalidTimeRange);
        }
        let mut out = Vec::with_capacity(steps + 1);
        let dt = self.range.duration() / (steps as f64);
        for i in 0..=steps {
            let t = if i == steps {
                self.range.end
            } else {
                self.range.start + dt * (i as f64)
            };
            out.push(self.motion.state_at(t)?);
        }
        Ok(out)
    }

    /// Approximates arc length over `self.range` using composite Simpson's rule on speed.
    pub fn arc_length_with_steps(&self, steps: usize) -> MotionResult<f64> {
        if steps == 0 || steps % 2 != 0 {
            return Err(MotionError::InvalidTimeRange);
        }
        let a = self.range.start;
        let b = self.range.end;
        if (b - a) == 0.0 {
            return Ok(0.0);
        }
        let h = (b - a) / (steps as f64);
        let mut sum = self.motion.speed_at(a)? + self.motion.speed_at(b)?;
        for i in 1..steps {
            let t = a + h * (i as f64);
            let coeff = if i % 2 == 0 { 2.0 } else { 4.0 };
            sum += coeff * self.motion.speed_at(t)?;
        }
        Ok(sum * h / 3.0)
    }

    pub fn arc_length(&self) -> MotionResult<f64> {
        self.arc_length_with_steps(200)
    }

    pub fn times_for_pos_with_tol(&self, pos: [f64; 3], tol: f64) -> MotionResult<Occurrence> {
        self.motion.times_for_pos_in_with_tol(pos, self.range, tol)
    }

    pub fn times_for_pos(&self, pos: [f64; 3]) -> MotionResult<Occurrence> {
        self.times_for_pos_with_tol(pos, DEFAULT_TOL)
    }

    pub fn times_for_vel_with_tol(&self, vel: [f64; 3], tol: f64) -> MotionResult<Occurrence> {
        let occ = self.motion.times_for_vel_with_tol(vel, tol)?;
        Ok(occ.filter(|t| self.range.contains(t)))
    }

    pub fn times_for_vel(&self, vel: [f64; 3]) -> MotionResult<Occurrence> {
        self.times_for_vel_with_tol(vel, DEFAULT_TOL)
    }

    pub fn times_for_speed_with_tol(&self, speed: f64, tol: f64) -> MotionResult<Occurrence> {
        let occ = self.motion.times_for_speed_with_tol(speed, tol)?;
        Ok(occ.filter(|t| self.range.contains(t)))
    }

    pub fn times_for_speed(&self, speed: f64) -> MotionResult<Occurrence> {
        self.times_for_speed_with_tol(speed, DEFAULT_TOL)
    }

    pub fn closest_pos_time(&self, target_pos: [f64; 3], samples: usize) -> MotionResult<f64> {
        validate_finite(target_pos[0])?;
        validate_finite(target_pos[1])?;
        validate_finite(target_pos[2])?;
        if samples == 0 {
            return Err(MotionError::InvalidTimeRange);
        }

        let mut best_t = self.range.start;
        let mut best_dist_sq = dist_sq_3d(self.motion.pos_at(best_t)?, target_pos);
        let dt = self.range.duration() / (samples as f64);

        for i in 1..=samples {
            let t = if i == samples {
                self.range.end
            } else {
                self.range.start + dt * (i as f64)
            };
            let d_sq = dist_sq_3d(self.motion.pos_at(t)?, target_pos);
            if d_sq < best_dist_sq {
                best_dist_sq = d_sq;
                best_t = t;
            }
        }
        Ok(best_t)
    }
}

fn dist_sq_2d(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)
}

fn dist_sq_3d(a: [f64; 3], b: [f64; 3]) -> f64 {
    (a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)
}