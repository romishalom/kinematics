use crate::common::{
    validate_finite, validate_time, validate_tol, MotionError, MotionResult, Occurrence,
    TimeRange, DEFAULT_TOL,
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Motion1D {
    pub initial_pos: f64,
    pub initial_vel: f64,
    pub accel: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct State1D {
    pub pos: f64,
    pub vel: f64,
    pub accel: f64,
    pub time: f64,
}

impl Motion1D {
    pub fn new(initial_pos: f64, initial_vel: f64, accel: f64) -> MotionResult<Self> {
        validate_finite(initial_pos)?;
        validate_finite(initial_vel)?;
        validate_finite(accel)?;
        Ok(Self {
            initial_pos,
            initial_vel,
            accel,
        })
    }

    pub fn at_rest(initial_pos: f64, accel: f64) -> MotionResult<Self> {
        Self::new(initial_pos, 0.0, accel)
    }

    pub fn linear(initial_pos: f64, vel: f64) -> MotionResult<Self> {
        Self::new(initial_pos, vel, 0.0)
    }

    pub fn displacement_at(&self, time: f64) -> MotionResult<f64> {
        let t = validate_time(time)?;
        Ok(self.initial_vel * t + 0.5 * self.accel * t.powi(2))
    }

    pub fn pos_at(&self, time: f64) -> MotionResult<f64> {
        Ok(self.initial_pos + self.displacement_at(time)?)
    }

    pub fn vel_at(&self, time: f64) -> MotionResult<f64> {
        let t = validate_time(time)?;
        Ok(self.initial_vel + self.accel * t)
    }

    pub fn state_at(&self, time: f64) -> MotionResult<State1D> {
        let t = validate_time(time)?;
        Ok(State1D {
            pos: self.pos_at(t)?,
            vel: self.vel_at(t)?,
            accel: self.accel,
            time: t,
        })
    }

    pub fn advance(&self, from_time: f64, dt: f64) -> MotionResult<State1D> {
        let t0 = validate_time(from_time)?;
        let delta_t = validate_time(dt)?;
        self.state_at(t0 + delta_t)
    }

    pub fn avg_vel_in(&self, range: TimeRange) -> MotionResult<f64> {
        let dt = range.duration();
        if dt == 0.0 {
            return self.vel_at(range.start);
        }
        Ok((self.pos_at(range.end)? - self.pos_at(range.start)?) / dt)
    }

    pub fn avg_accel_in(&self, range: TimeRange) -> MotionResult<f64> {
        let dt = range.duration();
        if dt == 0.0 {
            return Ok(self.accel);
        }
        Ok((self.vel_at(range.end)? - self.vel_at(range.start)?) / dt)
    }

    pub fn time_to_stop_with_tol(&self, tol: f64) -> MotionResult<Occurrence> {
        let tol = validate_tol(tol)?;
        let raw = if self.accel.abs() <= tol {
            if self.initial_vel.abs() <= tol {
                Occurrence::Always
            } else {
                Occurrence::Never
            }
        } else {
            Occurrence::Once(-self.initial_vel / self.accel)
        };

        let filtered = raw.filter(|t| t >= 0.0);
        match filtered {
            Occurrence::Never => Err(MotionError::NoFiniteOccurrence),
            other => Ok(other),
        }
    }

    pub fn time_to_stop(&self) -> MotionResult<Occurrence> {
        self.time_to_stop_with_tol(DEFAULT_TOL)
    }

    pub fn turnaround_with_tol(&self, tol: f64) -> MotionResult<State1D> {
        match self.time_to_stop_with_tol(tol)? {
            Occurrence::Once(t) => self.state_at(t),
            Occurrence::Always | Occurrence::Twice(_, _) | Occurrence::Never => {
                Err(MotionError::NoFiniteOccurrence)
            }
        }
    }

    pub fn turnaround(&self) -> MotionResult<State1D> {
        self.turnaround_with_tol(DEFAULT_TOL)
    }

    pub fn times_for_pos_with_tol(&self, pos: f64, tol: f64) -> MotionResult<Occurrence> {
        let pos = validate_finite(pos)?;
        let tol = validate_tol(tol)?;

        let raw = if self.accel.abs() <= tol {
            if self.initial_vel.abs() <= tol {
                if (self.initial_pos - pos).abs() <= tol {
                    Occurrence::Always
                } else {
                    Occurrence::Never
                }
            } else {
                Occurrence::Once((pos - self.initial_pos) / self.initial_vel)
            }
        } else {
            let delta_x = self.initial_pos - pos;
            let disc = self.initial_vel.powi(2) - 2.0 * self.accel * delta_x;

            if disc < 0.0 && disc.abs() > tol.powi(2) {
                Occurrence::Never
            } else if disc.abs() <= tol.powi(2) {
                Occurrence::Once(-self.initial_vel / self.accel)
            } else {
                let sqrt_disc = disc.sqrt();
                let t1 = (-self.initial_vel + sqrt_disc) / self.accel;
                let t2 = (-self.initial_vel - sqrt_disc) / self.accel;
                if t1 <= t2 {
                    Occurrence::Twice(t1, t2)
                } else {
                    Occurrence::Twice(t2, t1)
                }
            }
        };

        Ok(raw.filter(|t| t >= 0.0))
    }

    pub fn times_for_pos(&self, pos: f64) -> MotionResult<Occurrence> {
        self.times_for_pos_with_tol(pos, DEFAULT_TOL)
    }

    pub fn times_for_pos_in_with_tol(
        &self,
        pos: f64,
        range: TimeRange,
        tol: f64,
    ) -> MotionResult<Occurrence> {
        Ok(self
            .times_for_pos_with_tol(pos, tol)?
            .filter(|t| range.contains(t)))
    }

    pub fn times_for_pos_in(&self, pos: f64, range: TimeRange) -> MotionResult<Occurrence> {
        self.times_for_pos_in_with_tol(pos, range, DEFAULT_TOL)
    }

    pub fn times_for_vel_with_tol(&self, vel: f64, tol: f64) -> MotionResult<Occurrence> {
        let vel = validate_finite(vel)?;
        let tol = validate_tol(tol)?;

        let raw = if self.accel.abs() <= tol {
            if (self.initial_vel - vel).abs() <= tol {
                Occurrence::Always
            } else {
                Occurrence::Never
            }
        } else {
            Occurrence::Once((vel - self.initial_vel) / self.accel)
        };

        Ok(raw.filter(|t| t >= 0.0))
    }

    pub fn times_for_vel(&self, vel: f64) -> MotionResult<Occurrence> {
        self.times_for_vel_with_tol(vel, DEFAULT_TOL)
    }
}