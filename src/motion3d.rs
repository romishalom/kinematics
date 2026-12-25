use crate::common::{
    validate_finite, validate_time, validate_tol, MotionResult, Occurrence, TimeRange,
    DEFAULT_TOL,
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Motion3D {
    pub initial_pos: [f64; 3],
    pub initial_vel: [f64; 3],
    pub accel: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct State3D {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub accel: [f64; 3],
    pub time: f64,
}

impl Motion3D {
    pub fn new(
        initial_pos: [f64; 3],
        initial_vel: [f64; 3],
        accel: [f64; 3],
    ) -> MotionResult<Self> {
        validate_vec3(initial_pos)?;
        validate_vec3(initial_vel)?;
        validate_vec3(accel)?;
        Ok(Self {
            initial_pos,
            initial_vel,
            accel,
        })
    }

    pub fn at_rest(initial_pos: [f64; 3], accel: [f64; 3]) -> MotionResult<Self> {
        Self::new(initial_pos, [0.0, 0.0, 0.0], accel)
    }

    pub fn linear(initial_pos: [f64; 3], vel: [f64; 3]) -> MotionResult<Self> {
        Self::new(initial_pos, vel, [0.0, 0.0, 0.0])
    }

    pub fn displacement_at(&self, time: f64) -> MotionResult<[f64; 3]> {
        let t = validate_time(time)?;
        Ok([
            self.initial_vel[0] * t + 0.5 * self.accel[0] * t.powi(2),
            self.initial_vel[1] * t + 0.5 * self.accel[1] * t.powi(2),
            self.initial_vel[2] * t + 0.5 * self.accel[2] * t.powi(2),
        ])
    }

    pub fn pos_at(&self, time: f64) -> MotionResult<[f64; 3]> {
        let d = self.displacement_at(time)?;
        Ok([
            self.initial_pos[0] + d[0],
            self.initial_pos[1] + d[1],
            self.initial_pos[2] + d[2],
        ])
    }

    pub fn vel_at(&self, time: f64) -> MotionResult<[f64; 3]> {
        let t = validate_time(time)?;
        Ok([
            self.initial_vel[0] + self.accel[0] * t,
            self.initial_vel[1] + self.accel[1] * t,
            self.initial_vel[2] + self.accel[2] * t,
        ])
    }

    pub fn speed_at(&self, time: f64) -> MotionResult<f64> {
        let v = self.vel_at(time)?;
        Ok(v[0].hypot(v[1]).hypot(v[2]))
    }

    pub fn state_at(&self, time: f64) -> MotionResult<State3D> {
        let t = validate_time(time)?;
        Ok(State3D {
            pos: self.pos_at(t)?,
            vel: self.vel_at(t)?,
            accel: self.accel,
            time: t,
        })
    }

    pub fn advance(&self, from_time: f64, dt: f64) -> MotionResult<State3D> {
        let t0 = validate_time(from_time)?;
        let delta_t = validate_time(dt)?;
        self.state_at(t0 + delta_t)
    }

    pub fn avg_vel_in(&self, range: TimeRange) -> MotionResult<[f64; 3]> {
        let dt = range.duration();
        if dt == 0.0 {
            return self.vel_at(range.start);
        }
        let p_start = self.pos_at(range.start)?;
        let p_end = self.pos_at(range.end)?;
        Ok([
            (p_end[0] - p_start[0]) / dt,
            (p_end[1] - p_start[1]) / dt,
            (p_end[2] - p_start[2]) / dt,
        ])
    }

    pub fn avg_accel_in(&self, range: TimeRange) -> MotionResult<[f64; 3]> {
        let dt = range.duration();
        if dt == 0.0 {
            return Ok(self.accel);
        }
        let v_start = self.vel_at(range.start)?;
        let v_end = self.vel_at(range.end)?;
        Ok([
            (v_end[0] - v_start[0]) / dt,
            (v_end[1] - v_start[1]) / dt,
            (v_end[2] - v_start[2]) / dt,
        ])
    }

    pub fn times_for_pos_with_tol(&self, pos: [f64; 3], tol: f64) -> MotionResult<Occurrence> {
        validate_vec3(pos)?;
        let tol = validate_tol(tol)?;

        let occ_x = axis_times_for_pos(
            self.initial_pos[0],
            self.initial_vel[0],
            self.accel[0],
            pos[0],
            tol,
        );
        let occ_y = axis_times_for_pos(
            self.initial_pos[1],
            self.initial_vel[1],
            self.accel[1],
            pos[1],
            tol,
        );
        let occ_z = axis_times_for_pos(
            self.initial_pos[2],
            self.initial_vel[2],
            self.accel[2],
            pos[2],
            tol,
        );

        let matches_pos = |t: f64| -> bool {
            self.pos_at(t).is_ok_and(|p| {
                (p[0] - pos[0]).abs() <= tol
                    && (p[1] - pos[1]).abs() <= tol
                    && (p[2] - pos[2]).abs() <= tol
            })
        };

        let raw = combine_axis_occurrences([occ_x, occ_y, occ_z], matches_pos, tol);
        Ok(raw.filter(|t| t >= 0.0))
    }

    pub fn times_for_pos(&self, pos: [f64; 3]) -> MotionResult<Occurrence> {
        self.times_for_pos_with_tol(pos, DEFAULT_TOL)
    }

    pub fn times_for_pos_in_with_tol(
        &self,
        pos: [f64; 3],
        range: TimeRange,
        tol: f64,
    ) -> MotionResult<Occurrence> {
        Ok(self
            .times_for_pos_with_tol(pos, tol)?
            .filter(|t| range.contains(t)))
    }

    pub fn times_for_pos_in(&self, pos: [f64; 3], range: TimeRange) -> MotionResult<Occurrence> {
        self.times_for_pos_in_with_tol(pos, range, DEFAULT_TOL)
    }

    pub fn times_for_vel_with_tol(&self, vel: [f64; 3], tol: f64) -> MotionResult<Occurrence> {
        validate_vec3(vel)?;
        let tol = validate_tol(tol)?;

        let occ_x = axis_times_for_vel(self.initial_vel[0], self.accel[0], vel[0], tol);
        let occ_y = axis_times_for_vel(self.initial_vel[1], self.accel[1], vel[1], tol);
        let occ_z = axis_times_for_vel(self.initial_vel[2], self.accel[2], vel[2], tol);

        let matches_vel = |t: f64| -> bool {
            self.vel_at(t).is_ok_and(|v| {
                (v[0] - vel[0]).abs() <= tol
                    && (v[1] - vel[1]).abs() <= tol
                    && (v[2] - vel[2]).abs() <= tol
            })
        };

        let raw = combine_axis_occurrences([occ_x, occ_y, occ_z], matches_vel, tol);
        Ok(raw.filter(|t| t >= 0.0))
    }

    pub fn times_for_vel(&self, vel: [f64; 3]) -> MotionResult<Occurrence> {
        self.times_for_vel_with_tol(vel, DEFAULT_TOL)
    }

    pub fn times_for_speed_with_tol(&self, speed: f64, tol: f64) -> MotionResult<Occurrence> {
        let speed = validate_time(speed)?;
        let tol = validate_tol(tol)?;

        // ||v(t)||^2 - speed^2 = a_mag_sq * t^2 + 2 * (v0 . a) * t + (||v0||^2 - speed^2) = 0
        let a = self.accel[0].powi(2) + self.accel[1].powi(2) + self.accel[2].powi(2);
        let b = 2.0
            * (self.initial_vel[0] * self.accel[0]
                + self.initial_vel[1] * self.accel[1]
                + self.initial_vel[2] * self.accel[2]);
        let v0_sq =
            self.initial_vel[0].powi(2) + self.initial_vel[1].powi(2) + self.initial_vel[2].powi(2);
        let c = v0_sq - speed.powi(2);

        let raw = if a <= tol.powi(2) {
            let v0_mag = v0_sq.sqrt();
            if (v0_mag - speed).abs() <= tol {
                Occurrence::Always
            } else if b.abs() <= tol {
                Occurrence::Never
            } else {
                Occurrence::Once(-c / b)
            }
        } else {
            let disc = b.powi(2) - 4.0 * a * c;
            if disc < 0.0 && disc.abs() > tol.powi(2) {
                Occurrence::Never
            } else if disc.abs() <= tol.powi(2) {
                Occurrence::Once(-b / (2.0 * a))
            } else {
                let sqrt_disc = disc.sqrt();
                let t1 = (-b + sqrt_disc) / (2.0 * a);
                let t2 = (-b - sqrt_disc) / (2.0 * a);
                if t1 <= t2 {
                    Occurrence::Twice(t1, t2)
                } else {
                    Occurrence::Twice(t2, t1)
                }
            }
        };

        Ok(raw.filter(|t| t >= 0.0))
    }

    pub fn times_for_speed(&self, speed: f64) -> MotionResult<Occurrence> {
        self.times_for_speed_with_tol(speed, DEFAULT_TOL)
    }
}

fn validate_vec3(v: [f64; 3]) -> MotionResult<[f64; 3]> {
    validate_finite(v[0])?;
    validate_finite(v[1])?;
    validate_finite(v[2])?;
    Ok(v)
}

fn axis_times_for_pos(p0: f64, v0: f64, a: f64, target: f64, tol: f64) -> Occurrence {
    if a.abs() <= tol {
        if v0.abs() <= tol {
            if (p0 - target).abs() <= tol {
                Occurrence::Always
            } else {
                Occurrence::Never
            }
        } else {
            Occurrence::Once((target - p0) / v0)
        }
    } else {
        let delta_x = p0 - target;
        let disc = v0.powi(2) - 2.0 * a * delta_x;
        if disc < 0.0 && disc.abs() > tol.powi(2) {
            Occurrence::Never
        } else if disc.abs() <= tol.powi(2) {
            Occurrence::Once(-v0 / a)
        } else {
            let sqrt_disc = disc.sqrt();
            let t1 = (-v0 + sqrt_disc) / a;
            let t2 = (-v0 - sqrt_disc) / a;
            if t1 <= t2 {
                Occurrence::Twice(t1, t2)
            } else {
                Occurrence::Twice(t2, t1)
            }
        }
    }
}

fn axis_times_for_vel(v0: f64, a: f64, target: f64, tol: f64) -> Occurrence {
    if a.abs() <= tol {
        if (v0 - target).abs() <= tol {
            Occurrence::Always
        } else {
            Occurrence::Never
        }
    } else {
        Occurrence::Once((target - v0) / a)
    }
}

fn collect_times(occ: Occurrence, out: &mut Vec<f64>) {
    match occ {
        Occurrence::Never | Occurrence::Always => {}
        Occurrence::Once(t) => out.push(t),
        Occurrence::Twice(t1, t2) => {
            out.push(t1);
            out.push(t2);
        }
    }
}

fn combine_axis_occurrences<F>(axes: [Occurrence; 3], matches_all: F, tol: f64) -> Occurrence
where
    F: Fn(f64) -> bool,
{
    if axes.iter().any(|&occ| occ == Occurrence::Never) {
        return Occurrence::Never;
    }
    if axes.iter().all(|&occ| occ == Occurrence::Always) {
        return Occurrence::Always;
    }

    let mut candidates = Vec::new();
    for occ in axes {
        collect_times(occ, &mut candidates);
    }

    let mut valid = Vec::new();
    for t in candidates {
        if matches_all(t) && valid.iter().all(|&existing: &f64| (existing - t).abs() > tol) {
            valid.push(t);
        }
    }

    valid.sort_by(|a, b| a.total_cmp(b));
    match valid.len() {
        0 => Occurrence::Never,
        1 => Occurrence::Once(valid[0]),
        _ => Occurrence::Twice(valid[0], valid[1]),
    }
}