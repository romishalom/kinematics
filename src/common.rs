use std::fmt;

pub const DEFAULT_TOL: f64 = 1e-9;

pub type MotionResult<T> = Result<T, MotionError>;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotionError {
    NoFiniteOccurrence,
    NegativeTime,
    InvalidTimeRange,
    NonFiniteInput,
    InvalidTolerance,
}

impl fmt::Display for MotionError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            MotionError::NoFiniteOccurrence => write!(f, "no finite valid future occurrence or state exists"),
            MotionError::NegativeTime => {
                write!(f, "time must be finite and greater than or equal to 0")
            }
            MotionError::InvalidTimeRange => {
                write!(f, "time range end must be greater than or equal to start")
            }
            MotionError::NonFiniteInput => write!(f, "all numeric inputs must be finite numbers"),
            MotionError::InvalidTolerance => {
                write!(f, "tolerance must be finite and greater than or equal to 0")
            }
        }
    }
}

impl std::error::Error for MotionError {}

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum Occurrence {
    #[default]
    Never,
    Once(f64),
    Twice(f64, f64),
    Always,
}

impl Occurrence {
    pub fn filter<F>(self, pred: F) -> Self
    where
        F: Fn(f64) -> bool,
    {
        match self {
            Self::Never => Self::Never,
            Self::Always => Self::Always,
            Self::Once(t) => {
                if pred(t) {
                    Self::Once(t)
                } else {
                    Self::Never
                }
            }
            Self::Twice(t1, t2) => match (pred(t1), pred(t2)) {
                (true, true) => Self::Twice(t1, t2),
                (true, false) => Self::Once(t1),
                (false, true) => Self::Once(t2),
                (false, false) => Self::Never,
            },
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeRange {
    pub start: f64,
    pub end: f64,
}

impl TimeRange {
    pub fn new(start: f64, end: f64) -> MotionResult<Self> {
        validate_time(start)?;
        validate_time(end)?;
        if end < start {
            return Err(MotionError::InvalidTimeRange);
        }
        Ok(Self { start, end })
    }

    pub fn duration(&self) -> f64 {
        self.end - self.start
    }

    pub fn contains(&self, t: f64) -> bool {
        t >= 0.0 && t >= self.start && t <= self.end
    }
}

pub fn validate_finite(value: f64) -> MotionResult<f64> {
    if !value.is_finite() {
        return Err(MotionError::NonFiniteInput);
    }
    Ok(value)
}

pub fn validate_time(time: f64) -> MotionResult<f64> {
    validate_finite(time)?;
    if time < 0.0 {
        return Err(MotionError::NegativeTime);
    }
    Ok(time)
}

pub fn validate_tol(tol: f64) -> MotionResult<f64> {
    validate_finite(tol)?;
    if tol < 0.0 {
        return Err(MotionError::InvalidTolerance);
    }
    Ok(tol)
}