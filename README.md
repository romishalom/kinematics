# kinematics

Constant-acceleration 1D, 2D, and 3D kinematics in Rust with shared validation,
reference frame transforms, motion presets, and bounded trajectories.

## Modules

- `common`: `MotionError`, `MotionResult`, `Occurrence`, `TimeRange`, `DEFAULT_TOL`, and shared validation helpers.
- `motion1d`: `Motion1D` and `State1D` for 1D position, velocity, displacement, stopping/turnaround, and occurrence queries.
- `motion2d`: `Motion2D` and `State2D` for 2D vector kinematics, speed queries, and position/velocity occurrence matching.
- `motion3d`: `Motion3D` and `State3D` for 3D vector kinematics, speed queries, and position/velocity occurrence matching.
- `frame`: `Frame1D`, `Frame2D`, and `Frame3D` for converting states and motions between reference frames or computing relative motion.
- `models`: `Model1D`, `Model2D`, and `Model3D` presets such as uniform motion, free fall, projectile motion, and braking over distance.
- `trajectory`: `Trajectory1D`, `Trajectory2D`, and `Trajectory3D` for sampling states over a `TimeRange`, arc length, and closest-point queries.

## Design Guarantees

- **Future-only time outputs:** Time queries filter out `t < 0.0` so returned occurrences and stop/turnaround times stay non-negative (`t >= 0.0`).
- **Explicit validation:** Non-finite floats (`NaN`, `±∞`), negative times, invalid time ranges, and negative tolerances return `MotionError` variants with `Display` and `std::error::Error` implementations.
- **Zero external dependencies:** Uses only `std` and `[f64; N]` component arrays.

## Quick Example

```rust
use kinematics::common::TimeRange;
use kinematics::models::Model2D;
use kinematics::trajectory::Trajectory2D;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let projectile = Model2D::projectile([0.0, 0.0], 20.0, std::f64::consts::FRAC_PI_4, 9.80665)?;
    let range = TimeRange::new(0.0, 2.0)?;
    let traj = Trajectory2D::new(projectile, range);

    let state = traj.end_state()?;
    let length = traj.arc_length()?;

    println!("Pos at t=2s: {:?}, Arc length: {:.3}", state.pos, length);
    Ok(())
}
```

## License

Licensed under the MIT License. See [`LICENSE`](/LICENSE) for details.