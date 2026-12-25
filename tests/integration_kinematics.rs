use kinematics::*;

#[test]
fn test_1d_stop_turnaround_and_no_occurrence() {
    let m = Motion1D::new(0.0, 10.0, -2.0).unwrap();

    assert_eq!(m.time_to_stop().unwrap(), Occurrence::Once(5.0));
    let turn = m.turnaround().unwrap();
    assert!((turn.time - 5.0).abs() < 1e-9);
    assert!((turn.pos - 25.0).abs() < 1e-9);
    assert!(turn.vel.abs() < 1e-9);

    // Passes pos = 16.0 at t = 2.0s and t = 8.0s
    assert_eq!(
        m.times_for_pos(16.0).unwrap(),
        Occurrence::Twice(2.0, 8.0)
    );

    // Negative time results are filtered out
    let past_accel = Motion1D::new(0.0, -10.0, -2.0).unwrap();
    assert_eq!(past_accel.time_to_stop(), Err(MotionError::NoFiniteOccurrence));
    assert_eq!(past_accel.turnaround(), Err(MotionError::NoFiniteOccurrence));
}

#[test]
fn test_2d_and_3d_occurrences_and_speed() {
    let m2 = Motion2D::linear([1.0, 2.0], [3.0, 4.0]).unwrap();
    assert!((m2.speed_at(1.5).unwrap() - 5.0).abs() < 1e-9);
    assert_eq!(m2.times_for_speed(5.0).unwrap(), Occurrence::Always);
    assert_eq!(m2.times_for_pos([7.0, 10.0]).unwrap(), Occurrence::Once(2.0));

    let m3 = Motion3D::linear([0.0, 0.0, 0.0], [2.0, 3.0, 6.0]).unwrap();
    assert!((m3.speed_at(0.0).unwrap() - 7.0).abs() < 1e-9);
    assert_eq!(m3.times_for_pos([4.0, 6.0, 12.0]).unwrap(), Occurrence::Once(2.0));
}

#[test]
fn test_frames_and_relative_motion() {
    let observer = Motion2D::linear([0.0, 0.0], [5.0, 0.0]).unwrap();
    let target = Motion2D::linear([10.0, 0.0], [5.0, 0.0]).unwrap();
    let rel = Frame2D::relative_motion(&observer, &target).unwrap();

    assert_eq!(rel.initial_pos, [10.0, 0.0]);
    assert_eq!(rel.initial_vel, [0.0, 0.0]);

    let frame1 = Frame1D::inertial(0.0, 2.0).unwrap();
    let base_state = Motion1D::linear(10.0, 6.0).unwrap().state_at(3.0).unwrap();
    let in_frame = frame1.state_from_base(base_state).unwrap();
    let back_to_base = frame1.state_to_base(in_frame).unwrap();

    assert!((back_to_base.pos - base_state.pos).abs() < DEFAULT_TOL);
    assert!((back_to_base.vel - base_state.vel).abs() < DEFAULT_TOL);
}

#[test]
fn test_models_and_trajectories() {
    let braking = Model1D::braking_over_distance(0.0, 20.0, 100.0, DEFAULT_TOL)
        .expect("valid 1D braking model");
    assert_eq!(
        braking.time_to_stop().expect("stopping time should exist"),
        Occurrence::Once(10.0)
    );

    let range = TimeRange::new(0.0, 2.0).expect("valid time range");
    let traj1 = Trajectory1D::new(braking, range);
    assert_eq!(
        traj1.sample_states(4).expect("state samples should succeed").len(),
        5
    );
    let arc1 = traj1.arc_length().expect("1D arc length should succeed");
    assert!(
        (arc1 - 36.0).abs() < 1e-6,
        "expected arc length ~36.0 over [0.0, 2.0], got {arc1}"
    );

    let proj2 = Model2D::projectile(
        [0.0, 0.0],
        20.0,
        std::f64::consts::FRAC_PI_4,
        DEFAULT_GRAVITY,
    )
    .expect("valid 2D projectile model");
    let traj2 = Trajectory2D::from_duration(proj2, 1.0).expect("valid 2D trajectory");
    let arc2 = traj2.arc_length().expect("2D arc length should succeed");
    assert!(arc2 > 0.0, "expected positive 2D arc length, got {arc2}");

    let x0 = [0.0, 0.0, 10.0];
    let v0 = [4.0, 0.0, 5.0];
    let proj3 = Model3D::projectile(x0, v0, DEFAULT_GRAVITY).expect("valid 3D projectile model");
    let traj3 = Trajectory3D::new(proj3, range);

    // Match the trajectory's z position at t = 2.0 (assuming DEFAULT_GRAVITY is signed acceleration along z).
    let expected_z_at_2 = x0[2] + v0[2] * 2.0 - 0.5 * DEFAULT_GRAVITY * 4.0;
    let target = [8.0, 0.0, expected_z_at_2];
    let closest_t = traj3
        .closest_pos_time(target, 100)
        .expect("closest position time should succeed");
    assert!(
        (closest_t - 2.0).abs() < 0.05,
        "expected closest time near 2.0s for target {target:?}, got {closest_t}"
    );
}

#[test]
fn test_invalid_inputs_and_ranges() {
    assert_eq!(
        Motion1D::new(f64::NAN, 0.0, 0.0),
        Err(MotionError::NonFiniteInput)
    );
    assert_eq!(
        TimeRange::new(5.0, 2.0),
        Err(MotionError::InvalidTimeRange)
    );
    assert_eq!(
        Motion3D::linear([0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
            .unwrap()
            .pos_at(-1.0),
        Err(MotionError::NegativeTime)
    );
}