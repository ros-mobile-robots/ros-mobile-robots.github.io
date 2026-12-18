// The kinematic model of a differential drive robot that the interactive figures share.
// Pure functions without any page access, so a test can call them directly.
// scripts/figures/motion_lab_figures.py has the same model in Python, for the static version and
// the examples' answers. The browser tests compare the page's numbers with the script's.
//
// Linear velocity is in m/s, angular velocity and wheel speeds in rad/s, time in s and distances in m.
//
// The model's two limits come with the include's data (modelLimits), from the script's constants,
// so both languages compute with the same values:
// - straightAngularVelocity (rad/s): approximate the path as straight near zero angular
//   velocity. This also avoids dividing by zero in the circle radius.
// - roundingAllowance: a value on a tolerance's boundary can miss it by floating-point rounding,
//   as 1.5 - 1.2 gives 0.30000000000000004. This small allowance keeps such a value inside its
//   range. It is a choice of the figures only. The ROS test compares without it.

/** The same angle in -pi..pi, as wrap() in diffbot's test_drive.py. */
export function wrap(angle) {
  return Math.atan2(Math.sin(angle), Math.cos(angle));
}

/**
 * The wheel speeds that diff_drive_controller commands for a velocity command, with the
 * wheel radius and separation of its configuration (geometry.yaml).
 */
export function wheelSpeedsForCommand(linearVelocity, angularVelocity, radius, separation) {
  return {
    left: (linearVelocity - angularVelocity * separation / 2) / radius,
    right: (linearVelocity + angularVelocity * separation / 2) / radius,
  };
}

/** The robot's velocity that follows from two wheel speeds, for a wheel radius and separation. */
export function velocityFromWheelSpeeds(left, right, radius, separation) {
  return {
    linearVelocity: radius * (right + left) / 2,
    angularVelocity: radius * (right - left) / separation,
  };
}

/**
 * The pose after driving with a constant velocity for the given time, starting at x = 0, y = 0 with
 * the heading 0. Below the angular speed limit the robot drives straight. Otherwise it drives
 * on a circle. The heading isn't wrapped, so a path can be drawn through more than half a turn.
 */
export function poseAfter(linearVelocity, angularVelocity, time, straightAngularVelocity) {
  if (Math.abs(angularVelocity) < straightAngularVelocity) return { x: linearVelocity * time, y: 0, theta: 0 };
  const theta = angularVelocity * time, circleRadius = linearVelocity / angularVelocity;
  return { x: circleRadius * Math.sin(theta), y: circleRadius * (1 - Math.cos(theta)), theta };
}

/**
 * The end pose relative to the start pose, in the robot's frame at the start: forward and left
 * (m) and the angle turned (rad, wrapped), as relative_pose() in diffbot's test_drive.py.
 */
export function relativeMotion(start, end) {
  const dx = end.x - start.x, dy = end.y - start.y;
  const cos = Math.cos(start.theta), sin = Math.sin(start.theta);
  return { forward: cos * dx + sin * dy, left: -sin * dx + cos * dy, turned: wrap(end.theta - start.theta) };
}

/**
 * One drive, seen three ways. The velocity command is held for the whole drive.
 *
 * - command: the pose that the command alone gives.
 * - odometry: the wheels turn at `tracking` times their commanded speeds, and the controller
 *   converts their turns back with its configured radius and separation.
 * - model: the same wheel turns, converted with the robot's own radius and the separation at
 *   which its wheels push on the ground (ideal rolling). `axle` is the axle's midpoint, and
 *   `frame` the reported frame, `frameOffset` behind the axle's midpoint along the heading.
 *
 * straightAngularVelocity is the model's limit below which a drive counts as straight.
 *
 * Returns the reached wheel speeds, the three velocities and posesAt(time), the poses at a time.
 */
export function computeDriveViews({ linearVelocity, angularVelocity, radius, separation,
  configuredRadius, configuredSeparation, contactSeparation = separation, frameOffset = 0,
  tracking = 1, straightAngularVelocity }) {
  const commanded = wheelSpeedsForCommand(linearVelocity, angularVelocity, configuredRadius, configuredSeparation);
  const left = tracking * commanded.left, right = tracking * commanded.right;
  const odometry = velocityFromWheelSpeeds(left, right, configuredRadius, configuredSeparation);
  const model = velocityFromWheelSpeeds(left, right, radius, contactSeparation);
  const posesAt = (time) => {
    const axle = poseAfter(model.linearVelocity, model.angularVelocity, time, straightAngularVelocity);
    axle.x += frameOffset;  // The reported frame starts at 0, 0, so the axle starts ahead of it
    const frame = {
      x: axle.x - frameOffset * Math.cos(axle.theta),
      y: axle.y - frameOffset * Math.sin(axle.theta),
      theta: axle.theta,
    };
    return {
      time,
      command: poseAfter(linearVelocity, angularVelocity, time, straightAngularVelocity),
      odometry: poseAfter(odometry.linearVelocity, odometry.angularVelocity, time, straightAngularVelocity),
      axle,
      frame,
    };
  };
  const velocities = { command: { linearVelocity, angularVelocity }, odometry, model };
  return { reachedWheelSpeeds: { left, right }, velocities, posesAt };
}

/**
 * Whether a value lies within expected +- tolerance, as assertAlmostEqual(..., delta=tolerance),
 * with the figures' rounding allowance on top of the tolerance.
 */
export function withinCheckTolerance(value, expected, tolerance, roundingAllowance) {
  return Math.abs(value - expected) <= tolerance + roundingAllowance;
}

/** The value of a quantity ('forward', 'left', 'turned' or 'distance' from the start) in a motion. */
export function motionQuantityValue(quantity, motion) {
  return quantity === 'distance' ? Math.hypot(motion.forward, motion.left) : motion[quantity];
}

/**
 * The checks of test_drive.py for one drive, predicted from the odometry's and the model's
 * relative motion. `rows` are the test's checks in its order, as the include's data has them:
 * each with the view it measures ('odometry', 'model', or 'agreement' for how far apart the two
 * are), the quantity, the expected value and the tolerance. Each result is its row with the
 * measured value and whether it passes, with the rounding allowance.
 */
export function predictChecks(rows, odometry, model, roundingAllowance) {
  const motions = { odometry, model };
  return rows.map((row) => {
    const value = row.view === 'agreement'
      ? Math.abs(motionQuantityValue(row.quantity, odometry) - motionQuantityValue(row.quantity, model))
      : motionQuantityValue(row.quantity, motions[row.view]);
    return { ...row, value, passes: withinCheckTolerance(value, row.expected, row.tolerance, roundingAllowance) };
  });
}
