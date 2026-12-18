---
description: "How signed wheel rates and the robot's geometry determine its forward velocity and yaw rate, and how the ROS controller converts a command into wheel rates."
---

# Modeling a Differential Drive Robot

DiffBot and Remo steer by turning their two drive wheels at different rates. Each drive wheel has [its own motor](../actuation.md). A [swivel caster](../../robot-description.md#explore-diffbot) supports the rear of DiffBot. Remo uses a [ball caster](../../hardware_setup/assembly.md#step-8-caster).

Given the two wheel rates, a kinematic model predicts how the robot moves. The same equations say how to turn the wheels to drive straight, follow a curve or turn on the spot.

In ROS, [`diff_drive_controller`](../../development/simulation-test.md#what-runs-in-the-simulation) converts a velocity command into a target angular velocity for each wheel. With wheel feedback, the controller also estimates motion from measured wheel angles. This estimate is called [odometry](../state-estimation/robot-motion.md#in-diff_drive_controller). The controller uses the estimate to track the robot's [pose](robot-representations.md#robot-pose) $q_t$, the position and heading at time $t$ (s).

## The inputs to the kinematic model

The [motor drivers](../actuation.md) apply voltages to the motors. The kinematic model starts at the wheels. At time $t$, the angles of the left and right wheels are $\phi_{l,t}$ and $\phi_{r,t}$ (rad). A dot means the rate of change with time. The inputs to the kinematic model are the angular velocities $\dot{\phi}_{l,t}$ and $\dot{\phi}_{r,t}$ (rad/s). For each wheel, rolling forward gives a positive rate and rolling backward gives a negative rate.

The wheel rates and the robot's geometry give the robot's velocity at one instant. To estimate the pose $q_t$, start from a known pose and [integrate the motion over time](odometry.md). [Wheel Dynamics in Simulation](wheel-dynamics-simulation.md) explains how motor response and tire contact can make the motion differ from the kinematic prediction.

## The pose and the two frames

Two [coordinate frames](../preliminaries/coordinate-frames-and-rotation-matrices.md) describe the motion on flat ground.

- **The world frame:** the axes $x^w$ and $y^w$ stay fixed to the ground.
- **The body frame:** the origin $A$ lies halfway between the drive wheel centers on the axle. The axis $x^r$ points forward and $y^r$ points to the robot's left, following [REP 103](https://www.ros.org/reps/rep-0103.html#axis-orientation).

The position $x_t, y_t$ (m) gives the coordinates of $A$ in the world frame. The heading $\theta_t$ (rad) is the angle from $x^w$ to $x^r$, [positive counterclockwise](https://www.ros.org/reps/rep-0103.html#rotation-representation) when viewed from above. Together these values give the pose $q_t = \begin{bmatrix} x_t & y_t & \theta_t \end{bmatrix}^T$. The superscript $T$ means transpose, which turns the row of entries into a column.

## The assumptions of the model

1. **Symmetric wheels:** the drive wheels have equal radius $R$ (m). Their centers lie on the same axle, each a distance $L$ (m) from $A$. The wheel separation is $2L$ (m).
2. **Rigid chassis:** the distance between any two points fixed to the chassis stays constant. The wheels can still rotate.
3. **Rolling without slipping:** each drive wheel rolls in its center plane. The tire touches the ground in that plane without sliding forward, backward or sideways.
4. **Flat ground:** the robot moves in the plane of the world frame.

{% set rc_sha = "c2348e85abf35cf33cf654a84d61db206abe9a73" %}
{% set rc_path = rc_sha ~ "/diff_drive_controller/src/diff_drive_controller.cpp" %}
{% set rc_file = "https://github.com/ros-controls/ros_controllers/blob/" ~ rc_path %}
{% set rc_raw = "https://raw.githubusercontent.com/ros-controls/ros_controllers/" ~ rc_path %}
DiffBot's [measured wheel diameters]({{ diffbot_src_url }}/diffbot_control/config/diffbot/geometry.yaml#L1-L7) are 66.3 mm and 66.8 mm. Half their mean gives a radius of 0.033275 m, rounded to $R = 0.0333$ m in the configuration. The measured separation from tire center to tire center is $2L = 0.138$ m, so $L = 0.069$ m.

[Lines 8–11 of DiffBot's `geometry.yaml`]({{ diffbot_src_url }}/diffbot_control/config/diffbot/geometry.yaml#L8-L11) set `wheel_radius` to $R$ and `wheel_separation` to the full distance $2L$.

```yaml title="geometry.yaml" linenums="8"
--8<-- "{{ diffbot_src_raw }}/diffbot_control/config/diffbot/geometry.yaml:8:11"
```

The launch files for [the robot]({{ diffbot_src_url }}/diffbot_base/launch/diffbot.launch#L20-L21) and [the simulation]({{ diffbot_src_url }}/diffbot_control/launch/diffbot_control.launch#L15-L16) load these settings as ROS parameters. [`diff_drive_controller`]({{ rc_file }}#L282-L283) reads the parameters. The [Geometry Test](../../development/geometry-test.md#what-it-compares) compares the configured dimensions with those in the robot's [URDF model](../../robot-description.md#robot-model).

## Forward kinematics: from wheel speeds to the robot's motion

Forward kinematics gives the robot's velocity from the wheel rates. With no slip, the signed velocities $v_{l,t}$ and $v_{r,t}$ (m/s) of the wheel centers along $x^r$ are

$$
v_{l,t} = R \, \dot{\phi}_{l,t}, \qquad v_{r,t} = R \, \dot{\phi}_{r,t}.
$$

In the DiffBot example below, the left wheel turns at $\dot{\phi}_{l,t} = +1$ rad/s and the right wheel at $\dot{\phi}_{r,t} = +3$ rad/s. Compare the arrows from the two wheel centers. Both point forward, but the longer right arrow means the right wheel travels farther in the same time.

The dashed line through $A$ runs parallel to $x^w$. Follow the curved arrow to see how the heading $\theta_t$ increases as the robot turns counterclockwise. The rate of change of the heading is the yaw rate $\omega_t$ (rad/s).

--8<-- "includes/differential-drive-turn.html"

The midpoint $A$ has signed velocity $v_t$ (m/s) along $x^r$. Relative to $A$, a counterclockwise turn moves the left wheel center backward and the right wheel center forward. Each center is a distance $L$ from $A$. The turn contributes $-\omega_t L$ on the left at $y^r = +L$ and $+\omega_t L$ on the right at $y^r = -L$.

$$
v_{l,t} = v_t - \omega_t L, \qquad v_{r,t} = v_t + \omega_t L
$$

Adding the equations cancels the turn. Subtracting the left equation from the right cancels the motion of $A$.

$$
\begin{aligned}
v_t &= \frac{v_{r,t} + v_{l,t}}{2}
     = \frac{R}{2} \left( \dot{\phi}_{r,t} + \dot{\phi}_{l,t} \right) \\
\omega_t &= \frac{v_{r,t} - v_{l,t}}{2L}
          = \frac{R}{2L} \left( \dot{\phi}_{r,t} - \dot{\phi}_{l,t} \right)
\end{aligned}
$$

The yaw rate is positive whenever $v_{r,t} > v_{l,t}$. Compare the signed values even when both wheels roll backward. For example, a right wheel rate of $-1$ rad/s is greater than a left wheel rate of $-3$ rad/s, so the heading still increases.

**The turn in the figure:** the mean of $+0.0333$ m/s and $+0.0999$ m/s gives $v_t = 0.0666$ m/s. Dividing the difference by $0.138$ m gives $\omega_t \approx 0.483$ rad/s. At these constant rates, $A$ follows a [circular arc](../state-estimation/robot-motion.md#velocity-motion-model) of radius $v_t / \omega_t = 0.138$ m. The center lies to the robot's left.

**Straight ahead:** with both wheels at $+3$ rad/s, $v_t = 0.0999$ m/s and $\omega_t = 0$ rad/s.

### The rate of change of the pose

The velocity of $A$ lies along $x^r$. A negative $v_t$ means that $A$ moves backward. Projecting the velocity onto the world axes gives the rates $\dot{x}_t$ and $\dot{y}_t$ (m/s).

$$
\dot{x}_t = v_t \cos\theta_t, \qquad \dot{y}_t = v_t \sin\theta_t, \qquad \dot{\theta}_t = \omega_t
$$

Substituting the wheel rates gives the kinematic model used in [Odometry](odometry.md). The right wheel comes first in the input vector.

$$
\dot{q}_t = \begin{bmatrix} \dot{x}_t \\ \dot{y}_t \\ \dot{\theta}_t \end{bmatrix} =
\frac{R}{2} \begin{bmatrix} \cos\theta_t & 0 \\ \sin\theta_t & 0 \\ 0 & 1 \end{bmatrix}
\begin{bmatrix} 1 & 1 \\ \frac{1}{L} & -\frac{1}{L} \end{bmatrix}
\begin{bmatrix} \dot{\phi}_{r,t} \\ \dot{\phi}_{l,t} \end{bmatrix}
$$

### The change in one control cycle

With wheel feedback, [`DiffDriveController::update()`]({{ rc_file }}#L404-L426) passes the measured wheel angles to [`Odometry::update()` on Robot Motion](../state-estimation/robot-motion.md#in-diff_drive_controller). Let $d_l$ and $d_r$ (m) be the signed distances the left and right wheels have rolled since the last update. Their mean gives the signed distance $\Delta s$ (m) traveled by $A$. Their difference divided by the separation gives the heading change $\Delta\theta$ (rad).

$$
\Delta s = \frac{d_r + d_l}{2}, \qquad \Delta\theta = \frac{d_r - d_l}{2L}
$$

The method stores $\Delta s$ in `linear` and $\Delta\theta$ in `angular`, then updates the pose. When enough time has elapsed, the controller [estimates velocities](https://github.com/ros-controls/ros_controllers/blob/{{ rc_sha }}/diff_drive_controller/src/odometry.cpp#L92-L109) by dividing the changes by the elapsed time and taking a rolling mean of each rate.

## Why the robot can't move sideways

The wheels don't slide sideways, so the velocity of $A$ has no component along $y^r$. In world coordinates the same constraint is

$$
\dot{x}_t \sin\theta_t - \dot{y}_t \cos\theta_t = 0.
$$

On an open floor, the robot can still reach a position beside its starting point. The robot turns on the spot, drives straight and turns back to its original heading. The constraint limits the instantaneous velocity and cannot be expressed as a restriction on the pose alone. [Section 13.3.1 of *Modern Robotics*](https://modernrobotics.northwestern.edu/nu-gm-book-resource/13-3-1-modeling-of-nonholonomic-wheeled-mobile-robots/) calls this a **nonholonomic constraint**.

## Inverse kinematics: from a wanted motion to wheel speeds

To command a motion, choose the signed velocity $v_t$ along $x^r$ and the yaw rate $\omega_t$. Solving the forward equations for the wheel rates gives the inverse kinematics.

$$
\dot{\phi}_{l,t} = \frac{v_t - \omega_t L}{R}, \qquad \dot{\phi}_{r,t} = \frac{v_t + \omega_t L}{R}
$$

**Turning on the spot:** for $v_t = 0$ m/s and $\omega_t = 0.5$ rad/s, DiffBot's left wheel rolls backward at $\dot{\phi}_{l,t} \approx -1.04$ rad/s and the right wheel rolls forward at $\dot{\phi}_{r,t} \approx +1.04$ rad/s.

### The wheel commands in ROS

When the controller accepts a message on [`cmd_vel`](../../development/simulation-test.md#three-views-of-the-motion), [`cmdVelCallback()`]({{ rc_file }}#L532-L554) stores the command and its arrival time in a buffer. The buffer keeps the latest accepted command. The [controller manager](../../development/simulation-test.md#what-runs-in-the-simulation) calls [`DiffDriveController::update()`]({{ rc_file }}#L391-L401) each control cycle. Several cycles can use the same command, or a new command can replace the old one before the next cycle.

The controller applies the configured multipliers to get the effective wheel separation `ws` and the left and right radii `lwr` and `rwr` (m). With the [default multipliers]({{ rc_file }}#L152-L154), `ws` is $2L$ and both radii are $R$.

After updating the odometry, the controller [reads the command from the buffer]({{ rc_file }}#L461-L477). The command specifies a forward velocity (`curr_cmd.lin`, m/s) and a yaw rate (`curr_cmd.ang`, rad/s). If the command has timed out, the controller sets both components to zero. The controller then applies the velocity and acceleration limits. The resulting targets are $v_t$ and $\omega_t$.

To compute the target wheel rates (rad/s), the controller multiplies $\omega_t$ by half the effective wheel separation, `ws / 2`. This distance equals $L$ with the default separation multiplier. The controller subtracts the product from $v_t$ for `vel_left` and adds the product to $v_t$ for `vel_right`. Each result is divided by the corresponding effective wheel radius.

[Lines 491–493 of `diff_drive_controller.cpp`]({{ rc_file }}#L491-L493) from `ros_controllers` for ROS Noetic at commit `{{ rc_sha[:8] }}`, under the BSD license, show how the two signs differ.

```cpp title="diff_drive_controller.cpp: the wheel velocities in DiffDriveController::update()" linenums="491"
--8<-- "{{ rc_raw }}:491:493"
```

??? note "BSD license for the controller excerpt"
    The [header of `diff_drive_controller.cpp`, lines 1–33]({{ rc_file }}#L1-L33) gives the copyright notice, conditions and disclaimer for the excerpt from `ros_controllers` at commit `{{ rc_sha[:8] }}` under the BSD license.

    ```text title="diff_drive_controller.cpp" linenums="1"
    --8<-- "{{ rc_raw }}:1:33"
    ```

## Sources

- Kevin M. Lynch and Frank C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press 2017, [section 13.3.1 on wheeled mobile robots](https://modernrobotics.northwestern.edu/nu-gm-book-resource/13-3-1-modeling-of-nonholonomic-wheeled-mobile-robots/). [Amazon.com][amazon_book_modern_robotics_us] and [Amazon.de][amazon_book_modern_robotics_ger] are affiliate links.
- [REP 103, Standard Units of Measure and Coordinate Conventions](https://www.ros.org/reps/rep-0103.html) defines the body axes and the direction of positive yaw in ROS.
- [`diff_drive_controller` in `ros_controllers` for ROS Noetic](https://github.com/ros-controls/ros_controllers/tree/{{ rc_sha }}/diff_drive_controller) implements the two calculations.
