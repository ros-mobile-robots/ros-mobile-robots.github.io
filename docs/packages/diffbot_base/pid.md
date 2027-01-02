---
description: "The two PID controllers of DiffBot's wheels: where they run, the feedback loop of one wheel, driving straight, the gain and trim model, and PID tuning."
---


# PID Controllers

DiffBot uses two PID controllers, one for each motor.
Depending on which software version you use the two PID controllers are located in
different locations in the source code. Either the two PIDs are in the

- hardware interface: high-level approach until version 0.0.2, or
- base controller firmware: low-level approach starting from version 1.0.0

The current approach (starting from version 1.0.0) operates the PIDs in the
low-level base controller firmware.

!!! note "In the simulation"
    In Gazebo, there is no firmware: `gazebo_ros_control` controls each wheel's speed with its own PID, with each robot's gains in `diffbot_control/config/<model>/pid.yaml`. [Wheel Dynamics in Simulation](../../theory/modeling-control/wheel-dynamics-simulation.md#turning-a-wheel-speed-command-into-torque) explains that PID and why its gains depend on the wheel's inertia and the time step.

Regardless of the location (high or low-level), each PID gets two velocities of
its wheel joint: the target velocity computed by the `diff_drive_controller` and
the velocity measured by the encoder. The PID calculates the error, the target
minus the measured velocity, itself. The `diff_drive_controller` doesn't have a
PID controller integrated, and doesn't take care if the wheels of the robot are
actually turning. As mentioned above,
ROS Control expects that the commands sent by the controller are actually
applied on the real robot hardware and that the joint states are always up
to date. This means that the `diff_drive_controller` just uses the `twist_msg`
on the `cmd_vel` topic for example from the `rqt_robot_steering` and converts it
to a velocity command for the motors. It doesn't take the actual velocity of the
motors into account.

!!! note

    See [the code of `diff_drive_controller`](https://github.com/ros-controls/ros_controllers/blob/698f85b2c3467dfcc3ca5743d68deba03f3fcff2/diff_drive_controller/src/diff_drive_controller.cpp#L490-L499), which calculates the velocity commands of the left and the right wheel.

## The feedback loop of one wheel

A feedback loop measures the value that it controls and corrects the difference to the value that is wanted.
Here, the controlled value is a wheel's angular velocity $\dot{\phi}$, in rad/s.
Each wheel has its own loop. Both loops run in the firmware on the Teensy, at a nominal rate of 20 times per second ([`UPDATE_RATE_CONTROL`]({{ pid_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L30) in `diffbot_base_config.h`).
In each of these control steps, [`WheelControl::step()`]({{ pid_src_url }}/diffbot_firmware/lib/wheel_control/wheel_control.h#L86-L95) calls two functions of [`BaseController`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L42-L55):

1. [`read()`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L450-L470) measures both wheel speeds with the encoders.
2. [`write()`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L472-L491) computes a new motor command for each wheel with its PID and sends the command to the motor driver. After one second without a valid wheel command from the Raspberry Pi ([`COMMAND_TIMEOUT_MS`]({{ pid_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L39)), the firmware requests the release of both motors and skips `write()` until the next valid command arrives.

The figure shows the loop of Remo's left wheel. The right wheel's loop is the same, with its own PID, motor and encoder.

--8<-- "includes/pid-feedback-loop.html"

Each signal has a unit. The signals that the formulas below use also have a symbol:

| | Signal | Unit |
| --: | --- | --- |
| 1 | Target wheel speed $\dot{\phi}_\text{target}$ | rad/s |
| 2 | Error $e$ | rad/s |
| 3 | Motor command $u$ | a whole number from −255 to 255 |
| 4 | PWM duty cycle | % |
| 5 | Rotation of the motor and the wheel | rad |
| 6 | Ticks since the previous control step | ticks |
| 7 | Measured wheel speed $\dot{\phi}_\text{measured}$ | rad/s |

The blue values in the figure are one control step of Remo's left wheel.
In that run, Remo was commanded to drive at 0.2 m/s with its wheels off the ground ([bench record](https://github.com/ros-mobile-robots/diffbot/issues/169#issuecomment-6661807745)).
The firmware logged the target, the measured speed, the PID's three terms and the motor command of this step.
The PWM duty cycle (4) and the ticks (6) are calculated from the logged values.

??? info "Reading the code on these pages"
    - The C++ excerpts with a file name above them, on this page and on [Wheel PID Tests](pid-tests.md), show one revision of diffbot's firmware and its tests. The newest code can differ.
    - In the paragraph above each of these excerpts, the link with the line numbers opens the same lines on GitHub.
    - The numbers beside the code are the line numbers in the original file.
    - Some code names in the text are links too. They lead to the source code, to an explanation on this site or to a library's documentation.

A control step measures first and commands second.
The firmware's main loop calls `step()` on every pass, and `step()` returns early until the next control step is due, [lines 86–95]({{ pid_src_url }}/diffbot_firmware/lib/wheel_control/wheel_control.h#L86-L95):

```cpp title="wheel_control.h: step()" linenums="86" hl_lines="6 8"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/lib/wheel_control/wheel_control.h:86:95"
```

[`stopWhenCommandExpires()`]({{ pid_src_url }}/diffbot_firmware/lib/wheel_control/wheel_control.h#L100-L109) requests the release of both motors once, at the first check that finds the last valid wheel command at least `COMMAND_TIMEOUT_MS` old.
[`control_period_ms_`]({{ pid_src_url }}/diffbot_firmware/src/main.cpp#L56) is 50 ms. The control step runs on the first pass of the main loop at which the Teensy's millisecond counter has advanced by at least 50 since the last control step. The encoder measures the actual time between two reads.
`controller_.read()` measures the wheel's speed over the interval since the previous step.
`controller_.write()` then sets the motor command, which normally acts until the next step's `write()`.
So the measured 5.56 rad/s (7) is the result of the previous motor command, and the 96 (3) is the new one.
The example takes each interval as the nominal 50 ms.
Follow the values around the loop:

1. **Target wheel speed:** On the Raspberry Pi, [`diff_drive_controller`](../imu/robot_localization/pose-estimation.md#nodes-and-topics-in-the-localization-loop) converts the commanded robot velocity into a target angular velocity for each wheel. With Remo's wheel radius of 0.033 m, 0.2 m/s is $\dot{\phi}_\text{target}$ = 0.2 m/s / 0.033 m = 6.06 rad/s. The hardware interface publishes both targets on the topic [`wheel_cmd_velocities`](../../development/simulation-test.md#on-the-real-robot). The firmware stores the left one in [`wheel_cmd_velocity_left_`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L247-L251).

2. **Error:** [`PID::compute()`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L16-L54) starts with the comparison. Its variable [`error`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L18) is the error $e$, the target minus the measured speed:

    $$
    \begin{aligned}
    e &= \dot{\phi}_\text{target} - \dot{\phi}_\text{measured} \\
      &= 6.06\,\tfrac{\text{rad}}{\text{s}} - 5.56\,\tfrac{\text{rad}}{\text{s}} = 0.50\,\tfrac{\text{rad}}{\text{s}}
    \end{aligned}
    $$

    The error is positive, so the wheel is too slow.

3. **Motor command:** `PID::compute()` turns the error into the motor command $u$ in two parts. First, it adds three terms. Their sum is the PID's raw output $u_\text{raw}$:

    $$
    \begin{aligned}
    u_\text{raw} = {} & K_P \cdot e + K_I \cdot \sum e \\
                     & + K_D \cdot (e - e_\text{previous})
    \end{aligned}
    $$

    $\sum e$ is the sum of the errors, with the error of this control step. [The sum of the errors](#the-sum-of-the-errors) says when the PID clears the sum, and when it doesn't keep the new error. The last part, $e - e_\text{previous}$, is the change of the error since the previous step. The gains are $K_P = 0.6$, $K_I = 0.3$ and $K_D = 0.5$ ([`K_P`]({{ pid_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L23), [`K_I`]({{ pid_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L24) and [`K_D`]({{ pid_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L25) in `diffbot_base_config.h`). In the example, the sum is 322.20 rad/s, a value from the firmware's debug output in the folded box below this list. The PID has added one error per control step since the drive began. The steps before this one contributed 321.70 rad/s, and this step adds its error of 0.50 rad/s. The error is the same as in the previous step:

    $$
    \begin{aligned}
    u_\text{raw} = {} & 0.6 \cdot 0.50 + 0.3 \cdot 322.20 \\
                     & + 0.5 \cdot 0.00 = 96.96
    \end{aligned}
    $$

    Second, the raw output becomes a whole number within the motor driver's range. `PID::compute()` returns −255 for a raw output below −255, and 255 for a raw output above 255 ([`PWM_MIN`]({{ pid_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L84) and [`PWM_MAX`]({{ pid_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L83)). `write()` stores the returned value in the integer [`motor_cmd_left_`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L486), which drops the fractional part. The result is the motor command $u$, a whole number from −255 to 255. The sign is the direction, and 255 is the largest amount that the motor driver takes. Here, 96.96 lies within the range, so only the fraction is dropped, and $u$ = 96. A raw output of 300 would give $u$ = 255.

    ??? example "The firmware's code of the error, the raw output and the motor command"
        `PID::compute()` computes the error, the three terms and their sum, and limits the sum to the range from [`min_val_`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.h#L28) to [`max_val_`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.h#L29), [lines 16–54]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L16-L54):

        ```cpp title="pid.cpp: compute()" linenums="16"
        --8<-- "{{ pid_src_raw }}/diffbot_firmware/lib/pid/pid.cpp:16:54"
        ```

        [`proportional_`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.h#L33) is $e$, [`integral_`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.h#L34) is $\sum e$ in line 33, and [`derivative_`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.h#L35) is $e - e_\text{previous}$. [`kp_`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.h#L30), [`ki_`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.h#L31) and [`kd_`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.h#L32) are the gains. [The three rules in the code](#the-three-rules-in-the-code) explains lines 20–42, with the rules for the stored sum.

        `write()` calls `compute()` for each wheel with the target and the measured speed, and stores the result in the integers `motor_cmd_left_` and [`motor_cmd_right_`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L487), [lines 484–490]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L484-L490):

        ```cpp title="base_controller.h: write()" linenums="484"
        --8<-- "{{ pid_src_raw }}/diffbot_firmware/lib/base_controller/base_controller.h:484:490"
        ```

        The PIDs get `PWM_MIN` and `PWM_MAX` as their limits, −255 and 255 ([`PWM_BITS`]({{ pid_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L27) is 8 in `diffbot_base_config.h`).

4. **PWM duty cycle:** [`AdafruitMotorController::setSpeed()`]({{ pid_src_url }}/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.cpp#L21-L43) sends the direction and the amount 96 to the motor driver, the Adafruit DC Motor + Stepper FeatherWing. The driver switches the motor's voltage on and off with pulse-width modulation (PWM). For the amount 96, the voltage is on for 1536 of the 4096 counts of each PWM period, so the duty cycle is 37.5 % ([`Adafruit_DCMotor::setSpeed()`](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/Adafruit_MotorShield.cpp#L254-L256)). [PWM and the duty cycle](../../theory/actuation.md#pwm-and-the-duty-cycle) shows the voltage waveform.

5. **Rotation:** The motor turns the wheel through its gearbox.

6. **Ticks since the previous control step:** The encoder in the motor has two Hall sensors. The Teensy counts the edges of their two signals as ticks, 542 for one turn of the wheel ([`encoder_resolution`]({{ pid_src_url }}/diffbot_base/config/base.yaml#L5) in `base.yaml`). The count runs on from one step to the next. [`Encoder::jointState()`]({{ pid_src_url }}/diffbot_firmware/lib/encoder/encoder_diffbot.cpp#L14-L39) reads it and subtracts the count of the previous step. The difference, [`delta_ticks`]({{ pid_src_url }}/diffbot_firmware/lib/encoder/encoder_diffbot.cpp#L27), is the ticks since the previous step. The debug output doesn't show `delta_ticks`. With the nominal 50 ms between two steps, the measured speed corresponds to 24 ticks, so the figure shows this calculated count. The count is an estimate: 25 ticks in an interval of 52.1 ms give the same rounded 5.56 rad/s.

7. **Measured wheel speed:** `Encoder::jointState()` converts `delta_ticks` to an angle and divides the angle by [`dts`]({{ pid_src_url }}/diffbot_firmware/lib/encoder/encoder_diffbot.cpp#L24), the time since the previous step, which it measures with the Teensy's clock. With 24 ticks in 50 ms: 24 · 2π / 542 = 0.278 rad, and 0.278 rad / 0.05 s = 5.56 rad/s. `read()` stores this value as [`joint_state_left_.angular_velocity_`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L452-L460) and publishes it to the Raspberry Pi on the topic `measured_joint_states`. `write()` then compares it with the target (2).

    ??? example "The firmware's code of the ticks and the measured speed"
        `Encoder::jointState()` computes `delta_ticks` and the angular velocity, [lines 14–39]({{ pid_src_url }}/diffbot_firmware/lib/encoder/encoder_diffbot.cpp#L14-L39):

        ```cpp title="encoder_diffbot.cpp: jointState()" linenums="14" hl_lines="3 11 14 15 20"
        --8<-- "{{ pid_src_raw }}/diffbot_firmware/lib/encoder/encoder_diffbot.cpp:14:39"
        ```

        [`encoder.read()`](https://www.pjrc.com/teensy/td_libs_Encoder.html) returns the running count. [`prev_encoder_ticks_`]({{ pid_src_url }}/diffbot_firmware/lib/encoder/encoder_diffbot.h#L126) and [`prev_update_us_`]({{ pid_src_url }}/diffbot_firmware/lib/encoder/encoder_diffbot.h#L124) keep the count and the time of the previous call, so `delta_ticks` and `dts` cover the time since then. [`ticksToAngle()`]({{ pid_src_url }}/diffbot_firmware/lib/encoder/encoder_diffbot.cpp#L52-L57) multiplies the ticks by 2π / 542.

??? example "The firmware's debug output of this control step"
    If the parameter [`/diffbot/debug/base_controller`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L404) is true when the firmware starts, the firmware logs the values of its latest control step, nominally five times per second:

    - `wheel_cmd_velocity_left_` is the target wheel speed (1), and [`measured_ang_vel_left`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L526) is the measured wheel speed (7).
    - `motor_cmd_left_` is the motor command (3).
    - The three values after `(p, i, d)` are the error (2), the sum of the errors that stays stored after the step, and the change of the error.
    - [`ticks_left_`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L463) is the encoder's running count since its last reset. It isn't `delta_ticks`, the ticks since the previous step (6).

    ```console
    Read:
    ticks_left_: 1389
    ticks_right_: 1442
    measured_ang_vel_left: 5.56
    measured_ang_vel_right: 5.56
    wheel_cmd_velocity_left_: 6.06
    wheel_cmd_velocity_right_: 6.06
    Write:
    motor_cmd_left_: 96
    motor_cmd_right_: 93
    pid_left_errors (p, i, d): 0.50 322.20 0.00
    pid_right_error (p, i, d): 0.50 309.91 0.23
    ```

The example shows three properties of this PID that matter for tuning:

- **The sum of the errors holds the motor command:** It contributes 96.66 of the 96.96. When a wheel has turned at its target speed for several control steps, the error and its change are zero, and so are the first and the third term. Only the sum then keeps the motor command at the value that the motor needs for this speed.
- **The sum has rules of its own:** A sum that took every error would keep driving the motor after the target has become zero, and would grow without a limit while a wheel can't reach its target speed. The next section shows how the firmware prevents both.
- **The gains belong to the control rate:** The firmware adds the error to the sum once per control step, and it takes the change of the error from one step to the next. It doesn't multiply or divide by the elapsed time between two steps. With another `UPDATE_RATE_CONTROL`, the same $K_I$ and $K_D$ have another effect.

## The sum of the errors

The sum of the errors $\sum e$ is the memory of the PID. A PID that adds every error $e$ to its sum would do harm in two situations:

- **The target becomes zero:** the sum would still ask for the drive of the last speed. For a wheel that keeps turning at 6.06 rad/s, each step would add an error $e$ of −6.06 rad/s. The example's sum $\sum e$ of 322.20 rad/s would stay above zero for 53 control steps, about 2.7&nbsp;s.
- **The motor command is at its limit:** an obstacle or a weak battery can keep a wheel slower than its target. The motor command $u$ can't rise above 255, but the sum $\sum e$ would grow in every step. This is called integral windup. Such a sum can keep the command at 255 even after the wheel speeds up.

To prevent both, [`PID::compute()`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L16-L54) stores the sum for the next step by three rules. The first one that applies is used:

1. **The target wheel speed $\dot{\phi}_\text{target}$ or the gain $K_I$ is exactly zero:** the stored sum becomes zero.
2. **The raw output $u_\text{raw}$ is above 255 or below −255, and the new error $e$ pushes it further out:** the old sum stays stored.
3. **In every other case:** the old sum plus the new error is stored.

[A target that changes its sign](pid-tests.md#a-target-that-changes-its-sign) without a zero in between doesn't clear the sum.

### A blocked wheel

Imagine that a door threshold blocks one of Remo's wheels. The target wheel speed $\dot{\phi}_\text{target}$ stays at 6 rad/s, but the measured speed $\dot{\phi}_\text{measured}$ is 0 rad/s, so the error $e$ is 6 rad/s in every control step. For this example, start with a stored sum of zero and a previous error of zero. With Remo's gains, the three terms of the raw output $u_\text{raw}$ are:

- **P term:** $K_P \cdot e$ = 0.6 · 6 = 3.6 in every step.
- **I term:** $K_I \cdot \sum e$ grows by $K_I \cdot e$ = 0.3 · 6 = 1.8 per step, until $u_\text{raw}$ crosses the limit.
- **D term:** $K_D \cdot (e - e_\text{previous})$ = 0.5 · (6 − 0) =&nbsp;3 in step 1, and 0 from step 2 on.

After 138 steps, the stored sum is 138 · 6 = 828 rad/s. The raw output first exceeds 255 in step 140. The PID limits the output, and [`write()`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L484-L491) drops the fraction. Compare the sum $\sum e$ used in each step with the sum stored for the next one:

| Control step | Old sum + error $e$ = $\sum e$ (rad/s) | Raw output $u_\text{raw}$ | Motor command $u$ | Stored sum (rad/s) |
| --: | --: | --: | --: | --: |
| 139 | 828 + 6 =&nbsp;834 | 3.6 + 0.3 ·&nbsp;834 =&nbsp;253.8 | 253 | 834, by rule&nbsp;3 |
| 140 | 834 + 6 =&nbsp;840 | 3.6 + 0.3 ·&nbsp;840 =&nbsp;255.6 | 255 | 834, by rule&nbsp;2 |
| 141 | 834 + 6 =&nbsp;840 | 3.6 + 0.3 ·&nbsp;840 =&nbsp;255.6 | 255 | 834, by rule&nbsp;2 |

Later steps give the same result until the wheel comes free, in the figure after step 339. Compare how long the two motor commands $u$ then stay at 255:

--8<-- "includes/pid-windup.html"

In step 339, 200 steps after step 139, the stored sum is 834 rad/s with rule 2, and 834 + 200 · 6 = 2034 rad/s without it. In step 340, the assumed speed is 255 · 5.56 / 96 = 14.77 rad/s, above the target. With rule 2, the command falls to 234. Without it, the command stays at 255 through step 472 and falls to 252 in step 473. These are 133 extra steps, or 6.65&nbsp;s at 20 Hz, although the wheel exceeds its target speed throughout.

### The three rules in the code

The three rules are part of [`PID::compute()`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L16-L54), which calculates the output for one wheel in each control step. The excerpts below follow this function from top to bottom. After each excerpt, the text continues the example of the blocked wheel, with the numbers of the steps 139 and 140. In the code, the variable `integral_` holds the sum of the errors $\sum e$.

**Rule 1, a target or a gain $K_I$ of zero clears the sum:** in [lines 20–26]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L20-L26), `uses_integral` says whether both differ from zero. If one of them is zero, lines 25 and 26 use 0 instead of the old sum and instead of the new error:

```cpp title="pid.cpp: rule 1" linenums="20" hl_lines="5 6 7"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/lib/pid/pid.cpp:20:26"
```

In step 140, `uses_integral` is true. `previous_integral` is the old sum, 834 rad/s, and `integral_change` is the new error $e$, 6 rad/s.

**The raw output $u_\text{raw}$:** in [lines 28–33]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L28-L33), line 29 adds the new error to the old sum, and line 33 adds the three terms:

```cpp title="pid.cpp: the raw output" linenums="28" hl_lines="2 6"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/lib/pid/pid.cpp:28:33"
```

In step 140, `proportional_` is the error $e$, 6 rad/s. `integral_` is $\sum e$ = 834 + 6 = 840 rad/s. `derivative_` is $e - e_\text{previous}$ = 6 − 6 = 0 rad/s. `output` is $u_\text{raw}$ = 3.6 + 0.3 · 840 + 0 = 255.6.

**Rule 2, an error that pushes the raw output further beyond a limit isn't kept:** in [lines 35–42]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L35-L42), line 39 checks for this at both limits, and line 41 puts the old sum back:

```cpp title="pid.cpp: rule 2" linenums="35" hl_lines="4 5 7"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/lib/pid/pid.cpp:35:42"
```

In step 140, line 38 gives $K_I \cdot e$ = 0.3 · 6 = 1.8. `output` is above `max_val_`, 255, and `output_change` is positive, so line 41 sets `integral_` back to 834 rad/s. `output` keeps its value, and the PID returns 255. Below −255, a negative `output_change` also restores the old sum.

**Rule 3, in every other case the new error is kept:** this rule has no lines of its own. In step 139, rule 1 doesn't apply and the condition in line 39 is false. Line 29's sum stays stored. The rule also holds for an `output` exactly at a limit, and for an error that is zero or pulls `output` back.

[An error that the limit keeps out](pid-tests.md#an-error-that-the-limit-keeps-out) is rule 2's unit test.

### A wheel that stops

A normal stop begins with the first control step in which the target wheel speed $\dot{\phi}_\text{target}$ is exactly zero. This is the angular velocity that the wheel should reach, in rad/s. The wheel usually still turns at that moment. In this step, the PID clears the stored sum of the errors $\sum e$ by rule 1, so that the old sum can't keep driving the motor. The raw output $u_\text{raw}$ then depends only on the error $e$ and its change. The error is the target speed minus the measured speed. With a target of zero, it is the measured speed with the opposite sign.

As an example, take a wheel that turns at its target of 6 rad/s. In the next control step, which is step 1 of the stop, the target is zero and the measured speed is still 6 rad/s. The error $e$ then jumps from 0 to 0 − 6 =&nbsp;−6 rad/s:

$$
\begin{aligned}
u_\text{raw} = {} & K_P \cdot e + K_I \cdot \sum e \\
                 & + K_D \cdot (e - e_\text{previous}) \\
             = {} & 0.6 \cdot (-6) + 0.3 \cdot 0 \\
                 & + 0.5 \cdot (-6 - 0) = -6.6
\end{aligned}
$$

The motor command $u$ is −6. This is the raw output of −6.6 without its fraction, which the firmware drops. The sign of the command is the opposite of the rotation, so it asks the motor to work against the wheel's motion.

The next control steps calculate the motor command in the same way, each with the wheel speed that is measured in that step. The target stays zero, so the sum $\sum e$ stays zero too. Two terms are left in the raw output:

- **P term, $K_P \cdot e$:** The error is still the wheel's speed with the opposite sign. This term therefore works against the rotation as long as the wheel turns, and it gets weaker as the wheel slows down.
- **D term, $K_D \cdot (e - e_\text{previous})$:** In step 1, the error jumped away from zero, and this term worked against the rotation too. While the wheel slows down afterwards, the error comes closer to zero again, and the term works against the P term. In the first step in which the wheel stands still, the P term is zero, but the D term still contains the last change of the speed.

The table follows the same wheel from step 1 until it stands still, with one control step per row. The speeds are chosen for the example. The last two columns are the raw output $u_\text{raw}$ and the motor command $u$. In step 2, the wheel has slowed down to 5 rad/s, so the error is −5 rad/s. It was −6 rad/s in step 1, so its change is −5 − (−6) =&nbsp;1 rad/s. The P term is 0.6 · (−5) =&nbsp;−3, the D term is 0.5 · 1 =&nbsp;0.5, and together they give the raw output −2.5. Without its fraction, the motor command is −2. The other rows are calculated in the same way:

<div class="readable-table" markdown="1">

| Step | Wheel speed (rad/s) | Error $e$ (rad/s) | P term | D term | $u_\text{raw}$ | $u$ |
| --: | --: | --: | --: | --: | --: | --: |
| 1 | 6 | −6 | −3.6 | −3 | −6.6 | −6 |
| 2 | 5 | −5 | −3 | 0.5 | −2.5 | −2 |
| 3 | 1 | −1 | −0.6 | 2 | 1.4 | 1 |
| 4 | 0.5 | −0.5 | −0.3 | 0.25 | −0.05 | 0 |
| 5 | 0 | 0 | 0 | 0.25 | 0.25 | 0 |

</div>

The motor commands in the last column show what the motor is asked to do during this stop:

- **Steps 1 and 2:** The motor command is negative while the wheel turns forward. It asks the motor to work against the rotation.
- **Step 3:** The wheel has lost most of its speed since step 2, so the error has changed a lot, from −5 to −1 rad/s. The D term outweighs the P term, and the motor command points in the direction of the rotation for this step. It is only 1 of at most 255.
- **Step 4:** The wheel still turns slowly, but the raw output of −0.05 is zero without its fraction. A [zero command](../../theory/actuation.md#the-zero-command) requests the release of the motor for this step. The next step calculates a new command, which can drive the motor again.
- **Step 5:** The wheel stands still. The raw output of 0.25 comes only from the D term, and the motor command is zero again. In the steps after that, all values are zero as long as the wheel stands still.

These numbers are calculated from the gains and the example speeds. [Stopping times on Remo](#stopping-times-on-remo) has measured stops.

Two other events clear the sum as well:

- **A command timeout:** when the last valid wheel command is at least 1000 ms old, [`eStop()`](low-level.md#when-a-command-is-too-old) resets both PIDs. The reset clears the sum $\sum e$ and the previous error $e_\text{previous}$. `eStop()` also requests the release of both motors, whatever their speeds are.
- **A new gain $K_I$ of zero:** [`updateConstants()`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L56-L67) clears the sum at once. Otherwise, two messages with gains between two control steps, the first with $K_I = 0$ and the second with the old value, would bring the old sum back.

[Wheel PID Tests](pid-tests.md) walks through the unit tests of these rules.

### Stopping times on Remo

Seven test runs measured how long Remo's wheels take to stop while the robot is raised and the wheels turn in the air. For these runs, the Teensy had the firmware of the [pull request about the wheel stop](https://github.com/ros-mobile-robots/diffbot/pull/230), whose description says how the runs were measured.

In each run, a test program on the Raspberry Pi sent wheel targets straight to the firmware, nominally 20 times per second. The targets were zero for 1 s, then the values in the table for 4 s, then zero again. The first pair of zero targets after the 4 s is the **stop request**. The figure and the stopping times in the table count from the moment when the Raspberry Pi sent it.

The figure shows the end of the drive in run 2. Follow the marks from left to right. In the first measurement after the stop request, both wheels still turn. They then lose most of their speed within about 0.1 s.

--8<-- "includes/pid-stop.html"

The table shows how long each driven wheel took to stop. The time ends when the Raspberry Pi received the first measurement of the standing wheel. A wheel counts as standing when its speed stayed zero and its angle didn't change until the end of the recording. The time therefore includes the communication between the Raspberry Pi and the Teensy. A new measurement arrived about every 0.05 s, so the times are no more exact than that:

| Run | Target of the left and the right wheel (rad/s) | Left wheel stands after | Right wheel stands after |
| --: | --: | --: | --: |
| 1 | 4, 4 | 0.25 s | 0.25 s |
| 2 | 6, 6 | 0.18 s | 0.23 s |
| 3 | 6, 6 | 0.27 s | 0.23 s |
| 4 | 6, 6 | 0.23 s | 0.13 s |
| 5 | −6, −6 | 0.13 s | 0.13 s |
| 6 | 6, 0 | 0.21 s | target zero all the time |
| 7 | 0, 6 | target zero all the time | 0.18 s |

After each driven wheel had stopped, the recording went on for at least 4.2 s, and the wheel didn't turn again.

These runs can't show how far Remo rolls on the floor. The [issue about the wheel stop](https://github.com/ros-mobile-robots/diffbot/issues/192) plans to compare this distance before and after the firmware change on the branch `noetic-devel`.

## Driving straight

`diff_drive_controller` doesn't use the measured wheel speeds to correct its wheel-speed commands.
For this reason a PID controller can help to avoid situations such as the following where the robot moves not straight although it's commanded to do so:

<iframe width="560" height="315" data-consent-src="https://www.youtube-nocookie.com/embed/chUPeWXtim4" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture" allowfullscreen></iframe>

!!! note

    The video runs version 0.0.2, operating the PIDs in the high-level hardware interface.

The PIDs used in the video inherits from the ROS Control
[`control_toolbox::Pid`](http://wiki.ros.org/control_toolbox) that provides
Dynamic Reconfigure out of the box to tune the proportional, integral and
derivative gains. The behaviour when using only the P, I and D gains is that the
output can overshoot and even change between positive and negative motor percent
values because of a P gain that is too high. To avoid this, a feed forward gain F
can help to reach the setpoint faster. In the high-level approach this feed forward gain is present as a dynamic reconfigure parameter, defined in the in the `pid.yml` configuration file in the `cfg` folder of this package.

For more details on ROS dynamic reconfigure see [the official tutorials](http://wiki.ros.org/dynamic_reconfigure/Tutorials).

With the use of the PID controller the robot is able to drive straight:

<iframe width="560" height="315" data-consent-src="https://www.youtube-nocookie.com/embed/fdn5Mu0Qhl8" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture" allowfullscreen></iframe>

In case of using inexpensive motors like the [DG01D-E](https://www.sparkfun.com/products/16413) of DiffBot,
you have to take inaccurate driving behaviour into account. The straight driving behaviour can be improved
with motors that start spinning at the same voltage levels. To find suitable motors do a voltage sweep test by slightly increasing the voltage and
note the voltage level where each motor starts to rotate. Such a test was done on DiffBot's motors. 

Using six [DG01D-E](https://www.sparkfun.com/products/16413) motors the following values were recorded (sorted by increasing voltage):

| Motor | Voltage (V) |
|:-----:|:-----------:|
| 01    |  2.5        |
| 02    |  2.8 - 3.0  | 
| 03    |  3.1        |
| 04    |  3.2        |
| 05    |  3.2        |
| 06    |  3.3        |


!!! note

    In the videos above, motors numbered 01 and 03 were used coincidencely and I
    wasn't aware of the remarkable differences in voltage levels. Using the motors
    04 and 05 improved the driving behaviour significantly.

To deal with significant differences in the motors it would also help to tune
the two PIDs individually, which is not shown in the [video
above](https://youtu.be/fdn5Mu0Qhl8).


!!! note

    Make also sure that the motor driver outputs the same voltage level on both channels when the robot is commanded to move straight.
    The used Grove i2c motor driver was tested to do this.
    Another problem of not driving straight can be weight distribution or the orientation of the caster wheel.

A good test to check the accuracy is to fix two meters of adhesive tape on the
floor in a straight line. Then, place the robot on one end oriented in the
direction to the other end. Now command it to move straight along the line and
stop it when it reaches the end of the tape. Record the lateral displacement
from the tape. Measuring a value below 10 cm is considered precise for these
motors.

<iframe width="560" height="315" data-consent-src="https://www.youtube-nocookie.com/embed/37M-3k2FCsQ" title="YouTube video player" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture" allowfullscreen></iframe>

The video shows the real DiffBot robot as well as running the
`gazebo_ros_control` plugin with `diff_drive_controller` from ROS Control. The
robot is commanded to drive straight on a 2 meter test track. Five runs show
different offsets after 2 meter, which can be cause by:

- Orientation of the start pose
- Inaccurate motors start to spin at different voltage levels
- Low encoder resolution (geared output resolution at wheel)
- Wheel slip or alignment of the left/right and caster wheel
- Weight distribution
- Manufacturing tolerances
- Deformable material of the wheels generating different surfaces of contact with the ground depending on their assembly

## Gain / Trim Model

In case the robot constantly drives towards one side (e.g., to the left), this
issue might be overcome by tuning each PID individually. An alternative solution
can be gain and trim parameters, as implemented in the [`write()` method of the
high-level hardware
interface](https://github.com/ros-mobile-robots/diffbot/blob/e7b6c8c5206235a338ef15e20084630793813a4f/diffbot_base/src/diffbot_hw_interface.cpp#L170-L175).

```cpp
double motor_constant_right_inv = (gain_ + trim_) / motor_constant_;
double motor_constant_left_inv = (gain_ - trim_) / motor_constant_;

joint_velocity_commands_[0] = joint_velocity_commands_[0] * motor_constant_left_inv;
joint_velocity_commands_[1] = joint_velocity_commands_[1] * motor_constant_right_inv;
```

The idea is that the trim coefficient $t$ is a "quick and dirty" way to account for
various nuisances of the physical robot, including differences in motors,
wheels, and the asymmetry of the robot. It's simple and easily interpretable,
too.

The two PIDs make each wheel turn at its target angular velocity $\dot{\phi}_{l/r}$, the rate at which the wheel turns about its axle.
They don't make sure that the robot drives the commanded path.
One reason is that the two wheel radii $R_{l/r}$ differ slightly.
Take a wheel with the radius $R_{l/r}$ that rolls forward without slipping and turns with a constant $\dot{\phi}_{l/r}$ for the time $\Delta t$.
It moves over the ground with the speed $v_{l/r} = R_{l/r} \cdot \dot{\phi}_{l/r}$ and travels the distance $d_{l/r}$:

$$
d_{l/r} = v_{l/r} \cdot \Delta t = R_{l/r} \cdot \dot{\phi}_{l/r} \cdot \Delta t
$$

For example, Remo's nominal wheel radius is 0.033 m ([`geometry.yaml`]({{ diffbot_repo_url }}/diffbot_control/config/remo/geometry.yaml)).
A wheel with this radius that turns with 2 rad/s for 3 s travels

$$
d = 0.033\,\text{m} \cdot 2\,\tfrac{\text{rad}}{\text{s}} \cdot 3\,\text{s} = 0.198\,\text{m}
$$

An angle in radians is the ratio of two lengths, so the result is in metres.
Remo's two wheels measure 65.5 mm and 66.5 mm in diameter, as the comment in the same file says.
With radii of 0.03275 m and 0.03325 m, the same 2 rad/s for 3 s give 0.1965 m and 0.1995 m.
One wheel travels 3 mm further, although both wheels turn equally fast.
So the robot turns toward the wheel with the smaller radius, which travels the shorter distance.

These mechanical variations "can't be seen" by the encoders alone. For example
assume you want the robot to go straight, you would set the two desired
rotational wheel velocities $\dot{\phi}_{l/r}$'s to be equal - but still the
robot would go left if, e.g., $R_r > R_l$, because, for the same wheel rotation
(ticks), the right wheel has traveled a bigger distance.

So the question is: what is the control objective?

When the control objective is to follow a desired reference position (angular or
lateral), it is more meaningful to measure that as error driving the PID
controller. But nothing stops us from having several PID controllers in cascade
sequence. One for the, e.g., lateral position, that computes the desired $(v_0,
\omega)$ of the robot, and two more in parallel for the wheel velocities. Still,
there would be a trim coefficient to compensate for differences in traveled
distances of the two wheels.


$d_{l/r}$ are the distances traveled by the left and right wheels, respectively, in a $\Delta t$:

$$
d_{l/r} = R_{l/r} \cdot \Delta \phi_{l/r}
$$

where $\Delta \phi_{l/r}$ is the angle that each wheel turns about its axle in $\Delta t$, and $R_{l/r}$ is the radius of each wheel. The equation assumes again that the wheels roll without slipping. The angle is the wheel's, not the motor's. The motor's shaft turns faster than the wheel, by the ratio of the gearbox between them, so the motor's angle times the wheel radius would give too long a distance. If the radii are exactly the same, then $R_l = R_r = R$ and the approach using only two PID controllers would work because controlling $\dot{\phi_{l/r}} \approx \frac{\Delta \phi_{l/r,k}}{\Delta t_k}$ is equivalent to controlling $\Delta \phi_{l/r,k}$, as the time interval we can assume known.

In practice, $R_l = R_r = R$ does not hold because of manufacturing tolerances, deformable material of the wheels generating different surfaces of contact with the ground depending on their assembly and robot mass distribution, etc.

The trim parameter $t$ we define as something that adjusts the relationship between the commands sent to the motors (imagine voltage $V$) and the angular speed of each wheel ($\dot{\phi}$):

$$
\begin{aligned}
V_l = k(1-t) \dot \phi_l \\
V_r = k(1+t) \dot \phi_r
\end{aligned}
$$


Note that it's the same value of $t$ for the two motors ($k$, just assume to be
a given constant). The way we tweak it is to find the value such that the robot
goes straight, that is, $d_l = d_r$ (over some distance), when we command it to go
straight, that is, we send the same voltages to the two wheels ($V_l = V_r$).

$$
\begin{aligned}
V_l &= V_r \\
k(1-t) \dot\phi_l &= k(1+t) \dot\phi_r
\end{aligned}
$$

From the two equations ($V_l$, $V_r$), by imposing the assumptions above and using the
definition of $d_{l/r}$, we can derive $t = \frac{R_r - R_l}{R_r + R_l}$, which basically shows how the trim is there to
(empirically) compensate for the difference in the wheel radii.

!!! info "source"

    The trim / gain approach was customized for [Duckiebots](https://docs.duckietown.org/daffy/opmanual_duckiebot/out/wheel_calibration.html). The broader context is
    system identification: a good resource for further reading could be [Russ
    Tedrake's underactuated robotics
    course](http://underactuated.mit.edu/sysid.html).


After the robot can drive on the straight line without deviating from it too far the final error can be overcome with additional sensors, such as IMUs, cameras and LiDARs, and then fuse those sensor data to follow a goal location more accurately by constantly adjusting wheel velocities. An even simpler example are IR sensors to follow the line and adjust the wheel velocities according to stay near the line. 

### PID Tuning

To tune the PID controller, the following video provides a helpful overview of
the process. It gives some insights which behavior each PID parameter influences
for a vehicle trying to follow a lane, thereby reducing the cross track error.
However, the same process can be followed to reduce the error $e(t)$ being the
difference between the desired (target) angular wheel velocity $\dot
\phi_{desired,l/r}$ and the one measured $\dot \phi_{measured,l/r}$ by the
encoders:

$$
e_{l/r} = \dot{\phi}_{desired,l/r} - \dot{\phi}_{measured,l/r}
$$

<iframe width="560" height="315" data-consent-src="https://www.youtube-nocookie.com/embed/4Y7zG48uHRo" title="YouTube video player" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture" allowfullscreen></iframe>

In case of oscillations (wheel spin direction keeps changing), might happen
because of a too high proportional gain $K_P$ or a too low derivative gain
$K_D$. Changing gains should be done one at a time because all are related by
influencing the overall calculated output command $u(t)$ via the following equation

$$
u(t) = K_\text{p} e(t) + K_\text{i} \int_0^t e(\tau) \,\mathrm{d}\tau + K_\text{d} \frac{\mathrm{d}e(t)}{\mathrm{d}t}
$$

One option to start the tuning process is by setting these values:

P = something small until the motors start to spin and no major oscillations are observable
I = 0
D = 0

To overcome oscillations increase the D gain first but usually it will be a value below P (might be one or more magnitudes lower). The derivative term tracks how fast the velocity changes over time. A higher D gain can dampen oscillations and therefore lead to more stable behavior. The D term best estimate of the future trend of the error $e(t)$.
If the derivative gain is too low then the system is called underdamped and will pull too quickly towards the desired velocity, which can easily result in overshooting the target value. On the other hand if the D gain is too high the system is known to be overdamped and it will take a long time to reach the desired velocity.
A properly chosen D gain will allow to reach the desired velocity quickly with reduced overshoot and therefore a near zero error rate (known as critically damped).

Term I accounts for past values of the error and integrates them over time. This term should be adjust last and increased slightly to tune the behavior further.

In code the values to tune these PID gains are found in the [`diffbot_base_config.h`](https://github.com/ros-mobile-robots/diffbot/blob/e7b6c8c5206235a338ef15e20084630793813a4f/diffbot_base/scripts/base_controller/lib/config/diffbot_base_config.h#L18-L20):

```cpp
#define K_P 0.6 // P constant
#define K_I 0.3 // I constant
#define K_D 0.5 // D constant
```

## Related Issues to PIDs

- https://github.com/ros-mobile-robots/diffbot/issues/13
- https://github.com/ros-mobile-robots/diffbot/issues/35
- [Duckietown EDX MOOC Forum question](https://courses.edx.org/courses/course-v1:ETHx+DT-01x+1T2021/discussion/forum/90b2fa2c07d84c70926270dd995f1d57d007f56a/threads/60874666e136290498b20825)