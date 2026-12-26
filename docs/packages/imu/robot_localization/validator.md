---
title: "IMU Sample Validator"
description: "Why DiffBot and Remo check each IMU sample before the EKF gets it: the five checks, what the validator doesn't check, and its diagnostics."
---

# IMU Sample Validator

The extended Kalman filter (EKF) of DiffBot and Remo uses the turn rate that the gyroscope in the robot's IMU measures. The IMU sends its readings in messages, called samples here. The EKF doesn't limit how old a sample may be, so an old reading can change its estimate of what the robot does right then. A small program between the IMU and the EKF, the IMU sample validator, checks every sample first. The validator drops a sample that fails a check, for example one that is older than the [configured limit](#check-4-the-stamp-against-the-ros-time). This page shows why the EKF needs the validator, the five checks, what the validator doesn't check, and how its diagnostics count the dropped samples by the reason. When the estimated pose looks wrong, start with [Does the EKF get the IMU's samples?](../robot_localization.md#does-the-ekf-get-the-imus-samples) on the overview. The box [Reading the code](pose-estimation.md#reading-the-code) names the revisions of the excerpts.

The IMU sample validator is the ROS node `/diffbot/imu_validator`, from [`imu_validator.py`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py). The validator subscribes to the topic `/diffbot/imu/data_raw`. It forwards each valid sample on the topic `/diffbot/imu/data_validated`, which the EKF reads. The forwarded sample has the same readings and the same **stamp**, the time that the sender recorded in the message's header. On the robot, the firmware takes this time [right before it reads the sensor](../driver-bno055.md#what-the-firmware-publishes). Each publisher [counts its own messages](../simulation/measurement-to-message.md#part-3-the-adapter), so the number `header.seq` can differ. The validator drops samples that fail a check.

## Why the EKF needs the validator

robot_localization itself checks the stamp of every message that it receives from the wheel odometry and from the IMU. But this stamp check allows equal stamps and doesn't limit a sample's age. Three facts about robot_localization 2.7.7, the version in the dev container, matter here. The figures and the formulas use four times, each in s:

- **$t$:** the receiving node's ROS time when a sample arrives, not the sample's stamp. A node is a ROS program. On the robot, the ROS time is the system clock of the SBC, the robot's single-board computer. In the simulation, the ROS time is Gazebo's simulated time, as [Where the ROS time comes from](tests/validator.md#where-the-ros-time-comes-from) explains.
- **$t_s$:** the sample's stamp, `msg->header.stamp`.
- **$t_\text{input}$:** `lastMessageTimes_`, the last stamp of the same input that passed the filter's stamp check, even if the filter couldn't use the message afterwards, for example without the [transform](pose-estimation.md#the-robots-pose-in-the-odom-frame) into `base_footprint`.
- **$t_\text{filter}$:** `lastMeasurementTime_`, the time to which the filter has moved its estimate. A measurement of either input whose stamp isn't earlier sets $t_\text{filter}$ to its stamp. An older measurement leaves $t_\text{filter}$ as it is. A prediction without a measurement, after [`sensor_timeout`](configuration.md#the-other-settings), moves $t_\text{filter}$ to the ROS time.

**1. The stamp check compares with the input's last stamp, not with the clock:** the filter takes an IMU sample when $t_s \ge t_\text{input}$. So an equal stamp passes, and so does a stamp that lies far behind the ROS time $t$, as the figure shows:

--8<-- "includes/localization-stamp-check.html"

In the figure's legend, check 4 is the validator's check of the stamp against the ROS time, which drops a sample that is too old. Check 5 is its check of the stamp against the last forwarded sample, which drops a repeated stamp. [The five checks](#the-five-checks) explains both. Simulated time is the simulation's clock. With simulated time, the filter starts over at a stamp that is earlier than the input's last one, as `reset_on_time_jump` in [The other settings](configuration.md#the-other-settings) explains.

**2. The filter predicts only forward in time:** the time step $\Delta t$, in s, is the time from the filter's time to the new measurement's stamp:

$$
\Delta t = t_s - t_\text{filter}
$$

- **When $\Delta t > 0$:** the filter predicts its estimate forward by $\Delta t$, to $t_s$, and then corrects it with the measurement. $t_s$ becomes the new $t_\text{filter}$.
- **When $\Delta t = 0$:** the filter skips the prediction and corrects its estimate with the measurement. $t_\text{filter}$ stays.
- **When $\Delta t < 0$:** the filter skips the prediction too, and corrects its estimate at $t_\text{filter}$ with the older measurement. $t_\text{filter}$ stays.

**3. The filter doesn't go back in time:** [`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) leaves [`smooth_lagged_data`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L893) at its default `false`, which robot_localization's [description of `smooth_lagged_data`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/doc/state_estimation_nodes.rst#smooth_lagged_data) explains, so the filter doesn't return to $t_s$ to process a late measurement in its place.

The figure shows the second and the third fact for a current and for a late IMU sample:

--8<-- "includes/localization-time-step.html"

So a delayed sample, or a sample with the same stamp as the sample before, can pass the filter's stamp check. If the sample also passes the filter's other input checks, such as the transform into `base_footprint`, the filter corrects its current estimate with the sample, as if the sample were current. A sample that waited in a buffer would count as the robot's yaw rate $\omega_z$ now.

The collapsed box shows the code of the first two facts.

??? quote "ros_filter.cpp and filter_base.cpp: the stamp check, and prediction only forward in time"
    The function [`twistCallback()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2168) checks the stamp of an angular velocity in line 2198, which the excerpt highlights, as [lines 2197–2221 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2197-L2221) show:

    ```cpp linenums="2197" hl_lines="2"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:2197:2221"
    ```

    The function [`processMeasurement()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L205) computes `delta`, $\Delta t$, from `measurement.time_`, $t_s$, and `lastMeasurementTime_`, $t_\text{filter}$. The function calls [`predict()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L210) only when `delta` is positive, and then [`correct()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L55), as [lines 205–234 of `filter_base.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L205-L234) show:

    ```cpp linenums="205"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp:205:234"
    ```

    At its end, the function moves `lastMeasurementTime_` to the measurement's stamp only when `delta` is not negative, as [lines 261–264 of `filter_base.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L261-L264) show:

    ```cpp linenums="261"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp:261:264"
    ```

<a id="the-covariance-in-the-prediction"></a>**The covariance in the prediction:** when the filter predicts, `predict()` moves the filter's uncertainty forward too. The collapsed box shows these lines of the function.

??? quote "The covariance in the prediction: ekf.cpp, lines 379–383"
    `predict()` first moves the state forward by `delta`, the time step $\Delta t$ in s. Then the function moves the state's covariance `estimateErrorCovariance_`, the filter's own uncertainty, as [lines 379–383 of `ekf.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L379-L383) in robot_localization 2.7.7 show:

    ```cpp linenums="379"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp:379:383"
    ```

    - **The comment in line 379:** writes the step as one formula, `P = J * P * J' + Q`. The `P` on the right is the covariance before the prediction, and the `P` on the left is the covariance after the prediction. `J` is `transferFunctionJacobian_`, a matrix that says how a small error in each value before the step shows up in each value after the step. The apostrophe transposes `J`, which swaps the matrix's rows and columns.
    - **Lines 380–382:** carry the covariance through the step, the comment's `J * P * J'`. An error of one value can show up in another value: an error of the heading, for example, becomes an error of the position while the robot drives. A single variance can grow or shrink in these lines.
    - **Line 383:** adds the comment's `Q`, the process noise of the whole step. `Q` is `delta` times `processNoiseCovariance`, the process noise per second. `ekf.yaml` leaves `process_noise_covariance` at its default, which [`processNoiseCovariance_`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L116-L131) sets.
    - **The yaw rate $\omega_z$:** the motion model keeps the yaw rate as it was. So lines 380–382 leave the yaw rate's variance as it is, and line 383 adds $\Delta t$ times the default of 0.02 (rad/s)² per second, from [line 128 of `filter_base.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L128). [What the EKF does with a variance](../../../theory/preliminaries/noise-and-covariance.md#what-the-ekf-does-with-a-variance) on the Noise and Covariance page follows this one value through a prediction and a correction. That page's $q$ is the 0.02 (rad/s)² per second, and the comment's `Q` for the yaw rate is that page's $\Delta t_k\,q$.

Two settings of the EKF sound as if they covered a delayed sample or a repeated stamp. They don't:

- **`sensor_timeout`:** makes the filter predict without a correction when its inputs stop.
- **A rejection threshold:** compares a measurement's value with the filter's prediction, as [What the validator doesn't check](#what-the-validator-doesnt-check) explains.

Neither setting looks at a sample's age, its frame or a repeated stamp.

<a id="what-the-filter-does-with-a-bad-variance"></a>**What the filter does with a bad variance:** robot_localization has a guard of its own for the variances of a measurement. The guard adjusts the reported variance and continues to the distance test, the rejection threshold's comparison of the measurement with the prediction:

- **A negative variance:** `correct()` takes its absolute value.
- **A variance below 10⁻⁹:** `correct()` raises the variance to 10⁻⁹. So a variance of 0 becomes a tiny one. Next to a much larger variance of the filter's prediction, the measurement then gets almost the whole weight, if the update passes the distance test.

The first measurement that reaches the filter skips the variance guard and the distance test. [Lines 236–259 of `filter_base.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L236-L259) copy its values into the state and their covariances into the state's covariance, for the values that the filter takes from the measurement.

??? quote "filter_base.cpp, lines 236–259: the first measurement sets the state"
    The excerpt shows the branch for the first measurement. `updateVector_` says for each of the state's variables whether the filter takes the value from the measurement. The other variables and their covariances stay as they are:

    ```cpp linenums="236"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp:236:259"
    ```

In an IMU message, a covariance of all zeros means that the covariance is unknown, as [The IMU's message](../../../theory/preliminaries/noise-and-covariance.md#the-imus-message) on the Noise and Covariance page explains. If such a sample reached a correction, only the yaw rate's variance of 0 would reach the guard. The filter fuses only the yaw rate of the IMU's angular velocity, and [`two_d_mode`](configuration.md#what-two_d_mode-does) gives the roll rate and the pitch rate a variance of 10⁻⁶. The guard would raise the yaw rate's 0 to 10⁻⁹, and the filter would count the yaw rate as nearly exact. So the validator's [check 3](#checks-1-to-3-the-samples-form) drops a sample whose three variances of the angular velocity aren't all positive, before the sample reaches the filter. The −1 that marks a field as unavailable never reaches this arithmetic, because robot_localization's message reader skips such a field.

??? quote "ekf.cpp, lines 120–144: negative and very small variances"
    [Lines 120–144 of `ekf.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L120-L144) show the two replacements in `correct()`, for each variance `measurementCovarianceSubset(i, i)` of the values that the filter takes from the measurement:

    ```cpp linenums="120"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp:120:144"
    ```

## The five checks

A sample is valid only if it passes all five checks. For each sample, the node calls [`drop_reason_or_record()`](tests/validator.md#drop_reason_or_record-the-decision-about-a-sample), a method of the class [`ImuValidator`](tests/validator.md#what-the-tests-call). The page about the validator's tests walks through it. The method runs the checks and returns the reason of the first one that fails. For a valid sample, the method stores the sample's stamp and the ROS time of its arrival in two attributes of the validator, `last_valid_stamp` and `last_valid_arrival_time`, and returns `None`, which stands for "no reason to drop". In the figures and in the text, $t$ is the ROS time, the node's clock at the moment the sample arrives. $t_s$ is the sample's stamp, and $t_\text{last}$ is the stamp of the last sample that the node forwarded.

Before the first check, the node drops every sample while the ROS time is zero, because it can't judge a stamp without a clock. In the simulation, the parameter [`/use_sim_time`](https://github.com/ros/ros_comm/blob/1.17.0/clients/rospy/src/rospy/impl/simtime.py#L71-L93) is true, and the ROS time is the time of the last message on Gazebo's topic `/clock`. Until the node has received the first message there, the ROS time is zero. On the robot, the ROS time is the SBC's system clock, which doesn't read zero. The validator's tests page explains this in [Where the ROS time comes from](tests/validator.md#where-the-ros-time-comes-from). [`frame_id`](#checks-1-to-3-the-samples-form), [`max_age`](#check-4-the-stamp-against-the-ros-time) and `max_future` are the node's parameters, which [`ekf.launch`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch) sets.

### Checks 1 to 3: the sample's form

The first three checks look at the sample's frame, values and variances, fields of its [`sensor_msgs/Imu`](configuration.md#the-messages-and-their-fields) message. Each of the three figures shows the fields that its check reads, for a sample that passes and for one that the node drops.

**1. The frame:** [`check_frame()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L305) checks that the sample's `header.frame_id` is the node's parameter [`frame_id`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch#L31), `imu_link`. The EKF needs this frame to turn the measured rate into the robot's frame with TF.

--8<-- "includes/localization-validator-frame.html"

**2. The values:** [`check_finite_values()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L309) checks that the three components of the angular velocity $\tilde{\boldsymbol\omega}$ and of the accelerometer's reading $\tilde{\mathbf f}$, the field `linear_acceleration`, are finite numbers, so that none is NaN or infinite.

--8<-- "includes/localization-validator-values.html"

**3. The variances:** [`check_angular_velocity_covariance()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L316) checks that the nine values of the angular velocity's covariance are finite, and that its diagonal, the three variances $\sigma^2$, is positive. The figure lays the covariance out as [the figure of the covariances](configuration.md#the-variances) does. [What the filter does with a bad variance](#what-the-filter-does-with-a-bad-variance) says what robot_localization would do with such a sample without this check.

--8<-- "includes/localization-validator-variances.html"

### Check 4: the stamp against the ROS time

[`check_not_too_old()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L330) and [`check_not_too_far_ahead()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L326) check that the sample's stamp lies in this interval:

$$
t - \texttt{max\_age} \le t_s \le t + \texttt{max\_future}
$$

A stamp can fail only one of the two checks, so their order doesn't matter. The figure shows samples inside and outside the interval:

--8<-- "includes/localization-validator-time.html"

- **Not too old:** the stamp is at most [`max_age`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch#L32), 0.1 s, older than the ROS time. That is five samples at the IMU's 50 Hz. On the robot, a sample takes time to travel from the Teensy over USB and through rosserial's node. So its stamp is normally a little older than the ROS time when the sample arrives, as sample B. A sample that waited long in a buffer on the way is older than `max_age`, as sample A.
- **Not too far ahead:** the stamp is at most [`max_future`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch#L33), 0.02 s, ahead of the ROS time. That is one sample. The Teensy stamps a sample with its own clock, which rosserial synchronizes only approximately with the SBC's clock. The offset that remains between the two clocks can put a stamp ahead of the ROS time, as sample C. In the simulation, a sample can arrive before the node has received the matching message on the topic `/clock`. Sample D is ahead by more than `max_future`. `max_future` is the allowed difference, not a measured delay.

The values of `max_age` and `max_future` are initial policy values, not standard IMU limits. They stay until the latency of the robot's USB link and rosserial is measured. The issue [IMU validator: measure the samples' age on the robot, then set max_age and max_future (diffbot#219)](https://github.com/ros-mobile-robots/diffbot/issues/219) plans this measurement.

### Check 5: the stamp against the last forwarded sample

[`check_stamp_later_than_last_valid()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L334) checks that the sample's stamp is later than the stamp of the last forwarded sample: $t_s > t_\text{last}$. A sample with an older stamp arrived out of order, as sample E. A sample with the same stamp isn't newer, as sample F. The validator compares only the stamps, not the values:

--8<-- "includes/localization-validator-order.html"

When the ROS time goes back, for example after a call of the service `/gazebo/reset_simulation`, the order check starts over from the new time. The validator's tests page explains how in [a clock that goes back](tests/validator.md#clear_last_valid_sample_times_if_clock_went_back-a-clock-that-goes-back).

## What the validator doesn't check

- **Other fields of the message:** the orientation, the acceleration's covariance, or whether a covariance matrix is positive definite. So the validator doesn't validate every field of a [`sensor_msgs/Imu`](configuration.md#the-messages-and-their-fields) message.
- **Whether a value is plausible:** the validator looks at a sample's form and its time only. A yaw rate $\tilde\omega_z$ of 100 rad/s with a fresh stamp is valid.

The validator also never gives an old sample a new stamp.

Judging a value is a statistical test inside robot_localization, which a **rejection threshold** switches on. An update is the group of values from one message that the filter uses in one correction, for example the wheel odometry's three velocities. An odometry input can have a threshold for its pose update and one for its velocity update. An IMU input can have one for its orientation, one for its angular velocity and one for its linear acceleration. With a threshold, the filter doesn't fuse an update that lies too far from the filter's own prediction. The filter measures "too far" as a [Mahalanobis distance](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/doc/state_estimation_nodes.rst#sensor_threshold): the difference between the measurement and the prediction, counted in units of their combined uncertainty. For an update of one value, the distance is the number of standard deviations between the measurement and the prediction. For an update of several values, the distance is one number for all of them together, not a limit for each value. The test compares an input with the filter's prediction, not with the other input.

The figure below the list shows the distance $d$ for one value and for two values, with example numbers:

- **One value, an IMU sample's yaw rate:** this is the update that [`imu0_twist_rejection_threshold`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L1417) would test. The prediction of the yaw rate $\omega_z$ has the standard deviation $\sigma_\text{pred}$, 0.015 rad/s in the example. The IMU's measurement has the standard deviation $\sigma_\text{IMU}$, 0.02 rad/s, the square root of the firmware's variance 4 · 10⁻⁴ (rad/s)². The difference $y$ between the measurement and the prediction is 0.05 rad/s in the example. The prediction's error and the measurement's error are independent, so the variance of the difference is the sum of the two variances. The difference counts in units of the square root of that sum:

    $$
    \begin{aligned}
    d &= \frac{|y|}{\sqrt{\sigma_\text{pred}^2 + \sigma_\text{IMU}^2}} \\
    &= \frac{0.05\ \text{rad/s}}{\sqrt{(0.015\ \text{rad/s})^2 + (0.02\ \text{rad/s})^2}} \\
    &= \frac{0.05\ \text{rad/s}}{0.025\ \text{rad/s}} = 2
    \end{aligned}
    $$

- **Two values, the wheel odometry's forward speed and yaw rate:** these are two of the velocities that [`odom0_twist_rejection_threshold`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L1126) would test together. The forward speed $v_x$ and the yaw rate $\omega_z$ each have their own difference, $y_{v_x}$ and $y_{\omega_z}$, and their own standard deviation of the prediction and the measurement together, $\sigma_{v_x}$ and $\sigma_{\omega_z}$. The wheel odometry's variances are 0.001 (m/s)² for $v_x$ and 0.03 (rad/s)² for $\omega_z$. With the same prediction of the yaw rate as above and a prediction of the forward speed with the standard deviation 0.024 m/s, the example's values are:

    $$
    \begin{aligned}
    \sigma_{v_x} &= \sqrt{0.001\ (\text{m/s})^2 + (0.024\ \text{m/s})^2} \\
    &\approx 0.04\ \text{m/s} \\
    \sigma_{\omega_z} &= \sqrt{0.03\ (\text{rad/s})^2 + (0.015\ \text{rad/s})^2} \\
    &\approx 0.17\ \text{rad/s}
    \end{aligned}
    $$

    The wheel odometry's yaw rate has 75 times the IMU's variance, so its $\sigma_{\omega_z}$ is about seven times the 0.025 rad/s of the IMU's example. Each difference counts in units of its own standard deviation. In this example the two differences, $y_{v_x}$ and $y_{\omega_z}$, have the covariance 0, so the squares of the two counted differences add up to the square of the distance:

    $$
    d^2 = \left(\frac{y_{v_x}}{\sigma_{v_x}}\right)^2 + \left(\frac{y_{\omega_z}}{\sigma_{\omega_z}}\right)^2
    $$

    All measurements with the same distance lie on an ellipse around the prediction, and a threshold is one of these ellipses. So a measurement can lie within two standard deviations in each value alone and still have a distance of more than 2, as Q.

The two cases are reduced examples. The updates of this configuration also hold the zeros that [`two_d_mode`](configuration.md#what-two_d_mode-does), the setting for a robot on a flat floor, adds, and the wheel odometry's update also holds the sideways speed $v_y$, as the collapsed boxes below the figure explain.

--8<-- "includes/localization-distance.html"

[`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) sets no rejection threshold, so this test is off for both inputs. The filter's other handling of an input stays: the stamp-order check, the transform into `base_footprint`, the selection by the [two lists](configuration.md#the-two-lists), and leaving out values that are not finite. The test is off for two reasons:

- **The robot's variances are starting values:** the firmware and the drive controller publish fixed variances. Whether these fit while the robot drives isn't checked yet. A threshold counts in these uncertainties, so a number chosen today would mean little.
- **A threshold needs recorded drives:** a threshold that is too tight rejects valid changes of the motion, for example the start of a turn. Recordings at rest can't show how the test behaves when the robot accelerates, turns and slips.

The issue [EKF: evaluate outlier rejection on recorded drives (diffbot#205)](https://github.com/ros-mobile-robots/diffbot/issues/205) covers the evaluation of the thresholds on recorded drives of the robot.

<a id="the-correction-in-the-code"></a>**The correction in the code:** the first collapsed box walks through robot_localization's code of a correction, with the test in its place. The second box gives the thresholds' parameter names.

??? info "The correction in the code: how robot_localization 2.7.7 corrects its estimate and tests an update"
    [What the EKF does with a variance](../../../theory/preliminaries/noise-and-covariance.md#what-the-ekf-does-with-a-variance) on the Noise and Covariance page explains a correction of one value with three formulas: the gain, the corrected estimate and its variance. robot_localization calculates the same three with matrices, because one update can hold several values, and tests the update's distance after the first of the three. The table lists what the Noise and Covariance page, this page and the code call the same quantities. On the Noise and Covariance page, the state is one value, so the whole state and the update's values are the same there. Both pages' examples start from a prediction of 0.50 rad/s. The other numbers differ, because each example belongs to its own figure: that page's IMU measures 0.46 rad/s against a prediction's variance of 0.03 (rad/s)², and this page's IMU measures 0.55 rad/s against a prediction's standard deviation of 0.015 rad/s.

    | Quantity | Noise and Covariance | This page | The code |
    |:--|:--|:--|:--|
    | The prediction, the whole state | $\hat x_k^-$ | $\hat{\mathbf{x}}$, the estimate right before the correction | `state_` |
    | The prediction of the update's values | $\hat x_k^-$ | $\mathbf{H} \hat{\mathbf{x}}$ | `stateSubset` |
    | The prediction's covariance, the whole state | $P_k^-$ | $\mathbf{P}$ | `estimateErrorCovariance_`. Lines 194–197 change this covariance, and only when the update passes the test |
    | The prediction's variance of the update's values | $P_k^-$ | $\sigma_\text{pred}^2$ for one value, $\mathbf{H} \mathbf{P} \mathbf{H}^\mathsf{T}$ for several | `stateToMeasurementSubset * pht`, in line 161 |
    | The measurement | $z_k$ | $\mathbf{z}$ | `measurementSubset` |
    | The measurement's variance | $R_k$ | $\sigma_\text{IMU}^2$ for the IMU's yaw rate, $\mathbf{R}$ for an update's values after the transform and after [the guard for a bad variance](#what-the-filter-does-with-a-bad-variance), with the variances that `two_d_mode` adds | `measurementCovarianceSubset` |
    | The gain | $K_k$ | $\mathbf{K}$ | `kalmanGainSubset`, from line 162 |
    | The difference, called the innovation | $z_k - \hat x_k^-$ | $y$ for one value, $\mathbf{y}$ for several | `innovationSubset`, from line 164 |
    | The time step | $\Delta t_k = t_k - t_{k-1}$, from one measurement to the next | $\Delta t = t_s - t_\text{filter}$ | `delta` |
    | The process noise | $q$, the yaw rate's value per second | no symbol: the parameter `process_noise_covariance`, per second, for all values | `processNoiseCovariance` |

    The function [`correct()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L55) handles every update after the filter's first measurement, which sets the state without a correction. The function's comments number four steps. Steps 1, 3 and 4 are the three formulas, and step 2 is the test. So the function computes the gain, tests the distance, and only when the update passes the test, applies the gain to the state and writes the new covariance. [Lines 159–164 of `ekf.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L159-L164) show step 1 and the difference:

    ```cpp linenums="159"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp:159:164"
    ```

    The names and symbols that the table doesn't explain:

    - `stateToMeasurementSubset`, $\mathbf{H}$: the matrix that picks the update's variables out of the state, with one row for each value of the update.
    - `pht`: $\mathbf{P} \mathbf{H}^\mathsf{T}$, from line 160.
    - `hphrInv`: the inverse of $\mathbf{H} \mathbf{P} \mathbf{H}^\mathsf{T} + \mathbf{R}$, from line 161. $\mathbf{H} \mathbf{P} \mathbf{H}^\mathsf{T} + \mathbf{R}$ is the covariance of the difference between the measurement and the prediction.
    - The raised $\mathsf{T}$ transposes a vector or a matrix, and the raised $-1$ inverts a matrix. The code's comments write the transpose as an apostrophe, so their `PH'` is $\mathbf{P} \mathbf{H}^\mathsf{T}$. Their division by `(HPH' + R)` is the multiplication with `hphrInv` in line 162.

    [Lines 166–183 of `ekf.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L166-L183) bring the difference of an angle into the range from −π to π. A measured heading of 179° and a predicted heading of −179° give a difference of 358°, which these lines turn into −2°. The robots' updates hold no measured angle, only the zeros for roll and pitch that `two_d_mode` adds, so these lines change nothing for the robots.

    ??? quote "ekf.cpp, lines 166–183: the difference of an angle"
        For roll, pitch and the heading, the excerpt adds or subtracts a full turn, `TAU`, until the difference lies between −π and π:

        ```cpp linenums="166"
        --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp:166:183"
        ```

    [Lines 185–207 of `ekf.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L185-L207) show steps 2 to 4. The excerpt highlights the test in line 186, the state in line 189 and the covariance in lines 194–197. Lines 199–206 wrap the state's angles in the same way and write a debug message:

    ```cpp linenums="185" hl_lines="2 5 10 11 12 13"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp:185:207"
    ```

    Line 186 passes the difference and `hphrInv` to the test, after the gain is computed and before the gain is applied. The test compares the squared distance $d^2$ of the update with the square of the threshold. The squared distance is:

    $$
    \begin{aligned}
    d^2 &= \mathbf{y}^\mathsf{T} \left(\mathbf{H} \mathbf{P} \mathbf{H}^\mathsf{T} + \mathbf{R}\right)^{-1} \mathbf{y} \\
    \mathbf{y} &= \mathbf{z} - \mathbf{H} \hat{\mathbf{x}}
    \end{aligned}
    $$

    - $\mathbf{z}$: the values of this update after the transform into `base_footprint`, for example the three velocities of one wheel odometry message, together with the zeros that `two_d_mode` adds.
    - $\hat{\mathbf{x}}$: the filter's state estimate right before this correction. The filter predicts the estimate to the measurement's stamp when that stamp is later than the filter's time. A late measurement is compared with the estimate as it is.

    The filter doesn't fuse the update when $d^2$ is the threshold's square or more. The function [`checkMahalanobisThreshold()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L384) computes `sqMahalanobis`, $d^2$, from `innovation`, $\mathbf{y}$, and `invCovariance`, which is `hphrInv`. `nsigmas` is the threshold. [Lines 384–401 of `filter_base.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L384-L401) show the function:

    ```cpp linenums="384"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp:384:401"
    ```

    When the state is one value that a sensor measures directly, as on the Noise and Covariance page, $\mathbf{H}$ is 1. The comments' formulas of steps 1 and 3 are then the first two of the three formulas. The distance is the one of the figure above, with $\mathbf{H} \mathbf{P} \mathbf{H}^\mathsf{T} = \sigma_\text{pred}^2$ and $\mathbf{R} = \sigma_\text{IMU}^2$. Step 4 writes the new covariance in the Joseph form, a longer formula whose result suffers less from the rounding of the computer's arithmetic. For one value, the Joseph form is $(1 - K)^2 P + K^2 R$, which is the third formula's $(1 - K)\,P$ with this gain. [The covariance ellipse](../../../theory/preliminaries/noise-and-covariance.md#the-covariance-ellipse) on the Noise and Covariance page explains the distance $d$ for two values.

??? info "The rejection thresholds: the parameters' names and their default"
    The threshold for the wheel odometry's velocities is `odom0_twist_rejection_threshold`. The parameter tests the whole velocity update at once: $v_x$, $v_y$ and $\omega_z$, together with the zeros that `two_d_mode` adds. When the update fails the test, the filter fuses none of the three velocities. No parameter tests the yaw rate alone.

    The threshold for an IMU's angular velocity is `imu0_twist_rejection_threshold`. The [parameter documentation](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/doc/state_estimation_nodes.rst#sensor_threshold) calls it [`imu0_angular_velocity_rejection_threshold`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/doc/state_estimation_nodes.rst#sensor_threshold), but robot_localization 2.7.7 reads the name with `twist`, as [lines 1414–1418 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L1414-L1418) show:

    ```cpp linenums="1414"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:1414:1418"
    ```

    Without the parameter, the threshold is the largest number that a `double` holds, `std::numeric_limits<double>::max()` in line 1418. The filter still computes the distance of every update, and every finite squared distance passes.

## The validator's diagnostics

The validator publishes its counts on the topic `/diagnostics`, next to the EKF's own status there: how many samples it forwarded, and how many it dropped for which reason. The function [`health()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L143) sets the status. The status is an error in three cases: before the validator has forwarded its first sample, after the ROS time went back until the validator forwards a sample again, and when the validator forwarded no sample for more than [`SILENCE_LIMIT`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L101), 1 s. The status is a warning when the validator dropped samples since its last report and none of the three errors applies. [`TestHealth`: the status](tests/validator.md#testhealth-the-status) on the validator's tests page lists the level for each case.

??? example "The conditions of `health()`, `imu_validator.py`, lines 150–160"

    `health()` looks at three conditions in their order, and the first one that holds sets the level and the message. The excerpt shows them, from [`imu_validator.py`, lines 150–160]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L150-L160):

    ```python title="imu_validator.py: the conditions of health()" linenums="150"
    --8<-- "{{ ekf_test_src_raw }}/diffbot_control/scripts/imu_validator.py:150:160"
    ```

`rostopic echo /diagnostics` prints the reports as text. `rosrun rqt_runtime_monitor rqt_runtime_monitor` shows them in a window, sorted into errors, warnings and OK, with the values of the entry that you click. rqt_robot_monitor shows nothing here, because it reads the topic `/diagnostics_agg` of a diagnostic aggregator, which the launch files don't start.

The example comes from the simulation, at the commit [`ead3402`](https://github.com/ros-mobile-robots/diffbot/commit/ead34027a9507c65d7415f93817177340d60d549) of the diffbot repository, with Remo and `ekf:=true`. Five IMU samples stamped 0.5 s before the ROS time were sent by hand on the topic `/diffbot/imu/data_raw`, next to the simulated IMU's own samples. The validator dropped four of them before its report at the ROS time 16 s, and the fifth before its next report. The picture shows the report at 16 s in rqt_runtime_monitor, next to the two entries of robot_localization's node:

<figure markdown="span">
![rqt_runtime_monitor's two panes, one above the other. The upper pane lists the entry of the IMU sample validator under Warnings and two entries of the EKF under Ok. The lower pane shows the selected validator entry: the message "dropped 4 samples since the last report", 792 samples forwarded and 4 dropped as too old.](../images/localization-runtime-monitor.png){ width="446" }
<figcaption>rqt_runtime_monitor in the simulation, at the ROS time 16 s. The window shows the list of entries and the selected entry's values side by side. The picture puts the list above the values. The robot's diagnostics are not recorded yet.</figcaption>
</figure>

The collapsed box shows the same report as `rostopic echo /diagnostics` prints it. The level 1 is a warning.

??? example "The validator's report at 16 s, as text"
    ```yaml
    header:
      seq: 8
      stamp:
        secs: 16
        nsecs:         0
      frame_id: ''
    status:
      -
        level: 1
        name: "diffbot/imu_validator: IMU sample validator (imu/data_raw to imu/data_validated)"
        message: "dropped 4 samples since the last report"
        hardware_id: "imu"
        values:
          -
            key: "Samples forwarded"
            value: "792"
          -
            key: "Dropped, too old"
            value: "4"
    ```
