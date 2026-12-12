# IMU: Bosch BNO055

An inertial measurement unit (IMU) measures how the robot turns and accelerates: its gyroscope measures the **angular velocity** about three axes, its accelerometer the **specific force**, the acceleration minus gravity, which at rest reads gravity's magnitude $g$ ≈ 9.8 m/s² upwards. DiffBot and Remo use the [Adafruit 9-DOF Absolute Orientation IMU Fusion Breakout](https://www.adafruit.com/product/2472) with Bosch's [BNO055](https://www.bosch-sensortec.com/en/products/smart-sensor-systems/bno055): an accelerometer, a gyroscope and a magnetometer in one package, with a processor that fuses them. Both robots use the same board, which is moved from one robot to the other.

??? info "Why the accelerometer reads +9.8 m/s² upward at rest"
    The accelerometer contains a tiny suspended mass. When the robot rests on the floor, the floor supports the robot, and the sensor's suspension supports that mass against gravity. It's like the upward force you feel from the floor on your feet.

    The reading is the **specific force**, also called **proper acceleration**: the acceleration relative to free fall. With z pointing upward, gravity is $-g$ = −9.81 m/s². The resting sensor therefore reads 0 − (−9.81) = +9.81 m/s², although the robot's velocity doesn't change. In ideal free fall, the sensor and its mass fall together, and the reading is zero.

    [Analog Devices](https://www.analog.com/en/resources/technical-articles/accelerometer-and-gyroscopes-sensors-operation-sensing-and-applications.html) explains the mass on its springs and how its movement is measured. [REP 145](https://github.com/ros-infrastructure/rep/blob/master/rep-0145.rst#data-sources), the ROS convention for IMU data, specifies +g on an upward axis at rest.

<figure markdown>
  ![Adafruit Bosch BNO055 IMU]({{ asset_dir }}/components/bno055.jpg)
  <figcaption>Adafruit Bosch BNO055 IMU</figcaption>
</figure>

The robot uses one value from it: the **yaw rate** $\omega_z$, the angular velocity about the upward axis. The [extended Kalman filter (EKF)](robot_localization.md) on the robot's computer fuses it with the wheel odometry, which, on its own, estimates turns less well. The BNO055 sits on the Teensy's I2C bus, and the Teensy's firmware publishes its measurements over [rosserial](../../processing_units/teensy-mcu.md#other-boards-such-as-an-arduino).

To estimate your robot's remaining gyroscope bias $b$ at rest and to measure how much the IMU's readings scatter, follow [Measure IMU Bias and Noise at Rest](noise-at-rest.md).

[Localization: Wheel Odometry and IMU (EKF)](robot_localization.md) explains the EKF. In the Gazebo simulation, a simulated IMU publishes on the same topic, with the same message type and frame and with the orientation marked unavailable, as [IMU: Simulation](simulation/index.md) shows. The simulation sets its noise's standard deviation $\sigma$, and its IMU plugin writes $\sigma^2$ as the [variances](../../theory/preliminaries/noise-and-covariance.md#the-variance-and-the-standard-deviation) in the message's covariances, instead of the firmware's settings, as [the simulation and the real robot](simulation/index.md#the-simulation-and-the-real-robot) explains.

!!! info "Checked on Remo"
    The firmware passed the [bench checks](#bench-checks) on Remo with the wheels off the ground, using both a Teensy 3.2 and Remo's own Teensy 4.0 ([Teensy 4.0 results](https://github.com/ros-mobile-robots/diffbot/issues/169#issuecomment-6600460527)). A tilt test established the board's orientation. Remo's model includes that orientation and the separately checked position on the breadboard ([Remo's mounting](simulation/position-and-axes.md#the-mounting-on-each-robot)). On DiffBot, the IMU's mounting still needs to be measured, and the firmware checked on DiffBot itself. The EKF still needs a test with the real IMU.

## Wiring to the Teensy

On Remo, the BNO055 shares the Teensy's first I2C bus, `Wire`, with the motor driver ([Adafruit Motor FeatherWing](../../components.md)). On the Teensy 4.0 and 3.2, `Wire` uses pin 18 for SDA and pin 19 for SCL ([PJRC: Wire library](https://www.pjrc.com/teensy/td_libs_Wire.html)):

| BNO055 breakout | Teensy | Note |
|:--|:--|:--|
| VIN | 3.3V | The breakout takes 3.3 to 5 V. 3.3 V is the Teensy's logic level |
| GND | GND | |
| SDA | 18 (SDA) | The breakout has a 10 kΩ pull-up resistor on SDA and SCL |
| SCL | 19 (SCL) | |
| ADR | not connected | I2C address 0x28. Connected to 3.3 V: 0x29, then set `IMU_BNO055_ADDRESS` |

The other pins (3Vo, RST, INT, PS0, PS1) stay unconnected. 3Vo is the breakout's 3.3 V output. Adafruit's [pinouts page](https://learn.adafruit.com/adafruit-bno055-absolute-orientation-sensor/pinouts) describes all of them. The FeatherWing's address is 0x60, so the two don't collide.

## What the firmware publishes

The firmware in [`diffbot_firmware`](https://github.com/ros-mobile-robots/diffbot/tree/noetic-devel/diffbot_firmware) reads the BNO055 in its IMU fusion mode (accelerometer and gyroscope, without the magnetometer, called IMUPLUS in Bosch's and Adafruit's libraries) and publishes `/diffbot/imu/data_raw`, a [`sensor_msgs/Imu`](http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/Imu.html) message, at 50 Hz:

| Field | Content |
|:--|:--|
| `header.frame_id` | `imu_link`: the sensor's own axes. The robot's URDF places this frame where the board sits |
| `header.stamp` | ROS time before the read |
| `angular_velocity` | rad/s, from the gyroscope |
| `linear_acceleration` | m/s², the specific force, including gravity |
| `orientation` | Not provided. The first element, `orientation_covariance[0]`, is −1 because the [orientation is unavailable](../../theory/preliminaries/noise-and-covariance.md#the-imus-message). [REP 145](https://www.ros.org/reps/rep-0145.html) defines the −1 as "no data" for a field |
| covariances | The [diagonal of the covariance matrix](../../theory/preliminaries/noise-and-covariance.md#the-3-3-matrix) holds the starting variances $\sigma^2$ for the angular velocity and the acceleration: 4 · 10⁻⁴ (rad/s)² and 10⁻² (m/s²)². At rest, the [bench checks](#bench-checks) measured much smaller sample variances $s^2$, but driving adds vibration and drift |

The chip's own orientation estimate isn't read: the EKF uses only the angular velocity. The topic's name is REP 145's for accelerometer and gyroscope data without an orientation.

The settings are in [`diffbot_base_config.h`]({{ diffbot_repo_url }}/diffbot_firmware/lib/config/diffbot_base_config.h): `IMU_BNO055_ADDRESS` and `IMU_PUBLISHER_CONFIG`. The second is one value of the type `ImuPublisherConfig` from [`imu_config.h`]({{ diffbot_repo_url }}/diffbot_firmware/lib/imu/imu_config.h), with these fields:

| Field | Robot's value | What it's for |
|:--|:--|:--|
| `enabled` | `true` | `false` for a robot without an IMU: no topic, no I2C traffic |
| `period_ms` | 20 | The sampling period, 50 Hz |
| `retry_ms` | 10000 | Look for a missing or failed IMU again after 10 s |
| `read_budget_us` | 10000 | Drop a sample whose read took longer than 10 ms |
| `frame_id` | `"imu_link"` | `header.frame_id` |
| `angular_velocity_variance` | 4.0e-4 | (rad/s)², on the covariance's diagonal |
| `linear_acceleration_variance` | 1.0e-2 | (m/s²)², on the covariance's diagonal |

The compiler checks the field types. A build-time check (`static_assert`) rejects invalid values, such as a read budget as long as the sampling period. The unit tests pass settings of their own. The comment in the configuration header explains the covariances' starting values with the datasheet's noise and offsets.

## How the firmware reads it

[`lib/imu`]({{ diffbot_repo_url }}/diffbot_firmware/lib/imu/README.md) has a small driver of its own for the BNO055, instead of [Adafruit's library](https://github.com/adafruit/Adafruit_BNO055), so that every I2C transfer is checked and the start-up's waits don't hold up the firmware's loop:

- **The start-up doesn't block the motor control:** a reset of the chip takes about 650 ms, and each switch of its operating mode up to 19 ms (Bosch's [datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf)). The driver goes through the steps as a state machine: configuration mode, reset, settings written and read back, IMU mode, until the chip reports that its fusion runs. Instead of sleeping through those times, each pass through the firmware's loop checks whether the next step is due and does it. Most steps take one or two transfers. The step that writes the settings and reads them back takes 14, about 4 ms, once per start-up. The transfers themselves are synchronous: the loop waits while one runs, about 0.3 ms for one register and about 3 ms for a whole sample (26 bytes) at I2C's standard clock of 100 kHz. The waits for the chip to finish resetting and start its fusion have deadlines. If either wait reaches its deadline, the driver fails the start-up on the next loop pass. The firmware tries again after [`retry_ms`](#what-the-firmware-publishes). On Remo, the control loop kept its 20 Hz while the IMU was unplugged ([bench checks](#bench-checks)).
- **A sample is published only if it's good:** the read succeeded and took at most `read_budget_us` (10 ms: a later result is dropped, but the budget can't cut a transfer short), the chip still is in IMU mode with the right units and its fusion runs. A stalled or unplugged IMU stops the topic instead of repeating old values with new stamps. After ten failed reads in a row, the firmware starts the chip again. A missing IMU is looked for again every `retry_ms` (10 s). The robot drives without an IMU, too.
- **Stamps are ROS time:** [rosserial](../../processing_units/teensy-mcu.md#other-boards-such-as-an-arduino) takes the time from the robot's computer and synchronizes the Teensy's clock with it every few seconds. Until the first synchronization after a connection, the firmware publishes nothing, because a stamp would carry the Teensy's uptime instead of ROS time.
- **The 50 Hz rate counts on the Teensy's own clock:** the firmware times it with [`millis()`](../diffbot_base/low-level.md#timing-with-the-mcus-clock), so the rate doesn't change when ROS time jumps, for example when the Teensy connects to a computer whose clock is earlier.

**Unit tests on the PC:** `.docker/firmware/run.sh pio test -e native -e native_googletest`, from the root folder of the diffbot repository, runs the tests in [`diffbot_firmware/test`]({{ firmware_tests_src_url }}/diffbot_firmware/test) in the firmware container ([Running the checks locally](../../development/ci.md#running-the-checks-locally)). The bus code's suite is written with [GoogleTest](../../development/firmware-unit-tests.md#which-framework-for-a-new-test) and the other three with Unity, each with an environment of its own in that command. They run the driver, the bus code, the time-sync check and the publisher with a fake sensor, I2C bus, serial port and clock, and with rosserial's own message parser. CI runs them in the firmware workflow ([Testing and CI](../../development/ci.md)). They check the logic, not the hardware.

## Bench checks

With the bringup running on the robot and its wheels off the ground:

1. **Rate and stamps:** `rostopic hz /diffbot/imu/data_raw` shows about 50 Hz, and the stamps in `rostopic echo /diffbot/imu/data_raw` are the current ROS time.
2. **Axes and signs:** with the robot level and still, the accelerometer's upward axis reads about +9.8 m/s². Turning the robot counterclockwise by hand, seen from above, gives a positive angular velocity about that axis ([REP 103](https://www.ros.org/reps/rep-0103.html)). These checks identify the upward axis and its sign. To check the horizontal axes, lift the robot's front slightly and hold the robot still while reading the acceleration. Return the robot to level, then lift the left side and hold still again. For sensor axes aligned with the robot's directions, a horizontal axis pointing toward the raised side reads positive. An axis pointing the opposite way reads negative. On Remo, raising the front gives positive y and raising the left side gives negative x. These checks establish the orientation of [`imu_link`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/remo.urdf.xacro#L12-L27) in the URDF. The mounting position must be checked separately.
3. **Noise and bias:** a recording of 180 s at rest gives the estimate $\hat b$ of the gyroscope's remaining bias and the sample standard deviation $s$ of each axis, as [Measure IMU Bias and Noise at Rest](noise-at-rest.md) shows.
4. **Faults:** unplugging the IMU stops the topic and logs a warning. While it stays missing, each retry logs another warning. The wheels keep following commands. Plugged back in, it's found at the next try, at most [`retry_ms`](#what-the-firmware-publishes) (10 s) later, and publishes again after its start-up, which takes about another second. The control loop keeps its rate during all this. The firmware's command timeout keeps working: after 1 s without a wheel command, it stops driving the motors and resets the wheels' PIDs ([`COMMAND_TIMEOUT_MS`](https://github.com/ros-mobile-robots/diffbot/blob/1a3b5476e1188565872b0bcc1a3d239d8b2ed529/diffbot_firmware/lib/config/diffbot_base_config.h#L35-L39), [`eStop()`](https://github.com/ros-mobile-robots/diffbot/blob/1a3b5476e1188565872b0bcc1a3d239d8b2ed529/diffbot_firmware/lib/base_controller/base_controller.h#L564-L575)).
5. **Timing:** the control loop keeps its rate with the IMU running, for example `rostopic hz /diffbot/measured_joint_states`.

Remo was checked on 2026-10-31 with firmware `1a3b547` built for the Teensy 3.2, and the ROS commands ran in the [robot container](../../processing_units/robot-container/usage.md). The BNO055 used SDA 18 and SCL 19, with VIN supplied by the Raspberry Pi's 3.3 V ([evidence](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204), checklist [diffbot#169](https://github.com/ros-mobile-robots/diffbot/issues/169)).

| Check | Result |
|:--|:--|
| Rate and stamps | 50.0 Hz. 180 s at rest: $N_\text{msg}$ = 8,986 messages, intervals between the header stamps of 14 to 27 ms. Stamps in current ROS time, also after [rosserial](#how-the-firmware-reads-it) reconnected |
| Axes and signs | At rest in this recording, z reads about +9.7 m/s². Turning left, `angular_velocity.z` is positive. How the board is turned about z came from a later tilt test, below |
| Noise and bias at rest | Gyroscope: estimated bias $\lvert\hat b\rvert$ below 0.0001 rad/s, sample standard deviation $s$ = 0.0005 to 0.0008 rad/s, below the output step $\Delta$ = 1/900 rad/s. The same with the Teensy 4.0 ([Results on Remo](#results-on-remo)) |
| Faults | Unplugged while the wheels turned at 9 rad/s: a warning after ten failed reads (0.2 s), and the wheels kept their speed. Plugged back in: found again within 10 s. With SDA and SCL swapped, it stayed "not found", without blocking the firmware |
| Timing | [`measured_joint_states`](../../development/simulation-test.md#on-the-real-robot) at 20.0 Hz with the IMU running |

The [evidence](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204) has the numbers and log excerpts, [diffbot#169](https://github.com/ros-mobile-robots/diffbot/issues/169) the full checklist.

A [tilt test](https://github.com/ros-mobile-robots/diffbot/issues/169#issuecomment-6684760031) on 2026-11-05 checked the BNO055's axes on Remo using the Teensy 4.0. With the front held raised, the mean $\overline{\tilde f}_y$ of the y readings was +3.21 m/s². With the left side held raised, the mean $\overline{\tilde f}_x$ of the x readings was −7.24 m/s². The z reading remained positive during both tilts and was close to +9.8 m/s² with the robot level. These readings show that the board's y axis points forward, its x axis points right, and its z axis points up when Remo is level. The corresponding URDF orientation is [`imu_rpy="0 0 -1.5707963"`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/remo.urdf.xacro#L27), a −90° rotation about [`chassis_link`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/remo.urdf.xacro#L212-L215)'s z axis. The chip's pin-1 dot sits at the board's front right corner, which with the datasheet's default axes, placement P1 ([BNO055 datasheet, page 27](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=27)) gives the same. Remo's model has this orientation and the checked position on Remo's Raspberry Pi deck ([the mounting arguments in `remo.urdf.xacro`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/remo.urdf.xacro#L12-L27) in [remo_description](../remo_description.md) 2.5.0). The IMU's header pins sit in the breadboard, and `imu_link` lies about 7.6 cm behind the wheel axle and 2.34 cm left of the robot's center line.

## Bias and noise at rest

A gyroscope at rest doesn't read exactly zero. Its readings have an offset, the **bias** $b$, and the **noise** makes them scatter around their expected reading, as [The noise of one value](../../theory/preliminaries/noise-and-covariance.md#the-noise-of-one-value) on the Noise and Covariance page explains. The tool [`imu_noise_at_rest.py`](noise-at-rest.md) estimates the remaining bias and reports the spread, and [Tests: IMU Bias and Noise at Rest](noise-at-rest-tests.md) walks through the tool's tests. Two properties of the BNO055 shape the numbers of the tool's report:

- **The output step $\Delta$:** the chip sends each value as a whole number, and the firmware's [`bno055Convert()`]({{ imu_noise_src_url }}/diffbot_firmware/lib/imu/bno055.cpp#L35-L43) divides the angular velocity's number by 900 and the acceleration's number by 100. The BNO055 therefore reports the angular velocity in steps of $\Delta$ = 1/900 rad/s, about 0.0011 rad/s ([BNO055 datasheet, table 3-22 on page 35](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=35)), and the acceleration in steps of 1/100 m/s², 0.01 m/s² ([table 3-17 on page 33](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=33)). Each reading is a whole number of these steps.
- **The offset that the chip's fusion subtracts:** in the IMU mode that the firmware selects, the BNO055's fusion estimates the gyroscope's offset by a calibration that runs in the background ([datasheet, section 3.11 on page 51](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=51)), and the chip subtracts its estimated offset from the output ([sections 3.6.5.1 and 3.6.5.3 on pages 35 and 36](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=35)). The mean of a recording at rest, $\hat b = \overline{\tilde\omega}_z$ for the yaw rate, therefore estimates the bias that remains in the corrected output. It isn't the bias of the raw sensor, which the firmware never reads.

### Results on Remo

Remo was recorded twice for 180 s at rest: with a Teensy 3.2 on 2026-10-31 ([the bench checks' results in diffbot#160](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204)) and with Remo's own Teensy 4.0 on 2026-11-03 ([the Teensy 4.0 results in diffbot#169](https://github.com/ros-mobile-robots/diffbot/issues/169#issuecomment-6600460527)). The linked comments summarize the bench checks. The table gives the values from the reports that the first version of the tool printed. The recordings weren't run through the tool again. [Read the report](noise-at-rest.md#read-the-report) explains the lines and the columns of the report, which the table's rows follow.

| | Teensy 3.2 | Teensy 4.0 |
|:--|:--|:--|
| Messages $N_\text{msg}$ and rate | 8,986 at 50.00 Hz | 8,990 at 50.00 Hz |
| Intervals between the header stamps | 14 to 27 ms, none over 30 ms | 13 to 26 ms, none over 30 ms |
| Gyroscope's estimated bias $\hat b$, x, y, z (rad/s) | +0.00001, +0.00000, +0.00003 | −0.00003, −0.00001, +0.00005 |
| Gyroscope's sample std dev $s$, x, y, z (rad/s) | 0.00047, 0.00078, 0.00075 | 0.00057, 0.00081, 0.00073 |
| Gyroscope's sample variance $s^2$, x, y, z (10⁻⁷ (rad/s)²) | 2.246, 6.054, 5.614 | 3.194, 6.572, 5.317 |
| Gyroscope distinct values x, y, z | 7, 8, 9 | 10, 11, 9 |
| Acceleration's mean $\overline{\tilde f}$, x, y, z (m/s²) | −0.04515, +0.49016, +9.72929 | −0.23153, +0.07258, +9.78867 |
| Acceleration's sample std dev $s$, x, y, z (m/s²) | 0.020, 0.024, 0.028 | 0.013, 0.026, 0.036 |
| Acceleration distinct values x, y, z | 11, 14, 17 | 11, 19, 21 |
| Estimated gravity magnitude $\lVert\overline{\tilde{\mathbf f}}\rVert$ | 9.742 m/s² | 9.792 m/s² |

Both boards give the same picture, as expected: the Teensy only reads the sensor's registers. The magnitude $\lvert\hat b\rvert$ of the gyroscope's estimated bias stays below 0.0001 rad/s, less than a tenth of one output step $\Delta$. [Measure IMU Bias and Noise at Rest](noise-at-rest.md) shows with an example how a mean and a standard deviation can lie below one step. The gyroscope's sample standard deviation $s$ is smaller than one step too, and each axis read only 7 to 11 different values in 180 s. The gyroscope's sample variance $s^2$, 2 to 7 · 10⁻⁷ (rad/s)², is about a thousand times smaller than the firmware's starting value $\sigma^2$ = 4 · 10⁻⁴ (rad/s)².

### From the report to the EKF

!!! abstract "Why is the yaw-rate variance higher than the sample variance at rest?"
    The firmware allows for a steady gyroscope bias $b$ that Remo's sample variance $s^2$ can't reveal. The BNO055 subtracts its estimate of the bias, but some offset can remain ([step 2](#in-the-firmware)).

    For the same prediction, the EKF gives a yaw-rate reading less weight in a correction with the firmware's $\sigma^2$ than with the measured $s^2$. The larger variance leaves the bias in the reading. [The EKF doesn't estimate bias](robot_localization.md#the-filters-state), so a persistent offset can still [make the heading drift](#why-bias-still-matters).

    A recording at rest also misses vibration from driving. Treat the firmware's variance as a cautious starting value. [Before changing the setting](#before-changing-the-setting), compare readings taken while driving with an independent yaw-rate reference.

When the EKF corrects its estimate with a yaw-rate reading $\tilde\omega_{z,i}$, the variance $\sigma^2$ in the IMU message helps determine how much weight the reading gets. The tilde marks a measured value and $i$ numbers the readings. For one reading, the firmware assumes a standard deviation $\sigma$ = 0.02 rad/s. The setting [`angular_velocity_variance`]({{ imu_noise_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L75) holds the square, (0.02 rad/s)² = 0.0004 (rad/s)² = 4 · 10⁻⁴ (rad/s)².

How does that assumption compare with Remo's readings at rest? The Teensy 4.0 column of [Results on Remo](#results-on-remo) gives a sample standard deviation $s$ = 0.00073 rad/s for the yaw rate. In the figure, compare the widths of the two intervals. Each extends one standard deviation on either side of zero, on the same scale.

--8<-- "includes/imu-noise-report-to-ekf.html"

Steps 1 and 2 follow the figure's dashed arrows to compare the report's $s$ with the firmware's $\sigma$. Steps 3 and 4 follow the solid arrows from the firmware setting through the IMU message to the EKF.

1. **In the report:** the tool [`imu_noise_at_rest.py`](noise-at-rest.md) summarizes Remo's yaw-rate readings $\tilde\omega_{z,i}$ in [row `z` under `angular_velocity`](noise-at-rest.md#read-the-report). The figure shows three statistics from that row.
    - **The [sample mean](../../theory/preliminaries/noise-and-covariance.md#the-mean) $\overline{\tilde\omega}_z$:** the readings averaged +0.00005 rad/s while Remo stood still. Since the true yaw rate $\omega_z$ was 0 rad/s, the mean estimates the remaining bias, $\hat b = \overline{\tilde\omega}_z$.
    - **The [sample standard deviation](../../theory/preliminaries/noise-and-covariance.md#the-variance-and-the-standard-deviation) $s$:** the readings scattered around their mean with $s$ = 0.00073 rad/s. That spread is smaller than one [output step $\Delta$](#bias-and-noise-at-rest), even though each reading is a whole number of steps.
    - **The sample variance $s^2$:** the report gives $s^2$ = 5.317 · 10⁻⁷ (rad/s)². Squaring the printed $s$ gives a slightly larger value, 5.329 · 10⁻⁷ (rad/s)², because the report rounds $s$.
2. <a id="in-the-firmware"></a>**In the firmware:** the assumed standard deviation for one reading is $\sigma$ = 0.02 rad/s (about 1.1 °/s). An offset can remain after calibration. As the [firmware configuration comment]({{ imu_noise_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L55-L68) explains, the chosen variance gives the reading less weight than a variance based on noise alone would. Compare $\sigma$ with the typical offset and noise of the gyroscope operating on its own.
    - **The zero-rate offset:** the raw gyroscope's bias is its average reading at rest before correction. At 25 °C and the nominal supply voltage, [table 0-2 of the BNO055 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=15) gives a typical offset of ±1 °/s (about ±0.0175 rad/s) with offset correction off. The assumed $\sigma$ is slightly larger than the magnitude of this typical offset.

        In IMU mode, the BNO055 [estimates the offset in the background](#bias-and-noise-at-rest) and subtracts that estimate from the rate. [Keep the robot still for a few seconds after power-on](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=51) so the gyroscope can calibrate. The Teensy reads the corrected rate and the [calibration status]({{ imu_noise_src_url }}/diffbot_firmware/lib/imu/bno055.cpp#L277-L295). The firmware [can publish readings before calibration finishes]({{ imu_noise_src_url }}/diffbot_firmware/lib/imu/README.md#the-fusion-mode). The Teensy never reads, writes or subtracts the offset itself. The mean in step 1, +0.00005 rad/s, estimates the [yaw-rate bias left after correction](#results-on-remo).

    - **The output noise:** even at rest, the readings fluctuate. The gyroscope's filter smooths out rapid changes in yaw rate. A rate that rises and falls once per second varies at 1 Hz. The filter's **bandwidth** describes the range of frequencies that pass with little loss. A wider bandwidth lets faster changes through, along with more noise.

        For a bandwidth of 47 Hz, [table 0-2](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=15) lists a typical noise of 0.1 °/s (0.0017 rad/s). In Remo's IMU mode, the chip sets a narrower bandwidth of 32 Hz ([table 3-7](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=28)). The [50 Hz message rate](#what-the-firmware-publishes) tells you how often the Teensy sends a reading.

        At 32 Hz the estimated noise is about 0.08 °/s (0.0014 rad/s). [Remo's measured spread at rest](#results-on-remo), $s$ = 0.00073 rad/s (0.042 °/s), was about half that estimate. Both are far below $\sigma$ = 0.02 rad/s. The typical uncorrected offset is much closer to $\sigma$. That comparison explains why the firmware allows for bias.

        ??? example "How to estimate the noise at 32 Hz"
            The datasheet gives the noise as a root mean square. Square the noise values, average the squares and take the square root. For noise with mean zero, the result is the standard deviation.

            For a rough estimate, suppose each extra hertz adds the same amount of noise variance. The standard deviation then grows with the square root of the bandwidth. [Table 0-2](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=15) gives the factor 0.014 °/s per √Hz. Multiplying by the square root of the bandwidth cancels the √Hz in the denominator.

            At 47 Hz the estimate is (0.014 °/s per √Hz) × √(47 Hz) ≈ 0.096 °/s, close to the listed 0.1 °/s. At 32 Hz the same calculation gives about 0.079 °/s.

3. **In the message:** the firmware puts each yaw-rate reading $\tilde\omega_{z,i}$ in [`angular_velocity.z`]({{ imu_noise_src_url }}/diffbot_firmware/lib/imu/imu_publisher.h#L216) of a [`sensor_msgs/Imu`](../../theory/preliminaries/noise-and-covariance.md#the-imus-message) message. The field [`angular_velocity_covariance`]({{ imu_noise_src_url }}/diffbot_firmware/lib/imu/imu_publisher.h#L220-L224) holds a 3 × 3 matrix stored row by row. In every message, the firmware writes the fixed variance $\sigma^2$ = 4 · 10⁻⁴ (rad/s)² at indices 0, 4 and 8 for the x, y and z axes. The yaw-rate variance is the last of the nine numbers, at index 8. The [matrix on the Localization page](robot_localization.md#the-variances) shows all nine positions.

4. **In the EKF:** the [IMU sample validator](robot_localization.md#the-imu-sample-validator) checks each sample's format and timing. Samples that pass reach the EKF with their values and time stamps unchanged. The [EKF uses only the IMU's yaw rate](robot_localization.md#what-the-filter-fuses) and reads its variance from index 8 of `angular_velocity_covariance`. [Test: The EKF on a Stepped Clock](robot_localization/tests/stepped-clock.md) runs the validator and the EKF together with wheel and IMU inputs computed by the test.

The figure's interval for $\sigma$ is about 27 times as wide as the interval for $s$ ($\sigma/s \approx 27.4$). Squaring the ratio gives $\sigma^2/s^2 \approx 750$. The IMU message carries $\sigma^2$ for the yaw rate. The measured $s^2$ stays in the report. To see what changing the setting would do, follow one reading through the filter.

- **How the EKF weighs a reading:** suppose the running EKF fuses an IMU reading at filter step $k$. The reading's time stamp is later than the time of the last correction. The EKF carries the last corrected yaw rate forward to the reading's time. The robot may have started or stopped turning. To allow for that uncertainty, the filter adds variance for the time that passed. The amount added per second is the process noise $q$. The EKF weighs the measurement variance $R_k = \sigma^2$ against the resulting prediction variance $P_k^-$. The correction reduces the variance to $P_k$, the starting variance for the next prediction.
- **How far the estimate moves:** the Kalman gain $K_k$ tells you how far the estimate moves from the prediction toward the reading. In the [worked example on the Noise and Covariance page](../../theory/preliminaries/noise-and-covariance.md#what-the-ekf-does-with-a-variance), suppose the very next filter input is an IMU reading 20 ms after the first correction. With the firmware setting, $K_k \approx 0.67$. The estimate moves about two thirds of the way. For the same prediction and reading, using Remo's $s^2$ as $R_k$ would give a gain of about 0.999. The estimate would move almost all the way and the filter would report much less uncertainty.
- <a id="why-bias-still-matters"></a>**Why bias still matters:** the EKF assumes that random noise averages out. A constant bias $b$ shifts the mean without changing the variance, so the bias estimate $\hat b$ doesn't belong in `angular_velocity_variance`. For the same prediction, increasing the measurement variance $R_k$ reduces the weight of the IMU reading whether or not the reading has a bias. Changing $R_k$ leaves the offset in the reading. A persistent offset can still make the [heading drift](noise-at-rest.md#how-bias-and-noise-affect-the-heading-estimate) as the EKF adds up the turns.
- <a id="before-changing-the-setting"></a>**Before changing the setting:** a recording at rest can't tell you how much vibration adds to the spread while driving. The [firmware configuration comment]({{ imu_noise_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L67-L68) calls for a comparison with a recording made while driving. For example, compare the readings with an independent yaw-rate reference at the same times. A real turn appears in both sets of readings. Look at the spread of the differences and consider the reference measurement's own uncertainty. The tool `imu_noise_at_rest.py` only prints a report. To change the setting, edit [`diffbot_base_config.h`]({{ imu_noise_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h), rebuild the firmware and upload the new version to the Teensy.

## Trying the breakout on its own

To try the breakout separately with an Arduino, see [Adafruit's Arduino guide](https://learn.adafruit.com/adafruit-bno055-absolute-orientation-sensor/arduino-code) for wiring, library installation and example programs.

??? info "Trying the breakout on the Raspberry Pi"
    To check a breakout on its own, it can also be connected to the Raspberry Pi's I2C pins ([pinout](https://pinout.xyz/pinout/i2c)): VIN to 3.3 V, GND to GND, SDA to SDA, SCL to SCL. Adafruit's guide reads it with Python and its CircuitPython library: first [prepare the Pi for it](https://learn.adafruit.com/circuitpython-on-raspberrypi-linux/installing-circuitpython-on-raspberry-pi) (I2C on, the [Blinka](https://learn.adafruit.com/circuitpython-on-raspberrypi-linux/installing-circuitpython-on-raspberry-pi) library), then [slow down the Pi's I2C clock](https://learn.adafruit.com/circuitpython-on-raspberrypi-linux/i2c-clock-stretching), which the BNO055 needs because it stretches the clock, and then run the [BNO055 example](https://learn.adafruit.com/adafruit-bno055-absolute-orientation-sensor/python-circuitpython).

    [ros-imu-bno055](https://github.com/dheera/ros-imu-bno055) is a C++ driver for ROS 1 and ROS 2 that reads the BNO055 over I2C. The project's README says the driver should work on a Raspberry Pi 5, or on an older Pi using software I2C. The author has not tested the slower-clock workaround with this driver. DiffBot and Remo read the IMU on the Teensy. ros-imu-bno055 has not been tested with either robot.
