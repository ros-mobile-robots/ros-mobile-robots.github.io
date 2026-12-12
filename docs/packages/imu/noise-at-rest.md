# Measure IMU Bias and Noise at Rest

The tool [`imu_noise_at_rest.py`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py) reads a recording of an inertial measurement unit (IMU), made while the robot stood still. An IMU's gyroscope reads the angular velocity, and its accelerometer the specific force, the acceleration minus gravity, which the box at the top of [IMU: Bosch BNO055](driver-bno055.md) explains. For each axis of both, the tool prints the mean of the readings, their sample standard deviation $s$ and their sample variance $s^2$. The gyroscope should read zero at rest, so its mean estimates its **bias** $b$, and $s$ describes its **noise**. [The noise of one value](../../theory/preliminaries/noise-and-covariance.md#the-noise-of-one-value) on the Noise and Covariance page defines both.

For example, 180 s of the robot Remo at rest, recorded on 2026-11-03, hold 8,990 readings of the yaw rate $\omega_z$, the angular velocity about the upward axis. Their mean is +0.00005 rad/s, and their sample standard deviation is 0.00073 rad/s. The tool's first version printed these measured values, and [Results on Remo](driver-bno055.md#results-on-remo) on the BNO055 page lists them for all axes. If you already have a recording, go to [Run the tool](#run-the-tool).

Remo's mean is far below its sensor's output step, 1/900 rad/s, which [Bias and noise at rest](driver-bno055.md#bias-and-noise-at-rest) on the BNO055 page gives. Each reading lies on an output level, but a mean can lie between two levels: nine readings of 0 rad/s and one of one step have a mean of a tenth of a step and a sample standard deviation of about 0.32 steps.

## How bias and noise affect the heading estimate

The heading is the direction the robot faces. The [extended Kalman filter (EKF)](robot_localization.md) is the program that combines gyroscope and wheel readings to estimate the yaw rate. The filter multiplies the estimated yaw rate by the elapsed time and adds that angle to the previous heading. Noise can push one gyroscope yaw-rate reading up and a later one down. The extra angle from one reading can partly cancel the missing angle from the other. A steady bias can make the filter count a small turn in the same direction each second, even while the robot stands still.

The BNO055 estimates the gyroscope's bias and subtracts that estimate from its readings. The tool uses the mean at rest to estimate the bias left in those readings. At Remo's mean of +0.00005 rad/s, the gyroscope alone would indicate a turn of about half a degree in 180 s. If that bias stayed the same for an hour, the apparent turn from the gyroscope alone would reach about 10°. This EKF [has no estimate of its own for gyroscope bias](robot_localization.md#the-filters-state). Neither input measures the heading directly, so an error can persist in the EKF's local heading estimate. During map navigation, [amcl](../../diffbot_navigation.md#parameter-configuration) estimates where the robot is and which way it faces on a known map. That program can [adjust how the EKF's local estimate lines up with the map](robot_localization.md#limits).

The robot's firmware, the program on its microcontroller, sends each IMU reading in a message. The message includes a fixed yaw-rate variance that tells the filter how much noise to expect. The gyroscope measures the yaw rate directly. The rate calculated from wheel motion can be too high or too low if a wheel slips or the configured distance between the wheels is wrong. The robots use a [smaller starting variance for the gyroscope](robot_localization.md#the-variances) than for the wheels. With those settings, the filter [generally gives the gyroscope more weight](robot_localization.md#why-these-values-and-no-others). A setting below the sample variance $s^2$ would give the gyroscope more weight than Remo's recording at rest supports. [From the report to the EKF](driver-bno055.md#from-the-report-to-the-ekf) shows how far Remo's setting lies above the measured variance.

## Record the IMU at rest

The recording is a [rosbag](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosbag) file, a bag for short: ROS's recorder writes into it the messages that it receives on a topic, a named channel for messages. The robots publish the IMU's readings on the topic [`/diffbot/imu/data_raw`](driver-bno055.md#what-the-firmware-publishes).

Put the robot on a firm surface, and don't touch the robot or its table during the recording. The command runs in a terminal on the robot's computer, which `ssh` opens, as [Set Up the Raspberry Pi](../../processing_units/robot-container/setup.md#2-first-login-and-updates) shows. It records the topic for 180 s and then stops by itself. For an IMU on another topic, put that topic's name into the command. The tabs are for the [robot container](../../processing_units/robot-container/index.md) and for a native ROS installation:

=== "Robot container"

    On the Raspberry Pi, with the [bringup running](../../processing_units/robot-container/usage.md#start), in `~/diffbot/.docker/robot`:

    ```console
    docker compose exec \
      -w /home/ros/.ros bringup \
      /entrypoint.sh rosbag record \
      -o imu_still --duration=180 \
      /diffbot/imu/data_raw
    ```

    `-w /home/ros/.ros` runs the command in this folder of the container, so the recording ends up in `~/robot-data` on the Raspberry Pi, or in the folder that the variable [`ROBOT_DATA`](../../processing_units/robot-container/setup.md#all-settings) names if you set it. Docker Compose, the program that starts the robot's containers, mounts that folder there: both names lead to the same files. Without `-w`, the file would be saved inside the container and be gone after `docker compose down`. [Start, Check and Stop → On the robot alone](../../processing_units/robot-container/usage.md#on-the-robot-alone) explains `docker compose exec` and `/entrypoint.sh`.

=== "Native ROS"

    On a robot with a native ROS installation ([ROS Setup](../../processing_units/ros-setup.md)), with the bringup running, as [Overview of ROS nodes and topics for the Remo robot](../../processing_units/index.md#overview-of-ros-nodes-and-topics-for-the-remo-robot) starts it, in the folder where the recording should be saved:

    ```console
    rosbag record \
      -o imu_still --duration=180 \
      /diffbot/imu/data_raw
    ```

??? info "The `\` at the end of a line"
    A `\` at the end of a line continues the command on the next line, here and in the other commands of this page.

The recorder prints the name of the file that it writes, in the line with "Recording to":

```
Recording to 'imu_still_2026-11-18-13-18-16.bag'.
```

The two options of [`rosbag record`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosbag/src/rosbag/rosbag_main.py#L91-L96) do this:

- **`-o imu_still`:** `imu_still` is the prefix of the file name. Lowercase `-o` adds the date and the time to the prefix, so recordings that start in different seconds of the clock get different names.
- **`--duration=180`:** the recorder stops after 180 s.

!!! warning "Not the capital `-O`"
    [`-O imu_still.bag`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosbag/src/rosbag/rosbag_main.py#L92) gives the file exactly this name, without the date and the time. The recorder opens `imu_still.bag.active` when it starts and renames that file to `imu_still.bag` when it stops, which replaces a file of this name without asking. So a second run destroys the first recording, even a run that records no message. rosbag's [`startWriting()`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosbag/src/recorder.cpp#L441-L447) and [`stopWriting()`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosbag/src/recorder.cpp#L476-L480) are the two steps.

**What was checked:** Remo's two recordings come from bench checks with the wheels off the ground: on 2026-10-31 in the robot container on Remo's Raspberry Pi ([the bench checks' results in diffbot#160](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204)), and on 2026-11-03 with Remo's own Teensy 4.0 ([the Teensy 4.0 results in diffbot#169](https://github.com/ros-mobile-robots/diffbot/issues/169#issuecomment-6600460527)). The records don't give either exact recording command, so the commands of both tabs haven't been checked as written. On a PC, `rosbag record -o imu_still --duration=3` ran twice against a publisher of 50 Hz ([diffbot#178](https://github.com/ros-mobile-robots/diffbot/pull/178), the tool's pull request).

## Copy the recording to the PC, if needed

The tool can run on the robot, in the robot container or with native ROS, where the recording already is. Or it runs on your PC, in the [dev container](../../development/dev-container.md), where the tool was checked.

Skip this section whenever the shell that runs the tool can read the recording. Of the Raspberry Pi's folders, the robot container sees only the one that it mounts as `/home/ros/.ros`: `~/robot-data`, or the folder that [`ROBOT_DATA`](../../processing_units/robot-container/setup.md#all-settings) names. A recording made elsewhere on the Raspberry Pi has to be moved into that folder. The dev container mounts your clone of the diffbot repository at `/home/ros/catkin_ws/src/diffbot`. So fetch the recording into the clone, in a terminal on the PC, in the clone's folder:

```console
BAG=imu_still_2026-11-18-13-18-16.bag
FROM='robot@remo.local:robot-data'
sftp "$FROM/$BAG"
```

The first two lines store two values in the variables `BAG` and `FROM`, and the third line uses them as `$BAG` and `$FROM`. Replace both values with yours:

- **`BAG`:** the name of your recording, as the recorder printed it on the robot.
- **`FROM`:** the user and the name or address of the Raspberry Pi, as you use them for `ssh`, then a colon and the recording's folder there. `robot@remo.local` is the example of [Set Up the Raspberry Pi](../../processing_units/robot-container/setup.md#2-first-login-and-updates). `robot-data` is `~/robot-data`, the folder of the tab "Robot container" in [Record the IMU at rest](#record-the-imu-at-rest): a folder without a `/` at its start lies in the user's home folder. If you set `ROBOT_DATA` or recorded with a native ROS installation, write the folder that holds the recording.
- **The quotes** keep a folder's name with a space in it in one piece.
- **[`sftp`](https://manpages.ubuntu.com/manpages/jammy/man1/sftp.1.html)** is SSH's file transfer. Given the path of a file, it fetches that file. The file is saved in the current folder of your PC.

Git lists the copy as an untracked file of your clone. Delete the copy after the check, or leave it out of your commits.

**What was checked:** `sftp` fetched a recording from an SSH server on a PC, also from a folder with a space in its name, but not yet from a Raspberry Pi.

## Run the tool

Open a terminal with the diffbot workspace built and loaded, then change to the directory containing the bag. Choose the tab for the machine where you want to analyze the recording.

=== "Robot container"

    On the Raspberry Pi, in `~/diffbot/.docker/robot`, open a shell in the running bringup container. This command loads ROS and the workspace and opens `/home/ros/.ros`, where the [robot container recording step](#record-the-imu-at-rest) saved the bag by default. If you saved the recording in a subdirectory, change to that directory.

    ```console
    docker compose exec \
      -w /home/ros/.ros bringup \
      /entrypoint.sh bash
    ```

    ??? help "If the command below cannot find the tool"
        1. Type `exit` to return to the Raspberry Pi's host shell in `~/diffbot/.docker/robot`. To keep the robot running its current image, [copy the recording to your PC](#copy-the-recording-to-the-pc-if-needed) and use the *Dev container on the PC* tab. Skip the remaining steps.

        2. To run the tool on the Raspberry Pi, update the clone with `git pull`. After the update succeeds, [check both Compose files](../../processing_units/robot-container/versions.md#before-you-choose-an-image). Check that your clone contains [`imu_noise_at_rest.py`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py) and its [installation rule]({{ imu_noise_src_url }}/diffbot_bringup/CMakeLists.txt#L170-L174). If either is missing, skip steps 3 and 4. Copy the recording to the PC and use the *Dev container on the PC* tab.

        3. If both are present, [rebuild on the Raspberry Pi](../../processing_units/robot-container/versions.md#on-the-raspberry-pi) and [switch to the local image](../../processing_units/robot-container/versions.md#start-your-own-build). The tool's presence in a published image hasn't been verified.

        4. Wait for the bringup to run again. Repeat the `docker compose exec` command above, return to the bag's directory and retry the tool.

=== "Native ROS"

    On the robot, open a terminal in the folder in which you ran [`rosbag record`](#record-the-imu-at-rest). On the ROS Setup page, [Command Overview of `catkin_tools`](../../processing_units/ros-setup.md#command-overview-of-catkin_tools) shows how to build the workspace, and [Environment Setup](../../processing_units/ros-setup.md#environment-setup) how to source it.

=== "Dev container on the PC"

    In the dev container, change to the directory where you copied the recording. If you copied the bag to the root of your diffbot clone, use this command.

    ```console
    cd /home/ros/catkin_ws/src/diffbot
    ```

Run the tool in the bag's directory. Replace the example filename with yours.

```console
rosrun diffbot_bringup \
  imu_noise_at_rest.py \
  imu_still_2026-11-18-13-18-16.bag
```

[Read the report](#read-the-report) explains every line that the tool prints. The full report has four lines on the messages and their time stamps, a table for the angular velocity, a table for the acceleration and a line that estimates gravity. The yaw rate is the row `z` of the first table. The tool only reads the file: it needs no robot and no [ROS master](../../processing_units/ros-network-setup.md).

For an IMU on another topic, add [`--topic`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L770-L771) and the topic's name to the end of the command, for example `--topic /imu/data_raw`. Without the option, the tool reads [`/diffbot/imu/data_raw`](driver-bno055.md#what-the-firmware-publishes). The topic's messages have to be `sensor_msgs/Imu` messages of ROS 1.

**What was checked:** the tool ran on recordings on a PC. The records don't show a run of the tool on a Raspberry Pi, in the robot container or with native ROS. The shell command of the tab "Robot container" hasn't run yet.

## Read the report

The tool first checks its input, the bag file and the topic. When a check fails, the tool prints one line with the file and the reason instead of a report and ends with the exit status 1. The shell gets this number from a program, and 0 means success. The tool refuses:

- **The file:** it isn't a readable [rosbag](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosbag). If only its index is missing, as after a recording that was cut off, the line names `rosbag reindex` as the repair.
- **The topic's messages:** before the tool decodes a message, it checks the type's name, the stored checksum against the stored definition, and the fields against ROS's `sensor_msgs/Imu`.
- **Too few messages:** the topic has fewer than two.
- **The frame:** a message has no `frame_id`, the name of the coordinate frame that gives the readings their axes x, y and z, or the messages have different ones.
- **A reading's value:** it is NaN ("not a number"), infinite or beyond 1,000,000 rad/s or m/s².
- **Too few readings:** neither `angular_velocity` nor `linear_acceleration` has at least two readings. A message marks a field that it didn't measure with −1 as the first element of the field's covariance ([`Imu.msg`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/sensor_msgs/msg/Imu.msg#L5-L13)), a matrix of 3 × 3 numbers that [The IMU's message](../../theory/preliminaries/noise-and-covariance.md#the-imus-message) on the Noise and Covariance page shows. The tool doesn't count such a message for that field.

The tool reads these two fields, and `linear_acceleration` holds the specific force. A recording from the robots' firmware that passes the checks gives the full report of 18 lines, blank lines included, because the firmware, the microcontroller's program, fills both fields. If only one field has at least two readings, as for an IMU that leaves a field out, the tool prints a shorter report and ends with status 0: the other field gets two lines with the reason instead of its table, and without the acceleration's table the gravity line is missing.

The example is the whole report for a small bag: three messages 20 ms apart, with the yaw rates $\tilde\omega_z$ = 0, 1/900 and 2/900 rad/s and the same specific force, 9.81 m/s² on z. The tilde marks a reading, as [The noise of one value](../../theory/preliminaries/noise-and-covariance.md#the-noise-of-one-value) on the Noise and Covariance page defines it. On that page, the section [The mean](../../theory/preliminaries/noise-and-covariance.md#the-mean) calculates the mean of row `z`. The section [The variance and the standard deviation](../../theory/preliminaries/noise-and-covariance.md#the-variance-and-the-standard-deviation) calculates its sample variance $s^2$, printed as `1.235e-06` for 1.235 · 10⁻⁶.

!!! example "The whole report for three messages"
    The tool's test [`test_tool_prints_the_report_of_three_readings_one_output_step_apart`](noise-at-rest-tests.md#the-whole-report-for-three-messages) writes this bag and compares every line of the report:

    ```
    /diffbot/imu/data_raw: 3 messages, frame_id "imu_link"
    Header stamps: 40.0 ms from the first to the last, 50.00 Hz
    Header intervals: shortest 20.0 ms, longest 20.0 ms, 0 longer than 30 ms
    Stamps that don't advance: 0 repeated, 0 earlier than the one before

    angular_velocity  mean (bias)     variance  std dev  distinct
    3 readings            [rad/s]  [(rad/s)^2]  [rad/s]    values
    x                    +0.00000    0.000e+00  0.00000         1
    y                    +0.00000    0.000e+00  0.00000         1
    z                    +0.00111    1.235e-06  0.00111         3

    linear_acceleration  mean (gravity + bias)     variance  std dev  distinct
    3 readings                         [m/s^2]  [(m/s^2)^2]  [m/s^2]    values
    x                                 +0.00000    0.000e+00  0.00000         1
    y                                 +0.00000    0.000e+00  0.00000         1
    z                                 +9.81000    0.000e+00  0.00000         1

    Gravity, the length of the mean acceleration: 9.810 m/s^2
    ```

The first four lines are about the messages and their header stamps. A message's header holds its time stamp and its `frame_id`. On the robots, the microcontroller's own clock schedules a read of the sensor every 20 ms, as [How the firmware reads it](driver-bno055.md#how-the-firmware-reads-it) on the BNO055 page describes. The firmware's [`readAndPublishSample()`]({{ imu_noise_src_url }}/diffbot_firmware/lib/imu/imu_publisher.h#L173-L181) stamps each read at its start with the ROS time, the time of the robot's computer. The read returns the BNO055's latest values, whose time of measurement isn't known. The bag stores the messages as they arrive at the robot's computer, and the tool reads the stamps in that order. In the figure, trace each of the five stamps from its sample down to the bag, then compare the intervals between the stamps with the arrivals: the late sample makes a long interval, the late arrival doesn't.

--8<-- "includes/imu-noise-stamps.html"

| Line | What it means |
|:--|:--|
| `3 messages, frame_id "imu_link"` | The number of messages $N_\text{msg}$ on the topic, and the frame whose axes x, y and z the readings have. |
| `Header stamps` | The time from the first header stamp $t_1$ to the last $t_{N_\text{msg}}$, and the rate: the number of intervals in that time, $(N_\text{msg} - 1) / (t_{N_\text{msg}} - t_1)$. Three messages have two intervals, so 2 / 0.040 s gives 50 Hz. |
| `Header intervals` | The shortest and the longest time between two consecutive header stamps, and how many are longer than 30 ms, one and a half of the firmware's 20 ms. A longer interval is worth a look: it can mean a late read or a missing sample, and a jump forward of the ROS time lengthens an interval too. |
| `Stamps that don't advance` | How many stamps equal the stamp before, and how many are earlier than it. The stamps 0, 20, 20 and 60 ms have one repeated stamp, and 0, 20 and 10 ms have one earlier stamp. If the bag stores stamp 40 ms immediately before stamp 20 ms, the tool counts one earlier stamp too. A rate needs stamps that go forward: if a count isn't 0, the line `Header stamps` reads `no rate (some stamps don't advance)`. |

[`--topic`](#run-the-tool) selects the topic, whatever its rate, but no option changes the 30 ms, the tool's constant [`LONG_INTERVAL`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L78-L82). For a regular topic of 10 Hz, with intervals of 100 ms, the report counts every interval as long. The tool's help, which `--help` prints, says what to do then: compare the shortest and the longest interval with that rate's period.

The two tables, `angular_velocity` and `linear_acceleration`, have one row for each axis and these columns:

| Column | What it means |
|:--|:--|
| `3 readings` | Below the field's name: the number $N$ of the field's readings, without the messages that mark the field as not measured. |
| `mean (bias)` | In `angular_velocity`: the mean of an axis, such as $\overline{\tilde\omega}_z$, estimates the gyroscope's **bias** $b$ on that axis, the offset of its readings while the robot doesn't turn. A sensor that subtracts its own estimate of the offset reports corrected readings, and $\hat b = \overline{\tilde\omega}_z$ then estimates the bias that remains. The robots' BNO055 is such a sensor, as [Bias and noise at rest](driver-bno055.md#bias-and-noise-at-rest) on the BNO055 page describes. |
| `mean (gravity + bias)` | In `linear_acceleration`: at rest, the specific force points straight up, opposite to gravity. The mean of an axis is the part of that force that the axis reads, the title's "gravity", plus the accelerometer's remaining error, its "bias". One recording can't separate the two. [Level and tilted](#level-and-tilted) shows with numbers how these parts change when the robot stands tilted. |
| `variance` | The **noise**'s spread as the sample variance $s^2$: how far the readings scatter around their mean, as a squared distance in (rad/s)² or (m/s²)². The variances in the message's covariances have the same unit. |
| `std dev` | The sample standard deviation $s$, the square root of the sample variance, in the readings' own unit. Like the mean, it can be smaller than one output step, as [the opening's example](#measure-imu-bias-and-noise-at-rest) shows. |
| `distinct values` | How many different values the axis read. A sensor reports in steps, and when its noise is about one step, the readings take few values: each gyroscope axis of Remo's BNO055, with steps of $\Delta$ = 1/900 rad/s, took 7 to 11 ([Results on Remo](driver-bno055.md#results-on-remo)). The count isn't the size of a step. The example's three acceleration readings are identical: 1 distinct value and a variance of 0. |

The last line estimates gravity's magnitude $g$ as the length $\lVert\overline{\tilde{\mathbf f}}\rVert$ of the mean specific force, from the means $\overline{\tilde f}_x$, $\overline{\tilde f}_y$ and $\overline{\tilde f}_z$ of the three axes:

$$
\lVert\overline{\tilde{\mathbf f}}\rVert = \sqrt{\overline{\tilde f}_x^2 + \overline{\tilde f}_y^2 + \overline{\tilde f}_z^2}
$$

The example's means of 0, 0 and 9.81 m/s² give 9.810 m/s². Measured on Remo, the two recordings gave 9.742 and 9.792 m/s², 0.07 and 0.02 m/s² below $g$ ≈ 9.81 m/s², as [Results on Remo](driver-bno055.md#results-on-remo) lists with the three means. The tool sets no threshold for this difference.

### Level and tilted

At rest, the floor supports the robot against gravity, so the specific force points up. [IMU: Bosch BNO055](driver-bno055.md) explains why. A level sensor without bias reads 9.81 m/s² along z. Tilt it 5° about x and y tips upward while x still reads zero. The force arrow is the long side of a right triangle. The z side lies next to the 5° angle at the sensor. Its fraction of the full length is the cosine, giving $9.81 \cos 5^\circ$ ≈ 9.773 m/s². The y side lies opposite. Its fraction is the sine, giving $9.81 \sin 5^\circ$ ≈ 0.855 m/s². Together the parts still give a length of 9.810 m/s².

Follow the upward arrow in both views. On the tilted sensor, trace z, then y, to the arrow's tip.

--8<-- "includes/imu-noise-tilt.html"

In the [second Remo recording](driver-bno055.md#results-on-remo), x averaged −0.232 m/s². Tilt alone would put positive x about 1.4° below horizontal. With x level, a bias of −0.232 m/s² would give the same mean. This recording can't separate tilt and bias.

## How the tool calculates

The row `z` of the example report comes from three readings of the yaw rate, 0, $\Delta$ and $2\Delta$. The example takes the output step of the robots' BNO055 as its $\Delta$, 1/900 rad/s. The readings' mean $\overline{\tilde\omega}_z$ is $\Delta$, their sample variance $s^2$ is $\Delta^2$, and their standard deviation $s$ is $\Delta$. These are the first three numbers of the row `z`: `+0.00111`, `1.235e-06` and `0.00111`. [The variance and the standard deviation](../../theory/preliminaries/noise-and-covariance.md#the-variance-and-the-standard-deviation) on the Noise and Covariance page works the three numbers out by hand and says why the sample variance divides by $N - 1$.

For each axis, the tool's [`axis_statistics()`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L592-L596) gets the readings as [`values`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L592), for the row `z` the $N$ yaw rates $\tilde\omega_{z,1}$ to $\tilde\omega_{z,N}$. The tool calculates the report's numbers in this order:

1. **The mean, line 594:** Python's [`statistics.mean()`](#pythons-code-for-the-mean-and-the-variance) adds the readings and divides the sum by their number:

    $$
    \overline{\tilde\omega}_z = \frac{1}{N}\sum_{i=1}^{N} \tilde\omega_{z,i}
    $$

2. **The sample variance, line 589:** [`sample_variance()`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L577-L589) passes the readings as fractions, which hold them exactly, to Python's `statistics.variance()`. That function adds the squared deviations from the mean and divides the sum by $N - 1$:

    $$
    s^2 = \frac{1}{N-1}\sum_{i=1}^{N} \left(\tilde\omega_{z,i} - \overline{\tilde\omega}_z\right)^2
    $$

3. **Gravity, line 645:** [`mean_vector_length()`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L643-L645) passes the acceleration's three means to Python's [`math.hypot()`](https://docs.python.org/3.8/library/math.html#math.hypot), which returns their vector's length $\lVert\overline{\tilde{\mathbf f}}\rVert$, the gravity formula in [Read the report](#read-the-report).

4. **The standard deviation, line 140:** when the tool prints a row, the property [`standard_deviation`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L137-L140) takes the square root with [`math.sqrt()`](https://docs.python.org/3.8/library/math.html#math.sqrt): $s = \sqrt{s^2}$.

The excerpt shows steps 1 and 2, [lines 577–596 of `imu_noise_at_rest.py`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L577-L596):

```python title="imu_noise_at_rest.py: the sample variance and the statistics of one axis" linenums="577"
--8<-- "{{ imu_noise_src_raw }}/diffbot_bringup/scripts/imu_noise_at_rest.py:577:596"
```

The docstring's "true mean" is the expected reading $\mu$, which [The mean](../../theory/preliminaries/noise-and-covariance.md#the-mean) on the Noise and Covariance page tells apart from the sample mean.

<a id="pythons-code-for-the-mean-and-the-variance"></a>

??? example "Python's code for the mean and the variance"
    The excerpts come from [`Lib/statistics.py` of CPython 3.8.10](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py). In the image of the [dev container](../../development/dev-container.md), the tool runs with Python 3.8.10, and the image's copy of the file is identical. ROS Noetic targets [Python 3.8](https://www.ros.org/reps/rep-0003.html#noetic-ninjemys-may-2020-may-2025). The copies of `statistics.py` in the robot container and the native installation weren't compared. Each excerpt starts after its function's docstring. The [documentation of the `statistics` module](https://docs.python.org/3.8/library/statistics.html) says what the functions return.

    **The mean:** [`mean()`](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py#L295-L318) gets the tool's `values` as `data`. In [lines 311–318](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py#L311-L318), `n` is the number $N$ of readings, `total` is their sum, and `total/n` is the mean $\overline{\tilde\omega}_z$:

    ```python title="statistics.py: mean()" linenums="311"
    --8<-- "https://raw.githubusercontent.com/python/cpython/v3.8.10/Lib/statistics.py:311:318"
    ```

    [`_sum()`](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py#L123-L178) adds the readings without rounding. A float stores a number with limited precision. Each finite float is exactly an integer divided by a power of two: 0.5 is 1/2, and the float nearest to 1/900 is 5124095576030431/2⁶². [`_exact_ratio()`](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py#L219-L248) returns each reading as such a pair, the numerator `n` and the denominator `d`. In [lines 159–178](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py#L159-L178), `start` is the value that the sum begins with, 0 unless the caller passes another, so `partials` begins with the sum 0. The loop then collects in `partials` the sum of the numerators for each denominator, as whole numbers. Line 177 adds these sums as fractions. In `_sum()`, `n` is a numerator, not the number of readings:

    ```python title="statistics.py: _sum()" linenums="159"
    --8<-- "https://raw.githubusercontent.com/python/cpython/v3.8.10/Lib/statistics.py:159:178"
    ```

    Back in `mean()`, `total` is the exact sum, and `total/n` is the exact mean. In line 318, [`_convert()`](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py#L251-L266) turns that fraction into the readings' type `T`, a float. The mean is rounded only there. For the example's readings 0, $\Delta$ and $2\Delta$, `mean()` returns 0.0011111111111111111 rad/s, the float nearest to 1/900.

    **The sample variance:** [`variance()`](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py#L699-L743) gets the readings as fractions from the tool's `sample_variance()`. In [lines 737–743](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py#L737-L743), `ss` is the sum of the squared deviations, and `ss/(n-1)` divides that sum by $N - 1$:

    ```python title="statistics.py: variance()" linenums="737"
    --8<-- "https://raw.githubusercontent.com/python/cpython/v3.8.10/Lib/statistics.py:737:743"
    ```

    [`_ss()`](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py#L677-L696) calculates `ss`. Line 742 passes the `xbar` of `variance()`, which the tool leaves at `None`, to `_ss()` as `c`. So [lines 685–696](https://github.com/python/cpython/blob/v3.8.10/Lib/statistics.py#L685-L696) continue at line 688, which takes the mean $\overline{\tilde\omega}_z$ as `c`. Line 689 adds the squared deviations `(x-c)**2` of all readings `x` to `total`:

    ```python title="statistics.py: _ss()" linenums="685"
    --8<-- "https://raw.githubusercontent.com/python/cpython/v3.8.10/Lib/statistics.py:685:696"
    ```

    Lines 692–694 correct for a rounded mean. `total2` is the sum of the deviations, which is 0 when nothing is rounded, and line 694 subtracts its square, divided by $N$. With the tool's fractions, `mean()` returns the exact mean as a fraction, `total2` is exactly 0, and `total` is the exact sum of the squares. The tool's `float()` in line 589 rounds the variance once, at the end. For the example, the result is 1.234567901234568e-06 (rad/s)², and its square root in step 4 is 0.0011111111111111111 rad/s.

    With floats instead of fractions, line 688 gets a rounded mean, and `x-c` and `(x-c)**2` are rounded again. For the readings 0, 0 and 7e-304 rad/s, each square is too small for a float and becomes 0, while `total2` isn't 0. Line 694 then makes `total` negative, and line 695 stops with `AssertionError: negative sum of square deviations: -0.000000`. With fractions, `variance()` returns the exact variance, which `float()` rounds to 0.0. The docstring of `sample_variance()` names this case.

??? example "The tool's lines for gravity and for the standard deviation"
    [Lines 643–652 of `imu_noise_at_rest.py`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L643-L652) show step 3. [`gravity()`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L648-L652) returns `None` when the acceleration has no statistics, and otherwise the result of `mean_vector_length()`:

    ```python title="imu_noise_at_rest.py: the length of the mean acceleration" linenums="643"
    --8<-- "{{ imu_noise_src_raw }}/diffbot_bringup/scripts/imu_noise_at_rest.py:643:652"
    ```

    [Lines 137–140]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L137-L140) show step 4, a property of the statistics of one axis:

    ```python title="imu_noise_at_rest.py: the standard deviation" linenums="137"
    --8<-- "{{ imu_noise_src_raw }}/diffbot_bringup/scripts/imu_noise_at_rest.py:137:140"
    ```

    [`format_axis_row()`]({{ imu_noise_src_url }}/diffbot_bringup/scripts/imu_noise_at_rest.py#L725-L728) reads the property in line 728, when the tool prints the axis's row:

    ```python title="imu_noise_at_rest.py: the cells of one row" linenums="725"
    --8<-- "{{ imu_noise_src_raw }}/diffbot_bringup/scripts/imu_noise_at_rest.py:725:728"
    ```

## What one recording can tell you

A recording of 180 s at 50 Hz has about 9,000 readings. If the bias stays steady and each reading's noise has the same variance and says nothing about another's, the standard deviation of their mean is about 1/95 of one reading's, $1/\sqrt{9000}$, as [How much the sample mean varies](../../theory/preliminaries/noise-and-covariance.md#how-much-the-sample-mean-varies) on the Noise and Covariance page shows. Even a long recording has four limits:

- **Tilting changes the acceleration's means:** a steady tilt shifts every reading of an axis by the same amount. The mean shifts along, and each reading keeps its distance from the mean, so the variance stays unchanged if the noise stays the same. As an example, the tilt of 5° in [Level and tilted](#level-and-tilted) lowers z by about 0.04 m/s²: the readings 9.80, 9.81 and 9.82 m/s² become 9.76, 9.77 and 9.78 m/s². The differences from each mean are −0.01, 0 and +0.01 m/s². Both triples have the sample variance 0.0001 (m/s²)².
- **Movement during the recording counts as noise:** a tilt that changes, a table that shakes or a wheel that still turns adds to the variances like the sensor's own noise.
- **A slow drift makes the mean less certain:** a bias that drifts slowly, for example with the temperature, moves many readings in a row the same way. Neighboring errors then tend to average out less.
- **Driving isn't measured:** driving adds vibration from the motors and the floor, which a recording at rest doesn't contain.

## How the tool is tested

The [tests of the noise tool](noise-at-rest-tests.md) show how to run all 82 tests. They check statistics against known results and run the command on prepared inputs. No test needs a robot or a ROS master.
