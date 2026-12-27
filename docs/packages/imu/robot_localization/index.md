---
title: "Localization: Wheel Odometry and IMU (EKF)"
description: "How to start the optional robot_localization EKF of DiffBot and Remo, what it changes, and what to check when the estimated pose looks wrong."
---

# Localization: Wheel Odometry and IMU (EKF)

A robot's position on the floor and its heading, the direction that it faces, together are its **pose**. DiffBot and Remo estimate their pose from how far their wheels turn. One wrong turn in this estimate is enough to send the next straight stretch of the estimated path in the wrong direction. An **extended Kalman filter (EKF)** can improve the estimate with the gyroscope in the robot's **inertial measurement unit (IMU)**, which measures how fast the robot turns.

This page explains [the pose](#the-robots-pose) and [the wheel odometry](#the-wheel-odometry-and-the-gyroscope). It then shows [the estimated path with and without the EKF](#the-estimated-path-with-and-without-the-ekf), [how to start the EKF](#running-it) and [what to check when the pose looks wrong](#when-the-pose-looks-wrong). Four other pages explain the details:

- **[How the Robot Estimates Its Pose](pose-estimation.md):** how the filter estimates the pose from the wheels and the gyroscope, how sure it is of the estimate, and why the error can grow.
- <a id="which-launch-file-starts-what"></a><a id="what-the-filter-fuses"></a><a id="the-other-settings"></a>**[Configuration](configuration.md):** [the launch files and the nodes they start](configuration.md#launch-files-and-the-nodes-they-start), [which measured values the filter combines](configuration.md#what-the-filter-fuses) and [the other settings of the filter](configuration.md#the-other-settings), for example what happens when the clock goes back.
- <a id="what-the-validator-doesnt-check"></a>**[IMU Sample Validator](validator.md):** which readings of the IMU reach the filter, and [why a wrong reading can still pass](validator.md#what-the-validator-doesnt-check).
- **[Tests](tests/index.md):** what each test checks, how to run it and what the tests don't show.

!!! warning "Not tested on the robot yet"
    The EKF has run in Gazebo and in an automated test with a simulated clock. [Tests of the Localization](tests/index.md) lists the tests. On Remo, the IMU's rate, axes and noise passed the [bench checks](../driver-bno055.md#bench-checks), but the EKF itself hasn't run on a robot yet. Remo's URDF model places the IMU, a BNO055, in the orientation that a tilt test on the robot showed, and at the position that was checked separately on the breadboard. [The mounting on each robot](../simulation/position-and-axes.md#the-mounting-on-each-robot) gives both. DiffBot uses the same IMU, but its mounting and the firmware still need checking on DiffBot. The settings for how uncertain the readings of the wheels and of the IMU are, and the time limits for the IMU's samples, are [starting values](configuration.md#limits), not measurements.

## The robot's pose

The pose has three values: $x$, $y$ and the heading $\theta$. They are measured from the place where the robot started and from the direction that it faced there. This start stays fixed while the robot drives. The robot's place is the point on the floor midway between its two drive wheels. In the figure, the robot drove along the gray curve. The straight arrows show its pose at the end of the curve:

- **$x$ (m):** how far the robot is ahead of its start, in the direction that it faced there. Behind the start, $x$ is negative.
- **$y$ (m):** how far the robot is to the left of that direction. On the right, $y$ is negative.
- **The heading $\theta$ (rad):** the angle from that direction to the direction that the robot faces at the end, positive to the left.

--8<-- "includes/localization-pose.html"

## The wheel odometry and the gyroscope

[**Odometry**](../../../theory/modeling-control/odometry.md) updates the last estimated pose with a measurement of how the robot moved since then. In **wheel odometry**, the measurement is how far each wheel rolled. The resulting pose estimate is often called odometry too. The estimated poses, one after the other, are the robot's estimated path. Together with their times, they are its estimated trajectory.

The drive controller, the software that commands the wheels, calculates the wheel odometry. On the robots, **encoders**, sensors on the motors, measure how far each wheel turns. In the simulation, the simulator provides the angles of the wheel joints.

In ROS, odometry is also the name of a message, [`nav_msgs/Odometry`](configuration.md#the-messages-and-their-fields). Each message holds two estimates for one moment:

- **The pose:** where the robot is and which way it faces, $x$, $y$ and $\theta$.
- **The velocity:** the forward speed $v_x$ (m/s), negative when the robot drives backward, and the **yaw rate** $\omega_z$ (rad/s), which says how fast the heading changes, positive to the left. The drive controller calculates both from the same wheel movements and the time that they took. It sets the sideways speed $v_y$ to 0, because the robots can't drive sideways.

The turn is the weak part of the wheel odometry. At each step, the drive controller calculates from each wheel's rotation how far the wheel rolled. The two distances give the turn $\Delta\theta$ (rad) in this step, as [the drive controller's code](../../../theory/state-estimation/robot-motion.md#in-diff_drive_controller) shows:

$$
\Delta\theta = \frac{d_r - d_l}{b_c}
$$

- **$d_r$ and $d_l$ (m):** how far the right and the left wheel rolled in this step, positive forward and negative backward.
- **$b_c$ (m):** the configured **wheel separation**. The real wheel separation $b$ (m) is the distance between the middles of the two tires.

The calculated turn can be wrong when a wheel slips, or when $b_c$ isn't equal to $b$. When $b_c$ is too large and nothing else is wrong, the estimated turn is too small. Even when the robot then drives straight, its estimated position can get farther and farther from the true one. This growing error is called [drift](pose-estimation.md#the-robots-pose-in-the-odom-frame).

The EKF combines the wheels with the IMU. Of the two estimates in the wheels' message, it takes [only the velocity](configuration.md#the-two-lists) and calculates its own pose. It gets the forward speed $v_x$ from the wheels alone. For the yaw rate $\omega_z$, it has two sources: the wheel odometry and the gyroscope. The gyroscope's yaw rate [gets more weight](configuration.md#measurement-selection-and-weighting), because the value for its uncertainty, its [variance](../../../theory/preliminaries/noise-and-covariance.md#the-variance-and-the-standard-deviation), is smaller than the wheels'. The gyroscope also measures the turn independently of the wheels. The EKF can therefore improve the estimated heading when the wheels report a wrong turn. For the distance, it still relies on the wheels.

The EKF sends its own pose and velocity as a `nav_msgs/Odometry` message too. The visualization program [RViz](#what-rviz-shows-with-the-ekf) can therefore draw both paths in the same way, with arrows at selected poses from each source.

## The estimated path with and without the EKF

In a test in the simulator [Gazebo](../../../diffbot_gazebo.md), Remo drove 1.6 m: straight, through a left turn and straight again. The wheel separation in the drive controller's configuration was too large on purpose. The wheels therefore reported a smaller turn than Remo really made. The gyroscope measured the real turn, and the EKF gave it more weight than the wheels. The EKF's heading was therefore nearly right after the turn, and its path followed the last straight stretch in nearly the true direction.

The EKF improved the estimate, not the drive. The test sent Remo the same commands in every run, whatever the estimate said.

The table shows how far the estimated position was from the true one at the end, in the last recorded position after Remo had stopped. Remo repeated the same drive four times with this wrong wheel separation and three times with the right one. Each drive gave both estimates:

| Configured wheel separation | Wheels alone | Wheels and gyroscope (EKF) |
|:--|--:|--:|
| Too large, 0.180 m, four runs | 403 mm in each | 2.6, 3.9, 3.9 and 5.3 mm |
| Right, 0.144 m, three runs | 0.5 mm in each | 2.3, 4.2 and 9.2 mm |

- **Too large:** the wheels reported a wrong turn. With the EKF, the estimated position was about 400 mm closer to the true one.
- **Right:** the wheels already estimated the turn accurately. With the EKF, the estimated position was 2 to 9 mm farther from the true one.

In these runs, the EKF cost a few millimeters when the wheels were right, and saved about 400 mm when the wheels reported a wrong turn.

The video shows one of the four drives with the wrong wheel separation. The configured value $b_c$ was 0.180 m, although the wheels are [$b$ = 0.144 m]({{ ekf_src_url }}/diffbot_control/config/remo/geometry.yaml#L9-L15) apart. Both halves show the same drive, lined up by Gazebo's clock:

- **Left, Gazebo:** Remo drives in the simulation.
- **Right, [RViz](#what-rviz-shows-with-the-ekf):** the program that draws the robot's data shows the paths from above. The white band is the path that Remo really drove, the **ground truth**. Gazebo knows this path, because it moves the simulated robot. The thin blue arrows are the wheels' estimate, and the thicker green arrows are the EKF's. Each arrow stands at an estimated position $x$, $y$ and points in the estimated heading $\theta$. RViz draws Remo at the EKF's pose.

Follow the white band through the left turn. The blue arrows leave the band to the outside, and the green arrows stay on it:

<figure>
<video controls muted playsinline preload="none" width="1288" height="744" poster="../images/localization-drive.png" aria-label="Remo's drive in Gazebo, with the wheels' and the EKF's estimates in RViz">
<source src="../images/localization-drive.webm" type="video/webm">
<source src="../images/localization-drive.mp4" type="video/mp4">
</video>
<figcaption><a href="../images/localization-drive.png">Open the final view at full size</a>. One second in Gazebo takes one second in the video. The video has no sound and lasts 12 s, and its last 2 s hold the final view. The grid cells are 0.1 m wide. The labels were added to the video. The simulation used the dev container image and diffbot commit <code>27d72a4</code>.</figcaption>
</figure>

The red and the green line on the right are the $x$ axis and the $y$ axis of [`odom`](pose-estimation.md#the-robots-pose-in-the-odom-frame), the fixed coordinate system, the **frame**, in which the pose is given. They meet at its origin, the place where Remo started. The red $x$ axis points to the right in the video, the direction that Remo faced at the start. The green $y$ axis points up in the video, to Remo's left at the start.

The two paths part because of $b_c$. The drive controller uses it twice: to turn a command into wheel speeds, and to calculate the robot's turn from the wheels' movements. With $b_c$ = 0.180 m, the controller gives the two wheels a larger speed difference than the commanded turn needs. The simulated Remo therefore turned $b_c / b$ = 1.25 times as far as the wheel odometry reported. The gyroscope measured this real turn. In the last recorded position of the drive in the video:

- **The wheels alone:** the blue path has left the true path in the turn. The wheels report a turn that is 0.625 rad too small. The blue path ends 0.40 m away from the true position.
- **The EKF:** the green path has stayed on the true path. Its error is 5.3 mm in the position and 0.001 rad in the heading.

On your robot, check first that the configured wheel separation is right, because then the wheels alone already report a better turn. The EKF is meant for the errors in the turn that remain, such as those of a slipping wheel on a real floor. Whether it helps there isn't measured yet. The [floor odometry test (diffbot#138)](https://github.com/ros-mobile-robots/diffbot/issues/138) plans to compare the headings on Remo.

??? info "How the video was made"
    The drive had three stages: 1.5 s straight, 5 s to the left and 1.5 s straight. The commanded forward speed $v_x^*$ was 0.2 m/s, and the commanded yaw rate $\omega_z^*$ to the left was 0.5 rad/s. The star marks a commanded value. The [Gazebo test](tests/gazebo.md#turn-error-when-the-wheel-separation-is-set-too-high) uses the same wrong wheel separation, but turns Remo in place for 3 s.

    - **Blue arrows:** the wheel odometry, as an Odometry display with Keep 2000 and a Position Tolerance of 0.045 m. [Comparing the two odometries](#comparing-the-two-odometries) explains these settings.
    - **Green arrows:** the EKF's estimate, as a second Odometry display with Keep 2000 and a Position Tolerance of 0.09 m. The larger tolerance spaces the green arrows more widely along the path. Both displays have an Angle Tolerance of 0.5 rad.
    - **White band:** the robot's true path. A small script outside the repository reads the robot's pose from Gazebo's topic [`/gazebo/model_states`](../../../development/simulation-test.md#three-views-of-the-motion) and publishes the path in the `odom` frame. When you start the simulation yourself, RViz therefore shows no white band.
    - **The robot:** both halves show Remo with its [real STL files](../../remo_description.md#stl-files). The public files are empty placeholders.
    - **The two halves:** a simulated camera above the floor filmed the left half, and the right half is RViz's window. The simulation ran at a tenth of its normal speed, so that both programs could draw enough pictures. Each picture was saved with its time on Gazebo's clock. The video plays the pictures at the pace of this clock.

## Running it

The EKF is off by default. The argument [`ekf:=true`](configuration.md#what-the-launch-files-do-with-ekf) switches it on in the launch files that start the robot or the simulation. For the robot, go straight to [the commands for the robot and the simulation](#the-commands-for-the-robot-and-the-simulation).

### Try it in the simulation

This exercise drives the simulated Remo through a left turn and shows both paths. No robot is needed. All commands run in terminals of the [dev container](../../../development/dev-container.md#in-the-container) on your PC. The diffbot repository has to pass `ekf` on to the simulation, as it does since commit [`27d72a4`]({{ ekf_switch_src_url }}/diffbot_control/launch/diffbot.launch#L15).

1. Start Gazebo, RViz and the EKF, and leave this terminal running:

    ```console
    roslaunch diffbot_control diffbot.launch model:=remo ekf:=true
    ```

    With Remo's public STL files, which are [empty placeholders](../../remo_description.md#stl-files), RViz reports "File is empty". This is expected.

2. Find the robot in RViz. At first it is a small tangle of colored axes and names in the lower part of the view: the frames of the robot's parts.

    <figure markdown="span">
    ![Lower part of the RViz view after the start: a gray ground with grid lines, a line of red dots, and beside its lower end a small tangle of short red, green and blue lines and white names.](../images/localization-rviz-start.png){ width="420" }
    <figcaption>RViz after the start, with Remo's empty public STL files. The tangle at the bottom is the robot. The separate dots are the lidar's scan.</figcaption>
    </figure>

    Hold Shift and drag with the left mouse button until the tangle is in the middle. Then release Shift and zoom in with the wheel. In the **Displays** panel, untick **[TF](#what-rviz-shows-with-the-ekf)**, the display that draws the frames. What remains depends on your STL files:

    - **The empty public files:** the robot's body is missing. Tick **[Collision Enabled](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/robot_model_display.cpp#L64)** under RobotModel to see a simplified body of boxes, cylinders and spheres.
    - **Remo's real files:** you see the robot as in the next picture. [STL files](../../remo_description.md#stl-files) says how to get them.

    <figure markdown="span">
    ![Zoomed RViz view of the simulated Remo from behind and above: the black chassis with the lidar on top, the white breadboard below it, the green Raspberry Pi in front and the right wheel.](../images/localization-rviz-robot.png){ width="420" }
    <figcaption>The simulated Remo with its real STL files, with TF off and zoomed in.</figcaption>
    </figure>

3. Add the EKF's path. In the **Displays** panel, click **Add**, select **Odometry** on the tab **By display type**, enter the name `EKF` and click **OK**. Set the display's **[Topic](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/message_filter_display.h#L58)** to [`/diffbot/odometry/filtered`](pose-estimation.md#the-two-outputs) and its color, under **[Shape](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L68-L74)**, to green.
4. Add the wheels' path in the same way, with the name `Wheels`, the topic [`/diffbot/mobile_base_controller/odom`](pose-estimation.md#nodes-and-topics-in-the-localization-loop) and the color blue.
5. Make the arrows short. By default, they are far longer than the robot. In both displays, switch **[Covariance](#comparing-the-two-odometries)** off, so that only the arrows remain. Under **Shape**, set Shaft Length to 0.05, Shaft Radius to 0.008, Head Length to 0.03 and Head Radius to 0.02, all in m.
6. Check that both displays receive messages. Open **Status** in each display: the [number of messages](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/message_filter_display.h#L214-L223) next to **Topic** has to rise, also while the robot stands still. The two displays need different topics, and **Fixed Frame** under Global Options, the frame in which RViz draws everything, has to be `odom`. If the number of the display `EKF` doesn't rise, follow the steps in [Checking the IMU data path to the EKF](#checking-the-imu-data-path-to-the-ekf) before you drive.
7. In a second terminal, drive the robot. The command asks for a forward speed $v_x^*$ of 0.2 m/s and a yaw rate $\omega_z^*$ of 0.5 rad/s to the left, 20 times per second of simulation time. The star marks a commanded value. After 5 s on your PC's clock, `timeout` ends the command:

    ```console
    timeout 5 rostopic pub -r 20 /diffbot/mobile_base_controller/cmd_vel \
      geometry_msgs/Twist '{linear: {x: 0.2}, angular: {z: 0.5}}'
    ```

    The robot stops by itself. The drive controller brakes when the last command is older than 0.5 s of simulation time, its [default limit](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L155).

<a id="a-healthy-run"></a>**What a healthy run looks like:** the robot drives an arc to the left, and the two paths nearly overlap. In one run of these commands, the EKF estimated a turn of about 2.4 rad, and the two paths ended 6 mm apart. Your results may differ. How far your robot turns depends on how far Gazebo's time advances during the 5 s, which also include the start of `rostopic`. The picture shows another drive, which has a straight piece before and after the arc:

<figure markdown="span">
![RViz view from above at an angle. The simulated Remo drove straight, then a left arc, then straight. Blue and green arrows lie on the same curve up to the robot.](../images/localization-rviz-two-displays.png){ width="420" }
<figcaption>Wheel odometry in blue and the EKF in green, with Remo's own wheel separation and its real STL files. For the picture, the grid's cells are 0.1 m wide. diffbot commit <code>27d72a4</code>.</figcaption>
</figure>

**What the overlap doesn't show:** without usable IMU samples, the EKF has only the wheels' velocities, and the two paths can overlap too. The four checks under [Checking the IMU data path to the EKF](#checking-the-imu-data-path-to-the-ekf) follow the route that the samples take to the EKF. The [Gazebo test](tests/gazebo.md) checks with a wrong wheel separation that the EKF's turn follows the robot and not the wheels.

### The commands for the robot and the simulation

What you want to run decides which computer needs a command. The **bringup** is the launch file that starts the robot's own programs:

| What you want to run | On the robot | On your PC |
|:--|:--|:--|
| [The simulation](#the-simulation-on-the-pc-alone) | nothing | one of three commands |
| [The robot without the navigation](#the-robot-without-the-navigation) | the bringup | nothing, or `roscore` first |
| [The robot with the navigation](#the-robot-with-the-navigation-on-the-pc) | the bringup with the lidar | `roscore` first, then the navigation |

On the PC, the commands run in the [dev container](../../../development/dev-container.md#in-the-container). All commands are for Remo. For DiffBot, use `model:=diffbot`. [Launch files and the nodes they start](configuration.md#launch-files-and-the-nodes-they-start) shows the files that the commands read and the nodes that they start.

#### The simulation, on the PC alone

Gazebo takes the place of the robot. One of these three commands is enough:

| What you get | Command |
|:--|:--|
| Gazebo | `roslaunch diffbot_gazebo diffbot.launch model:=remo ekf:=true` |
| Gazebo and [RViz](#what-rviz-shows-with-the-ekf) | `roslaunch diffbot_control diffbot.launch model:=remo ekf:=true` |
| Gazebo, RViz and the navigation | `roslaunch diffbot_navigation diffbot.launch model:=remo ekf:=true` |

Each command also starts the robot's controllers, the EKF and the [IMU sample validator](validator.md), which forwards the IMU samples that pass its checks. The commands read these launch files, in the order of the table: [`diffbot_gazebo/launch/diffbot.launch`]({{ ekf_switch_src_url }}/diffbot_gazebo/launch/diffbot.launch), [`diffbot_control/launch/diffbot.launch`]({{ ekf_switch_src_url }}/diffbot_control/launch/diffbot.launch) and [`diffbot_navigation/launch/diffbot.launch`]({{ ekf_src_url }}/diffbot_navigation/launch/diffbot.launch). The second command starts the EKF since the diffbot commit that [Try it in the simulation](#try-it-in-the-simulation) names.

#### The robot without the navigation

The bringup starts the connection to the Teensy, the drive controller, the validator and the EKF:

1. Check that ROS Noetic and the built diffbot workspace are installed on the Raspberry Pi itself, as [ROS Installation](../../../processing_units/ros-setup.md) and [Packages Setup](../../packages-setup.md) show. If ROS runs only in the [robot container](../../../processing_units/robot-container/index.md), leave the container running and skip these steps. Its settings have [no switch for the EKF](configuration.md#on-the-real-robot) yet.
2. If the robot container runs next to this installation, [stop the container](../../../processing_units/robot-container/usage.md#stop). It has already started a bringup, without the EKF, and two bringups would use the same Teensy.
3. If the robot uses the PC's ROS master, as in [ROS Network Setup](../../../processing_units/ros-network-setup.md), `roscore` has to run in the dev container on the PC. Start it if it isn't running yet, and leave it running. Without `ROS_MASTER_URI`, the next command starts a master on the robot, and the PC has nothing to do.
4. Start the bringup **on the robot**, from [`bringup.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/bringup.launch):

    ```console
    roslaunch diffbot_bringup bringup.launch model:=remo ekf:=true
    ```

    To start the lidar too, use `bringup_with_laser.launch` in place of `bringup.launch`.

#### The robot with the navigation on the PC

The robot runs the EKF, and the PC runs the navigation and RViz. The two computers need the same ROS master, the program through which ROS nodes find each other. [ROS Network Setup](../../../processing_units/ros-network-setup.md) shows how to set this up, with the master on the PC:

1. Go through steps 1 and 2 of [the robot without the navigation](#the-robot-without-the-navigation). The Raspberry Pi needs its own ROS installation, and no second bringup may run.
2. Start `roscore` in the dev container **on the PC** if it isn't running yet, and leave it running.
3. Start the bringup **on the robot**. The navigation needs the lidar, so use [`bringup_with_laser.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/bringup_with_laser.launch), which does the same as `bringup.launch` and also starts the lidar:

    ```console
    roslaunch diffbot_bringup bringup_with_laser.launch model:=remo ekf:=true
    ```

4. Start the navigation and RViz in a second terminal **on the PC**, from [`diffbot_hw.launch`]({{ ekf_src_url }}/diffbot_navigation/launch/diffbot_hw.launch):

    ```console
    roslaunch diffbot_navigation diffbot_hw.launch model:=remo ekf:=true map_file:=/path/to/map.yaml
    ```

    In place of `/path/to/map.yaml`, give the [map](../../../diffbot_navigation.md#parameter-configuration) of your rooms. The YAML file and its image have to be readable in the dev container. Without `map_file`, the command loads [`office.yaml`]({{ ekf_src_url }}/diffbot_navigation/maps/office.yaml), the map of an office.

Use the same `ekf` value on both computers. On the robot, `ekf:=true` starts the EKF. On the PC, the argument starts no EKF. It only tells the planner to read the EKF's odometry, as [The planners' odometry topic](configuration.md#the-planners-odometry-topic) explains.

### When the pose looks wrong

Run these checks while the simulation or the robot is running, in a second terminal of the same machine or container. `rostopic echo`, `rostopic hz` and `tf_echo` print until you press Ctrl+C. The checks use these terms:

- **Node:** a running ROS program, such as the EKF.
- **Frame:** a coordinate system with a name. [`odom`](pose-estimation.md#where-the-odom-frame-sits) stays where the odometry started, `base_footprint` moves with the robot, and `imu_link` lies in the IMU, along its axes.
- **Transform:** the position and the orientation of one frame relative to another. [`odom → base_footprint`](pose-estimation.md#the-two-outputs) is the robot's pose in `odom`.

| What you see | Likely reason | What to check |
|:--|:--|:--|
| The wheels' path bends more or less than the robot really turned | A wrong wheel separation, or a wheel that slips | `rosparam get /diffbot/mobile_base_controller/wheel_separation` prints the loaded value in m. It has to be the distance between the middles of the two tires: [0.144 m for Remo]({{ ekf_src_url }}/diffbot_control/config/remo/geometry.yaml#L15) and [0.138 m for DiffBot]({{ ekf_src_url }}/diffbot_control/config/diffbot/geometry.yaml#L15). If it is, a wheel may slip |
| The EKF's path turns the wrong way, the wheels' path the right way | The IMU's axes don't match the robot's URDF model | Start `rostopic echo /diffbot/imu/data_raw/angular_velocity/z`, then turn the robot to the left. During the turn, the values have to be positive, as in the [bench checks](../driver-bno055.md#bench-checks). If they are negative, check that the IMU's z axis points up. If they are positive, compare the yaw rates of the wheels and of the EKF [in two terminals](#comparing-the-two-odometries). If only the EKF's has the wrong sign, `rosrun tf tf_echo base_footprint imu_link` prints the IMU's rotation in the robot's URDF model. Compare it with how the board really sits on the robot. For Remo, a yaw of −90° is right and doesn't change the yaw rate's sign, as [the mounting on each robot](../simulation/position-and-axes.md#the-mounting-on-each-robot) explains |
| In RViz with the Fixed Frame `odom`, the robot jumps between two poses | Two nodes publish the transform `odom → base_footprint` | With the EKF on, `rosparam get /diffbot/mobile_base_controller/enable_odom_tf` has to print `false`, as [What the launch files do with `ekf`](configuration.md#what-the-launch-files-do-with-ekf) explains. If it does, look for a second bringup or simulation |
| The two paths always nearly overlap | Normal with the right wheel separation and no slip. Otherwise both displays may show the same topic, or the EKF doesn't get the IMU's samples | Compare the **Topic** of the two displays. Then follow the steps in [Checking the IMU data path to the EKF](#checking-the-imu-data-path-to-the-ekf) |
| The two paths separate after `/gazebo/reset_simulation` | By the code, the reset clears the EKF's pose, but not the wheel odometry's. In a recorded run, the wheel odometry also paused after the reset | Stop the launch file and start it again. [Limits](configuration.md#limits) explains the reset |

Both paths can also drift in the `odom` frame. That is normal for an odometry, because its small errors add up. During navigation on a map, [amcl](http://wiki.ros.org/amcl), the node that estimates the robot's pose on a known map, makes up for the drift. [The drift in `odom` and its correction on a map](pose-estimation.md#the-drift-in-odom-and-its-correction-on-a-map) shows an estimated path before and after such a correction.

#### Checking the IMU data path to the EKF

The checks follow the IMU's branch in [the figure of the localization loop](pose-estimation.md#the-loop), from the IMU through the validator to the EKF. They narrow down where the samples stop:

1. **Both nodes are registered:** `rosnode list` shows `/diffbot/imu_validator` and `/diffbot/ekf_localization`. If both are missing, check that the command that started the robot or the simulation has `ekf:=true`, which starts both. `diffbot_hw.launch` starts neither.
2. **The IMU publishes:** `rostopic hz` with the topic [`/diffbot/imu/data_raw`](pose-estimation.md#nodes-and-topics-in-the-localization-loop) prints about 50 Hz. If nothing arrives in the simulation, check that Gazebo isn't paused. On the robot, check the connection to the Teensy. `rostopic info /diffbot/imu/data_raw` shows which node publishes.
3. **The validator forwards the samples:** `rostopic hz` with the topic [`/diffbot/imu/data_validated`](validator.md) also prints about 50 Hz. If not, look for the validator's entry in `rostopic echo /diagnostics`. The validator reports once per second of ROS time:

    - **The count of a reason rises from report to report:** the validator drops samples for [that reason](validator.md#the-validators-diagnostics).
    - **New reports arrive, but no such count rises:** the validator recorded no new rejection between the reports. The samples may arrive too slowly or not at all, which check 2 shows.
    - **No new report arrives:** check that the validator still runs and that the ROS time advances. In the simulation, the ROS time stands still while Gazebo is paused.

4. **The EKF is subscribed, and the transform exists:** `rostopic info /diffbot/imu/data_validated` lists `/diffbot/ekf_localization` under Subscribers, and `rosrun tf tf_echo base_footprint imu_link` prints a translation and a rotation. If the transform is missing, the EKF can't use the samples. [On the real robot](configuration.md#on-the-real-robot) says which launch file starts `robot_state_publisher`, the node that publishes the robot's joint transforms.

The checks look at the route with tools of their own. Even when all four pass, they don't prove that the EKF receives the samples and uses them.

## What RViz shows with the EKF

The [command for Gazebo and RViz](#the-simulation-on-the-pc-alone) loads [`diffbot_control/rviz/diffbot.rviz`]({{ ekf_switch_src_url }}/diffbot_control/rviz/diffbot.rviz). The two pictures show RViz's list of displays and its view, here with DiffBot (`model:=diffbot`):

<figure markdown="span">
![RViz's list of displays. The Fixed Frame under Global Options is odom. Below are the four displays, all ticked and numbered: 1 Grid, 2 RobotModel, 3 TF and 4 LaserScan.](../images/localization-rviz-displays.png){ width="270" style="display: inline-block; vertical-align: top; margin: 2px" }
![RViz's view of the simulated DiffBot from behind and above, with the same numbers: 1 points to a line of the grid, 2 to the robot's body, 3 to the axes of a frame on the robot and 4 to the red dots of the scan beside the robot.](../images/localization-rviz-view.png){ width="400" style="display: inline-block; vertical-align: top; margin: 2px" }
<figcaption>RViz with the simulated DiffBot. The numbers were added to the pictures. The view is closer to the robot than after the start, and the displays' settings are folded.</figcaption>
</figure>

The **[Fixed Frame](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/visualization_manager.cpp#L176)** at the top of the list is the frame in which RViz draws the scene. The excerpt from [`diffbot.rviz`, lines 212–216]({{ ekf_switch_src_url }}/diffbot_control/rviz/diffbot.rviz#L212-L216) shows the setting [`odom`](pose-estimation.md#where-the-odom-frame-sits).

```yaml title="diffbot.rviz: the Fixed Frame is odom" linenums="212"
--8<-- "{{ ekf_switch_src_raw }}/diffbot_control/rviz/diffbot.rviz:212:216"
```

The configuration has four displays. Their numbers are those in the pictures:

1. **[Grid](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/grid_display.h#L51):** a grid with cells of 1 m on the ground plane of the `odom` frame.
2. **[RobotModel](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/robot_model_display.h#L62):** the robot's URDF model, which [`diffbot_view.launch`](configuration.md#in-the-simulation) loads into the parameter [`/diffbot/robot_description`]({{ ekf_switch_src_url }}/diffbot_gazebo/launch/diffbot_view.launch#L35). RobotModel shows the visual shapes that describe the robot's appearance. By default it hides the simpler shapes Gazebo uses to detect collisions.
3. **[TF](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/tf_display.h#L65):** the `odom` frame and the frames of the robot's links, as axes with their names.
4. **[LaserScan](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/laser_scan_display.h#L48):** the lidar's scan as dots, from the topic [`/diffbot/scan`](../../../diffbot_slam.md#launch-files).

With [`ekf:=true`](configuration.md#what-the-launch-files-do-with-ekf), the EKF publishes the transform [`odom → base_footprint`](pose-estimation.md#the-two-outputs). RViz uses that transform to place the robot's frames and URDF model at the pose the EKF estimates. What the RobotModel display adds to the frames depends on the robot.

- **DiffBot:** the display draws DiffBot's body, as in the picture above.
- **Remo:** the public [`remo_description`](../../remo_description.md) repository has empty [STL files](../../remo_description.md#stl-files) as placeholders. With those files, you see Remo's frames, the scan and the gray ball of the caster. The URDF model [describes the ball as a sphere](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/include/remo_caster_macro.urdf.xacro#L147-L156), so RViz draws it without an STL file. The setting **[Collision Enabled](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/robot_model_display.cpp#L64)** adds a simplified body. To see the detailed body, install Remo's meshes, the 3D shapes stored in the STL files.

The next two pictures show Remo from the same place, first with the empty public files and then with the real ones:

<figure markdown="span">
![RViz's view of the simulated Remo with the empty public files: a tangle of red, green and blue axes with the frames' names, and the gray ball of the caster at the bottom.](../images/localization-rviz-remo-public.png){ width="330" style="display: inline-block; vertical-align: top; margin: 2px" }
![RViz's view of the simulated Remo with the real files: the black chassis with the lidar on top, the white breadboard, the green Raspberry Pi and the right wheel. The axes and the names stick out of the body.](../images/localization-rviz-remo-real.png){ width="330" style="display: inline-block; vertical-align: top; margin: 2px" }
<figcaption>RViz with the simulated Remo and all four displays. The black labels were added to the pictures.</figcaption>
</figure>

The configuration has no [Odometry](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.h#L61) display. [Try it in the simulation](#try-it-in-the-simulation) adds one for each odometry.

## Comparing the two odometries

To see what the filter does, compare the two odometries while the robot turns:

- **The wheel odometry:** the drive controller's estimate, on the topic [`/diffbot/mobile_base_controller/odom`](pose-estimation.md#nodes-and-topics-in-the-localization-loop).
- **The filtered odometry:** the EKF's estimate, on the topic [`/diffbot/odometry/filtered`](pose-estimation.md#the-two-outputs).

You can compare them in two ways:

- **In RViz:** set the [Fixed Frame](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/visualization_manager.cpp#L176) to [`odom`](pose-estimation.md#where-the-odom-frame-sits). Use one [Odometry display](#try-it-in-the-simulation) per topic and give the two displays different colors. The [source of RViz 1.14.26's Odometry display](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp) defines the defaults and the rule for adding an arrow.

    - **[Keep](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L63):** the number of arrows that the display keeps. The default is 100, and 0 keeps all arrows.
    - **[Position Tolerance](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L50) and [Angle Tolerance](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L56):** RViz draws an arrow at the first valid pose it can transform into the fixed frame. It compares the pose in each later message with the pose of the last message it accepted. RViz adds an arrow when the position has changed by at least the Position Tolerance or the orientation has turned by at least the Angle Tolerance. Otherwise it skips the message, with its arrow and its covariance. The defaults are 0.1 m and 0.1 rad. While the robot drives, a larger Position Tolerance can space the arrows more widely. While the robot turns in place and its reported position changes by less than the Position Tolerance, the Angle Tolerance decides when the next arrow appears.
    - **[Shape](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L68):** the default arrow is 1.3 m long, far longer than the robot. [Shaft Length](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L82) and [Head Length](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L91) set its length. [Shaft Radius](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L87) and [Head Radius](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L96) set its thickness.
    - **[Covariance](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L106):** the display also draws each pose's covariance by default, as a shape around each arrow. Switch this setting off to see the arrows alone. [The covariance ellipse in RViz](pose-estimation.md#the-covariance-ellipse-in-rviz) explains the shape and shows the EKF's ellipse during a drive.

- **In two terminals:** open two terminals side by side where the simulation or the robot's bringup runs. For the simulation, that is the [dev container](../../../development/dev-container.md#in-the-container) on your development PC. For the robot, it is the robot's computer, or the container there that runs the bringup. Both terminals then reach the same ROS master, the program through which ROS nodes find each other. In one, run `rostopic echo /diffbot/mobile_base_controller/odom/twist/twist/angular/z` for the wheel estimate. In the other, run `rostopic echo /diffbot/odometry/filtered/twist/twist/angular/z` for the EKF estimate. Both print the yaw rate $\omega_z$ in rad/s as messages arrive. Turn the robot, and compare the values of the same turn.

The [video of the wrong wheel separation](#the-estimated-path-with-and-without-the-ekf) and the [picture of a healthy run](#a-healthy-run) show both displays after a drive.

## Limits

[Limits](configuration.md#limits) on the EKF's Configuration page explains the first three points of this list. [The robot's pose in the `odom` frame](pose-estimation.md#the-robots-pose-in-the-odom-frame) explains the drift:

- **A clock that goes back:** on the robot, the filter ignores each input until the input's time stamps, the times in its messages, have caught up. In the simulation, the filter starts over.
- **A reset of the simulation:** after `/gazebo/reset_simulation`, the wheel odometry pauses, and the two estimated poses don't start again together.
- **Starting values:** the robot's variances and the validator's time limits are not measured yet.
- **Drift:** no input measures the position independently of the wheels, so the estimated position drifts.

## More about robot_localization

- [robot_localization on the ROS Wiki](http://wiki.ros.org/robot_localization): the package's summary page, with links to its API, FAQ and changelog.
- [robot_localization's documentation for Noetic](http://docs.ros.org/en/noetic/api/robot_localization/html/index.html): the state estimation nodes and their parameters, how to prepare the sensor data, how to configure the filters and how to add GPS.
- [cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization) on GitHub: the source code and the issues. The Noetic version is on the [`noetic-devel`](https://github.com/cra-ros-pkg/robot_localization/tree/noetic-devel) branch.
