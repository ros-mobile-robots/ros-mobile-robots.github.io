---
title: "Localization: Wheel Odometry and IMU (EKF)"
description: "How to configure the optional robot_localization EKF for DiffBot and Remo to combine wheel odometry with the IMU yaw rate, and how it works in simulation."
---

# Localization: Wheel Odometry and IMU (EKF)

DiffBot and Remo have to know where they are on the floor and which way they face. They estimate both from how far their wheels turn. One wrong turn in this estimate is enough to send the next straight stretch of the estimated path in the wrong direction. An **extended Kalman filter (EKF)** can improve the estimate with the gyroscope in the robot's **inertial measurement unit (IMU)**, which measures how fast the robot turns. This page shows what the EKF changes, how to start it, what to check when the result looks wrong, and then how it works.

The robot's position and heading together are its **pose**. Here, the pose is measured from the place where the robot started and from the direction that it faced there. Both stay fixed while the robot drives. The robot's place is the point on the floor midway between its two drive wheels. In the figure, the robot drove along the gray curve. The straight arrows show its pose at the end of the curve:

- **$x$ (m):** how far the robot is ahead of its start, in the direction that it faced there. Behind the start, $x$ is negative.
- **$y$ (m):** how far the robot is to the left of that direction. On the right, $y$ is negative.
- **The heading $\theta$ (rad):** the angle from that direction to the direction that the robot faces at the end, positive to the left.

--8<-- "includes/localization-pose.html"

The drive controller, the software that commands the wheels, also reads how far each wheel turns. On the robots, **encoders**, sensors on the motors, measure this. In the simulation, the simulator provides the angles of the wheel joints. At each step, the drive controller uses the two wheels' movements to update the robot's position and heading. The result is the [**odometry**](../../theory/modeling-control/odometry.md). It has two parts:

- **The pose:** the estimated $x$, $y$ and $\theta$.
- **The velocity:** the forward speed $v_x$ (m/s), negative when the robot drives backward, and the **yaw rate** $\omega_z$ (rad/s), which says how fast the heading changes, positive to the left.

The turn is the weak part of the odometry. The drive controller calculates from each wheel's rotation how far the wheel rolled. It subtracts the left wheel's distance from the right wheel's and divides the difference by the configured **wheel separation** $b_c$ (m). The real wheel separation $b$ (m) is the distance between the middles of the two tires. The calculated turn can be wrong when a wheel slips, or when $b_c$ isn't equal to $b$. When $b_c$ is too large and nothing else is wrong, the estimated turn is too small. Even when the robot then drives straight, its estimated position can get farther and farther from the true one. This growing error is called [drift](#the-robots-pose-in-the-odom-frame).

The EKF combines the wheels with the IMU. It takes the forward speed $v_x$ from the wheels and the yaw rate $\omega_z$ from both. The gyroscope's yaw rate [gets more weight](#why-these-values-and-no-others), because the value for its uncertainty, its [variance](../../theory/preliminaries/noise-and-covariance.md#the-variance-and-the-standard-deviation), is smaller than the wheels'. It also doesn't depend on the wheels. The EKF can therefore improve the estimated heading when the wheels report a wrong turn. For the distance, it still relies on the wheels.

Two sections further down explain the parts. [The robot's pose in the `odom` frame](#the-robots-pose-in-the-odom-frame) shows the coordinate systems in which the pose and the velocity are given. [What goes in and what comes out](#what-goes-in-and-what-comes-out) follows the values from the sensors to the EKF's two outputs.

!!! warning "Not tested on the robot yet"
    The EKF has run in Gazebo and in an automated test with a simulated clock. [How it's tested](#how-its-tested) lists the tests. On Remo, the IMU's rate, axes and noise passed the [bench checks](driver-bno055.md#bench-checks), but the EKF itself hasn't run on a robot yet. Remo's URDF model places the IMU, a BNO055, in the orientation that a tilt test on the robot showed, and at the position that was checked separately on the breadboard. [The mounting on each robot](simulation/position-and-axes.md#the-mounting-on-each-robot) gives both. DiffBot uses the same IMU, but its mounting and the firmware still need checking on DiffBot. The settings for how uncertain the readings of the wheels and of the IMU are, and the time limits for the IMU's samples, are [starting values](#limits), not measurements.

## What the EKF changes

On a short drive in the simulation with the right wheel separation, the EKF changes almost nothing: the wheels' path and the EKF's path lie nearly on top of each other. The difference shows when the wheels report a wrong turn.

For the picture, the simulated Remo drove straight, turned left and drove straight again in the simulator [Gazebo](../../diffbot_gazebo.md). The drive controller was given a wrong wheel separation on purpose: the configured value $b_c$ was 0.180 m, although the wheels are [$b$ = 0.144 m]({{ ekf_src_url }}/diffbot_control/config/remo/geometry.yaml#L9-L15) apart. [RViz](#what-rviz-shows-with-the-ekf), the program that draws the robot's data, shows the drive from above. The white band is the robot's true path in Gazebo. It comes from an extra script and doesn't appear when you start the simulation yourself.

Start at the bottom left, where a red and a green line meet. The label below them, [`odom`](#the-robots-pose-in-the-odom-frame), is the name of the fixed coordinate system, the **frame**, in which the pose is given. The red line points along $x$, to the right in the picture. The green line points along $y$, up in the picture and to Remo's left at the start.

Each arrow stands at an estimated position $x$, $y$ and points in the estimated heading $\theta$. Follow the white band through the left turn. The thin blue arrows, the wheels' estimate, leave the band to the outside. The thicker green arrows, the EKF's estimate, stay on it. RViz draws Remo at the EKF's last pose:

<figure markdown="span">
![RViz seen from above. The simulated Remo drove straight, turned left through nearly half a circle and drove straight again. A white band marks the true path. Green arrows, the EKF's estimate, follow the band closely up to the robot. Blue arrows, the wheel odometry, leave the band in the curve and end about 0.4 m away from the robot.](images/localization-rviz-odometries.png){ width="520" }
<figcaption>RViz from above after the drive. The grid cells are 0.1 m wide. The legend was added to the screenshot. The simulation used the dev container image and diffbot commit <code>27d72a4</code>.</figcaption>
</figure>

The two paths part because of $b_c$. The drive controller uses it twice: to turn a command into wheel speeds, and to calculate the robot's turn from the wheels' movements. With $b_c$ = 0.180 m, the controller gives the two wheels a larger speed difference than the commanded turn needs. The simulated Remo therefore turned $b_c / b$ = 1.25 times as far as the wheel odometry reported. The gyroscope measured this real turn. At the end of the drive:

- **The wheels alone:** the blue path has left the true path in the turn. The wheels report a turn that is 0.62 rad too small. The blue path ends 0.40 m away from the true position.
- **The EKF:** the green path has stayed on the true path. Its error is 2.6 mm in the position and 0.002 rad in the heading.

**With the right wheel separation, the EKF's final pose was no closer to the true pose than the wheels' in three simulated runs.** In these runs of the same drive, the wheel odometry ended within 0.5 mm of the true position, and the EKF within 10 mm. The EKF ended within 9 mm and 0.005 rad of the wheel odometry. Check first that the configured wheel separation is the robot's. The EKF is meant for errors in the turn that remain, such as those of a slipping wheel on a real floor. Whether it helps there isn't measured yet. The [floor odometry test (diffbot#138)](https://github.com/ros-mobile-robots/diffbot/issues/138) plans to compare the headings on Remo.

??? info "How the picture was made"
    The drive had three stages: 1.5 s straight, 5 s to the left and 1.5 s straight. The commanded forward speed $v_x^*$ was 0.2 m/s, and the commanded yaw rate $\omega_z^*$ to the left was 0.5 rad/s. The star marks a commanded value. The [Gazebo test](robot_localization/tests/gazebo.md#why-a-wrong-wheel-separation) uses the same wrong wheel separation, but turns Remo in place for 3 s.

    - **Blue arrows:** the wheel odometry, as an Odometry display with Keep 2000 and a Position Tolerance of 0.045 m. [Comparing the two odometries](#comparing-the-two-odometries) explains these settings.
    - **Green arrows:** the EKF's estimate, as a second Odometry display with Keep 2000 and a Position Tolerance of 0.09 m. The larger tolerance spaces the green arrows more widely along the path. Both displays have an Angle Tolerance of 0.5 rad.
    - **White band:** the robot's true path. A small script outside the repository reads the robot's pose from Gazebo's topic [`/gazebo/model_states`](../../development/simulation-test.md#three-views-of-the-motion) and publishes the path in the `odom` frame.
    - **The robot:** RViz draws Remo at the EKF's pose, with its [real STL files](../remo_description.md#stl-files). The public files are empty placeholders.

## Running it

The EKF is off by default. The argument [`ekf:=true`](#what-the-launch-files-do-with-ekf) switches it on in the launch files that start the robot or the simulation. For the robot, go straight to [the commands for the robot and the simulation](#the-commands-for-the-robot-and-the-simulation).

### Try it in the simulation

This exercise drives the simulated Remo through a left turn and shows both paths. No robot is needed. All commands run in terminals of the [dev container](../../development/dev-container.md#in-the-container) on your PC. The diffbot repository has to pass `ekf` on to the simulation, as it does since commit [`27d72a4`]({{ ekf_switch_src_url }}/diffbot_control/launch/diffbot.launch#L15).

1. Start Gazebo, RViz and the EKF, and leave this terminal running:

    ```console
    roslaunch diffbot_control diffbot.launch model:=remo ekf:=true
    ```

    With Remo's public STL files, which are [empty placeholders](../remo_description.md#stl-files), RViz reports "File is empty". This is expected.

2. Find the robot in RViz. At first it is a small tangle of colored axes and names in the lower part of the view: the frames of the robot's parts.

    <figure markdown="span">
    ![Lower part of the RViz view after the start: a gray ground with grid lines, a line of red dots, and beside its lower end a small tangle of short red, green and blue lines and white names.](images/localization-rviz-start.png){ width="420" }
    <figcaption>RViz after the start, with Remo's empty public STL files. The tangle at the bottom is the robot. The separate dots are the lidar's scan.</figcaption>
    </figure>

    Hold Shift and drag with the left mouse button until the tangle is in the middle. Then release Shift and zoom in with the wheel. In the **Displays** panel, untick **[TF](#what-rviz-shows-with-the-ekf)**, the display that draws the frames. What remains depends on your STL files:

    - **The empty public files:** the robot's body is missing. Tick **[Collision Enabled](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/robot_model_display.cpp#L64)** under RobotModel to see a simplified body of boxes, cylinders and spheres.
    - **Remo's real files:** you see the robot as in the next picture. [STL files](../remo_description.md#stl-files) says how to get them.

    <figure markdown="span">
    ![Zoomed RViz view of the simulated Remo from behind and above: the black chassis with the lidar on top, the white breadboard below it, the green Raspberry Pi in front and the right wheel.](images/localization-rviz-robot.png){ width="420" }
    <figcaption>The simulated Remo with its real STL files, with TF off and zoomed in.</figcaption>
    </figure>

3. Add the EKF's path. In the **Displays** panel, click **Add**, select **Odometry** on the tab **By display type**, enter the name `EKF` and click **OK**. Set the display's **[Topic](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/message_filter_display.h#L58)** to [`/diffbot/odometry/filtered`](#the-two-outputs) and its color, under **[Shape](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L68-L74)**, to green.
4. Add the wheels' path in the same way, with the name `Wheels`, the topic [`/diffbot/mobile_base_controller/odom`](#how-it-fits-together) and the color blue.
5. Make the arrows short. By default, they are far longer than the robot. In both displays, switch **[Covariance](#comparing-the-two-odometries)** off, so that only the arrows remain. Under **Shape**, set Shaft Length to 0.05, Shaft Radius to 0.008, Head Length to 0.03 and Head Radius to 0.02, all in m.
6. Check that both displays receive messages. Open **Status** in each display: the [number of messages](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/message_filter_display.h#L214-L223) next to **Topic** has to rise, also while the robot stands still. The two displays need different topics, and **Fixed Frame** under Global Options, the frame in which RViz draws everything, has to be `odom`. If the number of the display `EKF` doesn't rise, go through [Does the EKF get the IMU's samples?](#does-the-ekf-get-the-imus-samples) before you drive.
7. In a second terminal, drive the robot. The command asks for a forward speed $v_x^*$ of 0.2 m/s and a yaw rate $\omega_z^*$ of 0.5 rad/s to the left, 20 times per second of simulation time. The star marks a commanded value. After 5 s on your PC's clock, `timeout` ends the command:

    ```console
    timeout 5 rostopic pub -r 20 /diffbot/mobile_base_controller/cmd_vel \
      geometry_msgs/Twist '{linear: {x: 0.2}, angular: {z: 0.5}}'
    ```

    The robot stops by itself. The drive controller brakes when the last command is older than 0.5 s of simulation time, its [default limit](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L155).

<a id="a-healthy-run"></a>**What a healthy run looks like:** the robot drives an arc to the left, and the two paths nearly overlap. In one run of these commands, the EKF estimated a turn of about 2.4 rad, and the two paths ended 6 mm apart. Your results may differ. How far your robot turns depends on how far Gazebo's time advances during the 5 s, which also include the start of `rostopic`. The picture shows another drive, which has a straight piece before and after the arc:

<figure markdown="span">
![RViz view from above at an angle. The simulated Remo drove straight, then a left arc, then straight. Blue and green arrows lie on the same curve up to the robot.](images/localization-rviz-two-displays.png){ width="420" }
<figcaption>Wheel odometry in blue and the EKF in green, with Remo's own wheel separation and its real STL files. For the picture, the grid's cells are 0.1 m wide. diffbot commit <code>27d72a4</code>.</figcaption>
</figure>

**What the overlap doesn't show:** without usable IMU samples, the EKF has only the wheels' velocities, and the two paths can overlap too. The four checks under "Does the EKF get the IMU's samples?" follow the route that the samples take to the EKF. The [Gazebo test](robot_localization/tests/gazebo.md) checks with a wrong wheel separation that the EKF's turn follows the robot and not the wheels.

### The commands for the robot and the simulation

The first command runs on the robot, the other four in the dev container on your PC. Next to the robot container, don't start a second bringup, as [On the real robot](#on-the-real-robot) explains. The last command starts the navigation and RViz, but not the EKF. Its `ekf:=true` tells the planner to read the EKF's odometry. The EKF itself runs on the robot, started by the robot's bringup.

| Where | Command |
|:--|:--|
| On the robot, when you start the bringup yourself | `roslaunch diffbot_bringup bringup.launch model:=remo ekf:=true` (or [`bringup_with_laser.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/bringup_with_laser.launch)) |
| Simulation without navigation or RViz | `roslaunch diffbot_gazebo diffbot.launch model:=remo ekf:=true` |
| Simulation with RViz, without navigation | `roslaunch diffbot_control diffbot.launch model:=remo ekf:=true` |
| Simulation with navigation | `roslaunch diffbot_navigation diffbot.launch model:=remo ekf:=true` |
| Navigation on the development PC, for a robot that runs with the EKF | `roslaunch diffbot_navigation diffbot_hw.launch model:=remo ekf:=true` |

The five commands start these launch files: [`diffbot_bringup/launch/bringup.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/bringup.launch), [`diffbot_gazebo/launch/diffbot.launch`]({{ ekf_switch_src_url }}/diffbot_gazebo/launch/diffbot.launch), [`diffbot_control/launch/diffbot.launch`]({{ ekf_switch_src_url }}/diffbot_control/launch/diffbot.launch), [`diffbot_navigation/launch/diffbot.launch`]({{ ekf_src_url }}/diffbot_navigation/launch/diffbot.launch) and [`diffbot_navigation/launch/diffbot_hw.launch`]({{ ekf_src_url }}/diffbot_navigation/launch/diffbot_hw.launch). [Which launch file starts what](#which-launch-file-starts-what) shows what the first three files include and start for the EKF. [The planners' odometry topic](#the-planners-odometry-topic) describes the two navigation files.

Both commands for simulation without navigation start Gazebo with the robot, the robot's controllers, the EKF and the [IMU sample validator](#the-imu-sample-validator), which forwards the IMU samples that pass its checks. `diffbot_control/launch/diffbot.launch` also opens [RViz with the EKF's pose estimate](#what-rviz-shows-with-the-ekf).

### When the pose looks wrong

Run these checks while the simulation or the robot is running, in a second terminal of the same machine or container. `rostopic echo`, `rostopic hz` and `tf_echo` print until you press Ctrl+C. The checks use these terms:

- **Node:** a running ROS program, such as the EKF.
- **Frame:** a coordinate system with a name. [`odom`](#where-the-odom-frame-sits) stays where the odometry started, `base_footprint` moves with the robot, and `imu_link` lies in the IMU, along its axes.
- **Transform:** the position and the orientation of one frame relative to another. `odom → base_footprint` is the robot's pose in `odom`.

| What you see | Likely reason | What to check |
|:--|:--|:--|
| The wheels' path bends more or less than the robot really turned | A wrong wheel separation, or a wheel that slips | `rosparam get /diffbot/mobile_base_controller/wheel_separation` prints the loaded value in m. It has to be the distance between the middles of the two tires: [0.144 m for Remo]({{ ekf_src_url }}/diffbot_control/config/remo/geometry.yaml#L15) and [0.138 m for DiffBot]({{ ekf_src_url }}/diffbot_control/config/diffbot/geometry.yaml#L15). If it is, a wheel may slip |
| The EKF's path turns the wrong way, the wheels' path the right way | The IMU's axes don't match the robot's URDF model | Start `rostopic echo /diffbot/imu/data_raw/angular_velocity/z`, then turn the robot to the left. During the turn, the values have to be positive, as in the [bench checks](driver-bno055.md#bench-checks). If they are negative, check that the IMU's z axis points up. If they are positive, compare the yaw rates of the wheels and of the EKF [in two terminals](#comparing-the-two-odometries). If only the EKF's has the wrong sign, `rosrun tf tf_echo base_footprint imu_link` prints the IMU's rotation in the robot's URDF model. Compare it with how the board really sits on the robot. For Remo, a yaw of −90° is right and doesn't change the yaw rate's sign, as [the mounting on each robot](simulation/position-and-axes.md#the-mounting-on-each-robot) explains |
| In RViz with the Fixed Frame `odom`, the robot jumps between two poses | Two nodes publish the transform [`odom → base_footprint`](#the-two-outputs) | With the EKF on, `rosparam get /diffbot/mobile_base_controller/enable_odom_tf` has to print `false`, as [What the launch files do with `ekf`](#what-the-launch-files-do-with-ekf) explains. If it does, look for a second bringup or simulation |
| The two paths always nearly overlap | Normal with the right wheel separation and no slip. Otherwise both displays may show the same topic, or the EKF doesn't get the IMU's samples | Compare the **Topic** of the two displays. Then go through [Does the EKF get the IMU's samples?](#does-the-ekf-get-the-imus-samples) |
| The two paths separate after `/gazebo/reset_simulation` | By the code, the reset clears the EKF's pose, but not the wheel odometry's. In a recorded run, the wheel odometry also paused after the reset | Stop the launch file and start it again. [Limits](#limits) explains the reset |

Both paths also drift in the `odom` frame. That is normal for an odometry. During navigation on a map, [amcl](http://wiki.ros.org/amcl), the node that estimates the robot's pose on a known map, makes up for the drift. It adjusts the transform `map → odom`, where `map` is the frame of the map. The two paths in `odom` can still drift.

#### Does the EKF get the IMU's samples?

The samples go from the IMU through the validator to the filter. The checks follow this way and narrow down where the samples stop:

1. **Both nodes are registered:** `rosnode list` shows `/diffbot/imu_validator` and `/diffbot/ekf_localization`. If both are missing, check that the command that started the robot or the simulation has `ekf:=true`, which starts both. `diffbot_hw.launch` starts neither.
2. **The IMU publishes:** `rostopic hz` with the topic [`/diffbot/imu/data_raw`](#how-it-fits-together) prints about 50 Hz. If nothing arrives in the simulation, check that Gazebo isn't paused. On the robot, check the connection to the Teensy. `rostopic info /diffbot/imu/data_raw` shows which node publishes.
3. **The validator forwards the samples:** `rostopic hz` with the topic [`/diffbot/imu/data_validated`](#the-imu-sample-validator) also prints about 50 Hz. If not, look for the validator's entry in `rostopic echo /diagnostics`. The validator reports once per second of ROS time:

    - **The count of a reason rises from report to report:** the validator drops samples for [that reason](#the-validators-diagnostics).
    - **New reports arrive, but no such count rises:** the validator recorded no new rejection between the reports. The samples may arrive too slowly or not at all, which check 2 shows.
    - **No new report arrives:** check that the validator still runs and that the ROS time advances. In the simulation, the ROS time stands still while Gazebo is paused.

4. **The EKF is subscribed, and the transform exists:** `rostopic info /diffbot/imu/data_validated` lists `/diffbot/ekf_localization` under Subscribers, and `rosrun tf tf_echo base_footprint imu_link` prints a translation and a rotation. If the transform is missing, the EKF can't use the samples. [On the real robot](#on-the-real-robot) says which launch file starts `robot_state_publisher`, the node that publishes the robot's joint transforms.

The checks look at the route with tools of their own. Even when all four pass, they don't prove that the EKF receives the samples and uses them.

## The robot's pose in the `odom` frame

The odometry uses two **frames**, which are coordinate systems with a name. <a id="where-the-odom-frame-sits"></a>The figure shows where they sit on the floor, seen from above. It is the scene of the first figure on this page, with the names that ROS uses:

- **The [`odom`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L19) frame:** holds the pose, the position $x$, $y$ and the heading $\theta$. The frame stays at one place. After a fresh start, its origin is where the robot stood when the odometry started.
- **The robot's own frame, [`base_footprint`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L20):** holds the velocity, the forward speed $v_x$ and the yaw rate $\omega_z$, the angular velocity about the upward axis. The frame moves with the robot. Its origin lies on the floor below the middle of the wheel axle. Its x axis points forward and its y axis to the left, as [REP 103's axis orientation](https://www.ros.org/reps/rep-0103.html#axis-orientation) says for a robot's body.

The position $x$, $y$ says where `base_footprint` lies along the two axes of `odom`. The heading $\theta$ is the angle from the x axis of `odom` to the robot's forward direction. A **transform** gives the position and the orientation of one frame relative to another. The transform [`odom → base_footprint`](#the-two-outputs) holds this pose.

--8<-- "includes/localization-odom-frame.html"

[REP 105's `odom` frame](https://www.ros.org/reps/rep-0105.html#odom) is ROS's convention for such a frame: the robot's pose in the `odom` frame changes smoothly, without jumps, but drifts over time. The `odom` frame itself is fixed in the world. What drifts is the estimate: the odometry's small errors add up, so the estimated pose moves away from the robot's true pose. During navigation on a map, [amcl](http://wiki.ros.org/amcl), the node that estimates the robot's pose on a known map, adjusts the transform [`map → odom`](https://www.ros.org/reps/rep-0105.html#relationship-between-frames) to make up for this error. [`map`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L18) is the frame of that map. The EKF alone doesn't publish `map → odom`. REP 105's section on the [relationship between the frames](https://www.ros.org/reps/rep-0105.html#relationship-between-frames) has a diagram of how the frames `map` and `odom` and the robot's base frame are attached to each other.

The EKF gets two yaw rates, one from the wheels and one from the gyroscope. A [variance](../../theory/preliminaries/noise-and-covariance.md#the-variance-and-the-standard-deviation) $\sigma^2$ measures how far the readings spread around the expected reading. The filter gives the gyroscope more weight because its yaw-rate variance is smaller than the wheels'. The gyroscope's yaw rate is written $\tilde\omega_z$. The tilde marks an IMU reading, as [The noise of one value](../../theory/preliminaries/noise-and-covariance.md#the-noise-of-one-value) explains.

The EKF is a node of the [`robot_localization`](http://docs.ros.org/en/noetic/api/robot_localization/html/index.html) package. With [`ekf:=true`](#what-the-launch-files-do-with-ekf), it runs and publishes its estimate in two forms, which navigation and RViz use:

- on the topic `/diffbot/odometry/filtered`
- as the transform `odom → base_footprint` on the topic `/tf`

??? info "Reading the code on this page"
    - The excerpts on this page show fixed revisions: robot_localization 2.7.7, [ros_controllers](https://github.com/ros-controls/ros_controllers/tree/0.22.0) 0.22.0, [gazebo_ros_pkgs](https://github.com/ros-simulation/gazebo_ros_pkgs/tree/2.9.3) 2.9.3, the navigation stack 1.17.3, ROS's [common_msgs](https://github.com/ros/common_msgs/tree/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb) at one commit, and the diffbot repository at the commit of the change that each example describes. The line numbers are those of the original files.
    - The link in the sentence before an excerpt opens that revision and those lines on GitHub.
    - Where a section names a function, a class, a member or a setting of the code, the name links to its line at that revision or to the section of this page that shows it, or the section shows the name in an excerpt. A file name links to the file at a fixed revision, for the diffbot repository at the commit that the example uses.

## What goes in and what comes out

Measurements go into the filter, and an estimate of the robot's motion comes out. Three terms and their symbols describe this. The figures and the formulas on this page use them:

- **The state $\mathbf{x}$:** the values that describe the robot's motion, such as its position, its heading and its velocities. These are the values that the filter is to find out. [The filter's state](#the-filters-state) lists all 15.
- **A measurement $\mathbf{z}$:** the values that one message of a sensor delivers. The index names the sensor: $\mathbf{z}_\text{wheels}$ is a measurement of the wheel odometry, and $\mathbf{z}_\text{IMU}$ is a measurement of the IMU.
- **The estimate $\hat{\mathbf{x}}$:** the filter can't know the true state $\mathbf{x}$. From the measurements, the filter computes its best guess of the state. The hat over the letter marks an estimated value.

A bold letter is a vector: the letter stands for several values at once.

<!-- TODO(theory): link the Robotics Theory page on the Kalman filter from the list above once that page exists, for example theory/state-estimation/gaussian-filters.md with a section on this notation -->

<a id="the-loop"></a>The figure shows the way of the values as a loop, in two variants. The tab **Real robot** shows the loop on the robot. The motor-command path in this tab shows Remo. Its Teensy commands the Adafruit FeatherWing over I2C. DiffBot's motor driver is wired to the Raspberry Pi instead, [through the Grove I2C hub](../../power-supply.md#diffbot-four-alkaline-cells-and-the-grove-i2c-motor-driver). The node for that path, `motor_driver.py` of the separate `grove_motor_driver` package, is commented out as deprecated in [`minimal.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/minimal.launch#L25-L28), so the launch files at the pinned commit start no node that sends motor commands to it. The tab **Simulation** shows the same loop with Gazebo in the place of the robot's hardware. From the drive controller and the IMU sample validator on, both tabs show the same parts and topics at the same places. The topics' names in the figure leave out their namespace `/diffbot`, so `imu/data_raw` stands for the topic `/diffbot/imu/data_raw`.

Read the figure from the robot at the top down to the filter and to RViz, and then along the dashed arrows back up to the robot:

1. **The sensors:** a blue dot marks where the wheels' angles come from, and an orange square marks the IMU. $v_x$ and $\omega_z$ at the robot show the directions of the forward speed and of the yaw rate.
2. **The way to the filter:** on the real robot, the firmware on the Teensy reads both sensors. In the simulation, Gazebo computes the wheel joints' angles and the IMU sensor's values, and two Gazebo plugins pass them on. A plugin is code that Gazebo loads and runs as a part of itself. The drive controller turns the wheel angles into the wheel odometry, the measurement $\mathbf{z}_\text{wheels}$. The IMU sample validator forwards the IMU's valid samples, the measurement $\mathbf{z}_\text{IMU}$. The label at an arrow names the topic that carries the values.
3. **The filter:** the EKF fuses both measurements into its estimate $\hat{\mathbf{x}}$.
4. **The two outputs:** the EKF publishes the pose and the velocities of its estimate on a topic, and the pose as a transform. Both arrows end in a sketch of RViz with `odom` as its [Fixed Frame](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/visualization_manager.cpp#L176). RViz can show the same two outputs for the real robot and for the simulation. RViz's RobotModel display places the robot where the transform puts it, and an Odometry display keeps arrows at poses of the topic's messages. The dashed line of the transform, the letters at the axes and the heading angle $\theta$ are added in the sketch to explain the pose. RViz doesn't draw them. The sketch shows the same pose as [the figure of the `odom` frame](#where-the-odom-frame-sits).
5. **The way back to the wheels:** the dashed gray arrows show the way of the velocity commands. A velocity command says how fast the robot is to drive forward and how fast the robot is to turn: the target forward speed $v_x^*$ and the target yaw rate $\omega_z^*$. The star marks a target value. A command comes from a teleop node, with which a person steers the robot, or from the planner in `move_base`, the node that computes the commands that lead the robot to a navigation goal. The planner reads the EKF's two outputs, which the thin green arrow at the figure's right edge shows. The drive controller turns each command into two target wheel speeds, the angular velocities $\omega_\text{l}^*$ for the left wheel and $\omega_\text{r}^*$ for the right wheel. On the real robot, the firmware on the Teensy drives the motors so that the wheels reach these speeds. In the simulation, the Gazebo plugin [`gazebo_ros_control`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control) applies a torque $\tau$ to each wheel joint. A torque is the turning effect of a force about an axis, here the joint's axis. The robot moves, the sensors measure the motion, and the loop starts again.

--8<-- "includes/localization-loop.html"

[How it fits together](#how-it-fits-together) goes through the nodes and the topics of the figure one by one.

The formulas below write the two measurements and the published estimate as vectors, with the symbols of the figure and of [the filter's state](#the-filters-state). The position $x$, $y$ is in m, the heading $\theta$ in rad, the speeds $v_x$, $v_y$ in m/s and the yaw rate $\omega_z$ in rad/s. The entries name the quantities in order. Each $\mathbf z$ contains values from its named input, and $\hat{\mathbf x}$ contains the filter's estimates.

The wheel odometry's measurement is the three velocities that the filter fuses from one odometry message:

$$
\mathbf{z}_\text{wheels} = (\,v_x,\ v_y,\ \omega_z\,)
$$

The IMU's measurement is the yaw rate of one validated sample:

$$
\mathbf{z}_\text{IMU} = (\,\tilde\omega_z\,)
$$

The topic carries the estimated pose in the `odom` frame and the estimated velocities in the frame `base_footprint`. With [`two_d_mode`](#what-two_d_mode-does), the height, roll, pitch and their velocities stay at 0. The message stores the estimated heading as a [yaw-only quaternion](../../theory/preliminaries/quaternions.md#the-yaw-alone). The six values that can differ from 0 form this vector:

$$
\hat{\mathbf{x}}_\text{published} = (\,x,\ y,\ \theta,\ v_x,\ v_y,\ \omega_z\,)
$$

The list says more about each part:

- **In, on DiffBot and Remo:** two measurements. The wheel odometry gives the forward speed $v_x$ and the yaw rate $\omega_z$ that the drive controller computes from the wheel encoders, and the sideways speed $v_y$, which the controller sets to 0 for a differential drive. The IMU gives the yaw rate $\tilde\omega_z$ that its gyroscope reports. [Why these values and no others](#why-these-values-and-no-others) says why the filter takes these values.
- **In, possible but not fed here:** robot_localization can fuse any number of inputs of four kinds, which are odometry, poses, velocities and IMUs. robot_localization's page on [preparing the sensor data](http://docs.ros.org/en/noetic/api/robot_localization/html/preparing_sensor_data.html) says what each kind of message has to contain. Examples of such inputs are a GPS position $x$, $y$, a pose $x$, $y$, $\theta$ from a camera, a second IMU, and more odometry, for example visual odometry. A GPS position needs a conversion first, which robot_localization's page on [integrating GPS data](http://docs.ros.org/en/noetic/api/robot_localization/html/integrating_gps.html) describes with the node `navsat_transform_node`. On DiffBot and Remo, the filter gets none of these.
- **The estimate:** robot_localization's state has 15 values. They are the position $x$, $y$, $z$, the orientation as roll, pitch and the heading $\theta$, the linear velocity $v_x$, $v_y$, $v_z$, the angular velocity $\omega_x$, $\omega_y$, $\omega_z$ and the linear acceleration $a_x$, $a_y$, $a_z$. [`two_d_mode`](#what-two_d_mode-does) keeps the height $z$, roll, pitch, their velocities $v_z$, $\omega_x$, $\omega_y$ and the vertical acceleration $a_z$ at 0, for a robot on a flat floor. Of what remains, the topic's message carries $x$, $y$, $\theta$, $v_x$, $v_y$ and $\omega_z$. The accelerations $a_x$ and $a_y$ stay inside the filter.
- **Out:** the filter publishes its estimate in two forms, because ROS nodes get a robot's motion in two ways. [The two outputs](#the-two-outputs) explains both forms and names the nodes that read each.

### The two outputs

- **The topic `/diffbot/odometry/filtered`:** carries the pose and the velocities of the filter's estimate, with their [covariances](../../theory/preliminaries/noise-and-covariance.md#the-covariance-matrix-and-its-ellipse), as a [`nav_msgs/Odometry`](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/Odometry.html) message. The message has the pose $x$, $y$, $\theta$ in the `odom` frame and the velocities $v_x$, $v_y$, $\omega_z$ in the robot's frame `base_footprint`. The message has no field for the accelerations of the filter's state. A node that needs the velocities or the uncertainty subscribes to this topic.
- **The transform `odom → base_footprint` on the topic `/tf`:** carries only the pose, as a translation and a rotation. A transform has no velocity and no covariance. TF, ROS's transform library, joins this transform with the robot's other transforms. So a node can ask TF where any frame of the robot is in the `odom` frame, without knowing which node estimated the pose.

The two forms hold the same pose. Each time the filter publishes, the filter builds the odometry message `filteredPosition` from its state and copies the message's pose into the transform `worldBaseLinkTransMsg_`, as [lines 1955–1965 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L1955-L1965) in robot_localization 2.7.7 show:

??? quote "ros_filter.cpp, lines 1955–1965: the transform is a copy of the message's pose"
    ```cpp linenums="1955"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:1955:1965"
    ```

The ROS navigation stack needs the odometry in both forms. With `ekf:=true`, the EKF supplies both. Two sources say what is needed:

- **The transform:** REP 105 says in its section on [frame authorities](https://www.ros.org/reps/rep-0105.html#frame-authorities) that one of the odometry sources computes and broadcasts the transform from `odom` to the robot's base frame. So only one node may publish this transform, here the EKF.
- **Both:** the navigation stack's guide on [setting up a robot](http://wiki.ros.org/navigation/Tutorials/RobotSetup#Odometry_Information_.28odometry_source.29) says that the navigation stack requires the odometry both through TF and as a `nav_msgs/Odometry` message.

The following nodes read the two outputs when `ekf:=true`:

- **The topic:** the local planner that `move_base` and Move Base Flex load, by default [`DWAPlannerROS`](https://github.com/ros-planning/navigation/blob/1.17.3/dwa_local_planner/include/dwa_local_planner/dwa_planner_ros.h#L66), reads the robot's current velocities from the topic `/diffbot/odometry/filtered`: $v_x$, $v_y$ and $\omega_z$, the message's fields `twist.twist.linear.x`, `twist.twist.linear.y` and `twist.twist.angular.z`. [The planners' odometry topic](#the-planners-odometry-topic) shows the launch files' lines that select this topic. RViz can show the topic's poses with an Odometry display, as in [Comparing the two odometries](#comparing-the-two-odometries).
- **The transform:** everything that asks TF where the robot is. RViz places the robot in its view with the transform. amcl, which localizes the robot on a map, asks TF for the robot's pose in the `odom` frame. The planners' costmaps ask TF for the robot's pose in their own frames, the local costmap in `odom` and the global costmap in `map`. Each of these requests passes through the transform `odom → base_footprint`.

The planner's subscriber is the function [`odomCallback()`](https://github.com/ros-planning/navigation/blob/1.17.3/base_local_planner/src/odometry_helper_ros.cpp#L48) of the class [`OdometryHelperRos`](https://github.com/ros-planning/navigation/blob/1.17.3/base_local_planner/include/base_local_planner/odometry_helper_ros.h#L48), which copies the three velocities and [`child_frame_id`](#the-messages-and-their-fields) from each message, as [lines 48–59 of `odometry_helper_ros.cpp`](https://github.com/ros-planning/navigation/blob/1.17.3/base_local_planner/src/odometry_helper_ros.cpp#L48-L59) in the navigation stack 1.17.3 show:

??? quote "odometry_helper_ros.cpp, lines 48–59: the velocities that the local planner reads"
    ```cpp linenums="48"
    --8<-- "https://raw.githubusercontent.com/ros-planning/navigation/1.17.3/base_local_planner/src/odometry_helper_ros.cpp:48:59"
    ```

## How it fits together

This section goes through the nodes and the topics of [the loop figure](#the-loop), in the figure's order, and says where the real robot and the simulation differ. On the way to the filter, the data takes two branches that meet at the EKF. The wheels' angles pass the drive controller, step 2 of the list. The IMU's samples pass the IMU sample validator, step 3. The sensors', the odometry's and the commands' topics are in the [`/diffbot`](#the-loop) namespace. The transform is published on the global topic [`/tf`](#the-two-outputs).

1. **The source of the sensors' values:** the real robot and the simulation differ here.

    - **Real robot:** the firmware on the Teensy reads the wheel encoders and the BNO055. [rosserial](../../processing_units/teensy-mcu.md#other-boards-such-as-an-arduino), the connection between the Teensy and the robot's single-board computer (SBC), turns what the firmware sends into ROS topics. The firmware publishes the wheels' angles and the wheels' angular velocities $\omega_\text{l}$ and $\omega_\text{r}$, in rad/s, on the topic [`/diffbot/measured_joint_states`](../../development/simulation-test.md#on-the-real-robot). The firmware publishes the IMU's samples on the topic [`/diffbot/imu/data_raw`](driver-bno055.md#what-the-firmware-publishes) at 50 Hz, as [IMU: Bosch BNO055](driver-bno055.md) explains.
    - **Simulation:** Gazebo computes the wheel joints' angles and the IMU sensor's values. The Gazebo plugin [`gazebo_ros_control`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control) reads the wheel joints' angles inside Gazebo, without a topic. The IMU sensor's plugin publishes the topic [`/diffbot/imu/gazebo`](simulation/measurement-to-message.md#the-header-and-publishing), and the small adapter [`imu_raw_adapter.py`](simulation/measurement-to-message.md#part-3-the-adapter) republishes its samples on the topic `/diffbot/imu/data_raw`, as [IMU: Simulation](simulation/index.md) explains.

2. **The wheels' branch, the drive controller:** [`mobile_base_controller`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml#L23), a [diff_drive_controller](http://wiki.ros.org/diff_drive_controller), computes the wheel odometry from the wheels' angles and publishes the wheel odometry on the topic [`/diffbot/mobile_base_controller/odom`](#what-goes-in-and-what-comes-out). On the real robot, the drive controller runs in the node [`diffbot_base`](../diffbot_base/low-level.md#ros-control-high-level-hardware-interface-for-a-differential-drive-robot), whose hardware interface takes the wheels' angles from the topic `/diffbot/measured_joint_states`. In the simulation, the drive controller runs inside Gazebo, in `gazebo_ros_control`. With the EKF on, the drive controller doesn't publish the transform [`odom → base_footprint`](#what-the-launch-files-do-with-ekf). Two nodes that publish the same transform would make the robot's pose jump between their two estimates.
3. **The IMU's branch, the IMU sample validator:** the node [`imu_validator.py`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py) subscribes to the topic `/diffbot/imu/data_raw`. The validator checks each sample against what this EKF configuration needs and forwards the valid samples on the topic [`/diffbot/imu/data_validated`](#the-imu-sample-validator), with their stamps and values unchanged. [The IMU sample validator](#the-imu-sample-validator) lists its checks.
4. **The EKF:** the node [`/diffbot/ekf_localization`](#which-launch-file-starts-what) subscribes to the wheel odometry on the topic `/diffbot/mobile_base_controller/odom` and to the validated samples on the topic `/diffbot/imu/data_validated`. The EKF fuses the two. The EKF publishes the filtered odometry on the topic `/diffbot/odometry/filtered` and the transform `odom → base_footprint` on the topic `/tf`.
5. **The readers of the two outputs:** RViz can show both outputs, as in the figure's sketch, for the real robot and for the simulation alike. To see the poses in RViz, first set the Fixed Frame to `odom`, because the navigation's RViz configuration starts with `map`. For the EKF's path alone, follow step 3 of [Try it in the simulation](#try-it-in-the-simulation), and apply the settings and checks of steps 5 and 6 to that display. To compare both paths, follow steps 3 to 6. The steps are the same for the real robot. The planner in [`move_base`](#the-planners-odometry-topic) or in Move Base Flex reads both outputs too. [The two outputs](#the-two-outputs) names every node that reads them.
6. **The velocity commands:** a node that wants the robot to move publishes [`geometry_msgs/Twist`](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html) messages on the topic [`/diffbot/mobile_base_controller/cmd_vel`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L356). The drive controller subscribes to this topic and uses two values of a command: [`linear.x`](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html), the target forward speed $v_x^*$ in m/s, and `angular.z`, the target yaw rate $\omega_z^*$ in rad/s. The launch files of the diffbot repository start three kinds of nodes that publish commands:

    - **A teleop node for the keyboard:** [`keyboard_teleop.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/keyboard_teleop.launch) starts [`teleop_twist_keyboard`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/README.md#L19-L44), which turns key presses into commands.
    - **A teleop window:** in the simulation, [`diffbot_control.launch`]({{ ekf_src_url }}/diffbot_control/launch/diffbot_control.launch) starts [`rqt_robot_steering`](https://github.com/ros-visualization/rqt_robot_steering/blob/0.5.14/src/rqt_robot_steering/robot_steering.py#L69-L72), a window with sliders to drive the robot.
    - **The planner:** `move_base` and Move Base Flex compute the commands that lead the robot to a goal. With `ekf:=true`, the planner reads the EKF's two outputs, so the EKF's estimate is part of the loop. [The planners' odometry topic](#the-planners-odometry-topic) shows the lines that connect the planner to both topics.

    The EKF doesn't read the velocity commands. [robot_localization](https://docs.ros.org/en/noetic/api/robot_localization/html/index.html) can use the commands in its prediction with the setting [`use_control`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L924), whose default is `false`, as robot_localization's [description of `use_control`](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#use-control) says. [`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) doesn't set `use_control`, so the figure has no arrow from the commands to the EKF.

7. **The way back to the wheels:** the drive controller first limits the command's velocities and accelerations to the limits in [`diffbot_control.yaml`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml). From the limited command, the drive controller computes two target wheel speeds in rad/s, the angular velocities $\omega_\text{l}^*$ for the left wheel and $\omega_\text{r}^*$ for the right wheel:

    $$
    \omega_\text{l}^* = \frac{v_x^* - \omega_z^* \, b_c / 2}{r}, \qquad \omega_\text{r}^* = \frac{v_x^* + \omega_z^* \, b_c / 2}{r}
    $$

    $b_c$ is the configured wheel separation and $r$ is the wheel radius, both in m. The controller also uses $b_c$ for the wheel odometry. The real robot and the simulation differ in what happens to the two targets.

    - **Real robot:** the hardware interface in the node `diffbot_base` publishes the two targets on the topic `/diffbot/wheel_cmd_velocities`. The firmware on the Teensy receives them through rosserial. On Remo, for each motor, a [proportional–integral–derivative (PID) controller](../diffbot_base/pid.md) in the firmware compares the wheel's target with the wheel's angular velocity that the encoder measures, $\omega_\text{l}$ or $\omega_\text{r}$, and sets the motor driver's output for this motor. [Low-Level PID Approach](../diffbot_base/low-level.md) explains the firmware.
    - **Simulation:** `gazebo_ros_control` gets the two targets inside Gazebo, without a topic. For each wheel joint, a PID controller of `gazebo_ros_control` compares the target with the joint's angular velocity and applies a torque $\tau$ in N m to the joint. [Turning a wheel-speed command into torque](../../theory/modeling-control/wheel-dynamics-simulation.md#turning-a-wheel-speed-command-into-torque) explains this PID controller. The controller's gains are in the robot's [`pid.yaml`]({{ ekf_src_url }}/diffbot_control/launch/diffbot_control.launch#L24-L25), for Remo [`diffbot_control/config/remo/pid.yaml`]({{ ekf_src_url }}/diffbot_control/config/remo/pid.yaml).

    The wheels turn, the robot moves, and the sensors of step 1 measure the motion.

The collapsed box shows the code of step 7, from a velocity command to the wheels.

??? quote "The way back in the code: from a velocity command to the wheels"
    The table lists the quantities of step 7 with their names in the code of the four excerpts:

    | Symbol | Unit | Quantity | Names in the code |
    |:--|:--|:--|:--|
    | $v_x^*$ | m/s | target forward speed, after the limits | [`curr_cmd.lin`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L476-L477) |
    | $\omega_z^*$ | rad/s | target yaw rate, after the limits | `curr_cmd.ang` |
    | $b_c$ | m | configured wheel separation | [`ws`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L397) |
    | $r$ | m | wheel radius | [`lwr`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L398) for the left wheel, [`rwr`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L399) for the right wheel |
    | $\omega_\text{l}^*$, $\omega_\text{r}^*$ | rad/s | target wheel speeds | [`vel_left`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L492) and [`vel_right`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L493), [`joint_velocity_commands_`]({{ ekf_src_url }}/diffbot_base/include/diffbot_base/diffbot_hw_interface.h#L195), [`wheel_cmd_velocity_left_`]({{ ekf_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L317) and [`wheel_cmd_velocity_right_`]({{ ekf_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L318), [`joint_velocity_command_`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/default_robot_hw_sim.cpp#L375) |
    | $\omega_\text{l}$, $\omega_\text{r}$ | rad/s | measured wheel speeds | [`angular_velocity_`]({{ ekf_src_url }}/diffbot_firmware/lib/encoder/encoder_diffbot.h#L18) of [`joint_state_left_`]({{ ekf_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L300) and `joint_state_right_`, `joint_velocity_` |
    | $\tau$ | N m | torque on a wheel joint | [`effort`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/default_robot_hw_sim.cpp#L377-L379) |

    The drive controller's function [`update()`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L391) computes `vel_left` and `vel_right`, the two target wheel speeds, from `curr_cmd.lin` and `curr_cmd.ang`, the limited command, the wheel separation `ws` and the wheel radii `lwr` and `rwr`. [`setCommand()`](https://github.com/ros-controls/ros_control/blob/0.20.0/hardware_interface/include/hardware_interface/joint_command_interface.h#L60) hands each target to the hardware interface, as [lines 491–500 of `diff_drive_controller.cpp`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L491-L500) in [ros_controllers](https://github.com/ros-controls/ros_controllers/tree/0.22.0) 0.22.0 show:

    ```cpp linenums="491"
    --8<-- "https://raw.githubusercontent.com/ros-controls/ros_controllers/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp:491:500"
    ```

    On the real robot, the control loop of the node `diffbot_base` calls the hardware interface's function [`DiffBotHWInterface::write()`]({{ ekf_src_url }}/diffbot_base/src/diffbot_hw_interface.cpp#L163) after each `update()` of the drive controller. `write()` first scales the left target by [`(gain_ - trim_) / motor_constant_`]({{ ekf_src_url }}/diffbot_base/src/diffbot_hw_interface.cpp#L171) and the right target by [`(gain_ + trim_) / motor_constant_`]({{ ekf_src_url }}/diffbot_base/src/diffbot_hw_interface.cpp#L170). Both factors are 1 with the settings [`gain`]({{ ekf_src_url }}/diffbot_base/config/base.yaml#L6), [`trim`]({{ ekf_src_url }}/diffbot_base/config/base.yaml#L7) and [`motor_constant`]({{ ekf_src_url }}/diffbot_base/config/base.yaml#L8) in [`base.yaml`]({{ ekf_src_url }}/diffbot_base/config/base.yaml). `write()` then copies the two targets from `joint_velocity_commands_` into the message [`wheel_cmd_msg`]({{ ekf_src_url }}/diffbot_base/src/diffbot_hw_interface.cpp#L179-L186) and publishes the message, as [lines 169–186 of `diffbot_hw_interface.cpp`]({{ ekf_src_url }}/diffbot_base/src/diffbot_hw_interface.cpp#L169-L186) show:

    ```cpp linenums="169"
    --8<-- "{{ ekf_src_raw }}/diffbot_base/src/diffbot_hw_interface.cpp:169:186"
    ```

    In the firmware, the function [`WheelControl::step()`]({{ ekf_src_url }}/diffbot_firmware/lib/wheel_control/wheel_control.h#L86) calls [`BaseController::read()`]({{ ekf_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L447) on each control step. `WheelControl::step()` then calls [`BaseController::write()`]({{ ekf_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L470), unless the last command is older than the command timeout. `BaseController::write()` computes the two motor outputs [`motor_cmd_left_`]({{ ekf_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L484) and [`motor_cmd_right_`]({{ ekf_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L485) with the PID controllers [`motor_pid_left_`]({{ ekf_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L325) and [`motor_pid_right_`]({{ ekf_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L326). Each PID controller gets its wheel's target, `wheel_cmd_velocity_left_` or `wheel_cmd_velocity_right_`, and the wheel's measured `angular_velocity_`. [`setSpeed()`]({{ ekf_src_url }}/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.cpp#L16-L36) passes each output to the motor driver, as [lines 484–488 of `base_controller.h`]({{ ekf_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L484-L488) show:

    ```cpp linenums="484"
    --8<-- "{{ ekf_src_raw }}/diffbot_firmware/lib/base_controller/base_controller.h:484:488"
    ```

    In the simulation, the update callback of `gazebo_ros_control`, [`GazeboRosControlPlugin::Update()`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/gazebo_ros_control_plugin.cpp#L211), calls [`DefaultRobotHWSim::readSim()`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/default_robot_hw_sim.cpp#L261), then the controllers' `update()` and then [`DefaultRobotHWSim::writeSim()`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/default_robot_hw_sim.cpp#L285). `writeSim()` computes the [`error`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/default_robot_hw_sim.cpp#L371-L375) between the target `joint_velocity_command_` and the joint's velocity `joint_velocity_`. The PID controller [`pid_controllers_`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/default_robot_hw_sim.cpp#L377) turns the error into the torque `effort`, which [`clamp()`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/default_robot_hw_sim.cpp#L49) keeps within the joint's effort limit. [`SetForce()`](https://github.com/gazebosim/gazebo-classic/blob/gazebo11_11.14.0/gazebo/physics/Joint.hh#L283) applies the torque to Gazebo's joint, as [lines 370–380 of `default_robot_hw_sim.cpp`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/default_robot_hw_sim.cpp#L370-L380) in [gazebo_ros_pkgs](https://github.com/ros-simulation/gazebo_ros_pkgs/tree/2.9.3) 2.9.3 show:

    ```cpp linenums="370"
    --8<-- "https://raw.githubusercontent.com/ros-simulation/gazebo_ros_pkgs/2.9.3/gazebo_ros_control/src/default_robot_hw_sim.cpp:370:380"
    ```

[`ekf.launch`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch) in [`diffbot_control`](../../diffbot_control.md) starts the validator and the EKF, for the robot and the simulation alike.

## Which launch file starts what

A `roslaunch` command names one launch file. roslaunch reads that file and every file that it includes with the [`<include>` tag](http://wiki.ros.org/roslaunch/XML/include), directly or through another included file. roslaunch starts the nodes that these files declare. A node is a running ROS program. A file can pass arguments such as [`ekf`](#what-the-launch-files-do-with-ekf) to a file that it includes. Starting an included file on its own doesn't read the file that includes it.

The two figures show which launch file includes which, and which file declares which node, one figure for the real robot and one for the simulation. The figures show only the launch files and the nodes that matter for the EKF. The same command reads more files and starts more nodes, and the text below each figure names them. The figures don't show the order in which the nodes start.

Read the figures as follows:

- **The pill-shaped box:** your command.
- **A rectangle:** a launch file, written as its package and its file name.
- **A rounded rectangle:** the node or the two nodes that a file starts.
- **A thick arrow:** an include that passes `ekf` to the included file.
- **The node with the thick orange border:** `robot_state_publisher`, which the EKF needs.
- **The badge above a figure:** says whether the figure is for the real robot or for the simulation.

### On the real robot

When you start the bringup yourself, you start one of the two bringup files. This command is for Remo. For DiffBot, use `model:=diffbot`:

```console
roslaunch diffbot_bringup bringup.launch model:=remo ekf:=true
```

!!! note "With the robot container"
    In the [robot container](../../processing_units/robot-container/usage.md), Docker Compose starts [`bringup.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/bringup.launch) for you, without [`ekf`](#what-the-launch-files-do-with-ekf), as the `bringup` service's command in [`compose.yaml`]({{ ekf_src_url }}/.docker/robot/compose.yaml) says. So `robot_state_publisher` runs there and the EKF is off. The container's settings have no switch for the EKF. The issue [Robot container: a setting that starts the bringup with the EKF (diffbot#202)](https://github.com/ros-mobile-robots/diffbot/issues/202) asks for such a setting. Don't start a second bringup by hand next to the container's.

The figure shows which files this command reads on the real robot, [`bringup.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/bringup.launch), [`minimal.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/minimal.launch), [`diffbot_base/launch/diffbot.launch`]({{ ekf_src_url }}/diffbot_base/launch/diffbot.launch) and [`ekf.launch`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch), and which nodes they start:

<p class="lv-badge-line"><span class="lv-badge">Real robot</span></p>

```mermaid
graph TB
  COMMAND([your roslaunch command<br/>with ekf:=true])
  BRINGUP[diffbot_bringup:<br/>bringup.launch]
  MINIMAL[diffbot_bringup:<br/>minimal.launch]
  BASE[diffbot_base:<br/>diffbot.launch]
  EKF_LAUNCH[diffbot_control:<br/>ekf.launch]
  STATE_PUBLISHER(robot_state_publisher)
  EKF_NODES(imu_validator and<br/>ekf_localization)
  COMMAND -->|reads| BRINGUP
  BRINGUP ==>|includes,<br/>passes ekf| MINIMAL
  BRINGUP -.->|starts| STATE_PUBLISHER
  MINIMAL ==>|includes,<br/>passes ekf| BASE
  BASE -->|includes<br/>if ekf is true| EKF_LAUNCH
  EKF_LAUNCH -.->|starts| EKF_NODES
  class STATE_PUBLISHER view;
```

This command also starts the following nodes, which the figure leaves out:

- **rosserial:** [`minimal.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/minimal.launch) also starts rosserial, the connection to the Teensy.
- **The hardware interface:** [`diffbot_base/launch/diffbot.launch`]({{ ekf_src_url }}/diffbot_base/launch/diffbot.launch) also starts the hardware interface `diffbot_base`, which runs the drive controller.
- **The lidar:** [`bringup_with_laser.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/bringup_with_laser.launch) does the same as [`bringup.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/bringup.launch) and also starts the lidar.

`minimal.launch` takes the `ekf` argument because the bringup files pass `ekf` through `minimal.launch`. Starting `minimal.launch` on its own with `ekf:=true` doesn't read the bringup file, so nothing starts `robot_state_publisher`. Without another publisher that provides the transform between `imu_link` and `base_footprint`, the EKF can't use the IMU's samples, and the EKF's estimate follows the wheels.

### In the simulation

For the simulation without navigation, choose one of two launch files. To simulate Remo without RViz, run [`diffbot_gazebo/launch/diffbot.launch`]({{ ekf_switch_src_url }}/diffbot_gazebo/launch/diffbot.launch) in the [dev container](../../development/dev-container.md#in-the-container) on your development PC.

```console
roslaunch diffbot_gazebo diffbot.launch model:=remo ekf:=true
```

Follow the thick arrow from `diffbot_gazebo/launch/diffbot.launch` to [`diffbot_control.launch`]({{ ekf_switch_src_url }}/diffbot_control/launch/diffbot_control.launch). With [`ekf:=true`](#what-the-launch-files-do-with-ekf), `diffbot_control.launch` includes [`ekf.launch`]({{ ekf_switch_src_url }}/diffbot_control/launch/ekf.launch), which starts the IMU sample validator and the EKF.

<p class="lv-badge-line"><span class="lv-badge">Simulation</span></p>

```mermaid
graph TB
  COMMAND([your roslaunch command<br/>with ekf:=true])
  SIMULATION[diffbot_gazebo:<br/>diffbot.launch]
  CONTROL[diffbot_control:<br/>diffbot_control.launch]
  EKF_LAUNCH[diffbot_control:<br/>ekf.launch]
  STATE_PUBLISHER(robot_state_publisher)
  EKF_NODES(imu_validator and<br/>ekf_localization)
  COMMAND -->|reads| SIMULATION
  SIMULATION ==>|includes,<br/>passes ekf| CONTROL
  CONTROL -->|includes<br/>if ekf is true| EKF_LAUNCH
  CONTROL -.->|starts| STATE_PUBLISHER
  EKF_LAUNCH -.->|starts| EKF_NODES
  class STATE_PUBLISHER view;
```

`diffbot_gazebo/launch/diffbot.launch` also includes [`diffbot_view.launch`]({{ ekf_switch_src_url }}/diffbot_gazebo/launch/diffbot_view.launch) directly. The diagram omits that branch. To start Gazebo, `diffbot_view.launch` includes [`empty_world.launch`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros/launch/empty_world.launch) from [gazebo_ros](https://github.com/ros-simulation/gazebo_ros_pkgs/tree/2.9.3/gazebo_ros). `diffbot_view.launch` also starts the adapter [`imu_raw_adapter.py`](simulation/measurement-to-message.md#part-3-the-adapter) and the node that puts the robot into Gazebo. Gazebo runs the drive controller.

To open RViz with the same simulation, use [diffbot `27d72a4` or another version that forwards `ekf`](#running-it). Run [`diffbot_control/launch/diffbot.launch`]({{ ekf_switch_src_url }}/diffbot_control/launch/diffbot.launch) instead.

```console
roslaunch diffbot_control diffbot.launch model:=remo ekf:=true
```

Only the first launch file in the figure changes. `diffbot_control/launch/diffbot.launch` includes the same two files, `diffbot_view.launch` and `diffbot_control.launch`, and passes `ekf` to `diffbot_control.launch`. RViz is the only extra node. [What RViz shows with the EKF](#what-rviz-shows-with-the-ekf) explains how RViz places the robot in the window.

### What the launch files do with `ekf`

The file at the end of the thick arrows uses the `ekf` value. On the real robot, that file is [`diffbot_base/launch/diffbot.launch`]({{ ekf_src_url }}/diffbot_base/launch/diffbot.launch), which declares the argument [`ekf`]({{ ekf_src_url }}/diffbot_base/launch/diffbot.launch#L9). In the simulation, that file is [`diffbot_control.launch`]({{ ekf_src_url }}/diffbot_control/launch/diffbot_control.launch), which declares [`ekf`]({{ ekf_src_url }}/diffbot_control/launch/diffbot_control.launch#L13). Each of these two launch files loads the drive controller's configuration and then does two things with its `ekf` value, in two lines. The excerpt shows the two lines, from [`diffbot_base/launch/diffbot.launch`, lines 45–46]({{ ekf_src_url }}/diffbot_base/launch/diffbot.launch#L45-L46). `diffbot_control.launch` has the same two lines:

```xml title="diffbot_base/launch/diffbot.launch: the two lines that use ekf" linenums="45"
--8<-- "{{ ekf_src_raw }}/diffbot_base/launch/diffbot.launch:45:46"
```

1. **Line 45 sets the drive controller's parameter [`enable_odom_tf`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L251):** the parameter says whether the drive controller publishes the transform `odom → base_footprint`. The line's value stands at the line's end: `$(eval not arg('ekf'))`, which turns the value of `ekf` around. So the line writes `false` with the EKF and `true` without the EKF. With the EKF, the EKF publishes the transform, and the drive controller must not.
2. **Line 46 includes [`ekf.launch`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch):** the file starts the validator and the EKF. The line includes the file only if `ekf` is true.

Line 45 writes the parameter in both cases, also the `true`, for this reason: a parameter stays on the ROS parameter server as long as the ROS master runs, also after the launch that wrote the parameter has ended. Suppose that the line wrote only the `false`, and only with the EKF. Then this sequence would go wrong:

1. You start the robot with `ekf:=true`. The line writes `enable_odom_tf: false`.
2. You stop this launch. The ROS master keeps running, for example because you started `roscore` on its own. The `false` stays on the parameter server.
3. You start the robot again, without the EKF. Nothing writes the parameter, so the drive controller reads the old `false` and doesn't publish the transform. No EKF runs either. Nothing publishes `odom → base_footprint`.

Because line 45 writes `true` without the EKF, every start sets the value that fits.

`robot_state_publisher`, the node with the thick orange border in the figures, publishes the transforms of the joints in the robot's URDF model. From these transforms, TF gets the transform between the IMU's frame `imu_link` and `base_footprint`. The EKF needs this transform to turn the IMU's yaw rate $\tilde\omega_z$ into the robot's frame.

<a id="the-robots-frames"></a>In the figure of the robots' frames, follow the arrows from `odom` to the IMU and the two drive wheels. Dotted arrows can change as the robot moves. Solid arrows are fixed:

--8<-- "includes/localization-frames.html"

- **`odom` → `base_footprint`:** the robot's pose, which changes as the robot moves. With `ekf:=true` the EKF publishes this transform on the topic `/tf`. Without the EKF the drive controller does.
- **`base_footprint` → `base_link` → `chassis_link` → `imu_link`:** three fixed joints. In both URDF models, `base_footprint` is on the floor directly below the midpoint of the drive axle. The origin of `base_link` lies directly above that point. `robot_state_publisher` publishes the three transforms once, on the topic `/tf_static`, in its function [`publishFixedTransforms()`](https://github.com/ros/robot_state_publisher/blob/1.15.3/src/robot_state_publisher.cpp#L145-L168).
- **`chassis_link` → the two drive wheels:** continuous joints, which turn with the wheels. `robot_state_publisher` computes their transforms from the wheels' angles on the topic `/diffbot/joint_states` and publishes them on `/tf`, in its function [`publishTransforms()`](https://github.com/ros/robot_state_publisher/blob/1.15.3/src/robot_state_publisher.cpp#L122-L142).

### The planners' odometry topic

The navigation launch files pass [`ekf`](#what-the-launch-files-do-with-ekf) on in the same way. [`diffbot_navigation/launch/diffbot.launch`]({{ ekf_src_url }}/diffbot_navigation/launch/diffbot.launch) includes `diffbot_gazebo`'s [`diffbot.launch`]({{ ekf_src_url }}/diffbot_gazebo/launch/diffbot.launch) and [`move_base.launch`]({{ ekf_src_url }}/diffbot_navigation/launch/move_base.launch) and passes `ekf` to both.

`move_base.launch` starts no EKF. The file uses its `ekf` argument to choose the odometry topic that the planner reads. Line 8 computes the default of the argument [`odom_topic`]({{ ekf_src_url }}/diffbot_navigation/launch/move_base.launch#L8) from `ekf`: `/diffbot/odometry/filtered` with the EKF, and the wheel odometry's topic `/diffbot/mobile_base_controller/odom` without the EKF. The excerpt shows the two arguments in lines 7 and 8, and above them the argument [`cmd_vel_topic`]({{ ekf_src_url }}/diffbot_navigation/launch/move_base.launch#L6) for the topic of the planner's velocity commands, from [`move_base.launch`, lines 6–8]({{ ekf_src_url }}/diffbot_navigation/launch/move_base.launch#L6-L8):

```xml title="move_base.launch: the odometry topic follows ekf" linenums="6"
--8<-- "{{ ekf_src_raw }}/diffbot_navigation/launch/move_base.launch:6:8"
```

The planner subscribes to a topic named `odom`. Line 28 remaps this name to the topic of `odom_topic`, as the excerpt of the node's two remappings shows, from [`move_base.launch`, lines 27–28]({{ ekf_src_url }}/diffbot_navigation/launch/move_base.launch#L27-L28):

```xml title="move_base.launch: the planner's odom is the chosen topic" linenums="27"
--8<-- "{{ ekf_src_raw }}/diffbot_navigation/launch/move_base.launch:27:28"
```

Line 27 connects the planner's output in the same way. The planner publishes its velocity commands on a topic named `cmd_vel`. Line 27 remaps this name to the topic of `cmd_vel_topic`, `/diffbot/mobile_base_controller/cmd_vel`, to which the drive controller subscribes. [The loop figure](#the-loop) shows both connections.

So with `ekf:=true`, the planner's velocities and the transform come from the same estimate. Two more files work in the same way:

- **Move Base Flex:** [`move_base.launch.xml`]({{ ekf_src_url }}/diffbot_mbf/launch/includes/move_base.launch.xml) has the same argument and the same remapping, as the collapsed box shows.
- **Navigation for the real robot:** [`diffbot_hw.launch`]({{ ekf_src_url }}/diffbot_navigation/launch/diffbot_hw.launch) starts no EKF. Its `ekf` argument only selects the odometry that the planner reads, for a robot whose bringup runs with `ekf:=true`.

??? quote "move_base.launch.xml: the same lines for Move Base Flex"
    The excerpt shows the three arguments, from [`move_base.launch.xml`, lines 5–7]({{ ekf_src_url }}/diffbot_mbf/launch/includes/move_base.launch.xml#L5-L7):

    ```xml linenums="5"
    --8<-- "{{ ekf_src_raw }}/diffbot_mbf/launch/includes/move_base.launch.xml:5:7"
    ```

    The next excerpt shows the two remappings, from [`move_base.launch.xml`, lines 28–29]({{ ekf_src_url }}/diffbot_mbf/launch/includes/move_base.launch.xml#L28-L29):

    ```xml linenums="28"
    --8<-- "{{ ekf_src_raw }}/diffbot_mbf/launch/includes/move_base.launch.xml:28:29"
    ```

## What RViz shows with the EKF

The [command for simulation with RViz and without navigation](#running-it) loads [`diffbot_control/rviz/diffbot.rviz`]({{ ekf_switch_src_url }}/diffbot_control/rviz/diffbot.rviz). In the global options, look for the [Fixed Frame](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/visualization_manager.cpp#L176), the frame in which RViz draws the scene. The excerpt from [`diffbot.rviz`, lines 212–216]({{ ekf_switch_src_url }}/diffbot_control/rviz/diffbot.rviz#L212-L216) shows the setting [`odom`](#where-the-odom-frame-sits).

```yaml title="diffbot.rviz: the Fixed Frame is odom" linenums="212"
--8<-- "{{ ekf_switch_src_raw }}/diffbot_control/rviz/diffbot.rviz:212:216"
```

The configuration has four displays:

- **[Grid](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/grid_display.h#L51):** a grid with cells of 1 m on the ground plane of the `odom` frame.
- **[RobotModel](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/robot_model_display.h#L62):** the robot's URDF model, which [`diffbot_view.launch`](#in-the-simulation) loads into the parameter [`/diffbot/robot_description`]({{ ekf_switch_src_url }}/diffbot_gazebo/launch/diffbot_view.launch#L35). RobotModel shows the visual shapes that describe the robot's appearance. By default it hides the simpler shapes Gazebo uses to detect collisions.
- **[TF](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/tf_display.h#L65):** the `odom` frame and the frames of the robot's links, as axes with their names.
- **[LaserScan](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/laser_scan_display.h#L48):** the lidar's scan from the topic [`/diffbot/scan`](../../diffbot_slam.md#launch-files).

With [`ekf:=true`](#what-the-launch-files-do-with-ekf), the EKF publishes the transform [`odom → base_footprint`](#the-two-outputs). RViz uses that transform to place the robot's frames and URDF model at the pose the EKF estimates. What the RobotModel display adds to the frames depends on the robot.

- **DiffBot:** the display draws DiffBot's body.
- **Remo:** the public [`remo_description`](../remo_description.md) repository has empty [STL files](../remo_description.md#stl-files) as placeholders. With those files, you see Remo's frames and the scan. The setting **[Collision Enabled](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/robot_model_display.cpp#L64)** adds a simplified body. To see the detailed body, install Remo's meshes, the 3D shapes stored in the STL files.

The configuration has no [Odometry](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.h#L61) display. [Try it in the simulation](#try-it-in-the-simulation) adds one for each odometry.

## Comparing the two odometries

To see what the filter does, compare the two odometries while the robot turns:

- **The wheel odometry:** the drive controller's estimate, on the topic [`/diffbot/mobile_base_controller/odom`](#how-it-fits-together).
- **The filtered odometry:** the EKF's estimate, on the topic [`/diffbot/odometry/filtered`](#the-two-outputs).

You can compare them in two ways:

- **In RViz:** set the [Fixed Frame](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/visualization_manager.cpp#L176) to [`odom`](#where-the-odom-frame-sits). Use one [Odometry display](#try-it-in-the-simulation) per topic and give the two displays different colors. The [source of RViz 1.14.26's Odometry display](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp) defines the defaults and the rule for adding an arrow.

    - **[Keep](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L63):** the number of arrows that the display keeps. The default is 100, and 0 keeps all arrows.
    - **[Position Tolerance](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L50) and [Angle Tolerance](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L56):** RViz draws an arrow at the first valid pose it can transform into the fixed frame. It compares the pose in each later message with the pose of the last message it accepted. RViz adds an arrow when the position has changed by at least the Position Tolerance or the orientation has turned by at least the Angle Tolerance. Otherwise it skips the message, with its arrow and its covariance. The defaults are 0.1 m and 0.1 rad. While the robot drives, a larger Position Tolerance can space the arrows more widely. While the robot turns in place and its reported position changes by less than the Position Tolerance, the Angle Tolerance decides when the next arrow appears.
    - **[Shape](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L68):** the default arrow is 1.3 m long, far longer than the robot. [Shaft Length](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L82) and [Head Length](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L91) set its length. [Shaft Radius](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L87) and [Head Radius](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L96) set its thickness.
    - **[Covariance](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L106):** the display also draws each pose's covariance by default, as a shape around each arrow. Switch this setting off to see the arrows alone. [The covariance ellipse in RViz](#the-covariance-ellipse-in-rviz) explains the shape and shows the EKF's ellipse during a drive.

- **In two terminals:** open two terminals side by side where the simulation or the robot's bringup runs. For the simulation, that is the [dev container](../../development/dev-container.md#in-the-container) on your development PC. For the robot, it is the robot's computer, or the container there that runs the bringup. Both terminals then reach the same ROS master, the program through which ROS nodes find each other. In one, run `rostopic echo /diffbot/mobile_base_controller/odom/twist/twist/angular/z` for the wheel estimate. In the other, run `rostopic echo /diffbot/odometry/filtered/twist/twist/angular/z` for the EKF estimate. Both print the yaw rate $\omega_z$ in rad/s as messages arrive. Turn the robot, and compare the values of the same turn.

The [picture of the wrong wheel separation](#what-the-ekf-changes) and the [picture of a healthy run](#a-healthy-run) show both displays after a drive.

### The covariance ellipse in RViz

An Odometry display also draws how unsure each pose is. Its setting Covariance has two parts. Position draws the [covariance ellipse](../../theory/preliminaries/noise-and-covariance.md#the-covariance-ellipse) of the position, which the Noise and Covariance page explains. Orientation draws the uncertainty of the orientation. For the position, RViz 1.14.26 draws this:

- **The shape:** an ellipsoid whose semi-axes lie along its principal axes and are one standard deviation long. The function [`computeShapeScaleAndOrientation3D()`](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/covariance_visual.cpp#L100-L137) calculates the lengths and the directions from the position's 3 × 3 covariance matrix.
- **[Scale](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/covariance_property.cpp#L68-L71):** this setting under Position multiplies the semi-axes. Its default 1 shows one standard deviation.
- **The flat shape:** RViz draws a flat ellipse of $x$ and $y$ only when three variances of the pose are all 0 or less: those of the height $z$, the roll and the pitch. The roll and the pitch are the rotations about the x and the y axis, as [Roll, pitch and yaw](../../theory/preliminaries/quaternions.md#roll-pitch-and-yaw) on the Quaternions page explains. The variable [`pose_2d_`](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/covariance_visual.cpp#L338) holds that decision. A robot on a level floor isn't enough: the message's three variances decide. In the run below, the EKF's messages had small positive variances there, at most 10⁻⁶ m² and 10⁻⁶ rad², so RViz drew an ellipsoid. A view from straight above shows the ellipsoid's outline, which is the ellipse of $x$ and $y$.
- **One shape for each arrow:** every arrow that the display keeps has its own shape. With Keep at 1, the display shows only the newest pose that the display accepted, with its ellipse.

The picture shows the EKF's ellipse at three moments of one drive, for the simulated Remo with `ekf:=true`. The robot stood still for 18 s. Then the commands were 4 s straight ahead at 0.2 m/s and 6 s of a left arc at 0.2 m/s with a yaw rate of 0.5 rad/s. Both displays in the picture show the EKF's topic `/diffbot/odometry/filtered`. One draws the ellipse, with Keep 1, both tolerances at 0, Position with Scale 1, and Orientation switched off. The other draws the path as small green arrows. The views look straight down, with $x$ to the right and $y$ up. The values in the list below the picture are the EKF's estimates, from the messages that were recorded in the same run:

<figure markdown="span">
![Three views of RViz from above. At the start, a purple circle of about 1 m radius lies around the robot. After the straight piece, the shape is an ellipse that is longer across the path than along the path. After the left arc, the ellipse is larger and tilted, with the robot in its middle.](images/localization-rviz-covariance.png){ width="720" }
<figcaption>RViz from above at three moments of one drive in the simulation. The purple shape is the EKF's position covariance at one standard deviation. The grid's cells are 0.5 m wide. The labels, the axes and the scale bar are drawn over the screenshots. The run was in a container of the dev container's image, at the commit <code>27d72a4</code> of the diffbot repository.</figcaption>
</figure>

- **At the start of the drive:** a circle with a radius of 0.95 m. The variances of $x$ and $y$ are both 0.90 m², and their covariance is 0.
- **After the straight piece:** the estimated position is 0.76 m along $x$. The ellipse is stretched across the path. Its semi-axes are 1.33 m along $y$ and 1.05 m along $x$.
- **After the arc:** the estimated position is 0.82 m along $x$ and 0.56 m along $y$. The ellipse is turned. Its semi-axes are 1.61 m and 1.21 m, and its long axis lies at −54° to the $x$ axis. The covariance of $x$ and $y$ is −0.53 m², a correlation of −0.27.

The filter's configuration explains the size of the ellipse and can explain its direction:

- **The size:** the filter fuses only velocities, as [The two lists](#the-two-lists) shows. The wheels' velocities and the IMU's yaw rate don't say where the robot is or which way the robot faces. Each time the filter moves its estimate forward in time, its prediction step, the filter adds process noise to the variances of its estimate. The process noise is the uncertainty of the filter's motion model, and [What the filter fuses](#what-the-filter-fuses) explains the filter's two steps. [`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) leaves `process_noise_covariance` at its default, which robot_localization 2.7.7 sets in [`processNoiseCovariance_`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L116-L131): 0.05 m² per second for $x$ and for $y$, and 0.06 rad² per second for the heading $\theta$. In this run, the variances of the standing robot grew at these rates, to 0.90 m² after 18 s. So the ellipse shows what this filter assumes about its own estimate. The ellipse doesn't show how far the estimate is from the true position. In the separate drive of [What the EKF changes](#what-the-ekf-changes), the EKF's position ended 2.6 mm from Gazebo's true position.
- **The direction:** the filter is unsure of the heading $\theta$ too. At the start of the drive, the heading's variance was 1.08 rad², a standard deviation of 1.04 rad. A robot that faces another way than estimated drives to another place: its path turns about the path's start. That moves the position across the path. The picture fits this reason: after the arc, the ellipse's long axis lies nearly at a right angle to the line from the start to the robot, which points at 34°. One drive can't show how much of the stretch the heading causes.

The wheel odometry's covariance never changes. Every message of the wheel odometry carries the drive controller's setting [`pose_covariance_diagonal`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml#L36), with 0.001 m² for $x$, $y$ and $z$. A display of that topic with Covariance on would draw a sphere with a radius of about 3.2 cm.

**An ellipse that stays the same at rest:** with the display's default tolerances, the ellipse of a standing robot can stay as it is, although the covariance in the messages grows. After the first arrow, the display's [`processMessage()`](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L257) function compares each new pose with the last accepted pose. The excerpt shows this test, from [`odometry_display.cpp`, lines 295–299](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L295-L299). In the excerpt, `last_position` and `last_orientation` are the pose of the last accepted message, and `current_position` and `current_orientation` are the pose of the new message. Look at the two `<` comparisons and the `&&` between them:

```cpp title="odometry_display.cpp: the test that skips a message" linenums="295"
--8<-- "https://raw.githubusercontent.com/ros-visualization/rviz/1.14.26/src/rviz/default_plugin/odometry_display.cpp:295:299"
```

The function returns without drawing when the position has moved less than the Position Tolerance and the orientation has turned less than the Angle Tolerance. The ellipse then stays that of the last accepted message. A distance is never below 0. So with one of the two tolerances at 0, this test never skips a message. The display still needs finite numbers in the message and a transform into the Fixed Frame. In a run with a Position Tolerance of 0.001 m and an Angle Tolerance of 0.001 rad, RViz drew a circle with a radius of 0.78 m at the start of the drive, while the newest message had a standard deviation of 0.96 m.

## What the filter fuses

[`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) configures the filter. For each input, a list of 15 booleans says which values of the input's messages the filter fuses: [`odom0_config`](#the-two-lists) for the wheel odometry and [`imu0_config`](#the-two-lists) for the IMU. [The two lists](#the-two-lists) shows both lists.

To **fuse** means that the filter corrects its estimate $\hat{\mathbf{x}}$ with a measurement $\mathbf{z}$. One measurement can hold several values, for example the wheel odometry's three velocities, and the filter uses them together in one correction. Each value counts by its certainty. The filter computes the weights from two uncertainties: the covariance of the measurement, which holds the variance $\sigma^2$ of each of its values, and the covariance of the filter's own estimate. The smaller a measured value's variance is next to the estimate's uncertainty, the closer the estimate moves to the measured value.

After its first measurement, the filter repeats two steps for every measurement that is newer than the measurement before:

1. **Prediction:** the filter moves its estimate forward to the time of the next measurement, with a model of how the robot moves. The model carries the previous uncertainty through the motion. The filter then adds process noise for the elapsed time, the uncertainty of the model itself, as [The covariance in the prediction](#the-covariance-in-the-prediction) shows.
2. **Correction:** the filter fuses the measurement. The uncertainty of the fused values shrinks.

For a measurement that is not newer, the filter skips the prediction, as [Why the EKF needs the validator](#why-the-ekf-needs-the-validator) explains.

The paper on robot_localization, [A Generalized Extended Kalman Filter Implementation for the Robot Operating System](http://docs.ros.org/en/noetic/api/robot_localization/html/_downloads/1c51b4cda4ceb8a27476715a980a5ec2/robot_localization_ias13_revised.pdf) by Moore and Stouch, gives the formulas of both steps.

<!-- TODO(theory): link the Robotics Theory page on the Kalman filter, the EKF and the UKF here once that page exists, for example theory/state-estimation/gaussian-filters.md with its sections on the prediction and the correction -->

### The filter's state

The 15 booleans stand for the 15 variables that robot_localization's filter estimates, its **state** $\mathbf{x}$:

$$
\mathbf{x} = (\,x,\ y,\ z,\ \text{roll},\ \text{pitch},\ \theta,\ v_x,\ v_y,\ v_z,\ \omega_x,\ \omega_y,\ \omega_z,\ a_x,\ a_y,\ a_z\,)
$$

The table shows the state's five groups of three variables, with the labels that the comments in [`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) use and the names on [robot_localization's parameter page](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#sensor-config), which gives the same order:

| Group | Symbols | Unit | Labels in `ekf.yaml` | Names on the parameter page |
|:--|:--|:--|:--|:--|
| Position | $x$, $y$, $z$ | m | `x`, `y`, `z` | $X$, $Y$, $Z$ |
| Orientation | roll, pitch, heading $\theta$ | rad | `roll`, `pitch`, `yaw` | roll, pitch, yaw |
| Linear velocity | $v_x$, $v_y$, $v_z$ | m/s | `vx`, `vy`, `vz` | $\dot X$, $\dot Y$, $\dot Z$ |
| Angular velocity | $\omega_x$, $\omega_y$, $\omega_z$ | rad/s | `vroll`, `vpitch`, `vyaw` | the rates of roll, pitch and yaw |
| Linear acceleration | $a_x$, $a_y$, $a_z$ | m/s² | `ax`, `ay`, `az` | $\ddot X$, $\ddot Y$, $\ddot Z$ |

The position and the orientation are the robot's pose in the filter's [`world_frame`](#the-other-settings), here `odom`. The velocities and the acceleration are in the robot's own frame, the filter's [`base_link_frame`](#the-other-settings), here `base_footprint`. The yaw rate $\omega_z$ is the rate at which the heading $\theta$ changes.

### The two lists

The excerpt shows the wheel odometry's topic and list, from [`ekf.yaml`, lines 54–59]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L54-L59). Each row of the list is one group of the state, and the comment at the end of a row names the row's three variables:

```yaml title="ekf.yaml: the wheel odometry's topic and list" linenums="54"
--8<-- "{{ ekf_src_raw }}/diffbot_control/config/ekf.yaml:54:59"
```

The next excerpt shows the IMU's topic and list, from [`ekf.yaml`, lines 73–78]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L73-L78):

```yaml title="ekf.yaml: the IMU's topic and list" linenums="73"
--8<-- "{{ ekf_src_raw }}/diffbot_control/config/ekf.yaml:73:78"
```

The figure shows both lists in the file's layout. A green cell with a check mark is a `true`: the filter fuses this value from the input. A plain cell is a `false`: the filter ignores this value of the input, even when the message carries it. A dashed cell belongs to a variable that [`two_d_mode`](#what-two_d_mode-does) keeps at 0, whatever the list says.

--8<-- "includes/localization-fused-values.html"

The filter fuses four values, the four cells with a check mark in the figure. The list below describes each of the four values with three entries:

- **Message field:** the field of the input's message that carries the value, of a [`nav_msgs/Odometry`](#the-messages-and-their-fields) message for the wheel odometry and of a [`sensor_msgs/Imu`](#the-messages-and-their-fields) message for the IMU.
- **Variance:** the element of the message's covariance that holds the value's variance $\sigma^2$, and the variance's number.
- **Frame:** the coordinate frame in which the message gives the value.

The filter fuses these four values:

1. **Forward speed $v_x$, from the wheel odometry:**
    - Message field: `twist.twist.linear.x`
    - Variance: `twist.covariance[0]`, 0.001 (m/s)²
    - Frame: `base_footprint`
2. **Sideways speed $v_y$, from the wheel odometry:**
    - Message field: `twist.twist.linear.y`
    - Variance: `twist.covariance[7]`, 0.001 (m/s)²
    - Frame: `base_footprint`
3. **Yaw rate $\omega_z$, from the wheel odometry:**
    - Message field: `twist.twist.angular.z`
    - Variance: `twist.covariance[35]`, 0.03 (rad/s)²
    - Frame: `base_footprint`
4. **Yaw rate $\tilde\omega_z$, from the IMU:**
    - Message field: `angular_velocity.z`
    - Variance: `angular_velocity_covariance[8]`, 4 · 10⁻⁴ (rad/s)² on the robot and 2.5 · 10⁻⁵ (rad/s)² in the simulation
    - Frame: `imu_link`, rotated into `base_footprint`

The next three sections explain the entries: the messages with their fields, the variances, and the frames.

#### The messages and their fields

The wheel odometry arrives as [`nav_msgs/Odometry`](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/Odometry.html) messages on the topic `/diffbot/mobile_base_controller/odom`. The collapsed box shows the message's definition, from [`Odometry.msg`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/nav_msgs/msg/Odometry.msg) in ROS's common_msgs, and the definition of the type of its field `twist`, from [`TwistWithCovariance.msg`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TwistWithCovariance.msg):

??? quote "Odometry.msg and TwistWithCovariance.msg: the wheel odometry's message"
    ```text title="nav_msgs/msg/Odometry.msg" linenums="1"
    --8<-- "https://raw.githubusercontent.com/ros/common_msgs/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/nav_msgs/msg/Odometry.msg"
    ```

    The field `twist` has the type [`geometry_msgs/TwistWithCovariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TwistWithCovariance.msg), which holds the velocities and their covariance, as [`TwistWithCovariance.msg`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TwistWithCovariance.msg) defines:

    ```text title="geometry_msgs/msg/TwistWithCovariance.msg" linenums="1"
    --8<-- "https://raw.githubusercontent.com/ros/common_msgs/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TwistWithCovariance.msg"
    ```

Of an odometry message, the filter uses these fields:

- **`header.stamp`:** the time of the measurement.
- **[`child_frame_id`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/nav_msgs/msg/Odometry.msg#L5):** the frame of the velocities, here `base_footprint`.
- **`twist.twist`:** the velocities. `twist.twist.linear.x` is the forward speed $v_x$, `twist.twist.linear.y` is the sideways speed $v_y$ and `twist.twist.angular.z` is the yaw rate $\omega_z$.
- **[`twist.covariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TwistWithCovariance.msg#L9):** the covariance of the velocities, 36 numbers.

The filter doesn't read the message's `pose`, because [`odom0_config`](#the-two-lists) fuses no pose value.

The IMU's samples arrive as [`sensor_msgs/Imu`](http://docs.ros.org/en/noetic/api/sensor_msgs/html/msg/Imu.html) messages on the topic `/diffbot/imu/data_validated`. The collapsed box shows the message's definition with its comments, from [`Imu.msg`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/sensor_msgs/msg/Imu.msg) in ROS's common_msgs:

??? quote "Imu.msg: the IMU's message"
    ```text title="sensor_msgs/msg/Imu.msg" linenums="1"
    --8<-- "https://raw.githubusercontent.com/ros/common_msgs/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/sensor_msgs/msg/Imu.msg"
    ```

Of an IMU sample, the filter uses these fields:

- **`header.stamp`:** on the robot, the time when the [firmware started to read]({{ ekf_src_url }}/diffbot_firmware/lib/imu/imu_publisher.h#L174-L187) the BNO055, because the sensor doesn't report when it measured. In the simulation, the [time of the IMU sensor's update](simulation/measurement-to-message.md#the-header-and-publishing).
- **`header.frame_id`:** the frame of the values, here `imu_link`.
- **`angular_velocity`:** the angular velocity about the three axes of `imu_link`. After the rotation into `base_footprint`, its z component is the reported yaw rate $\tilde\omega_z$.
- **[`angular_velocity_covariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/sensor_msgs/msg/Imu.msg#L21):** the covariance of the angular velocity, 9 numbers.

The filter doesn't read the sample's `orientation` and `linear_acceleration`, because [`imu0_config`](#the-two-lists) fuses no orientation and no acceleration.

#### The variances

Each input's message carries the uncertainties of its values as a covariance matrix. The variance $\sigma^2$ of each value lies on the matrix's diagonal. An element off the diagonal is a covariance: its sign says whether the errors of two different values tend to go up and down together, or one up while the other goes down. For the IMU's reported angular velocity $\tilde{\boldsymbol\omega}$, the matrix is:

$$
\boldsymbol\Sigma_{\boldsymbol\omega} = \begin{pmatrix}
\sigma^2_{\omega_x} & \sigma_{\omega_x \omega_y} & \sigma_{\omega_x \omega_z} \\
\sigma_{\omega_y \omega_x} & \sigma^2_{\omega_y} & \sigma_{\omega_y \omega_z} \\
\sigma_{\omega_z \omega_x} & \sigma_{\omega_z \omega_y} & \sigma^2_{\omega_z}
\end{pmatrix}
$$

The message stores the matrix as an array, row by row, as the comments in its definition say ([The messages and their fields](#the-messages-and-their-fields)). With $n$ rows and $n$ columns, counted from 0, the element in row $i$ and column $j$ has the index $k = n\,i + j$ in the array. [The covariance matrix and its ellipse](../../theory/preliminaries/noise-and-covariance.md#the-covariance-matrix-and-its-ellipse) on the Noise and Covariance page explains the matrix, and [How ROS messages store a covariance](../../theory/preliminaries/noise-and-covariance.md#how-ros-messages-store-a-covariance) explains the order of its elements in the array.

The two inputs carry these matrices:

- **The wheel odometry:** `twist.covariance` of a `nav_msgs/Odometry` message holds the 6 × 6 matrix of the velocities $v_x$, $v_y$, $v_z$, $\omega_x$, $\omega_y$ and $\omega_z$, with $n$ = 6. Its variances lie at the indices 0, 7, 14, 21, 28 and 35.
- **The IMU:** `angular_velocity_covariance` of a `sensor_msgs/Imu` message holds the 3 × 3 covariance matrix for the reported angular velocity $\tilde{\boldsymbol\omega} = (\tilde\omega_x, \tilde\omega_y, \tilde\omega_z)$, with $n$ = 3. Its variances lie at the indices 0, 4 and 8.

The figure shows both matrices with the index of each element:

--8<-- "includes/localization-covariances.html"

What fills the elements, and what the filter does with them:

- **Only the diagonals are filled:** the drive controller and the firmware write a variance onto each element of the diagonal and leave every other element at 0. So both messages give the filter the covariance 0 for the errors of any two different values.
- **The filter copies all elements:** [robot_localization](https://docs.ros.org/en/noetic/api/robot_localization/html/index.html) copies each array into a matrix, element by element, and rotates the matrix into [`base_footprint`](#the-frames). The wheel odometry's velocities are in `base_footprint` already. The z axis of `imu_link` points up like the robot's, so the rotation leaves the yaw rate's variance at index 8 as it is.
- **The filter fuses four variances:** the three of the wheel odometry's fused velocities, at 0, 7 and 35, and the IMU's yaw rate's, at 8. These are the cells with a check mark.
- **[`two_d_mode`](#what-two_d_mode-does) replaces the hatched variances:** the variance of $v_z$ becomes 10⁻⁶ (m/s)², and those of $\omega_x$ and $\omega_y$ become 10⁻⁶ (rad/s)².

??? quote "The code that fills the arrays and copies them into matrices"
    The drive controller writes the six values of its parameter [`twist_covariance_diagonal`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml#L37) onto the diagonal of `twist.covariance` and 0 everywhere else, in its function [`setOdomPubFields()`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L689), as [lines 722–728 of `diff_drive_controller.cpp`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L722-L728) in [ros_controllers](https://github.com/ros-controls/ros_controllers/tree/0.22.0) 0.22.0 show:

    ```cpp linenums="722"
    --8<-- "https://raw.githubusercontent.com/ros-controls/ros_controllers/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp:722:728"
    ```

    The firmware's function [`ImuPublisher::publish()`]({{ ekf_src_url }}/diffbot_firmware/lib/imu/imu_publisher.h#L209) writes [`angular_velocity_variance`]({{ ekf_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L71) to the indices 0, 4 and 8 of `angular_velocity_covariance`, as [lines 220–224 of `imu_publisher.h`]({{ ekf_src_url }}/diffbot_firmware/lib/imu/imu_publisher.h#L220-L224) show:

    ```cpp linenums="220"
    --8<-- "{{ ekf_src_raw }}/diffbot_firmware/lib/imu/imu_publisher.h:220:224"
    ```

    robot_localization's function [`copyCovariance()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2329) takes the element in row [`i`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2336) and column [`j`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2338) from the index [`dimension * i + j`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2340) of the array, which is $k = n\,i + j$ with [`dimension`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2334) as $n$, as [lines 2336–2340 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2336-L2340) in robot_localization 2.7.7 show:

    ```cpp linenums="2336"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:2336:2340"
    ```

These settings supply the numbers on the diagonals. The table gives each one as a standard deviation and as a variance. Its last row is a measurement, not a setting:

| Source | Standard deviation | Variance |
|:--|:--|:--|
| The wheel odometry's yaw rate: the drive controller's parameter `twist_covariance_diagonal` in [`diffbot_control.yaml`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml), on the robot and in the simulation | $\sigma \approx$ 0.17 rad/s | $\sigma^2$ = 0.03 (rad/s)² |
| The IMU on the robot: the firmware's setting `angular_velocity_variance` for each axis, a starting value. [What the firmware publishes](driver-bno055.md#what-the-firmware-publishes) on the BNO055 page lists the firmware's settings | $\sigma$ = 0.02 rad/s | $\sigma^2$ = 4 · 10⁻⁴ (rad/s)² |
| The IMU in the simulation: the noise that the robots' Gazebo plugin adds to each axis, its parameter [`gaussianNoise`]({{ ekf_src_url }}/diffbot_description/urdf/include/common_sensors.xacro#L251) in DiffBot's `common_sensors.xacro` and in Remo's [`common_sensors.xacro`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/include/common_sensors.xacro#L261). The plugin publishes its square | $\sigma$ = 0.005 rad/s | $\sigma^2$ = 2.5 · 10⁻⁵ (rad/s)² |
| Measured: Remo's BNO055 at rest, the gyroscope's three axes in two recordings of 180 s, as [Results on Remo](driver-bno055.md#results-on-remo) on the BNO055 page lists. [Measure IMU Bias and Noise at Rest](noise-at-rest.md) shows how to make and evaluate such a recording | $s$ = 0.0005 to 0.0008 rad/s | $s^2$ = 2 to 7 · 10⁻⁷ (rad/s)² |

Across the six axis variances from Remo's two recordings at rest, the firmware's setting is about 600 to 1,800 times the measured variance. [From the report to the EKF](driver-bno055.md#from-the-report-to-the-ekf) follows the yaw rate's measured variance to this setting. The starting value stays for now, because driving adds vibration and drift, which a recording at rest doesn't show.

#### The frames

The filter turns every velocity into its [`base_link_frame`](#the-other-settings), here `base_footprint`, before the filter fuses the value:

- **The wheel odometry's velocities $v_x$, $v_y$ and $\omega_z$:** a [`nav_msgs/Odometry`](#the-messages-and-their-fields) message names the frame of its velocities in [`child_frame_id`](#the-messages-and-their-fields), which is `base_footprint` already. So the filter takes the three velocities as they are.
- **The IMU's angular velocity $\tilde{\boldsymbol\omega} = (\tilde\omega_x, \tilde\omega_y, \tilde\omega_z)$:** a [`sensor_msgs/Imu`](#the-messages-and-their-fields) message names its frame in `header.frame_id`, here `imu_link`. The filter rotates the angular velocity into `base_footprint` with the transform from TF. In the URDF models of both robots, the z axis of `imu_link` points up like the robot's z axis. So the rotation leaves the yaw rate $\tilde\omega_z$, the field `angular_velocity.z`, as it is.

The collapsed box shows where robot_localization 2.7.7 reads these fields and frames.

??? quote "ros_filter.cpp: the velocities of an odometry message and of an IMU sample"
    robot_localization passes the wheel odometry's velocities on with the frame `child_frame_id` and the target frame `baseLinkFrameId_`, the filter's `base_link_frame`, as [lines 1794–1804 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L1794-L1804) show:

    ```cpp linenums="1794"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:1794:1804"
    ```

    For an IMU sample, robot_localization copies `angular_velocity` and the nine elements of [`angular_velocity_covariance`](#the-messages-and-their-fields) into a velocity measurement with the same target frame, as [lines 558–574 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L558-L574) show:

    ```cpp linenums="558"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:558:574"
    ```

### Why these values and no others

| Input | Fused | Not fused, and why |
|:--|:--|:--|
| Wheel odometry | forward speed $v_x$, sideways speed $v_y$, yaw rate $\omega_z$ | its pose $x$, $y$, $\theta$: the controller computes the pose from the same velocities, so fusing both would count the wheels twice |
| IMU | yaw rate $\tilde\omega_z$ | its orientation: in [IMU mode]({{ ekf_src_url }}/diffbot_firmware/lib/imu/bno055.cpp#L198-L204), the BNO055's heading uses the same gyroscope as the yaw rate and can drift, and the chip supplies no independent reference for the heading ([BNO055 datasheet, section 3.3.3.1 on page 24](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=24)). The [planar filter](#what-two_d_mode-does) holds the roll and the pitch at 0 rad. The EKF also skips the IMU's acceleration, because the acceleration would need its bias removed first |

The sideways speed $v_y$ is always 0 in the wheel odometry, because a differential drive robot can't move sideways. Fusing the 0 keeps the estimate from drifting sideways. Both inputs give the yaw rate $\omega_z$. On the robot, the gyroscope's variance of 4 · 10⁻⁴ (rad/s)² is 75 times smaller than the wheels' 0.03 (rad/s)², so the filter's yaw rate lies close to the gyroscope's. In the simulation, the simulated gyroscope's variance is 1200 times smaller than the wheels'.

The same EKF can use an IMU's orientation. robot_localization's [planar example](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/doc/configuring_robot_localization.rst?plain=1#L36-L50) selects both the yaw and the yaw rate. A magnetometer measures the local magnetic field. An IMU that uses the Earth's field as a compass can give the yaw an independent reference. The filter expects [orientation data in an east-north-up frame](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/doc/preparing_sensor_data.rst?plain=1#L38). For a robot on uneven ground, a 3D configuration can also select the IMU's roll and pitch to estimate the tilt.

### What `two_d_mode` does

DiffBot and Remo drive on a flat floor, so [`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) sets [`two_d_mode`](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#two-d-mode) to `true`, as the excerpt from [`ekf.yaml`, lines 15–16]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L15-L16) shows:

```yaml title="ekf.yaml: two_d_mode" linenums="15"
--8<-- "{{ ekf_src_raw }}/diffbot_control/config/ekf.yaml:15:16"
```

The setting concerns seven of the 15 variables: the height $z$, roll, pitch, their velocities $v_z$, $\omega_x$ and $\omega_y$, and the vertical acceleration $a_z$. For every measurement, the filter replaces the measurement's value for each of the seven with 0, gives the 0 the small variance 10⁻⁶ in the squared SI unit of each variable, and marks the variable as fused. The function [`forceTwoD()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L347) does this with its arguments `measurement`, `measurementCovariance` and `updateVector`, as [lines 347–374 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L347-L374) show:

??? quote "ros_filter.cpp, lines 347–374: forceTwoD()"
    ```cpp linenums="347"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:347:374"
    ```

So the two lists can't change these seven variables. A `false` at their positions loses nothing, and a `true` would fuse the same 0. [The figure of the two lists](#the-two-lists) shows their cells dashed for this reason.

### The other settings

This section explains the settings of [`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) that the sections above don't, in the order of the file. Each setting comes with its lines of the file.

- **[`frequency`](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#frequency):** the filter is configured to run 50 times per second, at the `frequency` of 50 Hz, the IMU's nominal rate. In each of these runs, the filter processes the measurements that have arrived, up to the ROS time. While the ROS time runs forward, it publishes an estimate only if its stamp is later than the previous estimate's. So 50 Hz is the setting, not a promised rate of the output. The excerpt shows the setting with its comment, from [`ekf.yaml`, lines 8–12]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L8-L12):

    ```yaml title="ekf.yaml: frequency" linenums="8"
    --8<-- "{{ ekf_src_raw }}/diffbot_control/config/ekf.yaml:8:12"
    ```

    The inputs don't have to arrive at this rate. In the simulation, the wheel odometry arrives at a nominal 50 Hz too, in simulation time, the drive controller's [`publish_rate`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml#L25) in [`diffbot_control.yaml`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml). On the robot, the wheel odometry arrives at most 10 times per second, as the collapsed box explains.

    ??? info "Why the robot's wheel odometry arrives at most 10 times per second"
        Two rates in the code limit the wheel odometry on the robot:

        - **The firmware's rate:** the firmware on the Teensy sends the wheels' joint states at a nominal 20 Hz, its setting [`UPDATE_RATE_CONTROL`]({{ ekf_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L30).
        - **The control loop's rate:** the control loop of the node `diffbot_base` reads the latest joint states, runs the drive controller and writes the wheel commands at a nominal 10 Hz, with [`ros::Rate rate(10.0)` in `diffbot_base.cpp`]({{ ekf_src_url }}/diffbot_base/src/diffbot_base.cpp#L27).

        The drive controller publishes at most one odometry message each time it runs, so the wheel odometry arrives at most 10 times per second. The drive controller's [`update()`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L391) publishes the odometry only when `publish_period_` has passed since [`last_state_publish_time_`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/include/diff_drive_controller/diff_drive_controller.h#L107), as [lines 430–432 of `diff_drive_controller.cpp`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L430-L432) in ros_controllers 0.22.0 show:

        ```cpp title="diff_drive_controller.cpp: when update() publishes the odometry" linenums="430"
        --8<-- "https://raw.githubusercontent.com/ros-controls/ros_controllers/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp:430:432"
        ```

    Between two wheel messages, the IMU's samples at 50 Hz keep the prediction and the correction going. So the estimate's yaw rate $\hat\omega_z$ follows the gyroscope at the nominal 50 Hz, while the wheels correct the forward speed $v_x$ only when a wheel message arrives. The [stepped-clock test at the robot's rates](robot_localization/tests/stepped-clock.md#the-robots-rates-robot_rates) checks this, and what the filter publishes when the IMU stops. On Remo, the [bench checks](driver-bno055.md#bench-checks) measured the IMU at 50.0 Hz and the firmware's joint states at 20.0 Hz. The wheel odometry's rate isn't measured on the robot yet. The issue [Base: measure the control loop's rate on the robot, then decide (diffbot#218)](https://github.com/ros-mobile-robots/diffbot/issues/218) tracks that measurement.

- **[`sensor_timeout`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L14):** the [`sensor_timeout`](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#sensor-timeout) of 0.1 s, five of the IMU's sample periods, keeps the estimate moving when the inputs stop. When no measurement waits in the filter's queue and the ROS time is at least 0.1 s past the time of the filter's estimate, the filter predicts its estimate to the ROS time, without a correction. The prediction moves the time of the estimate to the ROS time. So while the inputs stay silent, the filter predicts about every 0.1 s, not in each of its runs. The function [`integrateMeasurements()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L597) does this. The excerpt shows the setting with its comment, from [`ekf.yaml`, lines 13–14]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L13-L14):

    ```yaml title="ekf.yaml: sensor_timeout" linenums="13"
    --8<-- "{{ ekf_src_raw }}/diffbot_control/config/ekf.yaml:13:14"
    ```

- **The frames:** five settings name the frames of [REP 105](https://www.ros.org/reps/rep-0105.html) for this robot and say which transform the filter publishes. robot_localization's description of the [frame settings](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#frame) explains them. The excerpt shows the five, from [`ekf.yaml`, lines 18–24]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L18-L24):

    ```yaml title="ekf.yaml: the frames" linenums="18"
    --8<-- "{{ ekf_src_raw }}/diffbot_control/config/ekf.yaml:18:24"
    ```

    - **[`map_frame`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L18), [`odom_frame`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L19) and [`base_link_frame`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L20):** the names of the frames `map` and `odom` and of the robot's frame `base_footprint`. The filter fuses the velocities in `base_link_frame`, as [The frames](#the-frames) explains.
    - **[`world_frame`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L23):** the value is `odom`, so the filter estimates the pose in `odom`. The estimate is continuous, without the jumps of a map-based localization such as amcl, which publishes `map → odom` itself. A filter with `world_frame: map` would publish `map → odom` instead. This filter doesn't, so `map_frame` only names the frame.
    - **[`publish_tf`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L24):** with `true`, the filter publishes the transform from `world_frame` to `base_link_frame`, here `odom → base_footprint`, as robot_localization's [description of `publish_tf`](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#publish-tf) says.

- **[`reset_on_time_jump`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L32):** the value is `true`. In the simulation, a call of the service `/gazebo/reset_simulation` sets the clock back to zero, and every measurement after the call looks older than the one before. The filter then starts again from the new time. robot_localization does this only with simulated time, as its [description of `reset_on_time_jump`](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#reset-on-time-jump) says. On the robot, a clock that goes back makes the filter ignore the messages of an input, with a warning on the topic `/diagnostics`, until the input's stamps have caught up with its last stamp from before. The excerpt shows the setting with its comment, from [`ekf.yaml`, lines 26–32]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L26-L32):

    ```yaml title="ekf.yaml: reset_on_time_jump" linenums="26"
    --8<-- "{{ ekf_src_raw }}/diffbot_control/config/ekf.yaml:26:32"
    ```

    The collapsed box shows in robot_localization's code why the filter starts over only with simulated time.

    ??? quote "Why only simulated time starts the filter over: ros_filter.cpp, lines 2197–2252"
        robot_localization 2.7.7 decides what to do with a message that is older than the last one in the callback of the message's input. Both inputs of this configuration, the wheel odometry's velocities and the IMU's angular velocity, pass through the function [`twistCallback()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2168). The function first tests that the message's stamp isn't older than `lastMessageTimes_`, the last stamp of the same input. For an older message, the function calls [`reset()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L161) when `resetOnTimeJump_` is set and [`ros::Time::isSimTime()`](https://github.com/ros/roscpp_core/blob/0.7.3/rostime/src/time.cpp#L248-L251) says that the ROS time is simulated. Otherwise the function ignores the message and adds a warning to the filter's diagnostics, as [lines 2197–2252 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2197-L2252) show:

        ```cpp linenums="2197"
        --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:2197:2252"
        ```

- **The inputs' other settings, [`_differential`](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#sensor-differential) and [`_queue_size`](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#sensor-queue-size):** each input has the same two. The excerpt shows them for the wheel odometry, from [`ekf.yaml`, lines 60–66]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L60-L66):

    ```yaml title="ekf.yaml: the wheel odometry's other settings" linenums="60"
    --8<-- "{{ ekf_src_raw }}/diffbot_control/config/ekf.yaml:60:66"
    ```

    The next excerpt shows them for the IMU, from [`ekf.yaml`, lines 79–81]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L79-L81):

    ```yaml title="ekf.yaml: the IMU's other settings" linenums="79"
    --8<-- "{{ ekf_src_raw }}/diffbot_control/config/ekf.yaml:79:81"
    ```

    - **[`odom0_differential`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L62) and [`imu0_differential`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L80):** the [`_differential` setting](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#sensor-differential) applies to pose values only. With `true`, the filter would fuse the change between two consecutive poses as a velocity, instead of the pose. Neither list fuses a pose value, so the setting has no effect here. `false` is robot_localization's default.
    - **[`odom0_queue_size`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L66) and [`imu0_queue_size`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L81):** each of the two parameters sets the size of the [queue](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#sensor-queue-size) of the filter node's ROS subscriber for the input's topic. Messages that arrive while the node is busy wait in the queue. With 10, at most ten wait, and ROS drops the oldest one when another arrives. robot_localization's default is 1.

## The IMU sample validator

The IMU sample validator is the ROS node `/diffbot/imu_validator`, from [`imu_validator.py`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py). The validator subscribes to the topic `/diffbot/imu/data_raw` and forwards each valid sample on the topic `/diffbot/imu/data_validated` with its stamp and values unchanged (rospy numbers `header.seq` again for each publisher), which the EKF reads. The validator drops every other sample.

### Why the EKF needs the validator

robot_localization itself checks the stamp of every message that it receives from the wheel odometry and from the IMU. But this stamp check allows equal stamps and doesn't limit a sample's age. Three facts about robot_localization 2.7.7, the version in the dev container, matter here. The figures and the formulas use four times, each in s:

- **$t$:** the receiving node's ROS time when a sample arrives, not the sample's stamp. A node is a ROS program. On the robot, the ROS time is the system clock of the SBC, the robot's single-board computer. In the simulation, the ROS time is Gazebo's simulated time, as [Where the ROS time comes from](robot_localization/tests/validator.md#where-the-ros-time-comes-from) explains.
- **$t_s$:** the sample's stamp, `msg->header.stamp`.
- **$t_\text{input}$:** `lastMessageTimes_`, the last stamp of the same input that passed the filter's stamp check, even if the filter couldn't use the message afterwards, for example without the transform into `base_footprint`.
- **$t_\text{filter}$:** `lastMeasurementTime_`, the time to which the filter has moved its estimate. A measurement of either input whose stamp isn't earlier sets $t_\text{filter}$ to its stamp. An older measurement leaves $t_\text{filter}$ as it is. A prediction without a measurement, after [`sensor_timeout`](#the-other-settings), moves $t_\text{filter}$ to the ROS time.

**1. The stamp check compares with the input's last stamp, not with the clock:** the filter takes an IMU sample when $t_s \ge t_\text{input}$. So an equal stamp passes, and so does a stamp that lies far behind the ROS time $t$, as the figure shows:

--8<-- "includes/localization-stamp-check.html"

In the figure's legend, check 4 is the validator's check of the stamp against the ROS time, which drops a sample that is too old. Check 5 is its check of the stamp against the last forwarded sample, which drops a repeated stamp. [The five checks](#the-five-checks) explains both. Simulated time is the simulation's clock. With simulated time, the filter starts over at a stamp that is earlier than the input's last one, as `reset_on_time_jump` in [The other settings](#the-other-settings) explains.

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
    - **The yaw rate $\omega_z$:** the motion model keeps the yaw rate as it was. So lines 380–382 leave the yaw rate's variance as it is, and line 383 adds $\Delta t$ times the default of 0.02 (rad/s)² per second, from [line 128 of `filter_base.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L128). [What the EKF does with a variance](../../theory/preliminaries/noise-and-covariance.md#what-the-ekf-does-with-a-variance) on the Noise and Covariance page follows this one value through a prediction and a correction. That page's $q$ is the 0.02 (rad/s)² per second, and the comment's `Q` for the yaw rate is that page's $\Delta t_k\,q$.

Two settings of the EKF sound as if they covered a delayed sample or a repeated stamp. They don't:

- **[`sensor_timeout`](#the-other-settings):** makes the filter predict without a correction when its inputs stop.
- **A rejection threshold:** compares a measurement's value with the filter's prediction, as [What the validator doesn't check](#what-the-validator-doesnt-check) explains.

Neither setting looks at a sample's age, its frame or a repeated stamp.

<a id="what-the-filter-does-with-a-bad-variance"></a>**What the filter does with a bad variance:** robot_localization has a guard of its own for the variances of a measurement. The guard adjusts the reported variance and continues to the distance test, the rejection threshold's comparison of the measurement with the prediction:

- **A negative variance:** `correct()` takes its absolute value.
- **A variance below 10⁻⁹:** `correct()` raises the variance to 10⁻⁹. So a variance of 0 becomes a tiny one. Next to a much larger variance of the filter's prediction, the measurement then gets almost the whole weight, if the update passes the distance test.

The first measurement that reaches the filter skips the variance guard and the distance test. [Lines 236–259 of `filter_base.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L236-L259) copy its values into the state and their covariances into the state's covariance, for the values that the filter takes from the measurement.

In an IMU message, a covariance of all zeros means that the covariance is unknown, as [The IMU's message](../../theory/preliminaries/noise-and-covariance.md#the-imus-message) on the Noise and Covariance page explains. If such a sample reached a correction, only the yaw rate's variance of 0 would reach the guard. The filter fuses only the yaw rate of the IMU's angular velocity, and [`two_d_mode`](#what-two_d_mode-does) gives the roll rate and the pitch rate a variance of 10⁻⁶. The guard would raise the yaw rate's 0 to 10⁻⁹, and the filter would count the yaw rate as nearly exact. So the validator's [check 3](#checks-1-to-3-the-samples-form) drops a sample whose three variances of the angular velocity aren't all positive, before the sample reaches the filter. The −1 that marks a field as unavailable never reaches this arithmetic, because robot_localization's message reader skips such a field.

??? quote "ekf.cpp, lines 120–144: negative and very small variances"
    [Lines 120–144 of `ekf.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L120-L144) show the two replacements in `correct()`, for each variance `measurementCovarianceSubset(i, i)` of the values that the filter takes from the measurement:

    ```cpp linenums="120"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp:120:144"
    ```

### The five checks

A sample is valid only if it passes all five checks. For each sample, the node calls [`drop_reason_or_record()`](robot_localization/tests/validator.md#drop_reason_or_record-the-decision-about-a-sample) of the class [`ImuValidator`](robot_localization/tests/validator.md#what-the-tests-call), which runs the checks and returns the reason of the first one that fails. For a valid sample, the method stores the sample's stamp and the ROS time of its arrival in two attributes of the validator, `last_valid_stamp` and `last_valid_arrival_time`, and returns `None`, which stands for "no reason to drop". The validator's tests page walks through the method in [`drop_reason_or_record()`: the decision about a sample](robot_localization/tests/validator.md#drop_reason_or_record-the-decision-about-a-sample). In the figures and in the text, $t$ is the ROS time, the node's clock at the moment the sample arrives. $t_s$ is the sample's stamp, and $t_\text{last}$ is the stamp of the last sample that the node forwarded.

Before the first check, the node drops every sample while the ROS time is zero, because it can't judge a stamp without a clock. In the simulation, the parameter [`/use_sim_time`](https://github.com/ros/ros_comm/blob/1.17.0/clients/rospy/src/rospy/impl/simtime.py#L71-L93) is true, and the ROS time is the time of the last message on Gazebo's topic `/clock`. Until the node has received the first message there, the ROS time is zero. On the robot, the ROS time is the SBC's system clock, which doesn't read zero. The validator's tests page explains this in [Where the ROS time comes from](robot_localization/tests/validator.md#where-the-ros-time-comes-from). [`frame_id`](#checks-1-to-3-the-samples-form), [`max_age`](#check-4-the-stamp-against-the-ros-time) and [`max_future`](#check-4-the-stamp-against-the-ros-time) are the node's parameters, which [`ekf.launch`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch) sets.

#### Checks 1 to 3: the sample's form

The first three checks look at the sample's frame, values and variances, fields of its [`sensor_msgs/Imu`](#the-messages-and-their-fields) message. Each of the three figures shows the fields that its check reads, for a sample that passes and for one that the node drops.

**1. The frame:** [`check_frame()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L305) checks that the sample's `header.frame_id` is the node's parameter [`frame_id`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch#L31), `imu_link`. The EKF needs this frame to turn the measured rate into the robot's frame with TF.

--8<-- "includes/localization-validator-frame.html"

**2. The values:** [`check_finite_values()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L309) checks that the three components of the angular velocity $\tilde{\boldsymbol\omega}$ and of the accelerometer's reading $\tilde{\mathbf f}$, the field `linear_acceleration`, are finite numbers, so that none is NaN or infinite.

--8<-- "includes/localization-validator-values.html"

**3. The variances:** [`check_angular_velocity_covariance()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L316) checks that the nine values of the angular velocity's covariance are finite, and that its diagonal, the three variances $\sigma^2$, is positive. The figure lays the covariance out as [the figure of the covariances](#the-variances) does. [What the filter does with a bad variance](#what-the-filter-does-with-a-bad-variance) says what robot_localization would do with such a sample without this check.

--8<-- "includes/localization-validator-variances.html"

#### Check 4: the stamp against the ROS time

[`check_not_too_old()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L330) and [`check_not_too_far_ahead()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L326) check that the sample's stamp lies in this interval:

$$
t - \texttt{max\_age} \le t_s \le t + \texttt{max\_future}
$$

A stamp can fail only one of the two checks, so their order doesn't matter. The figure shows samples inside and outside the interval:

--8<-- "includes/localization-validator-time.html"

- **Not too old:** the stamp is at most [`max_age`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch#L32), 0.1 s, older than the ROS time. That is five samples at the IMU's 50 Hz. On the robot, a sample takes time to travel from the Teensy over USB and through rosserial's node. So its stamp is normally a little older than the ROS time when the sample arrives, as sample B. A sample that waited long in a buffer on the way is older than `max_age`, as sample A.
- **Not too far ahead:** the stamp is at most [`max_future`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch#L33), 0.02 s, ahead of the ROS time. That is one sample. The Teensy stamps a sample with its own clock, which rosserial synchronizes only approximately with the SBC's clock. The offset that remains between the two clocks can put a stamp ahead of the ROS time, as sample C. In the simulation, a sample can arrive before the node has received the matching message on the topic `/clock`. Sample D is ahead by more than `max_future`. `max_future` is the allowed difference, not a measured delay.

The values of `max_age` and `max_future` are initial policy values, not standard IMU limits. They stay until the latency of the robot's USB link and rosserial is measured. The issue [IMU validator: measure the samples' age on the robot, then set max_age and max_future (diffbot#219)](https://github.com/ros-mobile-robots/diffbot/issues/219) plans this measurement.

#### Check 5: the stamp against the last forwarded sample

[`check_stamp_later_than_last_valid()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L334) checks that the sample's stamp is later than the stamp of the last forwarded sample: $t_s > t_\text{last}$. A sample with an older stamp arrived out of order, as sample E. A sample with the same stamp isn't newer, as sample F. The validator compares only the stamps, not the values:

--8<-- "includes/localization-validator-order.html"

When the ROS time goes back, for example after a call of the service `/gazebo/reset_simulation`, the order check starts over from the new time. The validator's tests page explains how in [a clock that goes back](robot_localization/tests/validator.md#clear_last_valid_sample_times_if_clock_went_back-a-clock-that-goes-back).

### What the validator doesn't check

- **Other fields of the message:** the orientation, the acceleration's covariance, or whether a covariance matrix is positive definite. So the validator doesn't validate every field of a [`sensor_msgs/Imu`](#the-messages-and-their-fields) message.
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

The two cases are reduced examples. The updates of this configuration also hold the zeros that [`two_d_mode`](#what-two_d_mode-does), the setting for a robot on a flat floor, adds, and the wheel odometry's update also holds the sideways speed $v_y$, as the collapsed boxes below the figure explain.

--8<-- "includes/localization-distance.html"

[`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) sets no rejection threshold, so this test is off for both inputs. The filter's other handling of an input stays: the stamp-order check, the transform into `base_footprint`, the selection by the [two lists](#the-two-lists), and leaving out values that are not finite. The test is off for two reasons:

- **The robot's variances are starting values:** the firmware and the drive controller publish fixed variances. Whether these fit while the robot drives isn't checked yet. A threshold counts in these uncertainties, so a number chosen today would mean little.
- **A threshold needs recorded drives:** a threshold that is too tight rejects valid changes of the motion, for example the start of a turn. Recordings at rest can't show how the test behaves when the robot accelerates, turns and slips.

The issue [EKF: evaluate outlier rejection on recorded drives (diffbot#205)](https://github.com/ros-mobile-robots/diffbot/issues/205) covers the evaluation of the thresholds on recorded drives of the robot.

<a id="the-correction-in-the-code"></a>**The correction in the code:** the first collapsed box walks through robot_localization's code of a correction, with the test in its place. The second box gives the thresholds' parameter names.

??? info "The correction in the code: how robot_localization 2.7.7 corrects its estimate and tests an update"
    [What the EKF does with a variance](../../theory/preliminaries/noise-and-covariance.md#what-the-ekf-does-with-a-variance) on the Noise and Covariance page explains a correction of one value with three formulas: the gain, the corrected estimate and its variance. robot_localization calculates the same three with matrices, because one update can hold several values, and tests the update's distance after the first of the three. The table lists what the Noise and Covariance page, this page and the code call the same quantities. On the Noise and Covariance page, the state is one value, so the whole state and the update's values are the same there. Both pages' examples start from a prediction of 0.50 rad/s. The other numbers differ, because each example belongs to its own figure: that page's IMU measures 0.46 rad/s against a prediction's variance of 0.03 (rad/s)², and this page's IMU measures 0.55 rad/s against a prediction's standard deviation of 0.015 rad/s.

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

    Lines 166–183, between the two excerpts, bring the difference of an angle into the range from −π to π. A measured heading of 179° and a predicted heading of −179° give a difference of 358°, which these lines turn into −2°. The robots' updates hold no measured angle, only the zeros for roll and pitch that `two_d_mode` adds, so these lines change nothing for the robots.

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

    When the state is one value that a sensor measures directly, as on the Noise and Covariance page, $\mathbf{H}$ is 1. The comments' formulas of steps 1 and 3 are then the first two of the three formulas. The distance is the one of the figure above, with $\mathbf{H} \mathbf{P} \mathbf{H}^\mathsf{T} = \sigma_\text{pred}^2$ and $\mathbf{R} = \sigma_\text{IMU}^2$. Step 4 writes the new covariance in the Joseph form, a longer formula whose result suffers less from the rounding of the computer's arithmetic. For one value, the Joseph form is $(1 - K)^2 P + K^2 R$, which is the third formula's $(1 - K)\,P$ with this gain. [The covariance ellipse](../../theory/preliminaries/noise-and-covariance.md#the-covariance-ellipse) on the Noise and Covariance page explains the distance $d$ for two values.

??? info "The rejection thresholds: the parameters' names and their default"
    The threshold for the wheel odometry's velocities is [`odom0_twist_rejection_threshold`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L1126). The parameter tests the whole velocity update at once: $v_x$, $v_y$ and $\omega_z$, together with the zeros that [`two_d_mode`](#what-two_d_mode-does) adds. When the update fails the test, the filter fuses none of the three velocities. No parameter tests the yaw rate alone.

    The threshold for an IMU's angular velocity is `imu0_twist_rejection_threshold`. The [parameter documentation](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/doc/state_estimation_nodes.rst#sensor_threshold) calls it [`imu0_angular_velocity_rejection_threshold`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/doc/state_estimation_nodes.rst#sensor_threshold), but robot_localization 2.7.7 reads the name with `twist`, as [lines 1414–1418 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L1414-L1418) show:

    ```cpp linenums="1414"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:1414:1418"
    ```

    Without the parameter, the threshold is the largest number that a `double` holds, `std::numeric_limits<double>::max()` in line 1418. The filter still computes the distance of every update, and every finite squared distance passes.

### The validator's diagnostics

The validator publishes its counts on the topic `/diagnostics`, next to the EKF's own status there: how many samples it forwarded, and how many it dropped for which reason. The function [`health()`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L143) sets the status. The status is an error in three cases: before the validator has forwarded its first sample, after the ROS time went back until the validator forwards a sample again, and when the validator forwarded no sample for more than [`SILENCE_LIMIT`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L101), 1 s. The status is a warning when the validator dropped samples since its last report and none of the three errors applies. [`TestHealth`: the status](robot_localization/tests/validator.md#testhealth-the-status) on the validator's tests page lists the level for each case.

??? example "The conditions of `health()`, `imu_validator.py`, lines 150–160"

    `health()` looks at three conditions in their order, and the first one that holds sets the level and the message. The excerpt shows them, from [`imu_validator.py`, lines 150–160]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py#L150-L160):

    ```python title="imu_validator.py: the conditions of health()" linenums="150"
    --8<-- "{{ ekf_test_src_raw }}/diffbot_control/scripts/imu_validator.py:150:160"
    ```

`rostopic echo /diagnostics` prints the reports as text. `rosrun rqt_runtime_monitor rqt_runtime_monitor` shows them in a window, sorted into errors, warnings and OK, with the values of the entry that you click. rqt_robot_monitor shows nothing here, because it reads the topic `/diagnostics_agg` of a diagnostic aggregator, which the launch files don't start.

The example comes from the simulation, at the commit [`ead3402`](https://github.com/ros-mobile-robots/diffbot/commit/ead34027a9507c65d7415f93817177340d60d549) of the diffbot repository, with Remo and `ekf:=true`. Five IMU samples stamped 0.5 s before the ROS time were sent by hand on the topic `/diffbot/imu/data_raw`, next to the simulated IMU's own samples. The validator dropped four of them before its report at the ROS time 16 s, and the fifth before its next report. The picture shows the report at 16 s in rqt_runtime_monitor, next to the two entries of robot_localization's node:

<figure markdown="span">
![rqt_runtime_monitor's two panes, one above the other. The upper pane lists the entry of the IMU sample validator under Warnings and two entries of the EKF under Ok. The lower pane shows the selected validator entry: the message "dropped 4 samples since the last report", 792 samples forwarded and 4 dropped as too old.](images/localization-runtime-monitor.png){ width="446" }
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

## How it's tested

Five test files check the EKF and the IMU sample validator without the robot, in [CI with the repository's other tests](../../development/ci.md#tests). Each test has a page that walks through its code, with a figure of what the test feeds and what it checks. [Tests of the Localization](robot_localization/tests/index.md) says how to run them.

| Test | What the test checks |
|:--|:--|
| [IMU Sample Validator](robot_localization/tests/validator.md) | The validator's checks alone, without a ROS master: each reason to drop a sample, the limits [`max_age`](#check-4-the-stamp-against-the-ros-time) and `max_future`, a clock that goes back, and the diagnostics |
| [EKF on a Stepped Clock](robot_localization/tests/stepped-clock.md) | The validator and the filter of [`ekf.launch`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch) on a clock that the test steps: the estimate's yaw rate $\hat\omega_z$ with valid IMU samples, and with samples that are old, from the future, with a repeated stamp or out of order. At the robot's rates, the IMU at 50 Hz and the wheel odometry at 10 Hz: the estimate, and, when the IMU stops, that each 100 ms wheel period contains the header stamp of one output |
| [EKF in Gazebo](robot_localization/tests/gazebo.md) | DiffBot and Remo in the simulation, with a wheel separation that is 25 % too large in the drive controller: the filter's turn follows the robot's true turn, not the wheel odometry's |
| [The ekf Switch](robot_localization/tests/switch.md) | The launch files with [`ekf`](#what-the-launch-files-do-with-ekf) true, false and by default: which nodes start, the value of `enable_odom_tf`, and which odometry the planners read |
| [The Transform's Publisher](robot_localization/tests/odom-tf.md) | Without the EKF, only the drive controller publishes the transform `odom → base_footprint` on the topic `/tf` |

These tests don't show four things:

- **The real gyroscope while the robot drives:** the tests use the simulated IMU's samples, or samples that the stepped-clock test publishes itself.
- **How long the samples take to arrive on the robot:** the issue [IMU validator: measure the samples' age on the robot, then set max_age and max_future (diffbot#219)](https://github.com/ros-mobile-robots/diffbot/issues/219) measures it.
- **The rates on the robot:** the stepped-clock test runs the filter at the simulation's rates and at the robot's nominal rates, the IMU at 50 Hz and the wheel odometry at 10 Hz, as [`frequency`](#the-other-settings) in "The other settings" explains. The [bench checks](driver-bno055.md#bench-checks) measured the IMU's 50.0 Hz on Remo. The wheel odometry's rate is not measured yet: the issue [Base: measure the control loop's rate on the robot, then decide (diffbot#218)](https://github.com/ros-mobile-robots/diffbot/issues/218) tracks that measurement.
- **Whether the filter improves the odometry on the floor:** the [floor odometry test (diffbot#138)](https://github.com/ros-mobile-robots/diffbot/issues/138) will measure this on Remo.

## Limits

- **A clock that goes back:** the filter recovers differently on the robot and in the simulation. In the simulation, the filter starts over. On the robot, the filter ignores each input until the input's stamps have caught up. The reason is [robot_localization](https://docs.ros.org/en/noetic/api/robot_localization/html/index.html)'s code, which starts over only with simulated time, as [`reset_on_time_jump`](#the-other-settings) in "The other settings" shows. So on the robot, a clock that goes back pauses the filter's inputs for as long as the clock went back.
- **The wheel odometry after a reset of the simulation:** the drive controller's odometry pauses. [`/gazebo/reset_simulation`](simulation/plugin.md#publishing-again-after-a-reset) sets the simulation's clock back to zero. The simulated IMU, the validator and the filter go on from the new time right away. [The reset test](simulation/tests.md#the-reset-test) saves the IMU's sample count just before it requests the reset and checks that at least ten later samples have stamps below 1 s. In a recorded run, the first samples after the reset were stamped 0.020, 0.040 and 0.060 s. [`diff_drive_controller`](#how-it-fits-together) publishes again only when the clock has passed [`last_state_publish_time_`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/include/diff_drive_controller/diff_drive_controller.h#L107), the time of its last message from before the reset, as the [excerpt of `diff_drive_controller.cpp`](#the-other-settings) shows. Until then, the filter gets the IMU's yaw rate but no wheel speeds. In a test run that was reset after 9.7 s, the filter's first output after the reset was stamped 0.08 s, and the wheel odometry's first message 9.75 s.
- **The poses after a reset of the simulation:** the two pose estimates don't start again together. The EKF's reset clears the filter's state, so the EKF's estimated position starts again at 0 m and its estimated heading at 0 rad. The EKF doesn't take over the drive controller's pose. The reset doesn't restart the drive controller, and the drive controller doesn't clear the pose that its odometry has added up. So a reset of the simulation is not a fresh start for both odometries, and the figure of the `odom` frame describes a fresh start only. These statements follow from the code and are not measured in a run, as the collapsed box says.

    ??? info "The code behind the two poses after a reset"
        The statements follow from the functions [`RosFilter::reset()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L161) and [`FilterBase::reset()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L78) of robot_localization 2.7.7, the class [`Odometry`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/include/diff_drive_controller/odometry.h#L59) of [ros_controllers](https://github.com/ros-controls/ros_controllers/tree/0.22.0) 0.22.0 with its methods in [`odometry.cpp`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/odometry.cpp), and [`GazeboRosControlPlugin::Reset()`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/gazebo_ros_control_plugin.cpp#L261) of [gazebo_ros_pkgs](https://github.com/ros-simulation/gazebo_ros_pkgs/tree/2.9.3) 2.9.3.

- **Starting values:** the robot's variances and the validator's time limits are not measured yet. These are the variances that the firmware and the drive controller publish on the robot, and the IMU sample validator's [`max_age`](#check-4-the-stamp-against-the-ros-time) and `max_future`. The [bench checks](driver-bno055.md#bench-checks) measured the IMU's noise at rest only, and measurements while driving still have to show the values that the EKF should use. So on the robot, the filter's weights of the two inputs are a first choice. In the simulation, the IMU's variance describes the Gaussian noise that the [robots' Gazebo plugin](simulation/measurement-to-message.md) adds.
- **Drift:** the pose drifts over time, as with any odometry. The gyroscope helps with the heading, but no input measures the position independently of the wheels, so the position's drift remains. A map-based localization such as amcl corrects the drift in the [`map`](#the-robots-pose-in-the-odom-frame) frame.

## More about robot_localization

- [robot_localization on the ROS Wiki](http://wiki.ros.org/robot_localization): the package's summary page, with links to its API, FAQ and changelog.
- [robot_localization's documentation for Noetic](http://docs.ros.org/en/noetic/api/robot_localization/html/index.html): the state estimation nodes and their parameters, how to prepare the sensor data, how to configure the filters and how to add GPS.
- [cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization) on GitHub: the source code and the issues. The Noetic version is on the [`noetic-devel`](https://github.com/cra-ros-pkg/robot_localization/tree/noetic-devel) branch.
