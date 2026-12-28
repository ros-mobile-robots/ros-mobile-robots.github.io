---
title: "How the Robot Estimates Its Pose"
description: "How the EKF of DiffBot and Remo turns the wheels' and the IMU's measurements into a pose: the frames, the path of the data, prediction, correction and drift."
---

# How the Robot Estimates Its Pose

DiffBot and Remo estimate their pose, the position and the heading on the floor, from how far their wheels turn. This method is called [wheel odometry](../../../theory/modeling-control/odometry.md). With [`ekf:=true`](configuration.md#what-the-launch-files-do-with-ekf), an extended Kalman filter (EKF) also uses the turn rate that the gyroscope in the robot's IMU measures. The overview, [Localization: Wheel Odometry and IMU (EKF)](index.md), shows the estimated path with and without the EKF and how to start the EKF. This page explains how the estimate comes about: the coordinate systems of the pose and the velocity, the way of the values from the sensors to the filter's two outputs, the filter's prediction and correction, and how unsure the filter is of its estimate. It helps to know this before you judge a pose that drifts or change a setting. [Tests of the Localization](tests/index.md) shows how the estimate is checked without the robot.

## The robot's pose in the `odom` frame

The odometry uses two **frames**, which are coordinate systems with a name. <a id="where-the-odom-frame-sits"></a>The figure shows where they sit on the floor, seen from above. It is the scene of [the first figure on the overview](index.md), with the names that ROS uses:

- **The [`odom`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L19) frame:** holds the pose, the position $x$, $y$ and the heading $\theta$. The frame stays at one place. After a fresh start, its origin is where the robot stood when the odometry started.
- **The robot's own frame, [`base_footprint`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L20):** holds the velocity: the forward speed $v_x$, the sideways speed $v_y$ and the yaw rate $\omega_z$, the angular velocity about the upward axis. The wheel odometry sets $v_y$ to 0, because the robots can't drive sideways. The frame moves with the robot. Its origin lies on the floor below the middle of the wheel axle. Its x axis points forward and its y axis to the left, as [REP 103's axis orientation](https://www.ros.org/reps/rep-0103.html#axis-orientation) says for a robot's body.

The position $x$, $y$ says where `base_footprint` lies along the two axes of `odom`. The heading $\theta$ is the angle from the x axis of `odom` to the robot's forward direction. A **transform** gives the position and the orientation of one frame relative to another. The transform [`odom → base_footprint`](#the-two-outputs) holds this pose.

--8<-- "includes/localization-odom-frame.html"

[REP 105's `odom` frame](https://www.ros.org/reps/rep-0105.html#odom) is ROS's convention for such a frame: the robot's pose in the `odom` frame changes smoothly, without jumps, but drifts over time. The `odom` frame itself is fixed in the world. What drifts is the estimate: the odometry's small errors add up, so the estimated pose moves away from the robot's true pose. The gyroscope helps with the heading, but no input measures the position independently of the wheels, so the position's drift remains. [The drift in `odom` and its correction on a map](#the-drift-in-odom-and-its-correction-on-a-map) shows how navigation makes up for the drift. REP 105's section on the [relationship between the frames](https://www.ros.org/reps/rep-0105.html#relationship-between-frames) has a diagram of how the frames `map` and `odom` and the robot's base frame are attached to each other.

The EKF gets two yaw rates, one from the wheels and one from the gyroscope. A [variance](../../../theory/preliminaries/noise-and-covariance.md#the-variance-and-the-standard-deviation) $\sigma^2$ measures how far the readings spread around the expected reading. The filter gives the gyroscope more weight because its yaw-rate variance is smaller than the wheels'. The gyroscope's yaw rate is written $\tilde\omega_z$. The tilde marks an IMU reading, as [The noise of one value](../../../theory/preliminaries/noise-and-covariance.md#the-noise-of-one-value) explains.

The EKF is a node of the [`robot_localization`](http://docs.ros.org/en/noetic/api/robot_localization/html/index.html) package. With [`ekf:=true`](configuration.md#what-the-launch-files-do-with-ekf), it runs and publishes its estimate in two forms, which navigation and RViz use:

- on the topic `/diffbot/odometry/filtered`
- as the transform `odom → base_footprint` on the topic `/tf`

??? info "Reading the code on these pages"
    - <a id="reading-the-code"></a>The excerpts on this page, on [Configuration of the EKF](configuration.md) and on [IMU Sample Validator](validator.md) show fixed revisions: robot_localization 2.7.7, [ros_controllers](https://github.com/ros-controls/ros_controllers/tree/0.22.0) 0.22.0, [gazebo_ros_pkgs](https://github.com/ros-simulation/gazebo_ros_pkgs/tree/2.9.3) 2.9.3, the navigation stack 1.17.3, ROS's [common_msgs](https://github.com/ros/common_msgs/tree/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb) at one commit, and the diffbot repository at the commit of the change that each example describes. The line numbers are those of the original files.
    - The link in the sentence before an excerpt opens that revision and those lines on GitHub.
    - Where a section names a function, a class, a member or a setting of the code, the name links to its line at that revision or to the section that shows it, or the section shows the name in an excerpt. A file name links to the file at a fixed revision, for the diffbot repository at the commit that the example uses.

### The drift in `odom` and its correction on a map

During navigation on a map, a second node makes up for the drift: [amcl](http://wiki.ros.org/amcl) estimates the robot's pose on a known map. The map has a frame of its own, [`map`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml#L18). The origin of `odom` stays where the odometry started. amcl estimates where on the map this place is and which way the axes of `odom` point there. It publishes this estimate as the transform [`map → odom`](https://www.ros.org/reps/rep-0105.html#relationship-between-frames) and corrects it from time to time. While the robot drives, the odometry keeps updating the pose in `odom`. A correction by amcl doesn't change this pose.

To find this transform, amcl compares the laser scan with the walls on the map. The figure shows one correction. Both drawings show the same moment and the same scan. Compare the laser points with the walls:

--8<-- "includes/localization-drift.html"

1. **Before the correction:** in this example, the robot started at the origin of the map and faced along its x axis. amcl hasn't corrected anything yet, so the axes of `odom` still lie on the axes of `map`. The odometry has drifted since the start, and the estimated pose is beside the true pose. The laser measures the walls from the true pose, but ROS places the points from the estimated pose. That's why they lie beside the walls.
2. **After the correction:** amcl has revised where `odom` lies on the map. The estimated path and the estimated pose move with the frame, and the laser points lie on the walls. The pose in `odom` hasn't changed: seen from the origin of `odom`, the robot has the same position and the same heading in both drawings.

The robot's pose on the map consists of two transforms, one after the other:

$$
T_{\text{map} \to \text{base}} = T_{\text{map} \to \text{odom}} \; T_{\text{odom} \to \text{base}}
$$

Here, $T_{A \to B}$ is the pose of the frame $B$ in the frame $A$, and $\text{base}$ stands for the robot's frame `base_footprint`. amcl [calculates and publishes the first transform](https://github.com/ros-planning/navigation/blob/1.17.3/amcl/src/amcl_node.cpp#L1455-L1494) from its pose on the map and the pose in `odom` at the time of the scan. The second transform is the [pose in `odom`](#the-two-outputs). [What the launch files do with `ekf`](configuration.md#what-the-launch-files-do-with-ekf) decides whether the EKF or the drive controller publishes it.

- **When amcl updates its estimate:** after the first scan, amcl normally waits until the robot has moved. It [uses a new scan](https://github.com/ros-planning/navigation/blob/1.17.3/amcl/src/amcl_node.cpp#L1183-L1213) when the pose in `odom` has changed enough since the last update: by more than 0.15 m along the x or the y axis of `odom`, or by more than 0.15 rad, about 9°. [`amcl.launch`]({{ ekf_src_url }}/diffbot_navigation/launch/amcl.launch#L22-L23) sets these limits. A node can also request an update while the robot stands still. Between two updates, the odometry keeps the pose on the map up to date.
- **The pose on the map can jump:** an update can leave it nearly unchanged or move it far. The pose in `odom` has none of these jumps, but it keeps its drift.
- **An error remains:** amcl's pose is an estimate too. The figure leaves this error out.

## The EKF's inputs and outputs

Measurements go into the filter, and an estimate of the robot's motion comes out. Three terms and their symbols describe this. The figures and the formulas on this page use them:

- **The state $\mathbf{x}$:** the values that describe the robot's motion, such as its position, its heading and its velocities. These are the values that the filter is to find out. [The filter's state](#the-filters-state) lists all 15.
- **A measurement $\mathbf{z}$:** the values that one message of a sensor delivers. The index names the sensor: $\mathbf{z}_\text{wheels}$ is a measurement of the wheel odometry, and $\mathbf{z}_\text{IMU}$ is a measurement of the IMU.
- **The estimate $\hat{\mathbf{x}}$:** the filter can't know the true state $\mathbf{x}$. From the measurements, the filter computes its best guess of the state. The hat over the letter marks an estimated value.

A bold letter is a vector: the letter stands for several values at once.

<!-- TODO(theory): link the Robotics Theory page on the Kalman filter from the list above once that page exists, for example theory/state-estimation/gaussian-filters.md with a section on this notation -->

<a id="the-loop"></a>The figure shows the way of the values as a loop, in two variants. The tab **Real robot** shows the loop on the robot. The motor-command path in this tab shows Remo. Its Teensy commands the Adafruit FeatherWing over I2C. DiffBot's motor driver is wired to the Raspberry Pi instead, [through the Grove I2C hub](../../../power-supply.md#diffbot-four-alkaline-cells-and-the-grove-i2c-motor-driver). The node for that path, `motor_driver.py` of the separate `grove_motor_driver` package, is commented out as deprecated in [`minimal.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/minimal.launch#L25-L28), so the launch files at the pinned commit start no node that sends motor commands to it. The tab **Simulation** shows the same loop with Gazebo in the place of the robot's hardware. From the drive controller and the IMU sample validator on, both tabs show the same parts and topics at the same places. The topics' names in the figure leave out their namespace `/diffbot`, so `imu/data_raw` stands for the topic `/diffbot/imu/data_raw`.

Read the figure from the robot at the top down to the filter and to RViz, and then along the dashed arrows back up to the robot:

1. **The sensors:** a blue dot marks where the wheels' angles come from, and an orange square marks the IMU. $v_x$ and $\omega_z$ at the robot show the directions of the forward speed and of the yaw rate.
2. **The way to the filter:** on the real robot, the firmware on the Teensy reads both sensors. In the simulation, Gazebo computes the wheel joints' angles and the IMU sensor's values, and two Gazebo plugins pass them on. A plugin is code that Gazebo loads and runs as a part of itself. The drive controller turns the wheel angles into the wheel odometry's message. The three velocities that the filter fuses from this message are the measurement $\mathbf{z}_\text{wheels}$. The IMU sample validator forwards the IMU's valid samples, the measurement $\mathbf{z}_\text{IMU}$. The label at an arrow names the topic that carries the values.
3. **The filter:** the EKF fuses both measurements into its estimate $\hat{\mathbf{x}}$.
4. **The two outputs:** the EKF publishes the pose and the velocities of its estimate on a topic, and the pose as a transform. Both arrows end in a sketch of RViz with `odom` as its [Fixed Frame](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/visualization_manager.cpp#L176). RViz can show the same two outputs for the real robot and for the simulation. RViz's RobotModel display places the robot where the transform puts it, and an Odometry display keeps arrows at poses of the topic's messages. The dashed line of the transform, the letters at the axes and the heading angle $\theta$ are added in the sketch to explain the pose. RViz doesn't draw them. The sketch shows the same pose as [the figure of the `odom` frame](#where-the-odom-frame-sits).
5. **The way back to the wheels:** the dashed gray arrows show the way of the velocity commands. A velocity command says how fast the robot is to drive forward and how fast the robot is to turn: the target forward speed $v_x^*$ and the target yaw rate $\omega_z^*$. The star marks a target value. A command comes from a teleop node, with which a person steers the robot, or from the planner in `move_base`, the node that computes the commands that lead the robot to a navigation goal. The planner reads the EKF's two outputs, which the thin green arrow at the figure's right edge shows. The drive controller turns each command into two target wheel speeds, the angular velocities $\omega_\text{l}^*$ for the left wheel and $\omega_\text{r}^*$ for the right wheel. On the real robot, the firmware on the Teensy drives the motors so that the wheels reach these speeds. In the simulation, the Gazebo plugin [`gazebo_ros_control`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control) applies a torque $\tau$ to each wheel joint. A torque is the turning effect of a force about an axis, here the joint's axis. The robot moves, the sensors measure the motion, and the loop starts again.

--8<-- "includes/localization-loop.html"

For a step-by-step explanation of the figure, see [Nodes and topics in the localization loop](#nodes-and-topics-in-the-localization-loop).

The formulas below write the two measurements and the published estimate as vectors, with the symbols of the figure and of [the filter's state](#the-filters-state). The position $x$, $y$ is in m, the heading $\theta$ in rad, the speeds $v_x$, $v_y$ in m/s and the yaw rate $\omega_z$ in rad/s. The entries name the quantities in order. Each $\mathbf z$ contains values from its named input, and $\hat{\mathbf x}$ contains the filter's estimates.

The wheel odometry's measurement is the three velocities that the filter fuses from one odometry message:

$$
\mathbf{z}_\text{wheels} = (\,v_x,\ v_y,\ \omega_z\,)
$$

The IMU's measurement is the yaw rate of one validated sample:

$$
\mathbf{z}_\text{IMU} = (\,\tilde\omega_z\,)
$$

The topic carries the estimated pose in the `odom` frame and the estimated velocities in the frame `base_footprint`. With [`two_d_mode`](configuration.md#what-two_d_mode-does), the height, roll, pitch and their velocities stay at 0. The six values that can differ from 0 form this vector:

$$
\hat{\mathbf{x}}_\text{published} = (\,x,\ y,\ \theta,\ v_x,\ v_y,\ \omega_z\,)
$$

The list says more about each part:

- **In, on DiffBot and Remo:** two measurements. The wheel odometry gives the forward speed $v_x$ and the yaw rate $\omega_z$ that the drive controller computes from the wheel encoders, and the sideways speed $v_y$, which the controller sets to 0 for a differential drive. The IMU gives the yaw rate $\tilde\omega_z$ that its gyroscope reports. [Measurement selection and weighting](configuration.md#measurement-selection-and-weighting) says why the filter takes these values.
- **In, possible but not fed here:** robot_localization can fuse any number of inputs of four kinds, which are odometry, poses, velocities and IMUs. robot_localization's page on [preparing the sensor data](http://docs.ros.org/en/noetic/api/robot_localization/html/preparing_sensor_data.html) says what each kind of message has to contain. Examples of such inputs are a GPS position $x$, $y$, a pose $x$, $y$, $\theta$ from a camera, a second IMU, and more odometry, for example visual odometry. A GPS position needs a conversion first, which robot_localization's page on [integrating GPS data](http://docs.ros.org/en/noetic/api/robot_localization/html/integrating_gps.html) describes with the node `navsat_transform_node`. On DiffBot and Remo, the filter gets none of these.
- **The estimate:** robot_localization's state has 15 values. They are the position $x$, $y$, $z$, the orientation as roll, pitch and the heading $\theta$, the linear velocity $v_x$, $v_y$, $v_z$, the angular velocity $\omega_x$, $\omega_y$, $\omega_z$ and the linear acceleration $a_x$, $a_y$, $a_z$. `two_d_mode` keeps the height $z$, roll, pitch, their velocities $v_z$, $\omega_x$, $\omega_y$ and the vertical acceleration $a_z$ at 0, for a robot on a flat floor. Of what remains, the topic's message carries $x$, $y$, $\theta$, $v_x$, $v_y$ and $\omega_z$. The accelerations $a_x$ and $a_y$ stay inside the filter.
- **Out:** the filter publishes its estimate in two forms, because ROS nodes get a robot's motion in two ways. [The two outputs](#the-two-outputs) explains both forms and names the nodes that read each.

### The two outputs

- **The topic `/diffbot/odometry/filtered`:** carries the pose and the velocities of the filter's estimate, with their [covariances](../../../theory/preliminaries/noise-and-covariance.md#the-covariance-matrix-and-its-ellipse), as a [`nav_msgs/Odometry`](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/Odometry.html) message. The message has the pose $x$, $y$, $\theta$ in the `odom` frame and the velocities $v_x$, $v_y$, $\omega_z$ in the robot's frame `base_footprint`. The message stores the heading $\theta$ as a [yaw-only quaternion](../../../theory/preliminaries/quaternions.md#the-yaw-alone). The message has no field for the accelerations of the filter's state. A node that needs the velocities or the uncertainty subscribes to this topic.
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

- **The topic:** the local planner that `move_base` and Move Base Flex load, by default [`DWAPlannerROS`](https://github.com/ros-planning/navigation/blob/1.17.3/dwa_local_planner/include/dwa_local_planner/dwa_planner_ros.h#L66), reads the robot's current velocities from the topic `/diffbot/odometry/filtered`: $v_x$, $v_y$ and $\omega_z$, the message's fields `twist.twist.linear.x`, `twist.twist.linear.y` and `twist.twist.angular.z`. [The planners' odometry topic](configuration.md#the-planners-odometry-topic) shows the launch files' lines that select this topic. RViz can show the topic's poses with an Odometry display, as in [Comparing the two odometries](index.md#comparing-the-two-odometries).
- **The transform:** everything that asks TF where the robot is. RViz places the robot in its view with the transform. amcl, which localizes the robot on a map, asks TF for the robot's pose in the `odom` frame. The planners' costmaps ask TF for the robot's pose in their own frames, the local costmap in `odom` and the global costmap in `map`. Each of these requests passes through the transform `odom → base_footprint`.

The planner's subscriber is the function [`odomCallback()`](https://github.com/ros-planning/navigation/blob/1.17.3/base_local_planner/src/odometry_helper_ros.cpp#L48) of the class [`OdometryHelperRos`](https://github.com/ros-planning/navigation/blob/1.17.3/base_local_planner/include/base_local_planner/odometry_helper_ros.h#L48), which copies the three velocities and [`child_frame_id`](configuration.md#the-messages-and-their-fields) from each message, as [lines 48–59 of `odometry_helper_ros.cpp`](https://github.com/ros-planning/navigation/blob/1.17.3/base_local_planner/src/odometry_helper_ros.cpp#L48-L59) in the navigation stack 1.17.3 show:

??? quote "odometry_helper_ros.cpp, lines 48–59: the velocities that the local planner reads"
    ```cpp linenums="48"
    --8<-- "https://raw.githubusercontent.com/ros-planning/navigation/1.17.3/base_local_planner/src/odometry_helper_ros.cpp:48:59"
    ```

## Nodes and topics in the localization loop

This section goes through the nodes and the topics of [the loop figure](#the-loop), in the figure's order, and says where the real robot and the simulation differ. On the way to the filter, the data takes two branches that meet at the EKF. The wheels' angles pass the drive controller, step 2 of the list. The IMU's samples pass the IMU sample validator, step 3. The sensors', the odometry's and the commands' topics are in the [`/diffbot`](#the-loop) namespace. The transform is published on the global topic [`/tf`](#the-two-outputs).

1. **The source of the sensors' values:** the real robot and the simulation differ here.

    - **Real robot:** the firmware on the Teensy reads the wheel encoders and the BNO055. [rosserial](../../../processing_units/teensy-mcu.md#other-boards-such-as-an-arduino), the connection between the Teensy and the robot's single-board computer (SBC), turns what the firmware sends into ROS topics. The firmware publishes the wheels' angles and the wheels' angular velocities $\omega_\text{l}$ and $\omega_\text{r}$, in rad/s, on the topic [`/diffbot/measured_joint_states`](../../../development/simulation-test.md#on-the-real-robot). The firmware publishes the IMU's samples on the topic [`/diffbot/imu/data_raw`](../driver-bno055.md#what-the-firmware-publishes) at 50 Hz, as [IMU: Bosch BNO055](../driver-bno055.md) explains.
    - **Simulation:** Gazebo computes the wheel joints' angles and the IMU sensor's values. The Gazebo plugin [`gazebo_ros_control`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control) reads the wheel joints' angles inside Gazebo, without a topic. The IMU sensor's plugin publishes the topic [`/diffbot/imu/gazebo`](../simulation/measurement-to-message.md#the-header-and-publishing), and the small adapter [`imu_raw_adapter.py`](../simulation/measurement-to-message.md#part-3-the-adapter) republishes its samples on the topic `/diffbot/imu/data_raw`, as [IMU: Simulation](../simulation/index.md) explains.

2. **The wheels' branch, the drive controller:** [`mobile_base_controller`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml#L23), a [diff_drive_controller](http://wiki.ros.org/diff_drive_controller), computes the wheel odometry from the wheels' angles and publishes the wheel odometry on the topic [`/diffbot/mobile_base_controller/odom`](#the-ekfs-inputs-and-outputs). On the real robot, the drive controller runs in the node [`diffbot_base`](../../diffbot_base/low-level.md#ros-control-high-level-hardware-interface-for-a-differential-drive-robot), whose hardware interface takes the wheels' angles from the topic `/diffbot/measured_joint_states`. In the simulation, the drive controller runs inside Gazebo, in `gazebo_ros_control`. With the EKF on, the drive controller doesn't publish the transform [`odom → base_footprint`](configuration.md#what-the-launch-files-do-with-ekf). Two nodes that publish the same transform would make the robot's pose jump between their two estimates.
3. **The IMU's branch, the IMU sample validator:** the node [`imu_validator.py`]({{ ekf_test_src_url }}/diffbot_control/scripts/imu_validator.py) subscribes to the topic `/diffbot/imu/data_raw`. The validator checks each sample against what this EKF configuration needs and forwards the valid samples on the topic [`/diffbot/imu/data_validated`](validator.md), with their stamps and values unchanged. [The IMU sample validator](validator.md) lists its checks.
4. **The EKF:** the node [`/diffbot/ekf_localization`](configuration.md#launch-files-and-the-nodes-they-start) subscribes to the wheel odometry on the topic `/diffbot/mobile_base_controller/odom` and to the validated samples on the topic `/diffbot/imu/data_validated`. The EKF fuses the two. The EKF publishes the filtered odometry on the topic `/diffbot/odometry/filtered` and the transform `odom → base_footprint` on the topic `/tf`.
5. **The readers of the two outputs:** RViz can show both outputs, as in the figure's sketch, for the real robot and for the simulation alike. To see the poses in RViz, first set the Fixed Frame to `odom`, because the navigation's RViz configuration starts with `map`. For the EKF's path alone, follow step 3 of [Try it in the simulation](index.md#try-it-in-the-simulation), and apply the settings and checks of steps 5 and 6 to that display. To compare both paths, follow steps 3 to 6. The steps are the same for the real robot. The planner in [`move_base`](configuration.md#the-planners-odometry-topic) or in Move Base Flex reads both outputs too. [The two outputs](#the-two-outputs) names every node that reads them.
6. **The velocity commands:** a node that wants the robot to move publishes [`geometry_msgs/Twist`](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html) messages on the topic [`/diffbot/mobile_base_controller/cmd_vel`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L356). The drive controller subscribes to this topic and uses two values of a command: [`linear.x`](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html), the target forward speed $v_x^*$ in m/s, and `angular.z`, the target yaw rate $\omega_z^*$ in rad/s. The launch files of the diffbot repository start three kinds of nodes that publish commands:

    - **A teleop node for the keyboard:** [`keyboard_teleop.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/keyboard_teleop.launch) starts [`teleop_twist_keyboard`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/README.md#L19-L44), which turns key presses into commands.
    - **A teleop window:** in the simulation, [`diffbot_control.launch`]({{ ekf_src_url }}/diffbot_control/launch/diffbot_control.launch) starts [`rqt_robot_steering`](https://github.com/ros-visualization/rqt_robot_steering/blob/0.5.14/src/rqt_robot_steering/robot_steering.py#L69-L72), a window with sliders to drive the robot.
    - **The planner:** `move_base` and Move Base Flex compute the commands that lead the robot to a goal. With `ekf:=true`, the planner reads the EKF's two outputs, so the EKF's estimate is part of the loop. [The planners' odometry topic](configuration.md#the-planners-odometry-topic) shows the lines that connect the planner to both topics.

    The EKF doesn't read the velocity commands. [robot_localization](https://docs.ros.org/en/noetic/api/robot_localization/html/index.html) can use the commands in its prediction with the setting [`use_control`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L924), whose default is `false`, as robot_localization's [description of `use_control`](https://docs.ros.org/en/noetic/api/robot_localization/html/state_estimation_nodes.html#use-control) says. [`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) doesn't set `use_control`, so the figure has no arrow from the commands to the EKF.

7. **The way back to the wheels:** the drive controller first limits the command's velocities and accelerations to the limits in [`diffbot_control.yaml`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml). From the limited command, the drive controller computes two target wheel speeds in rad/s, the angular velocities $\omega_\text{l}^*$ for the left wheel and $\omega_\text{r}^*$ for the right wheel:

    $$
    \omega_\text{l}^* = \frac{v_x^* - \omega_z^* \, b_c / 2}{r}, \qquad \omega_\text{r}^* = \frac{v_x^* + \omega_z^* \, b_c / 2}{r}
    $$

    $b_c$ is the configured wheel separation and $r$ is the wheel radius, both in m. The controller also uses $b_c$ for the wheel odometry. The real robot and the simulation differ in what happens to the two targets.

    - **Real robot:** the hardware interface in the node `diffbot_base` publishes the two targets on the topic `/diffbot/wheel_cmd_velocities`. The firmware on the Teensy receives them through rosserial. On Remo, for each motor, a [proportional–integral–derivative (PID) controller](../../diffbot_base/pid.md) in the firmware compares the wheel's target with the wheel's angular velocity that the encoder measures, $\omega_\text{l}$ or $\omega_\text{r}$, and sets the motor driver's output for this motor. [Low-Level PID Approach](../../diffbot_base/low-level.md) explains the firmware.
    - **Simulation:** `gazebo_ros_control` gets the two targets inside Gazebo, without a topic. For each wheel joint, a PID controller of `gazebo_ros_control` compares the target with the joint's angular velocity and applies a torque $\tau$ in N m to the joint. [Turning a wheel-speed command into torque](../../../theory/modeling-control/wheel-dynamics-simulation.md#turning-a-wheel-speed-command-into-torque) explains this PID controller. The controller's gains are in the robot's [`pid.yaml`]({{ ekf_src_url }}/diffbot_control/launch/diffbot_control.launch#L24-L25), for Remo [`diffbot_control/config/remo/pid.yaml`]({{ ekf_src_url }}/diffbot_control/config/remo/pid.yaml).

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

[`ekf.launch`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch) in [`diffbot_control`](../../../diffbot_control.md) starts the validator and the EKF, for the robot and the simulation alike.

## The prediction and the correction

To **fuse** means that the filter corrects its estimate $\hat{\mathbf{x}}$ with a measurement $\mathbf{z}$. One measurement can hold several values, for example the wheel odometry's three velocities, and the filter uses them together in one correction. Each value counts by its certainty. The filter computes the weights from two uncertainties: the covariance of the measurement, which holds the variance $\sigma^2$ of each of its values, and the covariance of the filter's own estimate. The smaller a measured value's variance is next to the estimate's uncertainty, the closer the estimate moves to the measured value.

After its first measurement, the filter repeats two steps for every measurement that is newer than the measurement before:

1. **Prediction:** the filter moves its estimate forward to the time of the next measurement, with a model of how the robot moves. The model carries the previous uncertainty through the motion. The filter then adds process noise for the elapsed time, the uncertainty of the model itself, as [The covariance in the prediction](validator.md#the-covariance-in-the-prediction) shows.
2. **Correction:** the filter fuses the measurement. The uncertainty of the fused values shrinks.

For a measurement that is not newer, the filter skips the prediction, as [Why the EKF needs the validator](validator.md#why-the-ekf-needs-the-validator) explains.

The paper on robot_localization, [A Generalized Extended Kalman Filter Implementation for the Robot Operating System](http://docs.ros.org/en/noetic/api/robot_localization/html/_downloads/1c51b4cda4ceb8a27476715a980a5ec2/robot_localization_ias13_revised.pdf) by Moore and Stouch, gives the formulas of both steps.

<!-- TODO(theory): link the Robotics Theory page on the Kalman filter, the EKF and the UKF here once that page exists, for example theory/state-estimation/gaussian-filters.md with its sections on the prediction and the correction -->

### The filter's state

robot_localization's filter estimates 15 variables, its **state** $\mathbf{x}$:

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

The position and the orientation are the robot's pose in the filter's [`world_frame`](configuration.md#the-other-settings), here `odom`. The velocities and the acceleration are in the robot's own frame, the filter's `base_link_frame`, here `base_footprint`. The yaw rate $\omega_z$ is the rate at which the heading $\theta$ changes.

## The covariance ellipse in RViz

An [Odometry display](index.md#comparing-the-two-odometries) also draws how unsure each pose is. Its setting Covariance has two parts. Position draws the [covariance ellipse](../../../theory/preliminaries/noise-and-covariance.md#the-covariance-ellipse) of the position, which the Noise and Covariance page explains. Orientation draws the uncertainty of the orientation. For the position, RViz 1.14.26 draws this:

- **The shape:** an ellipsoid whose semi-axes lie along its principal axes and are one standard deviation long. The function [`computeShapeScaleAndOrientation3D()`](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/covariance_visual.cpp#L100-L137) calculates the lengths and the directions from the position's 3 × 3 covariance matrix.
- **[Scale](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/covariance_property.cpp#L68-L71):** this setting under Position multiplies the semi-axes. Its default 1 shows one standard deviation.
- **The flat shape:** RViz draws a flat ellipse of $x$ and $y$ only when three variances of the pose are all 0 or less: those of the height $z$, the roll and the pitch. The roll and the pitch are the rotations about the x and the y axis, as [Roll, pitch and yaw](../../../theory/preliminaries/quaternions.md#roll-pitch-and-yaw) on the Quaternions page explains. The variable [`pose_2d_`](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/covariance_visual.cpp#L338) holds that decision. A robot on a level floor isn't enough: the message's three variances decide. In the run below, the EKF's messages had small positive variances there, at most 10⁻⁶ m² and 10⁻⁶ rad², so RViz drew an ellipsoid. A view from straight above shows the ellipsoid's outline, which is the ellipse of $x$ and $y$.
- **One shape for each arrow:** every arrow that the display keeps has its own shape. With Keep at 1, the display shows only the newest pose that the display accepted, with its ellipse.

The picture shows the EKF's ellipse at three moments of one drive, for the simulated Remo with `ekf:=true`. The robot stood still for 18 s. Then the commands were 4 s straight ahead at 0.2 m/s and 6 s of a left arc at 0.2 m/s with a yaw rate of 0.5 rad/s. Both displays in the picture show the EKF's topic `/diffbot/odometry/filtered`. One draws the ellipse, with Keep 1, both tolerances at 0, Position with Scale 1, and Orientation switched off. The other draws the path as small green arrows. The views look straight down, with $x$ to the right and $y$ up. The values in the list below the picture are the EKF's estimates, from the messages that were recorded in the same run:

<figure markdown="span">
![Three views of RViz from above. At the start, a purple circle of about 1 m radius lies around the robot. After the straight piece, the shape is an ellipse that is longer across the path than along the path. After the left arc, the ellipse is larger and tilted, with the robot in its middle.](../images/localization-rviz-covariance.png){ width="720" }
<figcaption>RViz from above at three moments of one drive in the simulation. The purple shape is the EKF's position covariance at one standard deviation. The grid's cells are 0.5 m wide. The labels, the axes and the scale bar are drawn over the screenshots. The run was in a container of the dev container's image, at the commit <code>27d72a4</code> of the diffbot repository.</figcaption>
</figure>

- **At the start of the drive:** a circle with a radius of 0.95 m. The variances of $x$ and $y$ are both 0.90 m², and their covariance is 0.
- **After the straight piece:** the estimated position is 0.76 m along $x$. The ellipse is stretched across the path. Its semi-axes are 1.33 m along $y$ and 1.05 m along $x$.
- **After the arc:** the estimated position is 0.82 m along $x$ and 0.56 m along $y$. The ellipse is turned. Its semi-axes are 1.61 m and 1.21 m, and its long axis lies at −54° to the $x$ axis. The covariance of $x$ and $y$ is −0.53 m², a correlation of −0.27.

The filter's configuration explains the size of the ellipse and can explain its direction:

- **The size:** the filter fuses only velocities, as [The two lists](configuration.md#the-two-lists) shows. The wheels' velocities and the IMU's yaw rate don't say where the robot is or which way the robot faces. Each time the filter moves its estimate forward in time, its prediction step, the filter adds process noise to the variances of its estimate. The process noise is the uncertainty of the filter's motion model, and [The prediction and the correction](#the-prediction-and-the-correction) explains the filter's two steps. [`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) leaves `process_noise_covariance` at its default, which robot_localization 2.7.7 sets in [`processNoiseCovariance_`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L116-L131): 0.05 m² per second for $x$ and for $y$, and 0.06 rad² per second for the heading $\theta$. In this run, the variances of the standing robot grew at these rates, to 0.90 m² after 18 s. So the ellipse shows what this filter assumes about its own estimate. The ellipse doesn't show how far the estimate is from the true position. In the four drives with a wrong wheel separation in [The estimated path with and without the EKF](index.md#the-estimated-path-with-and-without-the-ekf), the EKF's position ended 2.6 to 5.3 mm from Gazebo's true position. In a separate turn in place, an automated test, [The EKF in Gazebo](tests/gazebo.md), checks that the EKF's change in heading is within 0.05 rad of Gazebo's true turn.
- **The direction:** the filter is unsure of the heading $\theta$ too. At the start of the drive, the heading's variance was 1.08 rad², a standard deviation of 1.04 rad. A robot that faces another way than estimated drives to another place: its path turns about the path's start. That moves the position across the path. The picture fits this reason: after the arc, the ellipse's long axis lies nearly at a right angle to the line from the start to the robot, which points at 34°. One drive can't show how much of the stretch the heading causes.

The wheel odometry's covariance never changes. Every message of the wheel odometry carries the drive controller's setting [`pose_covariance_diagonal`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml#L36), with 0.001 m² for $x$, $y$ and $z$. A display of that topic with Covariance on would draw a sphere with a radius of about 3.2 cm.

**An ellipse that stays the same at rest:** with the display's default tolerances, the ellipse of a standing robot can stay as it is, although the covariance in the messages grows. After the first arrow, the display's [`processMessage()`](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L257) function compares each new pose with the last accepted pose. The excerpt shows this test, from [`odometry_display.cpp`, lines 295–299](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/odometry_display.cpp#L295-L299). In the excerpt, `last_position` and `last_orientation` are the pose of the last accepted message, and `current_position` and `current_orientation` are the pose of the new message. Look at the two `<` comparisons and the `&&` between them:

```cpp title="odometry_display.cpp: the test that skips a message" linenums="295"
--8<-- "https://raw.githubusercontent.com/ros-visualization/rviz/1.14.26/src/rviz/default_plugin/odometry_display.cpp:295:299"
```

The function returns without drawing when the position has moved less than the Position Tolerance and the orientation has turned less than the Angle Tolerance. The ellipse then stays that of the last accepted message. A distance is never below 0. So with one of the two tolerances at 0, this test never skips a message. The display still needs finite numbers in the message and a transform into the Fixed Frame. In a run with a Position Tolerance of 0.001 m and an Angle Tolerance of 0.001 rad, RViz drew a circle with a radius of 0.78 m at the start of the drive, while the newest message had a standard deviation of 0.96 m.
