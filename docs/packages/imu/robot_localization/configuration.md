---
title: "Configuration of the EKF"
description: "Which launch file starts the EKF of DiffBot and Remo, which values of the wheel odometry and the IMU it fuses, and what each setting in ekf.yaml means."
---

# Configuration of the EKF

Two things decide what the extended Kalman filter (EKF) of DiffBot and Remo does. The launch files decide whether the filter runs. They also decide which node publishes the [transform `odom → base_footprint`](#what-the-launch-files-do-with-ekf), from which other nodes read the robot's pose, its position and heading. While the filter runs, it publishes this transform. Without the filter, the drive controller does. The drive controller sends its own pose on its odometry topic in both cases. The file [`ekf.yaml`](#what-the-filter-fuses) decides which measurements the filter uses and how. This page explains both, for a reader who wants to change a launch file or a setting. [How the Robot Estimates Its Pose](pose-estimation.md) explains the filter itself, and its box [Reading the code](pose-estimation.md#reading-the-code) names the revisions of the excerpts.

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
    In the [robot container](../../../processing_units/robot-container/usage.md), Docker Compose starts [`bringup.launch`]({{ ekf_src_url }}/diffbot_bringup/launch/bringup.launch) for you, without [`ekf`](#what-the-launch-files-do-with-ekf), as the `bringup` service's command in [`compose.yaml`]({{ ekf_src_url }}/.docker/robot/compose.yaml) says. So `robot_state_publisher` runs there and the EKF is off. The container's settings have no switch for the EKF. The issue [Robot container: a setting that starts the bringup with the EKF (diffbot#202)](https://github.com/ros-mobile-robots/diffbot/issues/202) asks for such a setting. Don't start a second bringup by hand next to the container's.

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

For the simulation without navigation, choose one of two launch files. To simulate Remo without RViz, run [`diffbot_gazebo/launch/diffbot.launch`]({{ ekf_switch_src_url }}/diffbot_gazebo/launch/diffbot.launch) in the [dev container](../../../development/dev-container.md#in-the-container) on your development PC.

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

`diffbot_gazebo/launch/diffbot.launch` also includes [`diffbot_view.launch`]({{ ekf_switch_src_url }}/diffbot_gazebo/launch/diffbot_view.launch) directly. The diagram omits that branch. To start Gazebo, `diffbot_view.launch` includes [`empty_world.launch`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros/launch/empty_world.launch) from [gazebo_ros](https://github.com/ros-simulation/gazebo_ros_pkgs/tree/2.9.3/gazebo_ros). `diffbot_view.launch` also starts the adapter [`imu_raw_adapter.py`](../simulation/measurement-to-message.md#part-3-the-adapter) and the node that puts the robot into Gazebo. Gazebo runs the drive controller.

To open RViz with the same simulation, use [diffbot `27d72a4` or another version that forwards `ekf`](../robot_localization.md#running-it). Run [`diffbot_control/launch/diffbot.launch`]({{ ekf_switch_src_url }}/diffbot_control/launch/diffbot.launch) instead.

```console
roslaunch diffbot_control diffbot.launch model:=remo ekf:=true
```

Only the first launch file in the figure changes. `diffbot_control/launch/diffbot.launch` includes the same two files, `diffbot_view.launch` and `diffbot_control.launch`, and passes `ekf` to `diffbot_control.launch`. RViz is the only extra node. [What RViz shows with the EKF](../robot_localization.md#what-rviz-shows-with-the-ekf) explains how RViz places the robot in the window.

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

Line 27 connects the planner's output in the same way. The planner publishes its velocity commands on a topic named `cmd_vel`. Line 27 remaps this name to the topic of `cmd_vel_topic`, `/diffbot/mobile_base_controller/cmd_vel`, to which the drive controller subscribes. [The loop figure](pose-estimation.md#the-loop) shows both connections.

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

## What the filter fuses

[`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) configures the filter. For each input, a list of 15 booleans says which values of the input's messages the filter fuses: [`odom0_config`](#the-two-lists) for the wheel odometry and `imu0_config` for the IMU. The 15 booleans stand for the 15 variables of [the filter's state](pose-estimation.md#the-filters-state). To fuse means that the filter corrects its estimate with a measurement, as [The prediction and the correction](pose-estimation.md#the-prediction-and-the-correction) explains.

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

??? info "The 15 places of both lists, one by one"
    The two lists have the same order, which is the order of the filter's state. The table counts the places from 1. The columns "Wheels" and "IMU" hold the values of `odom0_config` and `imu0_config`. The last column says how the filter gets its estimate of the variable. A prediction moves the estimate forward in time, and a correction pulls it towards a measurement:

    | Place | Variable | Wheels | IMU | How the filter estimates this variable |
    |:--|:--|:--|:--|:--|
    | 1 | $x$ (m) | `false` | `false` | The prediction, from the last position, the heading, the velocities and the accelerations |
    | 2 | $y$ (m) | `false` | `false` | The prediction, in the same way as for $x$ |
    | 3 | $z$ (m) | `false` | `false` | `two_d_mode` keeps it at 0 |
    | 4 | roll (rad) | `false` | `false` | `two_d_mode` keeps it at 0 |
    | 5 | pitch (rad) | `false` | `false` | `two_d_mode` keeps it at 0 |
    | 6 | heading $\theta$ (rad) | `false` | `false` | The prediction, from the last heading and the yaw rate. A correction of the yaw rate can change it too |
    | 7 | $v_x$ (m/s) | **`true`** | `false` | Corrected with the wheel odometry's `twist.twist.linear.x` |
    | 8 | $v_y$ (m/s) | **`true`** | `false` | Corrected with the wheel odometry's `twist.twist.linear.y`, which is 0 |
    | 9 | $v_z$ (m/s) | `false` | `false` | `two_d_mode` keeps it at 0 |
    | 10 | $\omega_x$ (rad/s) | `false` | `false` | `two_d_mode` keeps it at 0 |
    | 11 | $\omega_y$ (rad/s) | `false` | `false` | `two_d_mode` keeps it at 0 |
    | 12 | $\omega_z$ (rad/s) | **`true`** | **`true`** | Corrected with the wheel odometry's `twist.twist.angular.z` and with the IMU's `angular_velocity.z`, one after the other |
    | 13 | $a_x$ (m/s²) | `false` | `false` | The prediction keeps the last value. A correction of $v_x$ can change it. The IMU measures an acceleration along $x$, but `imu0_config` leaves it out |
    | 14 | $a_y$ (m/s²) | `false` | `false` | As for $a_x$, with $v_y$ and the acceleration along $y$ |
    | 15 | $a_z$ (m/s²) | `false` | `false` | `two_d_mode` keeps it at 0 |

    A [correction](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L159-L197) can also change a variable that the filter didn't measure directly. For example, when the measured yaw rate differs from the prediction, the filter can adjust both the yaw rate and the heading. The filter's covariance connects the two.

The filter fuses four values, the four cells with a check mark in the figure. The list below describes each of the four values with three entries:

- **Message field:** the field of the input's message that carries the value, of a [`nav_msgs/Odometry`](#the-messages-and-their-fields) message for the wheel odometry and of a `sensor_msgs/Imu` message for the IMU.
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

    The field `twist` has the type `geometry_msgs/TwistWithCovariance`, which holds the velocities and their covariance, as [`TwistWithCovariance.msg`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TwistWithCovariance.msg) defines:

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

- **`header.stamp`:** on the robot, the time when the [firmware started to read]({{ ekf_src_url }}/diffbot_firmware/lib/imu/imu_publisher.h#L174-L187) the BNO055, because the sensor doesn't report when it measured. In the simulation, the [time of the IMU sensor's update](../simulation/measurement-to-message.md#the-header-and-publishing).
- **`header.frame_id`:** the frame of the values, here `imu_link`.
- **`angular_velocity`:** the angular velocity about the three axes of `imu_link`. After the rotation into `base_footprint`, its z component is the reported yaw rate $\tilde\omega_z$.
- **[`angular_velocity_covariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/sensor_msgs/msg/Imu.msg#L21):** the covariance of the angular velocity, 9 numbers.

The filter doesn't read the sample's `orientation` and `linear_acceleration`, because `imu0_config` fuses no orientation and no acceleration.

#### The variances

Each input's message carries the uncertainties of its values as a covariance matrix. The variance $\sigma^2$ of each value lies on the matrix's diagonal. An element off the diagonal is a covariance: its sign says whether the errors of two different values tend to go up and down together, or one up while the other goes down. For the IMU's reported angular velocity $\tilde{\boldsymbol\omega}$, the matrix is:

$$
\boldsymbol\Sigma_{\boldsymbol\omega} = \begin{pmatrix}
\sigma^2_{\omega_x} & \sigma_{\omega_x \omega_y} & \sigma_{\omega_x \omega_z} \\
\sigma_{\omega_y \omega_x} & \sigma^2_{\omega_y} & \sigma_{\omega_y \omega_z} \\
\sigma_{\omega_z \omega_x} & \sigma_{\omega_z \omega_y} & \sigma^2_{\omega_z}
\end{pmatrix}
$$

The message stores the matrix as an array, row by row, as the comments in its definition say ([The messages and their fields](#the-messages-and-their-fields)). With $n$ rows and $n$ columns, counted from 0, the element in row $i$ and column $j$ has the index $k = n\,i + j$ in the array. [The covariance matrix and its ellipse](../../../theory/preliminaries/noise-and-covariance.md#the-covariance-matrix-and-its-ellipse) on the Noise and Covariance page explains the matrix, and [How ROS messages store a covariance](../../../theory/preliminaries/noise-and-covariance.md#how-ros-messages-store-a-covariance) explains the order of its elements in the array.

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
| The IMU on the robot: the firmware's setting `angular_velocity_variance` for each axis, a starting value. [What the firmware publishes](../driver-bno055.md#what-the-firmware-publishes) on the BNO055 page lists the firmware's settings | $\sigma$ = 0.02 rad/s | $\sigma^2$ = 4 · 10⁻⁴ (rad/s)² |
| The IMU in the simulation: the noise that the robots' Gazebo plugin adds to each axis, its parameter [`gaussianNoise`]({{ ekf_src_url }}/diffbot_description/urdf/include/common_sensors.xacro#L251) in DiffBot's `common_sensors.xacro` and in Remo's [`common_sensors.xacro`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/include/common_sensors.xacro#L261). The plugin publishes its square | $\sigma$ = 0.005 rad/s | $\sigma^2$ = 2.5 · 10⁻⁵ (rad/s)² |
| Measured: Remo's BNO055 at rest, the gyroscope's three axes in two recordings of 180 s, as [Results on Remo](../driver-bno055.md#results-on-remo) on the BNO055 page lists. [Measure IMU Bias and Noise at Rest](../noise-at-rest.md) shows how to make and evaluate such a recording | $s$ = 0.0005 to 0.0008 rad/s | $s^2$ = 2 to 7 · 10⁻⁷ (rad/s)² |

Across the six axis variances from Remo's two recordings at rest, the firmware's setting is about 600 to 1,800 times the measured variance. [From the report to the EKF](../driver-bno055.md#from-the-report-to-the-ekf) follows the yaw rate's measured variance to this setting. The starting value stays for now, because driving adds vibration and drift, which a recording at rest doesn't show.

#### The frames

The filter turns every velocity into its [`base_link_frame`](#the-other-settings), here `base_footprint`, before the filter fuses the value:

- **The wheel odometry's velocities $v_x$, $v_y$ and $\omega_z$:** a [`nav_msgs/Odometry`](#the-messages-and-their-fields) message names the frame of its velocities in `child_frame_id`, which is `base_footprint` already. So the filter takes the three velocities as they are.
- **The IMU's angular velocity $\tilde{\boldsymbol\omega} = (\tilde\omega_x, \tilde\omega_y, \tilde\omega_z)$:** a `sensor_msgs/Imu` message names its frame in `header.frame_id`, here `imu_link`. The filter rotates the angular velocity into `base_footprint` with the transform from TF. In the URDF models of both robots, the z axis of `imu_link` points up like the robot's z axis. So the rotation leaves the yaw rate $\tilde\omega_z$, the field `angular_velocity.z`, as it is.

The collapsed box shows where robot_localization 2.7.7 reads these fields and frames.

??? quote "ros_filter.cpp: the velocities of an odometry message and of an IMU sample"
    robot_localization passes the wheel odometry's velocities on with the frame `child_frame_id` and the target frame `baseLinkFrameId_`, the filter's `base_link_frame`, as [lines 1794–1804 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L1794-L1804) show:

    ```cpp linenums="1794"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:1794:1804"
    ```

    For an IMU sample, robot_localization copies `angular_velocity` and the nine elements of `angular_velocity_covariance` into a velocity measurement with the same target frame, as [lines 558–574 of `ros_filter.cpp`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L558-L574) show:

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

## The other settings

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

    Between two wheel messages, the IMU's samples at 50 Hz keep the prediction and the correction going. So the estimate's yaw rate $\hat\omega_z$ follows the gyroscope at the nominal 50 Hz, while the wheels correct the forward speed $v_x$ only when a wheel message arrives. The [stepped-clock test at the robot's rates](tests/stepped-clock.md#the-robots-rates-robot_rates) checks this, and what the filter publishes when the IMU stops. On Remo, the [bench checks](../driver-bno055.md#bench-checks) measured the IMU at 50.0 Hz and the firmware's joint states at 20.0 Hz. The wheel odometry's rate isn't measured on the robot yet. The issue [Base: measure the control loop's rate on the robot, then decide (diffbot#218)](https://github.com/ros-mobile-robots/diffbot/issues/218) tracks that measurement.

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

## Limits

These limits come from the settings, from robot_localization's code and from the drive controller:

- **A clock that goes back:** the filter recovers differently on the robot and in the simulation. In the simulation, the filter starts over. On the robot, the filter ignores each input until the input's stamps have caught up. The reason is [robot_localization](https://docs.ros.org/en/noetic/api/robot_localization/html/index.html)'s code, which starts over only with simulated time, as [`reset_on_time_jump`](#the-other-settings) in "The other settings" shows. So on the robot, a clock that goes back pauses the filter's inputs for as long as the clock went back.
- **The wheel odometry after a reset of the simulation:** the drive controller's odometry pauses. [`/gazebo/reset_simulation`](../simulation/plugin.md#publishing-again-after-a-reset) sets the simulation's clock back to zero. The simulated IMU, the validator and the filter go on from the new time right away. [The reset test](../simulation/tests.md#the-reset-test) saves the IMU's sample count just before it requests the reset and checks that at least ten later samples have stamps below 1 s. In a recorded run, the first samples after the reset were stamped 0.020, 0.040 and 0.060 s. [`diff_drive_controller`](pose-estimation.md#how-it-fits-together) publishes again only when the clock has passed [`last_state_publish_time_`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/include/diff_drive_controller/diff_drive_controller.h#L107), the time of its last message from before the reset, as the [excerpt of `diff_drive_controller.cpp`](#the-other-settings) shows. Until then, the filter gets the IMU's yaw rate but no wheel speeds. In a test run that was reset after 9.7 s, the filter's first output after the reset was stamped 0.08 s, and the wheel odometry's first message 9.75 s.
- **The poses after a reset of the simulation:** the two pose estimates don't start again together. The EKF's reset clears the filter's state, so the EKF's estimated position starts again at 0 m and its estimated heading at 0 rad. The EKF doesn't take over the drive controller's pose. The reset doesn't restart the drive controller, and the drive controller doesn't clear the pose that its odometry has added up. So a reset of the simulation is not a fresh start for both odometries, and [the figure of the `odom` frame](pose-estimation.md#where-the-odom-frame-sits) describes a fresh start only. These statements follow from the code and are not measured in a run, as the collapsed box says.

    ??? info "The code behind the two poses after a reset"
        The statements follow from the functions [`RosFilter::reset()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L161) and [`FilterBase::reset()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L78) of robot_localization 2.7.7, the class [`Odometry`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/include/diff_drive_controller/odometry.h#L59) of [ros_controllers](https://github.com/ros-controls/ros_controllers/tree/0.22.0) 0.22.0 with its methods in [`odometry.cpp`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/odometry.cpp), and [`GazeboRosControlPlugin::Reset()`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/2.9.3/gazebo_ros_control/src/gazebo_ros_control_plugin.cpp#L261) of [gazebo_ros_pkgs](https://github.com/ros-simulation/gazebo_ros_pkgs/tree/2.9.3) 2.9.3.

- **Starting values:** the robot's variances and the validator's time limits are not measured yet. These are the variances that the firmware and the drive controller publish on the robot, and the IMU sample validator's [`max_age`](validator.md#check-4-the-stamp-against-the-ros-time) and `max_future`. The [bench checks](../driver-bno055.md#bench-checks) measured the IMU's noise at rest only, and measurements while driving still have to show the values that the EKF should use. So on the robot, the filter's weights of the two inputs are a first choice. In the simulation, the IMU's variance describes the Gaussian noise that the [robots' Gazebo plugin](../simulation/measurement-to-message.md) adds.
