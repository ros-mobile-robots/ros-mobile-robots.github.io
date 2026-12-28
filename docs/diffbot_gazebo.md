---
title:Autonomous Differential Drive Mobile Robot - Gazebo Package
excerpt: "ROS Gazebo Package for ROS Melodic running on a Raspberry Pi 4 for an autonomous 2WD Robot to act in an environment according to sensor information."
categories: [robotics]
tags: [2wd, differential drive, robot, ros, noetic, raspberry, pi, autonomous, ubuntu, focal, package, gazebo, simulation]
---

The [`diffbot_gazebo` package]({{ imu_sim_src_url }}/diffbot_gazebo/package.xml) lets you try DiffBot or Remo without hardware in Gazebo, a robot simulator. Its [launch file]({{ imu_sim_src_url }}/diffbot_gazebo/launch/diffbot.launch) loads a world, spawns the selected robot and starts its controllers. Send a velocity command to drive the wheels. If the simulated robot drives differently from the real one, the [tuning steps](#tuning-the-simulated-robot) show which settings to check first. The [simulation section](#simulate-diffbot-in-gazebo) introduces the robot and its simulated sensors. [Troubleshooting](#troubleshooting) shows how to check the conversion from the robot description to Gazebo's model format.

!!! tip "Simulation test"
    CI drives DiffBot and Remo in this simulation on every pull request, without a display. [Simulation Test](development/simulation-test.md) shows how Gazebo, `gazebo_ros_control` and the controllers work together.

!!! info "Simulators"
    DiffBot and Remo use Gazebo Classic 11 with ROS Noetic. [Simulators](simulators.md) explains its end of life, the new Gazebo for ROS 2, and other simulators and when to use them.

## Tuning the simulated robot

How a simulated robot drives depends on more than its kinematics: on its collision shapes, masses, contact settings and the gains of its simulated motors. [Wheel Dynamics in Simulation](theory/modeling-control/wheel-dynamics-simulation.md) explains what each of them does. This section lists DiffBot's and Remo's settings, why they have these values, and how to tune them.

### The current settings

The tables show the settings of the [diffbot repository](https://github.com/ros-mobile-robots/diffbot/tree/5631e7b5957b4d6a34a090e1d7032cca81c9e34f) at `5631e7b` and of [remo_description 2.0.0](https://github.com/ros-mobile-robots/remo_description/tree/2.0.0). The source links below are pinned to these revisions. On the theory page, [About the experiments](theory/modeling-control/wheel-dynamics-simulation.md) lists the earlier revisions that the experiments E1 to E3 used.

The **Basis** column says where a value comes from:

- **measured:** measured or weighed on the real robot.
- **derived:** calculated from other values.
- **selected:** chosen and tested in the simulation.
- **default:** Gazebo's own value.
- **inherited:** set by the world, not by the robot.
- **not modeled:** left out of the simulation.

The list below each table says what the values are for and what they don't cover.

#### Geometry and mass

<div class="readable-table" markdown="1">

| Setting | DiffBot | Remo | Basis |
|:--|:--|:--|:--|
| Wheel radius $r$ | 0.0333&nbsp;m | 0.0330&nbsp;m | measured |
| Wheel separation | 0.138&nbsp;m | 0.144&nbsp;m | measured |
| Wheel width | 0.025&nbsp;m | 0.025&nbsp;m | measured |
| Wheel collision | sphere | sphere | selected |
| Wheel mass $m$ | 32&nbsp;g | 32&nbsp;g | measured |
| Wheel inertia $J$ about the axle | $1.77 \cdot 10^{-5}$ kg&nbsp;m² | $1.74 \cdot 10^{-5}$ kg&nbsp;m² | derived |
| Caster mass | 38&nbsp;g | 22&nbsp;g | measured |
| Robot mass in the URDF model | 1145&nbsp;g | 1154&nbsp;g | derived |
| Mass of the real robot | about 1145&nbsp;g, estimated | 1303&nbsp;g, weighed | see below |

</div>

- **Wheel radius:** half the mean of the two wheels' diameters. The loaded rolling radius isn't measured.
- **Wheel separation:** from center to center, as the kinematic model and odometry use it.
- **Wheel width:** used for the wheel's inertia, not for its collision shape.
- **Wheel collision:** a sphere with the wheel radius, tested on flat ground. The sphere puts an upright wheel's ideal contact in the wheel's center plane, where the kinematic model assumes the contact. A sphere doesn't reproduce a tire's footprint, or contacts on slopes and edges.
- **Wheel mass:** both robots have the same type of wheel.
- **Wheel inertia:** $J = \frac{1}{2} m r^2$ of a solid cylinder, whatever the collision shape is. A real wheel with a heavy tire has somewhat more inertia about the axle.
- **Caster mass:** DiffBot's caster was weighed as one part. Its URDF model divides the 38 g into three estimated masses: 10 g for the base, 10 g for the hub and 18 g for the wheel ([`caster_wheel.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_description/config/diffbot/caster_wheel.yaml#L1-L25)). Remo's caster parts were weighed one by one and add up to 22 g. Remo's whole caster weighs 23 g.
- **Robot mass in the URDF model:** the sum of the masses of all links. Remo's sum is for the [default options](https://github.com/ros-mobile-robots/remo_description/blob/d966e189eab1c6e9b8844d9ddacff874755cea10/urdf/remo.urdf.xacro#L4-L10), the Raspberry Pi and its camera. DiffBot's base is a thin box that carries everything not modeled separately, so its center of mass and its inertia are approximations.
- **Mass of the real robot:** Remo was [weighed ready to drive](https://github.com/ros-mobile-robots/diffbot/issues/118#issuecomment-6278078520). The sum of its URDF model is 149 g lower, because parts such as cables and screws are missing there. DiffBot weighed 705 g with its AA battery pack, but without its lidar and its power bank. The estimate adds 190 g for the lidar, from the RPLidar A2M8's datasheet, and 250 g for the power bank, the value of Remo's model for the same power bank.

These files hold the settings:

- **DiffBot:** [`front_wheel.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_description/config/diffbot/front_wheel.yaml), `caster_wheel.yaml`, [`base.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_description/config/diffbot/base.yaml), [`motor.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_description/config/diffbot/motor.yaml) and [`sensors.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_description/config/diffbot/sensors.yaml), the controller's [`geometry.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_control/config/diffbot/geometry.yaml), and the wheel's collision and inertia in [`common_macros.urdf.xacro`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_description/urdf/include/common_macros.urdf.xacro#L55-L70).
- **Remo:** the folder [`config/remo`](https://github.com/ros-mobile-robots/remo_description/tree/2.0.0/config/remo), the controller's [`geometry.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_control/config/remo/geometry.yaml), and the wheel's collision and inertia in [`common_macros.urdf.xacro`](https://github.com/ros-mobile-robots/remo_description/blob/d966e189eab1c6e9b8844d9ddacff874755cea10/urdf/include/common_macros.urdf.xacro#L55-L70).

#### Contacts

The drive wheels of both robots have the same contact settings:

<div class="readable-table" markdown="1">

| Setting | DiffBot | Remo | Basis |
|:--|:--|:--|:--|
| Friction [`mu1`](theory/modeling-control/wheel-dynamics-simulation.md#contact-friction), `mu2` | 1, 1 | 1, 1 | selected |
| First friction direction `fdir1` | not set | not set | selected |
| Stiffness [`kp`](theory/modeling-control/wheel-dynamics-simulation.md#contact-stiffness-and-damping) | $10^{7}$&nbsp;N/m | $10^{7}$&nbsp;N/m | selected |
| Damping `kd` | 1&nbsp;N&nbsp;s/m | 1&nbsp;N&nbsp;s/m | selected |
| Penetration allowance [`minDepth`](theory/modeling-control/wheel-dynamics-simulation.md#penetration-allowance-and-correction-speed) | 0&nbsp;m | 0&nbsp;m | selected |
| Correction speed `maxVel` | 0.01&nbsp;m/s | 0.01&nbsp;m/s | default |

</div>

- **Friction:** the coefficients for two directions in the contact plane. The value 1 is a usual order of magnitude for rubber on a hard floor, not measured for these tires and floors. Gazebo uses the smaller coefficient of the wheel and the ground. A friction of 200 didn't measurably change how closely Remo's wheels follow their speed commands ([experiment E3](theory/modeling-control/wheel-dynamics-simulation.md#contact-settings-and-wheel-speed-tracking)).
- **First friction direction:** `0 0 1` would turn with the sphere's frame and leave the contact plane. A direction along the axle would stay in the contact plane, but Gazebo Classic uses only one of the two surfaces' `fdir1` in each contact.
- **Stiffness:** a softer contact lets the wheel and the ground overlap a little. With Gazebo's stiff default of $10^{12}$ N/m, both robots' light wheels missed their speed commands. DiffBot then turned only 0.33 to 0.87 of what its odometry said ([diffbot#137](https://github.com/ros-mobile-robots/diffbot/pull/137)).
- **Damping:** setting only the wheels' damping to 0 N s/m didn't measurably change how closely Remo's wheels follow their speed commands ([experiment E3](theory/modeling-control/wheel-dynamics-simulation.md#contact-settings-and-wheel-speed-tracking)).
- **Penetration allowance:** with Remo's soft contacts, a positive value let the wheels sink slowly into the ground ([experiment E2](theory/modeling-control/wheel-dynamics-simulation.md#penetration-allowance-and-correction-speed)). Zero is the tested choice for these wheels, not a universal rule.
- **Correction speed:** limits how fast Gazebo corrects an overlap of the wheel and the ground.

The caster wheels' contacts differ between the robots:

<div class="readable-table" markdown="1">

| Setting | DiffBot | Remo |
|:--|:--|:--|
| Friction `mu1`, `mu2` | 1, 1 | 0.01, 0.01 |
| Stiffness `kp` | $10^{7}$&nbsp;N/m | $10^{12}$&nbsp;N/m |
| Damping `kd` | 1&nbsp;N&nbsp;s/m | 0&nbsp;N&nbsp;s/m |
| Penetration allowance `minDepth` | 0&nbsp;m | 0.01&nbsp;m |

</div>

- **DiffBot's caster wheel:** the URDF model sets the stiffness and the damping. The friction and the penetration allowance are [Gazebo's defaults](https://github.com/gazebosim/sdformat/blob/1774642ee6ac2d46f9fb335470dd7e881d0e6cc5/sdf/1.7/surface.sdf#L52-L199). With the stiff default of $10^{12}$ N/m, the 18 g caster wheel made the drive wheels' speeds jitter in right turns ([diffbot#137](https://github.com/ros-mobile-robots/diffbot/pull/137)).
- **Remo's caster wheel:** the URDF model sets all four values. The experiments E1 to E3 varied the drive wheels' properties, not these values. The low friction lets the caster slide.

These files hold the settings:

- **DiffBot:** the drive wheels' contacts in [`common_macros.urdf.xacro`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_description/urdf/include/common_macros.urdf.xacro#L72-L86) and the caster wheel's contacts in [`diffbot_caster_macro.urdf.xacro`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_description/urdf/include/diffbot_caster_macro.urdf.xacro#L172-L180).
- **Remo:** the [drive wheels' contacts](https://github.com/ros-mobile-robots/remo_description/blob/d966e189eab1c6e9b8844d9ddacff874755cea10/urdf/include/robot.gazebo.xacro#L39-L66), with the `friction` argument of [`remo.urdf.xacro`](https://github.com/ros-mobile-robots/remo_description/blob/d966e189eab1c6e9b8844d9ddacff874755cea10/urdf/remo.urdf.xacro#L192-L194), and the [caster wheel's contacts](https://github.com/ros-mobile-robots/remo_description/blob/d966e189eab1c6e9b8844d9ddacff874755cea10/urdf/include/robot.gazebo.xacro#L79-L87).

#### Control and world

In Gazebo, a PID controller for each drive wheel turns the difference between the commanded and the actual wheel speed into a torque. [Turning a wheel-speed command into torque](theory/modeling-control/wheel-dynamics-simulation.md#turning-a-wheel-speed-command-into-torque) explains this controller. The gains of both robots were tested with a time step of 1 ms:

<div class="readable-table" markdown="1">

| Setting | DiffBot | Remo | Basis |
|:--|:--|:--|:--|
| P gain `p` | 0.02 N&nbsp;m&nbsp;s/rad | 0.03 N&nbsp;m&nbsp;s/rad | selected |
| I gain `i` | 0.6 N&nbsp;m/rad | 0.6 N&nbsp;m/rad | selected |
| D gain `d` | 0 N&nbsp;m&nbsp;s²/rad | 0 N&nbsp;m&nbsp;s²/rad | selected |
| Limit of the I term `i_clamp` | 0.05&nbsp;N&nbsp;m | 0.05&nbsp;N&nbsp;m | selected |
| Stop at the limit `antiwindup` | true | true | selected |
| Wheel torque limit | none | none | not modeled |
| Physics engine | ODE | ODE | inherited |
| Solver | quick, 150 iterations | quick, 150 iterations | inherited |
| Time step $h$ | 1&nbsp;ms | 1&nbsp;ms | inherited |

</div>

- **P gain:** both values are below the limit for a free wheel, $2J/h$, which is about 0.035 N m s/rad with the wheel inertia $J$ from the first table. On DiffBot, the gains 0.01, 0.02 and 0.03 N m s/rad tracked the command equally well, and 0.02 leaves more margin than 0.03. Neither robot's gain is shown to be optimal.
- **I gain and D gain:** the I term removes a lasting speed error. The D term is off.
- **Limit of the I term:** the I term can supply up to 0.05 N m. Without `i_clamp`, an I gain does nothing. With `antiwindup`, the integral stops growing once the I term reaches this limit.
- **Wheel torque limit:** a real motor has a stall torque, which the simulation leaves out.
- **Physics engine, solver and time step:** the values of [`diffbot_empty.world`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_gazebo/worlds/diffbot_empty.world#L13-L32), the simulation test's world. Other worlds differ, for example [`playground.world`](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_gazebo/worlds/playground.world#L21-L26) with a time step of 10 ms. The gains depend on the time step.

The gains are in the `pid.yaml` files of [DiffBot](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_control/config/diffbot/pid.yaml) and [Remo](https://github.com/ros-mobile-robots/diffbot/blob/5631e7b5957b4d6a34a090e1d7032cca81c9e34f/diffbot_control/config/remo/pid.yaml).

How these values were found: [diffbot#119](https://github.com/ros-mobile-robots/diffbot/pull/119) (geometry), [diffbot#120](https://github.com/ros-mobile-robots/diffbot/pull/120) and [remo_description#2](https://github.com/ros-mobile-robots/remo_description/pull/2) (collisions and contacts), [diffbot#121](https://github.com/ros-mobile-robots/diffbot/pull/121) (gains), [diffbot#137](https://github.com/ros-mobile-robots/diffbot/pull/137) (DiffBot's masses, contacts and gain).

### How to tune

Tune the model in this order, so that a later step doesn't hide an error of an earlier one. One error can hide another: for example, wheels that sink into the ground can change where they touch it. So after each fix, go through the later steps again.

1. **Geometry and inertia first.** Measure the wheel diameters and their separation, center to center, and enter them in the URDF's `front_wheel.yaml` and the controller's `geometry.yaml`; the [geometry test](development/geometry-test.md) checks that both agree. Check the expanded URDF with `xacro`: the wheel joints' distance, the collision radius, and an inertia whose $\frac{1}{2} m r^2$ is about the joint axis.
2. **Record a baseline.** Note the world, its time step and solver (the gains depend on the time step), and run the [simulation test](development/simulation-test.md): the odometry and the true pose, driving straight and turning on the spot.
3. **Check the spawn and the settling.** The robot has to stay at its spawn pose without NaN velocities, and its wheels have to stay on the ground: a wheel link's height above the ground should stay at its radius over a minute (`/gazebo/link_states`). *Example:* with compliant contacts and a positive `minDepth`, Remo's wheels crept about 8 mm into the ground within a minute, and the turn test still passed. Only the height showed it.
4. **Wheel speed tracking.** Turn on the spot in both directions and drive straight, and compare the wheel joints' speeds in `/diffbot/joint_states` with the commanded ones: their mean and their standard deviation. A lasting error can come from the controller, a torque limit or the contact load; jitter can come from contact solving or an unstable loop. Keep P below the free-wheel limit $2J/h$. *Example:* with a P gain alone, Remo's wheels reached only about 80 % of the command when turning on the spot, because turning needs torque; an I term with `i_clamp` removed the error.
5. **Agreement with the true motion.** Compare the odometry with the true pose. *Example:* wheel speeds within 1 % of the command, but a true turn of only about 0.85 of the odometry's. Then test the effective contact separation, for example with a different collision shape, and keep the controller as it is.
6. **One change at a time.** After each change, repeat straight driving and turns in both directions, for both robots, and run each case more than once to see how much the results vary.

Don't compensate one error with another setting: a wrong geometry with gains, or an unstable velocity loop with heavier wheels than the real ones. The simulation test catches regressions, but passing it doesn't make the simulation accurate at other speeds, on other floors or slopes.

## Simulate DiffBot in Gazebo

As described in the [Creating your own Gazebo ROS Package](http://gazebosim.org/tutorials?tut=ros_roslaunch#CreatingyourownGazeboROSPackage), it is common in ROS to create a package that contains all the world files and launch files used with Gazebo. These files are located in a ROS package named `/MYROBOT_gazebo`. For DiffBot the package is named `diffbot_gazebo`. Another example that follows best pratices is `rrbot` which can be found in the [gazebo_ros_demos](https://github.com/ros-simulation/gazebo_ros_demos) repository.

```console
fjp@ubuntu:~/git/diffbot/ros/src$ catkin create pkg diffbot_gazebo
Creating package "diffbot_gazebo" in "/home/fjp/git/diffbot/ros/src"...
Created file diffbot_gazebo/package.xml
Created file diffbot_gazebo/CMakeLists.txt
Successfully created package files in /home/fjp/git/diffbot/ros/src/diffbot_gazebo.
```
 
The `diffbot_gazebo` package contains a launch file to launch a world in Gazebo and spawn the robot model, 
which is defined in the previously created `diffbot_description` package. 
For the launch files the convention is to have a folder named `launch` and for Gazebo world files a folder named `world` inside a package.
 
 ```console
 fjp@ubuntu:~/git/diffbot/ros/src/diffbot_gazebo$ mkdir launch world
 ```
 
 Inside the `launch` folder is the `diffbot.launch`.
 
```xml
<launch>
    <!-- these are the arguments you can pass this launch file, for example paused:=true -->
    <arg name="paused" default="false"/>
    <arg name="use_sim_time" default="true"/>
    <arg name="gui" default="true"/>
    <arg name="headless" default="false"/>
    <arg name="debug" default="false"/>

    <!-- We resume the logic in empty_world.launch, changing only the name of the world to be launched -->
    <include file="$(find gazebo_ros)/launch/empty_world.launch">
        <arg name="world_name" value="$(find diffbot_gazebo)/worlds/diffbot.world"/>
        <arg name="debug" value="$(arg debug)" />
        <arg name="gui" value="$(arg gui)" />
        <arg name="paused" value="$(arg paused)"/>
        <arg name="use_sim_time" value="$(arg use_sim_time)"/>
        <arg name="headless" value="$(arg headless)"/>
    </include>
</launch>
```

In the `world` folder of the `diffbot_gazebo` package is the `diffbot.world` file:

```xml
<?xml version="1.0" ?>
<sdf version="1.4">
  <world name="default">
    <include>
      <uri>model://ground_plane</uri>
    </include>
    <include>
      <uri>model://sun</uri>
    </include>
    <include>
      <uri>model://gas_station</uri>
      <name>gas_station</name>
      <pose>-2.0 7.0 0 0 0 0</pose>
    </include>
  </world>
</sdf>
```

With these files build the catkin workspace and source it to make the new `diffbot_gazebo` package visible to `roslaunch`:

```console
catkin build
source devel/setup.zsh
```

Then its possible to launch the `diffbot.launch` with:

```console
roslaunch diffbot_gazebo diffbot.launch
```

This will lead to the following output:

```console
roslaunch diffbot_gazebo diffbot.launch 
... logging to /home/fjp/.ros/log/6be90ef2-fdd8-11ea-9cb3-317fd602d5f2/roslaunch-tensorbook-393333.log
Checking log directory for disk usage. This may take a while.
Press Ctrl-C to interrupt
Done checking log file disk usage. Usage is <1GB.

started roslaunch server http://tensorbook:32837/

SUMMARY
========

PARAMETERS
 * /gazebo/enable_ros_network: True
 * /rosdistro: noetic
 * /rosversion: 1.15.8
 * /use_sim_time: True

NODES
  /
    gazebo (gazebo_ros/gzserver)
    gazebo_gui (gazebo_ros/gzclient)

ROS_MASTER_URI=http://localhost:11311

process[gazebo-1]: started with pid [393352]
process[gazebo_gui-2]: started with pid [393357]
[ INFO] [1600950165.494721382]: Finished loading Gazebo ROS API Plugin.
[ INFO] [1600950165.495515766]: waitForService: Service [/gazebo/set_physics_properties] has not been advertised, waiting...
[ INFO] [1600950165.649461740]: Finished loading Gazebo ROS API Plugin.
[ INFO] [1600950165.650277038]: waitForService: Service [/gazebo_gui/set_physics_properties] has not been advertised, waiting...
[ INFO] [1600950166.640929113]: waitForService: Service [/gazebo/set_physics_properties] is now available.
[ INFO] [1600950166.659917502, 0.007000000]: Physics dynamic reconfigure ready.
```

Also, the Gazebo simulator will open a new window with the objects defined in `diffbot.world` except for the Gas station because it is a model 
that has to be downloaded first, which is happening in the background. TODO: gas station is not showing this way.


<figure>
    <a href="{{ asset_dir }}/gazebo/empty-world.png"><img src="{{ asset_dir }}/gazebo/empty-world.png"></a>
    <figcaption>Empty world of DiffBot.</figcaption>
</figure>


To get the Gas station or other available models it is possible to clone the [gazebo models repository](https://github.com/osrf/gazebo_models) into your `/home/your_username/.gazebo` folder, e.g.:

```console
/home/fjp/.gazeb$ git clone osrf/gazebo_models
```
Then add this path inside Gazebo to insert these models into your world file.


### Using ROS launch to Spawn URDF Robots
 
 
 According to the [Gazebo roslaunch tutorial](http://gazebosim.org/tutorials?tut=ros_roslaunch#UsingroslaunchtoSpawnURDFRobots) the recommended way
 to spawn a robot into Gazebo is to use a launch file. Therefore, edit the `diffbot.launch` inside the `diffbot_gazebo` package by adding the following inside the `<launch> </launch` tag:
 
 ```console
    <!-- Load the URDF into the ROS Parameter Server -->
    <param name="robot_description"
        command="$(find xacro)/xacro --inorder '$(find diffbot_description)/urdf/diffbot.xacro'" />

    <!-- Run a python script to the send a service call to gazebo_ros to spawn a URDF robot -->
    <node name="urdf_spawner" pkg="gazebo_ros" type="spawn_model" respawn="false" output="screen"
        args="-urdf -model diffbot -param robot_description"/>
 ```

See also the complete [`diffbot.launch`](https://github.com/fjp/diffbot/blob/master/ros/src/diffbot_gazebo/launch/diffbot.launch) file.


This will open Gazebo simulator and show the DiffBot model:

<figure>
    <a href="{{ asset_dir }}/gazebo/diffbot.png"><img src="{{ asset_dir }}/gazebo/diffbot.png"></a>
    <figcaption>Empty world including DiffBot.</figcaption>
</figure>

### Moving the Robot

Note that the robot cannot be moved without having either a Gazebo plugin loaded or making use of [ROS Control](http://wiki.ros.org/ros_control)
and its Gazebo plugin [`gazebo_ros_control`](http://wiki.ros.org/gazebo_ros_control), see also the [Gazebo ROS Control Tutorial](http://gazebosim.org/tutorials/?tut=ros_control#Addthegazebo_ros_controlplugin). Using the ROS Control and its Gazebo plugin is done in case of DiffBot. 
An alternative would be to use the existing [`differential_drive_controller`](http://gazebosim.org/tutorials?tut=ros_gzplugins#DifferentialDrive) Gazebo plugin without having to rely on ROS Control. 
The next section explains the `diffbot_control` package in more detail and how to setup the 
[`diff_drive_controller`](http://wiki.ros.org/diff_drive_controller?distro=noetic)
from the [`ros_controllers`](http://wiki.ros.org/ros_controllers) package.


### Adding Sensors

To add sensors to a robot model make use of link and joint tags to define the desired location and shape, possibly using meshes.
For the simulation of these sensor there exist common Gazebo plugins that can be used. See, the [Tutorial: Using Gazebo plugins with ROS]
for existing plugins and more details how to use them. For a full list of plugins see also [`gazebo_ros_pkgs`](https://github.com/ros-simulation/gazebo_ros_pkgs/tree/kinetic-devel/gazebo_plugins/src) which is a package or interface
for using ROS with the Gazebo simulator.


#### Camera

This section follows Gazebo tutorial [Adding a Camera](http://gazebosim.org/tutorials?tut=ros_gzplugins#Camera).

#### Laser (Lidar)

This section follows Gazebo tutorial [Adding a Laser GPU](http://gazebosim.org/tutorials?tut=ros_gzplugins#GPULaser).


#### Ultrasonic Ranger


See the source of the [`gazebo_ros_range`](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/kinetic-devel/gazebo_plugins/src/gazebo_ros_range.cpp) plugin.


#### Inertial Measurement Unit (IMU)

Both robots' URDF models have a simulated IMU. It publishes [`/diffbot/imu/data_raw`](packages/imu/simulation/index.md#what-the-simulated-imu-publishes) at 50 Hz and keeps the message contract of the [BNO055 firmware on the real robot](packages/imu/driver-bno055.md#what-the-firmware-publishes): the same topic, message type and frame, and the orientation marked unavailable. So the [EKF](packages/imu/robot_localization/index.md) and its IMU sample validator run with the same configuration in the simulation as on the robot. The covariances differ, so the EKF trusts the simulated yaw rate more than the real one. [IMU: Simulation](packages/imu/simulation/index.md) shows what the IMU publishes, and [the simulation and the real robot](packages/imu/simulation/index.md#the-simulation-and-the-real-robot) compares the two. Its sub pages show [where the IMU sits on each robot](packages/imu/simulation/position-and-axes.md), [how a sample becomes a message](packages/imu/simulation/measurement-to-message.md), [why the robots have their own Gazebo plugin](packages/imu/simulation/plugin.md) and [how the IMU is tested](packages/imu/simulation/tests.md).

## Troubleshooting

A quick way to verify if the conversion from [xacro](http://wiki.ros.org/xacro) to [urdf](http://wiki.ros.org/urdf) to [sdf](http://sdformat.org/) is working is the following ([source: Tutorial URDF in Gazebo](http://gazebosim.org/tutorials/?tut=ros_urdf#VerifyingtheGazeboModelWorks)):
First convert the xacro model to a urdf model with the `xacro` command:

```console
xacro $(rospack find diffbot_description)/urdf/diffbot.urdf.xacro -o diffbot.urdf
```

This will output the urdf into a file named `diffbot.urdf` in the current working directory. For Remo, use `$(rospack find remo_description)/urdf/remo.urdf.xacro` and `remo.urdf`.

Then use the `gz` command to create a sdf:

```
# gazebo3 and above
gz sdf -p diffbot.urdf
```

Each link's `collision/surface` element in the output holds its contact settings. [From URDF to SDF](theory/modeling-control/wheel-dynamics-simulation.md#from-urdf-to-sdf) explains them, with Remo's wheel as an example.

In case the output looks like the following, there are most certainly missing [`<inertial>`](http://wiki.ros.org/urdf/Tutorials/Adding%20Physical%20and%20Collision%20Properties%20to%20a%20URDF%20Model#Inertia) tags in the `<link>` tag.
For the Gazebo simulator the `<inertial>` must be present, in order to simulate the dynamics of the robot. 
See also http://wiki.ros.org/urdf/XML/link and the [Gazebo tutorials on URDF](http://gazebosim.org/tutorials/?tut=ros_urdf).

```xml
<sdf version='1.7'>
  <model name='diffbot'/>
</sdf>
```
