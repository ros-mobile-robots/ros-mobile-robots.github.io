# Simulation Test

[`diffbot_gazebo`]({{ diffbot_repo_url }}/diffbot_gazebo) has a simulation test: it drives DiffBot and Remo in [Gazebo Classic 11](https://classic.gazebosim.org/), the simulator that ROS Noetic uses ([Simulators](../simulators.md)), and checks where they went. Both [CI workflows](ci.md#diffbot) run it on every pull request ([diffbot#110](https://github.com/ros-mobile-robots/diffbot/issues/110)). It catches mistakes in the robot model and the controller configuration, which the simulation shares with the real robot:

- **Left and right wheel joints swapped:** the robot turns right when it's told to turn left.
- **A wheel radius in the controller configuration that doesn't match the robot model:** the odometry can still report about the expected distance while the robot drives a different one.
- **A wrong joint name:** the controller doesn't start, and nothing is published.

You need the [dev container](dev-container.md) with its workspace `~/catkin_ws` built and sourced, as the container's setup leaves it. This page first shows how to run the test and read its results, then how it works and its code step by step, then why the results differ from the commands, and finally how to add a test of your own.

## Run it

In the dev container, in `~/catkin_ws`, run all tests of the workspace as CI does ([dev container workflow](ci.md#dev-container-workflow)):

```console
catkin build --catkin-make-args run_tests
catkin_test_results build
```

The first command builds the workspace and runs every registered test, but it doesn't fail when a test fails. The second one sums up the result files and fails if any test failed.

Run the command below for DiffBot. For Remo, replace [`sim_drive_diffbot.test`](#1-the-test-file) with `sim_drive_remo.test`.

```console
rostest diffbot_gazebo sim_drive_diffbot.test
```

Use [`--text`]({{ ros_comm_src_url }}/tools/rostest/src/rostest/rostest_main.py#L86-L88) to watch node output in the terminal. In this mode, rostest can report success even if a check fails because it [does not collect the test results]({{ ros_comm_src_url }}/tools/rostest/src/rostest/rostest_main.py#L193-L198). Run the command without `--text` to check the result.

To see DiffBot follow the commands in Gazebo, [ask CI for a simulation video](ci.md#simulation-video). The recorder repeats the commands in a new simulation with DiffBot only. It does not check the motion or capture the test run that failed.

## Read the results

rostest ends with a summary. A passing run of [`sim_drive_diffbot.test`](#1-the-test-file), with the test file at the commit that this page pins ([step 1][s1]):

```text
[diffbot_gazebo.rosunit-drive_diffbot/test_forward][passed]
[diffbot_gazebo.rosunit-drive_diffbot/test_turn][passed]
[diffbot_gazebo.rosunit-publish_diffbot/test_publish][passed]

SUMMARY
 * RESULT: SUCCESS
 * TESTS: 3
 * ERRORS: 0
 * FAILURES: 0
```

That test file runs two test nodes: `drive_diffbot`, which has the two test methods [`test_forward`](#4-test_forward) and [`test_turn`](#5-test_turn), and [`publish_diffbot`](#6-publishtest), which has one test. A failed check shows `[FAILURE]` instead of `[passed]`, with the check's message, which names the measured value, the expected one and the tolerance, followed by both measured motions. The result is then `FAIL`. An error means that a test couldn't get to its checks, for example because no odometry arrived.

`catkin_test_results build` counts the tests in all result files. For this test at the pinned commit, it reports 10: for each robot, rostest's own result file lists the two test nodes, and the nodes' files list their two drive tests and the one publish test.

This example comes from the commit that this page pins. The [test file on the `noetic-devel` branch]({{ diffbot_repo_url }}/diffbot_gazebo/test/sim_drive_diffbot.test) runs three more test nodes, and each of their tests adds a line to the summary:

- **[`imu_diffbot`](../packages/imu/simulation/tests.md#how-rostest-runs-the-imu-tests)** runs [`test_imu.py`](../packages/imu/simulation/tests.md), which has two tests of the simulated IMU: at rest and in a left turn.
- **`imu_reset_diffbot`** runs [`test_imu_reset.py`](../packages/imu/simulation/tests.md#the-reset-test), which has one test: the simulated IMU publishes again after a reset of the simulation. [The IMU tests](../packages/imu/simulation/tests.md) explains both files and shows the summary with their lines.
- **[`odom_tf_diffbot`](../packages/imu/robot_localization/tests/odom-tf.md#where-the-test-runs)** runs [`test_odom_tf.py`](../packages/imu/robot_localization/tests/odom-tf.md), which has one test: only the drive controller publishes the transform `odom → base_footprint`.

So the summary of that test file lists 7 tests, and `catkin_test_results build` counts the result files of the three test nodes too.

**The measured motions:** [`measure_motion()`](#measure_motion) logs both measurements of each drive, and rostest copies the node's log into its result file `rosunit-drive_diffbot.xml`. The file is in `~/.ros/test_results/diffbot_gazebo/` when you run rostest yourself, and in `build/diffbot_gazebo/test_results/diffbot_gazebo/` when [catkin](ci.md#tests) runs the tests:

```console
grep -o '\(odometry\|true pose\): [^<&]*' ~/.ros/test_results/diffbot_gazebo/rosunit-drive_diffbot.xml
```

```text
odometry: forward 0.580 m, left 0.000 m, turned 0.000 rad
true pose: forward 0.580 m, left 0.000 m, turned 0.000 rad
odometry: forward 0.001 m, left -0.000 m, turned 1.489 rad
true pose: forward 0.001 m, left -0.000 m, turned 1.489 rad
```

This output comes from DiffBot's model as of [diffbot#137](https://github.com/ros-mobile-robots/diffbot/pull/137). The code walkthrough below is pinned to the earlier `7190c9a`, before `base_footprint` moved to the axle's midpoint. Its 3 to 5 cm of true-pose movement during the turn and its 0.15 m tolerance describe that revision.

Each drive is measured twice: with the robot's odometry and with its true pose in Gazebo ([How it works](#how-it-works)). The first two lines are `test_forward`, which commands 0.6 m straight ahead. The last two are `test_turn`, which commands 1.5 rad on the spot. [`forward`](#relative_pose), `left` and `turned` describe the motion as seen from where the robot started (`relative_pose()`). The numbers aren't exactly the commanded ones: the checks accept a range around each expected value ([the checks][s-checks]), and [Why the results differ from the commands](#why-the-results-differ-from-the-commands) explains where the differences come from.

## How it works

### What runs in the simulation

The test file starts Gazebo, the robot and its controllers, and then the test nodes. The first tab of the figure shows them during the test; the second tab shows the same controllers on the real robot ([On the real robot](#on-the-real-robot)).

--8<-- "includes/simulation-test-figures.html"

Topic names are shortened in the figure: `cmd_vel` and `odom` are under `/diffbot/mobile_base_controller/`, `joint_states`, `wheel_cmd_velocities` and `measured_joint_states` under `/diffbot/`, and `model_states` under `/gazebo/`. The figure shows both test nodes, although rostest runs them one after another ([step 1][s1]).

The robot's controllers come from [ros_control](http://wiki.ros.org/ros_control). ros_control isn't a node of its own: it's a set of C++ libraries, used inside the process that has access to the joints, here the Gazebo server. The robot's URDF (Unified Robot Description Format), the XML file that describes its links and joints, loads the [`gazebo_ros_control`](http://wiki.ros.org/gazebo_ros_control) plugin ([`robot.gazebo.xacro`]({{ diffbot_repo_url }}/diffbot_description/urdf/include/robot.gazebo.xacro)). The plugin creates the hardware interface and the controller manager, and the controller manager loads the controllers:

- The **hardware interface**, `DefaultRobotHWSim`, gives the controllers each wheel joint's position and velocity, and takes a velocity command for each wheel. It reads the values from the simulated joints, for the wheel joints that have a transmission in the URDF, and drives each joint to its commanded velocity with a PID controller, with the robot's gains from `config/<model>/pid.yaml` ([DiffBot]({{ diffbot_repo_url }}/diffbot_control/config/diffbot/pid.yaml), [Remo]({{ diffbot_repo_url }}/diffbot_control/config/remo/pid.yaml)).
- The **controller manager** updates the controllers. In each simulation step, the plugin reads the joints (`readSim()`), lets the controller manager update the controllers, and applies the commands (`writeSim()`).
- The **controllers** read and write the hardware interface's values directly, in the same process, not over topics. `joint_state_controller` copies the joint values to `joint_states`. `mobile_base_controller`, a [diff_drive_controller](http://wiki.ros.org/diff_drive_controller), turns the velocities from `cmd_vel` into a velocity for each wheel, and computes the odometry from the wheel joint positions. [Robot Motion](../theory/state-estimation/robot-motion.md#in-diff_drive_controller) shows how: with the velocity motion model of *Probabilistic Robotics*.

### Three views of the motion

The test compares what the robot should do with what it did, seen in two ways:

| View | Topic | Published by | What it is |
|:--|:--|:--|:--|
| The command | `/diffbot/mobile_base_controller/cmd_vel` | [`test_drive.py`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py) | A linear velocity $v$ and an angular velocity $\omega$ for a time $t$. For example, $v = 0.2$ m/s for $t = 3$ s gives a distance of 0.6 m |
| The odometry | `/diffbot/mobile_base_controller/odom` | [`diff_drive_controller`](../theory/state-estimation/robot-motion.md#in-diff_drive_controller) | The pose computed from the wheel angles, the configured wheel radius $r_\text{cfg}$ and the configured wheel separation $b_\text{cfg}$ |
| The true pose | `/gazebo/model_states` | Gazebo's ROS interface, not ros_control | The pose of every model in Gazebo's world, from the physics simulation |

**Three comparisons.** The test compares each measurement with the expected motion, and the two measurements with each other:

| Comparison | Question it answers | Example failure | Tolerance |
|:--|:--|:--|:--|
| Odometry and expected motion | Does the motion that the controller computes from the wheels follow the command? | The odometry reports no motion, or the wrong direction or distance | Wide: it allows for how the drive responds to the command |
| True pose and expected motion | Does the robot really drive it? | It turns the wrong way, drives off to the side, or drives a clearly wrong distance | Wide: it allows for how the drive responds to the command |
| Odometry and true pose | Do the reported and the real motion agree? | They differ in distance or turn, for example because of the wheel geometry or slip | Narrower: based on how far apart they are in normal runs |

The comparisons overlap, and a failed one doesn't name the cause. The agreement checks compare the forward distances in [`test_forward()`](#4-test_forward) and the angles in [`test_turn()`][s5]. If no odometry arrives at all, for example because the controller didn't start, the test fails before the robot moves. [`setUpClass()`][s3] waits for the first message.

**Why the odometry alone can miss configuration errors.** The controller uses the configured radius $r_\text{cfg}$ to turn the command into wheel speeds. Follow the radius through the figure. The controller uses the same value again to convert wheel angles into distance.

--8<-- "includes/simulation-test-wheel-radius.html"

For a straight drive the controller receives a linear speed $v$ (m/s) for a time $t$ (s). It commands each wheel to turn at $v/r_\text{cfg}$ (rad/s). Suppose the wheels reach that angular speed immediately and roll without slipping. With wheel radius $r_\text{model}$ in the robot's URDF model, the robot travels at $v\,r_\text{model}/r_\text{cfg}$ (m/s).

Each wheel turns through the angle $\Delta\phi$ (rad). The odometry uses $r_\text{cfg}$ to compute the distance $s_\text{odom}$ (m). The true distance $s_\text{true}$ (m) depends on $r_\text{model}$.

$$
\begin{aligned}
\Delta\phi &= \frac{v\,t}{r_\text{cfg}} \\
s_\text{odom} &= r_\text{cfg}\,\Delta\phi = v\,t \\
s_\text{true} &= r_\text{model}\,\Delta\phi = v\,t\,\frac{r_\text{model}}{r_\text{cfg}}
\end{aligned}
$$

If $r_\text{cfg}$ is too big, the controller commands too few wheel turns. The error cancels in $s_\text{odom}$, but the robot travels less than the commanded distance. Only comparisons with the true pose can reveal that error.

A wrong separation $b_\text{cfg}$ can cancel in the same way. The controller uses it to set the difference between wheel speeds and again to compute the turn from the wheel angles. Swapped joints can also fool the odometry. The robot turns right on a left turn command, but the controller reads the right wheel's angle as the left one's.

**Try the three views.** The odometry can match the command while the robot falls short. The cross shows where the command would put the robot. The ring shows the position estimated from wheel angles. This calculation is called odometry. The dot shows the position predicted by the ideal [differential drive](../theory/modeling-control/modeling-differential-drive-robot.md) model.
{: #try-the-three-views }

If the controls are available, compare both robots at the same instant.

1. **Compare distances:** In example 1, select **Remo** under **Robot** and choose **0.6 m straight** under **Drive**. If you changed the settings, choose **Reset to the example's values**. The configured wheel radius $r_\text{cfg}$ is 110 % of the robot's wheel radius $r_\text{model}$. Move the time slider to $t = 1.50$ s. The cross and ring coincide at $s_\text{odom} = 0.300$ m. The dot trails at $s_\text{true} = 0.273$ m.

    Under **Robot**, choose **DiffBot**, then switch back to **Remo**. The gap stays the same. Open **Change the values yourself** and choose **Reset to the robot's values** below the sliders. The dot catches the ring. Above the drawing, choose **Reset to the example's values**. The gap returns at the same time, $t = 1.50$ s.

2. **Compare turns:** Select **Remo**. Under **Change the values yourself**, choose **Reset to the robot's values**. Under **Drive**, choose **1.5 rad turn**. Set **Where the wheels push on the ground** to 40 %. Move the time slider to the end, $t = 3.00$ s. The three positions coincide because the robot turns in place. Compare the arrow directions, then read the angles below the drawing.

    Remo turns $\theta_\text{true} = 1.403$ rad and passes 5 of 5 checks. Change only **Robot** to **DiffBot**. DiffBot turns $\theta_\text{true} = 1.399$ rad and passes 4 of 5. On both robots odometry gives $\theta_\text{odom} = 1.500$ rad. The gap between odometry and true pose is 0.097 rad on Remo and 0.101 rad on DiffBot. Only DiffBot exceeds the [0.1 rad limit]({{ motion_lab_src_url }}/diffbot_gazebo/test/test_drive.py#L218-L223).

--8<-- "includes/motion-lab.html"

**Example 2 in the figure and in Gazebo.** In example 2 the wheels push directly under their centers. The configured wheel separation $b_\text{cfg}$ is 5 % too small. Both robots pass all five checks in the ideal turn. If the controls are available, choose **Next** from example 1 to load example 2.

In the ideal drive, each wheel rolls without slipping at a constant fraction of its commanded speed. With all settings at the robot's values, the predicted turn and odometry both give 1.500 rad. Gazebo also simulates motor control and contact forces. With the separation 5 % too small, [DiffBot failed the angle comparison and Remo passed](https://github.com/ros-mobile-robots/diffbot/commit/7190c9a902d2205133967d32db5ce3548f24f0a8).

The figure follows [diffbot `f5f282e`]({{ motion_lab_src_url }}/diffbot_gazebo/test/test_drive.py#L213-L217). By default the point tracked on the ground, the origin of [`base_footprint`](../packages/imu/robot_localization/pose-estimation.md#where-the-odom-frame-sits), is halfway between the wheels. After a turn that point must end within 0.02 m of its start. The [code walkthrough](#code-walkthrough) follows [diffbot `7190c9a`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L213-L217). At that revision the frame origin lies behind the axle and the limit is 0.15 m.

??? note "Settings and predicted checks"

    **Configured wheel radius** and **Configured wheel separation** express $r_\text{cfg}$ and $b_\text{cfg}$ as percentages of the values in [Remo's `geometry.yaml`]({{ motion_lab_src_url }}/diffbot_control/config/remo/geometry.yaml#L14-L15) or [DiffBot's `geometry.yaml`]({{ motion_lab_src_url }}/diffbot_control/config/diffbot/geometry.yaml#L14-L15).

    Each wheel is 25 mm wide ([Remo's `front_wheel.yaml`](https://github.com/ros-mobile-robots/remo_description/blob/d966e189eab1c6e9b8844d9ddacff874755cea10/config/remo/front_wheel.yaml#L3), [DiffBot's `front_wheel.yaml`]({{ motion_lab_src_url }}/diffbot_description/config/diffbot/front_wheel.yaml#L3)). At 40 % on **Where the wheels push on the ground**, each [contact point](../theory/modeling-control/wheel-dynamics-simulation.md#contact-points-and-effective-wheel-separation) moves 5 mm outward. That's 40 % of half a wheel width. The wheels stay put. The extra 10 mm matters more on DiffBot because its wheels are closer together.

    The figure evaluates every check and shows more digits when rounding would hide a failure. In the [simulation test]({{ motion_lab_src_url }}/diffbot_gazebo/test/test_drive.py#L186-L223), a failed assertion can stop the current test method before the remaining checks run.

    Choosing **arc** asks the robot to travel 0.6 m while turning 1.5 rad left. The right wheel rolls faster than the left. The simulation test has no checks for this command.

[Interactive Figures](interactive-figures.md) explains how to build and test the figure.

`/diffbot/joint_states`, published by `joint_state_controller`, has each wheel's angle (rad) and velocity (rad/s). The test doesn't use it: a pose computed from it with the same wheel radius, separation and joint names would repeat the same mistakes.

**Why the agreement checks can be narrower.** Both measurements observe the same drive, so the timing and the wheel speed affect both. The two measurements usually agree more closely with each other than with the command. Wheel geometry and slip can still make them disagree ([Why the odometry and the true pose differ](#why-the-odometry-and-the-true-pose-differ)).

**What a pass shows.** A pass means the simulated robot and controller agree within the [tolerances][s-checks] on these drives. Remo [passed the turn comparison][s5] even with its separation set 5 % too small. The test cannot calibrate a real robot.

### On the real robot

Open the *Real robot* tab in [What runs in the simulation](#what-runs-in-the-simulation). The tab shows Remo, whose Teensy commands the Adafruit FeatherWing. DiffBot's motor driver is wired to the Raspberry Pi instead, [through the Grove I2C hub](../power-supply.md#diffbot-four-alkaline-cells-and-the-grove-i2c-motor-driver). The node for that path, `motor_driver.py` of the separate `grove_motor_driver` package, is commented out as deprecated in [`minimal.launch`]({{ diffbot_repo_url }}/diffbot_bringup/launch/minimal.launch#L25-L28), so the launch files start no node that sends motor commands to it. The blue box stays the same: the controller manager with the two controllers, configured by [`diffbot_control.yaml`]({{ diffbot_repo_url }}/diffbot_control/config/diffbot_control.yaml) and the robot's `geometry.yaml` ([DiffBot]({{ diffbot_repo_url }}/diffbot_control/config/diffbot/geometry.yaml), [Remo]({{ diffbot_repo_url }}/diffbot_control/config/remo/geometry.yaml)). Only the hardware interface and what's below it change.

On the real robot, the [`diffbot_base`]({{ diffbot_repo_url }}/diffbot_base/src/diffbot_base.cpp) node takes Gazebo's place. It creates the hardware interface [`DiffBotHWInterface`]({{ diffbot_repo_url }}/diffbot_base/src/diffbot_hw_interface.cpp) and a controller manager, and runs the loop itself: `read()`, update the controllers, `write()`. Its [launch file]({{ diffbot_repo_url }}/diffbot_base/launch/diffbot.launch) loads the same `diffbot_control.yaml` and spawns the same two controllers. This hardware interface talks to the Teensy over ROS topics:

- It subscribes to `measured_joint_states`, the wheel angles and velocities that the Teensy publishes, and `read()` passes the latest values to the controllers.
- `write()` publishes the wheel velocity commands on `wheel_cmd_velocities`, and the Teensy's firmware runs a PID loop per wheel to reach them ([Base Hardware Interface](../packages/diffbot_base/index.md)).
- The [rosserial](http://wiki.ros.org/rosserial) node relays both topics over USB.

The simulation tests the Gazebo robot model with the controller configuration also used on the real robot. It leaves out `diffbot_base`, rosserial and the firmware. [Testing and CI](ci.md#tests) describes the planned tests for `diffbot_base` and the [firmware tests that already run on a PC](ci.md#firmware-unit-tests). [ROS Control, An overview](https://fjp.at/posts/ros/ros-control/) explains ros_control in more detail.

## Code walkthrough

Two levels run the test. rostest runs the test file's test nodes one after another, each with its own launch ([step 1][s1]). Inside the drive test node, unittest runs `setUpClass()` once and then the test methods ([steps 3][s3] to [5][s5]).

`test_forward()` calls `measure_motion()`, which calls `drive()`, `stop()` and, once for the odometry and once for the true pose, `relative_pose()`. Then `test_forward()` checks the two motions it got back. While this runs, the subscriber callbacks keep the latest odometry pose and true pose up to date in the background. `test_turn()` uses the same `measure_motion()`.

The diffbot excerpts use [revision `7190c9a`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py). Follow the source link above each excerpt to open the corresponding file or lines on GitHub.

### 1. The test file

A `.test` file is a launch file for [rostest](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rostest). [`sim_drive_diffbot.test`]({{ diffbot_src_url }}/diffbot_gazebo/test/sim_drive_diffbot.test) includes the launch file that starts DiffBot in Gazebo, and has two [`<test>`]({{ diffbot_src_url }}/diffbot_gazebo/test/sim_drive_diffbot.test#L12-L24) elements:

```xml title="sim_drive_diffbot.test"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/sim_drive_diffbot.test"
```

rostest turns each `<test>` element into a test of its own and runs them one after another, in alphabetical order of their names: first [`drive_diffbot`]({{ diffbot_src_url }}/diffbot_gazebo/test/sim_drive_diffbot.test#L24), then [`publish_diffbot`]({{ diffbot_src_url }}/diffbot_gazebo/test/sim_drive_diffbot.test#L12). For each one, it starts a ROS master, launches everything in the file that isn't a test node, here [`sim_drive.launch` (step 2)][s2], and runs the test node until it ends. Then it reads the node's results and stops everything again ([`runner.py`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/rostest/src/rostest/runner.py)). So each test node gets a freshly started Gazebo, and the two don't affect each other. [`time-limit`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch/src/roslaunch/launch.py#L696-L703) is how long rostest waits for a node before it counts the test as failed.

[`sim_drive_remo.test`]({{ diffbot_src_url }}/diffbot_gazebo/test/sim_drive_remo.test) differs only in the robot model, the port and the test names.

### 2. The launch file

[`sim_drive.launch`]({{ diffbot_src_url }}/diffbot_gazebo/test/sim_drive.launch) starts the robot in Gazebo and its controllers:

```xml title="sim_drive.launch"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/sim_drive.launch"
```

- [`diffbot_view.launch`]({{ diffbot_repo_url }}/diffbot_gazebo/launch/diffbot_view.launch) starts the Gazebo server on the [empty world]({{ diffbot_repo_url }}/diffbot_gazebo/worlds/diffbot_empty.world), which has a ground plane for the robot to stand on and a light. It runs with simulation time: Gazebo publishes its clock, and all nodes use it instead of the computer's clock (`use_sim_time`). On a slow computer the test takes longer, but the robot drives the same distance. Then `spawn_model` adds the robot from its URDF to the world, at x = −2 m, y = −0.5 m, while the simulation is already running.
- [`diffbot_control.launch`]({{ diffbot_repo_url }}/diffbot_control/launch/diffbot_control.launch) loads `diffbot_control.yaml` and the robot's `geometry.yaml`, the controller configuration that the real robot uses too, and the robot's `pid.yaml`, the gains of Gazebo's wheel velocity controllers. Its `controller_spawner` asks the controller manager to load and start the two controllers. It also starts `robot_state_publisher`, which the test doesn't use. `rqt_robot_steering`, a window with sliders to drive the robot, stays off, because it needs a display.

[How it works](#how-it-works) shows how these parts work together.

### 3. Connecting to the robot

rostest starts [`test_drive.py`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py) as a ROS node. Its last line, [`rostest.rosrun('diffbot_gazebo', 'test_drive', TestDrive)`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L227), runs the [unittest](https://docs.python.org/3/library/unittest.html) class [`TestDrive`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L113) and writes the results to a file that rostest reads. unittest calls [`setUpClass()`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L126-L133) once, then the test methods. [Lines 113–133]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L113-L133) show the class with the values that all tests share, and `setUpClass()`, which connects the node to the robot:

```python title="test_drive.py: TestDrive.setUpClass()" linenums="113"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:113:133"
```

- [`rospy.init_node()`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L127) registers the node with the ROS master. The constants at the top of the file, such as [`CMD_VEL_TOPIC`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L30), hold the full topic names.
- The publisher sends velocity commands, [`Twist`](#drive) messages, to the controller.
- The two subscribers call [`on_odom()`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L136-L137) for each odometry message, and [`on_model_states()`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L140-L145) for each [`model_states`](#three-views-of-the-motion) message. Gazebo publishes `model_states` in every simulation step, so [`queue_size=1`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L130) keeps only the newest message instead of falling behind.
- [`rospy.wait_for_message()`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L132-L133) waits for the first message on a topic. If none comes within the timeout, it raises an exception and the tests fail, for example when the controller doesn't start because of a wrong joint name.

The two callbacks are in [lines 135–145]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L135-L145). `on_odom()` stores the pose of every odometry message. `on_model_states()` stores the robot's true pose from every `model_states` message that lists the robot:

```python title="test_drive.py: the subscriber callbacks" linenums="135"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:135:145"
```

rospy calls them in background threads whenever a message arrives, so [`odom_pose`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L137) and [`true_pose`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L145) always hold the latest pose. `msg.name.index(MODEL_NAME)` finds the robot's position in the list of model names, and its pose is at the same position in [`msg.pose`](https://docs.ros.org/en/noetic/api/gazebo_msgs/html/msg/ModelStates.html).

Both convert the ROS pose to a [`Pose2D`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L47-L52), a [named tuple](https://docs.python.org/3/library/typing.html#typing.NamedTuple) with $x$, $y$ and the heading $\theta$, as on [Robot Representations](../theory/modeling-control/robot-representations.md#robot-pose). The function [`to_pose2d()` in lines 69–78]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L69-L78) does the conversion and takes the heading from the orientation's yaw:

```python title="test_drive.py: to_pose2d()" linenums="69"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:69:78"
```

A [quaternion](https://en.wikipedia.org/wiki/Quaternions_and_spatial_rotation) has four numbers that describe any rotation in 3D, without the special cases of three angles ([tf2 quaternion tutorial](http://wiki.ros.org/tf2/Tutorials/Quaternions)). ROS's axes and angles follow [REP 103](https://www.ros.org/reps/rep-0103.html): x forward, y to the left, z up, and the yaw grows when the robot turns to the left.

### 4. `test_forward()`

The constants at the top of the file name the commands, [lines 36–44]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L36-L44):

```python title="test_drive.py: the commands" linenums="36"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:36:44"
```

[Lines 179–201]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L179-L201) show the comment before the two tests and [`test_forward()`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L186-L201), which calls [`measure_motion()`](#measure_motion) with the forward command and then checks the two motions that come back:

```python title="test_drive.py: test_forward()" linenums="179"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:179:201"
```

`test_forward()` has two parts. `measure_motion()` drives the robot at 0.2 m/s for 3 s without turning, and returns how the robot moved, measured twice: `odom_motion` with the odometry, and `true_motion` with the true pose. Each one is a [`RelativePose`](#relative_pose), with how far the robot moved forward and to the left, and how much it turned (`relative_pose()`). [`motions`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L189) describes both, for the checks' failure messages. The rest are the checks ([The checks][s-checks]). The call names its arguments, so it reads without looking up `measure_motion()`.

#### `measure_motion()`

Both tests call the method [`measure_motion()` in lines 164–177]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L164-L177), which drives the robot and returns the motion twice, from the odometry and from the true pose:

```python title="test_drive.py: measure_motion()" linenums="164"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:164:177"
```

It keeps the latest odometry pose and true pose as the start poses, drives ([`drive()`][s-drive]), stops ([`stop()`][s-stop]), and computes, for each source, where the robot ended up relative to where it started ([`relative_pose()`][s-rel]). The logged lines are the ones in [Read the results](#read-the-results).

#### `drive()`

The method [`drive()` in lines 147–157]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L147-L157) sends the velocity command at [`COMMAND_RATE`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L44) until [`duration`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L147) seconds of simulation time have passed:

```python title="test_drive.py: drive()" linenums="147"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:147:157"
```

- A [`Twist`](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html) holds a linear and an angular velocity, each as a 3D vector. A differential drive robot can only drive along its x axis, `linear.x` in m/s, and turn about its z axis, `angular.z` in rad/s, positive to the left. The controller ignores the other values.
- [`rospy.Time.now()`](../packages/imu/robot_localization/tests/validator.md#where-the-ros-time-comes-from) and [`rospy.Rate`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/clients/rospy/src/rospy/timer.py#L90-L103) follow Gazebo's clock ([step 2][s2]), so `duration` and `COMMAND_RATE` are in simulation time. Why the command is sent 20 times per second is in the comment above `COMMAND_RATE`.

#### `stop()`

The method [`stop()` in lines 159–162]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L159-L162) sends one command with all velocities 0 and then waits for one second:

```python title="test_drive.py: stop()" linenums="159"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:159:162"
```

[`Twist()`](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html) is a command with all velocities 0. The controller brakes as gently as it speeds up: from 0.2 m/s at 0.6 m/s², the robot needs 0.33 s to stop. One second of simulation time is enough for the robot to stand still, and for the odometry and Gazebo to publish its end pose.

#### `relative_pose()`

The odometry and Gazebo give poses in different frames, so the test compares the motion between two poses instead of the poses: the end pose relative to the start pose, in the robot's frame at the start.

--8<-- "includes/simulation-test-relative-pose.html"

With the displacement $\Delta x = x_1 - x_0$ and $\Delta y = y_1 - y_0$ in the frame of the poses, rotating it by $-\theta_0$ gives it in the robot's frame at the start. A robot's x axis points forward and its y axis to the left ([REP 103](https://www.ros.org/reps/rep-0103.html)), which gives the two parts their names:

$$
\begin{bmatrix} \text{forward} \\ \text{left} \end{bmatrix}
= \begin{bmatrix} \cos\theta_0 & \sin\theta_0 \\ -\sin\theta_0 & \cos\theta_0 \end{bmatrix}
\begin{bmatrix} \Delta x \\ \Delta y \end{bmatrix}
$$

and the angle it turned is $\text{turned} = \theta_1 - \theta_0$.

The matrix is the transpose of the rotation matrix $R(\theta_0)$, which turns a vector from the robot's frame into the frame of the poses; the transpose turns it back. This is the relative pose, a standard operation on poses: with homogeneous transforms, it is $T_0^{-1} T_1$ (Peter Corke, *Robotics, Vision and Control*, chapter 2, [Amazon.com][amazon_book_corke_rvc_us], [Amazon.de][amazon_book_corke_rvc_ger], affiliate links). Moving or rotating the frame of the poses changes both poses the same way, so the relative pose stays the same, and the motion from the odometry and from the true pose can be compared.

`RelativePose` holds the three numbers, [lines 55–66]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L55-L66):

```python title="test_drive.py: RelativePose" linenums="55"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:55:66"
```

`relative_pose()` computes them, with `wrap()` for the angle, [lines 81–110]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L81-L110):

```python title="test_drive.py: wrap() and relative_pose()" linenums="81"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:81:110"
```

`forward` and `left` are the two rows of the matrix. [atan2](https://en.wikipedia.org/wiki/Atan2)$(\sin\alpha, \cos\alpha)$ in `wrap()` gives the angle $\alpha$ back in $-\pi$ to $\pi$, using the signs of both values.

*Probabilistic Robotics* describes the motion between two poses differently, as a rotation, a translation and a rotation: the odometry motion model, which filters such as amcl use to add noise to each part ([Robot Motion](../theory/state-estimation/robot-motion.md#odometry-motion-model)). The test needs no noise, and it checks `forward`, `left` and `turned` directly, so it uses the relative pose.

#### The checks

`test_forward()` expects the robot to drive `FORWARD_VELOCITY * DURATION`, 0.2 m/s for 3 s, so 0.6 m straight ahead. This is the simplest case of the velocity motion model, $v \cdot t$ with no turn ([Robot Motion](../theory/state-estimation/robot-motion.md#velocity-motion-model)).

`assertAlmostEqual(measured, expected, delta=d)` accepts a difference of at most `d`. The loop checks forward distance, sideways motion and turn for both odometry and true pose. The last check [compares the two forward distances](#three-views-of-the-motion). **Measured** gives the Gazebo readings.

| Check | Expected | Measured | Fails when |
|:--|:--|:--|:--|
| `forward` | 0.6 ± 0.1 m | 0.56 to 0.62 m | The robot doesn't move, or drives much too slow or too fast |
| `left` | 0 ± 0.1 m | About 1 mm | It drives off to the side |
| `turned` | 0 ± 0.2 rad | 0.005 rad or less | Its heading changes, for example because one wheel turns slower |
| Odometry and true `forward` | Within 0.03 m | At most 0.002 m apart | The distances differ by more than 0.03 m. In separate Gazebo runs, setting $r_\text{cfg}$ 10 % too large or too small gave gaps of [about 0.053 m or 0.063 m]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L199-L201) |

If the [figure's controls](#try-the-three-views) are available, open **Change the values yourself** and choose **Reset to the robot's values**. Under **Drive**, choose **0.6 m straight**. Set **Configured wheel radius** to 120 % and move the time slider to the end.

At 120 % radius, the ideal drive reaches $s_\text{true} = 0.500$ m, exactly the lower limit for `forward`. Odometry gives $s_\text{odom} = 0.600$ m. Only the comparison of the two distances fails. In a [recorded Gazebo run at 120 %](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io/commit/05901c2eb01dbe0af9086e9cc33309abde1fa48f), the robot reached only $s_\text{true} = 0.48$ m. That falls below the forward distance limit.

[Why the results differ from the commands](#why-the-results-differ-from-the-commands) explains why the robots drive 0.56 to 0.62 m instead of 0.6 m.

### 5. `test_turn()`

Lines 203–223 show [`test_turn()`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L203-L223). The highlighted lines are the ones that differ from [`test_forward()`](#4-test_forward):

```python title="test_drive.py: test_turn()" linenums="203" hl_lines="3 8 10 14 15 21"
--8<-- "{{ diffbot_src_raw }}/diffbot_gazebo/test/test_drive.py:203:223"
```

`test_turn()` commands 0.5 rad/s for 3 s and expects a left turn of 1.5 rad. In a turn on the spot the axle midpoint stays in place. The test uses [`math.hypot(forward, left)`](https://docs.python.org/3/library/math.html#math.hypot) to calculate the distance between the starting and ending positions of the [`base_footprint`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L213-L216) origin.

| Check | Expected | Measured | Fails when |
|:--|:--|:--|:--|
| [`turned`](#relative_pose) | 1.5 ± 0.3 rad | 1.47 to 1.50 rad | Either measured turn is below 1.2 rad or above 1.8 rad. The robot may turn too slowly, too fast or in the wrong direction. Swapped wheel joints can reverse the turn. The check also fails if the robot does not turn. |
| Distance from the start | 0 ± 0.15 m | Odometry below 0.01 m, true pose 0.03 to 0.05 m | Either view puts the tracked point more than 0.15 m from its start. This can happen if the robot drives away during the turn. |
| Odometry and true `turned` | Within 0.1 rad | At most 0.03 rad apart | The angles differ by more than 0.1 rad. In Gazebo a 10 % error in $r_\text{cfg}$ gave gaps of [0.14 to 0.17 rad]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L218-L223). With $b_\text{cfg}$ 10 % too large, [both robots failed](https://github.com/ros-mobile-robots/diffbot/commit/7190c9a902d2205133967d32db5ce3548f24f0a8) with gaps of 0.12 and 0.15 rad. |

**A turn at the lower limit.** If the [figure's controls](#try-the-three-views) are available, select **1.5 rad turn**, open **Change the values yourself** and choose **Reset to the robot's values**. Set **Wheel speed reached** to 80 % and move the time slider to the end.

With **Wheel speed reached** at 80 %, both angles at $t = 3.00$ s are 1.200 rad, exactly the lower limit. All five checks pass in the ideal drive. In Gazebo the test checks both measured turns, the difference between them and how far each tracked point ends from its start.

**Why the tracked point ends 3 to 5 cm from its start.** At [diffbot `7190c9a`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py#L213-L216), the origin of `base_footprint` lies 1.85 cm behind the axle midpoint on DiffBot and 3.6 cm behind it on Remo. Trace the arc below. The test measures the straight-line distance between the two ends of the arc. Odometry tracks the midpoint and reports almost no displacement. The 0.15 m limit allows for the offset. The figure follows [diffbot `f5f282e`]({{ motion_lab_src_url }}/diffbot_gazebo/test/test_drive.py#L213-L217), which uses the midpoint and a 0.02 m limit.

--8<-- "includes/simulation-test-pivot.html"

The controller uses the configured wheel separation $b_\text{cfg}$ to set the difference between wheel speeds. Odometry divides the difference in measured wheel travel by that same value. When the wheels follow their speed commands, the configured separation cancels out of the odometry calculation, as with [wheel radius](#three-views-of-the-motion).

To predict the robot's turn, assume the wheel radii are correct, the wheels roll without slipping at the commanded speeds, and the contacts are under the wheel centers. The distance between contacts then equals the URDF model's wheel separation $b_\text{model}$.

$$
\theta_\text{true} \approx 1.5\,\text{rad}\,\frac{b_\text{cfg}}{b_\text{model}}
$$

Increasing $b_\text{cfg}$ increases the predicted turn. Decreasing $b_\text{cfg}$ reduces the turn.

In [example 2](#try-the-three-views), $b_\text{cfg} = 0.95 b_\text{model}$. On either robot the ideal drive predicts $\theta_\text{true} = 1.425$ rad and odometry gives $\theta_\text{odom} = 1.500$ rad. The 0.075 rad gap passes.

In the [recorded Gazebo runs at that setting](https://github.com/ros-mobile-robots/diffbot/commit/7190c9a902d2205133967d32db5ce3548f24f0a8), Remo passed with a gap of 0.075 rad. The record reports a failure for DiffBot and gives its gap as 0.10 rad. Exactly 0.10 rad would pass. The reported digits alone cannot explain the failure. Even at the correct separation, DiffBot turned about 0.03 rad less than its odometry reported. A pass cannot establish the separation to within a few percent.

### 6. `publishtest`

When `test_drive.py` has ended, rostest stops everything and starts `sim_drive.launch` again for the second test node, `publish_diffbot` ([step 1][s1]). [`publishtest`](http://wiki.ros.org/rostest/Nodes#publishtest) checks the topics in its parameters in the test file: `joint_states` and the odometry must each get a message within 90 s. So it checks that both controllers started; `test_drive.py` doesn't use `joint_states`.

## Why the results differ from the commands

The commands ask for 0.6 m straight ahead and a 1.5 rad turn on the spot. The [measured motions](#read-the-results) differ slightly from these values and from each other; the [`test_forward()`](#the-checks) and [`test_turn()`](#5-test_turn) checks allow for those differences.

### Why the measured motion differs from the command

- **Timing:** `drive()` sends the command for 3 s of simulation time, but the last command stays in effect until `stop()`, nominally up to 50 ms longer: 1 cm or 0.025 rad more (the comment above `COMMAND_RATE`).
- **Acceleration and braking:** diff_drive_controller limits the acceleration (`diffbot_control.yaml`: 0.6 m/s² and 6 rad/s²), and it limits braking the same way, because `min_acceleration` defaults to the negative maximum. Speeding up to 0.2 m/s takes 0.33 s and covers 3.3 cm less than an instant start would. Braking after the zero command takes just as long and covers the same 3.3 cm more. `measure_motion()` measures after `stop()` has waited until the robot stands still, so the two cancel. The angular limit hardly matters for the turn.
- **Wheel speed:** in the simulation, each wheel's velocity is controlled by `DefaultRobotHWSim`'s PID controller with the robot's gains from `config/<model>/pid.yaml` ([DiffBot]({{ diffbot_repo_url }}/diffbot_control/config/diffbot/pid.yaml), [Remo]({{ diffbot_repo_url }}/diffbot_control/config/remo/pid.yaml)). A P gain alone leaves a speed error under load: when turning on the spot, Remo's wheels reached only about 80 % of the commanded speed ([diffbot#116](https://github.com/ros-mobile-robots/diffbot/issues/116)). An I term removes it, so both robots' odometry now shows 1.50 rad. Remo's P gain has to stay below about 0.035: its wheels weigh 32 g, and when a wheel doesn't touch the ground or slips, a higher gain makes the velocity loop unstable and the model explodes, as [the comment in its `pid.yaml`]({{ diffbot_src_url }}/diffbot_control/config/remo/pid.yaml#L7-L10) explains.

### Why the odometry and the true pose differ

The odometry only knows how far the wheels turned, and converts that with the wheel radius and separation from the robot's `geometry.yaml`. These are the robot's measured values, the same as in its URDF, so the odometry and the true pose agree closely: within 2 mm driving straight, and within 0.03 rad when turning on the spot. Remo's agree within 0.002 rad. DiffBot turns about 0.03 rad less than its odometry, which the odometry can't see: it only counts the wheel turns.

Two fixes made them agree this well:

- **Each robot's own geometry** ([diffbot#119](https://github.com/ros-mobile-robots/diffbot/pull/119)): both robots used to share a wheel radius of 0.0325 m and a separation of 0.145 m, while their URDFs had nominal values; the true distance was 1.8 % longer than the odometry. Now the configuration and the URDFs have the values measured on the robots.
- **Where the wheels touch the ground** ([diffbot#120](https://github.com/ros-mobile-robots/diffbot/pull/120), [remo_description#2](https://github.com/ros-mobile-robots/remo_description/pull/2)): Gazebo put the contacts of the robots' collision cylinders at their outer edges, so DiffBot turned 15 % less than its odometry, as if its wheels were 0.163 m apart instead of 0.138 m. Remo's wheels sank into the ground, which hid the same effect. A sphere with the wheel's radius touches the ground at one point in the wheel's center plane, and Remo's contacts no longer let its wheels sink.

The checks that compare the odometry and the true pose allow these differences. [Three views of the motion](#three-views-of-the-motion) explains why a wrong configuration can stay hidden in the odometry, and [the checks][s-checks] what the agreement checks rejected.

### Why the robots and repeated runs differ

- **The models differ.** Both have the measured 32 g wheels with a sphere collision and slightly soft, damped contacts with a friction of 1 (DiffBot's in [`common_macros.urdf.xacro`]({{ diffbot_repo_url }}/diffbot_description/urdf/include/common_macros.urdf.xacro), Remo's in [`robot.gazebo.xacro`]({{ remo_repo_url }}/urdf/include/robot.gazebo.xacro)). They differ in their bodies and casters, and each has its own wheel gains ([Tuning the simulated robot](../diffbot_gazebo.md#the-current-settings)).
- **Repeated runs agree.** In three runs of the same left turn, DiffBot's turn varied by 0.001 rad ([diffbot#137](https://github.com/ros-mobile-robots/diffbot/pull/137)) and Remo's by 0.002 rad. With its earlier collision cylinders and contact settings, a friction of 200, very stiff contacts and no damping, Remo's wheels jittered when turning, and its turn varied between 0.92 and 1.34 rad ([remo_description#2](https://github.com/ros-mobile-robots/remo_description/pull/2)).
- **Why runs can still differ:** Gazebo's physics computes the same result from the same inputs, but the test node's commands reach the simulation asynchronously, a few simulation steps earlier or later from run to run. A sensitive model, such as Remo's with its old cylinders and contacts, turns such small differences into visibly different results. A run of ROS and Gazebo isn't guaranteed to be repeatable step for step: CI once measured an outlier turn for DiffBot ([diffbot#118](https://github.com/ros-mobile-robots/diffbot/issues/118)).

[diffbot#118](https://github.com/ros-mobile-robots/diffbot/issues/118) tracks what's left of matching the models to the robots.

[Wheel Dynamics in Simulation](../theory/modeling-control/wheel-dynamics-simulation.md) explains the collision shapes, contacts and wheel gains behind these numbers, and [Tuning the simulated robot](../diffbot_gazebo.md#tuning-the-simulated-robot) lists each robot's values and how to tune them.

## How to add a test

As an example, the steps below add a test that drives backward. It runs for both robots, because both test files run [`test_drive.py`]({{ diffbot_src_url }}/diffbot_gazebo/test/test_drive.py).

1. **Write the test method.** Add it to the [`TestDrive`](#3-connecting-to-the-robot) class in `test_drive.py`, next to [`test_forward()`](#4-test_forward). The highlighted lines are the ones that differ from `test_forward()`:

    ```python title="test_backward_drive_matches_the_command() (example)" hl_lines="3 5"
    def test_backward_drive_matches_the_command(self) -> None:
        odom_motion, true_motion = self.measure_motion(
            linear_velocity=-FORWARD_VELOCITY, angular_velocity=0.0, duration=DURATION)
        motions = f'odometry {odom_motion}, true pose {true_motion}'
        expected_forward = -FORWARD_VELOCITY * DURATION
        for motion in (odom_motion, true_motion):
            self.assertAlmostEqual(motion.forward, expected_forward, delta=0.1, msg=motions)
            self.assertAlmostEqual(motion.left, 0.0, delta=0.1, msg=motions)
            self.assertAlmostEqual(motion.turned, 0.0, delta=0.2, msg=motions)
        self.assertAlmostEqual(odom_motion.forward, true_motion.forward, delta=0.03, msg=motions)
    ```

    A negative linear velocity drives backward, so [`forward`](#relative_pose) is negative: −0.6 m are expected. The tolerances are copied from `test_forward()` for a start. The method's name must start with `test`, so that [unittest](https://docs.python.org/3.8/library/unittest.html#unittest.TestLoader.testMethodPrefix) runs it, and it says what the test checks, as a sentence: the subject, the result, then the condition when one is needed. This name needs none. unittest runs it first, before `test_forward()`, because of the alphabetical order. That's fine, because each test checks only its own motion.

2. **Run it** for both robots, as in [Run it](#run-it):

    ```console
    rostest diffbot_gazebo sim_drive_diffbot.test
    rostest diffbot_gazebo sim_drive_remo.test
    ```

    The summary now lists `test_backward_drive_matches_the_command` too, for example `[diffbot_gazebo.rosunit-drive_diffbot/test_backward_drive_matches_the_command][passed]`.

3. **Look at the measured values** in the result file, as in [Read the results](#read-the-results). The first two lines are now `test_backward_drive_matches_the_command()`'s motions. In our run, DiffBot drove −0.57 m by the odometry and −0.58 m by the true pose, and turned 0.1 rad to the right on the way, more than when it drives forward. Remo drove −0.58 and −0.59 m, almost without turning.

4. **Choose the tolerances.** Each tolerance should allow what both robots measure and reject the mistakes the test should catch. To see what a mistake gives, make one on purpose: for example, make [`wheel_radius`](#three-views-of-the-motion) in [`config/diffbot/geometry.yaml`]({{ diffbot_src_url }}/diffbot_control/config/diffbot/geometry.yaml) 10 % bigger, run the test again, look at the values, and undo the change. Then set each tolerance between the two, and write in a comment what you measured.

5. **Keep the file's style:** [PEP 8](https://peps.python.org/pep-0008/) with ROS 2's line length of 99 characters ([ament_flake8's settings](https://github.com/ament/ament_lint/blob/rolling/ament_flake8/ament_flake8/configuration/ament_flake8.ini)), [type hints](https://docs.python.org/3/library/typing.html), and named constants instead of bare numbers in the commands. [diffbot's AGENTS.md](https://github.com/ros-mobile-robots/diffbot/blob/noetic-devel/AGENTS.md) has all the rules.

A test that needs another world or robot needs its own [`.test`](#1-the-test-file) file. Register it with [`add_rostest`](ci.md#writing-tests-and-debugging) in the package's [`CMakeLists.txt`]({{ diffbot_src_url }}/diffbot_gazebo/CMakeLists.txt#L219-L220), and give it its own [`gazebo_port`]({{ diffbot_src_url }}/diffbot_gazebo/test/sim_drive.launch#L9-L10) (the comment in [`sim_drive.launch`][s2] explains why).

[s1]: #1-the-test-file
[s2]: #2-the-launch-file
[s3]: #3-connecting-to-the-robot
[s5]: #5-test_turn
[s-drive]: #drive
[s-stop]: #stop
[s-rel]: #relative_pose
[s-checks]: #the-checks
