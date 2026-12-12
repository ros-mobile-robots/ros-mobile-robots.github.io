# Test: The EKF in Gazebo

The test proves one thing in the simulation: when the wheel odometry reports a wrong turn, the EKF's heading $\theta$ still follows the robot's true turn, because the filter takes the yaw rate $\tilde\omega_z$ from the IMU. The test makes the wheel odometry wrong on purpose. It gives the drive controller a wheel separation $b_c$ that is 25 % larger than the simulated robot's wheel separation $b$. The same simulation also checks that only the EKF publishes the transform `odom → base_footprint`. Both simulated robots run the test, DiffBot and Remo. The test doesn't show how the filter behaves on the real robot. [What the test doesn't show](#what-the-test-doesnt-show) lists the differences.

[`test_ekf.py`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py) has two tests:

| Test | What it checks | Limit |
|:--|:--|:--|
| [`test_ekf_follows_the_true_turn_with_a_wrong_wheel_separation`](#the-checks-on-the-turn) | In a left turn of 3 s: the IMU sample validator forwards the IMU's samples, the wheel odometry's turn falls behind the true turn, and the EKF's turn is the true turn | more than 45 Hz, more than 0.15 rad behind, within 0.05 rad |
| [`test_ekf_is_the_only_odom_tf_publisher`](#who-publishes-the-transform) | Only the node `/diffbot/ekf_localization` publishes the transform `odom → base_footprint` on the topic `/tf` | exactly one node |

## The turn from above

The figure shows the turn test from above, with the values of a saved run and one drawing for each simulated robot. In a drawing, the robot starts with its heading along the dashed line to the right and turns left, counterclockwise. Each arc is one turn from this start: the robot's true turn $\Delta\theta_\text{true}$ from Gazebo, the turn $\Delta\theta_\text{EKF}$ of the EKF's estimate and the turn $\Delta\theta_\text{odom}$ of the wheel odometry. The label at the end of an arc is the arc's name in the line that the test prints, `true`, `EKF` or `odometry`, with the measured turn. The robot is drawn as it stands after the turn, and the line on its body points forward. The small green sector at the end of the EKF's arc is where this arc has to end: 0.05 rad to each side of the true turn, as the label "allowed ±0.05 rad" in the drawing's upper left says. The line above a drawing gives the robot's two wheel separations $b$ and $b_c$, and the list under the drawing gives the results of the two checks on the turn.

--8<-- "includes/localization-test-gazebo.html"

The table lists the values of the figure, one column for each simulated robot. The run was in the dev container's image, at the commit `3ef4a91` of [diffbot#154](https://github.com/ros-mobile-robots/diffbot/pull/154):

| Measurement | DiffBot | Remo |
|:--|--:|--:|
| Wheel separation $b$ of the simulated robot | 0.138 m | 0.144 m |
| Controller's wheel separation $b_c$ | 0.1725 m | 0.18 m |
| True turn $\Delta\theta_\text{true}$ | 1.849 rad | 1.873 rad |
| Wheel odometry's turn $\Delta\theta_\text{odom}$ | 1.479 rad | 1.499 rad |
| EKF's turn $\Delta\theta_\text{EKF}$ | 1.844 rad | 1.870 rad |
| Rate of the validated IMU samples | 49.7 Hz | 50.0 Hz |

The two checks on the turn compare these turns. For DiffBot, they work out as follows:

- **The EKF follows the true turn:** $|\Delta\theta_\text{EKF} - \Delta\theta_\text{true}| = |1.844\ \text{rad} - 1.849\ \text{rad}| = 0.005\ \text{rad}$. The test allows at most 0.05 rad, the green sector.
- **The wheel odometry falls behind:** $\Delta\theta_\text{true} - \Delta\theta_\text{odom} = 1.849\ \text{rad} - 1.479\ \text{rad} = 0.370\ \text{rad}$. The test requires more than 0.15 rad.

## Run it

In the [dev container](../../../../development/dev-container.md), in the built workspace, run the test for each simulated robot:

```console
rostest diffbot_gazebo sim_ekf_diffbot.test
rostest diffbot_gazebo sim_ekf_remo.test
```

A pass ends with `* RESULT: SUCCESS` under `SUMMARY`, after one `[passed]` line for each of the two tests. CI runs both files with the repository's other tests, as [Testing and CI](../../../../development/ci.md#ekf-tests) describes.

??? example "The output of a passing run, and the line that the test prints"

    [Run it](../../../../development/simulation-test.md#run-it) and [Read the results](../../../../development/simulation-test.md#read-the-results) on Simulation Test explain rostest's options, its output and its result files. A passing run of [`sim_ekf_diffbot.test`]({{ ekf_src_url }}/diffbot_gazebo/test/sim_ekf_diffbot.test) ends with:

    ```console
    [diffbot_gazebo.rosunit-ekf_diffbot/test_ekf_follows_the_true_turn_with_a_wrong_wheel_separation][passed]
    [diffbot_gazebo.rosunit-ekf_diffbot/test_ekf_is_the_only_odom_tf_publisher][passed]

    SUMMARY
     * RESULT: SUCCESS
     * TESTS: 2
     * ERRORS: 0
     * FAILURES: 0
    ```

    The test prints the measured turn in one line, which rostest copies into the result file `rosunit-ekf_diffbot.xml`. In the saved run, the line was:

    ```text
    controller's wheel separation 0.1725 m; turned: true 1.849 rad, odometry 1.479 rad, EKF 1.844 rad; validated IMU 49.7 Hz
    ```

## What a pass proves and what a failure means

The test gives the controller a wheel separation 25 % too large, so the wheel odometry reports about 20 % less than the true turn. A pass proves that in the simulation the EKF's turn lies within 0.05 rad of the true turn, the wheel odometry's turn falls more than 0.15 rad behind, the validator forwards the IMU's samples at more than 45 Hz, and only the EKF publishes the transform `odom → base_footprint`.

A failure names the test and the check. The turn test checks four things in a fixed order, from [the setup](#the-checks-on-the-turn) to the EKF's turn, so the first failing check says how far the run got. A missing source of a heading fails before the turn, with the names of the silent sources.

### What the test doesn't show

- **The real gyroscope:** the simulated IMU has noise but no bias and no mounting error.
- **The real robot's rates and delays:** in the simulation, both inputs are stamped with the simulation's time. The rate check counts the validated IMU samples over the turn, so it doesn't show that each message arrived on time.
- **Other errors of the wheels:** one constant factor on a turn on the spot, no varying slip, no driving forward.
- **The position and turns of more than $\pi$:** the test compares the three turns only.

??? note "The details"

    - **The real gyroscope:** the simulated IMU adds random noise to the true yaw rate and reports the matching variance $\sigma^2$. It has no bias and no mounting error. [IMU: Simulation](../../simulation/index.md) describes the sensor.
    - **The real robot's rates and delays:** in the simulation, the wheel odometry and the IMU are both configured for 50 Hz and stamped with simulation time. The saved DiffBot run measured 49.7 Hz of validated IMU samples. On the robot, the wheel odometry arrives at most 10 times per second, as [The other settings](../../robot_localization.md#the-other-settings) on the Localization page explains. [How it's tested](../../robot_localization.md#how-its-tested) on the same page lists what the tests don't show about the robot's rates and delays.
    - **Other errors of the wheels:** the test's error is one constant factor on a turn on the spot. The test has no slip that comes and goes and no driving forward.
    - **The position:** the test compares the three turns only, not the positions $x$ and $y$.
    - **Turns of more than $\pi$:** [`turned()`](#reading-the-three-headings) returns a change of the heading between $-\pi$ and $\pi$.

## What the simulation starts

[`sim_ekf_diffbot.test`]({{ ekf_src_url }}/diffbot_gazebo/test/sim_ekf_diffbot.test) and [`sim_ekf_remo.test`]({{ ekf_src_url }}/diffbot_gazebo/test/sim_ekf_remo.test) start the simulation with the EKF on and the drive controller's wheel separation set to 1.25 times the robot's, and run [`test_ekf.py`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py).

??? example "The rostest file and the launch files"

    Two rostest files run the test, [`sim_ekf_diffbot.test`]({{ ekf_src_url }}/diffbot_gazebo/test/sim_ekf_diffbot.test) for the simulated DiffBot and [`sim_ekf_remo.test`]({{ ekf_src_url }}/diffbot_gazebo/test/sim_ekf_remo.test) for the simulated Remo. A rostest file is a launch file with a `<test>` element. rostest starts the file's nodes, runs the test node and stops everything when the test node ends, as [the test file on Simulation Test](../../../../development/simulation-test.md#1-the-test-file) explains. The excerpt shows what DiffBot's file starts, from [`sim_ekf_diffbot.test`, lines 9–21]({{ ekf_src_url }}/diffbot_gazebo/test/sim_ekf_diffbot.test#L9-L21):

    ```xml title="sim_ekf_diffbot.test: the simulation with the EKF, the wheel separation and the test node" linenums="9"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/sim_ekf_diffbot.test:9:21"
    ```

    - **[`sim_drive.launch`]({{ ekf_src_url }}/diffbot_gazebo/test/sim_drive.launch):** starts the simulation that the other simulation tests use too. [`ekf`](../../robot_localization.md#what-the-launch-files-do-with-ekf) set to `true` switches the EKF on.
    - **[`gazebo_port`]({{ ekf_src_url }}/diffbot_gazebo/test/sim_ekf_diffbot.test#L11):** is the port of this test file's Gazebo server. Each simulation test file has a port of its own, because catkin runs the test files at the same time.
    - **[`wheel_separation`]({{ ekf_src_url }}/diffbot_gazebo/test/sim_ekf_diffbot.test#L15):** the `<param>` line comes after the include, so its value replaces the value that the included files loaded from the robot's [`geometry.yaml`]({{ ekf_src_url }}/diffbot_control/config/diffbot/geometry.yaml). 0.1725 m is 1.25 times DiffBot's 0.138 m. `sim_ekf_remo.test` sets 0.18 m, 1.25 times Remo's 0.144 m.
    - **The test node:** [`ekf_diffbot`]({{ ekf_src_url }}/diffbot_gazebo/test/sim_ekf_diffbot.test#L17) runs [`test_ekf.py`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py). The node's private parameter [`model`]({{ ekf_src_url }}/diffbot_gazebo/test/sim_ekf_diffbot.test#L20) names the robot whose `geometry.yaml` the test reads.

    The next excerpt shows how `ekf` reaches the drive controller's launch file, from [`sim_drive.launch`, lines 15–25]({{ ekf_src_url }}/diffbot_gazebo/test/sim_drive.launch#L15-L25):

    ```xml title="sim_drive.launch: Gazebo without a window, and the controllers with the ekf argument" linenums="15"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/sim_drive.launch:15:25"
    ```

    [`diffbot_view.launch`]({{ ekf_src_url }}/diffbot_gazebo/launch/diffbot_view.launch) starts Gazebo's server and spawns the robot from its URDF model. [`diffbot_control.launch`]({{ ekf_src_url }}/diffbot_control/launch/diffbot_control.launch) loads the drive controller's configuration, with the robot's `geometry.yaml`, and starts the controllers. With `ekf` true, `diffbot_control.launch` also sets the controller's [`enable_odom_tf`](../../robot_localization.md#what-the-launch-files-do-with-ekf) to `false` and includes [`ekf.launch`]({{ ekf_src_url }}/diffbot_control/launch/ekf.launch), which starts the IMU sample validator and the EKF, as [Which launch file starts what](../../robot_localization.md#which-launch-file-starts-what) shows.

## Why a wrong wheel separation

With a wheel separation $b_c$ 1.25 times the robot's $b$, the drive controller turns the robot 25 % more than its wheel odometry reports. The IMU measures the true turn, so the EKF's turn follows the robot and the wheel odometry's doesn't.

??? note "The wheel separation in the drive controller, with the numbers of the test"

    The drive controller, `diff_drive_controller`, uses its [`wheel_separation`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L282) parameter twice. It turns a commanded yaw rate into two wheel speeds, and it turns the wheels' movement back into the odometry's yaw rate. $b$ is the wheel separation of the simulated robot, the distance between its two wheels in the URDF model. $b_c = 1.25\,b$ is the controller's value. The factor 1.25 is the test's [`SEPARATION_SCALE`](#the-constants). For a commanded yaw rate $\omega_\text{cmd}$, the controller makes the right wheel's speed $v_r$ larger than the left wheel's speed $v_l$ by

    $$
    v_r - v_l = \omega_\text{cmd}\, b_c
    $$

    The wheels of the simulated robot are $b$ apart, so the robot turns with the yaw rate

    $$
    \omega_z = \frac{v_r - v_l}{b} = \frac{b_c}{b}\,\omega_\text{cmd} = 1.25\,\omega_\text{cmd}
    $$

    The wheel odometry divides the same speed difference by $b_c$ and reports $\omega_\text{cmd}$. So the robot turns 25 % more than its wheel odometry says. This constant error stands in for the errors of a real robot's wheels, slip and a wheel separation that is a little off. The simulated IMU measures the robot's true yaw rate $\omega_z$ and reports it with noise, as $\tilde\omega_z$. A filter that follows the IMU ends at the true heading, and a filter that follows the wheels ends where the wheel odometry ends.

    The test commands $\omega_\text{cmd}$ = 0.5 rad/s ([`TURN_VELOCITY`](#the-constants)) for 3 s ([`DURATION`](#the-constants)). For these round numbers, the wheel odometry reports 1.5 rad and the robot turns 1.875 rad.

    In a run, the measured turns are a little smaller than these round numbers, as [the figure](#the-turn-from-above) shows. The true turn stays 1.25 times the wheel odometry's turn.

## The constants

??? example "The constants of `test_ekf.py`"

    The excerpt shows the topics, the names and the numbers of the test, from [`test_ekf.py`, lines 41–69]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L41-L69). [`STARTUP_TIMEOUT`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L60) and [`POLL_INTERVAL`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L61) are seconds of wall time, the computer's clock. [`DURATION`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L55) and [`SETTLE`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L62) are seconds of simulation time, Gazebo's clock.

    ```python title="test_ekf.py: the constants" linenums="41"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:41:69"
    ```

## Reading the three headings

The class [`HeadingObserver`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L114-L175) subscribes to the true pose from Gazebo, the wheel odometry and the EKF's estimate, and keeps the latest heading $\theta$ of each. It also counts the IMU samples that the validator forwards.

??? example "`yaw()`, `turned()` and `HeadingObserver`"

    The test compares three headings $\theta$ of the robot: the true heading from Gazebo, the heading of the wheel odometry and the heading of the EKF's estimate. Each of these three sources publishes on a topic. The class [`HeadingObserver`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L114-L175) subscribes to the topics and keeps the latest heading of each source. [Waiting until everything runs](#waiting-until-everything-runs) and [The turn](#the-turn) show where the test reads them.

    A message of these topics carries a pose, not a heading. The excerpt shows the two functions that turn a pose into a heading and two headings into a turn, from [`test_ekf.py`, lines 86–94]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L86-L94):

    ```python title="test_ekf.py: yaw() and turned()" linenums="86"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:86:94"
    ```

    - **[`yaw()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L86-L89):** a pose stores its orientation as a quaternion. [`euler_from_quaternion()`](https://github.com/ros/geometry/blob/1.13.2/tf/src/tf/transformations.py#L1089) returns roll, pitch and yaw, and `yaw()` returns the third, the [heading $\theta$](../../../../theory/preliminaries/quaternions.md#the-headings-symbol).
    - **[`turned()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L92-L94):** returns the change of the heading from `start` to `end`, between $-\pi$ and $\pi$. The turn of this test is less than 2 rad, so the result is the turn itself.

    The next excerpt shows the type [`Headings`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L106-L111) and how a `HeadingObserver` starts, from [`test_ekf.py`, lines 106–134]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L106-L134):

    ```python title="test_ekf.py: Headings and HeadingObserver.__init__()" linenums="106"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:106:134"
    ```

    - **`Headings`:** the robot's heading at one moment by each source, in rad. `true` is from Gazebo, `odometry` from the drive controller's wheel odometry and `ekf` from the EKF's estimate.
    - **`true_heading`, `odometry_heading` and `ekf_heading`:** the observer's latest heading of each source. Each is `None` until the first message of its source arrives.
    - **`sample_count`:** the number of samples that the IMU sample validator forwarded since the observer was created.
    - **The four subscribers:** they read the drive controller's wheel odometry ([`WHEEL_ODOMETRY_TOPIC`](#the-constants)), the EKF's estimate ([`FILTERED_TOPIC`](#the-constants)), Gazebo's model states ([`MODEL_STATES_TOPIC`](#the-constants)), which carry the robot's true pose, and the validator's output ([`VALIDATED_IMU_TOPIC`](#the-constants)). The subscriber of the model states keeps one message, [`MODEL_STATES_QUEUE_SIZE`](#the-constants), because only the latest true pose matters. The subscriber of the validated samples keeps up to 100 messages, [`IMU_QUEUE_SIZE`](#the-constants), because the test counts every sample.
    - **`lock`:** several threads use the observer's four values, the three headings and `sample_count`. rospy has one receiving thread for each publisher connection of a subscribed topic, and calls the subscriber's callback in that thread. Each of the four topics has one publisher, so the four callbacks run in four threads. The test itself runs in the test node's main thread, which calls [`setUpClass()`](#waiting-until-everything-runs) and the tests and reads the observer. The lock lets one thread at a time read or change the four values. So the test gets the three headings as one copy, and no callback changes a heading while the test copies them. The three headings are the latest of each source, not headings of the same instant.

    Each callback stores what the test needs from one message. The excerpt shows the four callbacks, from [`test_ekf.py`, lines 136–155]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L136-L155):

    ```python title="test_ekf.py: the callbacks of HeadingObserver" linenums="136"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:136:155"
    ```

    - **[`on_wheel_odometry()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L136-L139) and [`on_filtered_odometry()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L141-L144):** both topics carry [`nav_msgs/Odometry`](../../robot_localization.md#the-messages-and-their-fields) messages. Each callback stores the heading of the message's pose, `yaw(message.pose.pose)`.
    - **[`on_model_states()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L146-L150):** Gazebo publishes the poses of all models in one message. The callback takes the pose of the model named [`MODEL_NAME`](#the-constants). Gazebo's model of the robot is named `diffbot` for DiffBot and for Remo.
    - **[`on_validated_imu()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L152-L155):** counts a sample that the IMU sample validator forwarded.
    - **`with self.lock`:** each callback takes the lock before it changes its value and gives the lock back at the end of the `with` block. While another thread holds the lock, the callback waits.

    The test reads the observer through three methods, and each holds the lock while it reads. The excerpt shows them, from [`test_ekf.py`, lines 157–175]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L157-L175):

    ```python title="test_ekf.py: latest(), silent_sources() and validated_sample_count()" linenums="157"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:157:175"
    ```

    - **[`latest()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L157-L163):** returns the latest heading of each source as one `Headings`. It returns `None` until each of the three sources has sent a heading.
    - **[`silent_sources()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L165-L170):** returns the names of the sources that haven't sent a heading yet, out of `Gazebo`, `odometry` and `EKF`. `setUpClass()` puts them into its failure message.
    - **[`validated_sample_count()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L172-L175):** returns the number of validated IMU samples so far.

## Waiting until everything runs

[`setUpClass()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L186-L198) starts the observers and the command publisher and waits, at most [`STARTUP_TIMEOUT`](#the-constants), 120 s of wall time, until each of the three sources has sent a heading and the drive controller listens to the commands.

??? example "`setUpClass()` and `ready()`"

    unittest calls [`setUpClass()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L186-L198) once, before the first test of the class. `setUpClass()` creates the test's node, a [`HeadingObserver`](#reading-the-three-headings), the observer of the topic `/tf` and the publisher of the velocity commands. Then it waits until [`ready()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L201-L204) returns true. The excerpt shows both methods, from [`test_ekf.py`, lines 185–204]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L185-L204):

    ```python title="test_ekf.py: setUpClass() and ready()" linenums="185"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:185:204"
    ```

    - **`cls.heading_observer`:** from its creation on, the `HeadingObserver` keeps the latest headings and counts the validated IMU samples.
    - **`cls.odom_tf_observer`:** [`OdomTfObserver()`](odom-tf.md#the-observer) starts to count who publishes the transform `odom → base_footprint`, for the second test. [The Transform's Publisher](odom-tf.md#the-observer) explains this observer.
    - **`cls.command`:** publishes the velocity commands on [`CMD_VEL_TOPIC`](#the-constants), the drive controller's command topic.
    - **`ready()`:** is true when [`latest()`](#reading-the-three-headings) returns headings, so a heading arrived from each of the three sources, and the drive controller has connected to the command topic. ROS loses a command that is published before this connection exists.
    - **[`STARTUP_TIMEOUT`](#the-constants):** after 120 s of wall time, `setUpClass()` raises an [`AssertionError`](https://docs.python.org/3/library/exceptions.html#AssertionError). Its message names the sources that sent no heading, from [`silent_sources()`](#reading-the-three-headings), and the number of subscribers to the commands.

## The turn

[`measure_turn()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L212-L233) turns the robot on the spot at 0.5 rad/s for 3 s of simulation time, stops it, and returns the turn that each source saw and the rate of the validated IMU samples.

??? example "`measure_turn()` and `TurnMeasurement`"

    [`measure_turn()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L212-L233) turns the robot on the spot and returns what each source saw. It reads the headings with [`latest_headings()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L206-L210). The excerpt shows both methods, from [`test_ekf.py`, lines 206–233]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L206-L233):

    ```python title="test_ekf.py: latest_headings() and measure_turn()" linenums="206"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:206:233"
    ```

    `latest_headings()` returns what [`latest()`](#reading-the-three-headings) of the [`HeadingObserver`](#reading-the-three-headings) returns. Its `assert` stops the test if that is `None`. After [`setUpClass()`](#waiting-until-everything-runs), which waited for a heading of each source, `latest()` returns a [`Headings`](#reading-the-three-headings).

    1. `measure_turn()` reads the three headings with `latest_headings()` into `start`, notes the count of validated IMU samples and reads the simulation time.
    2. For [`DURATION`](#the-constants), 3 s of simulation time, it publishes a [`Twist`](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html) command with `angular.z` set to [`TURN_VELOCITY`](#the-constants), 0.5 rad/s, at [`COMMAND_RATE`](#the-constants), 20 times per second. A positive yaw rate is a left turn. The command has no forward speed, so the robot turns on the spot.
    3. It computes the rate of the validated IMU samples: the number of samples that [`validated_sample_count()`](#reading-the-three-headings) counted during the turn, divided by the time that the turn took.
    4. In the `finally` block, it publishes a command of zero. The robot stops also when an error ends the loop early.
    5. It waits [`SETTLE`](#the-constants), 1 s of simulation time, until the robot stands.
    6. It reads the three headings again into `stopped` and returns a [`TurnMeasurement`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L72-L83). For each source, [`turned()`](#reading-the-three-headings) gives the turn from the heading in `start` to the heading in `stopped`, for example `turned(start.true, stopped.true)`.

    The excerpt shows the result's type, from [`test_ekf.py`, lines 72–83]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L72-L83):

    ```python title="test_ekf.py: TurnMeasurement" linenums="72"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:72:83"
    ```

    [`report()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L80-L83) returns the three turns as one line of text. The test prints this line and puts it into the message of a failed check.

## The checks on the turn

The excerpt shows the test method, from [`test_ekf.py`, lines 271–281]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L271-L281). The method first reads the controller's wheel separation from the parameter server and checks it, so a wrong setup fails before the robot is commanded to turn. Then the method measures one turn and makes the other three assertions:

```python title="test_ekf.py: the turn test" linenums="271"
--8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:271:281"
```

In the list, $\Delta\theta_\text{true}$ is the robot's true turn, $\Delta\theta_\text{odom}$ the wheel odometry's turn and $\Delta\theta_\text{EKF}$ the turn of the EKF's estimate, as in [the figure](#the-turn-from-above).

1. **The wheel separation is the scaled one**, [`assert_wheel_separation_is_scaled()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L235-L242): the parameter [`/diffbot/mobile_base_controller/wheel_separation`](#what-the-simulation-starts) is [`SEPARATION_SCALE`](#the-constants) times the [`wheel_separation`](#why-a-wrong-wheel-separation) in the robot's [`geometry.yaml`]({{ ekf_src_url }}/diffbot_control/config/diffbot/geometry.yaml), within [`SEPARATION_TOLERANCE`](#the-constants), 10⁻⁶ m. This check shows that the rostest file's value reached the controller's parameter and still fits the robot's geometry.
2. **The validator forwards the IMU**, [`assert_validated_imu_rate()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L244-L248): during the turn, the samples on the topic `/diffbot/imu/data_validated` arrived at more than [`MIN_IMU_RATE_SHARE`](#the-constants) times [`IMU_RATE`](#the-constants), 0.9 · 50 Hz = 45 Hz. Without the validated samples, the EKF would have only the wheel odometry.
3. **The wheel odometry falls behind**, [`assert_odometry_falls_behind()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L250-L254): $\Delta\theta_\text{true} - \Delta\theta_\text{odom}$ is more than [`MIN_ODOMETRY_ERROR`](#the-constants), 0.15 rad. This check shows that the error that the test needs is there. With the scaled separation, the wheel odometry reports 1 / 1.25 of the true turn, so the difference is a fifth of the true turn.
4. **The EKF follows the true turn**, [`assert_ekf_follows_the_true_turn()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L256-L259): $|\Delta\theta_\text{EKF} - \Delta\theta_\text{true}|$ is at most [`EKF_TOLERANCE`](#the-constants), 0.05 rad.

Checks 3 and 4 compare the turns. The excerpt shows them, from [`test_ekf.py`, lines 250–259]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L250-L259):

```python title="test_ekf.py: the checks of the turns" linenums="250"
--8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:250:259"
```

Both messages end with `measurement.report()`, the three turns, so a failure shows the measured values.

??? example "The first two assertion methods and the robot's own wheel separation"

    The next excerpt shows the first two assertion methods, from [`test_ekf.py`, lines 235–248]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L235-L248):

    ```python title="test_ekf.py: the first two assertions" linenums="235"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:235:248"
    ```

    `assert_wheel_separation_is_scaled()` gets the robot's own value from [`nominal_wheel_separation()`]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L97-L103). The excerpt shows this function, from [`test_ekf.py`, lines 97–103]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L97-L103):

    ```python title="test_ekf.py: nominal_wheel_separation()" linenums="97"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:97:103"
    ```

    [The turn from above](#the-turn-from-above) lists what the test measured in a run, and works out checks 3 and 4 with these values.

## Who publishes the transform

With the EKF on, the EKF has to publish the transform `odom → base_footprint`, and the drive controller must not. The test counts the transform's publishers on `/tf` for 3 s and expects only `/diffbot/ekf_localization`, and the controller's [`enable_odom_tf`](../../robot_localization.md#what-the-launch-files-do-with-ekf) false.

??? example "The test"

    With the EKF on, the EKF has to publish the transform `odom → base_footprint`, and the drive controller must not. The excerpt shows the second test, from [`test_ekf.py`, lines 261–269]({{ ekf_src_url }}/diffbot_gazebo/test/test_ekf.py#L261-L269):

    ```python title="test_ekf.py: only the EKF publishes odom → base_footprint" linenums="261"
    --8<-- "{{ ekf_src_raw }}/diffbot_gazebo/test/test_ekf.py:261:269"
    ```

    1. The test waits until `self.odom_tf_observer` has seen a first transform `odom → base_footprint`, at most [`STARTUP_TIMEOUT`](#the-constants).
    2. It waits [`OBSERVE`](odom-tf.md#the-observer), 3 s of simulation time, while the observer keeps counting.
    3. It expects exactly one publishing node in the observer's counts, [`EKF_NODE`](#the-constants), which is `/diffbot/ekf_localization`.
    4. It expects the controller's parameter [`enable_odom_tf`](../../robot_localization.md#what-the-launch-files-do-with-ekf), which [`ODOM_TF_PARAMETER`](#the-constants) names, to be `false`.

    This observer counts from [`setUpClass()`](#waiting-until-everything-runs) on. unittest runs a class's test methods in alphabetical order, so the turn test runs first, and the count covers the turn too. In the saved run, the observer counted 375 transforms for DiffBot and 371 for Remo, all from `/diffbot/ekf_localization`. [The Transform's Publisher](odom-tf.md) explains the observer and the same check without the EKF.
