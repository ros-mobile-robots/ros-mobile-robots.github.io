# Video Driver Tests

The [simulation video recorder](../ci.md#simulation-video) sends the same velocity commands as the simulation test. A video could look plausible even if a command arrives too early or the driver omits a stop. [`test_drive_for_video.py`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py) observes actual ROS messages from [`drive_for_video.py`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py) on a clock that the test controls.

These [workspace tests](../ci.md#running-the-checks-locally) check what the driver publishes and writes to disk. They run without Gazebo or a robot. The [simulation test](../simulation-test.md#three-views-of-the-motion) measures motion in Gazebo.

## A fresh driver for each test

The [rostest file]({{ sim_video_src_url }}/diffbot_gazebo/test/drive_for_video.test#L1-L8) selects simulation time. Both tests share a 120 s limit for the test node. Each starts its own driver.

```xml title="drive_for_video.test" linenums="1"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/drive_for_video.test:1:8"
```

The test controls the clock that schedules commands. The computer's clock measures how long the test waits for connections, messages and shutdown. The [test constants]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L25-L33) set limits on this elapsed time (wall time). The command period comes from the [simulation test's settings]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive.py#L36-L44). At 20 Hz one period is 0.05 s of simulation time.

```python title="test_drive_for_video.py" linenums="25"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:25:33"
```

In [`setUp`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L43-L75) the test publishes the clock and prepares an odometry publisher. The test queues the driver's velocity messages. It starts the driver with `--pad 0` so the drive needs no extra footage before or after it. The test advances the clock until the command publisher connects. The connection has a 15 s wall time limit.

??? example "Starting the driver and connecting the test node"
    ```python title="test_drive_for_video.py" linenums="43"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:43:75"
    ```

The [clock helper]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L83-L91) advances simulation time by the requested step. The log helper signals completion when `/drive_for_video` logs a message beginning with [`Drove`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L180-L186) after recording the end mark.

```python title="test_drive_for_video.py" linenums="83"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:83:91"
```

## Both motions and stops on schedule

Follow the clock ticks and the readiness signals into the driver. The test sends an odometry message and creates empty `.jpg` files in place of camera images. Then follow the commands and the JSON file to the checks against the expected drive.

<figure markdown>

```mermaid
graph TD
    clock["Clock ticks"] --> driver["Video driver"]
    ready["Odometry and files"] --> driver
    driver --> commands["Commands and stops"]
    driver --> record["Drive JSON"]
```

<figcaption>Messages and drive data on a stepped clock</figcaption>
</figure>

The [schedule test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L158-L169) builds two expected velocity messages from the [simulation test's commands]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive.py#L36-L44). The first sets forward speed to 0.2 m/s and the second sets turn rate to 0.5 rad/s. All other components stay zero. Each 3 s motion ends with a zero command and a 1 s wait.

```python title="test_drive_for_video.py" linenums="158"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:158:169"
```

### The first command

After the publisher connects, the [readiness helper]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L93-L103) sends one odometry message and keeps creating numbered, empty `.jpg` files until the first command reaches the queue. It allows 15 s of wall time for this step. The driver [waits for new frames]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L165-L169) by [counting names that end in `.jpg`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L80-L84). A driver exit before the first command fails the check.

```python title="test_drive_for_video.py" linenums="93"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:93:103"
```

### The command at each tick

For each motion the [message checks]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L105-L120) expect 60 commands, one per tick, then a zero velocity. Each queue read waits up to 3 s of wall time for the expected command. The first command is already queued. Each message must match exactly. With the clock held still, the queue must stay empty for another 0.02 s of wall time. This catches an extra command delivered during that interval.

```python title="test_drive_for_video.py" linenums="105"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:105:120"
```

### The last tick of each stop

The [stop check]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L122-L127) advances by 0.95 s of simulation time in one step. It expects no queued command for 0.02 s of wall time, then advances the remaining 0.05 s. After the first stop the next expected command is the turn.

```python title="test_drive_for_video.py" linenums="122"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:122:127"
```

### The end mark and recorded commands

After the second stop, the [exit check]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L129-L141) allows 3 s of wall time for the driver's [`Drove` message]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L180-L186). The test then advances the simulated clock so the driver can finish its [extra wait for the camera]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L185). With zero padding, that wait lasts [0.5 s of simulation time]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L55-L57). The driver has 5 s of wall time to exit. It must return status 0 and the queue must stay empty for the final 0.02 s check.

```python title="test_drive_for_video.py" linenums="129"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:129:141"
```

Two different requested durations could end on the same tick. The [JSON check]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L143-L156) therefore compares the command rate, both motions including their durations and the stop time exactly. The difference between the recorded end and start times must equal 8 s of simulation time to six decimal places.

```python title="test_drive_for_video.py" linenums="143"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:143:156"
```

## Repeated timestamps before odometry arrives

Once the driver's command publisher connects to the test, trace what happens when the test withholds odometry and repeatedly sends the same clock reading. The driver's [watchdog]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L144-L162) checks whether simulation time has advanced in the last [30 s of wall time]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L11-L12).

<figure markdown>

```mermaid
graph TD
    clock["Repeated timestamp"] --> wait["Waiting for odometry"]
    wait --> fail["Driver exits with error"]
    fail --> empty["No drive JSON"]
```

<figcaption>Stalled clock during driver startup</figcaption>
</figure>

The [stall test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L171-L182) sleeps for 0.02 s between sends. It polls until the driver exits or 35 s have elapsed. At the final check, at least 25 s must have elapsed, the exit status must be nonzero and `drive.json` must be absent.

```python title="test_drive_for_video.py" linenums="171"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:171:182"
```
