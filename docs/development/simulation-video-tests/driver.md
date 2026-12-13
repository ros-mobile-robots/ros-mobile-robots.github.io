# Video Driver Tests

The [simulation video recorder](../ci.md#simulation-video) sends the same velocity commands as the simulation test. A video could look plausible even if a command arrives too early or the driver omits a stop. [`test_drive_for_video.py`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py) observes actual ROS messages from [`drive_for_video.py`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py) on a clock that the test controls.

These [workspace tests](../ci.md#running-the-checks-locally) check what the driver publishes and writes to disk. They run without Gazebo or a robot. The [simulation test](../simulation-test.md#three-views-of-the-motion) measures motion in Gazebo.

## A fresh driver for each test

The [rostest file]({{ sim_video_src_url }}/diffbot_gazebo/test/drive_for_video.test#L1-L8) selects simulation time and gives the test node 120 s. Each test starts its own driver.

```xml title="drive_for_video.test" linenums="1"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/drive_for_video.test:1:8"
```

The [test constants]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L25-L33) separate the command period on the simulation clock from the wall time allowed for connections, messages and shutdown. The command period comes from the [simulation test's settings]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive.py#L36-L44). At 20 Hz one period is 0.05 s of simulation time.

```python title="test_drive_for_video.py" linenums="25"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:25:33"
```

In [`setUp`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L43-L75) the test publishes the clock and prepares an odometry publisher. It collects the driver's velocity messages in a queue and listens for the driver's end mark in the ROS log. It starts the driver with a temporary folder and zero padding, then advances the clock until the command publisher connects. The connection has a 15 s wall time limit.

??? example "Starting the driver and connecting the test node"
    ```python title="test_drive_for_video.py" linenums="43"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:43:75"
    ```

The [clock and log helpers]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L83-L91) advance the timestamp by a chosen step and signal the end mark only for the driver's “Drove” message.

```python title="test_drive_for_video.py" linenums="83"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:83:91"
```

## Both motions and stops on schedule

Trace the two inputs to the driver, then follow the two outputs the test compares. The test supplies odometry and empty JPEG files to signal readiness. The driver sends velocity messages and records the drive in JSON.

```mermaid
flowchart TD
    accTitle: Messages and drive data on a stepped clock
    clock["Clock ticks"] --> driver["Video driver"]
    ready["Odometry and files"] --> driver
    driver --> commands["Commands and stops"]
    driver --> record["Drive JSON"]
```

The [schedule test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L158-L169) builds two expected velocity messages from the [simulation test's commands]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive.py#L36-L44). The first sets forward speed to 0.2 m/s and the second sets turn rate to 0.5 rad/s. All other components stay zero. Each 3 s motion ends with a zero command and a 1 s wait.

```python title="test_drive_for_video.py" linenums="158"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:158:169"
```

### The first command

The [readiness helper]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L93-L103) publishes an odometry message and creates numbered JPEG filenames until the first command arrives. The driver [counts new filenames]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L165-L169). No image data is needed. A driver exit or a wait of 15 s of wall time without a command fails the check.

```python title="test_drive_for_video.py" linenums="93"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:93:103"
```

### The command at each tick

For each motion the [message checks]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L105-L120) expect 60 commands, one per tick, then a zero velocity. Each message must arrive within 3 s of wall time and equal the expected message exactly. With the clock held still, the queue must stay empty for another 0.02 s of wall time. This catches an extra command delivered during that interval.

```python title="test_drive_for_video.py" linenums="105"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:105:120"
```

### The last tick of each stop

The [stop check]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L122-L127) advances by 0.95 s of simulation time in one step. It expects no queued command for 0.02 s of wall time, then advances the remaining 0.05 s. After the first stop the next expected command is the turn.

```python title="test_drive_for_video.py" linenums="122"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:122:127"
```

### The end mark and recorded commands

After the second stop the [exit check]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L129-L141) allows 3 s of wall time for the end mark. It advances the clock through the driver's [extra camera margin]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L180-L186) and allows 5 s of wall time for exit. The driver must return status 0 and the queue must stay empty for the final 0.02 s check.

```python title="test_drive_for_video.py" linenums="129"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:129:141"
```

Two different requested durations could end on the same tick. The [JSON check]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L143-L156) therefore compares the command rate, both motions including their durations and the stop time exactly. The difference between the recorded end and start times must equal 8 s of simulation time to six decimal places.

```python title="test_drive_for_video.py" linenums="143"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:143:156"
```

## Repeated timestamps before odometry arrives

A [watchdog]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L144-L162) monitors clock progress while the driver waits for the controller. After the connection, trace what happens when the test keeps sending the same timestamp and withholds odometry. Messages still arrive, but simulation time stands still.

```mermaid
flowchart TD
    accTitle: Stalled clock during driver startup
    clock["Repeated timestamp"] --> wait["Waiting for odometry"]
    wait --> fail["Driver exits with error"]
    fail --> empty["No drive JSON"]
```

The [stall test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive_for_video.py#L171-L182) repeats the timestamp every 0.02 s of wall time. The [stall limit]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L11-L12) is 30 s. The test allows 5 s either way for connection setup, polling and shutdown. It requires at least 25 s to elapse and polls for up to 35 s. When polling ends, the driver must have exited with a nonzero status and left no output file.

```python title="test_drive_for_video.py" linenums="171"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_drive_for_video.py:171:182"
```
