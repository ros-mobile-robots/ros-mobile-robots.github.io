# Video Launch File Tests

The [simulation video recorder](../ci.md#simulation-video) needs a world with a camera. The [simulation test](../simulation-test.md#2-the-launch-file) uses an empty world. A change to one launch file could also change which robot appears, where the robot starts or how the controllers run.

[`test_video_launch.py`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_launch.py) compares those settings for both DiffBot and Remo as part of the [workspace tests](../ci.md#running-the-checks-locally). It reads configurations without starting Gazebo. The [recorder itself]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L37-L40) selects DiffBot only. In each diagram, follow the two inputs to the value the test compares.

## Loading the configurations

The [simulation test's launch file]({{ sim_video_src_url }}/diffbot_gazebo/test/sim_drive.launch#L15-L25) includes a file for the robot and a file for the controllers. The video tests load these two files separately. The [shared loader]({{ sim_video_src_url }}/diffbot_gazebo/test/test_ekf_switch.py#L63-L74) reads each configuration with ROS and returns the nodes and parameters by name.

```python title="test_ekf_switch.py" linenums="63"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_ekf_switch.py:63:74"
```

For each robot, [`load_video`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_launch.py#L15-L21) loads [`sim_video.launch`]({{ sim_video_src_url }}/diffbot_gazebo/launch/sim_video.launch) with the camera world name, a dedicated Gazebo port and the lockstep argument. These are configuration inputs. The tests don't check rendered images or physics.

```python title="test_video_launch.py" linenums="15"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_launch.py:15:21"
```

## The robot description

The URDF describes the links and joints of the robot. The [video launch file]({{ sim_video_src_url }}/diffbot_gazebo/launch/sim_video.launch#L23-L29) and [`diffbot_view.launch`]({{ sim_video_src_url }}/diffbot_gazebo/launch/diffbot_view.launch#L34-L35) both set a parameter with that description.

```mermaid
flowchart LR
    accTitle: Robot descriptions for the same robot
    video["Video URDF"] --> match["Same text"]
    view["View URDF"] --> match
```

The [description test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_launch.py#L27-L32) loads the view with its window disabled and the video configuration for the same robot. It requires the complete values of `/diffbot/robot_description` to match exactly.

```python title="test_video_launch.py" linenums="27"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_launch.py:27:32"
```

## The starting pose

The spawner is the node that places the robot in Gazebo. Its arguments select the URDF, the model name in Gazebo and the starting position. Compare the [video spawner]({{ sim_video_src_url }}/diffbot_gazebo/launch/sim_video.launch#L30-L31) with the [view spawner]({{ sim_video_src_url }}/diffbot_gazebo/launch/diffbot_view.launch#L41-L43).

```mermaid
flowchart LR
    accTitle: Spawner arguments for the same robot
    video["Video arguments"] --> match["Same words in order"]
    view["View arguments"] --> match
```

For each robot, the [spawner test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_launch.py#L34-L39) splits both argument strings into words with `shlex.split`. The lists must match exactly, so spacing between words can differ. This checks the requested pose, without measuring a pose in Gazebo.

```python title="test_video_launch.py" linenums="34"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_launch.py:34:39"
```

## The controller parameters

The [video launch file]({{ sim_video_src_url }}/diffbot_gazebo/launch/sim_video.launch#L33-L36) includes [`diffbot_control.launch`]({{ sim_video_src_url }}/diffbot_control/launch/diffbot_control.launch) with the steering window disabled.

```mermaid
flowchart LR
    accTitle: Controller settings by parameter name
    control["Control value"] --> match["Same value"]
    video["Video value"] --> match
```

The [controller test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_launch.py#L41-L47) loads the controller file directly with the same robot and steering setting. It looks up each controller parameter by name in the video configuration and requires an equal value. Extra parameters in the video configuration are allowed.

```python title="test_video_launch.py" linenums="41"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_launch.py:41:47"
```
