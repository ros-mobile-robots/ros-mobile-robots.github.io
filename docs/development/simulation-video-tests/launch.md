# Video Launch File Tests

The [simulation test](../simulation-test.md#2-the-launch-file) uses [`diffbot_empty.world`]({{ sim_video_src_url }}/diffbot_gazebo/worlds/diffbot_empty.world). The [simulation video recorder](../ci.md#simulation-video) adds a camera to a [copy of that world]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L315-L320).

[`test_video_launch.py`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_launch.py) checks whether the video launch file preserves the robot description, starting position and controller settings for both DiffBot and Remo. Run these tests with the [workspace tests](../ci.md#running-the-checks-locally). The [recorder itself]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L37-L40) selects DiffBot only. In each diagram, follow the two inputs to the value the test compares.

## Loading the configurations

The [simulation test's launch file]({{ sim_video_src_url }}/diffbot_gazebo/test/sim_drive.launch#L15-L25) includes a file for the robot and a file for the controllers. The tests load [`diffbot_view.launch` and `diffbot_control.launch`](../simulation-test.md#2-the-launch-file) separately as the references for those comparisons. The [shared loader]({{ sim_video_src_url }}/diffbot_gazebo/test/test_ekf_switch.py#L63-L74) reads each configuration with ROS and returns the nodes and parameters by name.

```python title="test_ekf_switch.py" linenums="63"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_ekf_switch.py:63:74"
```

For each robot, [`load_video`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_launch.py#L15-L21) reads [`sim_video.launch`]({{ sim_video_src_url }}/diffbot_gazebo/launch/sim_video.launch) with `video.world`, port `11362` and [`--lockstep`](../ci.md#how-the-recording-works), the option that makes physics wait for the camera. The tests read the configuration without running Gazebo.

```python title="test_video_launch.py" linenums="15"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_launch.py:15:21"
```

## The robot description

The robot description uses the [Unified Robot Description Format (URDF)](../simulation-test.md#what-runs-in-the-simulation) to describe parts (links) and their joints. [`sim_video.launch`]({{ sim_video_src_url }}/diffbot_gazebo/launch/sim_video.launch#L23-L29) and [`diffbot_view.launch`]({{ sim_video_src_url }}/diffbot_gazebo/launch/diffbot_view.launch#L34-L35) both set a parameter with that description.

<figure markdown>

```mermaid
graph LR
    video["Video URDF"] --> match["Same text"]
    view["View URDF"] --> match
```

<figcaption>Robot descriptions for the same robot</figcaption>
</figure>

For the same robot, the [description test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_launch.py#L27-L32) loads `diffbot_view.launch` with `gui=false` and loads `sim_video.launch`. The two values of `/diffbot/robot_description` must match character for character.

```python title="test_video_launch.py" linenums="27"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_launch.py:27:32"
```

## The starting pose

The spawner is the node that places the robot in Gazebo. Its arguments select the URDF, the model name in Gazebo and the starting position. Compare the [video spawner]({{ sim_video_src_url }}/diffbot_gazebo/launch/sim_video.launch#L30-L31) with the [view spawner]({{ sim_video_src_url }}/diffbot_gazebo/launch/diffbot_view.launch#L41-L43).

<figure markdown>

```mermaid
graph LR
    video["Video arguments"] --> match["Same argument list"]
    view["View arguments"] --> match
```

<figcaption>Spawner arguments for the same robot</figcaption>
</figure>

For each robot, the [spawner test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_launch.py#L34-L39) uses `shlex.split` to read each spawner command's arguments, keeping quoted text together. The arguments must match in order, even if the spacing between them differs. The test checks the requested starting position without measuring the robot in Gazebo.

```python title="test_video_launch.py" linenums="34"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_launch.py:34:39"
```

## The controller parameters

The [video launch file]({{ sim_video_src_url }}/diffbot_gazebo/launch/sim_video.launch#L33-L36) includes [`diffbot_control.launch`]({{ sim_video_src_url }}/diffbot_control/launch/diffbot_control.launch) with the steering window disabled.

<figure markdown>

```mermaid
graph LR
    control["Control value"] --> match["Same value"]
    video["Video value"] --> match
```

<figcaption>Controller settings by parameter name</figcaption>
</figure>

The [controller test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_launch.py#L41-L47) loads the controller file directly with the same robot and steering setting. It looks up each controller parameter by name in the video configuration and requires an equal value. Extra parameters in the video configuration are allowed.

```python title="test_video_launch.py" linenums="41"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_launch.py:41:47"
```
