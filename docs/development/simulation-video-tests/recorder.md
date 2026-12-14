# Recorder Tests for the Clock, Camera and Encoder

A [simulation video](../ci.md#simulation-video) needs a clock that advances, a camera that saves frames and an encoder that selects the right part of the drive. [`test_video_recorder.py`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py) checks how the recorder detects a stalled clock, prepares the camera world, selects frames and checks a video stream. These tests run with the [workspace tests](../ci.md#running-the-checks-locally) without a ROS master or video tools. The [workflow tests](workflow.md#a-real-encode-and-decode) also encode a short clip with real tools.

Follow each diagram from the sample input to the expected result. The [sample drive]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L18-L33) has two marks, one at the start and one at the end. The saved frame count rises from 20 to 260 as 8 s pass in the simulation and 16 s pass on the computer. The expected clip includes 15 extra frames at each end, for 270 frames in total.

```python title="test_video_recorder.py" linenums="18"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:18:33"
```

## When does the clock stall?

The driver uses [`ClockWatch`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L11-L43) to detect a stalled simulation. The [setup for each clock test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L39-L42) supplies just one timestamp, 1 s of simulation time. The tests choose the elapsed time returned by `time.monotonic()` so they can check a 30 s deadline immediately.

```python title="test_video_recorder.py" linenums="39"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:39:42"
```

### A repeated first timestamp

<figure markdown>

```mermaid
graph LR
    A["Same initial time"] --> B["Still waiting"]
```

<figcaption>First timestamp repeated</figcaption>
</figure>

The [startup test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L44-L47) sends the initial timestamp again. Both [`advances()` and `stalled()`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L34-L43) must return false. The clock hasn't advanced yet, so the stall deadline hasn't started.

```python title="test_video_recorder.py" linenums="44"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:44:47"
```

### No messages after progress

<figure markdown>

```mermaid
graph LR
    A["Before deadline"] --> B["No stall yet"]
    E["At deadline"] --> F["Stalled"]
```

<figcaption>Silence after the clock advances</figcaption>
</figure>

When the test clock reads 100 s, the [silence test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L49-L56) advances simulation time to 9 s and verifies that the clock has advanced. With no further messages, [`stalled()`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L39-L43) must return false at 129.9 s and true at 130 s on the test clock.

```python title="test_video_recorder.py" linenums="49"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:49:56"
```

### A repeated last timestamp

<figure markdown>

```mermaid
graph LR
    A["Repeat last time"] --> B["Original deadline"]
```

<figcaption>A repeated timestamp leaves the deadline unchanged</figcaption>
</figure>

The [repeat test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L58-L64) advances simulation time to 9 s and sends 9 s again after 29.9 s of wall time. The clock must report a stall at the original 30 s deadline despite the new message.

```python title="test_video_recorder.py" linenums="58"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:58:64"
```

### A later timestamp

<figure markdown>

```mermaid
graph LR
    A["Later timestamp"] --> B["No stall at old limit"]
```

<figcaption>Progress extends the deadline</figcaption>
</figure>

The [progress test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L66-L72) advances simulation time from 9 s to 9.5 s after 29.9 s of wall time. At the old 30 s deadline [`stalled()`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L39-L43) must return false.

```python title="test_video_recorder.py" linenums="66"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:66:72"
```

## What does the encoder read?

### Commands and frame marks

The driver writes the commands and two marks to a [temporary JSON file]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L83-L103). The encoder reads the simulation time, wall time and saved frame count from each mark.

<figure markdown>

```mermaid
graph LR
    A["Commands and marks"] --> B["Same drive"]
```

<figcaption>Drive data after a JSON round trip</figcaption>
</figure>

The [round trip test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L78-L82) writes the sample drive to a temporary file and reads it back. The entire result must equal the input, including both marks and the padding.

```python title="test_video_recorder.py" linenums="78"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:78:82"
```

### Physics in the camera world

The recorder adds a camera to the [simulation test's world]({{ sim_video_src_url }}/diffbot_gazebo/worlds/diffbot_empty.world). Changing the physics could change the drive.

<figure markdown>

```mermaid
graph LR
    A["Original physics"] --> B["Same XML"]
```

<figcaption>Physics before and after preparation</figcaption>
</figure>

The [physics test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L84-L89) saves the first physics element as bytes, prepares the world with the sample camera and compares that element byte for byte. It doesn't simulate the motion.

```python title="test_video_recorder.py" linenums="84"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:84:89"
```

### The floor grid

The [floor grid]({{ sim_video_src_url }}/diffbot_gazebo/scripts/make_video_world.py#L119-L131) makes movement visible. Giving the lines collision shapes could make them obstacles.

<figure markdown>

```mermaid
graph LR
    A["Grid link"] --> B["Visual lines"]
    E["Same link"] --> F["No collisions"]
```

<figcaption>Visual grid without collisions</figcaption>
</figure>

The [grid test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L91-L98) creates an empty world in memory. After [`prepare_world`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/make_video_world.py#L173-L180) adds the grid and camera, the test inspects the first `<link>` element of the `floor_grid` model. It requires exactly 26 `<visual>` elements and no `<collision>` elements. It doesn't measure line spacing.

```python title="test_video_recorder.py" linenums="91"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:91:98"
```

### Camera settings on disk

<figure markdown>

```mermaid
graph LR
    A["Prepared world"] --> B["Matching camera"]
    E["Scene"] --> F["Shadows off"]
```

<figcaption>Camera settings after writing the world</figcaption>
</figure>

The [settings test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L100-L107) prepares an empty world and writes the result to disk. The encoder's [`read_render_settings`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L99-L106) must return the sample settings exactly, including 960 × 540 pixels, 30 frames/s and disabled shadows.

```python title="test_video_recorder.py" linenums="100"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:100:107"
```

### A path containing a shell separator

<figure markdown>

```mermaid
graph LR
    A["Shell separator"] --> B["Reject path"]
```

<figcaption>Rejected frame path</figcaption>
</figure>

The [path test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L109-L111) supplies a folder name containing a semicolon. [`check_frames_path`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/make_video_world.py#L158-L162) must raise `SystemExit`. The test doesn't start a shell.

```python title="test_video_recorder.py" linenums="109"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:109:111"
```

## Which frames belong in the clip?

The [clip selection]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L166-L180) adds 0.5 s at each end of the sample drive. At 30 frames/s that means 15 frames on each side. The last saved file could still be incomplete when Gazebo stops.

### Both ends fit

<figure markdown>

```mermaid
graph LR
    A["Drive and pads"] --> B["Keep in clip"]
    E["Last file"] --> F["Leave out"]
```

<figcaption>Padded clip with a spare frame</figcaption>
</figure>

The [complete clip test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L117-L118) passes a saved frame count of 276 to [`select_clip`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L166-L180). The expected result is `Clip(first=5, length=270)`. With numbering from zero, indices 5 through 274 are included and index 275 is spare.

```python title="test_video_recorder.py" linenums="117"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:117:118"
```

### No spare frame

<figure markdown>

```mermaid
graph LR
    A["Last file needed"] --> B["Reject clip"]
```

<figcaption>Missing spare frame</figcaption>
</figure>

The [trailing edge test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L120-L122) lowers the count to 275 without changing the marks. The clip would need the last file, which could still be incomplete. The test requires `ValueError` containing “more than 275”.

```python title="test_video_recorder.py" linenums="120"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:120:122"
```

### Too few frames before the drive

<figure markdown>

```mermaid
graph LR
    A["Short lead"] --> B["Reject clip"]
```

<figcaption>Insufficient leading frames</figcaption>
</figure>

The [leading edge test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L124-L127) sets the start count to 14 while the padding needs 15 frames. It expects `ValueError` containing “too early”.

```python title="test_video_recorder.py" linenums="124"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:124:127"
```

### A gap in the sequence

<figure markdown>

```mermaid
graph LR
    A["Missing index"] --> B["Reject sequence"]
```

<figcaption>Gap in one camera sequence</figcaption>
</figure>

The [gap test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L129-L134) creates empty JPEG files with indices 0 and 2. [`find_frames`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L116-L149) must raise `ValueError` containing “missing” for the missing index 1. Only the names matter.

```python title="test_video_recorder.py" linenums="129"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:129:134"
```

### Two cameras in a continuous sequence

<figure markdown>

```mermaid
graph LR
    A["Two prefixes"] --> B["Reject sequence"]
```

<figcaption>Mixed camera names</figcaption>
</figure>

The [camera name test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L136-L141) creates `left-0000.jpg` and `right-0001.jpg`. The numbers are consecutive but the prefixes differ. The expected `ValueError` must mention “one camera”.

```python title="test_video_recorder.py" linenums="136"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:136:141"
```

### The capture rate boundary

To calculate the [capture rate]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L152-L163), the encoder divides the number of frames saved during the drive by the elapsed simulation time. At 30 frames/s over 8 s, the expected count is 240. A [3 % tolerance]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L42-L45) allows a difference of 7.2 frames.

<figure markdown>

```mermaid
graph LR
    A["Inside tolerance"] --> B["Accept rate"]
    E["Outside tolerance"] --> F["Lockstep error"]
```

<figcaption>Capture rate tolerance</figcaption>
</figure>

The [rate test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L143-L156) first requires exactly 30 frames/s for the sample. It changes only the end count. Seven extra or missing frames must pass. Eight extra or missing frames must raise `ValueError` mentioning “lockstep”.

```python title="test_video_recorder.py" linenums="143"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:143:156"
```

## Which streams pass?

The [stream checks](../ci.md#video-length-and-checks) compare the encoded video with the selected clip. The first two tests supply the video properties that [`ffprobe`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L201-L208) would report. The third simulates a failure while decoding.

### A duration within one frame

<figure markdown>

```mermaid
graph LR
    A["Exact duration"] --> B["Accept"]
    E["One frame either way"] --> F["Accept"]
```

<figcaption>Accepted playback durations</figcaption>
</figure>

The [duration test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L168-L174) uses the matching sample stream. At 30 frames/s it checks 9 s and 9 s plus or minus 1/30 s. All three calls must succeed.

```python title="test_video_recorder.py" linenums="168"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:168:174"
```

### One wrong property at a time

<figure markdown>

```mermaid
graph LR
    A["Changed field"] --> B["Error identifies problem"]
```

<figcaption>One incorrect stream field</figcaption>
</figure>

The [mismatch test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L176-L189) changes one field per case. It tries a different codec, two extra pixels in either dimension, the wrong pixel format, 30000/1001 frames/s, one frame too few or two frames of excess duration. One case supplies `NaN` (not a number) as the duration. Each case must raise `ValueError` with a message that identifies the problem. Both a width error and a height error must mention `size`.

```python title="test_video_recorder.py" linenums="176"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:176:189"
```

### A decode failure after a successful probe

The test writes the bytes `original` to the destination. The [stand-in encoder]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L159-L162) writes `partial` to a temporary file.

```python title="test_video_recorder.py" linenums="159"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:159:162"
```

<figure markdown>

```mermaid
graph LR
    A["Original bytes"] --> B["Preserved"]
    E["Partial output"] --> F["Removed"]
```

<figcaption>Decode failure protects the destination</figcaption>
</figure>

The [decode failure test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L191-L203) makes the probe report a valid stream and makes decoding fail. It expects [`encode_and_check`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L395-L405) to raise `CalledProcessError`. The folder must contain only the original file with its bytes unchanged.

```python title="test_video_recorder.py" linenums="191"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:191:203"
```
