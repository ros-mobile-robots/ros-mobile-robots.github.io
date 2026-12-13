# Recorder Tests for the Clock, Camera and Encoder

A [simulation video](../ci.md#simulation-video) needs a clock that advances, a camera that saves frames and an encoder that selects the right part of the drive. [`test_video_recorder.py`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py) checks those decisions with sample times, files and stream data. These tests run with the [workspace tests](../ci.md#running-the-checks-locally) without a ROS master or video tools. The [workflow tests](workflow.md#a-real-encode-and-decode) also encode a short clip with real tools.

Follow each diagram from the sample input to the expected result. The [shared test data]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L18-L33) describe a drive that starts after 20 frames and ends after 260. The marks are 8 s of simulation time apart and 16 s of wall time apart. The sample video has 270 frames, including padding. These are test values.

```python title="test_video_recorder.py" linenums="18"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:18:33"
```

## When does the clock stall?

The driver uses [`ClockWatch`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L11-L43) to detect a stalled simulation. The [setup for each clock test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L39-L42) supplies just one timestamp, 1 s of simulation time. The deadline tests replace the computer's monotonic clock with a controllable wall clock so they don't have to wait 30 s.

```python title="test_video_recorder.py" linenums="39"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:39:42"
```

### A repeated first timestamp

```mermaid
flowchart LR
    accTitle: First timestamp repeated
    A["Same initial time"] --> B["Still waiting"]
```

The [startup test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L44-L47) sends the initial timestamp again. Both [`advances()` and `stalled()`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L34-L43) must return false. The clock hasn't advanced yet, so the stall deadline hasn't started.

```python title="test_video_recorder.py" linenums="44"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:44:47"
```

### No messages after progress

```mermaid
flowchart LR
    accTitle: Silence after the clock advances
    A["Before deadline"] --> B["No stall yet"]
    E["At deadline"] --> F["Stalled"]
```

The [silence test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L49-L56) advances simulation time to 9 s at wall time 100 s and verifies that the clock has advanced. With no more messages, the clock must report no stall 29.9 s later and a stall at exactly 30 s.

```python title="test_video_recorder.py" linenums="49"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:49:56"
```

### A repeated last timestamp

```mermaid
flowchart LR
    accTitle: A repeated timestamp leaves the deadline unchanged
    A["Repeat last time"] --> B["Original deadline"]
```

The [repeat test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L58-L64) advances simulation time to 9 s and sends 9 s again after 29.9 s of wall time. The clock must report a stall at the original 30 s deadline despite the new message.

```python title="test_video_recorder.py" linenums="58"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:58:64"
```

### A later timestamp

```mermaid
flowchart LR
    accTitle: Progress extends the deadline
    A["Later timestamp"] --> B["No stall at old limit"]
```

The [progress test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L66-L72) advances simulation time from 9 s to 9.5 s after 29.9 s of wall time. At the old 30 s deadline [`stalled()`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L39-L43) must return false.

```python title="test_video_recorder.py" linenums="66"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:66:72"
```

## What does the encoder read?

### Commands and frame marks

The driver passes commands and two frame marks to the encoder through a [temporary JSON file]({{ sim_video_src_url }}/diffbot_gazebo/scripts/video_drive.py#L83-L103). Each mark includes both times and the number of frames saved.

```mermaid
flowchart LR
    accTitle: Drive data after a JSON round trip
    A["Commands and marks"] --> B["Same drive"]
```

The [round trip test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L78-L82) writes the sample drive to a temporary file and reads it back. The entire result must equal the input, including both marks and the padding.

```python title="test_video_recorder.py" linenums="78"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:78:82"
```

### Physics in the camera world

The recorder adds a camera to the [simulation test's world]({{ sim_video_src_url }}/diffbot_gazebo/worlds/diffbot_empty.world). Changing the physics could change the drive.

```mermaid
flowchart LR
    accTitle: Physics before and after preparation
    A["Original physics"] --> B["Same XML"]
```

The [physics test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L84-L89) saves the first physics element as bytes, prepares the world with the sample camera and compares that element byte for byte. It doesn't simulate the motion.

```python title="test_video_recorder.py" linenums="84"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:84:89"
```

### The floor grid

The [grid]({{ sim_video_src_url }}/diffbot_gazebo/scripts/make_video_world.py#L119-L131) gives the viewer a reference for motion. A collision shape could also affect the robot.

```mermaid
flowchart LR
    accTitle: Visual grid without collisions
    A["Grid link"] --> B["Visual lines"]
    E["Same link"] --> F["No collisions"]
```

The [grid test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L91-L98) prepares an empty world and looks at the first link of `floor_grid`. It requires exactly 26 visual elements and no collision elements. It doesn't measure line spacing.

```python title="test_video_recorder.py" linenums="91"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:91:98"
```

### Camera settings on disk

```mermaid
flowchart LR
    accTitle: Camera settings after writing the world
    A["Prepared world"] --> B["Matching camera"]
    E["Scene"] --> F["Shadows off"]
```

The [settings test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L100-L107) prepares an empty world and writes the result to disk. The encoder's [`read_render_settings`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L99-L106) must return the sample settings exactly, including 960 × 540 pixels, 30 frames/s and disabled shadows.

```python title="test_video_recorder.py" linenums="100"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:100:107"
```

### A path containing a shell separator

```mermaid
flowchart LR
    accTitle: Rejected frame path
    A["Shell separator"] --> B["Reject path"]
```

The [path test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L109-L111) supplies a folder name containing a semicolon. [`check_frames_path`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/make_video_world.py#L158-L162) must raise `SystemExit`. The test doesn't start a shell.

```python title="test_video_recorder.py" linenums="109"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:109:111"
```

## Which frames belong in the clip?

The [clip selection]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L166-L180) adds 0.5 s at each end of the sample drive. At 30 frames/s that means 15 frames on each side. The last saved file could still be incomplete when Gazebo stops.

### Both ends fit

```mermaid
flowchart LR
    accTitle: Padded clip with a spare frame
    A["Drive and pads"] --> B["Keep in clip"]
    E["Last file"] --> F["Leave out"]
```

The [complete clip test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L117-L118) supplies 276 saved frames. With 20 frames before the start mark and 260 by the end mark, the result must equal `Clip(first=5, length=270)`. Those are file indices 5 through 274. File index 275 stays out.

```python title="test_video_recorder.py" linenums="117"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:117:118"
```

### No spare frame

```mermaid
flowchart LR
    accTitle: Missing spare frame
    A["Last file needed"] --> B["Reject clip"]
```

The [trailing edge test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L120-L122) keeps the marks and removes one saved frame. With 275 files, selection would include the last file. The test requires `ValueError` containing “more than 275”.

```python title="test_video_recorder.py" linenums="120"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:120:122"
```

### Too few frames before the drive

```mermaid
flowchart LR
    accTitle: Insufficient leading frames
    A["Short lead"] --> B["Reject clip"]
```

The [leading edge test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L124-L127) sets the start count to 14 while the padding needs 15 frames. It expects `ValueError` containing “too early”.

```python title="test_video_recorder.py" linenums="124"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:124:127"
```

### A gap in the sequence

```mermaid
flowchart LR
    accTitle: Gap in one camera sequence
    A["Missing index"] --> B["Reject sequence"]
```

The [gap test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L129-L134) creates empty JPEG files with indices 0 and 2. [`find_frames`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L116-L149) must raise `ValueError` containing “missing” for the missing index 1. Only the names matter.

```python title="test_video_recorder.py" linenums="129"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:129:134"
```

### Two cameras in a continuous sequence

```mermaid
flowchart LR
    accTitle: Mixed camera names
    A["Two prefixes"] --> B["Reject sequence"]
```

The [camera name test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L136-L141) creates `left-0000.jpg` and `right-0001.jpg`. The numbers are consecutive but the prefixes differ. The expected `ValueError` must mention “one camera”.

```python title="test_video_recorder.py" linenums="136"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:136:141"
```

### The capture rate boundary

The [capture rate]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L152-L163) divides the change in frame count by elapsed simulation time. The allowed difference is [3 %]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L42-L45) of the target rate. For 240 frames in 8 s, that amounts to 7.2 frames.

```mermaid
flowchart LR
    accTitle: Capture rate tolerance
    A["Inside tolerance"] --> B["Accept rate"]
    E["Outside tolerance"] --> F["Lockstep error"]
```

The [rate test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L143-L156) first requires exactly 30 frames/s for the sample. It changes only the end count. Seven extra or missing frames must pass. Eight extra or missing frames must raise `ValueError` mentioning “lockstep”.

```python title="test_video_recorder.py" linenums="143"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:143:156"
```

## Which streams pass?

The [stream checks](../ci.md#video-length-and-checks) compare the encoded video with the selected clip. The first two tests supply a sample report in place of a probe. The third simulates a failure while decoding.

### A duration within one frame

```mermaid
flowchart LR
    accTitle: Accepted playback durations
    A["Exact duration"] --> B["Accept"]
    E["One frame either way"] --> F["Accept"]
```

The [duration test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L168-L174) uses the matching sample stream. At 30 frames/s it checks 9 s and 9 s plus or minus 1/30 s. All three calls must succeed.

```python title="test_video_recorder.py" linenums="168"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:168:174"
```

### One wrong property at a time

```mermaid
flowchart LR
    accTitle: One incorrect stream field
    A["Changed field"] --> B["Error names field"]
```

The [mismatch test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L176-L189) changes one field per case. It tries a different codec, two extra pixels in either dimension, the wrong pixel format, 30000/1001 frames/s, one frame too few, two frames of excess duration or an undefined duration. Each case must raise `ValueError` with the corresponding problem in the message.

```python title="test_video_recorder.py" linenums="176"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:176:189"
```

### A decode failure after a successful probe

The [stand-in encoder]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L159-L162) writes a partial file while the destination already contains an original video.

```python title="test_video_recorder.py" linenums="159"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:159:162"
```

```mermaid
flowchart LR
    accTitle: Decode failure protects the destination
    A["Original video"] --> B["Preserved"]
    E["Partial output"] --> F["Removed"]
```

The [decode failure test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_video_recorder.py#L191-L203) supplies a matching probe and makes the full decode raise `CalledProcessError`. [`encode_and_check`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L395-L405) must propagate that error, leave the original bytes intact and leave no other entry in the folder.

```python title="test_video_recorder.py" linenums="191"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_video_recorder.py:191:203"
```
