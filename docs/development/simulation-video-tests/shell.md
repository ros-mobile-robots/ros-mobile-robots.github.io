# Recorder Tests for Output and Shutdown

The [simulation video recorder](../ci.md#simulation-video) starts a simulation and writes several files. If two recordings use the same folder, one could damage the other's files. If a node survives shutdown, the next drive could fail to start. [`test_record_drive_video.sh`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh) checks both risks on Linux without ROS or Gazebo.

Run the [shell tests on your PC](../ci.md#running-the-checks-locally) as the [Dev container job]({{ sim_video_src_url }}/.github/workflows/devcontainer.yml#L19-L21) does on its runner. In each diagram, trace the condition the test creates to the result it checks.

## A sample recording

The [test setup]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L8-L24) creates a temporary folder and loads the functions of [`record_drive_video.sh`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh). A stand-in for `rospack` points to the real wheel notice in the checkout. The tests allow 10 s of wall time for startup and use a short 1 s limit for the stages they deliberately delay.

```bash title="test_record_drive_video.sh" linenums="8"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:8:24"
```

[`record_sample` and `assert_refusal`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L26-L48) run the recorder in a separate shell so each attempt has its own lock and cleanup. The sample uses plain text in place of video and metadata. A refusal must both fail and print the expected reason.

??? example "Sample files and refusal checks"
    ```bash title="test_record_drive_video.sh" linenums="26"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:26:48"
    ```

## Which folders can the recorder use?

### A folder without read permission

The test puts an existing MP4 and JSON file in a folder and removes read permission. A user who can still read the folder, such as root, should get a different error.

```mermaid
flowchart LR
    accTitle: Refusal with existing files
    A["Cannot read"] --> B["Cannot open"]
    E["Can still read"] --> F["Folder occupied"]
```

The [permission test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L50-L65) checks the reason in each case, restores access and reads back both original values.

```bash title="test_record_drive_video.sh" linenums="50"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:50:65"
```

### A failed directory listing

An empty listing is useful only if the listing command succeeded.

```mermaid
flowchart LR
    accTitle: Failed listing
    A["Listing fails"] --> B["Refuse folder"]
```

The [listing test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L67-L72) puts a stand-in for `ls` first on the search path. It exits with status 1. The recorder must fail with `cannot list`.

```bash title="test_record_drive_video.sh" linenums="67"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:67:72"
```

### A hidden file

A folder with only a hidden entry can look empty in a normal listing.

```mermaid
flowchart LR
    accTitle: Hidden file protection
    A["Hidden file"] --> B["File stays"]
    E["Occupied folder"] --> F["No new log"]
```

The [hidden file test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L74-L80) creates `.hidden`, expects an “isn't empty” refusal and checks that the original text remains and no recording log appears.

```bash title="test_record_drive_video.sh" linenums="74"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:74:80"
```

### Two recorders in the same folder

The first recorder takes the [directory lock]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L122-L133) before it creates even a log file. The second recorder tries to claim the still empty folder.

```mermaid
flowchart LR
    accTitle: Two attempts at one destination
    A["First holds lock"] --> B["Publishes video"]
    E["Second tries"] --> F["Lock refused"]
```

The [lock test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L82-L91) expects `cannot lock` from the second attempt. It then lets the first publish and checks for its exact video text, `winner`.

```bash title="test_record_drive_video.sh" linenums="82"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:82:91"
```

## Which files survive publication?

The recorder [creates hard links]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L142-L159) to its staged files. Each link gives the same file a second name in the output folder. After a failure, cleanup can tell whether a name still refers to the recorder's file.

### A complete sample

The video and JSON file belong with the [original wheel credit]({{ sim_video_src_url }}/diffbot_description/meshes/components/wheel.LICENSE.md).

```mermaid
flowchart LR
    accTitle: Files from a successful sample
    A["Sample files"] --> B["Both values match"]
    E["Wheel notice"] --> F["Exact copy"]
```

The [publication test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L93-L99) runs the sample in a new folder, compares the credit byte for byte and checks the contents of both sample files.

```bash title="test_record_drive_video.sh" linenums="93"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:93:99"
```

### An occupied video name

The test reserves the folder, then puts a file containing `sentinel` at the final MP4 path. Publication reaches the MP4 only after linking the notice and JSON file.

```mermaid
flowchart LR
    accTitle: Cleanup after a name collision
    A["Existing MP4"] --> B["Keep with log"]
    E["New links"] --> F["Remove both"]
```

The [collision test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L101-L118) requires a failed exit, the original MP4 text and a nonempty log. Both earlier links must be gone.

??? example "Publication and rollback after a collision"
    ```bash title="test_record_drive_video.sh" linenums="101"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:101:118"
    ```

### An interruption after replacement

The test publishes a sample, replaces the JSON file with a different file and sends the recorder a termination signal.

```mermaid
flowchart LR
    accTitle: Cleanup after replacing the JSON file
    A["Replaced JSON"] --> B["Keep JSON"]
    E["MP4 and credit"] --> F["Remove links"]
```

The [interruption test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L120-L136) checks exit status 143 and the exact replacement text. The recorder must remove its own MP4 and credit.

??? example "Replacement and termination"
    ```bash title="test_record_drive_video.sh" linenums="120"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:120:136"
    ```

## Which processes stop?

The real [supervisor]({{ sim_video_src_url }}/diffbot_gazebo/scripts/supervise_simulation.py#L24-L86) tracks descendants even when they start a new session. The [stand-in launcher]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L138-L153) starts a sleeping child in a new session outside the ROS working directory. Its response to an interrupt depends on the test.

```bash title="test_record_drive_video.sh" linenums="138"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:138:153"
```

The [shared shutdown check]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L155-L195) starts an unrelated sleeper inside the ROS directory and waits for the child's process ID. After shutdown the child must be gone and the unrelated sleeper must still exist. The test stops that sleeper itself. The final checks depend on how the launcher exited.

??? example "Waiting for the child and checking both processes"
    ```bash title="test_record_drive_video.sh" linenums="155"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:155:195"
    ```

### Normal shutdown

```mermaid
flowchart LR
    accTitle: Normal launcher shutdown
    A["Interrupt"] --> B["Launcher confirms"]
    E["Child session"] --> F["Child gone"]
```

The [graceful case]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L197-L199) asks the supervisor to stop the launcher. In addition to the process checks, the helper requires status 0 and the marker file that the launcher writes on receiving `SIGINT`.

```bash title="test_record_drive_video.sh" linenums="197"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:197:199"
```

### Early exit

```mermaid
flowchart LR
    accTitle: Early launcher exit
    A["Launcher exits"] --> B["Status preserved"]
    E["Orphaned child"] --> F["Child gone"]
```

In the [early exit case]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L201-L203) the launcher exits with status 7 after starting the child. The helper waits up to 10 s for the supervisor to detect that exit, checks both processes and requires the same status 7.

```bash title="test_record_drive_video.sh" linenums="201"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:201:203"
```

### An ignored interrupt

```mermaid
flowchart LR
    accTitle: Shutdown after an ignored interrupt
    A["Interrupt ignored"] --> B["Warning logged"]
    E["Child session"] --> F["Child gone"]
```

The [stubborn launcher case]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L205-L207) ignores `SIGINT`. After the 1 s limit, the helper requires the text `roslaunch did not stop` in the simulation log as well as the two process checks. It doesn't assert a launcher exit code in this case.

```bash title="test_record_drive_video.sh" linenums="205"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:205:207"
```

## What happens at a time limit?

The [timeout helper]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L209-L226) substitutes a Python program that sleeps for 60 s. It calls a real [recorder function]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L322-L350) with a 1 s wall time limit. The recorder must fail and log the program name with status 124 from `timeout`. Neither an MP4 nor a JSON file may remain. The test checks the result without timing the exit.

??? example "The sleeping program and the failure checks"
    ```bash title="test_record_drive_video.sh" linenums="209"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:209:226"
    ```

### Driving takes too long

```mermaid
flowchart LR
    accTitle: Driver timeout
    A["Sleeping driver"] --> B["Log failure"]
    E["Output folder"] --> F["No recording"]
```

The [driver test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L228-L230) asks the helper to run [`run_driver`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L322-L332) with the sleeping stand-in. The log must name `drive_for_video.py`.

```bash title="test_record_drive_video.sh" linenums="228"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:228:230"
```

### Encoding takes too long

```mermaid
flowchart LR
    accTitle: Encoder timeout
    A["Sleeping encoder"] --> B["Log failure"]
    E["Output folder"] --> F["No recording"]
```

The [encoder test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L232-L234) uses [`run_encoder`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L334-L350) with a stand-in for `encode_drive_video.py`. The same checks must hold with the encoder's name in the log.

```bash title="test_record_drive_video.sh" linenums="232"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:232:234"
```
