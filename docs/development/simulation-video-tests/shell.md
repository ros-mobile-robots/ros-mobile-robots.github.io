# Recorder Tests for Output and Shutdown

The [simulation video recorder](../ci.md#simulation-video) starts a simulation and writes several files. If two recordings use the same folder, one could damage the other's files. If a node survives shutdown, the next drive could fail to start. [`test_record_drive_video.sh`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh) checks both risks on Linux without ROS or Gazebo.

Run the [shell tests on your PC](../ci.md#running-the-checks-locally) as the [Dev container job]({{ sim_video_src_url }}/.github/workflows/devcontainer.yml#L19-L21) does on its runner. In each diagram, trace the condition the test creates to the result it checks.

## A sample recording

The [test setup]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L8-L24) creates a temporary folder and loads the functions of [`record_drive_video.sh`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh). A stand-in for `rospack` points to the real wheel notice in the checkout. The tests allow 10 s for the launcher's child process to report its process ID. They set a 1 s limit for the delayed stages.

```bash title="test_record_drive_video.sh" linenums="8"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:8:24"
```

[`record_sample`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L26-L48) runs the recorder's folder and publication functions in a separate shell. It writes plain text in place of video and metadata. `assert_refusal` runs that sample and checks for a nonzero exit and the expected message.

??? example "Sample files and refusal checks"
    ```bash title="test_record_drive_video.sh" linenums="26"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:26:48"
    ```

## Which folders can the recorder use?

### A folder without read permission

The test writes `original` to two files named like the MP4 and JSON, then removes read permission from the folder.

<figure markdown>

```mermaid
graph LR
    A["Cannot read"] --> B["Cannot open"]
    E["Can still read"] --> F["Folder occupied"]
```

<figcaption>Refusal with existing files</figcaption>
</figure>

If the [permission test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L50-L65) can still read the folder, it expects `isn't empty`. Otherwise it expects `cannot open`. It restores access and checks that both files still contain `original`.

```bash title="test_record_drive_video.sh" linenums="50"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:50:65"
```

### A failed directory listing

An empty listing is useful only if the listing command succeeded.

<figure markdown>

```mermaid
graph LR
    A["Listing fails"] --> B["Refuse folder"]
```

<figcaption>Failed listing</figcaption>
</figure>

The [listing test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L67-L72) puts a stand-in for `ls` first on the search path. The substitute `ls` exits with status 1. The recorder must refuse the folder and report `cannot list`.

```bash title="test_record_drive_video.sh" linenums="67"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:67:72"
```

### A hidden file

A folder with only a hidden entry can look empty in a normal listing.

<figure markdown>

```mermaid
graph LR
    A["Hidden file"] --> B["File stays"]
    E["Occupied folder"] --> F["No new log"]
```

<figcaption>Hidden file protection</figcaption>
</figure>

The [hidden file test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L74-L80) creates `.hidden`, expects an “isn't empty” refusal and checks that the original text remains and no recording log appears.

```bash title="test_record_drive_video.sh" linenums="74"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:74:80"
```

### Two recorders in the same folder

The first recorder takes the [directory lock]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L122-L133) before it creates even a log file. The second recorder tries to claim the still empty folder.

<figure markdown>

```mermaid
graph LR
    A["First holds lock"] --> B["Publishes video"]
    E["Second tries"] --> F["Lock refused"]
```

<figcaption>Two attempts at one destination</figcaption>
</figure>

The [lock test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L82-L91) expects `cannot lock` from the second attempt. It then lets the first publish and checks for its exact video text, `winner`.

```bash title="test_record_drive_video.sh" linenums="82"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:82:91"
```

## Which files survive publication?

The recorder first writes files in a temporary folder. A [hard link]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L142-L159) gives each file another name in the output folder. After a failure, cleanup can tell whether a name still refers to the recorder's file.

### A complete sample

The video and JSON file belong with the [original wheel credit]({{ sim_video_src_url }}/diffbot_description/meshes/components/wheel.LICENSE.md).

<figure markdown>

```mermaid
graph LR
    A["Sample files"] --> B["Both values match"]
    E["Wheel notice"] --> F["Exact copy"]
```

<figcaption>Files from a successful sample</figcaption>
</figure>

The [publication test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L93-L99) runs the sample in a new folder, compares the credit byte for byte and checks the contents of both sample files.

```bash title="test_record_drive_video.sh" linenums="93"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:93:99"
```

### An occupied video name

The test reserves the folder, then puts a file containing `sentinel` at the final MP4 path. Publication reaches the MP4 only after linking the notice and JSON file.

<figure markdown>

```mermaid
graph LR
    A["Existing MP4"] --> B["Keep with log"]
    E["New links"] --> F["Remove both"]
```

<figcaption>Cleanup after a name collision</figcaption>
</figure>

In the [collision test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L101-L118), the recording attempt must exit with a nonzero status. The MP4 must still contain `sentinel`, the log must contain data, and the JSON and credit links must be gone.

??? example "Publication and rollback after a collision"
    ```bash title="test_record_drive_video.sh" linenums="101"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:101:118"
    ```

### An interruption after replacement

After replacing the published JSON file, the test sends `SIGTERM` to the recording shell.

<figure markdown>

```mermaid
graph LR
    A["Replaced JSON"] --> B["Keep JSON"]
    E["MP4 and credit"] --> F["Remove links"]
```

<figcaption>Cleanup after replacing the JSON file</figcaption>
</figure>

In the [interruption test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L120-L136), the shell must exit with status 143. The JSON file must still contain `replacement`. The recorder must remove its own MP4 and credit.

??? example "Replacement and termination"
    ```bash title="test_record_drive_video.sh" linenums="120"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:120:136"
    ```

## Which processes stop?

The real [supervisor]({{ sim_video_src_url }}/diffbot_gazebo/scripts/supervise_simulation.py#L24-L86) tracks descendants even when they start a new session. The [stand-in launcher]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L138-L153) starts a child process that runs `sleep` in a separate session outside the ROS directory.

```bash title="test_record_drive_video.sh" linenums="138"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:138:153"
```

The [shared shutdown check]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L155-L195) also starts an unrelated `sleep` process inside that directory. Only the launcher's child should disappear at shutdown. The test then stops the unrelated process. The final checks depend on how the launcher exited.

??? example "Waiting for the child and checking both processes"
    ```bash title="test_record_drive_video.sh" linenums="155"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:155:195"
    ```

### Normal shutdown

<figure markdown>

```mermaid
graph LR
    A["Interrupt"] --> B["Launcher confirms"]
    E["Child session"] --> F["Child gone"]
```

<figcaption>Normal launcher shutdown</figcaption>
</figure>

On a [normal shutdown]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L197-L199), [`stop_simulation`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L215-L226) must return 0 and the launcher must leave a file showing it received the interrupt signal (`SIGINT`).

```bash title="test_record_drive_video.sh" linenums="197"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:197:199"
```

### Early exit

<figure markdown>

```mermaid
graph LR
    A["Launcher exits"] --> B["Status preserved"]
    E["Orphaned child"] --> F["Child gone"]
```

<figcaption>Early launcher exit</figcaption>
</figure>

If the launcher [exits early with status 7]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L201-L203), the supervisor has 10 s to detect the exit. [`stop_simulation`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L215-L226) must return 7.

```bash title="test_record_drive_video.sh" linenums="201"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:201:203"
```

### An ignored interrupt

<figure markdown>

```mermaid
graph LR
    A["Interrupt ignored"] --> B["Warning logged"]
    E["Child session"] --> F["Child gone"]
```

<figcaption>Shutdown after an ignored interrupt</figcaption>
</figure>

When the launcher [ignores `SIGINT`]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L205-L207), the test checks the process IDs and the warning `roslaunch did not stop` in the simulation log after the 1 s limit. It does not check the return status in this case.

```bash title="test_record_drive_video.sh" linenums="205"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:205:207"
```

## What happens at a time limit?

The [timeout helper]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L209-L226) substitutes a Python program that sleeps for 60 s. It calls a real [recorder function]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L322-L350) with a 1 s wall time limit. The recording shell must fail. Its log must name the delayed program and report the `timeout` command's exit status of 124. Neither an MP4 nor a JSON file may remain. The test checks the result without timing the exit.

??? example "The sleeping program and the failure checks"
    ```bash title="test_record_drive_video.sh" linenums="209"
    --8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:209:226"
    ```

### Driving takes too long

<figure markdown>

```mermaid
graph LR
    A["Sleeping driver"] --> B["Log failure"]
    E["Output folder"] --> F["No recording"]
```

<figcaption>Driver timeout</figcaption>
</figure>

The [driver test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L228-L230) asks the helper to run [`run_driver`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L322-L332) with the sleeping stand-in. The log must name `drive_for_video.py`.

```bash title="test_record_drive_video.sh" linenums="228"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:228:230"
```

### Encoding takes too long

<figure markdown>

```mermaid
graph LR
    A["Sleeping encoder"] --> B["Log failure"]
    E["Output folder"] --> F["No recording"]
```

<figcaption>Encoder timeout</figcaption>
</figure>

The [encoder test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_record_drive_video.sh#L232-L234) uses [`run_encoder`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L334-L350) with a stand-in for `encode_drive_video.py`. The log must contain `encode_drive_video.py failed with exit status 124`. Neither the MP4 nor the JSON file may remain.

```bash title="test_record_drive_video.sh" linenums="232"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/test/test_record_drive_video.sh:232:234"
```
