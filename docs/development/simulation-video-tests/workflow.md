# Simulation Video Workflow Tests

A [simulation video](../ci.md#simulation-video) run can offer a complete recording, just the logs or no download. [`test_sim_video_workflow.py`]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py) checks how the workflow chooses files and describes them to the reader. Run [these tests in the dev container](../ci.md#running-the-checks-locally).

The suite looks up steps in [`sim_video.yml`]({{ sim_video_src_url }}/.github/workflows/sim_video.yml) by ID and runs selected Bash commands locally. It uses a stand-in for the download URL. Only a hosted run can demonstrate a GitHub upload. Follow each diagram from the input or workflow setting to the expected result.

## Tools in the image

The [test setup]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L19-L29) indexes the recording job's steps by their IDs and imports the recorder's encoder. The tool lookup test uses stand-ins. The encoding test uses the image's real [`ffmpeg` and `ffprobe`](#a-real-encode-and-decode).

```python title="test_sim_video_workflow.py" linenums="19"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:19:29"
```

### A missing tool

The [build step]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L37-L46) looks for `Xvfb`, `xauth`, `ffmpeg` and `ffprobe`. For the tool lookup test, each of the four names on a temporary search path points to `/bin/true`.

<figure markdown>

```mermaid
graph LR
    A["All names present"] --> B["Check passes"]
    E["One name missing"] --> F["Error names tool"]
```

<figcaption>Tool discovery in the build step</figcaption>
</figure>

The [tool test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L35-L48) requires success with all names present. It removes one link at a time, requires a nonzero exit and the missing name on standard error, then restores the link. This checks discovery alone.

```python title="test_sim_video_workflow.py" linenums="35"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:35:48"
```

### A real encode and decode

The [encoder]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L395-L405) calls the container's actual video tools. It encodes the clip, probes the stream, applies the [stream checks](../ci.md#video-length-and-checks) and decodes the whole clip.

<figure markdown>

```mermaid
graph LR
    A["Grey JPEGs"] --> B["Checked MP4"]
    E["Input count"] --> F["Same frame count"]
```

<figcaption>Encoding synthetic frames</figcaption>
</figure>

The [encoding test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L50-L64) uses `ffmpeg` to make three grey JPEGs, 64 × 48 pixels at 30 frames/s. After `encode_and_check` returns, the test requires `yuv420p`, exactly three frames and an MP4 file on disk. No camera or Gazebo process supplies the frames.

```python title="test_sim_video_workflow.py" linenums="50"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:50:64"
```

## How the steps get their inputs

The next four tests compare text in the workflow file. They don't evaluate GitHub's expressions or run an action. The step named [**Select this attempt's files**]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L65-L91) chooses what to upload.

### The reserved directory

<figure markdown>

```mermaid
graph LR
    A["Reserved name"] --> B["Recorder path"]
    E["Same name"] --> F["Selection input"]
```

<figcaption>One directory for recording and selection</figcaption>
</figure>

The [directory test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L70-L73) looks for the destination expression immediately after `~/catkin_ws/src/diffbot/` in the recording command. The selection step's `DIRECTORY` must equal the expression alone.

```python title="test_sim_video_workflow.py" linenums="70"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:70:73"
```

### The outcome after a failed recording

<figure markdown>

```mermaid
graph LR
    A["Attempt finished"] --> B["Check outcome"]
    E["Skipped or cancelled"] --> F["No selection"]
```

<figcaption>Selection after an attempted recording</figcaption>
</figure>

The [outcome test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L75-L78) compares the condition and `OUTCOME` expression with the expected text. The expected condition runs file selection after success or failure, unless the run was cancelled or recording was skipped. `OUTCOME` must come from the recording step.

```python title="test_sim_video_workflow.py" linenums="75"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:75:78"
```

### The upload paths

<figure markdown>

```mermaid
graph LR
    A["Selected paths"] --> B["Upload those paths"]
    E["Empty selection"] --> F["Skip upload"]
```

<figcaption>Upload inputs</figcaption>
</figure>

The [upload test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L80-L84) requires the upload action name to begin with `actions/upload-artifact@`. The test accepts any version. It requires the exact condition that the run hasn't been cancelled and the path list isn't empty. The upload path must match the selection step's output expression.

```python title="test_sim_video_workflow.py" linenums="80"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:80:84"
```

### The summary inputs

<figure markdown>

```mermaid
graph LR
    A["Destination"] --> B["Directory"]
    E["Selection"] --> F["Video flag"]
    I["Upload"] --> J["Artifact URL"]
```

<figcaption>Sources of summary inputs</figcaption>
</figure>

The summary must use the same condition as file selection. The [summary input test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L86-L92) checks that the directory comes from the reservation step, the value indicating a complete video comes from file selection, and the download URL comes from the upload step.

```python title="test_sim_video_workflow.py" linenums="86"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:86:92"
```

## Files from one attempt

Each [artifact test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L95-L122) uses a temporary folder to stand in for the checkout. It copies in the wheel notice and writes `stale` to an old MP4 path. The workflow's destination step must report a new, empty directory. The test reads the directory name and clears the output file for the next step.

??? example "A fresh directory beside a previous recording"
    ```python title="test_sim_video_workflow.py" linenums="95"
    --8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:95:122"
    ```

One [helper]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L124-L138) runs a workflow step with local files for GitHub's outputs and summary. Another writes sample recording files. The sample has three logs, a text file standing in for the MP4, JSON, the credit and an unrelated file. The numbers in the JSON are test inputs.

```python title="test_sim_video_workflow.py" linenums="124"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:124:138"
```

The [selection helper]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L140-L155) reads the paths as a set. It reads the video flag as text and uses an empty string when the flag is absent. The summary helper supplies `artifact` as the URL when any path was selected. The helpers run the [workflow's own scripts]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L65-L138).

```python title="test_sim_video_workflow.py" linenums="140"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:140:155"
```

### No files from this attempt

<figure markdown>

```mermaid
graph LR
    A["Old MP4 elsewhere"] --> B["No paths"]
    E["Failed attempt"] --> F["No video flag"]
```

<figcaption>Selection beside an old recording</figcaption>
</figure>

The [stale file test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L157-L158) leaves the new folder empty and supplies `failure`. The selection helper must return an empty set of paths and an empty video flag despite the old MP4.

```python title="test_sim_video_workflow.py" linenums="157"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:157:158"
```

### A summary without a download

<figure markdown>

```mermaid
graph LR
    A["No selected paths"] --> B["No download link"]
```

<figcaption>No artifact in the summary</figcaption>
</figure>

The [empty summary test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L160-L163) passes the failed attempt's empty selection to the summary script. It requires “No artifact was uploaded” and rejects any occurrence of “Download”.

```python title="test_sim_video_workflow.py" linenums="160"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:160:163"
```

### A partial video on a pull request

<figure markdown>

```mermaid
graph LR
    A["Recording log"] --> B["Logs link"]
    E["Partial MP4"] --> F["Excluded"]
```

<figcaption>A failed pull request recording</figcaption>
</figure>

The [pull request test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L165-L173) writes one log and a partial MP4, then supplies `failure`. The list of paths to upload must contain only `record.log` from this attempt. The test checks the selection without deleting the partial MP4. With a sample pull request number, the summary must contain the logs link and “temporary”, and omit “JSON”.

```python title="test_sim_video_workflow.py" linenums="165"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:165:173"
```

### A successful run summary

<figure markdown>

```mermaid
graph LR
    A["Recording files"] --> B["Download link"]
    E["JSON fields"] --> F["Measurements"]
```

<figcaption>Summary of a complete sample</figcaption>
</figure>

The [successful summary test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L175-L181) selects the sample with `success`. It checks the download text and the sample values of 9 s, 270 frames, 1234 bytes and a real-time factor of 0.5. It accepts both `9` and `9.0` for the duration.

```python title="test_sim_video_workflow.py" linenums="175"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:175:181"
```

### The wheel credit in the summary, two guides and recorder script

<figure markdown>

```mermaid
graph LR
    A["Original notice"] --> B["Summary matches"]
    E["Same text"] --> F["Guides and script match"]
```

<figcaption>Matching the original credit</figcaption>
</figure>

The [credit test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L183-L190) extracts the credit from the [wheel notice]({{ sim_video_src_url }}/diffbot_description/meshes/components/wheel.LICENSE.md). The exact text must occur in a successful sample summary, the [contribution guide]({{ sim_video_src_url }}/CONTRIBUTING.md#L57-L61), the [workflow guide]({{ sim_video_src_url }}/.github/workflows/README.md#L12-L14) and the [recorder script]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L364-L366).

```python title="test_sim_video_workflow.py" linenums="183"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:183:190"
```

### Exactly the recording and its logs

<figure markdown>

```mermaid
graph LR
    A["Six expected files"] --> B["All selected"]
    E["Unrelated file"] --> F["Excluded"]
```

<figcaption>Successful selection</figcaption>
</figure>

The [success case]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L192-L196) supplies the full sample and `success`. It compares the complete set of paths with the three logs, MP4, JSON and credit, and requires the video flag `true`.

```python title="test_sim_video_workflow.py" linenums="192"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:192:196"
```

### A failed run with all files present

<figure markdown>

```mermaid
graph LR
    A["Complete sample"] --> B["Only logs"]
    E["Failure outcome"] --> F["No video flag"]
```

<figcaption>Selection after failure</figcaption>
</figure>

The [failure case]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L198-L201) uses the same files but supplies `failure`. It requires exactly the three log paths and an empty video flag, even though the MP4 and JSON exist.

```python title="test_sim_video_workflow.py" linenums="198"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:198:201"
```

### A different wheel notice

<figure markdown>

```mermaid
graph LR
    A["Wrong notice"] --> B["Withhold video"]
    E["Recording log"] --> F["Keep log"]
```

<figcaption>Selection with a mismatched credit</figcaption>
</figure>

The [notice mismatch test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L203-L207) writes nonempty sample text to the MP4, JSON, notice and one log. Even with `success` the selection helper must return only the log and an empty flag because the notice differs from the original.

```python title="test_sim_video_workflow.py" linenums="203"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:203:207"
```
