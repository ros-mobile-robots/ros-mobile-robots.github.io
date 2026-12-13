# Simulation Video Workflow Tests

A [simulation video](../ci.md#simulation-video) run can offer a complete recording, just the logs or no download. [`test_sim_video_workflow.py`]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py) checks how the workflow chooses files and describes them to the reader. Run the [workflow tests in the dev container](../ci.md#running-the-checks-locally) to check the recording tools in the image.

The suite reads [`sim_video.yml`]({{ sim_video_src_url }}/.github/workflows/sim_video.yml) and runs individual shell commands locally. It uses a stand-in for the download URL. Only a hosted run can demonstrate a GitHub upload. Follow each diagram from the input or workflow setting to the expected result.

## Tools in the image

The [test setup]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L19-L29) indexes the recording job's steps by their IDs and imports the recorder's encoder. The tests use the same commands as the workflow.

```python title="test_sim_video_workflow.py" linenums="19"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:19:29"
```

### A missing tool

The [build step]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L37-L46) looks for `Xvfb`, `xauth`, `ffmpeg` and `ffprobe`. The test makes a temporary search path with a link to a harmless executable under each name.

```mermaid
flowchart LR
    accTitle: Tool discovery in the build step
    A["All names present"] --> B["Check passes"]
    E["One name missing"] --> F["Error names tool"]
```

The [tool test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L35-L48) requires success with all names present. It removes one link at a time, requires a nonzero exit and the missing name on standard error, then restores the link. This checks discovery alone.

```python title="test_sim_video_workflow.py" linenums="35"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:35:48"
```

### A real encode and decode

The [encoder]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L395-L405) calls the container's actual video tools. It encodes the clip, probes the stream, applies the [stream checks](../ci.md#video-length-and-checks) and decodes the whole clip.

```mermaid
flowchart LR
    accTitle: Encoding synthetic frames
    A["Grey JPEGs"] --> B["Checked MP4"]
    E["Input count"] --> F["Same frame count"]
```

The [encoding test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L50-L64) uses `ffmpeg` to make three grey JPEGs, 64 × 48 pixels at 30 frames/s. After `encode_and_check` returns, the test requires `yuv420p`, exactly three frames and an MP4 file on disk. No camera or Gazebo process supplies the frames.

```python title="test_sim_video_workflow.py" linenums="50"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:50:64"
```

## How the steps get their inputs

The next four tests compare text in the parsed workflow. They check the expressions GitHub receives. They don't evaluate those expressions or run an action.

### The reserved directory

```mermaid
flowchart LR
    accTitle: One directory for recording and selection
    A["Reserved name"] --> B["Recorder path"]
    E["Same name"] --> F["Selector input"]
```

The [directory test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L70-L73) looks for the destination expression under the mounted checkout in the recording command. The selector's `DIRECTORY` must equal that same expression exactly.

```python title="test_sim_video_workflow.py" linenums="70"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:70:73"
```

### The outcome after a failed recording

```mermaid
flowchart LR
    accTitle: Selection after an attempted recording
    A["Attempt finished"] --> B["Check outcome"]
    E["Skipped or cancelled"] --> F["No selection"]
```

The [outcome test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L75-L78) checks the selector's condition and `OUTCOME` expression for exact equality. The condition allows a failed attempt through so the selector can still offer its logs.

```python title="test_sim_video_workflow.py" linenums="75"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:75:78"
```

### The upload paths

```mermaid
flowchart LR
    accTitle: Upload inputs
    A["Selected paths"] --> B["Upload those paths"]
    E["Empty selection"] --> F["Skip upload"]
```

The [upload test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L80-L84) checks the action name's prefix. It requires the exact condition that the run hasn't been cancelled and the path list isn't empty. The upload path must match the selector's output expression. The test leaves the action version open.

```python title="test_sim_video_workflow.py" linenums="80"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:80:84"
```

### The summary inputs

```mermaid
flowchart LR
    accTitle: Sources of summary inputs
    A["Destination"] --> B["Directory"]
    E["Selection"] --> F["Video flag"]
    I["Upload"] --> J["Artifact URL"]
```

The [summary input test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L86-L92) requires the same condition as the selector. It compares all three expressions for the directory, video flag and artifact URL with their expected sources.

```python title="test_sim_video_workflow.py" linenums="86"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:86:92"
```

## Files from one attempt

Each [artifact test starts in a temporary checkout]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L95-L122) with the original wheel notice and an old MP4 in another folder. The workflow's destination step must report a new, empty directory. The test reads the directory name and clears the output file for the next step.

??? example "A fresh directory beside a previous recording"
    ```python title="test_sim_video_workflow.py" linenums="95"
    --8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:95:122"
    ```

The [shell helper and sample writer]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L124-L138) run a requested Bash step with temporary output and summary files, or populate the new directory. The sample has three logs, a text file standing in for the MP4, JSON, the credit and an unrelated file. The numbers in the JSON are test inputs.

```python title="test_sim_video_workflow.py" linenums="124"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:124:138"
```

The [selection and summary helpers]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L140-L155) read the selected paths as a set and the optional video flag as text. For a nonempty selection the summary receives the word `artifact` as its URL. The helpers run the [workflow's own scripts]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L65-L138).

```python title="test_sim_video_workflow.py" linenums="140"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:140:155"
```

### No files from this attempt

```mermaid
flowchart LR
    accTitle: Selection beside an old recording
    A["Old MP4 elsewhere"] --> B["No paths"]
    E["Failed attempt"] --> F["No video flag"]
```

The [stale file test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L157-L158) leaves the new folder empty and supplies `failure`. The selector must return an empty set of paths and an empty video flag despite the old MP4.

```python title="test_sim_video_workflow.py" linenums="157"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:157:158"
```

### A summary without a download

```mermaid
flowchart LR
    accTitle: No artifact in the summary
    A["No selected paths"] --> B["No download link"]
```

The [empty summary test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L160-L163) passes the failed attempt's empty selection to the summary script. It requires “No artifact was uploaded” and rejects any occurrence of “Download”.

```python title="test_sim_video_workflow.py" linenums="160"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:160:163"
```

### A partial video on a pull request

```mermaid
flowchart LR
    accTitle: A failed pull request recording
    A["Recording log"] --> B["Logs link"]
    E["Partial MP4"] --> F["Excluded"]
```

The [pull request test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L165-L173) writes one log and a partial MP4, then supplies `failure`. Only the log path may remain. With a sample pull request number, the summary must contain the logs link and “temporary”, and omit “JSON”.

```python title="test_sim_video_workflow.py" linenums="165"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:165:173"
```

### A successful run summary

```mermaid
flowchart LR
    accTitle: Summary of a complete sample
    A["Recording files"] --> B["Download link"]
    E["JSON fields"] --> F["Measurements"]
```

The [successful summary test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L175-L181) selects the sample with `success`. It checks the download text and the sample values of 9 s, 270 frames, 1234 bytes and a real-time factor of 0.5. It accepts both `9` and `9.0` for the duration.

```python title="test_sim_video_workflow.py" linenums="175"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:175:181"
```

### The wheel credit wherever a video is offered

```mermaid
flowchart LR
    accTitle: Matching the original credit
    A["Original notice"] --> B["Summary matches"]
    E["Same text"] --> F["Other offers match"]
```

The [credit test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L183-L190) extracts the credit from the [wheel notice]({{ sim_video_src_url }}/diffbot_description/meshes/components/wheel.LICENSE.md). The exact text must occur in a successful sample summary, the [contribution guide]({{ sim_video_src_url }}/CONTRIBUTING.md#L57-L61), the [workflow guide]({{ sim_video_src_url }}/.github/workflows/README.md#L12-L14) and the [recorder script]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L364-L366).

```python title="test_sim_video_workflow.py" linenums="183"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:183:190"
```

### Exactly the recording and its logs

```mermaid
flowchart LR
    accTitle: Successful selection
    A["Six expected files"] --> B["All selected"]
    E["Unrelated file"] --> F["Excluded"]
```

The [success case]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L192-L196) supplies the full sample and `success`. It compares the complete set of paths with the three logs, MP4, JSON and credit, and requires the video flag `true`.

```python title="test_sim_video_workflow.py" linenums="192"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:192:196"
```

### A failed run with all files present

```mermaid
flowchart LR
    accTitle: Selection after failure
    A["Complete sample"] --> B["Only logs"]
    E["Failure outcome"] --> F["No video flag"]
```

The [failure case]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L198-L201) uses the same files but supplies `failure`. It requires exactly the three log paths and an empty video flag, even though the MP4 and JSON exist.

```python title="test_sim_video_workflow.py" linenums="198"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:198:201"
```

### A different wheel notice

```mermaid
flowchart LR
    accTitle: Selection with a mismatched credit
    A["Wrong notice"] --> B["Withhold video"]
    E["Recording log"] --> F["Keep log"]
```

The [notice mismatch test]({{ sim_video_src_url }}/scripts/test_sim_video_workflow.py#L203-L207) writes nonempty sample text to the MP4, JSON, notice and one log. Even with `success` the selector must return only the log and an empty flag because the notice differs from the original.

```python title="test_sim_video_workflow.py" linenums="203"
--8<-- "{{ sim_video_src_raw }}/scripts/test_sim_video_workflow.py:203:207"
```
