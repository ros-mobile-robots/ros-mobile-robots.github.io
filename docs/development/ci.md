# Testing and CI

Pull requests and pushes to the default branch run automated checks with [GitHub Actions](https://docs.github.com/actions). Which checks a pull request gets depends on the repository. On this site, the checks also depend on the branch that the pull request targets, as [This documentation site](#this-documentation-site) below explains. A PR is only merged when its checks pass.

## diffbot

| Workflow | File | What it checks |
|:---------|:-----|:---------------|
| CI | [`.github/workflows/diffbot_ci_action.yml`]({{ diffbot_repo_url }}/.github/workflows/diffbot_ci_action.yml) | Builds and tests all [catkin](https://github.com/ros/catkin/blob/0.8.12/doc/howto/format2/catkin_overview.rst) packages with [industrial_ci](https://github.com/ros-industrial/industrial_ci), in one job, against the ROS Noetic packages as they were at Noetic's end of life ([industrial_ci](#industrial_ci) below) |
| Firmware | [`.github/workflows/firmware.yml`]({{ firmware_tests_src_url }}/.github/workflows/firmware.yml) | Builds the Teensy firmware in [`diffbot_firmware`](https://github.com/ros-mobile-robots/diffbot/tree/noetic-devel/diffbot_firmware) with [PlatformIO](https://platformio.org/), in the firmware's container ([`.docker/firmware`]({{ diffbot_repo_url }}/.docker/firmware)), once for each board in its [`platformio.ini`]({{ firmware_tests_src_url }}/diffbot_firmware/platformio.ini): [`teensy40`](firmware-container.md#use-it) (Teensy 4.0) and `teensy31` (Teensy 3.1/3.2). A second job runs the firmware's unit tests on the PC, in the same container: the environment [`native`](firmware-unit-tests.md#how-platformio-keeps-the-suites-apart) with the [Unity](firmware-unit-tests.md#which-framework-for-a-new-test) suites and `native_googletest` with the GoogleTest suites. That job also fails when no test case of one of the two environments passed. Each job also runs the include check, [`tools/check_includes.sh`]({{ firmware_tests_src_url }}/diffbot_firmware/tools/check_includes.sh), on fixed files: clang-tidy reports a C++ name whose header a file doesn't include itself. The second job also runs the tests of the script's flag helper, and checks the script's flags for the PC tests with samples |
| Dev container | [`.github/workflows/devcontainer.yml`]({{ sim_video_src_url }}/.github/workflows/devcontainer.yml) | Checks recorder output and shutdown on the runner. Builds the [dev container](dev-container.md) and workspace, then runs the video workflow tests and the workspace tests in the container |
| PR description | [`.github/workflows/pr_description.yml`]({{ diffbot_repo_url }}/.github/workflows/pr_description.yml) | Checks that the pull request's description links its documentation: the docs pull request, a page on this site, or `None` ([PR description](#pr-description) below) |
| Robot container | [`.github/workflows/robot_container.yml`]({{ diffbot_repo_url }}/.github/workflows/robot_container.yml) | Builds the [robot image](../processing_units/robot-container/index.md) when it or its packages change, natively on GitHub's arm64 and amd64 runners. It checks the settings template and runs the image's smoke test without hardware, in the image and through Docker Compose |
| Simulation video | [`.github/workflows/sim_video.yml`]({{ sim_video_src_url }}/.github/workflows/sim_video.yml) | On request, starts a separate DiffBot drive in Gazebo after its own build ([Simulation video](#simulation-video)) |

### industrial_ci

industrial_ci starts an Ubuntu 20.04 container and sets up ROS Noetic in it. Then it installs the workspace's dependencies with rosdep, builds the workspace with catkin and runs the tests. The workflow runs industrial_ci in one job, `industrial_ci (noetic, main)`.

For Noetic, both settings of `ROS_REPO`, `main` and `testing`, select the same frozen package repository. `ROS_REPO` names the apt repository that the ROS packages come from. For a ROS distribution that still gets updates, `main` has the packages that users install, and `testing` gets new package versions first ([ROS testing repository](http://wiki.ros.org/ShadowRepository)). Noetic reached its end of life on May 31, 2025, after its final package release ([announcement](https://discourse.openrobotics.org/t/new-packages-for-noetic-2025-05-29-final/44003)). A snapshot is a frozen copy of a package repository on snapshots.ros.org. For an end-of-life distribution, industrial_ci installs the packages from the distribution's final snapshot, with `main` as with `testing` ([`_use_repo_or_final_snapshot`](https://github.com/ros-industrial/industrial_ci/blob/125164b9f1883cdf1858897a7146d1bebf2be5c6/industrial_ci/src/ros.sh#L152-L166) in industrial_ci's `ros.sh`). A job with `testing` would install the same packages, so the workflow has only the job with `main`.

With `main`, the job's log shows industrial_ci's warning `'noetic' is in end-of-life state, ROS_REPO='main' is superfluous`. The `matrix` entry still sets `ROS_REPO: main`, because the entry's values give the job its name, `industrial_ci (noetic, main)`. diffbot's default branch requires a check with that name before a pull request can merge.

The [simulation test](simulation-test.md) also drives Remo, whose model `remo_description` isn't a released ROS package, so rosdep can't install it. `UPSTREAM_WORKSPACE: diffbot_dev.repos` in the workflow makes industrial_ci clone the repositories in this [vcstool](https://github.com/dirk-thomas/vcstool) file, the same [source dependencies](../packages/packages-setup.md#source-dependencies) that the [dev container](dev-container.md) imports. industrial_ci builds them first, in an upstream workspace, then builds the diffbot packages on top of it and runs only their tests ([workspace management](https://github.com/ros-industrial/industrial_ci/blob/master/doc/index.rst#workspace-management)).

### Dev container workflow

The [`noetic` job]({{ sim_video_src_url }}/.github/workflows/devcontainer.yml#L16-L32) runs [`test_record_drive_video.sh`](simulation-video-tests/shell.md) on the Linux runner before building the image. [`devcontainers/ci`](https://github.com/devcontainers/ci) then creates the container. As on your PC, [`setup.sh`](dev-container-internals.md#creating-the-container) builds the workspace.

Inside the container, the job sources the workspace and runs [`test_sim_video_workflow.py`](simulation-video-tests/workflow.md). Then catkin runs the workspace tests, including the [recorder's Python and ROS tests](#simulation-video-tests). [Running the checks locally](#running-the-checks-locally) gives the commands for both environments.

### Simulation video

To see how DiffBot moves in Gazebo, request a **Simulation video** or record one on your PC. The [recorder]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L2-L9) starts a fresh drive with DiffBot only. It repeats the [simulation test's commands](simulation-test.md#three-views-of-the-motion) without checking the motion. The video can't show what happened in a particular test run.

GitHub starts the recording job when you add the [`sim-video` label]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L30) or start [**Simulation video**]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L7-L14) manually. The manual run needs no recording options. The workflow [builds its own workspace]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L33-L64) and starts recording without waiting for the tests. A [new request]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L20-L26) cancels an active recording for the same pull request or branch.

- **On a pull request:** add the `sim-video` label to request a recording. [Applying a label](https://docs.github.com/en/issues/using-labels-and-milestones-to-track-work/managing-labels#applying-a-label) needs at least triage access. Ask a maintainer if needed. For a [pull request]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L9-L14), GitHub temporarily combines the proposed changes with the target branch. The workflow [checks out that combined revision]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L33) for the recording. The [run summary]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L132-L137) lists the commit IDs of the proposed and combined revisions. Pushing another commit with the label in place doesn't request a video. Remove the label and add it again to request another drive.
- **On a branch:** open [Actions](https://github.com/ros-mobile-robots/diffbot/actions/workflows/sim_video.yml), choose **Simulation video**, select **Run workflow**, choose the branch and start the run. [Running a workflow manually](https://docs.github.com/en/actions/how-tos/manage-workflow-runs/manually-run-a-workflow) needs write access.
- **On your PC:** use the [dev container](dev-container.md#in-the-container) with the workspace built. Choose a new or empty output folder. The recorder needs to lock the folder against a second recording and give each finished file a second name in that folder. The file system must support [directory locks and hard links]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L124-L149). In the container, source the workspace and start the recorder.

    ```bash
    source ~/catkin_ws/devel/setup.bash
    rosrun diffbot_gazebo record_drive_video.sh ~/sim-video
    ```

??? info "Why a separate workflow?"
    The [`noetic` job]({{ sim_video_src_url }}/.github/workflows/devcontainer.yml#L16) in the Dev container workflow keeps its [own triggers]({{ sim_video_src_url }}/.github/workflows/devcontainer.yml#L6-L10). A label condition on a required job could skip the job for other labels, and [GitHub counts a skipped job as successful](https://docs.github.com/en/actions/how-tos/write-workflows/choose-when-workflows-run/control-jobs-with-conditions). Only the video job checks the label. The [`pull_request` event and read permission]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L9-L18) let the workflow run on contributions from forks, subject to any approval GitHub requires.

#### What to download

If CI uploaded files, the run summary links to the [artifact](https://docs.github.com/en/actions/concepts/workflows-and-actions/workflow-artifacts), a zip file containing this attempt's results. The [upload step]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L92-L100) sets retention to 14 days. A complete recording on your PC has the same [output files]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L8-L19).

| File | What to look for |
|:-----|:-----------------|
| `diffbot_drive.mp4` | H.264 video, 960 × 540 pixels, 30 frames/s, [about 9 s](#video-length-and-checks) |
| `diffbot_drive.json` | The [recording settings and measurements]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L343-L378), including the commit when available, commands, software versions and camera settings |
| [`wheel.LICENSE.md`]({{ sim_video_src_url }}/diffbot_description/meshes/components/wheel.LICENSE.md) | The original credit for the wheel model. [Keep the credit with the video]({{ sim_video_src_url }}/CONTRIBUTING.md#L57-L61). |
| `record.log` | Messages from the recorder |
| `simulation.log` | Messages from the launcher, Gazebo and the controllers |
| `xvfb.log` | Messages from the virtual display |

When the [file selection step]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L65-L91) runs, it includes each of the three logs it finds for this attempt. To include the video, JSON and credit, the recording must succeed and produce at least one log. The MP4 and JSON must both contain data, and the wheel notice must match the original byte for byte.

- **Missing video:** if the [summary]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L101-L131) says “No complete recording”, check **Record the video** and then **Select this attempt's files**. If the selection is empty, CI skips the upload and reports “No artifact was uploaded.”
- **Failed job:** the [build step]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L37-L46) stops the job before recording if the image or workspace fails to build or a [recording tool]({{ sim_video_src_url }}/.devcontainer/noetic/Dockerfile#L40-L54) is missing (`Xvfb`, `xauth`, `ffmpeg` or `ffprobe`). Only the [recording step]({{ sim_video_src_url }}/.github/workflows/sim_video.yml#L53-L56) lets the job continue on error. CI limits that step to 20 min. An upload error can fail the job.

#### How the recording works

How do the camera images become a checked video? The driver sends velocity commands and records a mark at the start and end of the drive. [Each mark]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L110-L112) contains Gazebo's simulation time, the computer's elapsed time (wall time) and the number of images saved so far. Trace the saved JPEGs and these two marks through shutdown, encoding, checks and publication in the output folder.

<figure markdown>

```mermaid
graph TD
    camera["Saved JPEGs"] --> stop["Stop simulation"]
    driver["Drive marks"] --> stop
    stop --> clip["Select and encode frames"]
    clip --> check["Check stream and decode"]
    check --> publish["Publish MP4, JSON and credit"]
```

<figcaption>From Gazebo frames to a checked video</figcaption>
</figure>

The [main function of `record_drive_video.sh`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L352-L364) shows where the simulation stops and when the files become available.

```bash title="record_drive_video.sh" linenums="352"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/scripts/record_drive_video.sh:352:364"
```

1. After checking the tools and locking the folder, the recorder prepares a copy of the test world. [`make_video_world.py`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/make_video_world.py#L2-L9) adds a floor grid and a camera that saves JPEGs.
2. [Xvfb](https://www.x.org/releases/current/doc/man/man1/Xvfb.1.xhtml) supplies a virtual display. [Mesa renders on the CPU]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L297-L306), so the recorder needs neither a screen nor a graphics card.
3. [`sim_video.launch`]({{ sim_video_src_url }}/diffbot_gazebo/launch/sim_video.launch) starts the Gazebo server and the controllers. The recorder passes [`--lockstep` through `extra_gazebo_args`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L202-L212). The camera is set to save [30 frames per second of simulation time]({{ sim_video_src_url }}/diffbot_gazebo/scripts/make_video_world.py#L151-L154), one every 1/30 s. In [lockstep mode](https://classic.gazebosim.org/tutorials?tut=lockstep_physics_sensors), Gazebo waits for the camera before advancing the physics simulation.
4. The driver [`drive_for_video.py`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L144-L169) waits for the clock to advance, a position and velocity report from the controller (odometry), a listener for its commands and new camera frames. It [writes the marks and commands]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L172-L196) to a temporary file.
5. The recorder [requests shutdown and waits]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L215-L226). [`supervise_simulation.py`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/supervise_simulation.py#L34-L86) interrupts the launcher, gives the launcher time to stop its nodes and stops remaining child processes.
6. [`encode_drive_video.py`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L415-L426) uses the marks to select the frames, encodes the clip with [`ffmpeg`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L183-L198), checks the video and writes the JSON file.
7. [`publish_recording`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L142-L149) links the wheel credit, JSON file and checked video into the output folder, in that order. CI then [selects the files for download](#what-to-download).

The recorder sets [wall time limits]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L46-L50) for display startup, driving, shutdown and encoding. On exit, [`cleanup`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L228-L273) tries to stop active processes and removes temporary files. On failure it [removes only output links still pointing to this attempt's recording]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L151-L159) and leaves the logs.

#### Video length and checks

The [driver's commands]({{ sim_video_src_url }}/diffbot_gazebo/scripts/drive_for_video.py#L38-L45) match the [simulation test]({{ sim_video_src_url }}/diffbot_gazebo/test/test_drive.py#L36-L44). DiffBot drives forward at 0.2 m/s for 3 s, stops for 1 s, turns in place at 0.5 rad/s for 3 s and stops for 1 s. The commands and waits total 8 s of simulation time. At 30 frames/s, [0.5 s of padding]({{ sim_video_src_url }}/diffbot_gazebo/scripts/record_drive_video.sh#L37-L40) adds 15 frames at each end.

The encoder uses the [actual frame counts]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L152-L180). The capture rate must be within [3 % of the camera rate]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L42-L45). For example, 241 frames in 8 s pass that check. With padding, 271 frames play for about 9.03 s.

For each recording, [`ffprobe`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L201-L208) reads the stream. The [encoder]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L225-L286) requires H.264 video in the [`yuv420p`]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L50) pixel format. The image size and frame rate must match the camera settings, and the frame count must match the selected clip. Playback duration must match that count divided by the frame rate to within one frame (1/30 s). The encoder also [decodes the whole video]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L395-L405) before accepting the file.

[GitHub run 42252902806](https://github.com/ros-mobile-robots/diffbot/actions/runs/42252902806) at [`1edc9df0`](https://github.com/ros-mobile-robots/diffbot/commit/1edc9df0c2c5a34ff571cc1ed83131831702ffb3) produced 270 frames and 9 s of playback. In that run, 8.0 s passed in Gazebo while 8.1 s passed on the computer. Dividing simulation time by wall time gives a [real-time factor]({{ sim_video_src_url }}/diffbot_gazebo/scripts/encode_drive_video.py#L362-L365) of about 0.99. The [automated tests](#simulation-video-tests) exercise the recorder separately, without a Gazebo recording.

### PR description

diffbot's [pull request template]({{ diffbot_repo_url }}/.github/pull_request_template.md) has a placeholder under `## Documentation` for the docs pull request or the page on this site that explains the change. A template only fills in the text when a pull request is opened, so [`pr_description.yml`]({{ ci_src_url }}/.github/workflows/pr_description.yml) checks that the section was filled in.

#### What it accepts

- a docs pull request, as `ros-mobile-robots/ros-mobile-robots.github.io#N` or its URL on GitHub
- a link to a page on ros-mobile-robots.com that already explains the change
- `None` or `None needed`, alone or with a reason after a dash or colon, when nothing user-visible changes

The template's comments don't count. The check looks at the format only. Whether the linked page really explains the change is for the review.

#### When it runs

The excerpts show the workflow at the diffbot commit that this page pins, with its line numbers. [lines 7–20]({{ ci_src_url }}/.github/workflows/pr_description.yml#L7-L20):

```yaml title="pr_description.yml: when it runs" linenums="7"
--8<-- "{{ ci_src_raw }}/.github/workflows/pr_description.yml:7:20"
```

- **`types`:** the workflow runs when a pull request is opened, reopened or edited, and when it gets new commits. So after fixing the description, the new run shows the result, without a new commit. "Re-run jobs" on the old, failed run doesn't help: a re-run repeats the old event, with the old description.
- **`concurrency`:** runs for the same pull request share a group. When a new run starts, for example after another edit, GitHub cancels the one still running.
- **`permissions: {}`:** the check only reads the event, so it turns off the `GITHUB_TOKEN` permissions that a workflow can set ([permissions](https://docs.github.com/en/actions/reference/workflows-and-actions/workflow-syntax#permissions)). The token can't be used to write to the repository.

#### How the script works

The job has one step, a Python script, [lines 30–34]({{ ci_src_url }}/.github/workflows/pr_description.yml#L30-L34):

```yaml title="pr_description.yml: the step" linenums="30" hl_lines="2 3"
--8<-- "{{ ci_src_raw }}/.github/workflows/pr_description.yml:30:34"
```

`env` puts the description into the environment variable `BODY`. [`python3 -`](https://docs.python.org/3/using/cmdline.html#interface-options) reads Python code from its standard input: the shell's `<<'EOF'` passes it the lines that follow, up to a line with only `EOF`. The quotes around `EOF` keep the shell from changing anything in those lines. The script removes the template's comments and finds the section from `## Documentation` to the next `##` heading or the end of the description, [lines 40–44]({{ ci_src_url }}/.github/workflows/pr_description.yml#L40-L44):

```yaml title="pr_description.yml: the section" linenums="40"
--8<-- "{{ ci_src_raw }}/.github/workflows/pr_description.yml:40:44"
```

Then it looks for the three accepted forms, [lines 46–67]({{ ci_src_url }}/.github/workflows/pr_description.yml#L46-L67):

```yaml title="pr_description.yml: the accepted forms" linenums="46"
--8<-- "{{ ci_src_raw }}/.github/workflows/pr_description.yml:46:67"
```

- **`docs_pr`:** the docs repository's full reference with a number. The `(?<![\w./-])` before it makes sure that it isn't the end of a longer name or path.
- **`linked()`:** a link counts only with `https` and the right host. `urlsplit()` takes the link apart, so `https://ros-mobile-robots.com.example.org` (host `ros-mobile-robots.com.example.org`) and `https://ros-mobile-robots.com@example.org` (host `example.org`) don't count. On github.com, only the docs repository's pull requests count. Punctuation after a bare link, such as the period at the end of a sentence, isn't part of it.
- **`none`:** `None` at the start of a line, alone or with a reason after a dash or colon. "None yet, a docs PR will follow" doesn't count.

Last, it reports the result, [lines 69–82]({{ ci_src_url }}/.github/workflows/pr_description.yml#L69-L82):

```yaml title="pr_description.yml: the result" linenums="69"
--8<-- "{{ ci_src_raw }}/.github/workflows/pr_description.yml:69:82"
```

The printed `::error title=…::…` line is a [workflow command](https://docs.github.com/en/actions/reference/workflows-and-actions/workflow-commands#setting-an-error-message): the runner, the machine that runs the job, turns it into an error annotation on the pull request. The exit code 1 fails the check.

#### Why the description is an environment variable

GitHub replaces each {% raw %}`${{ … }}`{% endraw %} expression in a `run:` script with its value [before the shell runs the script](https://docs.github.com/en/actions/concepts/security/script-injections#understanding-the-risk-of-script-injections). Anyone who opens a pull request writes its description. If the description were inserted between triple double quotes in a Python string, a crafted description could close the string with `"""` and add Python statements of its own, which would run on the runner. That's a script injection.

With `env`, the description stays data. GitHub puts it into the variable `BODY`, and the script reads it with `os.environ.get("BODY")` as a string, which is never run. GitHub recommends this for untrusted input such as a pull request's title or description ([good practices](https://docs.github.com/en/actions/reference/security/secure-use#good-practices-for-mitigating-script-injection-attacks)).

#### Why the script prints no description

The runner reads every line that the script prints, and runs the workflow commands among them, such as the `::error` line above. If the script printed the description, a description with a line like `::error::…` would create an annotation of its own. So the script prints only fixed text. The runner lists the step's environment, the description included, at the top of the step's log, but it doesn't run commands from that list. In a [test run](https://github.com/ros-mobile-robots/diffbot/actions/runs/40921591951/job/123615973689) on [diffbot#163](https://github.com/ros-mobile-robots/diffbot/pull/163), a description with `##[error]` and `::error::` lines showed them in that list and created no annotation.

### Tests

[`diffbot_gazebo`]({{ sim_video_src_url }}/diffbot_gazebo/CMakeLists.txt#L233-L251) and [`diffbot_control`]({{ sim_video_src_url }}/diffbot_control/CMakeLists.txt#L226-L234) register catkin tests for the simulation, video recorder, geometry and EKF. The firmware has unit tests on the PC, and the robot image has a smoke test of its own. The [table above](#diffbot) shows which builds and tests each workflow runs. In the pull request, describe any additional checks you ran in simulation or on the robot. Tests for `diffbot_base` without the robot are planned ([diffbot#114](https://github.com/ros-mobile-robots/diffbot/issues/114)). So are tests for the rest of the firmware's wheel control, which first moves into code that builds on the PC ([diffbot#158](https://github.com/ros-mobile-robots/diffbot/issues/158)).

#### Simulation test

[`diffbot_gazebo`](../diffbot_gazebo.md) drives DiffBot and Remo in Gazebo and checks where they went, with the robot's odometry and its true pose. Both workflows run it on every pull request. [Simulation Test](simulation-test.md) explains what it checks, how Gazebo and [ros_control](simulation-test.md#what-runs-in-the-simulation) work together in it, and how to run it and add checks. In the same simulation files, [`test_imu.py`](../packages/imu/simulation/tests.md#the-test-at-rest) checks the simulated IMU and [`test_imu_reset.py`](../packages/imu/simulation/tests.md#the-reset-test) that the IMU publishes again after a reset of the simulation ([the IMU tests](../packages/imu/simulation/tests.md)), and [`test_odom_tf.py`](../packages/imu/robot_localization/tests/odom-tf.md#the-test) that only the drive controller publishes [`odom → base_footprint`](../packages/imu/robot_localization/tests/odom-tf.md).

#### Simulation video tests

The [Dev container workflow](#dev-container-workflow) runs the shell and workflow tests directly. The following [CMake entries]({{ sim_video_src_url }}/diffbot_gazebo/CMakeLists.txt#L242-L246) register the recorder and launch tests with [nose](#writing-tests-and-debugging) and the driver test with rostest.

```cmake title="diffbot_gazebo/CMakeLists.txt" linenums="242"
--8<-- "{{ sim_video_src_raw }}/diffbot_gazebo/CMakeLists.txt:242:246"
```

| Test walkthrough | What the test observes |
|:-----------------|:-----------------------|
| [Output and shutdown](simulation-video-tests/shell.md) | Locks, file contents after interruptions, child processes and timeouts with stand-ins |
| [Workflow](simulation-video-tests/workflow.md) | Tool checks, encoding and decoding three synthetic frames, workflow expressions, file selection and summary text |
| [Clock, camera and encoder](simulation-video-tests/recorder.md) | Clock progress, world settings, frame selection and stream checks with sample data |
| [Launch files](simulation-video-tests/launch.md) | The robot descriptions, spawn arguments and controller settings for DiffBot and Remo |
| [Driver](simulation-video-tests/driver.md) | Velocity messages, stops and timing as the test advances or holds the ROS clock |

These tests don't start Gazebo or upload an artifact to GitHub. To check a hosted recording, [request a video](#simulation-video) and inspect the download.

#### Geometry test

[`test_geometry_consistency.py`]({{ geometry_src_url }}/diffbot_gazebo/test/test_geometry_consistency.py) checks that each robot's URDF and its controller configuration agree on the wheel radius and the wheel separation, as the simulation's and the real robot's launch files load them. It also checks the wheel joints that the controller drives by name. It runs without Gazebo, for both robots, and catches differences that the simulation test would miss. [Geometry Test](geometry-test.md) explains what it compares, how it works and how to run it.

#### EKF tests

The EKF fuses the wheel odometry with the IMU. The [EKF tests](../packages/imu/robot_localization/tests/index.md) check it without the robot. In `diffbot_control`, [`test_imu_validator.py`]({{ diffbot_repo_url }}/diffbot_control/test/test_imu_validator.py) checks the IMU sample validator, and [`ekf_synthetic.test`]({{ diffbot_repo_url }}/diffbot_control/test/ekf_synthetic.test) and [`ekf_synthetic_robot_rates.test`]({{ diffbot_repo_url }}/diffbot_control/test/ekf_synthetic_robot_rates.test) run the EKF on a stepped simulated clock, the second at the robot's rates. In `diffbot_gazebo`, both robots drive in Gazebo with a wrong wheel separation, and [`test_ekf_switch.py`]({{ diffbot_repo_url }}/diffbot_gazebo/test/test_ekf_switch.py) checks the `ekf` switch in the launch files.

#### Firmware unit tests

Parts of the Teensy firmware run on the PC, with fake hardware and a fake ROS connection: the IMU code ([IMU (BNO055)](../packages/imu/driver-bno055.md#how-the-firmware-reads-it)), the PID controller, the subscriber for the wheel commands, and the wheel control's command timeout. Each has its test folder in [`diffbot_firmware/test`]({{ firmware_tests_src_url }}/diffbot_firmware/test). PlatformIO builds them for the PC, in the firmware's container like the boards. The tests use two test frameworks, and PlatformIO has an environment for each: [`native`](firmware-unit-tests.md#how-platformio-keeps-the-suites-apart) runs the suites written with [Unity](firmware-unit-tests.md#which-framework-for-a-new-test), and `native_googletest` those written with GoogleTest. The Firmware workflow runs both environments in a job of their own, [`unit tests (native)`]({{ firmware_tests_src_url }}/.github/workflows/firmware.yml#L60-L142). `pio test` also succeeds when no test of an environment passed, for example when a suite's folder lost the prefix `test_` that PlatformIO looks for, or when every test is skipped. So the job has PlatformIO write a JSON report of the run, counts each environment's passed test cases in it, and fails when one of the two environments has none. [Firmware Unit Tests](firmware-unit-tests.md) explains the two frameworks, how to run the suites on your PC and how to write a new one.

#### Robot container smoke test

The [robot image](../processing_units/robot-container/image.md#how-its-tested) is checked without hardware: its packages and programs, the robot models, the launch files, and Remo's bringup with both controllers running. Whether the robot drives with it needs a test on the robot ([diffbot#109](https://github.com/ros-mobile-robots/diffbot/issues/109)).

### GitHub Actions versions

The workflows use the latest major versions of the GitHub actions, which run on Node 24. GitHub retires old versions: in 2026 the CI workflow failed before building anything because `actions/cache@v2` had been switched off ([GitHub notice](https://github.blog/changelog/2024-12-05-notice-of-upcoming-releases-and-breaking-changes-for-github-actions/)), and Node 20 actions were retired in September 2026 ([GitHub changelog](https://github.blog/changelog/2026-09-23-node-20-is-no-longer-available-in-github-actions/)). When a check fails during "Set up job", an outdated action is the likely cause.

### Writing tests and debugging

A new test for a ROS package or for the firmware is registered in one of three ways. Choose by what the test needs:

- **Python test that needs no ROS master:** [nose](https://nose.readthedocs.io/) runs the test file. [`catkin_add_nosetests`](https://docs.ros.org/en/noetic/api/catkin/html/dev_guide/generated_cmake_api.html#catkin-add-nosetests) registers the file in the package's `CMakeLists.txt`, as catkin's how-to [Configuring Python nose tests](https://github.com/ros/catkin/blob/0.8.12/doc/howto/format2/python_nose_configuration.rst) shows. Example: [`test_geometry_consistency.py`]({{ geometry_src_url }}/diffbot_gazebo/test/test_geometry_consistency.py), registered in [`diffbot_gazebo/CMakeLists.txt`]({{ geometry_src_url }}/diffbot_gazebo/CMakeLists.txt#L221-L224).
- **Test that needs running ROS nodes:** [rostest](http://wiki.ros.org/rostest) runs a [`.test`](simulation-test.md#1-the-test-file) file, a launch file that starts the nodes and then the test node. [`add_rostest`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/rostest/cmake/rostest-extras.cmake.em#L7-L58) registers the file in the same `CMakeLists.txt`. Example: [`sim_drive_diffbot.test`]({{ diffbot_src_url }}/diffbot_gazebo/test/sim_drive_diffbot.test) of the [simulation test](simulation-test.md).
- **Firmware test on the PC:** PlatformIO's [`native`](#firmware-unit-tests) environment builds and runs a [Unity](https://docs.platformio.org/en/latest/advanced/unit-testing/frameworks/unity.html) test. The test is a folder in [`diffbot_firmware/test`]({{ ekf_src_url }}/diffbot_firmware/test), and its name in [`test_filter` of `platformio.ini`]({{ ekf_src_url }}/diffbot_firmware/platformio.ini#L45-L53) registers the folder. Example: [`test_command_timeout`]({{ ekf_src_url }}/diffbot_firmware/test/test_command_timeout).

A test's name says what the test checks, as a sentence, and a test checks one behavior. The section [Tests in diffbot's AGENTS.md](https://github.com/ros-mobile-robots/diffbot/blob/noetic-devel/AGENTS.md#tests) has the rules. [Running the checks locally](#running-the-checks-locally) has the commands that run all three kinds on your PC. For the first two kinds, these commands build [catkin's `run_tests` target](https://github.com/ros/catkin/blob/0.8.12/doc/howto/format2/run_tests.rst), which catkin-tools describes on its page [catkin test](https://catkin-tools.readthedocs.io/en/latest/verbs/catkin_test.html).

A debugger can only stop at breakpoints in a workspace that is built with debug symbols:

```console
catkin build --save-config --cmake-args -DCMAKE_BUILD_TYPE=Debug
```

See the [catkin-tools cheat sheet](https://catkin-tools.readthedocs.io/en/latest/cheat_sheet.html) for more.

### Running the checks locally

Run the shell tests on your PC first. If they pass, continue in the container. Stop at the first failed command. The commands below follow the [Dev container job]({{ sim_video_src_url }}/.github/workflows/devcontainer.yml#L19-L32).

1. On a Linux PC, run the [output and shutdown tests](simulation-video-tests/shell.md) from the root of your diffbot clone.

    ```bash
    bash diffbot_gazebo/test/test_record_drive_video.sh
    ```

2. In the [dev container](dev-container.md#in-the-container), source the built workspace and run the [workflow tests](simulation-video-tests/workflow.md). The last two commands run the registered workspace tests and check their results.

    ```bash
    source ~/catkin_ws/devel/setup.bash &&
    python3 ~/catkin_ws/src/diffbot/scripts/test_sim_video_workflow.py &&
    cd ~/catkin_ws &&
    catkin build --no-status --catkin-make-args run_tests &&
    catkin_test_results build
    ```

The firmware checks run separately.

- **Firmware:** build it in its own container, as CI does. It needs only Docker, not PlatformIO on your PC. When you change the firmware, build both boards, because the change has to work on both. Run the commands from your diffbot clone's root folder on the PC, not inside the dev container:

    ```console
    .docker/firmware/run.sh pio run -e teensy40
    .docker/firmware/run.sh pio run -e teensy31
    ```

    [Firmware Container](firmware-container.md) explains how to use it, how it works and how your user ID gets into it, and how to install PlatformIO on your PC instead.

- **Firmware unit tests:** run them in the same container, also from the root folder of your diffbot clone:

    ```console
    .docker/firmware/run.sh pio test -e native -e native_googletest
    ```

    PlatformIO builds the selected PC suites in [`diffbot_firmware/test`]({{ firmware_tests_src_url }}/diffbot_firmware/test) and runs them: the [Unity](firmware-unit-tests.md#which-framework-for-a-new-test) suites in the environment [`native`](firmware-unit-tests.md#how-platformio-keeps-the-suites-apart), the GoogleTest suites in `native_googletest`. These commands leave out the sketches for the Teensy that you run by hand, such as `test/encoders`. PlatformIO lists every test with its result, and a summary at the end. [Run the tests](firmware-unit-tests.md#run-the-tests) on the Firmware Unit Tests page shows how to run one test or one suite.

## This documentation site

| Workflow | File | What it does |
|:---------|:-----|:-------------|
| Documentation CI | [`.github/workflows/ci.yml`]({{ docs_repo_url }}/.github/workflows/ci.yml) | On pull requests into `main` and pushes to `main`, `build` runs the [unit tests](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io/tree/main/tests) and builds the site in [strict mode](https://www.mkdocs.org/user-guide/configuration/#strict). Any warning fails the build, including a [broken link or anchor](https://www.mkdocs.org/user-guide/configuration/#validation). The `browser` job builds the site separately and runs [`tests/browser/`](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io/tree/main/tests/browser) in headless Chromium. [Interactive Figures](interactive-figures.md#what-the-tests-check) lists the checks. On pushes to `main` only, `deploy` publishes to `gh-pages` after both jobs pass. GitHub Pages serves that branch at ros-mobile-robots.com. |
| Lint | [`.github/workflows/lint.yml`]({{ docs_repo_url }}/.github/workflows/lint.yml) | Checks the spelling with [codespell](https://github.com/codespell-project/codespell). Its settings are in [`.codespellrc`]({{ docs_repo_url }}/.codespellrc). Lint runs for pull requests into `main`. |
| PR preview | [`.github/workflows/preview.yml`]({{ docs_repo_url }}/.github/workflows/preview.yml) | Builds the site for each pull request from a branch in this repository, whichever branch it targets, and publishes the built site at `https://ros-mobile-robots.com/pr-preview/pr-<number>/`, so changes can be checked on the real site before merging. The preview is removed when the PR is closed. Pull requests from forks get no preview. |

Each build needs files from other servers: the code excerpts from GitHub, and the fonts, scripts and pictures from other hosts. Two hooks, Python files that MkDocs runs during a build, handle the downloads.

[`hooks/excerpt_store.py`]({{ docs_repo_url }}/hooks/excerpt_store.py) keeps the files of the code excerpts on disk:

- **A file at a commit:** the file's address has a full commit ID, so the file never changes. The first build that needs the file saves it in the folder `.cache/excerpts`, and later builds read it there.
- **A file at a branch or a tag:** a branch or a tag can point to another commit later, so every build downloads the file.

The hook doesn't keep the fonts, scripts and pictures. Each job on GitHub that builds the site downloads them.

Each job on GitHub runs on a fresh machine, where the folder `.cache/excerpts` doesn't exist. The jobs therefore reuse a copy of the folder from GitHub's cache:

1. **Before the build:** the action [`keep-code-excerpts`]({{ docs_repo_url }}/.github/actions/keep-code-excerpts/action.yml) looks for a saved copy. The name of a copy, its key, comes from the content of `mkdocs.yml` and the Markdown pages. When no copy has the job's key, the action takes the newest earlier copy.
2. **During the build:** MkDocs downloads the files that are missing in the copy or damaged, and all files at a branch or a tag.
3. **After the job:** when the job passed and no copy had its key, the action saves the folder under this key.

[The cache](firmware-container.md#the-cache) on the Firmware Container page shows with an example how a job finds a copy by its key.

A job for a pull request [can use a copy that a job on `main` saved](https://docs.github.com/en/actions/reference/workflows-and-actions/dependency-caching#restrictions-for-accessing-a-cache). A job on `main` never uses a copy from a pull request. GitHub [deletes a copy](https://docs.github.com/en/actions/reference/workflows-and-actions/dependency-caching#usage-limits-and-eviction-policy) that no job has used for more than 7 days, or earlier when the repository's cache is full. A build without a copy downloads all files again.

[`hooks/download_retries.py`]({{ docs_repo_url }}/hooks/download_retries.py) decides what happens when one download fails:

- **A temporary problem:** the server doesn't answer in time, the connection breaks, or the server reports an error of its own. For example, after HTTP status 503, the build waits 5 seconds and tries the same file again. If the problem continues, it waits 20 and then 60 seconds. The hook gives up on the file after the fourth try, or earlier when the server gives a date or asks for a longer wait than the next one. Then the build fails.
- **A mistake in the site:** for example, the path of a code excerpt is wrong and the server answers with HTTP status 404. The build doesn't try the file again and fails.

A stacked pull request targets a branch other than `main`. For a stacked pull request from this repository, only the preview runs automatically. The unit tests, browser tests and spelling check do not run automatically. For a stacked pull request from a fork, Documentation CI and Lint do not start automatically. PR preview skips its only job, so no preview is published. A maintainer can start Documentation CI and Lint by hand on a branch or tag of this repository. [Checks on a pull request]({{ docs_repo_url }}/AGENTS.md#checks-on-a-pull-request) lists the four cases.

On your PC, create the Python 3.12 environment in the repository root and check spelling.

```console
python3.12 -m venv venv && venv/bin/pip install -r requirements.txt codespell
venv/bin/codespell
```

Then [run the unit tests, strict build and browser tests](interactive-figures.md#run-the-tests). Discovering tests in `tests/` alone leaves out `tests/browser/`.

While you write, `venv/bin/mkdocs serve` shows the site at `http://127.0.0.1:8000` and rebuilds it when a file changes. The command runs until you stop it.
