# Image and Tests

The [robot container](index.md) runs ROS Noetic and the robot's packages on the Raspberry Pi. Continuous integration ([CI](../../development/ci.md)) builds images for arm64 and amd64 and tests both without hardware. By default, the Raspberry Pi downloads the arm64 image from GitHub's registry if the image is missing. Passing these checks alone can't tell you whether the wheels turn or the lidar sends scans.

If you're changing the image, start with [the build](#how-the-image-is-built) and [what takes space](#what-takes-the-space). Follow [the tests](#how-its-tested) to see what must pass before [publication](#how-its-published).

## How the image is built

The [`Dockerfile`]({{ robot_container_src_url }}/.docker/robot/Dockerfile) in the diffbot repository first collects the packages' [`package.xml`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L21-L28) files. The final stage starts from the official [`ros:noetic-ros-base`](https://hub.docker.com/_/ros) image and adds the robot's packages in three steps.

1. **Fetch the sources:** [vcstool](../../packages/packages-setup.md#source-dependencies) fetches the repositories in [`remo_robot.repos`]({{ robot_container_src_url }}/remo_robot.repos) for Remo's URDF model [`remo_description`](../../packages/remo_description.md) and the lidar driver [`rplidar_ros`](https://github.com/ros-mobile-robots/rplidar_ros/tree/0c474e311f925f81ffba97313745f80a2de02e68).
2. **Install dependencies:** [rosdep]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L72-L81) installs Ubuntu and ROS packages from the dependencies declared in the selected packages' `package.xml` files.
3. **Build the robot packages:** [catkin](../ros-setup.md#build-tool-catkin_tools) compiles the selected packages in [`/home/ros/catkin_ws`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L68).

A [catkin workspace](https://wiki.ros.org/catkin/workspaces) groups ROS packages so catkin can build them together. In the robot image, the workspace's [`src` directory](setup.md#6-the-diffbot-repository) holds all three repositories. The dev container on your PC has its own workspace.

The build lists the packages it needs because [`diffbot_bringup`]({{ robot_container_src_url }}/diffbot_bringup/package.xml#L51-L52) declares only one runtime dependency, [`teleop_twist_keyboard`](usage.md#with-the-keyboard). Its launch files also start programs from other packages, such as [`diffbot_base`](../../packages/diffbot_base/index.md). Listing those packages lets rosdep read their dependencies too.

The Dockerfile lists the build targets in [`PACKAGES`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L60). [`DIFFBOT_PACKAGES`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L60-L61) gives the [smoke test](#the-smoke-test) the same list.

```dockerfile title="Dockerfile" linenums="60"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/Dockerfile:60:61"
```

[`COPY`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L86) also copies the sources of the Gazebo, navigation and SLAM packages into the workspace. Those packages run on the PC. In the [copy and build commands in the Dockerfile]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L83-L89), `catkin build` selects the targets in `PACKAGES`.

```dockerfile title="Dockerfile" linenums="83"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/Dockerfile:83:89"
```

The container runs as the user [`ros` with user ID (UID) 1000]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L49-L56). The image also sets [`PYTHONUNBUFFERED`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L93) and [`ROSCONSOLE_STDOUT_LINE_BUFFERED`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L94). These settings reduce buffering delays in the Python and ROS console output you see in `docker compose logs`.

### The same inputs for both builds

The two [CI builds](#how-its-tested) use the same references for the base images, the lidar driver and Remo's URDF model. The references select the following inputs.

| Input | How the build names it | Where |
|:--|:--|:--|
| [`ubuntu:20.04`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L24) and [`ros:noetic-ros-base`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L31) | A tag and the digest of each image index. A digest is a checksum that identifies the exact index even if the tag moves | The [Dockerfile](#how-the-image-is-built)'s two [`FROM`](https://github.com/moby/buildkit/blob/v0.26.1/frontend/dockerfile/docs/reference.md#from) lines |
| The lidar driver [`rplidar_ros`]({{ robot_container_src_url }}/remo_robot.repos#L2-L9) | By one commit of its branch `noetic-devel`. A commit names exactly one state of the code | [`remo_robot.repos`]({{ robot_container_src_url }}/remo_robot.repos) |
| Remo's URDF model [`remo_description`]({{ robot_container_src_url }}/remo_robot.repos#L14-L21) | By the release tag `2.5.0`. The tag names a commit without specifying a checksum of the content | `remo_robot.repos` |

In the [first stage]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L21-L24), the digest after `@` pins the Ubuntu index for the stage that collects the package manifests.

```dockerfile title="Dockerfile" linenums="21"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/Dockerfile:21:24"
```

The [second `FROM` line]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L30-L31) pins the ROS image index for the final stage.

```dockerfile title="Dockerfile" linenums="30"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/Dockerfile:30:31"
```

Each index lists images by platform. Docker selects the image for the build's target platform, so arm64 and amd64 start from different images in the same index. The target can differ from the build computer's platform, as in [an arm64 build on an amd64 PC](versions.md#on-your-pc-for-the-raspberry-pi).

In [`remo_robot.repos`]({{ robot_container_src_url }}/remo_robot.repos#L1-L21), look at the two `version` fields that [vcstool](../../packages/packages-setup.md#source-dependencies) uses for the driver and the URDF model.

```yaml title="remo_robot.repos" linenums="1"
--8<-- "{{ robot_container_src_raw }}/remo_robot.repos:1:21"
```

One more input isn't fixed at all: the Ubuntu and ROS packages that apt and [rosdep](#how-the-image-is-built) install during the build. They come from the package servers at the time of the build, so two builds at different times can get different package versions.

## What takes the space

The [base image and build tools]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L30-L47), installed dependencies and [built workspace]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L83-L89) all take space. For example, the robot description packages [declare RViz as a dependency](index.md#limitations-and-planned-work), so [rosdep](#how-the-image-is-built) brings in RViz and its graphics libraries even on a robot without a screen.

The size of a download and the space used on disk measure different things. Docker's [containerd image store](https://docs.docker.com/engine/storage/containerd/#disk-space-usage) keeps compressed layers as well as the unpacked files.

## How it's tested

The [`robot_container.yml` workflow]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L14-L45) checks pull requests that touch the listed paths, including the workflow itself, the image files and selected packages. The same path filter applies to pushes, which must also target `noetic-devel`. Maintainers can start a run by hand.

GitHub provides a computer called a runner for each job. Trace the checks on each runner down to the smoke test. Then follow the two possible outcomes. A pull request ends with the test result. Only an eligible push or manual run can hand the images to the [publish job](#how-its-published).

<figure markdown>

```mermaid
graph TB
  subgraph BUILD [Job build, once per architecture]
    PRE[Checks before the build:<br/>settings, local build name,<br/>publish script]
    IMG[Build the image]
    SMOKE[Smoke test, directly<br/>and through Compose]
    PRE --> IMG
    IMG --> SMOKE
  end
  PR[Pull request:<br/>test result only]
  SAVE[Push or manual run<br/>on noetic-devel:<br/>save tested image]
  PUB[Publish job:<br/>use both archives]
  SMOKE --> PR
  SMOKE --> SAVE
  SAVE --> PUB
```

<figcaption>Robot image checks and publication</figcaption>
</figure>

The [`build` job]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L62-L145) runs once per architecture, so each runner builds for its own processor without emulation. The [workflow matrix]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L62-L72) pairs each runner with its architecture.

```yaml title="robot_container.yml" linenums="62"
--8<-- "{{ robot_container_src_raw }}/.github/workflows/robot_container.yml:62:72"
```

### The settings template

The first check asks whether a fresh copy of the settings template gives Compose a valid configuration. Trace both files to the result in the figure.

<figure markdown>

```mermaid
graph TB
  ENV[env.example] --> CHECK[Compose config]
  FILE[compose.yaml] --> CHECK
  CHECK --> PASS[Exit status 0]
```

<figcaption>Settings template validation</figcaption>
</figure>

1. The runner checks out the repository and supplies [`env.example`]({{ robot_container_src_url }}/.docker/robot/env.example) as the settings file for [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings).
2. Compose resolves the settings and validates the configuration. [`config --quiet`]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L77) suppresses the configuration output. The [template check in `robot_container.yml`]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L73-L77) requires exit status 0. No container starts and the check makes no assertion about the selected image name.

```yaml title="robot_container.yml" linenums="73"
--8<-- "{{ robot_container_src_raw }}/.github/workflows/robot_container.yml:73:77"
```

### The name of a local build

A local build needs its own name so that a later start can't mistake that image for a published one. The check tries four file combinations. Trace the run file alone and the three combinations that include the build file to their expected lists of image names.

<figure markdown>

```mermaid
graph TB
  RUN[Run file alone] --> NONE[No build names]
  BUILD[Build file alone<br/>or with run file<br/>in either order] --> LOCAL[Only<br/>diffbot-robot:local]
```

<figcaption>Expected local build names</figcaption>
</figure>

1. The runner sets [`ROBOT_IMAGE`](setup.md#all-settings) to the published default and enables every profile, including the lidar. The inputs are [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) for running the robot and [`compose.build.yaml`](versions.md#on-the-raspberry-pi) for building the image.
2. [`built_images`]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L88-L91) asks Compose for the resolved configuration as JSON, a text format for structured data. [`jq`](https://jqlang.org/manual/v1.7/) is a command-line tool that filters JSON. Here the filter selects services with a `build` section, collects each service's `image` and any `build.tags`, then removes duplicates.
3. The [local build check]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L83-L95) compares the lists exactly. The run file by itself must yield an empty list, `[]`. Each combination that includes the build file must yield just `["diffbot-robot:local"]`. The check reads the build plan without building the image.

```yaml title="robot_container.yml" linenums="83"
--8<-- "{{ robot_container_src_raw }}/.github/workflows/robot_container.yml:83:95"
```

### The publish script's tests

The [workflow]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L96-L99) runs [`test_publish_image.sh`]({{ robot_container_src_url }}/.docker/robot/test_publish_image.sh) before building the image. The publisher [`publish_image.sh`](#what-the-script-asks-the-registry-first) uses [`skopeo`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L21-L23) to inspect images and copy them to the registry. In the tests, [a stand-in for `skopeo`]({{ robot_container_src_url }}/.docker/robot/test_publish_image.sh#L52-L127) and [one for `docker`]({{ robot_container_src_url }}/.docker/robot/test_publish_image.sh#L130-L161) simulate reads and record attempted writes. The [test runner]({{ robot_container_src_url }}/.docker/robot/test_publish_image.sh#L169-L199) compares the exact exit code and ordered list of writes. These checks use no images or live registry.

The tests simulate lookups of the fixed tag and [`noetic`](versions.md#versions). The index lists the images for both architectures. Its digest identifies that exact index.

The [list of cases]({{ robot_container_src_url }}/.docker/robot/test_publish_image.sh#L281-L296) sets the order of the tests. The [`denied` response]({{ robot_container_src_url }}/.docker/robot/test_publish_image.sh#L87-L101) simulates a token request returning 403. The [first publication exception](#the-first-publication) explains when the script may write the `first-publication` tag. The walkthrough of individual cases is pending until the site pins the merged publisher.

??? info "Expected writes and results in test order"
    | Simulated response | Expected writes | Expected result |
    |:--|:--|:--|
    | *manifest unknown* for both the fixed tag and `noetic` | Both images, the fixed version and `noetic` | The script succeeds |
    | A login helper that isn't installed | None | The script fails |
    | The token service answers 404 | None | The script fails |
    | A 404 page without the registry's error code | None | The script fails |
    | The registry can't be reached | None | The script fails |
    | The login file can't be read, in a first publication | None | The script fails |
    | The token service answers 403 | None | The script fails |
    | The repository is unknown | None | The script fails |
    | The token service keeps answering 403 in a first publication | Only `first-publication` | The script fails |
    | The repository stays unknown in a first publication | Only `first-publication` | The script fails |
    | The version is missing and the token request for `noetic` returns 403 in a first publication | None | The script fails |
    | The fixed tag and `noetic` have the same commit and index digest | None | The script succeeds |
    | Both tags exist, but the arm64 image comes from another commit | None | The script fails |
    | Both tags name the same commit, but their index digests differ | None | The script fails |

To run the [publisher tests]({{ robot_container_src_url }}/.docker/robot/test_publish_image.sh#L2-L14) on your PC, install [`jq`](https://jqlang.org/manual/v1.7/) and run this command from the root of your diffbot clone.

```console
.docker/robot/test_publish_image.sh
```

The [result summary]({{ robot_container_src_url }}/.docker/robot/test_publish_image.sh#L298-L311) follows one `ok` or `FAILED` line per test. A successful run at this revision ends with the following count.

```text
14 tests, 0 failed
```

### The smoke test

A smoke test checks that the image can start the robot software. Trace the same six steps for both runs. The Compose run also checks the host folder for logs.

<figure markdown>

```mermaid
graph TB
  RUN[Direct run] --> PKG[Step 1<br/>Find packages]
  COMPOSE[Compose run] --> PKG
  PKG --> EXE[Step 2<br/>Find executables]
  EXE --> URDF[Step 3<br/>Expand both URDF models]
  URDF --> MASTER[Step 4<br/>Probe the ROS master]
  MASTER --> NODES[Step 5<br/>List launch file nodes]
  NODES --> REMO[Step 6<br/>Start Remo's bringup]
```

<figcaption>Smoke test in both containers</figcaption>
</figure>

The runner builds the image from the [Dockerfile](#how-the-image-is-built) and labels the image with the source commit. The [direct run in `robot_container.yml`]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L100-L109) mounts [`smoke_test.sh`]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh) read-only and runs the script with Bash.

```yaml title="robot_container.yml" linenums="100"
--8<-- "{{ robot_container_src_raw }}/.github/workflows/robot_container.yml:100:109"
```

For the second run, the runner selects the freshly built image with [`ROBOT_IMAGE`](setup.md#all-settings) and `--pull never`. The [Compose run]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L114-L124) uses the mounts and groups of the [`bringup` service](setup.md#how-composeyaml-uses-the-settings). A writable temporary folder supplies `ROBOT_DATA` and `/dev/null` stands in for the Teensy. After the script succeeds, `ls` must succeed on `$ROBOT_DATA/log`. The check doesn't inspect the contents of any log file.

```yaml title="robot_container.yml" linenums="114"
--8<-- "{{ robot_container_src_raw }}/.github/workflows/robot_container.yml:114:124"
```

In both runs the [entrypoint]({{ robot_container_src_url }}/.docker/robot/entrypoint.sh#L11-L17) loads ROS and the workspace before starting the script. Neither run starts the lidar driver or tests the physical robot. See [the robot container's status](index.md) for what ran on Remo.

#### 1. Find the packages

The [package check in `smoke_test.sh`]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L10-L15) starts with [`DIFFBOT_PACKAGES`](#how-the-image-is-built) and adds [`rosserial_python`]({{ robot_container_src_url }}/diffbot_bringup/launch/minimal.launch#L20-L22) and [`teleop_twist_keyboard`](usage.md#with-the-keyboard). Each `rospack find` must succeed. The shell options make an unhandled failure stop the test, including a failure in a pipeline.

```bash title="smoke_test.sh" linenums="10"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/smoke_test.sh:10:15"
```

#### 2. Find the executables

The [program check]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L17-L23) uses three package and executable pairs. For [`diffbot_base`](../../packages/diffbot_base/index.md), [`rplidarNode`]({{ robot_container_src_url }}/diffbot_bringup/launch/rplidar.launch#L4) and [`serial_node.py`]({{ robot_container_src_url }}/diffbot_bringup/launch/minimal.launch#L20-L22), `catkin_find` returns the first matching path for each pair. `test -x` checks execute permission on that path. This step doesn't run the programs.

```bash title="smoke_test.sh" linenums="17"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/smoke_test.sh:17:23"
```

#### 3. Expand both URDF models

[xacro](../../diffbot_gazebo.md#troubleshooting) expands reusable parts of a robot description into a URDF file. The [model check]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L25-L29) runs xacro first for Remo, then for DiffBot. Both expansions must succeed. The script writes each URDF to `/tmp` and prints the number of lines containing `<link` followed by a space. The count is for information only.

```bash title="smoke_test.sh" linenums="25"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/smoke_test.sh:25:29"
```

#### 4. Probe the ROS master

The [master check]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L31-L34) starts [`roscore`](usage.md#the-ros-master) in the background. The loop tries to read [`/rosdistro`]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L33) up to 30 times, sleeping for 1 s after each failed attempt. Even if the loop succeeds, the separate `rosparam get` after the loop must succeed. The script doesn't compare the value with a distribution name.

```bash title="smoke_test.sh" linenums="31"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/smoke_test.sh:31:34"
```

#### 5. List the nodes in the launch files

In the [launch file check]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L36-L43), `roslaunch --nodes` must parse [`bringup.launch`](../../packages/imu/robot_localization.md#on-the-real-robot) for Remo and DiffBot. For [`lidar.launch`]({{ robot_container_src_url }}/diffbot_bringup/launch/lidar.launch), the output must contain a line equal to [`/diffbot/rplidarNode`]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L43). Listing a node starts no driver and produces no scans.

```bash title="smoke_test.sh" linenums="36"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/smoke_test.sh:36:43"
```

#### 6. Start Remo's bringup

The [bringup check]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L45-L56) starts [`bringup.launch`](../../packages/imu/robot_localization.md#on-the-real-robot) in the background with `model:=remo`, using the master from step 4. The script calls [`/diffbot/controller_manager/list_controllers`]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L51) up to 60 times. After each attempt without exactly two lines containing `state: "running"`, the script sleeps for 1 s. The calls take time too, so the attempt count gives no fixed time limit.

```bash title="smoke_test.sh" linenums="45"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/smoke_test.sh:45:56"
```

The variable [`running`]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L49-L52) counts matching lines in one reply. The script never compares controller names. If the count fails to reach exactly two, the script prints `/tmp/bringup.log` and exits with status 1.

In the [final checks]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L57-L61), the topic list must contain a line equal to [`/diffbot/mobile_base_controller/odom`]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L57). The value of [`/diffbot/robot_description`]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L58) must contain at least one `<link` followed by a space. Those checks neither read an odometry message nor identify the URDF model. The script then signals the two background jobs to stop and prints `Smoke test passed`.

```bash title="smoke_test.sh" linenums="57"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/smoke_test.sh:57:61"
```

### Run the smoke test on your PC

From the root of your diffbot clone on your PC, [build the image]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L9-L10) and run the [direct smoke test]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L7-L9).

```console
docker build -f .docker/robot/Dockerfile -t diffbot-robot:noetic . &&
  docker run --rm -v "$PWD/.docker/robot/smoke_test.sh:/smoke_test.sh:ro" diffbot-robot:noetic bash /smoke_test.sh
```

`&&` starts the test only after a successful build. Look for [`Smoke test passed`]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L61) at the end. This command leaves the Compose run and its log folder check to CI.

## How it's published

A pull request ends with the test result. The [`if` conditions]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L152-L155) allow publication only for a push or manual run on `noetic-devel` in `ros-mobile-robots/diffbot`. A push can contain several commits. The [workflow triggers](#how-its-tested) select pushes by file path.

On an eligible run, each [`build` job]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L62-L145) saves its tested image in a file named [`robot-image.tar.gz`]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L131). GitHub stores each uploaded archive as a named artifact. In the [save and upload steps]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L125-L145), `matrix.arch` gives the artifacts distinct names, `robot-image-arm64` and `robot-image-amd64`.

```yaml title="robot_container.yml" linenums="125"
--8<-- "{{ robot_container_src_raw }}/.github/workflows/robot_container.yml:125:145"
```

The [`publish` job]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L150-L184) starts only if both builds pass. The job downloads the two archives into separate directories and runs the publisher. In the [job definition]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L147-L184), look for `needs: build` and the steps that download the archives and call the publisher.

```yaml title="robot_container.yml" linenums="147"
--8<-- "{{ robot_container_src_raw }}/.github/workflows/robot_container.yml:147:184"
```

These job settings control who can publish, when a publication can run and which code runs with write access.

- **[`permissions`]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L157-L159):** only this job may write packages.
- **[`concurrency`]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L162-L164):** one publication runs at a time.
- **[`uses`]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L167-L174):** each action is pinned to a full commit ID so moving a release tag can't change the code in the job with write access.
- **The last step:** the job passes the image name, the commit ID and the parent directory of both downloaded artifacts to [`publish_image.sh`](#what-the-script-asks-the-registry-first). Each artifact contains a file named `robot-image.tar.gz`. The job runs no code from the images.

The publisher [creates or reuses the fixed version]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L158-L177). If the registry reports the [fixed tag](versions.md#run-one-fixed-version) missing, the publisher [checks each archive's platform and commit]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L127-L135), copies both images and combines them in one index. A rerun follows the same steps if the tag is still missing. If the tag exists, the publisher checks and reuses the index. The fixed tag can exist even if promotion fails.

[Promotion]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L179-L206) points [`noetic`](versions.md#versions) at that index if the default is missing or the new commit descends from the current one. For the same commit, the digests must match. A run for an ancestor of the current default leaves the default unchanged. Unrelated histories fail the job.

### What the script asks the registry first

Before writing either the [fixed tag or `noetic`](versions.md#versions), [`publish_image.sh`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L137-L138) checks both names. For each name, the function [`state`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L53-L84) runs [`skopeo inspect --raw`](https://github.com/containers/skopeo) to request the manifest, the description of the image.

| Result | What the function checks |
|:--|:--|
| `present` | The command exits with status 0. The function discards the manifest and needs no matching text |
| `missing` | The command fails and the error contains the request for this tag and repository followed by `manifest unknown` |
| `unreadable` | After three attempts the final error matches one of the refusal messages below |
| No result | After three attempts the last error matches none of those messages. The function prints the error and exits with status 1 |

A `present` or `missing` result ends the search immediately. Otherwise the script sleeps for 15 s before each retry. In the [function body]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L53-L84), compare the first three entries of [`refusals`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L57-L62) with the fourth. Only the first three include [`manifest_request`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L56), which names the tag and repository.

```bash title="publish_image.sh" linenums="53"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/publish_image.sh:53:84"
```

The three manifest refusals are `denied`, `unauthorized` and `name unknown`. The fourth match, `Requesting bearer token: invalid status code from registry 403 (Forbidden)`, needs neither a tag nor a repository. A token request returning 404 and a missing credential helper can both produce [*not found*]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L38-L42). Neither error makes the tag free.

The [script's decision]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L137-L156) depends on both results. Only two readable answers, each `present` or `missing`, let the script proceed to the version checks. An `unreadable` answer stops a normal publication. A manual [first publication](#the-first-publication) has one exception.

### The first publication

When a package doesn't exist, the registry may refuse both reads. A maintainer can start the workflow by hand with [**First publication**]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L38-L45) selected. Only when both answers are `unreadable` does the [first publication branch]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L140-L156) check the amd64 archive and copy its image under the tag `first-publication`. The script reads both names again. If either lookup remains `unreadable` or exits without a result, the `first-publication` tag can remain, but the script writes neither the fixed version nor [`noetic`](versions.md#versions).

The [diffbot workflow overview in Testing and CI](../../development/ci.md#diffbot) lists the robot image checks alongside the other workflows.
