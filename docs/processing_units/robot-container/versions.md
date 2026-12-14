# Versions and Your Own Build

The [robot container](index.md) runs the robot's software from a Docker image. This page shows how to identify the running image, update the default, choose a fixed version or build your own. To repeat a test, record the image along with the robot's other settings and software. For everyday use, see [Start, Check and Stop](usage.md).

The commands run on the Raspberry Pi, in the folder `~/diffbot/.docker/robot`, unless a step names your PC.

## Versions

A published version combines the arm64 and amd64 builds from one commit of the diffbot repository. The [default image name]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L28) identifies the registry, image and tag.

```text
ghcr.io/ros-mobile-robots/diffbot-robot:noetic
```

| Part of the name | What the part is |
|:--|:--|
| `ghcr.io` | The registry: the server that stores the image. This one is GitHub's |
| `ros-mobile-robots/diffbot-robot` | The image, in the organization ros-mobile-robots. The [package's page](https://github.com/orgs/ros-mobile-robots/packages/container/package/diffbot-robot) lists its versions |
| [`noetic`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L179-L206), after the colon | The tag, a label that selects one version |

Choose a tag according to whether you want updates or a repeatable version.

| Tag | Which version the tag chooses |
|:--|:--|
| `noetic` | The version most recently promoted to the default. Promotion means pointing this tag at a version. Once set, the tag moves only to a descendant, a commit whose history includes the current commit |
| [`noetic-<commit>`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L158-L177) | A fixed version named with the full 40 characters of the commit used for the build. A repeat run checks and reuses an existing version |

A [workflow run](image.md#how-its-tested) can cover several commits in one push. The [publisher](image.md#how-its-published) can create a fixed tag even if promotion fails. [ADR-0002](../../decisions/0002-robot-image-tags.md) explains why the robot image has both kinds of tags.

Compose selects the image from [`ROBOT_IMAGE`](setup.md#all-settings) in the shell or [`.env`](setup.md#when-compose-reads-env). Without an override, the first download gets the default. Moving `noetic` in the registry leaves the Raspberry Pi's copy and running containers unchanged. [`docker compose pull`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L2-L5) downloads an image. `docker compose up -d` starts the containers and recreates them if their image changed.

For an older clone or a change of image, [check the Raspberry Pi's Compose files](#before-you-choose-an-image) first. Then choose the version you want.

| What you want | What to do |
|:--|:--|
| Start with the downloaded default | [Start](usage.md#start) reuses the Raspberry Pi's copy |
| Get the version that `noetic` points to in the registry | [Update the default image](#update-the-default-image) |
| Run one exact version, for example to repeat a test | [Run one fixed version](#run-one-fixed-version) |
| Run code from your clone | [Build on the Raspberry Pi or transfer a build from your PC](#your-own-build) |

### Before you choose an image

Use the same checks for the default, a fixed version and your own build. The [older Compose file](usage.md#a-clone-from-before-the-published-image) ignores [`ROBOT_IMAGE`](setup.md#all-settings) even if the image you want is already on the Raspberry Pi.

1. **Update an older clone:** on the Raspberry Pi, in `~/diffbot/.docker/robot`, run `git pull` while connected. If the update fails, resolve the error before continuing. If the udev rules changed, [install the rules again](setup.md#7-stable-device-names).

2. **Check both files:** run these commands on the Raspberry Pi. The first temporarily clears the `ROBOT_IMAGE` override to test the default in [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings). The second checks the fixed local name in [`compose.build.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml). Neither command changes your saved selection or starts a container.

    ```console
    ROBOT_IMAGE= docker compose config --images
    docker compose -f compose.build.yaml config --images
    ```

    The first command lists the images for the enabled services. Every line must match `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`. The second must print `diffbot-robot:local`. If either check fails, verify that the clone tracks `noetic-devel` and has both current files before continuing.

After choosing an image, run `docker compose config --images` again in the starting shell, without the temporary `ROBOT_IMAGE=` assignment. With the lidar enabled, the name can appear twice. Every line must match the full image name you chose. If any name differs, check the shell and [`.env`](setup.md#when-compose-reads-env), then repeat the check. Continue only when all names match.

If you use the [ROS master on the PC](usage.md#the-ros-master), start the master before starting the containers.

### Update the default image

1. [Check the Compose files](#before-you-choose-an-image) on the Raspberry Pi. Remove any [`ROBOT_IMAGE`](setup.md#all-settings) setting from [`.env`](setup.md#when-compose-reads-env).

2. Clear any shell override and check the selection in the same shell.

    ```console
    unset ROBOT_IMAGE
    docker compose config --images
    ```

    Every line must match `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`.

3. Ask the registry for the default even if the Raspberry Pi has a copy. With `&&`, the shell runs `docker compose up -d` only if [`docker compose pull` succeeds]({{ robot_container_src_url }}/.docker/robot/README.md#L29-L35).

    ```console
    docker compose pull --policy always && docker compose up -d
    ```

[Check which version runs](#which-version-runs) after the start.

### Run one fixed version

Choose the fixed tag [`noetic-<commit>`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L16-L17), with `noetic-` followed by the full 40-character commit ID. The [package's page](https://github.com/orgs/ros-mobile-robots/packages/container/package/diffbot-robot) also lists tags ending in `-amd64` and `-arm64` for the individual builds. Choose the tag without either suffix so Docker can select the Raspberry Pi's build.

First [check the Compose files](#before-you-choose-an-image) on the Raspberry Pi. Copy the whole tag from the package's page. In [`.env`](setup.md#when-compose-reads-env), set [`ROBOT_IMAGE`](setup.md#all-settings) to the full name, replacing `noetic-<commit>` with that tag.

```bash title=".docker/robot/.env"
ROBOT_IMAGE=ghcr.io/ros-mobile-robots/diffbot-robot:noetic-<commit>
```

On the Raspberry Pi, run `unset ROBOT_IMAGE`, then `docker compose config --images`. Every line must match the full name in `.env`, including the commit. Only then download that version and start the containers in the same shell.

```console
docker compose pull --policy always && docker compose up -d
```

[Check which version runs](#which-version-runs). To return to the default, follow [Update the default image](#update-the-default-image), including the check after clearing both overrides. Editing `.env` alone leaves the running containers unchanged.

??? info "Even more exact: the digest"
    The combined index lists the images for both architectures. Its [digest](https://docs.docker.com/reference/cli/docker/image/pull/#pull-an-image-by-digest-immutable-identifier) is a checksum that identifies that exact index even if a tag moves.

    The [publisher](image.md#how-its-published) reuses the fixed version when the tag already exists. To record the exact index, copy the digest of the combined `noetic-<commit>` index from the package's page. In `.env`, replace the colon and tag with `@` and the digest. In this example, replace `<digest>` with the 64 hexadecimal digits after `sha256:`.

    ```bash title=".docker/robot/.env"
    ROBOT_IMAGE=ghcr.io/ros-mobile-robots/diffbot-robot@sha256:<digest>
    ```

    Repeat the shell and image checks above with the full name ending in `@sha256:<digest>` before downloading and starting. On the Raspberry Pi, `docker images --digests ghcr.io/ros-mobile-robots/diffbot-robot` lists the downloaded versions with their digests in the column `DIGEST`.

### Which version runs

The [build job]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L100-L104) records the source commit in the image's `org.opencontainers.image.revision` label. On the Raspberry Pi, this command reads the label from the running [`bringup`](setup.md#how-composeyaml-uses-the-settings) container.

```console
docker inspect --format '{{ '{{' }}index .Config.Labels "org.opencontainers.image.revision"{{ '}}' }}' $(docker compose ps -q bringup)
```

For a published image, the result is the 40-character commit of the version in use. Compare the result with the commit in the [fixed tag](#run-one-fixed-version) you selected or the version that [`noetic`](#versions) named when you pulled. A later promotion can move the registry tag while the same container keeps running. The local build commands on this page omit the label. [What to note about your own build](#what-to-note-about-your-own-build) explains how to identify those builds.

### What a version covers

An image version identifies only the image. To repeat a run, record all four parts below.

| Part | Where the part comes from | How to see the part's state |
|:--|:--|:--|
| **The Docker image:** ROS Noetic, the robot's compiled packages and the entrypoint script | The registry or your own build | Read the [published image's revision label](#which-version-runs) or record the [source of your own build](#what-to-note-about-your-own-build) |
| **Your clone, `~/diffbot`:** [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) and the udev rules | `git clone`, updated by `git pull` | [A clone's commit and its local changes](#a-clones-commit-and-its-local-changes) |
| **The settings:** the image name, devices, network and other options | Defaults, [`.env`](setup.md#when-compose-reads-env) and shell overrides | Save the [resolved Compose configuration](#what-a-test-report-needs) in the shell that started the containers |
| **The Teensy's firmware:** the program that drives the motors and reads the encoders | Your last flash, from the PC | The Teensy doesn't report the firmware's commit. Note the commit when you flash |

udev uses the copy of the rules that [step 7](setup.md#7-stable-device-names) of the setup installed, not the file in your clone. After a `git pull` that changed the rules, install them again.

### A clone's commit and its local changes

Record the Raspberry Pi's clone when starting the containers, the build computer's clone when building a local image and the PC's firmware clone when flashing the Teensy. Run these commands in the root of each clone.

```console
git rev-parse HEAD
git status --short
```

- **`git rev-parse HEAD`:** identifies the checked-out commit. Local edits leave this ID unchanged.
- **`git status --short`:** shows staged and unstaged changes and, by default, untracked files outside Git's ignore rules. Git [ignores the Pi's settings file]({{ robot_container_src_url }}/.gitignore#L60-L61), [`.env`](setup.md#when-compose-reads-env). Record the resolved settings separately.

Choose an unused path outside the clone for each run and each computer. Use distinct names for the build, startup and firmware records, even on the same computer. A patch inside the clone can become part of the [image build](#on-the-raspberry-pi). For example, on the Raspberry Pi, save tracked changes for the first run with this command.

```console
git diff --binary HEAD > ~/pi-run-1.patch
```

The patch saves the net changes to tracked files since `HEAD`. Copy any untracked inputs marked `??` separately, also outside the clone.

### What a test report needs

A test report, for example for the robot test in [diffbot#109](https://github.com/ros-mobile-robots/diffbot/issues/109), needs four notes so that someone else can repeat the test. Run the Raspberry Pi commands in `~/diffbot/.docker/robot`.

1. **The image:** for a published image, record the commit from the [running container's revision label](#which-version-runs). The local build commands omit that label. For [your own build](#what-to-note-about-your-own-build), record the source commit and local changes on the build computer at build time, even if you transfer the image to the Raspberry Pi.

2. **The Raspberry Pi's clone:** record the commit and local changes when you start the containers. They identify [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) and the udev rules if the installed copy matches the clone ([What a version covers](#what-a-version-covers)). These commands check the Pi's clone in `~/diffbot`.

    ```console
    git -C ~/diffbot rev-parse HEAD
    git -C ~/diffbot status --short
    ```

    [Save the changes](#a-clones-commit-and-its-local-changes) outside the clone with a new filename for this run, for example `~/pi-run-1.patch`.

3. **The settings:** save the configuration that Compose resolved from `compose.yaml`, the defaults, [`.env`](setup.md#when-compose-reads-env) and shell overrides. On the Raspberry Pi, use the same shell immediately after startup, before changing any settings. Choose an unused path alongside the patch, as in this example.

    ```console
    docker compose config > ~/pi-run-1-settings.yaml
    ```

4. **The firmware:** when you flash a Teensy, record the board model and the commit of the firmware clone on your PC. The Teensy can't report the commit later. Run the same two Git checks in the clone you flash from and save any changes separately, for example in `~/firmware-run-1.patch`.

## Your own build

Build your own image to run changed packages or to use the robot when the published image is unavailable. [Record the source](#what-to-note-about-your-own-build) on the computer that builds the image.

The image has to be built for arm64, the Raspberry Pi's processor architecture. There are two places to build the image:

| Where | How the image is built for arm64 | What is known |
|:--|:--|:--|
| [On the Raspberry Pi](#on-the-raspberry-pi) | Natively. The Raspberry Pi is an arm64 computer | Remo's Raspberry Pi 4 B built the image in 14 min 20 s, at the diffbot repository's commit `3541965` ([the bench record](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204)). The build command on this page, with the file [`compose.build.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml), hasn't run on a Raspberry Pi yet |
| [On your PC](#on-your-pc-for-the-raspberry-pi) | Natively on arm64 or with the QEMU emulator on amd64 | Not tested yet. The build time isn't measured |

### On the Raspberry Pi

First [check the Compose files](#before-you-choose-an-image). [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) only runs the robot. The [service in `compose.build.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L11-L17) defines the build and fixes the image name.

```yaml title="compose.build.yaml" linenums="11"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/compose.build.yaml:11:17"
```

- **[`robot-image`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L12) (line 12):** the service's name. The build has a service of its own, apart from `bringup` and `lidar` in `compose.yaml`.
- **[`image`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L13) (line 13):** this build file always tags the result `diffbot-robot:local`. [`ROBOT_IMAGE`](setup.md#all-settings) selects what to run and has no effect on that build tag.
- **[`build`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L14-L17) (lines 14–17):** tells Compose how to build the image, from the [Dockerfile](image.md#how-the-image-is-built) in [`.docker/robot`]({{ robot_container_src_url }}/.docker/robot). The repository root is the [build context]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L16), the folder Docker can copy from. Docker excludes paths listed in [`.dockerignore`]({{ robot_container_src_url }}/.dockerignore#L1-L8).

Run the build on the Raspberry Pi. The `-f` option selects the build file alone.

```console
docker compose -f compose.build.yaml build
```

The first build fetches missing base images and compiles the selected packages. Later builds can reuse steps whose inputs stayed the same. After a successful build, continue with [Start your own build](#start-your-own-build). For offline preparation or download recovery, complete only steps 1 and 2.

### On your PC, for the Raspberry Pi

!!! warning "Not tested yet"
    These PC build and transfer steps haven't been tested with the robot's Docker image. The build time hasn't been measured. [CI](image.md#how-its-tested) builds and tests the arm64 image natively on GitHub's arm64 runner. Setting up the builder may require a privileged container or an emulator registered on the PC. Use a computer where that is allowed.

[Check the Compose files](#before-you-choose-an-image) on the Raspberry Pi before building on your PC. On an arm64 PC, build natively. On an amd64 PC, [QEMU](https://docs.docker.com/build/building/multi-platform/#qemu) runs the arm64 build tools, including the compiler. Emulation lets you use the same [Dockerfile](image.md#how-the-image-is-built) but can take much longer than a native build.

Docker's [build strategies](https://docs.docker.com/build/building/multi-platform/#strategies) also include [cross-compilation](https://docs.docker.com/build/building/multi-platform/#cross-compilation). That approach would need a separate stage with a compiler running on the PC's architecture and targeting arm64. The robot's Dockerfile runs apt, rosdep and [catkin](../ros-setup.md#build-tool-catkin_tools) inside the arm64 image.

1. **Check the builder:** on your PC, list the builders and their platforms. The `*` marks the selected builder.

    ```console
    docker buildx ls
    ```

    Before proceeding, check that the selected builder lists `linux/arm64`. If support is missing on an amd64 Linux PC, Docker's guide describes two options.

    - **A builder with the [`docker-container`](https://github.com/docker/buildx/blob/v0.30.1/docs/reference/buildx_create.md#docker-container-driver) driver:** the driver uses a [privileged](https://github.com/docker/buildx/blob/v0.30.1/driver/docker-container/driver.go) [BuildKit](https://github.com/moby/buildkit/blob/v0.26.1/docs/multi-platform.md) container that can persist after the build. A [custom builder](https://docs.docker.com/build/building/multi-platform/#custom-builder) can provide the emulator. [Docker's driver guide](https://docs.docker.com/build/builders/drivers/docker-container/) describes how to manage the builder.
    - **QEMU registered on the PC:** the guide registers the emulator with the PC's kernel, through a privileged container ([the guide's section on QEMU](https://docs.docker.com/build/building/multi-platform/#qemu)).

2. **Build the image for arm64:** this command builds the image from the files of your clone. Run the command on your PC, in the root folder of your clone of the diffbot repository:

    ```console
    docker buildx build --platform linux/arm64 -f .docker/robot/Dockerfile -t diffbot-robot:local --load .
    ```

    `--platform linux/arm64` names the processor architecture to build for. `--load` imports the resulting image into the PC's Docker image store.

3. **Copy the image to the Raspberry Pi:** this command sends the image over SSH. Run the command on your PC, with the Raspberry Pi's user name and address:

    ```console
    docker save diffbot-robot:local | gzip | ssh <user>@<robot-ip> docker load
    ```

    `docker save` writes the image as an archive, `gzip` compresses the archive, `ssh` sends the archive to the Raspberry Pi, and `docker load` reads the archive into the Raspberry Pi's Docker.

4. **Check which image Compose will start:** after `docker load` succeeds, continue with [Start your own build](#start-your-own-build) on the Raspberry Pi. Repeat the name check after each transfer. For offline preparation or download recovery, complete only steps 1 and 2.

### Start your own build

Use these steps after every build or transfer. Run the commands in `~/diffbot/.docker/robot` on the Raspberry Pi with the [current Compose files](#before-you-choose-an-image).

1. Set [`ROBOT_IMAGE`](setup.md#all-settings) in [`.env`](setup.md#when-compose-reads-env) to the name of the local image.

    ```bash title=".docker/robot/.env"
    ROBOT_IMAGE=diffbot-robot:local
    ```

2. Clear any shell override and check the image name in the shell you will use to start the containers.

    ```console
    unset ROBOT_IMAGE
    docker compose config --images
    ```

    Every line must match `diffbot-robot:local`. If you're [preparing for an offline start](usage.md#without-any-pc) or [recovering from a failed download](troubleshooting.md#start-a-local-build), return to those instructions now.

3. Once the name matches, start the containers. The `--pull never` option prevents a registry download. With the wrong name selected, Compose could still start another cached image.

    ```console
    docker compose up -d --pull never
    ```

Check the [container status](usage.md#1-the-containers-run). To return to the published version, [update the default image](#update-the-default-image).

### What to note about your own build

Your own build has no commit written into the image. So note where the build comes from, at the time of the build and on the computer that builds: the commit and the local changes of the clone that you build from. [A clone's commit and its local changes](#a-clones-commit-and-its-local-changes) has the commands.
