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

2. **Check both files:** run these commands on the Raspberry Pi. The empty `ROBOT_IMAGE` tests the default in [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) for just the first command. The second checks [`compose.build.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml). Neither command starts a container.

    ```console
    ROBOT_IMAGE= docker compose config --images
    docker compose -f compose.build.yaml config --images
    ```

    The first command lists the images for the enabled services. Every line must match `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`. The second must print `diffbot-robot:local`. If either check fails, verify that the clone tracks `noetic-devel` and has both current files before continuing.

After setting or clearing the override for your chosen image, run `docker compose config --images` in the shell that will start the containers. With the lidar enabled, the name can appear twice. Every line must match the full image name you chose. If any name differs, check the shell and [`.env`](setup.md#when-compose-reads-env), then repeat the check. Continue only when all names match.

If you use the [ROS master on the PC](usage.md#the-ros-master), start the master before starting the containers.

### Update the default image

1. [Check the Compose files](#before-you-choose-an-image) on the Raspberry Pi. Remove any [`ROBOT_IMAGE`](setup.md#all-settings) setting from [`.env`](setup.md#when-compose-reads-env).

2. Clear any shell override and check the selection in the same shell.

    ```console
    unset ROBOT_IMAGE
    docker compose config --images
    ```

    Every line must match `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`.

3. Ask the registry for the default even if the Raspberry Pi has a copy. With `&&`, Compose starts the containers only if the [download succeeds]({{ robot_container_src_url }}/.docker/robot/README.md#L29-L35).

    ```console
    docker compose pull --policy always && docker compose up -d
    ```

[Check which version runs](#which-version-runs) after the start.

### Run one fixed version

Each published version has a fixed tag, [`noetic-<commit>`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L16-L17), with the full commit ID. The [package's page](https://github.com/orgs/ros-mobile-robots/packages/container/package/diffbot-robot) lists these tags. The page also lists two tags per version that end in `-amd64` and `-arm64`. They are the version's two builds, one per processor architecture. Use the tag without such an ending: Docker then picks the build for the Raspberry Pi by itself.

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
    A digest is a checksum of a Docker image's content: `sha256:` followed by 64 characters. If one byte of the image changes, the digest changes. So a digest names exactly one content, whatever names point to it ([Docker's reference on pulling by digest](https://docs.docker.com/reference/cli/docker/image/pull/#pull-an-image-by-digest-immutable-identifier)).

    `noetic-<commit>` is enough to stay on one version, because a published version is never replaced ([How it's published](image.md#how-its-published)). The digest is for a record that has to be exact. The package's page shows the digest of each version. In `.env`, `@` and the digest replace `:` and the tag:

    ```bash title=".docker/robot/.env"
    ROBOT_IMAGE=ghcr.io/ros-mobile-robots/diffbot-robot@sha256:<digest>
    ```

    Use the digest of the combined `noetic-<commit>` index from the package's page. Repeat the shell and image checks above with the full name ending in `@sha256:<digest>` before downloading and starting. On the Raspberry Pi, `docker images --digests ghcr.io/ros-mobile-robots/diffbot-robot` lists the downloaded versions with their digests in the column `DIGEST`.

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

Record the state of each clone you use. The Raspberry Pi's clone supplies [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings). The PC's clone supplies the firmware. For a local image, also check the clone on the computer that builds the image. Run these commands in each clone.

```console
git rev-parse HEAD
git status --short
```

- **`git rev-parse HEAD`:** prints the commit that the clone is at. The command prints the same commit after you changed a file without committing the change.
- **`git status --short`:** lists the files that differ from that commit. No output means that no file that Git tracks differs from the commit. Git ignores [`.env`](setup.md#when-compose-reads-env), your settings, on purpose. The test report records them on their own.

If `git status --short` lists files, keep the changes with your notes. This command writes them to a file:

```console
git diff --binary HEAD > local-changes.patch
```

The file doesn't hold new files that Git doesn't track yet. `git status --short` marks them with `??`. Keep a copy of each of them too. The simple way around all this is to commit your changes first.

### What a test report needs

A test report, for example for the robot test in [diffbot#109](https://github.com/ros-mobile-robots/diffbot/issues/109), needs four notes so that someone else can repeat the test. Run the Raspberry Pi commands in `~/diffbot/.docker/robot`.

1. **The image:** for a published image, record the commit from the [running container's revision label](#which-version-runs). The local build commands omit that label. For [your own build](#what-to-note-about-your-own-build), record the source commit and local changes on the build computer at build time, even if you transfer the image to the Raspberry Pi.

2. **The clone's commit and local changes:** they say which [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) was used. The same holds for the udev rules, if the installed rules are the clone's ([What a version covers](#what-a-version-covers)). These commands print the commit and list the changed files of the clone in `~/diffbot`:

    ```console
    git -C ~/diffbot rev-parse HEAD
    git -C ~/diffbot status --short
    ```

    If the second command lists files, save the changes with the report, as [A clone's commit and its local changes](#a-clones-commit-and-its-local-changes) shows.

3. **The settings:** save the configuration that Compose resolved from `compose.yaml`, the defaults, [`.env`](setup.md#when-compose-reads-env) and shell overrides. Run this command on the Raspberry Pi immediately after the start, in the same shell and before changing any settings.

    ```console
    docker compose config > ~/robot-settings.yaml
    ```

4. **The firmware's commit and local changes:** they say which firmware the Teensy runs. The Teensy can't report them later, so note them when you flash. Run the two commands of [A clone's commit and its local changes](#a-clones-commit-and-its-local-changes) on your PC, in the clone that you flash from, and save the changes if there are any.

## Your own build

Build your own image to run changed packages or to use the robot when the published image is unavailable. [Record the source](#what-to-note-about-your-own-build) on the computer that builds the image.

The image has to be built for arm64, the Raspberry Pi's processor architecture. There are two places to build the image:

| Where | How the image is built for arm64 | What is known |
|:--|:--|:--|
| [On the Raspberry Pi](#on-the-raspberry-pi) | Natively. The Raspberry Pi is an arm64 computer | Remo's Raspberry Pi 4 B built the image in 14 min 20 s, at the diffbot repository's commit `3541965` ([the bench record](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204)). The build command on this page, with the file [`compose.build.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml), hasn't run on a Raspberry Pi yet |
| [On your PC](#on-your-pc-for-the-raspberry-pi) | Under emulation, on a PC with an amd64 processor. The emulator QEMU runs the arm64 programs of the build on that processor | Not tested yet. The build time isn't measured |

### On the Raspberry Pi

First [check the Compose files](#before-you-choose-an-image). [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) only runs the robot. The [service in `compose.build.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L11-L17) defines the build and its image name.

```yaml title="compose.build.yaml" linenums="11"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/compose.build.yaml:11:17"
```

- **[`robot-image`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L12) (line 12):** the service's name. The build has a service of its own, apart from `bringup` and `lidar` in `compose.yaml`.
- **[`image`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L13) (line 13):** the build's name, `diffbot-robot:local`. The name is fixed in this file, and [`ROBOT_IMAGE`](setup.md#all-settings) doesn't change it. So your build never gets the name of the published image, and a later start can't take your build for a published version.
- **[`build`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L14-L17) (lines 14–17):** tells Compose how to build the image, from the [Dockerfile](image.md#how-the-image-is-built) in [`.docker/robot`]({{ robot_container_src_url }}/.docker/robot). Its [`context`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L16) is the whole repository, the folder whose files the Dockerfile can copy into the image.

Run the build on the Raspberry Pi. The `-f` option selects the build file alone.

```console
docker compose -f compose.build.yaml build
```

The first build downloads the official ROS base image and compiles the robot's packages. Later builds can reuse steps whose inputs stayed the same. After each successful build, [check the name and start your build](#start-your-own-build).

### On your PC, for the Raspberry Pi

!!! warning "Not tested yet"
    These steps follow Docker's documentation for a build under emulation. They haven't been run with the robot's Docker image yet, and their build time isn't measured. CI doesn't check them either: it builds and tests the arm64 image natively, on GitHub's arm64 runner. Setting up the builder may need a privileged container, or an emulator registered on the PC. So use a computer where that is allowed.

[Check the Compose files](#before-you-choose-an-image) on the Raspberry Pi before building on your PC. A PC with an amd64 processor can build the arm64 Docker image too, as an emulated build. That's one of the three ways to a multi-platform build that Docker's guide names ([the guide's section on the strategies](https://docs.docker.com/build/building/multi-platform/#strategies)). An emulated build isn't cross compilation, where a compiler on the PC would produce arm64 programs. Here the compiler is an arm64 program itself, and the emulator QEMU runs the compiler on the PC's processor. So the [Dockerfile](image.md#how-the-image-is-built) needs no change, but the build steps can run much slower than on an arm64 computer. A computer with an arm64 processor needs no emulation and builds the image natively.

This page offers the emulated build because that build uses the Dockerfile as the file is ([the guide's section on QEMU](https://docs.docker.com/build/building/multi-platform/#qemu)). The Dockerfile installs the packages with apt and [rosdep](image.md#how-the-image-is-built) and compiles the workspace with [catkin](../ros-setup.md#build-tool-catkin_tools), all inside the image that is being built. So all of these programs are arm64 programs. Cross compilation would need another Dockerfile: one with a build stage that runs on the PC's own architecture, and with a compiler that is told to produce arm64 programs ([the guide's section on cross-compilation](https://docs.docker.com/build/building/multi-platform/#cross-compilation)). The robot's Dockerfile has no such stage.

1. **Check for emulation:** the builder that Docker uses on the PC has to support arm64. This command lists the builders with their platforms, and marks the selected one with `*`. On your PC:

    ```console
    docker buildx ls
    ```

    The selected builder has to list `linux/arm64` among its platforms. Docker Desktop's builder does. With Docker Engine on Linux, Docker's guide names two ways to get there:

    - **A builder with the [`docker-container`](https://github.com/docker/buildx/blob/v0.30.1/docs/reference/buildx_create.md#docker-container-driver) driver:** its [BuildKit](https://github.com/moby/buildkit/blob/v0.26.1/docs/multi-platform.md) image brings the emulator along, so nothing is registered on the PC ([the guide's section on a custom builder](https://docs.docker.com/build/building/multi-platform/#custom-builder)). Buildx starts this builder as a privileged container ([the driver's source](https://github.com/docker/buildx/blob/v0.30.1/driver/docker-container/driver.go)). The builder doesn't end with the build: Docker starts the builder again after a restart, until you remove the builder with `docker buildx rm` and the builder's name ([Docker's page on this driver](https://docs.docker.com/build/builders/drivers/docker-container/)).
    - **QEMU registered on the PC:** the guide registers the emulator with the PC's kernel, through a privileged container ([the guide's section on QEMU](https://docs.docker.com/build/building/multi-platform/#qemu)).

2. **Build the image for arm64:** this command builds the image from the files of your clone. Run the command on your PC, in the root folder of your clone of the diffbot repository:

    ```console
    docker buildx build --platform linux/arm64 -f .docker/robot/Dockerfile -t diffbot-robot:local --load .
    ```

    `--platform linux/arm64` names the processor architecture to build for. `--load` puts the result into the PC's Docker, next to the PC's other images.

3. **Copy the image to the Raspberry Pi:** this command sends the image over SSH. Run the command on your PC, with the Raspberry Pi's user name and address:

    ```console
    docker save diffbot-robot:local | gzip | ssh <user>@<robot-ip> docker load
    ```

    `docker save` writes the image as an archive, `gzip` compresses the archive, `ssh` sends the archive to the Raspberry Pi, and `docker load` reads the archive into the Raspberry Pi's Docker.

4. **Start the copied image:** after `docker load` succeeds, [select and start your build](#start-your-own-build) on the Raspberry Pi. Repeat the name check after each transfer.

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

3. Continue only if every line matches `diffbot-robot:local`. The `--pull never` option prevents a registry download. With the wrong name selected, Compose could still start another cached image.

    ```console
    docker compose up -d --pull never
    ```

Check the [container status](usage.md#1-the-containers-run). To return to the published version, [update the default image](#update-the-default-image).

### What to note about your own build

Your own build has no commit written into the image. So note where the build comes from, at the time of the build and on the computer that builds: the commit and the local changes of the clone that you build from. [A clone's commit and its local changes](#a-clones-commit-and-its-local-changes) has the commands.
