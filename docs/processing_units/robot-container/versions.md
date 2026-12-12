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

| Tag | Which version the tag chooses |
|:--|:--|
| `noetic` | The version most recently promoted to the default. Promotion means pointing this tag at a version. Once set, the tag moves only to a descendant, a commit whose history includes the current commit |
| [`noetic-<commit>`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L158-L177) | A fixed version named with the full 40 characters of the commit used for the build. A repeat run checks and reuses an existing version |

A [workflow run](image.md#how-its-tested) can cover several commits in one push. The [publisher](image.md#how-its-published) can create a fixed tag even if promotion fails. [ADR-0002](../../decisions/0002-robot-image-tags.md) explains why the robot image has both kinds of tags.

Compose selects the image from [`ROBOT_IMAGE`](setup.md#all-settings) in the shell or [`.env`](setup.md#when-compose-reads-env). Without an override, the first download gets the default. Moving `noetic` in the registry leaves the Raspberry Pi's copy and running containers unchanged. [`docker compose pull`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L2-L5) downloads an image. `docker compose up -d` starts the containers and recreates them if their image changed.

Choose the command for the version you want.

| What you want | What to do |
|:--|:--|
| Start the robot with the version that is on the Raspberry Pi | `docker compose up -d`, as in [Start](usage.md#start), reuses the downloaded default if present |
| Get the version that `noetic` points to in the registry | [Update the default image](#update-the-default-image) |
| Run one exact version, for example to repeat a test | [Run one fixed version](#run-one-fixed-version) |

### Update the default image

Use these steps on the Raspberry Pi in `~/diffbot/.docker/robot`, including for [an older clone](usage.md#a-clone-from-before-the-published-image). Start the [ROS master](usage.md#the-ros-master) on the PC first if your settings use one.

1. Update the clone to get the current [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings). After a successful update, check which image Compose selects.

    ```console
    git pull && docker compose config --images
    ```

2. Check that the only image name shown is `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`. For another name, check [`ROBOT_IMAGE`](setup.md#all-settings) in the shell and [`.env`](setup.md#when-compose-reads-env). To use the default, run `unset ROBOT_IMAGE`, remove the setting from `.env` and repeat `docker compose config --images`. If the old name persists, check that your clone tracks `noetic-devel` and has the current Compose file. Stop here until the name matches.

    To keep a [fixed version](#run-one-fixed-version), leave the pin in place. For [your own build](#your-own-build), rebuild or transfer the image and start with `--pull never`. Pulling `diffbot-robot:local` would ask a registry for a local build.

3. Ask the registry for the default even if the Raspberry Pi has a copy. Start the containers only if the [download succeeds]({{ robot_container_src_url }}/.docker/robot/README.md#L29-L35).

    ```console
    docker compose pull --policy always && docker compose up -d
    ```

For later updates with the same default configuration, you can combine the clone update, download and start on one shell line.

```console
git pull && docker compose pull --policy always && docker compose up -d
```

Each `&&` runs the next command only if the preceding command succeeded. Check [which version runs](#which-version-runs) after the start. If the update changed the udev rules, [install the rules again](setup.md#7-stable-device-names).

### Run one fixed version

Each published version has a fixed tag, [`noetic-<commit>`]({{ robot_container_src_url }}/.docker/robot/publish_image.sh#L16-L17), with the full commit ID. The [package's page](https://github.com/orgs/ros-mobile-robots/packages/container/package/diffbot-robot) lists these tags. The page also lists two tags per version that end in `-amd64` and `-arm64`. They are the version's two builds, one per processor architecture. Use the tag without such an ending: Docker then picks the build for the Raspberry Pi by itself.

To stay on one version or go back to an earlier one, copy the whole tag from the package's page. Clear any shell override of [`ROBOT_IMAGE`](setup.md#all-settings) with `unset ROBOT_IMAGE` and set the image name in [`.env`](setup.md#when-compose-reads-env).

```bash title=".docker/robot/.env"
ROBOT_IMAGE=ghcr.io/ros-mobile-robots/diffbot-robot:noetic-<commit>
```

Then download that version and restart the containers. On the Raspberry Pi:

```console
docker compose pull --policy always && docker compose up -d
```

To return to the default, remove the line from `.env` and run the same command again. Removing the line alone leaves the running containers unchanged.

??? info "Even more exact: the digest"
    A digest is a checksum of a Docker image's content: `sha256:` followed by 64 characters. If one byte of the image changes, the digest changes. So a digest names exactly one content, whatever names point to it ([Docker's reference on pulling by digest](https://docs.docker.com/reference/cli/docker/image/pull/#pull-an-image-by-digest-immutable-identifier)).

    `noetic-<commit>` is enough to stay on one version, because a published version is never replaced ([How it's published](image.md#how-its-published)). The digest is for a record that has to be exact. The package's page shows the digest of each version. In `.env`, `@` and the digest replace `:` and the tag:

    ```bash title=".docker/robot/.env"
    ROBOT_IMAGE=ghcr.io/ros-mobile-robots/diffbot-robot@sha256:<digest>
    ```

    Use the digest that the package's page shows for `noetic-<commit>` itself, not the digest of one architecture's image. On the Raspberry Pi, `docker images --digests ghcr.io/ros-mobile-robots/diffbot-robot` lists the downloaded versions with their digests, in the column `DIGEST`.

### Which version runs

The [build job]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L100-L104) records the source commit in the image's `org.opencontainers.image.revision` label. On the Raspberry Pi, this command reads the label from the running [`bringup`](setup.md#how-composeyaml-uses-the-settings) container.

```console
docker inspect --format '{{ '{{' }}index .Config.Labels "org.opencontainers.image.revision"{{ '}}' }}' $(docker compose ps -q bringup)
```

For a published image, the result is the 40-character commit of the version in use. Compare the result with the commit in the [fixed tag](#run-one-fixed-version) you selected or the version that [`noetic`](#versions) named when you pulled. A later promotion can move the registry tag while the same container keeps running. The local build commands on this page omit the label. [What to note about your own build](#what-to-note-about-your-own-build) explains how to identify those builds.

### What a version covers

A version covers the Docker image, and nothing else. Three more parts decide what the robot does, and each has a state of its own:

| Part | Where the part comes from | How to see the part's state |
|:--|:--|:--|
| **The Docker image:** ROS Noetic, the robot's compiled packages and the entrypoint script | The registry, in the version that [`ROBOT_IMAGE`](setup.md#all-settings) names | [Which version runs](#which-version-runs) prints the image's commit |
| **Your clone, `~/diffbot`:** [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) and the udev rules | `git clone`, updated by `git pull` | [A clone's commit and its local changes](#a-clones-commit-and-its-local-changes) |
| **[`.env`](setup.md#when-compose-reads-env):** your settings | You. Nothing else changes `.env` | `cat ~/diffbot/.docker/robot/.env` |
| **The Teensy's firmware:** the program that drives the motors and reads the encoders | Your last flash, from the PC | The Teensy doesn't report the firmware's commit. Note the commit when you flash |

udev uses the copy of the rules that [step 7](setup.md#7-stable-device-names) of the setup installed, not the file in your clone. After a `git pull` that changed the rules, install them again.

### A clone's commit and its local changes

Two of the parts above come from a Git clone: [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) from the clone on the Raspberry Pi, and the firmware from the clone on your PC. A commit describes a clone only if no file in the clone differs from that commit. So note two things. Run these two commands in the clone:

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

A test report, for example for the robot test in [diffbot#109](https://github.com/ros-mobile-robots/diffbot/issues/109), says what ran, so that someone else can repeat the test. That takes four notes, one for each part in [the table above](#what-a-version-covers). The first three are taken on the Raspberry Pi, in `~/diffbot/.docker/robot`, while the robot runs.

1. **The Docker image's commit:** this commit says which code the containers run. [Which version runs](#which-version-runs) has the command that prints it.

2. **The clone's commit and local changes:** they say which [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) was used. The same holds for the udev rules, if the installed rules are the clone's ([What a version covers](#what-a-version-covers)). These commands print the commit and list the changed files of the clone in `~/diffbot`:

    ```console
    git -C ~/diffbot rev-parse HEAD
    git -C ~/diffbot status --short
    ```

    If the second command lists files, save the changes with the report, as [A clone's commit and its local changes](#a-clones-commit-and-its-local-changes) shows.

3. **The settings:** what Compose made of them. `docker compose config` prints `compose.yaml` with every setting filled in, from [`.env`](setup.md#when-compose-reads-env), from variables in the shell and from the defaults. Run `docker compose config` right after the start, in the same shell. The output then shows what the containers were started with. This command saves the output for the report:

    ```console
    docker compose config > ~/robot-settings.yaml
    ```

4. **The firmware's commit and local changes:** they say which firmware the Teensy runs. The Teensy can't report them later, so note them when you flash. Run the two commands of [A clone's commit and its local changes](#a-clones-commit-and-its-local-changes) on your PC, in the clone that you flash from, and save the changes if there are any.

## Your own build

Build your own image to run changed packages or to use the robot when the published image is unavailable.

The image has to be built for arm64, the Raspberry Pi's processor architecture. There are two places to build the image:

| Where | How the image is built for arm64 | What is known |
|:--|:--|:--|
| [On the Raspberry Pi](#on-the-raspberry-pi) | Natively. The Raspberry Pi is an arm64 computer | Remo's Raspberry Pi 4 B built the image in 14 min 20 s, at the diffbot repository's commit `3541965` ([the bench record](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204)). The build command on this page, with the file [`compose.build.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml), hasn't run on a Raspberry Pi yet |
| [On your PC](#on-your-pc-for-the-raspberry-pi) | Under emulation, on a PC with an amd64 processor. The emulator QEMU runs the arm64 programs of the build on that processor | Not tested yet. The build time isn't measured |

### On the Raspberry Pi

[`compose.yaml`](setup.md#how-composeyaml-uses-the-settings), the file that runs the robot, never builds an image. A second file next to it, [`compose.build.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml), holds the build. These lines of the file define the build's one service ([lines 11–17]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L11-L17)):

```yaml title="compose.build.yaml" linenums="11"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/compose.build.yaml:11:17"
```

- **[`robot-image`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L12)** (line 12): the service's name. The build has a service of its own, apart from `bringup` and `lidar` in `compose.yaml`.
- **[`image`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L13)** (line 13): the build's name, `diffbot-robot:local`. The name is fixed in this file, and [`ROBOT_IMAGE`](setup.md#all-settings) doesn't change it. So your build never gets the name of the published image, and a later start can't take your build for a published version.
- **[`build`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L14-L17)** (lines 14–17): tells Compose how to build the image, from the [Dockerfile](image.md#how-the-image-is-built) in [`.docker/robot`]({{ robot_container_src_url }}/.docker/robot). Its [`context`]({{ robot_container_src_url }}/.docker/robot/compose.build.yaml#L16) is the whole repository, the folder whose files the Dockerfile can copy into the image.

Three steps build the image and run it:

1. **Build the image from your clone:** `-f` names the Compose file to read, here the file with the build alone. On the Raspberry Pi:

    ```console
    docker compose -f compose.build.yaml build
    ```

    The first build downloads the official ROS Docker image and compiles the robot's packages. Later builds reuse the steps whose input didn't change, so they're usually much faster.

2. **Choose your build:** run `unset ROBOT_IMAGE` to clear any shell override. Set the image name in [`.env`](setup.md#when-compose-reads-env).

    ```bash title=".docker/robot/.env"
    ROBOT_IMAGE=diffbot-robot:local
    ```

3. **Start the containers with your build:** on the Raspberry Pi, run this command.

    ```console
    docker compose up -d --pull never
    ```

    `--pull never` keeps Compose from looking for `diffbot-robot:local` in a registry.

After another change of the code, repeat steps 1 and 3. To return to the published default, clear `ROBOT_IMAGE` in `.env` and the shell, then [update the default image](#update-the-default-image).

### On your PC, for the Raspberry Pi

!!! warning "Not tested yet"
    These steps follow Docker's documentation for a build under emulation. They haven't been run with the robot's Docker image yet, and their build time isn't measured. CI doesn't check them either: it builds and tests the arm64 image natively, on GitHub's arm64 runner. Setting up the builder may need a privileged container, or an emulator registered on the PC. So use a computer where that is allowed.

A PC with an amd64 processor can build the arm64 Docker image too, as an emulated build. That's one of the three ways to a multi-platform build that Docker's guide names ([the guide's section on the strategies](https://docs.docker.com/build/building/multi-platform/#strategies)). An emulated build isn't cross compilation, where a compiler on the PC would produce arm64 programs. Here the compiler is an arm64 program itself, and the emulator QEMU runs the compiler on the PC's processor. So the [Dockerfile](image.md#how-the-image-is-built) needs no change, but the build steps can run much slower than on an arm64 computer. A computer with an arm64 processor needs no emulation and builds the image natively.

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

4. **Start the copied image:** on the Raspberry Pi, in `~/diffbot/.docker/robot`, clear any shell override with `unset ROBOT_IMAGE` and set [`ROBOT_IMAGE=diffbot-robot:local`](setup.md#all-settings) in [`.env`](setup.md#when-compose-reads-env). Then start the containers with the copied image.

    ```console
    docker compose up -d --pull never
    ```

### What to note about your own build

Your own build has no commit written into the image. So note where the build comes from, at the time of the build and on the computer that builds: the commit and the local changes of the clone that you build from. [A clone's commit and its local changes](#a-clones-commit-and-its-local-changes) has the commands.
