# Troubleshooting

This page collects the problems that can come up while you set up or start the [robot container](index.md). Each entry says what you see, how to check the cause and how to fix the problem. Start with the step that failed.

1. [The download fails](#the-download-fails): `docker compose up` or `pull` can't get the robot's Docker image.
2. [The containers don't start](#the-containers-dont-start): the image is there, but Compose or the bringup stops.
3. [The robot runs, but data is missing](#the-robot-runs-but-data-is-missing): the containers are `Up`, but a topic stays empty.
4. [Logging in and Docker's permissions](#logging-in-and-dockers-permissions): SSH or the `docker` command itself fails.

The commands run on the Raspberry Pi, in `~/diffbot/.docker/robot`, unless a step names the PC. Run ROS commands on the PC in the [dev container](../../development/dev-container.md) with the [PC's network settings](setup.md#3-fixed-ip-addresses).

Before each restart, [check the selected image](usage.md#all-commands) in the starting shell. For a local build or an offline start, use `docker compose up -d --pull never` wherever a fix below calls for `docker compose up -d`.

## The download fails

First check which image Compose selected. The [automated tests](image.md#how-its-tested) check the build and the [publisher's response to simulated errors](image.md#the-publish-scripts-tests). Only a real download checks access from your Raspberry Pi.

Run `docker compose config --images` in the same shell as the failed command. The [default](versions.md#versions) is `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`. For an unexpected name, check [`ROBOT_IMAGE`](setup.md#all-settings) in the shell and [`.env`](setup.md#when-compose-reads-env). An exported shell variable takes precedence. For `diffbot-robot:noetic`, check for [an older clone](usage.md#a-clone-from-before-the-published-image). For `diffbot-robot:local`, skip the registry checks and [start the local build](#start-a-local-build).

### Does the registry answer?

This command asks GitHub's registry for the status of its API endpoint. The request names no image.

```console
curl -sS -o /dev/null -w '%{http_code}\n' https://ghcr.io/v2/
```

- **`401`:** the endpoint answered with an authentication challenge. Docker can request a token for a public image without a saved login. The daemon, token request and layer downloads can still fail.
- **`000` with an error:** curl received no HTTP response. For *Could not resolve host*, check name resolution. For a timeout, check the Raspberry Pi's connection and router. Repeat the check before retrying the download.

### Which operation failed?

Read the full error from `docker compose pull` or `docker compose up`. Words such as *not found* and *denied* alone leave several possibilities.

- **Missing manifest:** if the registry explicitly reports *manifest unknown* for the requested image, compare the full name and requested tag or digest with the versions on the [package page](https://github.com/orgs/ros-mobile-robots/packages/container/package/diffbot-robot). A manifest describes an image. Correct the name or [choose a published version](versions.md#run-one-fixed-version).
- **Local credentials:** if Docker names a missing `docker-credential-…` executable, check the helper configured in `~/.docker/config.json` and restore the missing program. For *permission denied* while opening that file, check that your user can read the file. Neither error tells you whether the tag exists.
- **Token request:** if fetching a token failed, check the host, status and connection error in that request. A 404 there says nothing about the image's manifest. For a refusal such as 403, [try a download without saved credentials](#try-a-download-without-saved-credentials).
- **Registry refusal:** if the registry denies access to the repository or manifest, check the full image name and try the same anonymous download. A wrong name, restricted access or a saved login can each cause a refusal.

After correcting the cause, run `docker compose config --images` again in the starting shell. Retry with `docker compose pull --policy always && docker compose up -d` only after every line matches the full image name, including the tag or digest. Check [the container status](usage.md#1-the-containers-run).

### Try a download without saved credentials

On the Raspberry Pi, use a temporary Docker client configuration with an empty entry for `ghcr.io`. Substitute the exact published image name from `docker compose config --images` if you chose a [fixed version](versions.md#run-one-fixed-version). The pull can update the local image. The commands leave your usual Docker login and running containers alone.

```console
(
  config=$(mktemp -d) || exit 1
  trap 'rm -f "$config/config.json" && rmdir "$config"' EXIT
  printf '%s\n' '{"auths":{"ghcr.io":{}}}' > "$config/config.json" || exit 1
  docker --config "$config" pull ghcr.io/ros-mobile-robots/diffbot-robot:noetic
)
```

- **The download succeeds:** with the same image selected, run `docker compose up -d --pull never` and [check the containers](usage.md#1-the-containers-run). Check the usual client's login and credential helper before the next update. Logging out of `ghcr.io` would remove a login that other pulls may need.
- **Access is still denied:** check the [package page](https://github.com/orgs/ros-mobile-robots/packages/container/package/diffbot-robot) while signed out. If the expected version is unavailable to anonymous readers, report the image name and failing operation in the [diffbot repository's issues](https://github.com/ros-mobile-robots/diffbot/issues). Leave out credentials. You can [start a local build](#start-a-local-build) while access is unavailable.

### Start a local build

[Check the Raspberry Pi's Compose files](versions.md#before-you-choose-an-image), then [build or transfer the image](versions.md#your-own-build) without starting the containers. In the Pi's starting shell, complete only steps 1 and 2 of [Start your own build](versions.md#start-your-own-build). Once every line of `docker compose config --images` matches `diffbot-robot:local`, use the command below to start without a registry pull and check the result.

```console
docker compose up -d --pull never && docker compose ps -a
```

Look for `Up` for [`bringup`](setup.md#how-composeyaml-uses-the-settings) and, if enabled, `lidar`. Continue with the [output and topic checks](usage.md#check).

## The containers don't start

### Compose stops with *bind source path does not exist*

The host folder for ROS logs must exist before Compose starts the containers.

- **Check:** in `docker compose config`, find the `source` for `/home/ros/.ros` under [`bringup`](setup.md#how-composeyaml-uses-the-settings) → `volumes`. Check that path with `ls -ld`.
- **Fix:** create the dedicated folder as in [step 8](setup.md#8-the-folder-for-logs), for example `mkdir -p ~/robot-data` for the default. For another location, set [`ROBOT_DATA`](setup.md#all-settings) to the dedicated folder and check the resolved path again.
- **Then:** `docker compose up -d` creates the containers.

### Compose stops with *error gathering device information* for `/dev/teensy` or `/dev/rplidar`

Compose maps each host serial device to a name inside the container. Host names can differ from the defaults in the heading.

- **Check:** under each service's `devices` in `docker compose config`, find the host `source` for the relevant `target`. The [mapping](setup.md#how-composeyaml-uses-the-settings) uses `/dev/ttyACM0` for the Teensy and `/dev/ttyUSB0` for the lidar inside the containers. Run `ls -l` on the host path and check `lsusb`.
- **Fix:** connect the device. For the default names, install the [udev rules](setup.md#7-stable-device-names). For custom paths, correct [`TEENSY_DEVICE`](setup.md#all-settings) or `LIDAR_DEVICE`. On a robot without a lidar, remove `COMPOSE_PROFILES=lidar` from [`.env`](setup.md#when-compose-reads-env) and clear any shell override.
- **Then:** each selected host path resolves to a device and `docker compose up -d` creates the containers.

### A setting in `.env` has no effect

A variable with the same name in the Raspberry Pi's shell wins over [`.env`](setup.md#9-settings) ([When Compose reads `.env`](setup.md#when-compose-reads-env)).

- **Check:** `docker compose config --environment` shows the value that Compose uses.
- **Fix:** remove the variable's `export`, for example from `~/.bashrc`, and log in again.
- **Then:** `docker compose config --environment` shows the value from `.env`. Run `docker compose up -d` to apply it.

### The bringup's output shows *Permission denied* for `/dev/ttyACM0`

The [serial device group](setup.md#why-dialout_gid-is-a-number) applies to both containers. Changing the group to fix one device can cut off access to the other.

1. In `docker compose config`, find the host `source` for `/dev/ttyACM0` under [`bringup`](setup.md#how-composeyaml-uses-the-settings) → `devices`. With the lidar enabled, also find the `source` for `/dev/ttyUSB0` under `lidar` → `devices`.
2. Run `stat -Lc '%g %A'` on each host path. Check group read and write access on each connected serial device. With the lidar enabled, both devices should grant that access to the same group. If needed, have the Pi's administrator correct the device rules. If the rules changed, reconnect the affected devices and repeat the `stat` checks.
3. Set [`DIALOUT_GID`](setup.md#all-settings) to the common group number if needed. Clear any shell override with `unset DIALOUT_GID`. In `docker compose config`, check `group_add` for every enabled service.
4. Restarting bringup starts a new odometry estimate. End the measurement run before taking the containers down. If you reconnected a device or [rosserial]({{ robot_container_src_url }}/diffbot_bringup/launch/minimal.launch#L20-L22) exited while `bringup` stayed up, run `docker compose down`. The launch file disables automatic restart for rosserial. Then use the [start command for your image](usage.md#all-commands).

In `docker compose logs bringup`, *Requesting topics...* shows an attempt to contact the Teensy. Look for [publisher or subscriber setup](usage.md#2-the-containers-output-shows-no-error) according to the topic's direction. Then [check that encoder messages arrive](usage.md#3-the-topics-carry-data). If the lidar is enabled, check for scans too.

### The bringup stops with *cannot create log directory* and *Permission denied* for `/home/ros/.ros/log`

ROS needs permission to create or write the `log` folder. The container runs as [user ID 1000](setup.md#8-the-folder-for-logs).

1. In `docker compose config`, find the `source` for `/home/ros/.ros` under [`bringup`](setup.md#how-composeyaml-uses-the-settings) → `volumes`. Check the owner and permissions with `ls -ldn` on that host folder. If the folder is shared, leave its ownership alone. Create a dedicated folder, point [`ROBOT_DATA`](setup.md#all-settings) there and check the resolved path again.
2. Give UID 1000 access to the dedicated folder first. For the default, if needed, run `sudo chown 1000:1000 ~/robot-data` and `sudo chmod u+rwx ~/robot-data`. Use the resolved folder for a custom path.
3. If `log` is missing, let ROS create the directory. If `log` already exists, check with `ls -ldn` that `log` is a dedicated directory and isn't a symbolic link. Only then correct its owner and permissions if needed. For the default, the commands are `sudo chown 1000:1000 ~/robot-data/log` and `sudo chmod u+rwx ~/robot-data/log`. Leave the contents alone.
4. Run `docker compose up -d`. Check that `docker compose ps -a` shows `bringup` as `Up` and that the [ROS logs](usage.md#ross-log-files) appear under the resolved folder.

### The bringup or the lidar stops with *unable to contact ROS master*

No ROS master answers at the address in [`ROS_MASTER_URI`](setup.md#all-settings).

- **Check:** [`roscore`](usage.md#the-ros-master) runs on the PC. From the Raspberry Pi, `ping` the PC's address.
- **Fix:** start `roscore` first, then run `docker compose up -d`. Correct `ROS_MASTER_URI` if the address is wrong. A PC with WSL 2 needs [mirrored networking](../ros-network-setup.md#work-machine-on-windows-wsl-2).
- **Then:** `docker compose ps -a` shows the containers as `Up`, and the bringup's output shows `ROS_MASTER_URI` with the PC's address.

### The bringup or the lidar stops with *run_id on parameter server does not match declared run_id*

Without [`ROS_MASTER_URI`](setup.md#all-settings) and with the lidar, both containers started a ROS master.

- **Check:** `docker compose ps -a` shows one of the two containers as `Exited`.
- **Fix:** `docker compose --profile lidar down`. Then use the robot alone without the lidar, or the ROS master on the PC ([Without any PC](usage.md#without-any-pc)).
- **Then:** `docker compose ps -a` shows every listed container as `Up`.

### `docker compose exec bringup` with a ROS command stops with *executable file not found in $PATH*

The command has no [`/entrypoint.sh`]({{ robot_container_src_url }}/.docker/robot/entrypoint.sh) in front of the ROS command, so ROS isn't loaded ([On the robot alone](usage.md#on-the-robot-alone)).

- **Fix:** put the script in front: `docker compose exec bringup /entrypoint.sh rostopic list`
- **Then:** the command prints the list of topics.

### The lidar still runs after removing `COMPOSE_PROFILES=lidar`

A running lidar container can remain after you disable the profile. A shell override can also keep the profile enabled.

- **Check:** compare `docker compose ps -a` with `docker compose config --services`. The first shows the existing containers and the second shows the services selected for startup.
- **Fix:** run `docker compose --profile lidar down`. Remove [`COMPOSE_PROFILES=lidar`](setup.md#all-settings) from [`.env`](setup.md#when-compose-reads-env), run `unset COMPOSE_PROFILES` in the same shell and repeat the [start command for your image](usage.md#all-commands).
- **Then:** `docker compose ps -a` should list the bringup alone.

## The robot runs, but data is missing

### `rostopic hz` prints *no new messages* or *does not appear to be published yet*

A topic can appear in the [ROS master](usage.md#the-ros-master) because a subscriber is waiting. Even a listed publisher can be unreachable or have stopped. Press `Ctrl+C` to end the rate check. For scans, see [No `/diffbot/scan`](#no-diffbotscan). For the wheel encoders, ask the master which nodes registered for [`/diffbot/measured_joint_states`](../../packages/imu/robot_localization.md#how-it-fits-together). Run this command in the PC's dev container.

```console
rostopic info /diffbot/measured_joint_states
```

- **`ERROR: Unknown topic`:** compare `echo "$ROS_MASTER_URI"` on the PC with [`ROS_MASTER_URI`](setup.md#all-settings) in the bringup's output on the Raspberry Pi. Check `docker compose ps -a` and `docker compose logs bringup` for a stopped container or node.
- **`Publishers: None`:** the master lists no publisher. Check `docker compose logs bringup` for the [rosserial](../teensy-mcu.md#other-boards-such-as-an-arduino) connection to the Teensy. Look for [*Permission denied*](#the-bringups-output-shows-permission-denied-for-devttyacm0) or [*Unable to sync with device*](#the-bringups-output-shows-unable-to-sync-with-device).
- **A publisher is listed:** [check the publisher on both machines](#check-a-registered-publisher). If neither receives messages, check the bringup log for a rosserial exit, lost sync or a USB error. Check the Teensy's cable and firmware before restarting the containers.

After the fix, `rostopic hz /diffbot/measured_joint_states` on the PC should print repeated `average rate:` lines.

### The bringup's output shows *Unable to sync with device*

[rosserial](../teensy-mcu.md#other-boards-such-as-an-arduino) opened the serial port but couldn't complete a valid exchange with the Teensy. The error alone doesn't tell you whether any bytes arrived.

- **Check:** look up the board and firmware version in your [record of the last flash](versions.md#what-a-test-report-needs). The Teensy can't report the commit. If you're unsure what was flashed, follow the flashing steps below. Use a USB data cable.
- **Fix:** on the Raspberry Pi, run `docker compose down`, so that rosserial releases the serial port. Connect the Teensy to the PC and flash the firmware, as [Firmware Container](../../development/firmware-container.md#use-it) shows. Then connect the Teensy to the Raspberry Pi again and repeat the [start command for your image](usage.md#all-commands).
- **Then:** look for *Setup publisher on …* for each topic the firmware sends and *Setup subscriber on …* for each topic the firmware receives. [Check for encoder messages](usage.md#3-the-topics-carry-data) to confirm delivery.

### No `/diffbot/scan`

Check for scans only with a lidar and the [ROS master](usage.md#the-ros-master) on the PC. The driver [advertises `scan`](https://github.com/ros-mobile-robots/rplidar_ros/blob/0c474e311f925f81ffba97313745f80a2de02e68/src/node.cpp#L200) before [opening the serial port and checking the lidar's health](https://github.com/ros-mobile-robots/rplidar_ros/blob/0c474e311f925f81ffba97313745f80a2de02e68/src/node.cpp#L241-L257). Registration alone can't show that the driver receives data.

1. On the Raspberry Pi, run `docker compose ps -a`. If [`lidar`](setup.md#how-composeyaml-uses-the-settings) is missing, confirm that `roscore` is running in the PC's dev container. On the Pi, restore the [network settings](setup.md#3-fixed-ip-addresses) in [`.env`](setup.md#when-compose-reads-env) and set [`COMPOSE_PROFILES=lidar`](setup.md#all-settings). For this IP setup, remove any `ROS_HOSTNAME` from `.env` and clear conflicting exports. In `docker compose config`, verify both services, the PC's master address in `ROS_MASTER_URI` and the Pi's address in `ROS_IP` before you [start the containers](usage.md#all-commands).
2. If the status is `Exited` or `Up`, run `docker compose logs lidar` on the Pi. `Up` describes the container. Check for a driver exit or a serial port error, then look for the [serial number and health status](https://github.com/ros-mobile-robots/rplidar_ros/blob/0c474e311f925f81ffba97313745f80a2de02e68/src/node.cpp#L122-L150). A failure to start scanning appears as [*Can not start scan*](https://github.com/ros-mobile-robots/rplidar_ros/blob/0c474e311f925f81ffba97313745f80a2de02e68/src/node.cpp#L294-L307) after those checks.
3. In the PC's dev container, run `rostopic info /diffbot/scan`. If the topic or publisher is missing, compare the ROS master addresses and check the driver log. For a listed publisher, [check reachability and delivery on both machines](#check-a-registered-publisher).
4. If neither machine receives scans, run the device checks and Compose commands on the Raspberry Pi. Check the USB connection and the [device mapping]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L64-L70). Verify that the host device selected by `LIDAR_DEVICE` maps to [`/dev/ttyUSB0`]({{ robot_container_src_url }}/diffbot_bringup/launch/rplidar.launch#L4-L6). Check the [shared group and permissions](setup.md#why-dialout_gid-is-a-number) on both the lidar and the Teensy. After correcting the connection or settings, run `docker compose down`, then repeat the start command for your image.

On the PC, check for repeated `average rate:` lines from `rostopic hz /diffbot/scan`, then [compare two scans](usage.md#3-the-topics-carry-data).

### Check a registered publisher

Use the node name under `Publishers` in `rostopic info`. The table shows the expected names for [rosserial]({{ robot_container_src_url }}/diffbot_bringup/launch/minimal.launch#L18-L22) and the [lidar driver]({{ robot_container_src_url }}/.docker/robot/smoke_test.sh#L40-L43). Run each check in the PC's dev container and again on the Raspberry Pi. On the Raspberry Pi, prefix each command with [`docker compose exec bringup /entrypoint.sh`](usage.md#on-the-robot-alone). Use [`rosnode ping`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosnode) to check for a reply, then `rostopic hz` to check delivery.

| Topic source | Does the node answer? | Do messages arrive? |
|:--|:--|:--|
| Teensy | `rosnode ping -c 1 /diffbot/rosserial_base_controller` | `rostopic hz /diffbot/measured_joint_states` |
| Lidar | `rosnode ping -c 1 /diffbot/rplidarNode` | `rostopic hz /diffbot/scan` |

A reply alone doesn't establish message delivery. Look for repeated `average rate:` lines on each machine. Press `Ctrl+C` to end each rate check.

- **No reply:** check for a stopped node in the container logs and verify the node's address. A stale registration can outlive a process.
- **Only the Raspberry Pi receives messages:** check [`ROS_IP`](setup.md#3-fixed-ip-addresses) on each machine and [network access in both directions](../ros-network-setup.md).
- **Neither receives messages:** check the addresses even if the node answers. Follow the device checks for the [Teensy](#rostopic-hz-prints-no-new-messages-or-does-not-appear-to-be-published-yet) or [lidar](#no-diffbotscan).

## Logging in and Docker's permissions

### SSH can't connect

- **Check:** the router lists the Raspberry Pi. The first boot takes a few minutes. The SSH commands of this section run on the PC.
- **Fix:** wait. If the Raspberry Pi never appears, check the Wi-Fi name and password in Imager and write the card again.
- **Then:** `ssh <user>@<robot-ip>` asks for the password.

### SSH finds the IP address, but not the name that ends in `.local`

The Raspberry Pi uses Avahi to announce its hostname. If the network was unavailable at first boot, cloud-init may have failed to install Avahi.

- **Check:** on the PC, `ssh <user>@<robot-ip>` works with the IP address from the router's list.
- **Fix:** log in with the IP address. If [cloud-init reported an error](setup.md#2-first-login-and-updates), check which task failed. If Avahi is missing, run `sudo apt install avahi-daemon` on the Pi once connected.
- **Then:** try `ssh <user>@<hostname>.local` from a PC that can look up `.local` names.

### `docker` commands fail with *permission denied* for `docker.sock`

Your user isn't in the group `docker` yet, or the login is older than the group.

- **Check:** `groups` lists `docker`.
- **Fix:** log out and in again after the `usermod` command of [step 5](setup.md#5-docker-engine).
- **Then:** `docker run --rm hello-world` prints *Hello from Docker!*

[Logs](usage.md#logs) explains where to find the robot's diagnostic logs.
