# Troubleshooting

This page collects the problems that can come up while you set up or start the [robot container](index.md). Each entry says what you see, how to check the cause and how to fix the problem. Find the step that failed, then the heading with the message that you see:

1. [The download fails](#the-download-fails): `docker compose up` or `pull` can't get the robot's Docker image.
2. [The containers don't start](#the-containers-dont-start): the image is there, but Compose or the bringup stops.
3. [The robot runs, but data is missing](#the-robot-runs-but-data-is-missing): the containers are `Up`, but a topic stays empty.
4. [Logging in and Docker's permissions](#logging-in-and-dockers-permissions): SSH or the `docker` command itself fails.

The commands run on the Raspberry Pi, in `~/diffbot/.docker/robot`, unless a step says *on the PC*. Each entry ends with what you see once the fix worked.

## The download fails

The first start, and every update, downloads the robot's Docker image from GitHub's registry, `ghcr.io`. Start with the registry itself. Then the message of the failed download says what to check: the image's name, or the access to the package.

### The first check: does the registry answer?

This command sends one request to the registry and prints the number of the registry's answer:

```console
curl -sS -o /dev/null -w '%{http_code}\n' https://ghcr.io/v2/
```

- **`401`:** the registry answers. 401 means "log in first", which is the registry's normal answer to a request without a login. Docker handles that step by itself for a public image. So the Raspberry Pi reaches the registry. Docker's own download can still fail later, at the login with the registry's token service or while it downloads the image's layers: go on with the entry below that has the message of your failed download.
- **`000` and an error, such as *Could not resolve host* or *Connection timed out*:** the Raspberry Pi doesn't reach the registry. Connect the Raspberry Pi to the internet: check the Wi-Fi or the cable, and the router.
- **Then:** the command prints `401`.

### `docker compose up` or `pull` stops with *not found* or *manifest unknown*

The registry answered, but it has no version under the name that Compose asked for. Docker's message for this answer ends with *manifest unknown*. A *not found* without *manifest unknown* comes from elsewhere, for example *docker-credential-…: executable file not found* from a login helper that `~/.docker/config.json` names but that isn't installed: check that file first, the image's name may be right.

- **Check:** `docker compose config --images` prints the image name that Compose uses, once per service. Without [`ROBOT_IMAGE`](setup.md#all-settings) in [`.env`](setup.md#when-compose-reads-env), that's `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`. The [package's page](https://github.com/orgs/ros-mobile-robots/packages/container/package/diffbot-robot) lists the versions that exist.
- **Fix:** correct the name or the version in `ROBOT_IMAGE`, or remove the line for the newest version ([Versions](versions.md#versions)).
- **Then:** `docker compose pull` ends without an error, and `docker compose up -d` starts the containers.

### `docker compose up` or `pull` stops with *denied*

The registry answered, but it doesn't let a reader without a login download the image. That happens for a name that the registry doesn't have at all, and for a package that isn't public. A saved login for `ghcr.io` that has expired, or that has no access to the package, can be refused alike: `docker logout ghcr.io` removes it, and the download then runs without a login.

- **Check:** `docker compose config --images` prints the image name that Compose uses. If the name is the expected one, `ghcr.io/ros-mobile-robots/diffbot-robot` with a tag, open the [package's page](https://github.com/orgs/ros-mobile-robots/packages/container/package/diffbot-robot) in a browser that isn't logged in to GitHub. A public package shows its versions there.
- **Fix:** correct a wrong name in [`ROBOT_IMAGE`](setup.md#all-settings). If the name is right and the page doesn't show the package, the image isn't published for everyone yet: report that in the [diffbot repository's issues](https://github.com/ros-mobile-robots/diffbot/issues). Until then, [your own build](versions.md#your-own-build) runs the robot.
- **Then:** `docker compose pull` ends without an error.

## The containers don't start

### Compose stops with *bind source path does not exist*

The folder for ROS's log files is missing.

- **Check:** `docker compose config` shows the folder as the `source` under the bringup's `volumes`, by default `~/robot-data`. `ls -ld` that folder.
- **Fix:** create that folder as the first user, for example `mkdir -p ~/robot-data`, or set [`ROBOT_DATA`](setup.md#all-settings) to the folder that you use ([step 8](setup.md#8-the-folder-for-logs)).
- **Then:** `docker compose up -d` creates the containers.

### Compose stops with *error gathering device information* for `/dev/teensy` or `/dev/rplidar`

A serial device that the settings name isn't there.

- **Check:** `docker compose config` shows each service's device under `devices`, by default `/dev/teensy` and `/dev/rplidar`. `ls -l` the device that the message names, and `lsusb`.
- **Fix:** plug the device in, and install the udev rules ([step 7](setup.md#7-stable-device-names)). On a robot without a lidar, remove [`COMPOSE_PROFILES=lidar`](setup.md#all-settings) from [`.env`](setup.md#when-compose-reads-env).
- **Then:** `ls -l` shows each name as a link to the kernel's device, and `docker compose up -d` creates the containers.

### A setting in `.env` has no effect

A variable with the same name in the Raspberry Pi's shell wins over [`.env`](setup.md#9-settings) ([When Compose reads `.env`](setup.md#when-compose-reads-env)).

- **Check:** `docker compose config --environment` shows the value that Compose uses.
- **Fix:** remove the variable's `export`, for example from `~/.bashrc`, and log in again.
- **Then:** `docker compose config --environment` shows the value from `.env`. Run `docker compose up -d` to apply it.

### The bringup's output shows *Permission denied* for `/dev/ttyACM0`

The user in the container isn't in the group that owns the Teensy's device ([Why `DIALOUT_GID` is a number](setup.md#why-dialout_gid-is-a-number)).

- **Check:** `stat -Lc %g /dev/teensy` prints the group's number.
- **Fix:** write that number into `DIALOUT_GID` in [`.env`](setup.md#when-compose-reads-env), then run `docker compose up -d`.
- **Then:** the bringup's output goes on with *Requesting topics...* after *Connecting to /dev/ttyACM0*.

### The bringup stops with *cannot create log directory* and *Permission denied* for `/home/ros/.ros/log`

The user in the container, with the user ID 1000, can't write into the folder for logs.

- **Check:** `docker compose config` shows the folder as the `source` under the bringup's `volumes`, by default `~/robot-data`. `ls -ldn` that folder and its folder `log`. UID 1000 must be able to write to both, for example as the owner `1000` with `drwx`.
- **Fix:** change only these two folders, here for the default: `sudo chown 1000:1000 ~/robot-data ~/robot-data/log`, then `sudo chmod u+rwx ~/robot-data ~/robot-data/log`, then `docker compose up -d`.
- **Then:** `docker compose ps -a` shows the bringup as `Up`.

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

Without the profile, Compose no longer stops the lidar container.

- **Check:** `docker compose ps -a` still lists the service [`lidar`](setup.md#how-composeyaml-uses-the-settings).
- **Fix:** `docker compose --profile lidar down`, then `docker compose up -d`.
- **Then:** `docker compose ps -a` lists the bringup alone.

After every change of [`.env`](setup.md#when-compose-reads-env), run `docker compose up -d` again: Compose recreates the containers whose settings changed. To switch the lidar off, run `docker compose down` first, while [`COMPOSE_PROFILES=lidar`](setup.md#all-settings) is still set.

## The robot runs, but data is missing

### `rostopic hz` prints *no new messages* or *does not appear to be published yet*

No message arrives on the topic. Either no node publishes the topic, or a node does and the messages don't reach the PC. A topic can be listed without a publisher, because a node that only waits for the topic is enough to list it.

- **Check:** this command shows who publishes the topic, here for the wheel encoders. On the PC, in the dev container:

    ```console
    rostopic info /diffbot/measured_joint_states
    ```

    The command gives one of three answers, each with its own next step.

- **If the output is `ERROR: Unknown topic`:** the ROS master that the PC asks doesn't know the topic at all. On the PC, `rosnode list` has to list [`/diffbot/diffbot_base`](../../packages/diffbot_base/index.md). If the node is missing, check on the Raspberry Pi that the bringup is `Up` (`docker compose ps -a`) and that the bringup's output shows [`ROS_MASTER_URI`](setup.md#all-settings) with the address of the PC that runs [`roscore`](usage.md#the-ros-master) ([The containers' output shows no error](usage.md#2-the-containers-output-shows-no-error)). On the PC, `echo $ROS_MASTER_URI` prints the address that the PC's tools ask. If the bringup is `Up` and the two addresses agree, the node `diffbot_base` itself may have stopped while the bringup went on. `docker compose logs bringup` then has a line with `diffbot_base` and *process has died* or *process has finished*. Stop the containers and start them again.
- **If the output says `Publishers: None`:** no node publishes the topic. This topic comes from the Teensy, through [rosserial](../teensy-mcu.md#other-boards-such-as-an-arduino). Look at the bringup's output for the Teensy's connection, with `docker compose logs bringup`, and at the two entries about the Teensy: [*Permission denied* for `/dev/ttyACM0`](#the-bringups-output-shows-permission-denied-for-devttyacm0) and [*Unable to sync with device*](#the-bringups-output-shows-unable-to-sync-with-device).
- **If the output lists a publisher:** check whether the messages arrive on the robot itself. On the Raspberry Pi: `docker compose exec bringup /entrypoint.sh rostopic hz /diffbot/measured_joint_states`
    - **Messages arrive on the robot, but not on the PC:** the direct connection between the two machines fails. Check that [`ROS_IP`](setup.md#3-fixed-ip-addresses) on each machine is that machine's own address. Both directions must work ([ROS Network Setup](../ros-network-setup.md)).
    - **No message arrives on the robot either:** the publisher is registered, but it doesn't send. Look at the bringup's output for rosserial and the Teensy, with `docker compose logs bringup`.
- **Then:** on the PC, `rostopic hz /diffbot/measured_joint_states` prints lines with `average rate:`.

### The bringup's output shows *Unable to sync with device*

[rosserial](../teensy-mcu.md#other-boards-such-as-an-arduino) opened the serial port, but the Teensy doesn't answer.

- **Check:** the Teensy has the firmware, and the USB cable carries data, not only power.
- **Fix:** on the Raspberry Pi, run `docker compose down`, so that rosserial releases the serial port. Connect the Teensy to the PC and flash the firmware, as [Firmware Container](../../development/firmware-container.md#use-it) shows. Then connect the Teensy to the Raspberry Pi again and run `docker compose up -d`.
- **Then:** the bringup's output shows a line *Setup publisher on …* for each topic of the firmware.

### No `/diffbot/scan`

The lidar container doesn't run, or the lidar driver stopped. Skip the scan check on a robot without a lidar, and also when the ROS master runs on the Raspberry Pi: no lidar container runs in either case, and none should.

The rest of this entry is for a robot with a lidar and with the ROS master on the PC.

- **Check:** `docker compose ps -a` lists the service [`lidar`](setup.md#how-composeyaml-uses-the-settings) with the status `Up`.
- **Fix:** if the list has no `lidar`, first make sure that the ROS master runs on the PC: [`roscore`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch/scripts/roscore) is started there, and [`ROS_MASTER_URI`](setup.md#all-settings) in [`.env`](setup.md#when-compose-reads-env) has the PC's address ([The ROS master](usage.md#the-ros-master)). Then set [`COMPOSE_PROFILES=lidar`](setup.md#all-settings) in `.env` and run `docker compose up -d`. If the list shows `lidar` as `Exited`, `docker compose logs lidar` prints why.
- **If the list shows `lidar` as `Up`:** the driver runs, but no scan arrives. `docker compose logs lidar` shows whether the driver reached the lidar: after its start, it prints the lidar's serial number and its health. On the PC, `rostopic info /diffbot/scan` shows whether the driver registered the topic. On the Raspberry Pi, `docker compose exec bringup /entrypoint.sh rostopic hz /diffbot/scan` shows whether scans arrive there. Scans on the Raspberry Pi but not on the PC point to the network, as in [the entry for `rostopic hz`](#rostopic-hz-prints-no-new-messages-or-does-not-appear-to-be-published-yet).
- **Then:** on the PC, `rostopic hz /diffbot/scan` prints lines with `average rate:`.

## Logging in and Docker's permissions

### SSH can't connect

- **Check:** the router lists the Raspberry Pi. The first boot takes a few minutes. The SSH commands of this section run on the PC.
- **Fix:** wait. If the Raspberry Pi never appears, check the Wi-Fi name and password in Imager and write the card again.
- **Then:** `ssh <user>@<robot-ip>` asks for the password.

### SSH finds the IP address, but not the name that ends in `.local`

The Raspberry Pi announces its name with the service Avahi, which the first boot installs. Without a network at the first boot, that installation fails, and `cloud-init status --wait` ends with `status: error`.

- **Check:** on the PC, `ssh <user>@<robot-ip>` works with the IP address from the router's list.
- **Fix:** log in with the IP address and install the service: `sudo apt install avahi-daemon`
- **Then:** `ssh <user>@<hostname>.local` connects, from PCs that look up `.local` names.

### `docker` commands fail with *permission denied* for `docker.sock`

Your user isn't in the group `docker` yet, or the login is older than the group.

- **Check:** `groups` lists `docker`.
- **Fix:** log out and in again after the `usermod` command of [step 5](setup.md#5-docker-engine).
- **Then:** `docker run --rm hello-world` prints *Hello from Docker!*

[Logs](usage.md#logs) explains where to find the robot's messages.
