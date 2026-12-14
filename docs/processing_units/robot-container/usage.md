# Start, Check and Stop

The [robot container](index.md) runs the robot's ROS nodes on the Raspberry Pi. This page shows how to start the containers, check that sensor messages arrive, drive the robot and stop the containers. With the [Raspberry Pi set up](setup.md), two commands start the robot in the usual configuration. The PC starts the ROS master and the Raspberry Pi starts the containers. A separate status check shows which containers are running.

## Start

Before the first start, flash the Teensy's firmware from your PC, as [Firmware Container](../../development/firmware-container.md#use-it) shows for each board. Connect the Teensy to the Raspberry Pi over USB and connect the lidar if you use one. After connecting the devices, [check the default links](setup.md#7-stable-device-names). For custom device paths, check the [host sources shown by Compose](setup.md#why-dialout_gid-is-a-number) instead.

These steps use the [ROS master on the PC](#the-ros-master). For a master on the Raspberry Pi, follow [Without any PC](#without-any-pc) instead.

1. **On your PC:** in a terminal of the [dev container](../../development/dev-container.md) with the PC's [`ROS_MASTER_URI`](setup.md#3-fixed-ip-addresses) and `ROS_IP` set, start the ROS master.

    ```console
    roscore
    ```

    Leave [`roscore`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch/scripts/roscore) running in its terminal. When the Raspberry Pi is configured to contact the PC's master and no master answers, the containers can stop with *unable to contact ROS master*.

2. **On the Raspberry Pi:** in an SSH session, change to the Compose folder and check which image each enabled service would use.

    ```console
    cd ~/diffbot/.docker/robot
    docker compose config --images
    ```

    If you see `diffbot-robot:noetic`, follow the [older-clone instructions](#a-clone-from-before-the-published-image). Start your chosen image there and return to step 3.

    For your own build, follow [Start your own build](versions.md#start-your-own-build) and continue with step 3.

    For a published image, every line must match the full name you chose. The [default](versions.md#versions) is `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`. Once the names match, start the containers in the same shell.

    ```console
    docker compose up -d
    ```

    With the default settings, the first start downloads the image if needed. Later starts reuse the local copy until you [update the image](versions.md#update-the-default-image).

3. **On the Raspberry Pi:** list the containers.

    ```console
    docker compose ps -a
    ```

    Look for `Up` under `STATUS` for the [`bringup`](setup.md#how-composeyaml-uses-the-settings) container and, if enabled, the `lidar` container. [The containers run](#1-the-containers-run) shows the list. Check the [output](#2-the-containers-output-shows-no-error) and [messages](#3-the-topics-carry-data) separately.

### What the start command does

The parts of `docker compose up -d`:

- **`docker compose`:** Docker's tool for containers that belong together. The tool reads which containers to run, with which devices and settings, from the file [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) in the current folder. That's why the command runs in `~/diffbot/.docker/robot`.
- **`up`:** creates and starts the containers that `compose.yaml` describes. That's the bringup, and the lidar if [`COMPOSE_PROFILES=lidar`]({{ robot_container_src_url }}/.docker/robot/env.example#L19-L25) is set ([Settings](setup.md#9-settings)).
- **`-d`:** short for `--detach`. The containers run in the background, and you get the prompt back.

The current `compose.yaml` has no build step. By default, `up` uses the local copy of [`ghcr.io/ros-mobile-robots/diffbot-robot:noetic`](versions.md#versions) or downloads the image if missing. The [automated checks](image.md#how-its-tested) run before publication. If the download fails, read the [full error](troubleshooting.md#the-download-fails).

The size of the download on the Raspberry Pi isn't measured yet.

### A clone from before the published image

The [older `compose.yaml`](https://github.com/ros-mobile-robots/diffbot/blob/7044c2beef568d2372e49f74705c8f992d473c59/.docker/robot/compose.yaml#L47-L51) builds the image on the Raspberry Pi under the [local name `diffbot-robot:noetic`](https://github.com/ros-mobile-robots/diffbot/blob/7044c2beef568d2372e49f74705c8f992d473c59/.docker/robot/compose.yaml#L19). That file ignores [`ROBOT_IMAGE`](setup.md#all-settings).

If `docker compose config --images` shows `diffbot-robot:noetic`, [update the clone and check both Compose files](versions.md#before-you-choose-an-image). Follow the steps to select and start the [published default](versions.md#update-the-default-image), a [fixed version](versions.md#run-one-fixed-version) or [your own build](versions.md#your-own-build). Then return to step 3 of [Start](#start).

## Where the commands run

Run Compose in an SSH session on the Raspberry Pi and the ROS tools in the [dev container](../../development/dev-container.md) on your PC. Trace the numbered lines in the figure. The Raspberry Pi's bringup nodes and the PC's ROS tools first register with the ROS master on the PC. Then the nodes and tools exchange messages directly.

<figure markdown>

```mermaid
graph TB
  subgraph PI [Raspberry Pi]
    C[docker compose:<br/>up, ps, logs, down]
    B[bringup container:<br/>the robot's nodes]
  end
  subgraph PC [Your PC]
    T[ROS tools:<br/>rostopic, teleop,<br/>rqt_console]
    M[roscore:<br/>the ROS master]
  end
  C -->|starts, stops,<br/>shows the output| B
  B ---|2. messages,<br/>directly| T
  B -->|1. registers| M
  T -->|1. registers| M
```

<figcaption>Where the commands run, and how the ROS tools reach the robot's nodes</figcaption>
</figure>

| Where | Which commands | Whose commands they are |
|:--|:--|:--|
| On the Raspberry Pi, over SSH | `docker compose` with `up`, `ps`, `logs`, `down`, `pull` and `exec` | Docker Compose's own. They work the same in every project that has a [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) ([Compose's command reference](https://docs.docker.com/reference/cli/docker/compose/)) |
| On your PC, in the dev container | [`roscore`](#the-ros-master), [`rostopic`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rostopic), [`rosrun`](https://github.com/ros/ros/blob/1.15.10/tools/rosbash/scripts/rosrun) and [`rqt_console`](#live-diagnostic-logs) | ROS's own tools |

The diffbot repository defines the services `bringup` and `lidar`, their defaults and the image's entrypoint script [`/entrypoint.sh`](#on-the-robot-alone). Run Compose in `~/diffbot/.docker/robot` on the Raspberry Pi so that Compose reads `compose.yaml` and your settings file [`.env`](setup.md#when-compose-reads-env). Variables exported in that shell take precedence over the file.

The PC runs graphical tools such as [rqt](https://github.com/ros-visualization/rqt/tree/0.5.5). You can run ROS command-line tools on the PC or inside the bringup container on the Raspberry Pi. A shared ROS master lets the PC list the robot's topics. To receive messages, the PC's tools and the robot's nodes also need [network access in both directions](../ros-network-setup.md).

### The ROS master

The ROS master is the program that every ROS node registers with when the node starts ([the ROS wiki's page on the Master](https://wiki.ros.org/Master)). The ROS master tells the nodes where the other nodes are. After that, the nodes send their messages to each other directly, as the figure above shows. The command [`roscore`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch/scripts/roscore) starts the ROS master.

The Raspberry Pi's nodes and the PC's tools must reach the same master. On the Raspberry Pi, run `docker compose config` in the shell you use to start the containers. Check [`ROS_MASTER_URI`]({{ robot_container_src_url }}/.docker/robot/env.example#L13-L16) under `bringup` → `environment` and compare the services with the master setup you chose. An exported variable in that shell overrides [`.env`](setup.md#when-compose-reads-env).

| Raspberry Pi's effective `ROS_MASTER_URI` | Where the ROS master runs | Who starts the ROS master |
|:--|:--|:--|
| The PC's address, for example `http://192.168.1.10:11311` | On your PC, in the dev container | You, with `roscore`, before you start the robot |
| Not set | On the Raspberry Pi, in the bringup container | [roslaunch](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch), when the bringup starts |

With a PC master you can run with or without a lidar. Set [`COMPOSE_PROFILES=lidar`](setup.md#all-settings) on the Raspberry Pi only if you use a lidar. With a Pi master, disable the profile in both `.env` and the shell to [run the bringup alone](#without-any-pc).

## Check

Check three things, in this order: the containers run, their output shows no error, and the robot's topics carry data.

!!! note "Where the example outputs come from"
    The outputs in this section were recorded on a PC, with the robot's Docker image and without a Teensy or a lidar. They show what to look for. Names, addresses and numbers differ on your robot. What only a connected Teensy prints is described in words. Outputs from the real robot follow with the robot test ([diffbot#109](https://github.com/ros-mobile-robots/diffbot/issues/109)).

### 1. The containers run

The third step of [Start](#start) lists the containers of the project. On the Raspberry Pi:

```console
docker compose ps -a
```

With the lidar profile disabled, look for one container, the bringup, with the status `Up`.

```text
NAME                      IMAGE                  COMMAND                  SERVICE   CREATED          STATUS          PORTS
diffbot-robot-bringup-1   diffbot-robot:noetic   "/entrypoint.sh rosl…"   bringup   26 seconds ago   Up 26 seconds
```

- **`IMAGE`:** this recording used `diffbot-robot:noetic`. For [your own build](versions.md#start-your-own-build), expect `diffbot-robot:local`. For a published image, compare the name with your selection. The [default](versions.md#versions) is `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`.
- **`-a`:** short for `--all`. The list then also has containers that stopped. A stopped container shows `Exited` and a number, the exit code. If a container exited, inspect its [logs](#2-the-containers-output-shows-no-error) for clues.
- **With the lidar profile enabled:** look for a second line for the service [`lidar`](setup.md#how-composeyaml-uses-the-settings).

### 2. The containers' output shows no error

`docker compose logs` is Docker Compose's own command for the output of a project's containers ([`docker compose logs`](https://docs.docker.com/reference/cli/docker/compose/logs/)). `-f` is short for `--follow`: the command keeps running and prints new lines as they come. On the Raspberry Pi:

```console
docker compose logs -f
```

Each line starts with the name of the container that printed the line. `Ctrl+C` ends the command, and the robot keeps running. This recording from a PC without hardware shows the start of the bringup. Each `...` marks omitted lines.

```text
bringup-1  | started roslaunch server http://192.168.1.20:43309/
...
bringup-1  | NODES
bringup-1  |   /diffbot/
bringup-1  |     controller_spawner (controller_manager/spawner)
bringup-1  |     diffbot_base (diffbot_base/diffbot_base)
bringup-1  |     robot_state_publisher (robot_state_publisher/robot_state_publisher)
bringup-1  |     rosserial_base_controller (rosserial_python/serial_node.py)
bringup-1  |
bringup-1  | ROS_MASTER_URI=http://192.168.1.10:11311
bringup-1  |
bringup-1  | process[diffbot/rosserial_base_controller-1]: started with pid [52]
bringup-1  | process[diffbot/diffbot_base-2]: started with pid [53]
bringup-1  | process[diffbot/controller_spawner-3]: started with pid [54]
bringup-1  | process[diffbot/robot_state_publisher-4]: started with pid [55]
...
bringup-1  | [INFO] [1793227440.919570252]: ... Done Initializing DiffBot Hardware Interface
...
bringup-1  | [INFO] [1793227441.364928]: Connecting to /dev/ttyACM0 at 115200 baud
```

For a robot using the PC as master, check these lines in your own output.

- **`started roslaunch server`:** look for the address the Raspberry Pi advertises, for example the IP address set in [`ROS_IP`](setup.md#all-settings).
- **`ROS_MASTER_URI`:** look for the [ROS master's URI](#the-ros-master) on the PC, for example `http://192.168.1.10:11311`.
- **`NODES` and the `started` lines:** [`bringup.launch`](../../packages/imu/robot_localization.md#on-the-real-robot) lists the nodes, and the `started` lines report process starts. Look for [rosserial](../teensy-mcu.md#other-boards-such-as-an-arduino), the hardware interface [`diffbot_base`](../../packages/diffbot_base/index.md), the controller spawner and the robot state publisher. Check later lines for any process that exited.
- **`Connecting to /dev/ttyACM0`:** rosserial tries to open the Teensy's serial port. This line can appear even without a Teensy, as in this output.

*Requesting topics...* means rosserial has asked the Teensy about its topics. Look for *Setup publisher on …* for topics the firmware sends and *Setup subscriber on …* for topics the firmware receives. The controller spawner reports *Started controllers: joint_state_controller, mobile_base_controller*. Check message delivery separately below.

### 3. The topics carry data

A listed topic can be silent. Check for messages on your PC, in a terminal of the dev container with the [PC's network settings](setup.md#3-fixed-ip-addresses). Use [`rostopic`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rostopic) to check the arrival rate or read a message.

1. **The wheel encoders:** the topic [`/diffbot/measured_joint_states`](../../packages/imu/robot_localization.md#how-it-fits-together) comes from the Teensy. This command prints how many messages per second arrive:

    ```console
    rostopic hz /diffbot/measured_joint_states
    ```

    - **Messages arrive:** look for repeated `average rate:` lines. Remo's [bench check](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204) measured 20 Hz. The rate alone can't tell you whether the encoder values are right. Press `Ctrl+C`, then use `rostopic echo -n 1 /diffbot/measured_joint_states` to inspect one message's positions and velocities.
    - **No messages:** if the command waits with *does not appear to be published yet* or reports *no new messages*, press `Ctrl+C` and [check the publisher and the connection](troubleshooting.md#rostopic-hz-prints-no-new-messages-or-does-not-appear-to-be-published-yet).

2. **The odometry:** the controller publishes `/diffbot/mobile_base_controller/odom`. This command waits for one message.

    ```console
    rostopic echo -n 1 /diffbot/mobile_base_controller/odom
    ```

    - **It works when:** the command prints one message, with the robot's [`pose`](https://docs.ros.org/en/noetic/api/nav_msgs/html/msg/Odometry.html) and `twist`, and ends by itself.
    - **It doesn't work when:** nothing is printed. Then press `Ctrl+C`.

3. **The lidar:** check [`/diffbot/scan`]({{ robot_container_src_url }}/diffbot_bringup/launch/lidar.launch#L2-L9) only with a lidar and the ROS master on the PC. This command reports the rate at which scans arrive.

    ```console
    rostopic hz /diffbot/scan
    ```

    - **Messages arrive:** look for repeated `average rate:` lines, then press `Ctrl+C`.
    - **No messages:** press `Ctrl+C` and follow [No `/diffbot/scan`](troubleshooting.md#no-diffbotscan), even if the lidar container shows `Up`.

    To check the distances, keep the robot still. Run the following command once with a clear view and again with a target in the scan plane, at a distance between [`range_min`](https://github.com/ros-mobile-robots/rplidar_ros/blob/0c474e311f925f81ffba97313745f80a2de02e68/src/node.cpp#L78-L79) and `range_max`.

    ```console
    rostopic echo -n 1 /diffbot/scan
    ```

    Compare [`ranges`](https://github.com/ros-mobile-robots/rplidar_ros/blob/0c474e311f925f81ffba97313745f80a2de02e68/src/node.cpp#L81-L100) at the same angles in both scans. Look for distances in m to the target where the first scan showed a farther surface or no return. The [driver](https://github.com/ros-mobile-robots/rplidar_ros/blob/0c474e311f925f81ffba97313745f80a2de02e68/src/node.cpp#L85-L100) reports infinity for a missing return.

## Drive

!!! warning "Wheels off the ground first"
    Before the first drive command, put the robot on a block so that both wheels turn freely. Check that both wheels turn in the expected directions.

    With the [keyboard](#with-the-keyboard), press `k` to request zero speed. The zero command must reach the controller to take effect. With [`rostopic pub`](#with-a-command-for-a-straight-drive-and-one-for-a-turn), `Ctrl+C` ends publication. If the controller receives no further command for more than 0.5 s, it [targets zero speed](../../packages/diffbot_base/low-level.md#the-command-timeout). Acceleration limits still apply. In either case, watch both wheels until they stop.

    Put the robot on the floor only after confirming the directions and seeing both wheels stop. Leave free space around the robot and stay next to it. If the robot doesn't stop, lift the robot off its wheels.

    Two measurements on Remo with the wheels off the ground show how the motion can lag behind the command ([diffbot#168](https://github.com/ros-mobile-robots/diffbot/issues/168), with [the second measurement](https://github.com/ros-mobile-robots/diffbot/issues/168#issuecomment-6658892348) in a comment):

    - **A Teensy 3.2 with the firmware at commit [`1a3b547`](https://github.com/ros-mobile-robots/diffbot/tree/1a3b5476e1188565872b0bcc1a3d239d8b2ed529/diffbot_firmware), a forward speed command of $v$ = 0.3 m/s:** the wheels started 1 s to 1.5 s after the command. After the command went back to zero, the wheels kept turning for about 2 s.
    - **Remo's own Teensy 4.0 with the firmware at commit [`58cf789`](https://github.com/ros-mobile-robots/diffbot/tree/58cf789246e7c8086ddfe018313cddaa5376a6e7/diffbot_firmware), a command of $v$ = 0.2 m/s or a turn at a yaw rate of $\omega$ = 2.5 rad/s:** 3 s after the command went back to zero, the wheels still rotated at about 1.4 rad/s. The firmware log records the command sent to the motor driver for the PWM output. In three runs, that command reached zero after 4.6 s to 4.8 s. This logged value doesn't show when the wheels stood still.

    The 1.4 rad/s measurement describes wheel rotation. The examples below request a forward speed of $v$ = 0.1 m/s and a robot yaw rate of $\omega$ = 0.5 rad/s for a turn on the spot. Neither raised-wheel measurement used those speeds. The keyboard also offers reverse. After each stop, watch both wheels until they stand still and note how long that takes. How far the robot rolls on the floor after a stop hasn't been measured.

A node requests motion by publishing velocity commands on the topic [`/diffbot/mobile_base_controller/cmd_vel`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L356). A command is a message of the type [`geometry_msgs/Twist`](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html). The robot's controller, [`mobile_base_controller`](../../packages/imu/robot_localization.md#how-it-fits-together), uses two fields of this message:

- **`linear.x`:** the speed forward, $v$, in m/s. A negative value drives backward. The controller limits this speed to 0.3 m/s.
- **`angular.z`:** the turning speed, $\omega$, in rad/s. A positive value turns to the left, seen from above, and a negative value to the right. That's ROS's convention for rotations ([REP 103](https://www.ros.org/reps/rep-0103.html)).

??? info "The controller's limits in `diffbot_control.yaml`"
    These settings in [`diffbot_control.yaml`]({{ robot_container_src_url }}/diffbot_control/config/diffbot_control.yaml#L42-L54) limit the robot's linear and angular velocities and accelerations.

    ```yaml title="diffbot_control.yaml" linenums="42"
    --8<-- "{{ robot_container_src_raw }}/diffbot_control/config/diffbot_control.yaml:42:54"
    ```

The controller measures the [`cmd_vel_timeout`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L155) interval from the last command received. A network failure can trigger the timeout even while a publisher keeps sending. Even with a target of zero, the controller [applies the acceleration limits](../../packages/diffbot_base/low-level.md#the-command-timeout) as the robot slows down.

Use only one publisher at a time. Both methods below send commands 10 times per second. Run them on your PC, in a terminal of the dev container with the [PC's network settings](setup.md#3-fixed-ip-addresses).

### With the keyboard

[`teleop_twist_keyboard`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/teleop_twist_keyboard.py) turns key presses into velocity commands ([the tool's repository, with all keys and parameters](https://github.com/ros-teleop/teleop_twist_keyboard)). This command starts the tool for a slow first drive:

```console
rosrun teleop_twist_keyboard teleop_twist_keyboard.py \
  _speed:=0.1 _turn:=0.5 _repeat_rate:=10.0 _key_timeout:=0.6 \
  cmd_vel:=/diffbot/mobile_base_controller/cmd_vel
```

These settings control the requested speeds and how often the tool sends commands.

- **[`_speed:=0.1`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/teleop_twist_keyboard.py#L169):** requests $v$ = 0.1 m/s for forward motion. The tool's default is 0.5 m/s, more than the controller's limit.
- **[`_turn:=0.5`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/teleop_twist_keyboard.py#L170):** requests $\omega$ = 0.5 rad/s for a left turn. The tool's default is 1.0 rad/s.
- **[`_repeat_rate:=10.0`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/teleop_twist_keyboard.py#L171):** repeats the current command 10 times per second. Without periodic repeats, the tool sends an update for each key event. Terminal repeats count as events. The key timeout can also trigger a zero command.
- **[`_key_timeout:=0.6`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/teleop_twist_keyboard.py#L172):** the tool waits 0.6 s for another key event. The terminal sends no key release event.
- **[`cmd_vel:=…`]({{ robot_container_src_url }}/diffbot_bringup/launch/keyboard_teleop.launch#L4):** sends the commands to the controller's topic instead of the tool's default topic [`cmd_vel`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/teleop_twist_keyboard.py#L73).

The timing depends on the events that reach the terminal.

- **One tap:** with the settings above, the tool repeats a movement request for about 0.6 s after a tap unless another event arrives.
- **A held key:** each repeat restarts the wait. Enable key repeat and keep the delay before the first repeat and the gaps between repeats shorter than the [key timeout](https://github.com/ros-teleop/teleop_twist_keyboard#key-timeout).
- **After the last event:** about 0.6 s after the last press or repeat, the tool requests zero for both speeds and repeats that command 10 times per second. Press `k` to request zero immediately. Each zero command that reaches the controller restarts the controller's own timeout.

The movement keys request the following motions.

| Key | Request |
|:--|:--|
| `i` | Drive forward |
| `,` | Drive backward |
| `j` | Turn left on the spot |
| `l` | Turn right on the spot |
| `k` | Set both speeds to zero |

Press `k` to request a stop, then `Ctrl+C` to end the keyboard tool. Wait for both wheels to stand still before starting another publisher.

### With a command for a straight drive, and one for a turn

`rostopic pub` publishes a message that you write on the command line ([the ROS wiki's page on rostopic pub](https://wiki.ros.org/rostopic#rostopic_pub)). `-r 10` repeats the message 10 times per second, until `Ctrl+C` ends the command.

This command requests straight motion with $v$ = 0.1 m/s and zero turning speed.

```console
rostopic pub -r 10 /diffbot/mobile_base_controller/cmd_vel \
  geometry_msgs/Twist '{linear: {x: 0.1}}'
```

Press `Ctrl+C` to stop publishing the straight drive command. Watch both wheels and wait until they stop before starting the turn.

This command requests a left turn on the spot with $\omega$ = 0.5 rad/s and zero forward speed.

```console
rostopic pub -r 10 /diffbot/mobile_base_controller/cmd_vel \
  geometry_msgs/Twist '{angular: {z: 0.5}}'
```

Press `Ctrl+C` to stop publishing the turn command. Watch both wheels until they stop. Another publisher can keep the robot moving by sending commands before the [controller's timeout](#drive).

## Stop

On the Raspberry Pi, stop and remove the containers.

```console
docker compose down
```

Docker retains the image. [ROS's files](#ross-log-files) stay in the mounted host directory, `~/robot-data` by default. Removing the containers discards their remaining [Docker output](#what-the-containers-print). Rotation or container recreation can discard output earlier.

Shut down the Raspberry Pi with `sudo poweroff` before cutting power to avoid interrupting writes to the SD card.

## All commands

Run these commands on the Raspberry Pi in `~/diffbot/.docker/robot`. For an older clone or a change of image, [check the Compose files](versions.md#before-you-choose-an-image) first. Before a pull or start, run `docker compose config --images` in the same shell. Every line must match the intended image.

| Task | Command |
|:--|:--|
| Start a published image or apply [`.env` changes](setup.md#when-compose-reads-env) to a published image | `docker compose up -d` |
| Start [your own build](versions.md#start-your-own-build) or use a cached image [offline](#without-any-pc) | `docker compose up -d --pull never` |
| Do the containers run? | `docker compose ps -a` |
| Follow the output | `docker compose logs -f` |
| Stop | `docker compose down` |
| [Update the default](versions.md#update-the-default-image) after verifying the full `noetic` name | `docker compose pull --policy always && docker compose up -d` |
| Switch off | `docker compose down`, then `sudo poweroff` |

!!! warning "After the Teensy was reset, reflashed or unplugged"
    Restarting bringup starts a new odometry estimate. End the measurement run before taking the containers down. A container gets its devices when it starts. The kernel treats a reconnected Teensy as a new device that the running container can't see. Run `docker compose down`, then use the start command above for your image.

## On the robot alone

To [locate a connection problem](troubleshooting.md#check-a-registered-publisher), compare the results of the same ROS command in the PC's dev container and in the Raspberry Pi's running [`bringup`](setup.md#how-composeyaml-uses-the-settings) container. If the [ROS master](#the-ros-master) runs on the PC, even a topic lookup on the Raspberry Pi needs a network connection to the PC.

On the Raspberry Pi, run `rostopic list` in the bringup container.

```console
docker compose exec bringup /entrypoint.sh rostopic list
```

| Part | From | What the part does |
|:--|:--|:--|
| `docker compose` | Docker | Works on the containers that `compose.yaml` in the current folder describes |
| `exec` | Docker | Starts one more process in a container that already runs ([`docker compose exec`](https://docs.docker.com/reference/cli/docker/compose/exec/)) |
| `bringup` | `compose.yaml` | Selects the running container for the `bringup` service |
| [`/entrypoint.sh`]({{ robot_container_src_url }}/.docker/robot/entrypoint.sh) | The diffbot repository | The entrypoint script. The script loads ROS and the workspace, then runs the rest of the line |
| `rostopic list` | ROS | The command itself |

Use `/entrypoint.sh` after `exec bringup` to load ROS and the workspace for that process. Docker runs the script automatically for the container's main process. A process started with `exec` skips that step. Without the script, `rostopic list` can fail with this error.

```text
exec: "rostopic": executable file not found in $PATH
```

What works on the robot this way, and what doesn't:

- **Works:** [`rostopic`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rostopic), [`rosnode`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosnode), [`rosparam`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosparam), [`rosservice`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosservice) and [`rosbag`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosbag), and both ways to [drive](#drive), each after `docker compose exec bringup /entrypoint.sh`.
- **Doesn't work:** [rqt_console](#live-diagnostic-logs) and the other [rqt](https://github.com/ros-visualization/rqt/tree/0.5.5) tools. They aren't in the robot's Docker image, and the Raspberry Pi has no screen.
- **A shell:** `docker compose exec bringup /entrypoint.sh bash` opens a shell in the container, with ROS loaded.

### Without any PC

The Raspberry Pi can run the bringup with its own [ROS master](#the-ros-master). Before the first start, complete the [firmware, USB and device checks](#start). Run these steps on the Raspberry Pi in `~/diffbot/.docker/robot`. For an older clone, [update and check both Compose files](versions.md#before-you-choose-an-image) first.

If you plan to disconnect the Pi, arrange local terminal access before disconnecting. An SSH session needs the network. Finish steps 1 to 3 before disconnecting and start the robot only in step 4.

1. Stop the robot's containers, the lidar included, before you change the settings:

    ```console
    docker compose --profile lidar down
    ```

    Without this step, a lidar container from an earlier start stays. Compose doesn't stop that container once the lidar profile is gone from the settings.

2. Remove [`ROS_MASTER_URI`](setup.md#all-settings) and `COMPOSE_PROFILES` from [`.env`](setup.md#when-compose-reads-env). Run `unset ROS_MASTER_URI COMPOSE_PROFILES` in the Pi's shell.

    Before disconnecting, also remove `ROS_IP` and `ROS_HOSTNAME` from `.env` and run `unset ROS_IP ROS_HOSTNAME`. An old IP address or a hostname that stops resolving can make roslaunch stop with *Unable to contact my own server*.

    Check `docker compose config`. Look for `bringup` alone under `services`. Under `bringup` → [`environment`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L35-L38), `ROS_MASTER_URI` must be absent or `null`. For a disconnected Pi, `ROS_IP` and `ROS_HOSTNAME` must also be absent or `null`. Under `command`, check that `model:=remo` or `model:=diffbot` [matches your robot](setup.md#9-settings).

    [roslaunch](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch) starts a master in the bringup container. With the lidar profile enabled, both containers can try to start a master. In a [test without hardware]({{ robot_container_src_url }}/.docker/robot/README.md#L40), one container stopped in each of three starts.

3. Prepare the image while still connected. For your own build, select the local image with only steps 1 and 2 of [Start your own build](versions.md#start-your-own-build). Leave the containers stopped.

    On the Pi, run `docker compose config --images`. With only `bringup` enabled, expect one line. Check the full registry name and tag or digest for a published image, or `diffbot-robot:local` for your own build. If the name differs, correct `ROBOT_IMAGE` in `.env`, run `unset ROBOT_IMAGE` in the same shell and check again.

    The name alone doesn't tell you whether the Pi has a copy. Run [`docker image inspect <image>`]({{ robot_container_src_url }}/.github/workflows/robot_container.yml#L120), replacing `<image>` with that full name. Check that `Os` is `linux` and `Architecture` is `arm64`. You can reuse a matching copy.

    - **Published image:** if Docker reports that the image is missing or you want an update, run `docker compose pull --policy always` and wait for the download to succeed.
    - **Local image:** if the image is missing, [build or transfer the image](versions.md#your-own-build). After the build or transfer, repeat only steps 1 and 2 of Start your own build. Skip the registry pull.

    After a download, build or transfer, repeat the name and platform checks. Resolve any other errors or platform mismatches before disconnecting.

4. In the shell that will start the robot, repeat the checks from step 2 with `docker compose config` and check that `docker compose config --images` prints the name you verified in step 3. Repeat both checks after any new login. Clear conflicting exports and check again. Once all settings and names match, start the bringup without a download.

    ```console
    docker compose up -d --pull never
    ```

    Look for `bringup` alone with status `Up` in `docker compose ps -a`. The bringup's output should show `ROS_MASTER_URI=http://localhost:11311`.

## Logs

These diagnostic logs help you trace problems with the robot's nodes. To record sensor data, use [rosbag](../../packages/imu/noise-at-rest.md#record-the-imu-at-rest).

| Place | What the place holds | Retention or location |
|:--|:--|:--|
| [The containers' output](#what-the-containers-print) | What the bringup and the lidar driver print | Docker rotates the output and discards the remaining files when the container is removed or recreated |
| [ROS's log files](#ross-log-files) | Diagnostic output from [roslaunch](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch) and individual nodes | Until you delete them |
| [The node `rosout`](#live-diagnostic-logs) | Log messages sent by ROS nodes | The machine running the ROS master stores `rosout.log` |

### What the containers print

Docker's [local logging driver](setup.md#how-composeyaml-uses-the-settings) rotates each container's output. When the file limit is reached, Docker removes the oldest file to make room for a new one. Removing or recreating a container discards the rest of that container's output. [`docker compose logs`](#2-the-containers-output-shows-no-error) shows the output still available. Run this command on the Raspberry Pi to read just the bringup's output.

```console
docker compose logs bringup
```

### ROS's log files

[roslaunch](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch) and the nodes also write files under `/home/ros/.ros/log` inside the containers. A [bind mount](https://docs.docker.com/engine/storage/bind-mounts/) makes a Raspberry Pi folder available as `/home/ros/.ros`. The files survive container removal and recreation. In [`compose.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L39-L46), compare the host folder with its path inside the containers.

```yaml title="compose.yaml" linenums="39"
--8<-- "{{ robot_container_src_raw }}/.docker/robot/compose.yaml:39:46"
```

- **[`source`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L43) (line 43):** the Raspberry Pi folder, `~/robot-data` by default. [`ROBOT_DATA`](setup.md#all-settings) in the shell or [`.env`](setup.md#when-compose-reads-env) can select another folder.
- **[`target`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L44) (line 44):** the path inside the container. The path is the folder `.ros` in the home folder of the container's user `ros`. ROS writes its log files into the folder `log` below `.ros`.
- **[`create_host_path: false`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L46) (line 46):** Docker doesn't create a missing folder, for the reason in the comment. [Step 8](setup.md#8-the-folder-for-logs) of the setup creates the folder.

On the Raspberry Pi, find the `source` for the target `/home/ros/.ros` under `bringup` → `volumes` in `docker compose config`. Use the same shell and settings as at startup. Use that resolved host folder in both commands below. The example uses `/srv/my data`. Keep the quotes around paths with spaces.

Launches using the same running [`roscore`](#the-ros-master) share a run ID. Look for a directory with that ID under each machine's own ROS log folder. On the Raspberry Pi, list the run folders with the most recently modified first.

```console
ls -dt "/srv/my data/log/"*/
```

The listing shows full paths. Choose the run you want and skip the `latest` link. Copy only the final directory name, without the trailing slash, as the run ID. On the PC, substitute that ID for `<folder>` and use the Raspberry Pi's user name and address to copy the logs.

```console
scp -r "<user>@<robot-ip>:/srv/my data/log/<folder>" robot-logs
```

Inside the container, `latest` links to the newest run folder. The link uses the container path under `/home/ros/.ros/log`, which may have no counterpart on the host. Use the run ID when copying from the Raspberry Pi.

### Live diagnostic logs

The node [`rosout`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosout) starts with the ROS master and collects log messages sent by ROS nodes on the robot and the PC. In the PC's dev container, run [`rqt_console`](https://github.com/ros-visualization/rqt_console/tree/0.4.14) to view the messages live and filter by node or severity.

```console
rqt_console
```

The machine running the ROS master stores [`rosout.log`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosout/rosout.cpp#L73) in the run's log folder. With the master on your PC, look under `~/.ros/log` in the dev container. With the master in the bringup container, look in the [mounted log folder](#ross-log-files) on the Raspberry Pi.
