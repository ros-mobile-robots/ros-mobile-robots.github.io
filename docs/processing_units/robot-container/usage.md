# Start, Check and Stop

The [robot container](index.md) runs the robot's ROS nodes on the Raspberry Pi. This page shows how to start the containers, check that sensor messages arrive, drive the robot and stop the containers. With the [Raspberry Pi set up](setup.md), two commands start the robot in the usual configuration. The PC starts the ROS master and the Raspberry Pi starts the containers. A separate status check shows which containers are running.

## Start

Before the first start, flash the Teensy's firmware from your PC, as [Firmware Container](../../development/firmware-container.md#use-it) shows for each board. Connect the Teensy to the Raspberry Pi over USB and connect the lidar if you use one. [Check the device names](setup.md#7-stable-device-names) after connecting the devices.

These steps use the [ROS master on the PC](#the-ros-master). For a master on the Raspberry Pi, follow [Without any PC](#without-any-pc) instead.

1. **On your PC:** in a terminal of the [dev container](../../development/dev-container.md) with the PC's [`ROS_MASTER_URI`](setup.md#3-fixed-ip-addresses) and `ROS_IP` set, start the ROS master.

    ```console
    roscore
    ```

    Leave [`roscore`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch/scripts/roscore) running in its terminal. When the Raspberry Pi is configured to contact the PC's master and no master answers, the containers can stop with *unable to contact ROS master*.

2. **On the Raspberry Pi:** in an SSH session, change to the Compose folder. For [an older clone](#a-clone-from-before-the-published-image), update and check the files before choosing an image.

    ```console
    cd ~/diffbot/.docker/robot
    ```

    For a local build, follow [Start your own build](versions.md#start-your-own-build) and continue with step 3.

    For a published image, run `docker compose config --images` in this shell. Every line must match the full name you chose. The [default](versions.md#versions) is `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`. Once the names match, start the containers in the same shell.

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

If `docker compose config --images` shows `diffbot-robot:noetic`, [update the clone and check both Compose files](versions.md#before-you-choose-an-image). Then choose the [published default](versions.md#update-the-default-image), a [fixed version](versions.md#run-one-fixed-version) or [your own build](versions.md#your-own-build). You can start your chosen version directly. Continue with step 3 of [Start](#start) after the containers start.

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
| On your PC, in the dev container | [`roscore`](#the-ros-master), [`rostopic`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rostopic), [`rosrun`](https://github.com/ros/ros/blob/1.15.10/tools/rosbash/scripts/rosrun) and [`rqt_console`](#all-nodes-messages-live) | ROS's own tools |

The following names and settings come from the diffbot repository.

- **The services `bringup` and `lidar`:** defined in the repository's `compose.yaml`.
- **The settings:** Compose combines defaults, [`.env`](setup.md#when-compose-reads-env) and overrides from the Raspberry Pi's shell.
- **The script [`/entrypoint.sh`](#on-the-robot-alone):** part of the robot's Docker image.

Compose reads `compose.yaml` and `.env` from the folder where Compose is started. So run the `docker compose` commands in the folder `~/diffbot/.docker/robot`.

The ROS tools run on the PC because the PC has the screen. The robot's Docker image has ROS's command-line tools but no [rqt](https://github.com/ros-visualization/rqt/tree/0.5.5), and the Raspberry Pi runs without a screen. A shared ROS master lets the PC list the robot's topics. To receive messages, the PC's tools and the robot's nodes also need [network access in both directions](../ros-network-setup.md). [On the robot alone](#on-the-robot-alone) shows how to run the command-line tools on the Raspberry Pi instead.

### The ROS master

The ROS master is the program that every ROS node registers with when the node starts ([the ROS wiki's page on the Master](https://wiki.ros.org/Master)). The ROS master tells the nodes where the other nodes are. After that, the nodes send their messages to each other directly, as the figure above shows. The command [`roscore`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch/scripts/roscore) starts the ROS master.

The Raspberry Pi's nodes and the PC's tools must reach the same master. On the Raspberry Pi, run `docker compose config` in the shell you use to start the containers. Check [`ROS_MASTER_URI`]({{ robot_container_src_url }}/.docker/robot/env.example#L13-L16) under `bringup` → `environment` and look for the `lidar` service. An exported variable in that shell overrides [`.env`](setup.md#when-compose-reads-env).

| Raspberry Pi's effective `ROS_MASTER_URI` | Where the ROS master runs | Who starts the ROS master |
|:--|:--|:--|
| The PC's address, for example `http://192.168.1.10:11311` | On your PC, in the dev container | You, with `roscore`, before you start the robot |
| Not set | On the Raspberry Pi, in the bringup container | [roslaunch](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch), when the bringup starts |

This guide uses the first row for a robot with a lidar. Enable the [`lidar` profile](setup.md#all-settings) with `COMPOSE_PROFILES=lidar` on the Raspberry Pi only when the PC runs the master. For the second row, disable the profile in both the file and the shell to [run the bringup alone](#without-any-pc).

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

- **`IMAGE`:** the example uses a local image. With the [published default](versions.md#versions), look for `ghcr.io/ros-mobile-robots/diffbot-robot:noetic`.
- **`-a`:** short for `--all`. The list then also has containers that stopped. A stopped container shows `Exited` and a number, the exit code. The output of the stopped container tells why.
- **With the lidar profile enabled:** look for a second line for the service [`lidar`](setup.md#how-composeyaml-uses-the-settings).

### 2. The containers' output shows no error

`docker compose logs` is Docker Compose's own command for the output of a project's containers ([`docker compose logs`](https://docs.docker.com/reference/cli/docker/compose/logs/)). `-f` is short for `--follow`: the command keeps running and prints new lines as they come. On the Raspberry Pi:

```console
docker compose logs -f
```

Each line starts with the name of the container that printed the line. `Ctrl+C` ends the command, and the robot keeps running. The bringup's output starts like the following lines. Each `...` stands for lines that are left out here:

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

What to look for in this output:

- **`started roslaunch server`:** look for the Raspberry Pi's address from [`ROS_IP`](setup.md#all-settings).
- **`ROS_MASTER_URI`:** look for the address of the PC running the [ROS master](#the-ros-master).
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
    Before the first drive command, put the robot on a block so that both wheels turn freely. Check the direction of rotation. Request zero speed, then watch both wheels until they stand still. A zero command must reach the controller to take effect. If no command arrives for 0.5 s, the controller also targets zero. In either case the wheels can keep turning. Only put the robot on the floor after this check, with free space around the robot. Stay next to the robot. If the robot doesn't stop, lift the robot off its wheels.

    Two measurements on Remo with the wheels off the ground show how the motion can lag behind the command ([diffbot#168](https://github.com/ros-mobile-robots/diffbot/issues/168), with [the second measurement](https://github.com/ros-mobile-robots/diffbot/issues/168#issuecomment-6658892348) in a comment):

    - **A Teensy 3.2 with the firmware at commit [`1a3b547`](https://github.com/ros-mobile-robots/diffbot/tree/1a3b5476e1188565872b0bcc1a3d239d8b2ed529/diffbot_firmware), a command of 0.3 m/s:** the wheels started 1 s to 1.5 s after the command. After the command went back to zero, the wheels kept turning for about 2 s.
    - **Remo's own Teensy 4.0 with the firmware at commit [`58cf789`](https://github.com/ros-mobile-robots/diffbot/tree/58cf789246e7c8086ddfe018313cddaa5376a6e7/diffbot_firmware), a command of 0.2 m/s or a turn with 2.5 rad/s:** 3 s after the command went back to zero, the wheels still turned with about 1.4 rad/s. The motor command that the firmware logs, the value that it passes to the motor driver for the PWM output, reached zero after 4.6 s to 4.8 s, in three runs. This logged value doesn't show when the wheels stood still.

    The forward example requests 0.1 m/s and the turn example requests 0.5 rad/s on the spot. Neither raised-wheel measurement used those speeds. The keyboard also offers reverse. After each stop, watch both wheels until they stand still and note how long that takes. How far the robot rolls on the floor after a stop hasn't been measured.

A node requests motion by publishing velocity commands on the topic [`/diffbot/mobile_base_controller/cmd_vel`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L356). A command is a message of the type [`geometry_msgs/Twist`](https://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/Twist.html). The robot's controller, [`mobile_base_controller`](../../packages/imu/robot_localization.md#how-it-fits-together), uses two fields of this message:

- **`linear.x`:** the speed forward, $v$, in m/s. A negative value drives backward. The controller limits this speed to 0.3 m/s.
- **`angular.z`:** the turning speed, $\omega$, in rad/s. A positive value turns to the left, seen from above, and a negative value to the right. That's ROS's convention for rotations ([REP 103](https://www.ros.org/reps/rep-0103.html)).

??? info "The controller's limits in `diffbot_control.yaml`"
    These lines of [`diffbot_control.yaml`]({{ robot_container_src_url }}/diffbot_control/config/diffbot_control.yaml#L42-L54) limit the speeds and the accelerations that the controller passes on to the wheels:

    ```yaml title="diffbot_control.yaml" linenums="42"
    --8<-- "{{ robot_container_src_raw }}/diffbot_control/config/diffbot_control.yaml:42:54"
    ```

If the controller goes more than 0.5 s without receiving a command, the target velocities become zero. The [`cmd_vel_timeout`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L155) interval starts at the last received command. A network failure can trigger the timeout even while a publisher keeps sending. The controller [applies the acceleration limits](../../packages/diffbot_base/low-level.md#the-command-timeout) as the commanded wheel speeds approach zero.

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
- **[`_repeat_rate:=10.0`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/teleop_twist_keyboard.py#L171):** repeats the current command 10 times per second. Without this parameter, the tool sends one command per key press.
- **[`_key_timeout:=0.6`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/teleop_twist_keyboard.py#L172):** the tool waits 0.6 s for another key event. The terminal reports presses and repeats. The tool gets no release event.
- **[`cmd_vel:=…`]({{ robot_container_src_url }}/diffbot_bringup/launch/keyboard_teleop.launch#L4):** sends the commands to the controller's topic instead of the tool's default topic [`cmd_vel`](https://github.com/ros-teleop/teleop_twist_keyboard/blob/1.0.0/teleop_twist_keyboard.py#L73).

The timing depends on the events that reach the terminal.

- **One tap:** the tool repeats the motion command for about 0.6 s after the tap.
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

Press `Ctrl+C` and wait for both wheels to stand still before starting the turn.

This command requests a left turn on the spot with $\omega$ = 0.5 rad/s and zero forward speed.

```console
rostopic pub -r 10 /diffbot/mobile_base_controller/cmd_vel \
  geometry_msgs/Twist '{angular: {z: 0.5}}'
```

Press `Ctrl+C` to end the turn command and wait for both wheels to stand still. Ending `rostopic pub` stops the repeated messages. After 0.5 s without receiving a command, the [controller](#drive) targets zero speed. Other commands that reach the controller can keep the robot moving.

## Stop

On the Raspberry Pi, stop and remove the containers:

```console
docker compose down
```

`down` stops and removes the containers.

- **What stays:** the Docker image and [ROS's log files](#ross-log-files) in the mounted host folder, `~/robot-data` by default.
- **What goes:** the remaining [Docker output](#what-the-containers-print) for the removed containers. Rotation or container recreation can discard output earlier.

Before you switch the Raspberry Pi off, shut it down with `sudo poweroff`. Otherwise the power may go while the SD card is written to.

## All commands

Run these commands on the Raspberry Pi in `~/diffbot/.docker/robot`. For an older clone or a change of image, [check the Compose files](versions.md#before-you-choose-an-image) first. Before a pull or start, run `docker compose config --images` in the same shell. Every line must match the intended image.

| Task | Command |
|:--|:--|
| Start a published image or apply [`.env` changes](setup.md#when-compose-reads-env) to a published image | `docker compose up -d` |
| Start or restart [your own build](versions.md#start-your-own-build), or use a cached image [offline](#without-any-pc) | `docker compose up -d --pull never` |
| Do the containers run? | `docker compose ps -a` |
| Follow the output | `docker compose logs -f` |
| Stop | `docker compose down` |
| [Update the default](versions.md#update-the-default-image) after verifying the full `noetic` name | `docker compose pull --policy always && docker compose up -d` |
| Switch off | `docker compose down`, then `sudo poweroff` |

!!! warning "After the Teensy was reset, reflashed or unplugged"
    Run `docker compose down`, then use the start command above for your image. A container gets its devices when it starts. The kernel treats a reconnected Teensy as a new device that the running container can't see. A new start resets the odometry, so a measurement run ends there.

## On the robot alone

You can run ROS command-line tools inside the bringup container on the Raspberry Pi. Comparing the results with the PC's can help [locate a connection problem](troubleshooting.md#check-a-registered-publisher). If the [ROS master](#the-ros-master) runs on the PC, even a topic lookup on the Raspberry Pi needs a network connection to the PC.

This command runs `rostopic list` in the running bringup container. On the Raspberry Pi:

```console
docker compose exec bringup /entrypoint.sh rostopic list
```

| Part | From | What the part does |
|:--|:--|:--|
| `docker compose` | Docker | Works on the containers that [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) in the current folder describes |
| `exec` | Docker | Starts one more process in a container that already runs ([`docker compose exec`](https://docs.docker.com/reference/cli/docker/compose/exec/)) |
| `bringup` | `compose.yaml` | The name of the service, which says in which container |
| [`/entrypoint.sh`]({{ robot_container_src_url }}/.docker/robot/entrypoint.sh) | The diffbot repository | The entrypoint script. The script loads ROS and the workspace, then runs the rest of the line |
| `rostopic list` | ROS | The command itself |

The command has to name `/entrypoint.sh`. Docker runs this script by itself only for the container's main process, each time the container starts. For a process that `exec` adds later, Docker doesn't run the script. Without the script, ROS isn't loaded, and the command isn't found:

```text
exec: "rostopic": executable file not found in $PATH
```

What works on the robot this way, and what doesn't:

- **Works:** [`rostopic`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rostopic), [`rosnode`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosnode), [`rosparam`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosparam), [`rosservice`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosservice) and [`rosbag`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosbag), and both ways to [drive](#drive), each after `docker compose exec bringup /entrypoint.sh`.
- **Doesn't work:** [rqt_console](#all-nodes-messages-live) and the other [rqt](https://github.com/ros-visualization/rqt/tree/0.5.5) tools. They aren't in the robot's Docker image, and the Raspberry Pi has no screen.
- **A shell:** `docker compose exec bringup /entrypoint.sh bash` opens a shell in the container, with ROS loaded.

### Without any PC

The Raspberry Pi can run the bringup with its own [ROS master](#the-ros-master). Run these steps on the Raspberry Pi in `~/diffbot/.docker/robot`. For an older clone, [update and check both Compose files](versions.md#before-you-choose-an-image) first. If you also plan to disconnect the network, prepare the image while connected and use a terminal on the Raspberry Pi after disconnecting.

1. Stop the robot's containers, the lidar included, before you change the settings:

    ```console
    docker compose --profile lidar down
    ```

    Without this step, a lidar container from an earlier start stays. Compose doesn't stop that container once the lidar profile is gone from the settings.

2. Remove [`ROS_MASTER_URI`](setup.md#all-settings) and `COMPOSE_PROFILES=lidar` from [`.env`](setup.md#when-compose-reads-env). Run `unset ROS_MASTER_URI COMPOSE_PROFILES` in the starting shell. For a disconnected Raspberry Pi, also remove `ROS_IP` from `.env` and run `unset ROS_IP`. An address the Raspberry Pi no longer has can make roslaunch stop with *Unable to contact my own server*.

    Check `docker compose config`. Only `bringup` should appear under `services`. Check that the environment has no PC master address and, for a disconnected robot, no stale IP address. [roslaunch](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch) starts a master in the bringup container. With the lidar profile enabled, both containers can try to start a master. In a [test without hardware]({{ robot_container_src_url }}/.docker/robot/README.md#L40), one container stopped in each of three starts.

3. Make sure the image is on the Raspberry Pi before disconnecting.

    - **Published image:** check `docker compose config --images` in the same shell. Every line must match your chosen registry name and tag or digest. Run `docker compose pull` while connected and wait for the download to succeed.
    - **Local image:** [build or transfer the image](versions.md#your-own-build) first. Follow steps 1 and 2 of [Start your own build](versions.md#start-your-own-build). Every line must match `diffbot-robot:local`. Skip the registry pull.

4. In the starting shell, repeat `docker compose config` and `docker compose config --images`, especially after a new login. Clear any unwanted overrides and recheck. Once the settings and every image name match your choices, start the bringup without a download.

    ```console
    docker compose up -d --pull never
    ```

    Look for `bringup` alone with status `Up` in `docker compose ps -a`. The bringup's output should show `ROS_MASTER_URI=http://localhost:11311`.

## Logs

The robot's messages end up in three places:

| Place | What the place holds | How long that stays |
|:--|:--|:--|
| [The containers' output](#what-the-containers-print) | What the bringup and the lidar driver print | Docker rotates the output and discards the remaining files when the container is removed or recreated |
| [ROS's log files](#ross-log-files) | A file for [roslaunch](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch) and for each node | Until you delete them |
| [The node `rosout`](#all-nodes-messages-live) | All nodes' messages, live and in `rosout.log` | The file is in the ROS logs on the machine running the master |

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

On the Raspberry Pi, find the `source` for the target `/home/ros/.ros` under `bringup` → `volumes` in `docker compose config`. Use the same shell and settings as at startup. The next two commands show the default. For a custom mount, substitute the resolved absolute source path in both commands.

ROS groups the files by run ID, which the [ROS master](#the-ros-master) sets at startup. All starts under one `roscore` write into the same folder. To list the most recently modified folder on the Raspberry Pi, replace `~/robot-data` if needed.

```console
ls -dt ~/robot-data/log/*/ | head -1
```

On the PC, use the Raspberry Pi's user and address. Replace `<folder>` with the run ID to copy that run's logs. For a custom mount, replace `robot-data` after the colon with the absolute source path, including its initial `/`.

```console
scp -r <user>@<robot-ip>:robot-data/log/<folder> robot-logs
```

Inside the container, `latest` links to the newest run folder. The link uses the container path under `/home/ros/.ros/log`, which may have no counterpart on the host. Use the run ID when copying from the Raspberry Pi.

### All nodes' messages, live

Each node also sends its messages to the node [`rosout`](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosout). `rosout` starts together with the ROS master and collects the messages of all nodes, on the robot and on the PC. [rqt_console](https://github.com/ros-visualization/rqt_console/tree/0.4.14) shows them live in a window, with filters by node and by severity. rqt_console runs where the screen is. On your PC, in the dev container:

```console
rqt_console
```

`rosout` also writes the messages to [`rosout.log`](https://github.com/ros/ros_comm/blob/25d371664e34ec9d26ee331434de9a38c412c890/tools/rosout/rosout.cpp#L73) in the run's log folder on the computer that runs the ROS master. With the master on your PC, look under `~/.ros/log` in the dev container. With the master in the bringup container, look in the [mounted log folder](#ross-log-files) on the Raspberry Pi.
