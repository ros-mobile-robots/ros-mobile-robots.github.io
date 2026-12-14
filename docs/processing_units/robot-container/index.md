# Robot Container

A [Docker](https://docs.docker.com/get-started/docker-overview/) image packages ROS Noetic and the robot's compiled software. Docker starts a container from that image on the robot's Raspberry Pi 4 B. By default, the Pi downloads the image from GitHub's registry if the image is missing. You can also [build your own image](versions.md#your-own-build) to run changes from your clone.

- **To set up a new Raspberry Pi:** [Set Up the Raspberry Pi](setup.md), once, from the empty microSD card to the settings.
- **To start a Raspberry Pi that is set up:** [Start, Check and Stop](usage.md), each time you use the robot.

This image runs ROS Noetic on Ubuntu 20.04, whose standard support ended in May 2025 ([ROS Setup](../ros-setup.md)). The Raspberry Pi itself runs Ubuntu Server 24.04, which also supports the proposed move to ROS 2 Jazzy ([diffbot#136](https://github.com/ros-mobile-robots/diffbot/issues/136)).

!!! note "ROS Noetic itself gets no more updates"
    Noetic reached its end of life on 31 May 2025. Its packages receive no more updates. Updates to Ubuntu Server 24.04 on the Pi leave the container's Noetic installation unchanged.

!!! warning "Experimental: checked on a stand, not yet on the floor"
    - **What CI checks:** [continuous integration (CI)](../../development/ci.md) tests the arm64 and amd64 builds without hardware ([How it's tested](image.md#how-its-tested)).
    - **What ran on a robot:** on 31 October 2026, Remo's Raspberry Pi 4 B, with Ubuntu Server 24.04.5, Docker Engine 29.9.2 and Docker Compose v5.6.1, built the image itself from the diffbot repository's commit [`3541965`](https://github.com/ros-mobile-robots/diffbot/commit/3541965496d50ce629e00054e8d3acd12e4beed5), in 14 min 20 s. The bringup container, which runs the robot's nodes, then connected to a Teensy 3.2, the robot's [microcontroller](../teensy-mcu.md), with the [ROS master](usage.md#the-ros-master) on the Raspberry Pi. With Remo raised on a stand, the wheels responded to forward, reverse, left-turn and right-turn commands sent by hand (teleop), as [the bench checks in diffbot#160](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204) record.
    - **How the card was written:** the test used Ubuntu's preinstalled server image with a cloud-init file for the first-boot settings (hostname, user, SSH, time zone and keyboard).
    - **What remains untested:** the registry download on the Raspberry Pi, setup with Raspberry Pi Imager, lidar scans and driving on the floor. No lidar was connected. [diffbot#109](https://github.com/ros-mobile-robots/diffbot/issues/109) tracks the robot test with teleop and the lidar.

    The native setup, [Raspberry Pi Setup](../rpi-setup.md) and [ROS Setup](../ros-setup.md), stays documented as the alternative.

## Where the robot's software comes from

Trace the default path down the figure, from a qualifying change in the diffbot repository through GitHub's registry to the containers on the Raspberry Pi.

<figure markdown>

```mermaid
graph TB
  subgraph GH [GitHub]
    BUILD[CI builds the image twice:<br/>for arm64 and for amd64]
    TEST[Smoke test of each build,<br/>without hardware]
    BUILD --> TEST
  end
  REG[GitHub's registry:<br/>both builds under<br/>one image name]
  PULL[Raspberry Pi:<br/>docker compose up]
  B[bringup<br/>container]
  L[lidar container]
  TEST -->|Eligible push or manual<br/>run on noetic-devel<br/>after both builds pass| REG
  REG -->|download arm64<br/>if missing| PULL
  PULL -->|starts| B
  PULL -->|only with the<br/>lidar profile| L
```

<figcaption>The robot's software, from the repository to the Raspberry Pi</figcaption>
</figure>

The default path has five steps.

1. **[CI](../../development/ci.md) builds one image for each processor architecture:** arm64 for the Raspberry Pi and amd64 for a PC. The [workflow](image.md#how-its-tested) selects changes by file path and also runs on request.
2. **CI tests each build without hardware:** the [smoke test](image.md#the-smoke-test) starts Remo's bringup and looks for two lines reporting running controllers.
3. **The publisher labels both builds:** only a qualifying push or manual run on `noetic-devel` can [publish](image.md#how-its-published), and both builds must pass first. GitHub's registry stores the images under [`ghcr.io/ros-mobile-robots/diffbot-robot`](versions.md#versions). A tag is a label for an image version. The publisher gives both builds a [shared tag containing the commit ID](versions.md#run-one-fixed-version).
4. **The Raspberry Pi downloads its build if missing:** by default, the Pi requests the version labeled `noetic`. If publication stops before that label moves, the Pi can still download the earlier version. [`docker compose up`](usage.md#start) downloads the arm64 image only if the Pi has no copy. Later starts reuse that copy until you [update the image](versions.md#update-the-default-image).
5. **Docker starts the containers:** the bringup container runs the robot's nodes. With the [lidar profile](setup.md#9-settings) enabled, a second container runs the lidar driver.

## How it fits together

The figure shows a robot with the lidar profile enabled and the ROS master on the PC. Trace the path from the dev container over the network to the bringup container, then over USB to the Teensy.

<figure markdown>

```mermaid
graph TB
  subgraph PC [Your PC]
    DEV[Dev container:<br/>roscore, RViz,<br/>teleop, navigation]
  end
  subgraph PI [Raspberry Pi in the robot]
    B[bringup container:<br/>hardware interface,<br/>controllers, rosserial]
    L[lidar container:<br/>rplidar_ros,<br/>optional]
  end
  T[Teensy:<br/>motors, encoders]
  S[Lidar]
  DEV ---|ROS over<br/>Wi-Fi or LAN| B
  DEV ---|ROS| L
  B ---|USB| T
  L ---|USB| S
```

<figcaption>What is connected to what while the robot runs</figcaption>
</figure>

On Remo and DiffBot, the Raspberry Pi runs Ubuntu Server 24.04 and Docker. The bringup container connects to the Teensy over USB. With the [lidar profile](setup.md#9-settings) enabled, a second container from the same image connects to the lidar over USB. The containers exchange ROS messages with your PC in both directions. Use the PC to flash the Teensy separately.

The table lists the software on each device and where to find its setup instructions.

| Where | What runs there | Explained in |
|:--|:--|:--|
| Your PC | The [dev container](../../development/dev-container.md) with ROS Noetic, Gazebo and RViz, and usually the ROS master ([`roscore`](usage.md#the-ros-master)) | [Set Up Your PC](../../getting-started/set-up-your-pc.md), [ROS Network Setup](../ros-network-setup.md) |
| The Raspberry Pi, the robot's computer | Ubuntu Server 24.04 and Docker Engine, the udev rules for the serial devices, the diffbot repository with the settings, and a folder for ROS logs | [Set Up the Raspberry Pi](setup.md) |
| The robot containers, on the Raspberry Pi | ROS Noetic and the robot's packages: the bringup with the hardware interface, the controllers and [rosserial](../teensy-mcu.md#other-boards-such-as-an-arduino), the robots' URDF models and the lidar driver | [Start, Check and Stop](usage.md), [Versions and Your Own Build](versions.md), [Image and Tests](image.md) |
| The Teensy | The firmware that drives the motors and reads the encoders | [Firmware Container](../../development/firmware-container.md#use-it): build and flash it from the PC before the first start |

## The pages of this section

1. [Set Up the Raspberry Pi](setup.md): once, from the empty microSD card to the settings.
2. [Start, Check and Stop](usage.md): each time you use the robot, and where its logs are.
3. [Versions and Your Own Build](versions.md): how to update the robot's Docker image, how to stay on one version, and how to build the image yourself.
4. [Troubleshooting](troubleshooting.md): what you might see, how to find the cause, and how to fix it.
5. [Image and Tests](image.md): how the Docker image is built, what takes its space, and how CI tests it.

## Limitations and planned work

- **The camera:** the Raspberry Pi camera driver, [`raspicam_node`](../../packages/raspicam_node.md), needs the Raspberry Pi's legacy camera stack, which current operating systems no longer have. A driver for libcamera is planned in [diffbot#111](https://github.com/ros-mobile-robots/diffbot/issues/111).
- **I2C and GPIO on the Raspberry Pi:** the containers don't get the Raspberry Pi's I2C bus and GPIO pins yet. The current robots don't need them: the motor driver and the optional IMU connect to the Teensy, which reaches the Raspberry Pi over USB ([Processing Units](../index.md)). Parts on the Raspberry Pi's own pins wouldn't work in the containers yet, such as the Grove motor driver of earlier DiffBot versions or the ultrasonic ranger ([Hardware Interfaces](../hardware-interfaces.md)).
- **Starting at boot:** start the robot after logging in, as in [Start, Check and Stop](usage.md#start). For automatic startup with a PC master, the Pi would need to wait for the devices, network, clock synchronization and the master. Docker's restart policy alone can't handle a missing device. Automatic startup needs its own tests.
- **A smaller Docker image:** [`diffbot_description`]({{ robot_container_src_url }}/diffbot_description/package.xml#L64-L67) and [`remo_description`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/package.xml#L60) declare RViz as a dependency, because they have launch files that open RViz. The [image includes RViz and its graphics libraries](image.md#what-takes-the-space) even though RViz runs on the PC. Husky, for example, keeps its RViz launch files in a package of their own, [`husky_viz`](https://github.com/husky/husky/blob/noetic-devel/husky_viz/package.xml), and its description package doesn't declare RViz. A similar split would let both description packages drop their direct RViz dependencies. Other dependencies could still bring in RViz. Check the full dependency tree of the resulting image to find out.
