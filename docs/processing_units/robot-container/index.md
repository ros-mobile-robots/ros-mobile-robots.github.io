# Robot Container

The robot's computer, a Raspberry Pi 4 B, can run ROS Noetic in a [Docker](https://docs.docker.com/get-started/docker-overview/) container instead of a native installation. ROS Noetic needs Ubuntu 20.04, whose standard support ended in May 2025 ([ROS Setup](../ros-setup.md)). With the container, the Raspberry Pi runs a current operating system, Ubuntu Server 24.04, and the container brings Ubuntu 20.04 and ROS Noetic along. Ubuntu 24.04 is also the OS of ROS 2 Jazzy, the planned next ROS version for the robots ([diffbot#136](https://github.com/ros-mobile-robots/diffbot/issues/136)), so the SD card doesn't have to be set up again for it.

!!! note "ROS Noetic itself gets no more updates"
    The container doesn't make ROS Noetic supported again. Noetic reached its end of life on 31 May 2025, and its packages get no more updates. What gets updates is the operating system around it, Ubuntu Server 24.04 on the Raspberry Pi.

!!! warning "Experimental: checked on a stand, not yet on the floor"
    CI builds the image for arm64, the Raspberry Pi's processor architecture, and tests it without hardware ([How it's tested](image.md#how-its-tested)). On 2026-10-31, the container ran on Remo's Raspberry Pi 4 B, with Ubuntu Server 24.04.5, Docker Engine 29.9.2 and Docker Compose v5.6.1, in an image that the Raspberry Pi built from the diffbot repository at [`3541965`](https://github.com/ros-mobile-robots/diffbot/commit/3541965496d50ce629e00054e8d3acd12e4beed5). With Remo on a stand and its wheels off the ground, teleop turned the wheels forward, backward, left and right, as [the bench checks' results in diffbot#160](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204) record. The card was written from Ubuntu's preinstalled server image, with a cloud-init file for the first-boot settings (hostname, user, SSH, time zone and keyboard), not with Imager. Driving on the floor and the lidar's scans are open in [diffbot#109](https://github.com/ros-mobile-robots/diffbot/issues/109): no lidar was connected. The native setup, [Raspberry Pi Setup](../rpi-setup.md) and [ROS Setup](../ros-setup.md), stays documented as the alternative.

## How it fits together

```mermaid
graph LR
  subgraph PC [Your PC]
    DEV[Dev container:<br/>roscore, RViz,<br/>teleop, navigation]
  end
  subgraph ROBOT [The robot: Remo or DiffBot]
    subgraph PI [Raspberry Pi]
      B[bringup container:<br/>hardware interface,<br/>controllers, rosserial]
      L[lidar container:<br/>rplidar_ros, optional]
    end
    T[Teensy:<br/>motors, encoders]
    S[Lidar]
  end
  DEV ---|ROS over Wi-Fi or LAN,<br/>both directions| B
  DEV ---|ROS| L
  B ---|USB serial| T
  L ---|USB serial| S
  DEV -.->|firmware, flashed<br/>from the PC| T
```

The robot is Remo or DiffBot, with its Raspberry Pi, its Teensy and, if it has one, its lidar. The Raspberry Pi runs Ubuntu Server 24.04 and Docker, and two containers, both from the same image: the bringup and the lidar. They talk ROS with your PC over the network, in both directions, and to the Teensy and the lidar over USB. The Teensy's firmware isn't part of the container: you flash it from the PC.

What runs where, and which page explains it:

| Where | What runs there | Explained in |
|:--|:--|:--|
| Your PC | The [dev container](../../development/dev-container.md) with ROS Noetic, Gazebo and RViz, and usually the ROS master (`roscore`) | [Set Up Your PC](../../getting-started/set-up-your-pc.md), [ROS Network Setup](../ros-network-setup.md) |
| The Raspberry Pi, the robot's computer | Ubuntu Server 24.04 and Docker Engine, the udev rules for the serial devices, the diffbot repository with the settings, and a folder for ROS logs | [Set Up the Raspberry Pi](setup.md) |
| The robot containers, on the Raspberry Pi | ROS Noetic and the robot's packages: the bringup with the hardware interface, the controllers and rosserial, the robot models and the lidar driver. Docker builds their image on the Raspberry Pi, from the diffbot repository | [Start, Check and Stop](usage.md), [Image and Tests](image.md) |
| The Teensy | The firmware that drives the motors and reads the encoders | [Microcontroller](../teensy-mcu.md): flash it from the PC before the first start |

## The pages of this section

1. [Set Up the Raspberry Pi](setup.md): once, from the empty microSD card to the settings.
2. [Start, Check and Stop](usage.md): each time you use the robot, and where its logs are.
3. [Troubleshooting](troubleshooting.md): what you might see, how to find the cause, and how to fix it.
4. [Image and Tests](image.md): how the image is built, what takes its space, and how CI tests it.

## Limitations and planned work

- **Ready-made images.** Today the Raspberry Pi builds the image itself. CI could publish the images it builds, so the robot only downloads them, and a known version could be installed again.
- **The camera.** The Raspberry Pi camera driver, `raspicam_node`, needs the Raspberry Pi's legacy camera stack, which current operating systems no longer have. A driver for libcamera is planned in [diffbot#111](https://github.com/ros-mobile-robots/diffbot/issues/111).
- **I2C and GPIO on the Raspberry Pi** aren't passed into the containers yet. The current robots don't need them: the motor driver and the optional IMU connect to the Teensy, which reaches the Raspberry Pi over USB ([Processing Units](../index.md)). Parts on the Raspberry Pi's own pins wouldn't work in the containers yet, such as the Grove motor driver of earlier DiffBot versions or the ultrasonic ranger ([Hardware Interfaces](../hardware-interfaces.md)).
- **Starting at boot.** For now, start the robot with the command in [Start, Check and Stop](usage.md#start) after logging in. An automatic start needs the Teensy, the network, the synchronized clock and the PC's ROS master when the Raspberry Pi boots. Docker's restart policy alone can't handle a missing device, so this needs its own tests.
- **A smaller image.** `diffbot_description` and `remo_description` declare RViz as a dependency, because they have launch files that open RViz. So the image contains RViz with its graphics libraries, about 0.7 GB, which the robot never shows ([What takes the space](image.md#what-takes-the-space)). Husky, for example, keeps its RViz launch files in a package of their own, [`husky_viz`](https://github.com/husky/husky/blob/noetic-devel/husky_viz/package.xml), and its description package doesn't declare RViz. The same split here would leave RViz out of the image.
