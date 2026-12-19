---
title: Components of an Autonomous Differential Drive Mobile Robot
permalink: /projects/diffbot/components/
excerpt: "The required components of an autonomous differential drive equipped to satisfy the requirements of the ROS Navigation Stack."
categories: [robotics]
tags: [2wd, differential drive, robot, ros, noetic, raspberry, pi, autonomous, sensors, components]
description: "Parts list (BOM) for Remo, a 3D-printed differential drive robot for ROS, with Raspberry Pi 4 B, Teensy, RPLiDAR and DG01D-E motors. The page also covers DiffBot's hardware."
---

Use this page to choose parts for Remo or DiffBot. Remo is a mobile robot with a 3D-printed frame you can modify. [Remo's design](https://github.com/ros-mobile-robots/remo_description/blob/ab75923ddcffd4c7f9bc68ba662ffd2713599d9e/README.md) is based on [NVIDIA's JetBot](https://github.com/NVIDIA-AI-IOT/jetbot). DiffBot uses the acrylic plate from a robot car kit. [Robot Base](#robot-base) compares the two frames.

Both robots use [differential drive](theory/modeling-control/modeling-differential-drive-robot.md). Each drive wheel has its own [DG01D-E motor with an encoder](#motor-and-wheel-encoder). Each robot turns when one drive wheel rolls faster than the other or when the wheels roll in opposite directions.

The bill of materials (BOM) lists the main parts and quantities for one Remo, including a Raspberry Pi 4 B and a Teensy microcontroller. Choose **one** of the two RPLiDAR laser scanners in the table. [Assembly Hardware](#assembly-hardware) lists the screws and threaded inserts separately. The [Components table](#components) covers both robots and includes parts from older designs.

## BOM for REMO Robot

--8<-- "includes/affiliate-note.md"

The following figure shows a 3D-printed Remo robot together with its components that
satisfy the requirements for the ROS Navigation Stack. These parts are introduced next:

<figure>
    <a href="{{ asset_dir }}/remo/remo_front_side.jpg"><img src="{{ asset_dir }}/remo/remo_front_side.jpg"></a>
    <figcaption>Remo prototype.</figcaption>
</figure>

Bill of Materials (BOM) for [REMO robot](packages/remo_description.md):

{{ parts_list("remo") }}

### USB Wi-Fi Dongle (optional)

For improved connectivity use a Wi-Fi USB dongle.

|  **Part** | **Quantity** | **Cost** | **URL** | **Notes** |
| --- | --: | --: | --- | --- |
| WiFi Dongle - TP-Link Archer T2U Nano | 1 | $17.99 | [Amazon.us][amazon_wifi_t2u_nano_us], [Amazon.de][amazon_wifi_t2u_nano_ger] | RTL8811AU chipset |
| WiFi Dongle - TP-Link Archer T3U | 1 | $18.99 | [Amazon.us][amazon_wifi_t3u_us], [Amazon.de][amazon_wifi_t3u_ger] | RTL8812AU chipset |
| WiFi Dongle - TP-Link Archer T3U Plus | 1 | $19.99 | [Amazon.us][amazon_wifi_t3u_plus_us], [Amazon.de][amazon_wifi_t3u_plus_ger] | RTL8811AU chipset |


### Camera Modules (optional)

The camera modules are currently optional. SLAM, localization and navigation is currently laser based.
Get a camera in case you plan to do applications such as object detection, visual graph based SLAM methods, etc.

| **Part**                | **Quantity** | **Cost** | **Store** | **Notes** |
|:------------------------|:------------:| --- |  --- |  --- |
| Raspi Camera Module V2, 8 MP, 1080p | 1 | $ | [Amazon.com][amazon_rpi_cam_v2_us], [Amazon.de][amazon_rpi_cam_v2_ger] | |
| OAK-1 | 1 | $149 | [OpenCV.ai](https://store.opencv.ai/products/oak-1) | |
| OAK-D | 1 | $199 | [OpenCV.ai](https://store.opencv.ai/products/oak-d) | |
| OAK-D Lite | 1 | -- | [OpenCV.ai](https://store.opencv.ai/products/oak-d-lite) | Will be released |


### Assembly Hardware

You need the following parts to build REMO. They come in packs, so order the quantity you need for the number of REMOs you are going to build.

|  **Part** | **Qty per REMO** | **Qty per pack** | **Cost per REMO** | **URL** | **Notes** |
| --- | --- | --: | --: | --: | --- |
|  Adhesive pads | 2 | 48 | $0.14 |  | optional |
|  Velcro strap | 2 | 48 | $0.14 |  | To fix the battery pack and the breadboard |
|  M2 screw (self tapping) | 22 | 100 | $1.42 | [Amazon][amazon_m2x10_self_tapping_screw_ger]  | 8mm long, self tapping; 4 more if you screw the camera into its adapter |
|  M2 screw | 8 | 60 | $0.94 | [Amazon][amazon_m2_m3_m4_screw_assortment_ger] | 8mm long, for the deck and the Raspberry Pi |
|  M3 screw | 4 | 20 | -- | [Amazon.de][amazon_m3_screw_nut_set_ger] | 25mm long, to fix the motors to the base frame; from a 280-piece M3 set |
|  M3 screw | 4 | 20 | -- | [Amazon.de][amazon_m3_screw_nut_set_ger] | 6mm long, to fix the LiDAR to its platform; same set |
|  M3 nut | 4 | 100 | -- | [Amazon.de][amazon_m3_screw_nut_set_ger]  | To fix the motors to the base frame; same set, which has 20 screws of each length (4–25 mm) and 100 nuts |
|  M2 Brass threaded inserts | 8 | 100 | $0.48 | [Amazon][amazon_threaded_inserts_ger] | 4 in the chassis posts, 4 in the deck for the Raspberry Pi |
|  Jumper wires | 4 | 40 | $0.13 | [Amazon][amazon_jumper_wires_ff_us] | Female-female, ~20cm |

### Optional parts

| **Part** | **Quantity** | **Cost** | **Store** | **Notes** |
| --- | --: | --: | --- | --- |
| Jetson Nano | 1 |  $99.00 | [NVIDIA](https://developer.nvidia.com/embedded/buy/jetson-nano-devkit)  |  |
| *PiOLED* display | 1 | $14.95 | [Adafruit](http://adafru.it/3527), [Amazon][amazon_pioled_us] |  |
| *PiOLED* header | 1 | $5.95 | [Adafruit](http://adafru.it/1541), [Amazon][amazon_header_2x20_right_angle_us], [Sparkfun](https://www.sparkfun.com/products/12792) | 2x(3+) right angle male |


## Components

The following shows a more detailed part list and assembly of the robot platform and the components.

--8<-- "includes/affiliate-note.md"

| Category     | Hardware          | Part Number                                       | Data Sheet & Info       |
|:------------:|:-----------------:|:-------------------------------------------------:|:-----------------------:|
| Accessories                                 |
|              | Case for Raspberry Pi 4 B | Slim acrylic case for Raspberry Pi 4, stackable, rainbow/transparent                          | [BerryBase](https://www.berrybase.de/en/new/slim-acrylic-case-for-raspberry-pi-4-stackable-rainbow) |
|              | Micro SD Card     | SanDisk 64GB Class 10                             | [Amazon.com][sandisk_64gb_us], [Amazon.de][sandisk_64gb_ger]; [Raspberry Pi Setup](processing_units/rpi-setup.md) for the image |
|              | Robot Car Kit 2WD (plate, caster, two wheels, battery holder and mounting plate) | [robot05](https://joy-it.net/en/products/robot05) | [Instructions manual](https://joy-it.net/files/files/Produkte/robot05/Robot05-Anleitung.pdf) |
|              | Power bank        | Intenso Powerbank S10000                          | [Intenso](https://www.intenso.de/en/products/powerbanks/powerbank-s10000) |
| Actuator                                                                                  |
|              | (Deprecated) Gearbox motor     | DC Gearbox motor - "TT Motor" - 200RPM - 3 to 6VDC, without encoder; DiffBot's first version | [Adafruit](https://www.adafruit.com/product/3777) |
|              | DG01D-E Motor with encoder | DG01D-E Hobby motor with quadrature encoder, in DiffBot and Remo | [Sparkfun](https://www.sparkfun.com/products/16413) |
| Board                                                                                    |
|              | Raspberry Pi 4 B  | Raspberry Pi 4 B - 4 GB                           | [OEM Website](https://www.raspberrypi.org/products/raspberry-pi-4-model-b/) |
| Cables                                                                                   |
|             | Jumper - Female to Female |                                           |                         |
|              | Jumper - Male to Male     |                                           |                         |
|              | Micro USB - USB Cable     |                                           |                         |
|              | Camera extension cable    |                                           |                         |
|              | I2C 4 pin cable           |                                           |                         |
| Electronics                                                                                    |
|              | Fan                       | Fan 30x30x7mm 5V DC with Dupont connector | [BerryBase](https://www.berrybase.de/en/raspberry-pi-co/raspberry-pi/components/fan-30x30x7mm-5v-dc-with-dupont-connector) | 
|              | I2C motor driver          | Grove - I2C Motor Driver                  | [Seeed Studio](http://wiki.seeedstudio.com/Grove-I2C_Motor_Driver_V1.3/) |
|              | I2C Hub                   | Grove - I2C Hub                           | [Seeed Studio](http://wiki.seeedstudio.com/Grove-I2C_Hub/) |
| Human Machine Interface                   |
|              | OLED Display   | Grove OLED Display 0.96"                  | [Seeed Studio](http://wiki.seeedstudio.com/Grove-OLED_Display_0.96inch/) |
|              | LED Ring                  | NeoPixel Ring 12x5050 RGB LED             |  [Adafruit](https://www.adafruit.com/product/1643) |
| Sensors                                                                                   |
|              | Camera module             | Raspberry Pi - camera module v2.1         | [Raspberry Pi](https://www.raspberrypi.org/documentation/usage/camera/) |
|              | Ultrasonic ranger         | Grove - Ultrasonic Ranger                 | [Seeed Studio](http://wiki.seeedstudio.com/Grove-Ultrasonic_Ranger/) | 
|              | IMU                       | Adafruit 9-DOF Absolute Orientation IMU Fusion Breakout - BNO055 | [Adafruit](https://www.adafruit.com/product/2472) |
|              | Odometry                  | The quadrature encoders in the DG01D-E motors | [Motor and Wheel Encoder](#motor-and-wheel-encoder) |
|              | (Deprecated) Speed sensor | Joy-IT - LM393 Speed Sensor with H206 slot-type opto interrupter, for the TT motors without encoder | [Joy-IT](https://joy-it.net/en/products/SEN-Speed) |

Order list

--8<-- "includes/affiliate-note.md"

| Part                    | Store |
|:------------------------|:---------------------------------------------------------------------------:|
| Raspberry Pi 4 B (4 Gb) | [Amazon.com][amazon_rpi_4_model_b_us], [Amazon.de][amazon_rpi_4_model_b_ger] |
| SanDisk 64 GB SD Card Class 10 | [Amazon.com][sandisk_64gb_us], [Amazon.de][sandisk_64gb_ger] |
| Robot Smart Chassis Kit (plate, caster, two wheels and battery holder) | [Amazon.com][amazon_robot_car_chassis_us], [Amazon.de][amazon_robot_car_chassis_ger] |
| DG01D-E Hobby Motor with encoder (2) | [Amazon.com][amazon_hobby_motor_us], [Amazon.de][amazon_hobby_motor_ger] |
| SLAMTEC RPLidar A2M8 (12 m) | [Amazon.com][amazon_rplidar_a2m8_us], [Amazon.de][amazon_rplidar_a2m8_ger] |
| Grove Ultrasonic Ranger | [Amazon.com][amazon_grove_ultrasonic_us] |
| Raspi Camera Module V2, 8 MP, 1080p | [Amazon.com][amazon_rpi_cam_v2_us_b01er2skfs], [Amazon.de][amazon_rpi_cam_v2_ger] |
| Grove Motor Driver | [seeedstudio.com](https://www.seeedstudio.com/Grove-I2C-Motor-Driver-with-L298.html), [Amazon.de][amazon_grove_motor_driver_ger] |
| I2C Hub | [seeedstudio.com](https://www.seeedstudio.com/Grove-I2C-Hub.html), [Amazon.de][amazon_grove_i2c_hub_ger] |


Additional (Optional) Equipment

| Part                                   | Store |
|:---------------------------------------|:------------------------------------:|
| PicoScope 3000 Series Oscilloscope 2CH | [Amazon.de][amazon_picoscope_3203d_ger] |
| VOLTCRAFT PPS-16005                    | [Amazon.de][amazon_voltcraft_pps16005_ger] |

## Board - Raspberry Pi 4 B

The main processing unit of the robot is a [Raspberry Pi 4 B](https://www.raspberrypi.org/products/raspberry-pi-4-model-b/) 
with 4 GB of RAM. 

<figure class="half">
    <a href="{{ asset_dir }}/components/raspberry-pi-4.jpg"><img src="{{ asset_dir }}/components/raspberry-pi-4.jpg"></a>
    <a href="{{ asset_dir }}/components/raspberry-pi-4-ports.jpg"><img src="{{ asset_dir }}/components/raspberry-pi-4-ports.jpg"></a>
    <figcaption>Raspberry Pi 4 B - 4 GB RAM variant.</figcaption>
</figure>

## Accessories and Electronics

### Case and Cooling

To protect the Raspberry Pi 4 B we choose a case that provides access to all its ports.
The following images show a stackable acrylic case in rainbow colors.

<figure class="half">
    <a href="{{ asset_dir }}/components/case_side_raspberry4_rainbow.jpg"><img src="{{ asset_dir }}/components/case_side_raspberry4_rainbow.jpg"></a>
    <a href="{{ asset_dir }}/components/case_bottom_raspberry4_rainbow.jpg"><img src="{{ asset_dir }}/components/case_bottom_raspberry4_rainbow.jpg"></a>
    <figcaption>Stackable Rainbow Case for Raspberry Pi 4 B.</figcaption>
</figure>

With this case it is possible to install four heatsinks and apply a fan as cooling equipment for the electronics of the Raspberry Pi 4 B such as its ARM processor.

<figure class="half">
    <a href="{{ asset_dir }}/components/heatsink.jpg"><img src="{{ asset_dir }}/components/heatsink.jpg"></a>
    <a href="{{ asset_dir }}/components/case_fan_side_raspberry4_rainbow.jpg"><img src="{{ asset_dir }}/components/case_fan_side_raspberry4_rainbow.jpg"></a>
    <figcaption>Heatsinks and cooling fan for Raspberry Pi 4 B.</figcaption>
</figure>


### SD Card

The Raspberry Pi requires a medium to boot from. 
For this we will use a micro sd card because it is lightweight and easy to flash new operating systems. 

<figure>
    <a href="{{ asset_dir }}/components/sdcard.jpg"><img src="{{ asset_dir }}/components/sdcard.jpg"></a>
    <figcaption>SanDisk Micro SD Card Class 10.</figcaption>
</figure>

Although a micro sd card won't last that long compared to an hard disk drive (HDD) or solid state disk (SSD) it is well suited for testing. Because sd cards are slower when reading and writing data you should make sure to choose a micro sd card with high 
performance ratings. For the Raspberry Pi a Class 10 micro sd card is recommended. 
Regarding speed, the Pi has a limited bus speed of approximately 20 MB/s ([source](https://raspberrypi.stackexchange.com/questions/43618/raspberry-pi-3-micro-sd-card-speed))

### Robot Base

For the robot base you have at least two options to choose from: DiffBot, built on the acrylic plate of a robot car kit, or the sturdier, 3D printed Remo.

=== "DiffBot"

    DiffBot is built on the acrylic plate of the [Robot Car Kit 2WD](https://joy-it.net/en/products/robot05) from Joy-IT (article no.: robot05). The kit includes two drive wheels and a swivel caster. [Component Models](development/component-models/index.md#the-25-mm-swivel-caster) shows how DiffBot's 25 mm caster was measured off the robot and how its three meshes fit together. DiffBot's motors run from four alkaline AA cells in series, in the kit's battery holder.

    <figure>
        <a href="{{ asset_dir }}/components/car-kit05.jpg"><img src="{{ asset_dir }}/components/car-kit05.jpg"></a>
        <figcaption>Parts of the 2WD Robot Car Kit 05 from Joy-IT.</figcaption>
    </figure>

    The acrylic plate has many holes for the kit's mounting plate, which holds the development boards, such as the Raspberry Pi 4 B. The two drive wheels and the caster wheel let the robot turn on the spot, but not move sideways: a differential drive robot is nonholonomic ([Modeling a Differential Drive Robot](theory/modeling-control/modeling-differential-drive-robot.md)).

    DiffBot uses the same [DG01D-E motors](#motor-and-wheel-encoder) with built-in quadrature encoders as Remo, and the same nominal 65 mm wheel type. Its first version ([source code from April 2020](https://github.com/ros-mobile-robots/diffbot/tree/f98446cfa658ab520c61faa58146299a4697c736/ros/src)) used the kit's motors without encoders and separate optical speed sensors that count the slots of a punched disk on each motor ([Alternative Optical Sensor](#odometry)).

=== "Remo"

    Remo is a 3D printable Research Education Mobile/Modular Open robot platform. You can find more information in the following video and 
    on the [`remo_description` package page](packages/remo_description.md).

    [![remo fusion animation]({{ asset_dir }}/remo/remo_fusion_animation.gif)](https://youtu.be/6aAEbtfVbAk)

    <iframe data-consent-src="https://myhub.autodesk360.com/ue2da69dd/g/shares/SH56a43QTfd62c1cd96877645745238409cb?mode=embed" width="800" height="600" allowfullscreen="true" webkitallowfullscreen="true" frameborder="0"></iframe>
   
Alternatively, you can build your own mobile robot!

### Power Supplies

DiffBot's Raspberry Pi 4 B runs on a 5 V/2.1 A USB-C power bank.

<figure class="half">
    <a href="{{ asset_dir }}/components/powerbank_top.jpg"><img src="{{ asset_dir }}/components/powerbank_top.jpg"></a>
    <a href="{{ asset_dir }}/components/powerbank_bottom.jpg"><img src="{{ asset_dir }}/components/powerbank_bottom.jpg"></a>
    <figcaption>Power bank with 10.000 mAh from Intenso.</figcaption>
</figure>

DiffBot's motors run from four alkaline AA cells. Remo's motors run from eight rechargeable NiMH AA cells.
[Power Supply](power-supply.md) explains both supplies and how to charge Remo's NiMH cells.

### I2C Hub

The Raspberry Pi provides just two I2C ports, which is why we will use a I2C hub. With the four port I2C hub from Grove it is possible to connect three I2C devices to a single I2C port of the Raspberry Pi

<figure class="half">
    <a href="{{ asset_dir }}/components/i2c-hub-front.jpg"><img src="{{ asset_dir }}/components/i2c-hub-front.jpg"></a>
    <a href="{{ asset_dir }}/components/i2c-hub-back.jpg"><img src="{{ asset_dir }}/components/i2c-hub-back.jpg"></a>
    <figcaption>Grove I2C Hub.</figcaption>
</figure>

### Breadboard and GPIO Extension Cable

Optional but helpful for testing is a breadboard and a GPIO extension cable suitable for the Raspberry Pi 4 B.

<figure>
    <a href="{{ asset_dir }}/components/bread-board-gpio-extension.jpg"><img src="{{ asset_dir }}/components/bread-board-gpio-extension.jpg"></a>
    <figcaption>Breadboard with GPIO extension cable.</figcaption>
</figure>

## Sensors

Sensors are used to sense the environment and to collect information of the current state.
For this 2WD robot the sensors are categorized into perception and localization which are explained in the following two sections.

### Perception

Perception sensors of the 2WD robot will be used to avoid collisions using ultrasonic rangers.
Another use case is to detect and follow objects using a camera.

#### Ultrasonic Ranger

To avoid obstacles the robot will carry a [Grove - Ultrasonic Ranger](http://wiki.seeedstudio.com/Grove-Ultrasonic_Ranger/)
at the front. 

<figure class="half">
    <a href="{{ asset_dir }}/components/ultrasonic-side.jpg"><img src="{{ asset_dir }}/components/ultrasonic-side.jpg"></a>
    <a href="{{ asset_dir }}/components/ultrasonic-front.jpg"><img src="{{ asset_dir }}/components/ultrasonic-front.jpg"></a>
    <figcaption>Grove Ultrasonic Ranger for obstacle avoidance.</figcaption>
</figure>

It is a non-contact distance measurement module which works at 40KHz and can be interfaced via a single [GPIO](https://www.raspberrypi.org/documentation/usage/gpio/). For example [physical pin 11](https://pinout.xyz/pinout/pin11_gpio17) of the Raspberry Pi connected to the `SIG` pin on the sensor can provide the PWM communication.

|Parameter|	Value/Range|
|:------|:------------------|
|Operating voltage|	3.2~5.2V|
|Operating current|	8mA|
|Ultrasonic frequency|	40kHz|
|Measuring range|	2-350cm|
|Resolution|	1cm|
|Output|PWM|
|Size|50mm X 25mm X 16mm|
|Weight|13g|
|Measurement angle|15 degree|
|Working temperature|-10~60 degree C|
|Trigger signal|10uS TTL|
|Echo signal|TTL|

The code that will be used to wrap this sensor as a ROS node can be found in the [Grove Raspberry Pi](https://github.com/Seeed-Studio/Grove-RaspberryPi/blob/master/Grove%20-%20Ultrasonic%20Ranger/ultrasonic.py) repository on GitHub.

As an alternative we could use the [HC SR04](https://www.seeedstudio.com/blog/2019/11/04/hc-sr04-features-arduino-raspberrypi-guide/).

#### Camera

<figure>
    <a href="{{ asset_dir }}/components/rpi-camera.jpg"><img src="{{ asset_dir }}/components/rpi-camera.jpg"></a>
    <figcaption>RPi Camera v2.</figcaption>
</figure>


### Localization

#### Inertial Measurement Unit

An inertial measurement unit (IMU) measures the acceleration and orientation through gyroscopes directly.
Other states such as the velocity can then be calculated.
For this the [Adafruit 9-DOF Absolute Orientation IMU Fusion Breakout - BNO055](https://www.adafruit.com/product/2472) is used.

<figure>
    <a href="{{ asset_dir }}/components/bno055.jpg"><img src="{{ asset_dir }}/components/bno055.jpg"></a>
    <figcaption>9-DOF Absolute Orientation IMU Fusion Breakout - BNO055 from Adafruit.</figcaption>
</figure>

#### Odometry

For the used odometry sensor see the section below [Motor and Wheel Encoder](#motor-and-wheel-encoder)

<details markdown="1"><summary>Alternative Optical Sensor</summary>

To estimate the change in position over time ([odometry](https://en.wikipedia.org/wiki/Odometry)), DiffBot's [first version](https://github.com/ros-mobile-robots/diffbot/tree/f98446cfa658ab520c61faa58146299a4697c736/ros/src), with motors without encoders, used
an [optical speed sensor](https://en.wikipedia.org/wiki/Wheel_speed_sensor#Optical_sensor). 
Specifically the [Joy-IT Speed Sensor](https://joy-it.net/en/products/SEN-Speed) which combines a LM393 ([datasheet](http://www.ti.com/lit/ds/symlink/lm2903-n.pdf)) [comperator](https://en.wikipedia.org/wiki/Comparator) and a H206 slot-type opto interrupter.
The [Wheel Encoders (LM393)](lm393_speed_sensor.md) page describes the optical sensors and their wiring.

<figure class="half">
    <a href="{{ asset_dir }}/components/speed-sensor-front.jpg"><img src="{{ asset_dir }}/components/speed-sensor-front.jpg"></a>
    <a href="{{ asset_dir }}/components/speed-sensor-back.jpg"><img src="{{ asset_dir }}/components/speed-sensor-back.jpg"></a>
    <figcaption>LM393 Speed Sensor from Joy-IT.</figcaption>
</figure>

Technical Specifications:

- Dimensions: 32 x 14 x 7mm 
- Operating voltage: 3.3V to 5V (DiffBot's first version ran it at 3.3V)
- Two outputs: Digital (D0) and Analog (A0)


References:
https://dronebotworkshop.com/robot-car-with-speed-sensors/

</details>

## Actuators

- [Grove - I2C Motor Driver V1.3](http://wiki.seeedstudio.com/Grove-I2C_Motor_Driver_V1.3/)

### Control

To drive DiffBot's two motors we use the 
[Grove - I2C Motor Driver V1.3](http://wiki.seeedstudio.com/Grove-I2C_Motor_Driver_V1.3/) from Seeed Studio. Remo uses a different driver, the Adafruit DC Motor + Stepper FeatherWing ([Electronics](hardware_setup/electronics.md)).

<figure>
    <a href="{{ asset_dir }}/components/motor-driver.jpg"><img src="{{ asset_dir }}/components/motor-driver.jpg"></a>
    <figcaption>Grove - I2C Motor Driver.</figcaption>
</figure>


### Motor and Wheel Encoder

DiffBot and Remo both use the [DG01D-E Hobby Motor](https://www.sparkfun.com/products/16413). It has a quadrature encoder built in, 
which makes it easy to assemble the robot and saves space because of no additional
(optical or magnetic) wheel encoders.

<figure class="half">
    <a href="{{ asset_dir }}/components/dg01d-e-motor-with-encoder.jpg"><img src="{{ asset_dir }}/components/dg01d-e-motor-with-encoder.jpg"></a>
    <a href="{{ asset_dir }}/components/dg01d-e-motor-with-encoder-pins.png"><img src="{{ asset_dir }}/components/dg01d-e-motor-with-encoder-pins.png"></a>
    <figcaption>DG01D-E Motor with wheel encoders.</figcaption>
</figure>

For more details such as the encoder pulses per revolution see [the documentation on Motor and Encoder](DG01D-E-motor-with-encoder.md).

<details markdown="1"><summary>Alternative Brushed Gear Motor</summary>

### Brushed Gearbox Motor

<figure>
    <a href="{{ asset_dir }}/components/gearbox-motor-close.jpg"><img src="{{ asset_dir }}/components/gearbox-motor-close.jpg"></a>
    <figcaption>DC Gearbox motor - "TT Motor" - 200RPM - 3 to 6VDC.</figcaption>
</figure>

</details>

## Human Machine Interface (HMI)

The human machine interface is the layer between the user and the robot. 

### OLED Display

To update the user with status messages the robot has a 0.96 inch oled (organic light emitting diode) display.
The oled display used is the [Grove I2C 0.96 inch OLED display](http://wiki.seeedstudio.com/Grove-OLED_Display_0.96inch/) 
from Seeed Studio.

<figure class="third">
    <a href="{{ asset_dir }}/components/oled-01.jpg"><img src="{{ asset_dir }}/components/oled-01.jpg"></a>
    <a href="{{ asset_dir }}/components/oled-02.jpg"><img src="{{ asset_dir }}/components/oled-02.jpg"></a>
    <a href="{{ asset_dir }}/components/oled-03.jpg"><img src="{{ asset_dir }}/components/oled-03.jpg"></a>
    <figcaption>Grove - I2C 0.96 inch OLED Display.</figcaption>
</figure>

The display is connected to the RPi via I2C on the physical pins 27 (scl) and 28 (sda), refer to the [pinout](https://pinout.xyz/pinout/i2c).

[Library](https://github.com/DexterInd/GrovePi/blob/master/Software/Python/grove_i2c_oled_128_64/grove_128_64_oled.py)
