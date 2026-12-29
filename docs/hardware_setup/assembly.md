# Assembly

The following video gives an overview of the robot's components and how it will be assembled:

<iframe width="560" height="315" data-consent-src="https://www.youtube-nocookie.com/embed/6aAEbtfVbAk" title="YouTube video player" frameborder="0" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture" allowfullscreen></iframe>

More detailed assembly instructions are found in the next few sections.
The parts are listed in the [components](../components.md) and the [3D printed parts](3D_print.md).
The printed parts need the Remo STL files:

<a class="md-button md-button--primary" href="https://fjp.gumroad.com/l/GnMpU">Get the Remo STL files</a>

## Frame

The frame is assembled in 14 steps. In each drawing, the dashed magenta lines show where a part goes.
Steps 2 to 9 work on the bottom of the chassis, so turn it upside down after step 1.

### Step 1: Threaded inserts

![Step 1: four threaded inserts go into the corner posts on top of the chassis](images/frame/01-threaded-inserts.svg)

Press the four M2 brass threaded inserts into the holes of the corner posts on top of the chassis, for example with a soldering iron.
The decks are screwed into these inserts later, so they can be swapped often without wearing out the plastic threads.

**Parts:** chassis, 4 × M2 brass threaded insert

### Step 2: First motor

![Step 2: the first motor goes into its pocket on one side of the chassis](images/frame/02-first-motor.svg)

Turn the chassis upside down and place the first DG01D-E motor in its pocket on one side.

**Parts:** 1 × DG01D-E hobby motor with encoder

### Step 3: Second motor

![Step 3: the second motor goes into the pocket on the other side](images/frame/03-second-motor.svg)

Place the second motor in the pocket on the other side.

**Parts:** 1 × DG01D-E hobby motor with encoder

### Step 4: Motor screws

![Step 4: two long screws through each side wall hold the motors, with an M3 nut on the inside of each motor](images/frame/04-motor-screws.svg)

Fix each motor with two M3 × 25 mm screws through the side wall of the chassis and the motor.
On the inside, put an M3 nut on each screw, in the opening of the motor.
The drawing shows the nuts for the far motor; the other motor gets the same two nuts, hidden from this angle.

**Parts:** 4 × M3 × 25 mm screw, 4 × M3 nut

### Step 5: Motor driver

![Step 5: the motor driver board goes between the motors](images/frame/05-motor-driver.svg)

Place the motor driver board between the two motors.

Some boards come with the screw terminals and pin headers loose, others with everything soldered on.
If yours are loose, solder them on before this step. The drawings show the board without them.
The cables are connected in step 7, once the board is screwed in.

**Parts:** Adafruit DC Motor (+ Stepper) FeatherWing

### Step 6: Motor driver screws

![Step 6: four screws hold the motor driver board](images/frame/06-motor-driver-screws.svg)

Fix the board with four screws.

**Parts:** 4 × M2 self-tapping screw

### Step 7: Motor cables

Before you wire Remo, read [its section on Electronics](electronics.md#remo). It has the precautions, and its [table of the motors and encoders](electronics.md#remos-motors-and-encoders) names the terminal, pin or rail of each wire.

[![Step 7: in the Fritzing view, the red and brown wire of each motor go to the screw terminals on the right side of the motor driver](../fritzing/remo_architecture.svg)](../fritzing/remo_architecture.svg)

Look down at the upside-down chassis, with the open end of the battery compartment on your left. The motor farther from you is Remo's left motor.

Each cable has two groups of wires:

- **Red (M+) and brown (M−):** these two wires drive the motor. Put each one into the terminal that the table names, and tighten its screw.
- **Blue (G), green (H1), yellow (H2) and orange (V):** these four wires belong to the encoder. They go to the breadboard, not to the motor driver. Set them aside until [step 15](#step-15-breadboard-parts).

The battery cable follows in step 10. The motor driver's four wires to the breadboard, for I2C and for the supply of its logic, follow in step 15.

**Parts:** 2 × motor cable (comes with the motors)

### Step 8: Caster

![Step 8: the caster goes into the round opening of the chassis](images/frame/08-caster.svg)

Put the caster ball into the printed caster base and shroud, then place the caster in the round opening of the chassis.

**Parts:** caster base and shroud (printed), 1 × caster ball (25.4 mm)

### Step 9: Caster screws

![Step 9: four screws hold the caster](images/frame/09-caster-screws.svg)

Fix the caster with four screws.

**Parts:** 4 × M2 self-tapping screw

### Step 10: Battery pack

![Step 10: the battery pack slides into the compartment under the top plate](images/frame/10-battery-pack.svg)

The battery holder stays empty in this step. The cells stay out until both wheels have passed the [check of the encoders](#check-the-encoders-before-you-put-the-cells-in).

1. **Connect the empty holder:** While the chassis is still upside down, screw the holder's cable into the 2-pin power terminal of the motor driver. The black wire goes to − and the red wire to +, as marked on the board next to the terminal.
2. **Slide the holder in:** Turn the chassis right side up again and slide the battery holder into the compartment under the top plate, as the drawing shows.

The holder takes eight NiMH AA cells. [Power Supply](../power-supply.md) explains what they give the motor driver, and how to charge them.

**Parts:** battery holder for eight AA cells

### Step 11: Camera mount

![Step 11: the camera mount closes the battery compartment](images/frame/11-camera-mount.svg)

Slide the camera mount over the open side of the battery compartment.
It keeps the battery pack in place and later holds the adapter for your camera (see [Camera Mount](3D_print.md#camera-mount) on the 3D printing page).

**Parts:** camera mount (printed, `camera_mount.stl`)

### Step 12: Camera mount screws

![Step 12: screws from the sides and the top hold the camera mount](images/frame/12-camera-mount-screws.svg)

Fix the camera mount with screws from both sides and from the top.

**Parts:** 6 × M2 self-tapping screw

### Step 13: Powerbank

![Step 13: the powerbank goes on top of the chassis](images/frame/13-powerbank.svg)

Place the powerbank in its compartment on top of the chassis. It fits snugly; two adhesive pads keep it from shifting.
It can be at most 135.5 × 71 × 18 mm (L × W × H).

**Parts:** powerbank, 2 × adhesive pad

### Step 14: Wheels

![Step 14: the wheels go onto the motor shafts](images/frame/14-wheels.svg)

Push the wheels onto the motor shafts.

**Parts:** 2 × wheel

## Decks and sensors

Steps 15 to 22 add the electronics, the LiDAR and the camera on top of the frame.
The drawings from step 16 on are rendered from the STL files. The dashed magenta lines show again where a part goes.

### Step 15: Breadboard parts

![Remo from the rear left without its LiDAR platform: the Teensy and the IMU sit lengthwise on the breadboard behind the Raspberry Pi](../packages/imu/images/remo-imu-overview.webp)

The picture shows where the two boards sit on the finished robot. The breadboard itself goes onto Remo in step 18.

1. **Solder the pin headers:** both boards need them before they fit into the breadboard.
2. **Place the Teensy 4.0:** push it in lengthwise along the gap in the middle of the breadboard, with one row of pins on each side of the gap.
3. **Place the BNO055 IMU, if you use one:** push it in the same way, at the end of the Teensy with the USB socket. There is less than 2 cm between the two boards, so use a USB cable with an angled plug.
4. **Connect the wires:** leave all USB cables unplugged. Start with the Teensy's 3.3 V and GND pins. Then connect the four wires of each encoder, the four wires of the motor driver and, if you placed the IMU, its four wires. The tables in [Remo's section on Electronics](electronics.md#remo) name the pin or the rail of each wire.

**Parts:** 400-point breadboard, Teensy 4.0, BNO055 IMU (optional)

### Step 16: Raspberry Pi deck

![Step 16: the Raspberry Pi deck goes on top of the chassis, with four screws into the threaded inserts](images/decks/16-rpi-deck.jpg)

Place the Raspberry Pi deck on top of the chassis, over the powerbank.
Fix it with four M2 × 8 mm screws into the threaded inserts from step 1.
With a Jetson Nano, use the Jetson Nano deck instead. It goes on the same way; only its mounting holes for the board differ.

**Parts:** Raspberry Pi deck (printed, `raspberry_pi_deck.stl`), 4 × M2 × 8 mm screw

### Step 17: Raspberry Pi

![Step 17: the Raspberry Pi goes onto the four bosses of the deck](images/decks/17-raspberry-pi.jpg)

Press four M2 brass threaded inserts into the bosses of the deck, as in step 1.
Then screw the Raspberry Pi 4 onto them with four M2 × 8 mm screws, with its USB and Ethernet ports toward the left wheel.

**Parts:** Raspberry Pi 4 B, 4 × M2 brass threaded insert, 4 × M2 × 8 mm screw

### Step 18: Breadboard

![Step 18: the breadboard goes onto the back of the deck](images/decks/18-breadboard.jpg)

Place the breadboard from step 15 on the back of the deck, behind the Raspberry Pi.
Fix it with a Velcro strap, or with the adhesive tape on the bottom of the breadboard.

**Parts:** breadboard from step 15, Velcro strap (or the breadboard's adhesive tape)

### Step 19: LiDAR platform

![Step 19: the LiDAR platform goes over the breadboard, with four screws through its feet into the deck](images/decks/19-lidar-platform.jpg)

Place the LiDAR platform over the breadboard and fix its four feet to the deck.

**Parts:** LiDAR platform (printed, `platfom_rplidar_a2.stl`), 4 × M2 self-tapping screw

### Step 20: LiDAR

![Step 20: the RPLiDAR A2 goes on top of the platform](images/decks/20-lidar.jpg)

Put the RPLiDAR A2 on the platform and screw it on from below with four M3 screws, through the four holes in the platform.

**Parts:** SLAMTEC RPLiDAR A2 M8, 4 × M3 × 6 mm screw

### Step 21: USB adapter holder

![Step 21: the holder with the SLAMTEC USB adapter goes onto the side of the LiDAR platform](images/decks/21-usb-adapter-holder.jpg)

Put the SLAMTEC USB adapter into the printed holder, then clip the holder onto the left side of the LiDAR platform.

**Parts:** SLAMTEC holder (printed, `slamtec_holder.stl`), SLAMTEC USB adapter (comes with the LiDAR)

### Step 22: Camera

Each camera has its own printed adapter.
Screw the adapter onto the camera mount from step 11 with four M2 self-tapping screws.
Then set the camera into the adapter, where its weight holds it, or fix it with four more M2 self-tapping screws (optional).

=== "Raspberry Pi Camera v2"

    ![Step 22: the Raspberry Pi Camera holder goes on top of the camera mount](images/decks/22-camera-raspi-cam.jpg)

    **Parts:** Raspberry Pi Camera holder (printed, `Raspberry_pi_CAM_holder.stl`), Raspberry Pi Camera v2, 4 × M2 self-tapping screw (4 more to screw the camera in, optional)

=== "OAK-1"

    ![Step 22: the OAK-1 adjustment mount goes on top of the camera mount](images/decks/22-camera-oak-1.jpg)

    **Parts:** OAK-1 adjustment mount (printed, `OAK-1_adjustment_mount.stl`), OAK-1, 4 × M2 self-tapping screw (4 more to screw the camera in, optional)

=== "OAK-D"

    ![Step 22: the OAK-D adjustment mount goes on top of the camera mount](images/decks/22-camera-oak-d.jpg)

    The OAK-D covers the adapter's screw holes, so screw the adapter on before you attach the camera.

    **Parts:** OAK-D adjustment mount (printed, `OAK-D_adjustment_mount.stl`), OAK-D, 4 × M2 self-tapping screw (4 more to screw the camera in, optional)

## Check the encoders before you put the cells in

The encoder of each motor tells the firmware how fast the wheel turns, and in which direction. If the two signal wires of an encoder are swapped, the firmware measures the speed with the wrong sign. The [PID controller](../packages/diffbot_base/pid.md) of this wheel subtracts the measured speed from the commanded one ([`pid.cpp`](https://github.com/ros-mobile-robots/diffbot/blob/baea84f8619f2e06cc2df2121fd90aaf8ec2d5a5/diffbot_firmware/lib/pid/pid.cpp#L16-L44)). With the wrong sign, this difference grows instead of shrinking, and the motor's output can rise to its limit. So check the direction by hand while the motors have no power. The steps follow from the firmware's code. They haven't been tried in this form on a robot.

You need the base controller's firmware on the Teensy 4.0 ([Firmware Container](../development/firmware-container.md#use-it) shows how to flash it).

1. Leave the battery holder empty. The Raspberry Pi gets its power from the power bank, and the Teensy gets its power over the USB cable.
2. Start the robot's nodes and check them, as [Start, Check and Stop](../processing_units/robot-container/usage.md#start) shows. Send no drive commands.
3. Print the wheels' angles. On your PC, in the dev container, run:

    ```console
    rostopic echo /diffbot/measured_joint_states/position
    ```

    Each message has two angles in rad, [the left wheel's first and then the right wheel's](https://github.com/ros-mobile-robots/diffbot/blob/baea84f8619f2e06cc2df2121fd90aaf8ec2d5a5/diffbot_firmware/lib/base_controller/base_controller.h#L447-L466).

4. Turn the left wheel by hand as if the robot drove forward, so that the top of the wheel moves towards the camera mount. The first angle has to rise in small steps, and the second has to stay the same. Turn the wheel back, and the first angle has to fall.
5. Turn the right wheel in the same way. The second angle has to rise and fall, and the first has to stay the same.
6. [Stop the robot's nodes](../processing_units/robot-container/usage.md#stop) and switch off the power bank.

If a wheel doesn't pass, find what you saw in the table. Change wires only after step 6, and repeat the whole check after each change:

| What you see | What to do |
|:--|:--|
| No messages arrive | The wires of the encoders can't be judged. Check the ROS master, the firmware and the USB cable, as [Check](../processing_units/robot-container/usage.md#check) shows |
| The left wheel changes only the second angle, and the right wheel only the first | The two encoders are exchanged. Put both signal wires of each encoder on the Teensy pins that the [table of the motors and encoders](electronics.md#remos-motors-and-encoders) names for its wheel |
| Only the angle of the turned wheel changes, but it falls when the wheel turns forward and rises when it turns back | Swap the two signal wires of this encoder, H1 and H2, at the Teensy, and only these two |
| The angles stay the same, both change for one wheel, or an angle jumps back and forth | Check the four wires of both encoders, from the motor to the breadboard and the Teensy |

The check shows the side and the direction of each encoder. It doesn't show which motor an output of the motor driver turns, or which way that motor turns with power. With the power bank off and the holder empty, follow the red and the brown wire of the left motor to `M4` and those of the right motor to `M3`. Compare each wire with the [table of the motors and encoders](electronics.md#remos-motors-and-encoders). This page has no tested procedure for the first drive with motor power.
