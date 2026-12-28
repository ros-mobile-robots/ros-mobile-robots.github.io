# Electronics

This page shows which wire goes where on [Remo](#remo) and on [DiffBot](#diffbot). The two robots use different motor drivers, so follow only the section of your robot. The pictures are breadboard views from [Fritzing](https://fritzing.org/). Click a picture to open it in full size.

## Remo

!!! warning "Wire Remo without power"
    Keep the power bank off and the battery holder empty while you wire. On a robot that is already running, first [stop the nodes and shut down the Raspberry Pi](../processing_units/robot-container/usage.md#stop). Then switch off the power bank and take the cells out of the holder. Leave the cells out until both wheels have passed the [check of the encoders](assembly.md#check-the-encoders-before-you-put-the-cells-in).

Trace three groups in the picture: the USB cables on the left, the 3.3 V supply and the I2C wires in the middle, and the motors with their battery on the right.

[![Remo breadboard wiring]][Remo breadboard wiring]

  [Remo breadboard wiring]: /fritzing/remo_architecture.svg

Wires that cross in the picture aren't connected. Follow each wire to both of its ends. Orange wires carry 3.3 V, and the black jumpers on the breadboard are ground. The IMU is the blue board below the Teensy. It is optional, and without it you leave out its four wires. The camera isn't in the picture. Its cable goes to the Raspberry Pi.

The two boards sit on the breadboard as on Remo. There is less than 2 cm between them. With the IMU in place, the USB cable of the Teensy needs an angled plug. The boards can also sit in other rows. These rules hold for any row:

- **Pin numbers:** use the numbers of the [Teensy's pins](../processing_units/teensy-mcu.md#encoder-program). The numbers on the breadboard only name its rows.
- **Rows:** each row has two separate groups of five connected holes, A to E and F to J. The gap in the middle of the breadboard separates them. Put a wire into a free hole of the same group as its pin.
- **Rails:** the breadboard has a plus rail and a minus rail on each side, and the two sides aren't connected. Use one side for the 3.3 V and the ground of both encoders, the motor driver and the IMU. The battery holder never goes to a rail, only to the 2-pin power terminal of the motor driver.

If you put the IMU in another place, set its new position in Remo's URDF model as well. [The mounting on each robot](../packages/imu/simulation/position-and-axes.md#the-mounting-on-each-robot) shows where the model expects it.

### Remo's motors and encoders

Left and right are the robot's own sides, seen in its driving direction, with the camera mount in front. The firmware expects the left motor on the motor driver's output `M4`, with its encoder on the Teensy's pins 5 and 6. It expects the right motor on `M3`, with its encoder on pins 7 and 8 ([`diffbot_base_config.h`](https://github.com/ros-mobile-robots/diffbot/blob/baea84f8619f2e06cc2df2121fd90aaf8ec2d5a5/diffbot_firmware/lib/config/diffbot_base_config.h#L8-L21)).

To find the screws, look at the side of the motor driver with the parts on it, and turn the board so that the terminal of the battery is at the upper left. The motors' terminals are then on the right. `M4` is the upper pair of screws and `M3` the lower pair. "Upper" and "lower" in the table name the two screws of a pair.

The colors are those of the cable that comes with the [DG01D-E motor](../DG01D-E-motor-with-encoder.md#terminal-pin-layout), and the names in brackets are those of its connector. The table holds for this motor, mounted as in the [assembly](assembly.md). If your motor or its cable differs, find the wires in the pinout of your motor.

| Wire of the motor's cable | Left motor | Right motor |
|:--|:--|:--|
| Red (M+) | `M4`, upper screw | `M3`, upper screw |
| Brown (M−) | `M4`, lower screw | `M3`, lower screw |
| Green (H1) | Teensy pin 5 | Teensy pin 8 |
| Yellow (H2) | Teensy pin 6 | Teensy pin 7 |
| Orange (V) | Plus rail, 3.3 V | Plus rail, 3.3 V |
| Blue (G) | Minus rail, GND | Minus rail, GND |

Leave the cells out until you have checked the direction of both encoders and the polarity of both motors.

The two motors are the same part, but their shafts point in opposite directions. To roll Remo forward, they need opposite polarities:

- A positive output of the firmware selects `FORWARD` on either channel of the motor driver ([`adafruit_feather_wing.cpp`](https://github.com/ros-mobile-robots/diffbot/blob/baea84f8619f2e06cc2df2121fd90aaf8ec2d5a5/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.cpp#L16-L36)).
- During a forward pulse, the positive screw is the upper one on `M4` and the lower one on `M3`.
- With red on the upper screw of both pairs, the left motor gets its plus on red, and the right motor gets it on brown.

The encoder signals change their order for the same reason. The angle of each encoder has to rise as its wheel rolls forward.

### Remo's other connections

| From | To | Carries |
|:--|:--|:--|
| Power bank | USB-C port of the Raspberry Pi | 5 V |
| USB port of the Raspberry Pi | Teensy 4.0 | 5 V and data |
| USB port of the Raspberry Pi | USB adapter of the LiDAR | 5 V and data |
| USB adapter of the LiDAR | RPLIDAR A2 M8, through the five-wire cable that comes with it | 5 V, ground, the scanner's data in both directions, and the speed control of its motor (PWM) |
| Teensy, 3.3 V pin | Plus rail of the breadboard | 3.3 V |
| Teensy, GND pin | Minus rail of the breadboard | Ground |
| Teensy, pin 18 (SDA) | Motor driver, SDA | I2C data |
| Teensy, pin 19 (SCL) | Motor driver, SCL | I2C clock |
| Plus rail and minus rail | Motor driver, 3.3 V and GND | Supply of the driver's logic |
| Teensy, pin 18 (SDA) | IMU, SDA (optional) | I2C data |
| Teensy, pin 19 (SCL) | IMU, SCL (optional) | I2C clock |
| Plus rail and minus rail | IMU, Vin and GND (optional) | 3.3 V and ground |
| Empty holder for eight NiMH AA cells | Motor driver, 2-pin power terminal, red to + and black to − | Power for the motors, once the cells are in |

The motor driver and the IMU share pins 18 and 19. Put both SDA wires into the group of pin 18, and both SCL wires into the group of pin 19. [BNO055 Driver](../packages/imu/driver-bno055.md#wiring-to-the-teensy) explains the pins of the IMU.

**The 3.3 V come from the Teensy:** don't connect the rails of the breadboard to the pin header of the Raspberry Pi. If the Raspberry Pi supplies the logic of the motor driver, the driver can keep its last output after the Teensy has lost power, and the motors can keep running. With the wiring shown here, the logic of the driver loses its power together with the Teensy. On Remo, the wheels stopped at once when the Teensy's USB cable was pulled ([bench check](https://github.com/ros-mobile-robots/diffbot/issues/169#issuecomment-6600057117)).

**The motors can get more than 9 V:** at the highest output, the voltage across a motor during a drive pulse can exceed its rating of 9 V. [Power Supply](../power-supply.md#remo-eight-nimh-cells-and-the-adafruit-featherwing) explains the cells and gives an example. The voltage at Remo's motors under load hasn't been measured.

## DiffBot

[![DiffBot breadboard wiring]][DiffBot breadboard wiring]

  [DiffBot breadboard wiring]: /fritzing/diffbot_architecture.svg
