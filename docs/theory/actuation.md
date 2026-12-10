# DC Motors and Motor Drivers

DiffBot and Remo each have two drive wheels, each powered by a [DG01D-E](../DG01D-E-motor-with-encoder.md) brushed DC motor.
A motor driver reverses the voltage across the motor to change direction.
It adjusts the average voltage with pulse-width modulation (PWM) to control how fast the wheel turns.
Remo uses the [Adafruit DC Motor + Stepper FeatherWing](https://www.adafruit.com/product/2927) with TB6612 chips.
DiffBot uses the [Grove I2C Motor Driver V1.3](../grove_motor_driver.md) with an L298.

This page follows one motor: why a voltage turns it, how the four switches of an H-bridge reverse that voltage, how PWM sets its average, and how much voltage a driver loses.
The explanations of the motor, the H-bridge and PWM follow Microchip's application note AN905, [*Brushed DC Motor Fundamentals*](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf).
An application note is a chip maker's guide to using a kind of part.
Where a statement comes from AN905, the link on its words opens the page of AN905 with that section, figure or table.
The values come from the parts' datasheets, from Adafruit's library and from Remo's firmware.
None of them is a measurement on a robot.

## The brushed DC motor

<figure>
  <img src="{{ asset_dir }}/hardware/encoder/DG01D-E_exposed_encoder.jpg" alt="DG01D-E seen from the encoder end, with the motor case visible through a side slot and the gearbox output shaft at the far end" width="480" height="431" loading="lazy">
  <figcaption>Look through the side opening beside the green encoder board, which senses the motor shaft's turning, to find the silver case of the brushed DC motor. Follow the blue housing of the gearbox, whose gears turn the output shaft more slowly than the motor, to the metal output shaft.</figcaption>
</figure>

A voltage across the two terminals of a brushed DC motor drives a current through its windings, the motor's coils of wire.
The windings sit on the rotor, the part that turns with the shaft.
The stator is the fixed part around the rotor, and its magnetic field stays still.
[Permanent-magnet motors](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=2) are the most common brushed DC motors.
Small motors are usually of this type, because magnets cost less than coils on the stator.
In such a motor, magnets on the inside of the motor's metal case, its can, make the stator's field.
Other brushed motors make it with current in [field coils](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=2), coils on the stator that don't turn.
Current in the windings produces a magnetic field of its own.
The interaction of the two fields produces torque, a turning effect, on the shaft.
The shaft starts turning when that torque overcomes the friction and the load, whatever resists turning the wheel.

The windings get their current through a rotating switch, the [commutator](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=2).
It's a copper sleeve on the shaft, divided into segments with [insulating gaps](https://en.wikipedia.org/wiki/Commutator_(electric)) between them.
The commutator turns with the shaft and the windings, and each segment is joined to the ends of windings.
Two brushes, fixed contacts in the motor's end cap, press on the commutator.
As the shaft turns, one segment after the other slides under each fixed brush, so the current reaches the windings in a changing order.
AN905 calls this switching [commutation](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=1).

A magnetic field pushes a wire that carries a current across the field.
This [force on a current-carrying wire](https://en.wikipedia.org/wiki/Lorentz_force#Force_on_a_current-carrying_wire) points at a right angle to the current and to the field.
The [right-hand rule](https://en.wikipedia.org/wiki/Right-hand_rule#Electromagnetism) gives the force's direction: hold the index finger of your right hand along the current and the middle finger along the field, and the thumb points along the force.
By convention, a current's direction is the one in which positive charge would move: from the supply's + terminal through the motor to its − terminal.
The figure below shows one wire between the motor's two magnets, whose field runs from the north pole N to the south pole S.
Trace the current along the wire, the field from N to S, and the force on the wire.

--8<-- "includes/actuation-wire-force.html"

The next figure shows how the brushes and the commutator keep the torque in one direction.
It looks along the shaft of a motor with a single winding, from the commutator's end.
The winding is one loop of wire.
Its two long sides, a and b, run along the shaft and are joined at the far end, so each side shows as the end of such a wire.
First tell the parts that stay in place from the parts that turn with the shaft.
Then follow the current from the + lead through the + brush into the commutator segment that the brush touches, through the winding, and out through the other segment to the − brush.
Last, follow side a of the winding and its segment, marked a, from the first view to the second, half a turn later.

--8<-- "includes/actuation-commutator.html"

The small motors in the photos have several windings and commutator segments.

<figure>
  <img src="../images/brushed-dc-motor-assembly.jpg" alt="A small brushed DC motor: closed, taken apart into the end cap with the brushes, the rotor and the can with the magnets, the rotor close up, and the brushes in the end cap" width="640" height="464" loading="lazy">
  <figcaption>Top left, the closed motor. Top right, its three parts: the end cap with the brushes, the rotor, and the can with the magnets on its inside. Bottom left, the rotor: copper windings on iron, and the commutator on the shaft. Bottom right, the two brushes in the end cap, which press on the commutator. Photo: <a href="https://commons.wikimedia.org/wiki/File:Brushed_dc_motor_assembly.jpg">Brushed dc motor assembly</a> by Ilia Krivoruk, Wikimedia Commons, <a href="https://creativecommons.org/licenses/by-sa/3.0/">CC BY-SA 3.0</a></figcaption>
</figure>

<figure>
  <img src="../images/small-dc-motor-rotor.jpg" alt="The rotor of a small brushed DC motor: copper windings around laminated iron, and the commutator's copper segments on the shaft" width="480" height="360" loading="lazy">
  <figcaption>The rotor of another small motor. Follow the thin wires from the copper windings to the commutator, the copper sleeve on the shaft that slots divide into segments. The wire is <a href="https://en.wikipedia.org/wiki/Magnet_wire">magnet wire</a>, copper with a thin insulating coat. Turns that touch each other therefore don't connect, and the current follows the wire through every turn. Only the wire's ends connect, each to a segment of the commutator. Photo: <a href="https://commons.wikimedia.org/wiki/File:Small_DC_Motor_Rotor.JPG">Small DC Motor Rotor</a> by Jjmontero9, Wikimedia Commons, <a href="https://creativecommons.org/licenses/by-sa/3.0/">CC BY-SA 3.0</a></figcaption>
</figure>

To make the motor turn the other way, a motor driver reverses the voltage across the motor's terminals.
The current in the windings then flows the other way.
In a permanent-magnet motor, the magnets' field stays the same, so the torque reverses with the current.
A turning motor first slows to a stop, then speeds up the other way, and keeps turning that way for as long as the voltage stays reversed.
At the same load, a higher voltage gives a higher steady speed.
[Load, heat and wear](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=5) change the speed too.

A turning motor also works as a [generator](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4).
As the windings turn through the magnets' field, they generate a voltage called back electromotive force, back EMF.
The back EMF [grows with the speed](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=6).
While the supply drives the motor, the back EMF opposes the applied voltage.
Only the difference between the two drives the current through the windings' resistance.
Take a motor that the supply drives at a fixed voltage.
As the motor speeds up, the difference shrinks.
The [current shrinks with it](https://en.wikipedia.org/wiki/Counter-electromotive_force), and so does the torque.
The speed stops rising when the torque just carries the load and the friction.
Without a load, the back EMF [almost balances the applied voltage](https://hyperphysics.gsu.edu/hbase/magnetic/motorac.html#c3), and little current flows.
The back EMF stays below the applied voltage, because the friction still takes some torque, and that torque needs a current.
A motor is stalled when the supply drives it and its shaft is held still.
A stalled motor has no back EMF, so the whole applied voltage drives current through the windings' resistance, and the motor draws a large current.

The DG01D-E's [datasheet](https://cdn.sparkfun.com/assets/8/3/b/e/4/DS-16413-DG01D-E_Motor_with_Encoder.pdf) lists a voltage of 3 V to 9 V, a gear ratio of 1:48 and a speed of 90 revolutions per minute (RPM) at 4.5 V.
It doesn't name the load for that speed.
The gearbox has a 1:48 reduction, so about 48 turns of the motor shaft give one turn of the output shaft.
It lets the wheel turn more slowly than the motor shaft and increases the torque available at the wheel.
[Motor and Encoder](../DG01D-E-motor-with-encoder.md) explains how the encoder ticks relate to one wheel revolution.

A motor driver sits between a robot's battery and its motors.
It takes commands over I2C, a two-wire bus between chips, and switches the battery's voltage onto each motor's two terminals.
On Remo, the microcontroller (MCU), a Teensy, [sends the motor commands](../power-supply.md#remo-eight-nimh-cells-and-the-adafruit-featherwing).
DiffBot's driver is [wired to the Raspberry Pi](../power-supply.md#diffbot-four-alkaline-cells-and-the-grove-i2c-motor-driver).
For each motor, the driver has two jobs:

- **Direction:** it chooses which motor terminal is positive relative to the other.
- **Speed:** it adjusts the average voltage across the motor.

An H-bridge does the first job.
PWM does the second: it varies the share of each short period during which the H-bridge drives the motor.
The TB6612 and the L298 each hold two H-bridges, one for each of two motors.

## The H-bridge

An H-bridge connects a motor to its supply in either direction.
It has four switches, named Q1 to Q4 as in [AN905's Figure 8](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4), in two half-bridges, one on each side of the motor.
A closed switch conducts, and an open switch doesn't.
Each half-bridge can connect its motor terminal to the supply rail, +V, or to ground, the circuit's 0 V reference.
With both switches of a half-bridge open, the half-bridge stops driving its motor terminal, so the terminal can float: no switch holds it at +V or at 0 V.
In the Coast panel of the figure below, with ideal switches, neither terminal is held at a fixed voltage relative to ground.
A voltmeter across the two terminals can still read the [back EMF](#the-brushed-dc-motor) of a motor that keeps turning.
The open circuit gives that voltage no path for a current, so the bridge neither drives nor brakes the motor.
Drawn as a circuit, the two half-bridges and the motor between them look like the letter H, which gives the circuit its name.

--8<-- "includes/actuation-h-bridge.html"

The table shows one switching pattern for each mode.
Forward and reverse name opposite voltage polarities.
Which way a wheel turns depends on how its motor leads are connected.

| Mode | Closed switches | TB6612 (Remo) | L298 (DiffBot) |
| --- | --- | --- | --- |
| Forward | Q1 and Q4 | Clockwise (CW) | Forward |
| Reverse | Q2 and Q3 | Counterclockwise (CCW) | Reverse |
| Coast | none | Stop | Free running motor stop |
| Brake | Q2 and Q4 | Short brake | Fast motor stop |

AN905 lists the same closed switches in its [Table 1](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4).
Q1 and Q3 each connect one motor terminal to +V when closed.
Q2 and Q4 are the low-side switches.
In the Brake mode shown here, they close and connect both motor terminals to ground.
This is low-side braking.

In the four modes shown, Forward, Reverse and Brake each keep one switch closed per half-bridge.
Coast leaves both motor terminals undriven on purpose: in AN905's words, [the ends of the motor winding are left floating](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4).

The two columns on the right give each chip's own name for the mode.
The chips select a mode with their control inputs.
High and low are the two voltage levels that a control input reads as 1 and 0:

- **TB6612:** With its standby input STBY high and its PWM input high, the inputs IN1 and IN2 select the mode. IN1 high and IN2 low select CW. The opposite pair selects CCW. Two low inputs select Stop. Stop turns both outputs off, which the datasheet's [H-SW control function](https://cdn.sparkfun.com/assets/0/1/b/b/3/TB6612FNG.pdf#page=4) calls high impedance. Short brake connects both outputs to ground.
- **L298:** A low enable input lets the motor coast. With enable high, opposite levels at the inputs C and D drive the motor, and equal levels brake it, as the datasheet's [Figure 6](https://files.seeedstudio.com/wiki/Grove-I2C_Motor_Driver_V1.3/res/L298datasheet.pdf#page=6) shows. The Brake mode in the figure above is the low-side brake.

Closing both switches in one half-bridge would short +V to ground.
Those pairs are Q1 and Q2 on the left, and Q3 and Q4 on the right.
This is called shoot-through, and [AN905 warns](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4) that such a short damages the switches.
The TB6612's datasheet describes a [brief interval with the switches off](https://cdn.sparkfun.com/assets/0/1/b/b/3/TB6612FNG.pdf#page=4) during transitions, which prevents shoot-through.

The figure's four panels show ideal switches.
A real bridge also has a diode across each switch, D1 to D4 in [AN905's Figure 8](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4).
A diode lets current flow mainly in one direction.
If the winding still carries current when the switches turn off, that current can flow through a diode and hold the terminal's voltage near a supply rail.
The diodes give the current a path and protect the switches.

## PWM and the duty cycle

To lower the average voltage, a motor driver doesn't make a lower voltage.
It switches the full supply voltage $V_\text{supply}$ on and off many times per second.
This is called pulse-width modulation (PWM).

In this PWM example, which is how Remo's TB6612 runs, the [H-bridge](#the-h-bridge) alternates between Forward and Brake.
During each drive pulse, Q1 and Q4 are closed.
Between pulses, Q2 and Q4 are closed for low-side braking.
With ideal switches, the voltage across the motor is the supply voltage during the drive pulse and 0 V while both terminals are connected to ground.
Each drive pulse lasts the on-time $t_\text{on}$.
From the start of one drive pulse to the start of the next is one period, which lasts the time $T$.
The duty cycle $D$ is the share of the period that the drive pulse takes:

$$
D = \frac{t_\text{on}}{T}
$$

The average terminal voltage $V_\text{average}$ is the duty cycle times the supply voltage, as in [AN905's Equation 1](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=5):

$$
V_\text{average} = D \, V_\text{supply}
$$

The winding's inductance opposes changes in its current.
At a high enough PWM frequency, the winding [keeps its current nearly steady](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=5).
Between the voltage pulses, that current keeps flowing through the braking path.

The figure draws the motor voltage $V_\text{motor}(t)$ against the time $t$, for three duty cycles. With ideal switches and a period that starts at $t = 0$, the voltage is

$$
V_\text{motor}(t) = \begin{cases} V_\text{supply} & \text{for } 0 \le t < t_\text{on} \\ 0\ \text{V} & \text{for } t_\text{on} \le t < T \end{cases}
$$

and every period repeats it.

On Remo, while driving is enabled, each wheel's PID controller compares the wheel's requested and measured speeds.
On each scheduled control step, it produces a signed motor command $u$ from −255 to 255.
[The feedback loop of one wheel](../packages/diffbot_base/pid.md#the-feedback-loop-of-one-wheel) follows one such command.
The sign selects forward or reverse, and the magnitude $\lvert u \rvert$ sets the duty cycle.
Each row of the figure shows one positive command, held steady.
In each row, compare the wave with its dashed line, the average $V_\text{average}$. The bottom row marks its on-time $t_\text{on}$ above its first pulse and the period $T$ below it:

--8<-- "includes/actuation-pwm.html"

The figure's supply of 9.6 V is the nominal voltage of [Remo's eight NiMH cells](../power-supply.md#remos-nimh-cells).
The plot shows voltage, not speed.
A wheel at a duty cycle of 50 % need not turn at half of its full speed, because the speed also [depends on the load](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=5).

On Remo's driver board, a PCA9685 chip makes the PWM signal.
It divides each PWM period into 4096 equal time slots, its counts.
For each step of the magnitude $\lvert u \rvert$, [`Adafruit_DCMotor::setSpeed()`](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/Adafruit_MotorShield.cpp#L254-L256) of Adafruit's library, version 1.1.4, switches the voltage on for 16 more counts:

$$
D = \frac{16 \cdot \lvert u \rvert}{4096}
$$

The table gives the three commands of the figure and the highest command:

| Command magnitude $\lvert u \rvert$ | Counts of 4096 | Duty cycle $D$ |
| --: | --: | --: |
| 64 | 1024 | 25 % |
| 128 | 2048 | 50 % |
| 192 | 3072 | 75 % |
| 255 | 4080 | 99.6 % |

??? example "How Remo sets direction, duty cycle and frequency"
    Remo's microcontroller (MCU), a Teensy, commands the FeatherWing over I2C.
    When the wheel command is valid and a control step is due, `BaseController::write()` passes each wheel's command to [`AdafruitMotorController::setSpeed()`]({{ pid_src_url }}/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.cpp#L16-L36) as `value`.
    In the excerpt, follow the sign of `value` to the call of `pMotor_->run()`, and its magnitude to the call of `pMotor_->setSpeed()`:

    ```cpp title="adafruit_feather_wing.cpp: setSpeed()" linenums="16"
    --8<-- "{{ pid_src_raw }}/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.cpp:16:36"
    ```

    `pMotor_` points to an `Adafruit_DCMotor`, a motor object of Adafruit's library.
    The library turns the two calls into signals for the TB6612.
    The firmware's [`platformio.ini`]({{ pid_src_url }}/diffbot_firmware/platformio.ini#L36) asks for the library with `@^1.0.11`, which permits version 1.1.4, the version that this page describes.

    - **Direction:** [`Adafruit_DCMotor::run()`](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/Adafruit_MotorShield.cpp#L231-L246) sets the TB6612's input IN1 high and IN2 low for `FORWARD`, the chip's mode CW. For `BACKWARD`, it sets IN1 low and IN2 high, CCW. The FeatherWing's [schematic](https://github.com/adafruit/Adafruit-DC-Stepper-Motor-FeatherWing-PCB) connects the library's two direction pins to the chip's inputs of the same names.
    - **Zero command:** A zero command calls `run(RELEASE)`, which sets both direction inputs low, then `setSpeed(0)`, which requests zero PWM duty. [Adafruit's library reference](https://learn.adafruit.com/adafruit-stepper-dc-motor-featherwing/library-reference) says that `RELEASE` cuts power to the motor and applies no braking. The firmware sends this same command to both motors [when the wheel command expires](../packages/diffbot_base/low-level.md#when-a-command-is-too-old).
    - **Duty cycle:** `Adafruit_DCMotor::setSpeed()` multiplies the magnitude by 16 and sets the TB6612's PWM input high for that many of the 4096 counts of each period.
    - **Between the drive pulses:** During a nonzero forward or reverse command, each low PWM interval puts the TB6612 in short brake. Both motor terminals [connect to ground](https://cdn.sparkfun.com/assets/0/1/b/b/3/TB6612FNG.pdf#page=4) until the next drive pulse.
    - **Frequency:** Adafruit's [guide](https://learn.adafruit.com/adafruit-stepper-dc-motor-featherwing/pinouts) names the FeatherWing's PCA9685 chip, which the Teensy controls over I2C. The board's [schematic](https://github.com/adafruit/Adafruit-DC-Stepper-Motor-FeatherWing-PCB) shows that the PCA9685's outputs drive the TB6612's direction and PWM inputs. Remo requests 1600 Hz: the firmware's [`setup()`](../packages/diffbot_base/low-level.md#connecting-the-firmware-in-maincpp) calls [`AdafruitMotorController::begin()`]({{ pid_src_url }}/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.h#L49) without an argument, and 1600 is its default. Adafruit's [`Adafruit_MS_PWMServoDriver::setPWMFreq()`](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/utility/Adafruit_MS_PWMServoDriver.cpp#L38-L57) multiplies that request by 0.9 and calculates a prescaler setting of 3.24. It rounds that value to 3 and writes it to the PCA9685. The chip [divides its clock by the stored value plus 1](https://cdn-shop.adafruit.com/datasheets/PCA9685.pdf#page=25), so each PWM count takes four clock ticks. With the PCA9685's typical 25 MHz clock, the nominal PWM frequency is 25,000,000 Hz / (4096 × (3 + 1)), about 1526 Hz. One period lasts about 0.66 ms at that frequency. The value 3 is the [smallest that the chip's prescaler takes](https://cdn-shop.adafruit.com/datasheets/PCA9685.pdf#page=25), so 1526 Hz is its highest PWM frequency.

    These statements come from the code, the library and the datasheets.
    The frequency is a calculation: the frequency of the PCA9685's clock on Remo isn't measured.
    The PC [unit tests](../packages/diffbot_base/low-level.md#the-unit-tests) run without the motor driver.
    A Teensy [test sketch]({{ pid_src_url }}/diffbot_firmware/test/motor_controller/test_adafruit_motor_controller.cpp#L17-L74) sends positive, negative and zero commands to the FeatherWing.
    It has no assertion about the signals at the motor terminals.

DiffBot's Grove driver is wired to the Raspberry Pi instead, [through the Grove I2C hub](../power-supply.md#diffbot-four-alkaline-cells-and-the-grove-i2c-motor-driver).
The node for that path, `motor_driver.py` of the `grove_motor_driver` package, is commented out as deprecated in [`minimal.launch`]({{ pid_src_url }}/diffbot_bringup/launch/minimal.launch#L20-L23).
The launch files at the pinned commit therefore start no node that sends motor commands to DiffBot's driver.

## The voltage that the driver loses

The figures above show ideal switches.
The real switches are transistors inside the driver chip, and a transistor needs some voltage across it while it carries current.
During a drive pulse, the current passes through two switches, so the motor gets the supply voltage minus the two switches' voltage drops:

- **L298 (DiffBot):** At 1 A, ST lists a total drop of 1.8 V minimum and 3.2 V maximum for the two transistors, under the test conditions of its [electrical characteristics](https://files.seeedstudio.com/wiki/Grove-I2C_Motor_Driver_V1.3/res/L298datasheet.pdf#page=3): a motor supply of 42 V, a logic supply of 5 V and a junction temperature of 25 °C. The L298 uses bipolar output transistors.
- **TB6612 (Remo):** At 1 A, Toshiba's [electrical characteristics](https://cdn.sparkfun.com/assets/0/1/b/b/3/TB6612FNG.pdf#page=5) list a typical total drop of 0.5 V for the two switches, with both supplies at 5 V. The TB6612 uses MOSFETs.

These values are for the chips alone, at the datasheets' test current.
[Power Supply](../power-supply.md) follows the voltage from each robot's batteries through its driver board to the motors.
