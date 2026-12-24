# DC Motors and Motor Drivers

DiffBot and Remo each have two drive wheels, each powered by a [DG01D-E](../DG01D-E-motor-with-encoder.md) brushed DC motor.
A motor driver reverses the voltage across the motor to change direction.
It adjusts the average voltage with pulse-width modulation (PWM) to control how fast the wheel turns.
Remo uses the [Adafruit DC Motor + Stepper FeatherWing](https://www.adafruit.com/product/2927) with TB6612 chips.
DiffBot uses the [Grove I2C Motor Driver V1.3](../grove_motor_driver.md) with an L298.

This page follows one motor: why a voltage turns it, how the [four switches of an H-bridge](#the-h-bridge) reverse that voltage, how PWM sets its average, and how much voltage a driver loses.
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

??? note "Other versions of the rule"
    The rule exists in several versions, which put the three directions on different fingers.

    - **Thumb on the current:** Texas Instruments' [Motor Control Compendium](https://www.ti.com/download/trng/docs/c2000/TI_MotorControlCompendium_2010.pdf#page=6) points the right thumb along the current, the index finger along the field from N to S, and the middle finger along the force. In German, this version is known as the [Drei-Finger-Regel or UVW rule](https://de.wikipedia.org/wiki/Drei-Finger-Regel#UVW-Regel), for Ursache, Vermittlung, Wirkung: cause, mediation, effect.
    - **Left hand:** [Fleming's left-hand rule](https://en.wikipedia.org/wiki/Fleming%27s_left-hand_rule_for_motors) points the left thumb along the motion of the wire, the first finger along the field and the second finger along the current.

    Tried on the wire in the figure, with the current into the page and the field to the right, each version gives a force that points down, as the figure shows.

The next figure shows how the brushes and the commutator keep the torque in one direction.
It looks along the shaft of a motor with a single winding, from the commutator's end.
The winding is one loop of wire.
Its two long sides, a and b, run along the shaft and are joined at the far end, so each side shows as the end of such a wire.
Its labels say which parts stay in place and which turn with the shaft.
Follow the current from the + lead through the + brush into the commutator segment that the brush touches, through the winding, and out through the other segment to the − brush.
Then follow side a of the winding and its segment, marked a, from the first view to the second, half a turn later.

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
It has four switches, named Q1 to Q4 as in [AN905's Figure 8](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4).
A closed switch conducts, and an open switch doesn't.
The supply rail, +V, runs along the top of the circuit.
Ground, the circuit's 0 V reference, runs along the bottom, and the drawings label it GND.
Two legs stand between the rails, each with two switches in a row: Q1 above Q2 on the left, and Q3 above Q4 on the right.
Each leg is a half-bridge.
The motor M lies across the middle, from the left half-bridge to the right one.
Drawn this way, the circuit looks like the letter H, which gives it its name.

The motor has two terminals, one for each of its two leads.
The drawings mark them as solid dots.
L is where the left lead meets the left half-bridge, between Q1 and Q2.
R is where the right lead meets the right half-bridge, between Q3 and Q4.
The upper switch of a half-bridge connects its terminal to +V when it closes, and the lower switch connects its terminal to ground.
L and R carry no plus or minus sign, because the bridge can make either of them the positive one.

--8<-- "includes/actuation-h-bridge.html"

AN905's [Table 1](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4) lists four modes of the bridge, each with the switches that it closes.
Forward and Reverse swap which motor terminal connects to +V.
Coast leaves both terminals open.
In Brake, as drawn here, both connect to ground.
The next four drawings show one mode each, with every part in the same place as above.
In each drawing, find the closed switches first: the lever of a closed switch touches both of its contacts.
Then trace the highlighted path, or find the break that leaves the motor disconnected.

### Forward

<div class="grid" markdown>

--8<-- "includes/actuation-h-bridge-forward.html"

<div markdown>

Q1 and Q4 are closed.
Q1 connects L to +V, and Q4 connects R to ground, which makes L the positive terminal.
Trace the current from +V through Q1 to L, through the motor from L to R, and through Q4 to ground.
The supply drives the motor in one direction.
Which way a wheel then turns depends on how its motor's leads are connected.

</div>

</div>

### Reverse

<div class="grid" markdown>

--8<-- "includes/actuation-h-bridge-reverse.html"

<div markdown>

Q2 and Q3 are closed.
Q3 connects R to +V, and Q2 connects L to ground, which makes R the positive terminal.
Trace the current from +V through Q3 to R, through the motor from R to L, and through Q2 to ground.
The voltage across the motor and its current are reversed, and the supply drives the motor in the other direction.

</div>

</div>

### Coast

<div class="grid" markdown>

--8<-- "includes/actuation-h-bridge-coast.html"

<div markdown>

All four switches are open.
No switch connects L or R to +V or to ground, so no current has a closed path.
AN905 calls the ends of the winding [floating](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4) in this mode.
A motor that still turns produces a voltage between L and R, its [back EMF](#the-brushed-dc-motor), but with ideal switches that voltage drives no current.
The bridge neither drives nor brakes the motor, and friction and the load slow it to a stop.
In a real bridge, a current that still flows in the winding runs on for a moment through the [diodes across the switches](#diodes-and-capacitors-across-the-switches).

</div>

</div>

### Brake

<div class="grid" markdown>

--8<-- "includes/actuation-h-bridge-brake.html"

<div markdown>

Q2 and Q4 are closed.
They are the low-side switches, the ones next to ground, and they connect L and R to ground.
The ground rail then joins the motor's two terminals, which is called low-side braking.
Follow the highlighted loop from L through Q2, along the ground rail, through Q4 to R, and back through the motor.
A motor that still turns drives a current around this loop with its back EMF.
The torque of that current opposes the rotation and [brings the motor to a rapid halt](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4).
The loop has no arrowhead, because the current's direction depends on which way the motor turns.

</div>

</div>

### Other switch settings

- **One closed switch:** One terminal connects to a rail, and the other stays open. With ideal switches no current has a closed loop, and the motor coasts. Neither the TB6612's [H-SW control function](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG#page=4) nor the L298's [Figure 6](https://files.seeedstudio.com/wiki/Grove-I2C_Motor_Driver_V1.3/res/L298datasheet.pdf#page=6) has an input setting that closes a single switch.
- **Q1 and Q3 closed:** Both terminals connect to +V. The motor brakes as in Brake, with its loop through the supply rail in place of the ground rail.

!!! warning "Shoot-through"

    Closing both switches of one half-bridge, Q1 and Q2 or Q3 and Q4, connects +V straight to ground.
    This short circuit is called shoot-through, and [AN905 warns](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4) that it damages the switches.
    The TB6612 guards against it by itself: its datasheet describes a [dead time](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG#page=4), a brief interval with both switches of a half-bridge off, each time the chip changes its mode.

### How the TB6612 and the L298 select a mode

Each chip sets its switches from the voltages at a few control inputs.
Inside the chips, the switches are transistors, electronic parts that a control signal switches on and off.
High and low are the two voltage levels that a control input reads as 1 and 0.

- **TB6612 (Remo):** The chip has two outputs for each motor, OUT1 and OUT2. The drawings put OUT1 at the terminal L and OUT2 at the terminal R. Three inputs set the two outputs: IN1, IN2 and PWM. A fourth input, the standby input STBY, serves both of the chip's bridges. The datasheet's [H-SW control function](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG#page=4) lists every input setting. With STBY and PWM high, IN1 and IN2 choose one of the four modes. A low PWM input turns both drive modes into Short brake. [PWM and the duty cycle](#pwm-and-the-duty-cycle) shows what Remo does with that input. A low STBY input opens all switches, whatever the other inputs are.
- **L298 (DiffBot):** The datasheet's [Figure 6](https://files.seeedstudio.com/wiki/Grove-I2C_Motor_Driver_V1.3/res/L298datasheet.pdf#page=6) shows one bridge with two inputs, C and D, and an enable input, Ven. C sets the half-bridge at one motor terminal, and D sets the half-bridge at the other. The drawings put C's half-bridge on the left. Ven switches the whole bridge on. With Ven high, a high input connects its terminal to the supply, and a low input connects its terminal to ground. The datasheet's [block diagram](https://files.seeedstudio.com/wiki/Grove-I2C_Motor_Driver_V1.3/res/L298datasheet.pdf#page=1) shows why: a high input switches on the upper transistor of its half-bridge, and a low input the lower one. With Ven low, all four switches are open, whatever C and D are.

The table gives, for each mode, the name in the chip's datasheet and the input setting that selects the mode.
The column TB6612 (Remo) takes STBY and PWM as high.
CW and CCW stand for clockwise and counterclockwise.

| Mode | TB6612 (Remo) | L298 (DiffBot) |
| --- | --- | --- |
| Forward | CW: IN1 high, IN2 low | Forward: Ven high, C high, D low |
| Reverse | CCW: IN1 low, IN2 high | Reverse: Ven high, C low, D high |
| Coast | Stop: IN1 low, IN2 low | Free running motor stop: Ven low |
| Brake | Short brake: IN1 high, IN2 high | Fast motor stop: Ven high, C low, D low |

- **Stop:** The TB6612 turns off both outputs, which its datasheet marks "high impedance". Impedance is how strongly a part of a circuit opposes a current, and an output that is off connects its terminal to neither +V nor ground. A spinning motor can still produce a voltage between L and R, while both leads [float](#coast).
- **Short brake:** Both outputs are low, which closes the grounded loop of [Brake](#brake), a short circuit across the motor.
- **Fast motor stop:** The L298's datasheet gives this name to every setting with Ven high and C equal to D. Both low closes Q2 and Q4, the low-side braking drawn above. Both high closes Q1 and Q3 and brakes through the supply rail.

### Diodes and capacitors across the switches

The drawings above show ideal switches.
In [AN905's Figure 8](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4), the switches are MOSFETs, one kind of transistor.
Each of them has two more parts in parallel with it, which means between the same two points of the circuit: a diode, D1 to D4, and a capacitor, C1 to C4.

A diode lets a current pass in one direction only.
Its symbol is a triangle that points in that direction, with a bar across its tip.
Each of the four diodes points up, toward +V.
Pointing up, a diode conducts only while the voltage at its lower end is higher than the voltage at its upper end.
The supply alone never causes such a voltage, because no point of the bridge lies above +V or below ground.
No current from the supply therefore passes a diode, and an open switch still stops the supply's current, although a diode sits beside it.

The winding can cause such a voltage.
The winding is a coil, and a coil has [inductance](https://en.wikipedia.org/wiki/Inductance): it keeps its current flowing for a moment after the switches open.
The drawing shows that moment after Forward.
Q1 and Q4 have just opened, and the current still runs through the motor from L to R.
To keep that current flowing, the winding pulls the voltage at L below ground and pushes the voltage at R above +V, far enough for D2 and D3 to conduct.
Trace the current from ground up through D2 to L, through the motor, and from R up through D3 into +V.

--8<-- "includes/actuation-h-bridge-diodes.html"

Without the diodes, that current would have no path.
AN905 says that the diodes [protect the MOSFETs from current spikes](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4) that the motor generates when the MOSFETs switch off.
It adds that separate diodes are only needed if the diodes inside the MOSFETs are not sufficient.
The TB6612's datasheet draws a diode current in its [H-SW operating description](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG#page=4): in the transition shown there, one lower switch stays closed, and during the dead time the current comes up from ground through the diode across the other lower switch.
The L298's datasheet draws the four diodes outside the chip, around the motor, in its [Figure 6](https://files.seeedstudio.com/wiki/Grove-I2C_Motor_Driver_V1.3/res/L298datasheet.pdf#page=6).

A capacitor takes up charge when the voltage across it rises and gives the charge back when that voltage falls, which smooths fast changes of the voltage.
The four capacitors are optional.
AN905 gives them [a value in the range of 10 picofarads (pF)](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=4), which is very small, and one purpose: they reduce the radio interference from the sparks at the commutator.

## PWM and the duty cycle

To lower the average voltage, a motor driver doesn't make a lower voltage.
It switches the full supply voltage $V_\text{supply}$ on and off many times per second.
This is called pulse-width modulation (PWM).

Each stretch of time with the voltage on is a drive pulse, and it lasts the on-time $t_\text{on}$.
From the start of one drive pulse to the start of the next is one period, which lasts the time $T$, [about 0.66 ms on Remo](#from-the-request-to-the-period).
The duty cycle $D$ is the share of the period that the drive pulse takes:

$$
D = \frac{t_\text{on}}{T}
$$

In this PWM example, which is how Remo's TB6612 runs, the [H-bridge](#the-h-bridge) alternates between Forward and Brake.
<a id="the-two-switch-states-of-a-pwm-period"></a>The two drawings show the two switch states of one PWM period, for a forward command.
Follow the current through M in both drawings, then trace how it returns between the pulses:

<div class="grid" markdown>

--8<-- "includes/actuation-pwm-drive.html"

--8<-- "includes/actuation-pwm-brake.html"

</div>

- **During each drive pulse:** Q1 and Q4 are closed, as in [Forward](#forward). The supply drives a current through the motor from L to R.
- **Between the pulses:** Q1 opens and Q2 closes, while Q4 stays closed. Q2 and Q4 connect both terminals to ground, which is the low-side braking of [Brake](#brake). The winding keeps its current flowing for a moment, still from L to R. That current returns through Q4, the ground rail and Q2, and none of it comes from the supply.

The second drawing's arrowhead shows the current right after a drive pulse.
In the real chip, the current takes the diode across Q2 for the short dead time before Q2 closes, as the TB6612's datasheet draws it in its [H-SW operating description](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG#page=4).
A reverse command mirrors the two states: Q3 and Q2 are closed during each drive pulse, and between the pulses Q3 opens and Q4 closes.

Remo brakes between the pulses because of the way its chip and its library work together: [the reason for the short brake](#between-the-drive-pulses) is in the box on Remo.

The voltage across the motor is measured here from L to R.
With ideal switches, that voltage is the supply voltage during each drive pulse of the forward command and 0 V while both terminals are connected to ground.
A reverse command gives the same pulses with the opposite sign.
The average terminal voltage $V_\text{average}$ of the forward command is the duty cycle times the supply voltage, as in [AN905's Equation 1](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=5):

$$
V_\text{average} = D \, V_\text{supply}
$$

The motor's current doesn't switch on and off with the voltage.
The winding's inductance opposes changes in its current: the current rises a little during each drive pulse and falls a little between the pulses.
AN905 says that the winding [acts as a low-pass filter](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=5), a part that lets slow changes pass and smooths fast ones.
A PWM signal of sufficient frequency then gives a stable current in the winding.
The motor turns nearly as it would with a steady voltage of $V_\text{average}$ across it.

The figure draws the motor voltage $V_\text{motor}(t)$ of a forward command, from L to R, against the time $t$, for three duty cycles. With ideal switches and a period that starts at $t = 0$, the voltage is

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
Its period is Remo's nominal PWM period, and the link in the caption leads to the calculation.
The plot shows voltage, not speed.
A wheel at a duty cycle of 50 % need not turn at half of its full speed, because the speed also [depends on the load](https://ww1.microchip.com/downloads/en/AppNotes/00905B.pdf#page=5).

<a id="one-pwm-period-in-counts"></a>On Remo's driver board, a PCA9685 chip makes the PWM signal.
The chip has a counter of 12 bits, which [counts from 0 to 4095](https://cdn-shop.adafruit.com/datasheets/PCA9685.pdf#page=16) and then starts over.
One run of the counter is one PWM period.
Twelve bits give $2^{12} = 4096$ values, so the counter divides each period into 4096 equal time slots, its counts.
For each output, the chip stores the count at which the output switches on and the count at which it switches off.

For a command other than zero, Adafruit's library, version 1.1.4, switches the TB6612's PWM input on at count 0 and off at count $16 \cdot \lvert u \rvert$.
[`Adafruit_DCMotor::setSpeed()`](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/Adafruit_MotorShield.cpp#L249-L256) multiplies the magnitude by 16, and [`Adafruit_MotorShield::setPWM()`](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/Adafruit_MotorShield.cpp#L90-L95) passes 0 and that product to the chip.
[The zero command](#the-zero-command) is a case of its own.

The factor 16 fits the command to the counter.
`setSpeed()` takes the magnitude as a number of 8 bits, from 0 to 255, which has $2^8 = 256$ values, and $4096 / 256 = 16$.
A step of the magnitude is a change of $\lvert u \rvert$ by 1, and each step keeps the input on for 16 more counts.
For $\lvert u \rvert = 128$, the input is on for $16 \cdot 128 = 2048$ of the 4096 counts, half of the period.
In general, the duty cycle is

$$
D = \frac{16 \cdot \lvert u \rvert}{4096} = \frac{\lvert u \rvert}{256}
$$

The drawing shows one period in counts, for the command 128.
In its upper row, find the count at which the input switches off.
Its lower row enlarges that place and adds the commands 127 and 129, one step below and one step above:

--8<-- "includes/actuation-pwm-counts.html"

The table gives the three commands of the voltage figure above and the highest command:

| Command magnitude $\lvert u \rvert$ | Counts of 4096 | Duty cycle $D$ |
| --: | --: | --: |
| 64 | 1024 | 25 % |
| 128 | 2048 | 50 % |
| 192 | 3072 | 75 % |
| 255 | 4080 | 99.6 % |

The highest command leaves the input off for the last 16 counts of each period.
`setPWM()` switches an output fully on only for a value above 4095, and `setSpeed()` passes 4080 at most.

??? example "How Remo sets direction, duty cycle and frequency"
    <a id="how-remo-sets-direction-duty-cycle-and-frequency"></a>Remo's microcontroller (MCU), a Teensy, commands the FeatherWing over I2C.
    When the wheel command is valid and a control step is due, [`BaseController::write()`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L472-L491) passes each wheel's command to [`AdafruitMotorController::setSpeed()`]({{ pid_src_url }}/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.cpp#L21-L43) as `value`.
    In the excerpt, follow the sign of `value` to the calls of `pMotor_->run()`, its magnitude to the call of `pMotor_->setSpeed()`, and the two places that call `pMotor_->fullOff()` first:

    ```cpp title="adafruit_feather_wing.cpp: setSpeed()" linenums="21"
    --8<-- "{{ pid_src_raw }}/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.cpp:21:43"
    ```

    `pMotor_` points to an `Adafruit_DCMotor`, a motor object of Adafruit's library.
    The library turns these calls into signals for the TB6612.
    The firmware's [`platformio.ini`]({{ pid_src_url }}/diffbot_firmware/platformio.ini#L46) asks for the library with `@^1.1.4`: version 1.1.4, which this page describes, or a later 1.x version.

    - **Direction:** [`Adafruit_DCMotor::run()`](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/Adafruit_MotorShield.cpp#L231-L246) requests a high level on the TB6612's input IN1 and a low level on IN2 for `FORWARD`, the chip's mode CW. For `BACKWARD`, it requests IN1 low and IN2 high, CCW. The FeatherWing's [schematic](https://github.com/adafruit/Adafruit-DC-Stepper-Motor-FeatherWing-PCB) connects the library's two direction pins to the chip's inputs of the same names.
    - <a id="the-zero-command"></a>**Zero command:** A zero command calls [`fullOff()`](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/Adafruit_MotorShield.cpp#L282-L284), which requests a PWM output that is always off, then `run(RELEASE)`, which requests a low level on both direction inputs. [Adafruit's library reference](https://learn.adafruit.com/adafruit-stepper-dc-motor-featherwing/library-reference) says that `RELEASE` cuts power to the motor and applies no braking. The firmware sends this same command to both motors [when the wheel command expires](../packages/diffbot_base/low-level.md#when-a-command-is-too-old). The library's `setSpeed(0)` would pass 0 for both counts, the one for switching on and the one for switching off. NXP's datasheet says that the two counts [should never be the same](https://cdn-shop.adafruit.com/datasheets/PCA9685.pdf#page=25). `fullOff()` sets the chip's bit that [keeps an output always off](https://cdn-shop.adafruit.com/datasheets/PCA9685.pdf#page=24) instead. For the two direction inputs, the library itself [passes 0 for both counts](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/Adafruit_MotorShield.cpp#L104-L109). The calls show what the firmware requests. How the inputs and the motor terminals then behave isn't measured.
    - <a id="a-new-direction"></a>**A new direction:** The library writes the two direction inputs and the PWM input one after the other, each with its own I2C transfer. If the direction came first, the old duty cycle could briefly apply in the new direction, until the last transfer. When the direction differs from [`last_run_command_`]({{ pid_src_url }}/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.h#L84-L87), the last command to `run()`, the firmware therefore calls `fullOff()` first, then `run()` with the new direction, then `setSpeed()` with the new magnitude. The library [ignores the result of each transfer](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/utility/Adafruit_MS_PWMServoDriver.cpp#L66-L77), so the firmware doesn't learn of a failed one. [Wheel PID Tests](../packages/diffbot_base/pid-tests.md#the-order-of-the-calls-to-the-motor-driver) shows how the unit tests check this order.
    - **Duty cycle:** `Adafruit_DCMotor::setSpeed()` multiplies the magnitude by 16. For a command other than zero, the product is the count at which the PCA9685 switches the TB6612's PWM input low in each period, after it set the input high at count 0. [One PWM period in counts](#one-pwm-period-in-counts) explains the 16.
    - <a id="between-the-drive-pulses"></a>**Between the drive pulses:** `run()` sets the two direction inputs, which then stay as they are, and `setSpeed()` changes only the PWM input. The TB6612's [H-SW control function](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG#page=4) gives Short brake for a low PWM input while IN1 and IN2 select CW or CCW. Both outputs are then low, which closes Q2 and Q4 as in [the second of the two drawings above](#the-two-switch-states-of-a-pwm-period). Each low interval of a forward or reverse command is therefore a short brake. The firmware doesn't ask for it: it follows from this chip and this library.
    - **Fast and slow decay:** A driver can also open all four switches between the pulses. The winding's current then runs through two diodes back into the supply, as [just after Forward](#diodes-and-capacitors-across-the-switches), and falls quickly. Texas Instruments' application report on current recirculation calls that [fast decay](https://www.ti.com/lit/an/slva321a/slva321a.pdf#page=4). It calls the loop through the two lower switches, the one that Remo's driver uses, [slow decay](https://www.ti.com/lit/an/slva321a/slva321a.pdf#page=5), because the current falls more slowly there.
    - **Frequency:** Adafruit's [guide](https://learn.adafruit.com/adafruit-stepper-dc-motor-featherwing/pinouts) names the FeatherWing's PCA9685 chip, which the Teensy controls over I2C. The board's [schematic](https://github.com/adafruit/Adafruit-DC-Stepper-Motor-FeatherWing-PCB) shows that the PCA9685's outputs drive the TB6612's direction and PWM inputs. Remo requests 1600 Hz: the firmware's [`setup()`](../packages/diffbot_base/low-level.md#connecting-the-firmware-in-maincpp) calls [`AdafruitMotorController::begin()`]({{ pid_src_url }}/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.h#L51) without an argument, and 1600 is its default. The chip then runs at about 1526 Hz, as the calculation below shows.

    <a id="from-the-request-to-the-period"></a>**From the request to the period:** the PCA9685 takes its counts from a clock, typically its internal oscillator of 25 MHz.
    Its prescaler stores a whole number $p$, and each count lasts $p + 1$ ticks of the clock.
    A period has 4096 counts, so the chip's [PWM frequency](https://cdn-shop.adafruit.com/datasheets/PCA9685.pdf#page=25) is

    $$
    f_\text{PWM} = \frac{f_\text{clock}}{4096 \, (p + 1)}
    $$

    Adafruit's [`Adafruit_MS_PWMServoDriver::setPWMFreq()`](https://github.com/adafruit/Adafruit_Motor_Shield_V2_Library/blob/1.1.4/utility/Adafruit_MS_PWMServoDriver.cpp#L38-L57) solves this formula for $p$.
    Before that, it multiplies the requested frequency by 0.9, which its comment calls a correction for overshoot in the frequency setting.
    It rounds the result to the nearest whole number and writes it to the chip:

    $$
    \begin{aligned}
    p &= \operatorname{round}\left(\frac{25{,}000{,}000\ \text{Hz}}{4096 \cdot 0.9 \cdot 1600\ \text{Hz}} - 1\right) \\
    &= \operatorname{round}(3.24) = 3
    \end{aligned}
    $$

    With $p = 3$, each count takes four clock ticks, and the nominal PWM frequency and period are

    $$
    \begin{aligned}
    f_\text{PWM} &= \frac{25{,}000{,}000\ \text{Hz}}{4096 \cdot (3 + 1)} \approx 1526\ \text{Hz} \\
    T &= \frac{1}{f_\text{PWM}} \approx 0.66\ \text{ms}
    \end{aligned}
    $$

    The value 3 is the [smallest that the chip's prescaler takes](https://cdn-shop.adafruit.com/datasheets/PCA9685.pdf#page=25), so 1526 Hz is its highest PWM frequency.
    The factor 0.9 changes nothing here: without it, the value before rounding would be 2.81, which also rounds to 3.
    A command's on-time is its duty cycle times the period:

    $$
    t_\text{on} = D \, T = \frac{\lvert u \rvert}{256} \, T
    $$

    For $\lvert u \rvert = 128$, that is about 0.33 ms.

    These statements come from the code, the library and the datasheets.
    The frequency is a calculation: the frequency of the PCA9685's clock on Remo isn't measured.
    The PC [unit tests](../packages/diffbot_base/low-level.md#the-unit-tests) run without the motor driver.
    A Teensy [test sketch]({{ pid_src_url }}/diffbot_firmware/test/motor_controller/test_adafruit_motor_controller.cpp#L17-L74) sends positive, negative and zero commands to the FeatherWing.
    It has no assertion about the signals at the motor terminals.

??? note "How DiffBot's driver gets its commands"
    DiffBot's Grove driver takes its commands from the Raspberry Pi over I2C, [through the Grove I2C hub](../power-supply.md#diffbot-four-alkaline-cells-and-the-grove-i2c-motor-driver).
    DiffBot's standard bringup starts no node that sends motor commands to the driver.
    [Grove - I2C Motor Driver V1.3](../grove_motor_driver.md#connection) has the details.

## The voltage that the driver loses

The figures above show ideal switches.
The real switches are transistors inside the driver chip, and a transistor needs some voltage across it while it carries current.
During a drive pulse, the current passes through two switches, so the motor gets the supply voltage minus the two switches' voltage drops.
The table gives that total drop at a current of 1 A, from each chip's datasheet:

| From the datasheet | TB6612 (Remo) | L298 (DiffBot) |
| --- | --- | --- |
| Total drop of the two switches at 1 A | 0.5 V typical, 0.7 V maximum | 1.8 V minimum, 3.2 V maximum |
| Test conditions | Both supplies at 5 V, ambient temperature of 25 °C | Motor supply of 42 V, logic supply of 5 V, junction temperature of 25 °C |
| Output transistors | MOSFETs | Bipolar transistors |
| Source | Toshiba's [electrical characteristics](https://toshiba.semicon-storage.com/info/TB6612FNG_datasheet_en_20141001.pdf?did=10660&prodName=TB6612FNG#page=5) | ST's [electrical characteristics](https://files.seeedstudio.com/wiki/Grove-I2C_Motor_Driver_V1.3/res/L298datasheet.pdf#page=3) |

Even the L298's minimum, 1.8 V, is more than twice the TB6612's maximum, 0.7 V, each under its own test conditions.
These values are for the chips alone, at the datasheets' test current.
[Power Supply](../power-supply.md) follows the voltage from each robot's batteries through its driver board to the motors.
