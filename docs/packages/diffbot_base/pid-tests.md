---
description: "How unit tests check the PID of a wheel and the calls to the motor driver on the PC: the sum of the errors at a zero target and at the output's limit, the reset, and the order of the calls."
---

# Wheel PID Tests

Each wheel of the robot has a [PID controller](pid.md) in the firmware, which turns the difference between the target speed and the measured speed into a motor command. A mistake in the PID or in the order of the motor driver's calls can keep a wheel turning after a stop. It can also drive the wheel in a new direction with the old [duty cycle](../../theory/actuation.md#pwm-and-the-duty-cycle), the share of time for which the motor gets its voltage. On the robot, such a mistake is hard to tell apart from friction, a weak battery or a badly tuned gain, one of the PID's three factors. Unit tests therefore check both parts on the PC, with chosen numbers and without a motor. This page walks through these tests.

The tests are in two suites of diffbot's firmware, both written with [GoogleTest](../../development/firmware-unit-tests.md#which-framework-for-a-new-test):

| Suite | What the tests check | Number |
| :-- | :-- | :-- |
| [PID]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp) | The PID's output, and what the PID stores | 14 tests, 24 cases |
| [Motor driver]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp) | The calls to the motor driver's library | 8 tests, 8 cases |

Ten of the PID's tests run once forward and once backward, which gives 4 + 2 · 10 = 24 test cases. The first suite gives the PID chosen target speeds and measured speeds. The second suite sends chosen motor commands, which are whole numbers and don't come from a PID.

## Run the tests

Run both suites in the [firmware container](../../development/firmware-container.md) on your PC, from the root folder of your diffbot clone:

```console
.docker/firmware/run.sh pio test \
  -e native_googletest \
  --filter googletest/test_pid \
  --filter googletest/test_adafruit_motor_controller
```

PlatformIO prints each test case with `[PASSED]` or `[FAILED]`, and the last line counts 32 test cases. This page takes the PID's suite first, then the motor driver's, and follows the order of the tests within each suite. [Firmware Unit Tests](../../development/firmware-unit-tests.md#run-the-tests) explains the command and what a failed test looks like.

## The shared setup of the PID's tests

The firmware calculates the motor command of each wheel in control steps, at a nominal rate of 20 Hz. The error is the target speed minus the measured speed. In each step, the PID adds three parts, which the pictures call P, I and D:

- **P:** uses the error of this step.
- **I:** uses the sum of the errors.
- **D:** uses the change of the error since the step before.

Each part has its gain, the factor that weighs it. The PID returns the output in PWM units, the unit of the motor command, and the output can have a fraction, such as 1.4. On the robot, [`write()`](pid.md#the-feedback-loop-of-one-wheel) drops the fraction, because the motor driver takes whole numbers.

The PID's tests use gains and limits of their own, so that a new tuning of the robot doesn't change what they check. The wheel in most tests is held back: its target is 10 rad/s, and it turns at 0.2 rad/s. [Lines 9–41]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L9-L41) hold the values and the [fixture](../../development/firmware-unit-tests.md#tests-that-share-a-setup-a-fixture) `PidTest`, a class from which GoogleTest makes a new object for each test. Look at `pid_`, the new PID that each test gets, with both limits of its output, −255 and 255:

```cpp title="test_pid.cpp: the values and the fixture" linenums="9"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:9:41"
```

The tests compare numbers with four [assertions of GoogleTest](https://github.com/google/googletest/blob/v1.17.0/docs/reference/assertions.md):

- **`EXPECT_EQ`:** asks for exactly the same number.
- **`ASSERT_EQ`:** asks for exactly the same number too. A failure ends the test at once, while the other three let it run on.
- **`EXPECT_NEAR`:** allows a difference of at most `TOLERANCE`, 0.0001 in the unit of the compared quantity. The gains are stored with about seven digits, so calculated values can differ a little.
- **`EXPECT_GT`:** asks for a number greater than the second one.

Each test has a picture. A number in a blue disc is a check, and the list under the picture says what it compares. Some checks ask only for the sign of a value, or compare it with another value. The dashed line is the limit of the output. All values are calculated with the tests' gains, and only the marked ones are checked.

--8<-- "includes/pid-tests-style.html"

## A new PID and its first step

The first test looks at a PID that has run no control step, [lines 43–49]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L43-L49). The four functions return what the PID stores: the error, the sum of the errors, the change of the error and the previous error. Each has to be exactly zero:

```cpp title="test_pid.cpp: the state of a new PID" linenums="43"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:43:49"
```

The second test runs one step, [lines 51–55]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L51-L55). The target is 1 rad/s, and the wheel stands still. The error, the sum of the errors and the change of the error are then all 1 rad/s. The output has to be the sum of the three gains, 0.6 + 0.3 + 0.5 = 1.4, within the tolerance:

```cpp title="test_pid.cpp: the first output" linenums="51"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:51:55"
```

A part that is missing changes this output. Two gains that are swapped don't change it, because all three inputs are the same. In the picture of the second test, compare the three part bars with the output next to them:

--8<-- "includes/pid-tests-new-pid.html"

## An error that the limit keeps out

This test uses small numbers, so that you can calculate both steps by hand. It makes a PID of its own with a limit of 10 and all three gains at 1, [lines 57–69]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L57-L69). The error is 4 rad/s in both steps. Look at the two checks after each [`compute()`](pid.md#the-sum-of-the-errors), one for the output and one for the sum, both within the tolerance:

```cpp title="test_pid.cpp: two steps with a limit of 10" linenums="57"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:57:69"
```

In step 1, the change of the error is 4 rad/s too. The P, I and D terms give the raw output, 4 + 4 + 4 = 12. This is above the limit, and the new error pushes the raw output up. The PID has to return 10, and the stored sum has to stay at 0 rad/s.

Step 2 therefore starts from a sum of zero again. The error is still 4 rad/s, so its change is zero, and the raw output is 4 + 4 + 0 = 8. The PID has to return 8 and to store the sum of 4 rad/s. In the picture, compare the two output bars with the dashed line:

--8<-- "includes/pid-tests-small-limit.html"

## The reset

[`reset()`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L69-L75) clears what the PID stores. The firmware calls it [when a wheel command is too old](low-level.md#when-a-command-is-too-old). The test runs two steps with different errors, so that none of the four stored values is zero, and then resets the PID, [lines 71–83]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L71-L83). After that, each value has to be exactly zero:

```cpp title="test_pid.cpp: reset() clears the state" linenums="71"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:71:83"
```

In the picture, compare the values before the reset with those after it:

--8<-- "includes/pid-tests-reset.html"

## The tests that run in both directions

The other ten tests use the fixture `PidDirectionTest`, which adds a direction to `PidTest`, [lines 85–105]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L85-L105). Look at `sign_`, which turns the target and the wheel's speed around, and at `reachOutputLimit()`, which runs 100 control steps with the held back wheel:

```cpp title="test_pid.cpp: the direction and the held back wheel" linenums="85"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:85:105"
```

GoogleTest runs each of these tests with both directions. The case's name ends with `Forward` or `Backward`, [lines 229–232]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L229-L232):

```cpp title="test_pid.cpp: both directions" linenums="229"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:229:232"
```

The text and the pictures show the direction forward. Backward, every speed, output and sum has the other sign, with one exception that [A target of zero](#a-target-of-zero) names.

In `reachOutputLimit()`, the error is 10 − 0.2 = 9.8 rad/s in each step. With the test's gains, the sum grows by 9.8 rad/s per step until step 84, where it is 823.2 rad/s and the output is 252.84. In step 85, the raw output would be 255.78, beyond the limit of 255. From then on, the output is 255 and the sum stays at 823.2 rad/s.

## The output at its limit

The motor driver takes at most 255, in PWM units. Three tests check the output and the sum of the errors at this limit. The first one needs a single step, [lines 107–110]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L107-L110). The target is 1000 rad/s, a speed that no wheel reaches, so the raw output is 1400. The PID has to return exactly 255:

```cpp title="test_pid.cpp: the limit of the output" linenums="107"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:107:110"
```

The next two tests hold the wheel back for 200 steps, [lines 112–134]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L112-L134). They note the sum after step 100 in `integral_at_limit`. In each of the 100 steps after that, the output has to be exactly at the limit. After step 200, the sum has to be exactly the noted one:

```cpp title="test_pid.cpp: the sum at the limit" linenums="112"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:112:134"
```

The second of the two tests has an I gain of −0.3, which drives the output to the other limit: the sum reaches 862.4 rad/s in step 88, and the output is at −255 from step 89 on. A negative gain makes no sense on the robot. In the test, the output at the limit has the opposite sign of the error, so the test fails if the PID looks only at the sign of the error.

In the two pictures with curves, follow the sum of the errors. It grows until the output reaches its limit, 255 in the first test and −255 in the second one, and then runs level:

--8<-- "includes/pid-tests-limit.html"

## A wheel that is too fast at the limit

An error that moves the raw output back toward the allowed range has to join the sum, also while the raw output is still beyond the limit. This test creates such a step, [lines 136–149]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L136-L149). After the held back wheel, it doubles the I gain with [`updateConstants()`]({{ pid_src_url }}/diffbot_firmware/lib/pid/pid.cpp#L56-L67), which replaces the three gains, so that the stored sum alone would give an output of 493.92. Then the wheel turns 1 rad/s too fast:

```cpp title="test_pid.cpp: a wheel that is too fast at the limit" linenums="136"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:136:149"
```

The output has to stay at exactly 255, and the sum has to be 1 rad/s smaller, within the tolerance. A PID that keeps every error out at the limit would leave the sum as it is, and the test would fail. In the picture, compare the two columns:

--8<-- "includes/pid-tests-too-fast.html"

## An I gain of zero

Two tests set the I gain to zero, [lines 151–175]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L151-L175). The first one holds the wheel back for 100 steps, and the sum has to be exactly zero after each of them. The second one fills the sum and then calls [`updateConstants()`](pid.md#a-wheel-that-stops) twice, with an I gain of zero and with the old gain. The sum has to be exactly zero after both calls:

```cpp title="test_pid.cpp: an I gain of zero" linenums="151"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:151:175"
```

No control step runs between the two calls. On the robot, two messages with gains can arrive like this. The test calls the PID directly and sends no message. In the pictures, compare the sum with the framed values and with the marked steps:

--8<-- "includes/pid-tests-zero-gain.html"

## A target of zero

When the target becomes zero, the PID has to clear the sum of the errors. Otherwise, the old sum could keep the wheel turning after a stop. Two tests check this, [lines 177–202]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L177-L202). In both, the held back wheel first fills the sum, so that there is something to clear:

```cpp title="test_pid.cpp: a target of zero" linenums="177"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:177:202"
```

- **The first test, a stop:** after the held back wheel, the wheel turns at its target speed for one step, so the error is zero. In the next step the target is zero, and the wheel still turns at 10 rad/s. The error is −10 rad/s, and so is its change. The output has to be −10 · (0.6 + 0.5) = −11, within the tolerance. A PID that kept adding the errors to the sum at a target of zero would return about 233, in the direction of the rotation.
- **The second test, four speeds:** the wheel's speed is 1000, −1000, 0.2 and −0.2 rad/s in four steps with a target of zero. The sum has to be exactly zero after each step. For the 100 steps that build up the sum, the backward case uses a target of −10 rad/s and a measured speed of −0.2 rad/s. Both cases then use the same four speeds.

In the first picture, the output bar points down, against the rotation of the wheel. In the second one, the speed in step 103 is only 0.2 rad/s, and the output is still at its limit. The change of the error is large there, −1000.2 rad/s, because the speed was −1000 rad/s in the step before:

--8<-- "includes/pid-tests-zero-target.html"

## A target that changes its sign

A target can change from forward to backward without a zero in between. Such a change doesn't clear the sum, [lines 204–217]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L204-L217). In this test, the sum is 823.2 rad/s after the held back wheel. The new target is −10 rad/s, and the wheel stands still:

```cpp title="test_pid.cpp: the target changes its sign" linenums="204"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:204:217"
```

The sum has to be 10 rad/s smaller after the first step and 20 rad/s smaller after the second one, within the tolerance. The first output has to be above zero, still in the old direction. The test records this behavior of the PID, so that a change of it is noticed. In the picture, follow the sum from step to step:

--8<-- "includes/pid-tests-sign-change.html"

## A reset PID and a new one

The last test of the PID compares two of them, [lines 219–227]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp#L219-L227). One has run the steps with the held back wheel and is reset, and the other one is new. Both then run the same step, and the two outputs have to be exactly equal:

```cpp title="test_pid.cpp: a reset PID and a new one" linenums="219"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_pid/test_pid.cpp:219:227"
```

In the picture, compare the outputs of the two PIDs:

--8<-- "includes/pid-tests-reset-and-new.html"

## The order of the calls to the motor driver

[`AdafruitMotorController::setSpeed()`]({{ pid_src_url }}/diffbot_firmware/lib/motor_controllers/adafruit_feather_wing/adafruit_feather_wing.cpp#L21-L43) passes a motor command on to Adafruit's library. [How Remo sets direction, duty cycle and frequency](../../theory/actuation.md#how-remo-sets-direction-duty-cycle-and-frequency) explains why the firmware requests a PWM output that is off before it requests a new direction. The tests check which calls the library gets, and in which order.

The tests run on the PC, which has no motor driver connected. A stand-in therefore replaces the library's header, [lines 11–30]({{ pid_src_url }}/diffbot_firmware/test/fakes/arduino_libraries/Adafruit_MotorShield.h#L11-L30). It has functions with the same names, but instead of sending anything, each one only adds its name to a list of texts. `run()` and `setSpeed()` add their number too. The test then reads the list with `getCalls()`:

```cpp title="Adafruit_MotorShield.h: the stand-in for the motor" linenums="11"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/fakes/arduino_libraries/Adafruit_MotorShield.h:11:30"
```

The test file has names for these texts, and a fixture, [lines 14–43]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp#L14-L43). `setSpeedAndCollectCalls()` clears the list, sets one motor command, and returns the calls that this command caused:

```cpp title="test_adafruit_motor_controller.cpp: the values and the fixture" linenums="14"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp:14:43"
```

In each test, the returned list has to be exactly the expected one, with the same calls in the same order. The pictures show the calls as code: `fullOff()` stands for the text `fullOff`, `run(FORWARD)` for `run 1`, `run(BACKWARD)` for `run 2`, `run(RELEASE)` for `run 4`, and `setSpeed(5)` for `setSpeed 5`.

Two functions in these pictures have the name `setSpeed()`. The one above a blue frame belongs to `AdafruitMotorController` and takes the motor command with its sign. The calls in the frame are the library's functions that this command has to cause, the first call on top. The library's own `setSpeed()` takes only the magnitude.

### The first command

Nothing is known about the motor driver's outputs when the firmware starts. The first command therefore has to begin with [`fullOff()`](../../theory/actuation.md#the-zero-command), for each direction and for zero, [lines 45–59]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp#L45-L59):

```cpp title="test_adafruit_motor_controller.cpp: the first command" linenums="45"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp:45:59"
```

In each picture, read the command first and then the calls in the frame from top to bottom:

--8<-- "includes/pid-tests-first-command.html"

### The same direction and a new one

Two tests send one command after another. The first command has the magnitude 120 and the second one 5, in PWM units, [lines 61–79]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp#L61-L79). In the first test, both commands have the same direction: 120 and 5, then −120 and −5. The second command has to cause [`run()`](../../theory/actuation.md#a-new-direction) with this direction and `setSpeed()`, and must not cause `fullOff()`. In the second test, the direction changes: 120 and −5, then −120 and 5. `fullOff()` has to come first, then `run()` with the new direction, then `setSpeed()`:

```cpp title="test_adafruit_motor_controller.cpp: the next command" linenums="61"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp:61:79"
```

In the pictures, compare the signs of the two commands before each frame, and look for `fullOff()` in the frame:

--8<-- "includes/pid-tests-direction.html"

### A stop

A command of zero has to cause [`fullOff()`](../../theory/actuation.md#the-zero-command) and then `run(RELEASE)`, [lines 81–95]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp#L81-L95). The first test sends the zero after each direction. The second one sends it twice, and the repeated zero has to cause both calls again:

```cpp title="test_adafruit_motor_controller.cpp: a command of zero" linenums="81"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp:81:95"
```

In the pictures, each checked zero has the same two calls, whatever the command before it was:

--8<-- "includes/pid-tests-stop.html"

### A start after a stop

The last test gives [`AdafruitMotorController`](#the-order-of-the-calls-to-the-motor-driver) three commands: 120, 0 and 5. The third one requests forward drive again, the direction from before the zero, [lines 97–105]({{ pid_src_url }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp#L97-L105). Its first call has to be [`fullOff()`](../../theory/actuation.md#a-new-direction), as for a change of the direction. `setSpeed()` has to be the last call, because it ends the full off:

```cpp title="test_adafruit_motor_controller.cpp: a start after a stop" linenums="97"
--8<-- "{{ pid_src_raw }}/diffbot_firmware/test/googletest/test_adafruit_motor_controller/test_adafruit_motor_controller.cpp:97:105"
```

In the picture, the first two commands only prepare the third one, whose calls are in the frame:

--8<-- "includes/pid-tests-restart.html"

## What the tests don't show

- **The motion of a wheel:** the tests give the PID chosen speeds. They have no motor, no friction and no battery. [Stopping times on Remo](pid.md#stopping-times-on-remo) has the times that were measured on the robot, with its wheels off the ground.
- **The way from the PID to the motor:** no test here runs [`BaseController::write()`]({{ pid_src_url }}/diffbot_firmware/lib/base_controller/base_controller.h#L472-L491), which calls the PIDs of both wheels and passes their outputs on.
- **The signals:** the stand-in only writes down the calls. The voltage at the motor and the time between two transfers to the motor driver aren't checked.
- **A failed transfer:** `setSpeed()` gets no result from the library's calls, and the stand-in has no bus on which a transfer could fail.
- **The robot's gains:** the tests use their own gains. Whether the gains in [`diffbot_base_config.h`]({{ pid_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L23-L25) suit the robot is a question of [tuning](pid.md#pid-tuning).
