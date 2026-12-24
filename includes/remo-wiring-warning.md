!!! warning "Three connections differ from the picture"
    Connect these three as the list says, and not as the picture shows them:

    - **3.3 V and GND:** take both from the Teensy, from its pins for 3.3 V and GND. Leave out the red and the black wire between the Raspberry Pi and the breadboard. The breadboard also supplies the logic of the motor driver. When that logic gets its power from the Raspberry Pi, the driver keeps its last command after the Teensy loses power, and the motors keep running. With the Teensy as the supply, the wheels stopped at once when the Teensy's USB cable was pulled ([bench check on Remo](https://github.com/ros-mobile-robots/diffbot/issues/169#issuecomment-6600057117)).
    - **Encoders:** the encoder of the left motor, which is on `M4`, goes to the Teensy's pins 5 and 6. The encoder of the right motor, which is on `M3`, goes to pins 7 and 8. The picture has them the other way round.
    - **Motor battery:** Remo has eight NiMH AA cells, as [Power Supply](/power-supply.md#remo-eight-nimh-cells-and-the-adafruit-featherwing) explains. The picture shows four AAA cells.
