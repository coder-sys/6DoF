# 6DOF Robot Arm PCA9685 Serial Controller

Arduino firmware for smooth control of a 6-DOF servo robot arm through a PCA9685 PWM driver and a simple serial command protocol.

The firmware is designed for real-time control from a host application such as a Python/MediaPipe motion-mimicry controller. It includes bounded serial processing, partial-line recovery, target smoothing, speed limiting, servo angle constraints, and base-servo inversion.

## Features

- Controls six servo channels through an Adafruit PCA9685 board.
- Smooths incoming target angles with per-joint exponential moving averages.
- Limits angular velocity independently for each joint.
- Prevents serial traffic from starving servo updates.
- Drops malformed or incomplete serial lines safely.
- Supports per-channel angle limits and inversion.
- Starts all six controlled channels at 90 degrees.

## Hardware

- Arduino-compatible board
- Adafruit PCA9685 16-channel PWM/servo driver
- Six servos for the robot arm
- External servo power supply sized appropriately for your servos

> Do not power multiple high-current servos directly from the Arduino 5V pin. Use a suitable external servo supply and connect the grounds together.

## Channel Mapping

| Channel | Joint | Serial command |
|---|---|---|
| CH0 | Base | `B<angle>` |
| CH1 | Depth / arm raise-lower | `D<angle>` |
| CH2 | Elbow | `E<angle>` |
| CH3 | Pitch | `P<angle>` |
| CH4 | Roll | `R<angle>` |
| CH5 | Gripper | `<angle>` |

Angles are integers from `0` to `180`, terminated by a newline.

Examples:

```text
B90
D110
E75
P120
R45
30
```

The last example sends `30` degrees to the gripper because commands without a prefix are interpreted as CH5 gripper commands.

## Python Controller

The companion controller in `python/ultimate_6dof_control_FIXED.py` uses OpenCV and MediaPipe to track hand/arm motion and send joint targets to the Arduino.

Install its dependencies with:

```bash
pip install -r requirements.txt
```

Then connect the Arduino and run:

```bash
python python/ultimate_6dof_control_FIXED.py
```

The controller auto-detects common Arduino/USB serial adapters and communicates at 115200 baud.

## Arduino Dependencies

Install the following library through the Arduino Library Manager:

- `Adafruit PWM Servo Driver Library`

The firmware also uses Arduino's built-in `Wire` library.

## Wiring

Typical PCA9685 connections:

| PCA9685 | Arduino |
|---|---|
| VCC | 5V logic supply |
| GND | GND |
| SDA | SDA |
| SCL | SCL |
| V+ | External servo power |

Servo channels are assigned from CH0 through CH5 according to the mapping above.

## Upload

1. Open `arduino/arduino_pca9685_6dof_serial_smooth_FIXED/arduino_pca9685_6dof_serial_smooth_FIXED.ino` in Arduino IDE.
2. Install the Adafruit PCA9685 library.
3. Select your board and serial port.
4. Upload the sketch.
5. Open the serial monitor at `115200` baud to verify the startup message:

```text
READY (mimicry v3: combined CH2)
```

## Motion Behavior

Each incoming command updates a raw target. The control loop then:

1. Applies an exponential moving average to the target.
2. Limits movement according to the configured degrees-per-second value.
3. Clamps the angle to the configured joint limits.
4. Applies channel inversion when configured.
5. Converts the angle to a PCA9685 pulse value.

The control loop runs approximately every 10 ms.

## Current Joint Limits

| Joint | Minimum | Maximum | Speed |
|---|---:|---:|---:|
| Base | 0° | 180° | 70°/s |
| Depth | 20° | 160° | 80°/s |
| Elbow | 20° | 160° | 65°/s |
| Pitch | 0° | 180° | 110°/s |
| Roll | 0° | 180° | 110°/s |
| Gripper | 10° | 170° | 180°/s |

The base channel is inverted in firmware.

## Serial Anti-Freeze Design

The sketch reads at most 48 serial characters during each pass through `loop()`. This prevents a fast host sender from monopolizing the loop and starving servo updates.

A partial serial line is discarded after 80 ms without a new byte. Oversized lines are also discarded instead of being allowed to block or corrupt subsequent commands.

## Repository Structure

```text
.
├── arduino/
│   └── arduino_pca9685_6dof_serial_smooth_FIXED/
│       └── arduino_pca9685_6dof_serial_smooth_FIXED.ino
├── python/
│   └── ultimate_6dof_control_FIXED.py
├── requirements.txt
├── .gitignore
├── CONTRIBUTING.md
└── README.md
```

## Notes

The `SERVO_MIN` and `SERVO_MAX` pulse values are currently set to `110` and `500`. Calibrate these values for your exact servos before driving joints near their mechanical limits.
