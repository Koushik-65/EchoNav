# EchoNav

### Wearable obstacle detection for the visually impaired

EchoNav is a wearable navigation assistance project designed to help visually impaired individuals detect nearby obstacles through directional vibration feedback.

The goal is an affordable, portable device that processes information locally on an ESP32-S3, without relying on cloud services or an internet connection.

## Current firmware

The Arduino sketch is in [EchoNav/EchoNav.ino](EchoNav/EchoNav.ino).

- A fixed VL53L1X time-of-flight sensor checks straight ahead.
- An HC-SR04 Plus ultrasonic sensor scans center, left, center, and right on an SG90 servo.
- Servo commands ease between positions over 400 ms, followed by 100 ms of settling before a measurement. Physical direction depends on the mounting orientation.
- Two vibration motors provide directional alerts through a DRV8833 driver.
- A separate FreeRTOS task compares camera image patches for possible approaching motion.
- Serial Monitor prints a summary every three seconds while sensing and alerts continue between reports.

Camera processing is experimental. It reports image quality and possible approaching motion in Serial Monitor. Camera-driven alerts and a trained TinyML model are future work.

## Hardware and wiring

| Component signal | ESP32-S3 GPIO |
| --- | --- |
| HC-SR04 Plus TRIG | 2 |
| HC-SR04 Plus ECHO | 40 |
| VL53L1X SDA | 38 |
| VL53L1X SCL | 39 |
| SG90 control | 21 |
| DRV8833 IN1, left motor control | 1 |
| DRV8833 IN3, right motor control | 41 |

The prototype uses the Freenove ESP32-S3 WROOM camera board and a half-size breadboard. The onboard camera uses its existing connector and dedicated GPIOs.

DRV8833 IN2 and IN4 connect to ground. The left motor connects across OUT1/OUT2 and the right motor across OUT3/OUT4. All components share ground.

The bench setup supplies the HC-SR04 Plus and ToF breakout from 3.3 V, the servo from 5 V, and the motor driver through an AMS1117-3.3 regulator. The coin motors are nominally 3 V. Continuous operation and the power budget still need validation. PWM changes average motor drive while retaining the supply's peak voltage.

The built-in microSD slot shares GPIOs 38–40 with the current sensor wiring. Leave the card out with this pin assignment. Camera frames are processed in RAM and the buffers are reused.

## Upload and run

1. Install the **esp32 by Espressif Systems** board package in Arduino IDE.
2. Install **VL53L1X by Pololu** in Library Manager.
3. Open `EchoNav/EchoNav.ino`.
4. Select **ESP32S3 Dev Module** and the board's serial port.
5. Verify and upload the sketch. Allow clearance for the servo, which starts scanning on boot.
6. Open Serial Monitor at **115200 baud**.

| Serial command | Action |
| --- | --- |
| `m` | Enable vibration alerts |
| `x` | Stop vibration alerts |

Motor alerts start disabled after every reset. Place a target ahead within 100 cm after enabling alerts, then move it within 50 cm to check the urgent pattern.

## Alert behavior

- Two consecutive valid readings at 100 cm or less trigger a warning.
- One valid reading at 50 cm or less triggers an urgent warning.
- Two consecutive valid readings at 120 cm or farther clear that sensor's warning.
- Left and right obstacles activate the corresponding motor. A forward obstacle activates both.
- Urgent alerts use faster pulses.
- Invalid distance readings appear as `unknown`. Existing warnings persist until their readings expire. ToF readings expire after 500 ms and sonar readings after 2.6 seconds.
- An expired reading contributes no warning, so quiet motors cannot establish that the path is clear.

## Project status

**Under development — bench testing in progress.**

Ultrasonic wall and tablet measurements have been observed on the physical prototype. The earlier integrated sketch compiled and ran with servo movement, ToF/sonar output, and camera status messages. The current revision adds smoother motion and slower reporting. Its movement, alert logic, and image patch matching passed simulated checks; the current revision still needs an ESP32 compile and hardware confirmation.

Vibration motor operation, servo orientation, wearable camera performance, and the combined power supply need further testing. Buzzer audio alerts and MPU6050 motion sensing remain planned hardware integration work.

## Project goals

- Detect nearby obstacles in real time.
- Provide intuitive vibration and audio feedback.
- Evaluate local camera inference and sensor fusion.
- Keep the system affordable and power-efficient.
- Develop a compact, wearable prototype.

## Team

Developed by the EchoNav project team.

## Disclaimer

EchoNav is an experimental prototype and is not intended to replace a white cane, guide dog, or other established mobility aids.
