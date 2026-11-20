# EchoNav

### Wearable obstacle detection for the visually impaired

EchoNav is a student prototype for detecting nearby obstacles and providing directional vibration feedback. Processing runs locally on a Freenove ESP32-S3 WROOM camera board.

## Files

- [Complete Arduino sketch](EchoNav/EchoNav.ino)
- [Hardware pinout reference](docs/EchoNav_Hardware_Pinout_and_Software_Requirements.pdf) (earlier handoff; use this README for current alert behavior)
- [Firmware logic regression tests](tests/test_logic.py)

## Current build

A fixed VL53L1X checks forward distance. An HC-SR04 Plus on an SG90 scans center, left, center and right. Two vibration motors connect through one DRV8833. Four motors are owned, but the other two and a second driver are not integrated. Buzzer and IMU connections remain unassigned.

The servo eases between commands over 400 ms, then settles for 100 ms. Serial Monitor prints a summary every three seconds. Camera processing runs in a separate task and reports image quality and possible approaching motion. The camera heuristic is experimental; it does not recognize objects or trigger motor alerts. Images stay in RAM; no photos are saved.

## Wiring

GPIO numbers refer to signal labels on the board, not physical header positions. The PDF includes all power, ground, driver, camera and unused-terminal assignments.

| Signal | GPIO / connection |
| --- | --- |
| HC-SR04 Plus TRIG | GPIO 2 |
| HC-SR04 Plus ECHO | GPIO 40, 3.3 V logic only |
| VL53L1X SDA / SCL | GPIO 38 / 39 |
| SG90 signal | GPIO 21 |
| DRV8833 IN1 / IN3 | GPIO 1 / 41 |
| DRV8833 IN2 / IN4 | Common GND |
| Left motor | OUT1 / OUT2 |
| Right motor | OUT3 / OUT4 |

All grounds are common. The existing bench setup powers the Plus sonar and ToF breakout at 3.3 V and the servo from USB-derived 5 V. Confirm actual module ratings before changing supplies; a 5 V ECHO must not connect directly to the ESP32.

The original motor supply was ESP32 5V → AMS1117-3.3 VIN, regulator OUT → driver VCC. The latest temporary test bypassed that regulator and used ESP32 3V3 → driver VCC, with regulator OUT disconnected from that rail. Use only one source. These are nominal 3 V motors; their allowable voltage, starting current and the supply under load still need hardware verification. PWM does not reduce pulse peak voltage. Never connect the motors directly to 5 V.

The bench setup includes driver VCC → EEP. The hardware team must trace this breakout's EEP to nSLEEP and verify HIGH. J1 pad routing and ULT routing are unverified; do not bridge solder pads based on a different breakout's diagram.

The onboard camera uses its existing connector. Leave the microSD socket empty: GPIOs 38–40 are already assigned to sensors.

## Upload

1. Install **esp32 by Espressif Systems 3.3.0** in Arduino IDE Boards Manager.
2. Install **VL53L1X by Pololu 1.3.1** in Library Manager.
3. Open `EchoNav/EchoNav.ino` and select **ESP32S3 Dev Module** and the connected serial port.
4. Verify and upload. Allow clearance for the servo, which starts scanning at boot.
5. Open Serial Monitor at **115200 baud**.

Those dependency versions were used for the successful compilation. Other versions require verification.

| Command | Behavior |
| --- | --- |
| `1` | Test left motor for 500 ms at duty 180/255 |
| `2` | Test right motor for 500 ms at duty 180/255 |
| `m` or `M` | Enable automatic obstacle and unknown-reading alerts |
| `x` or `X` | Stop both motors and cancel a test |

Motor alerts start disabled after reset. Individual tests disable automatic alerts; send `m` to resume. A queued test during an active test is ignored. A completion message reports software timing, not confirmation of motor movement.

## Detection behavior

- At or below **50 cm**: urgent immediately.
- At or below **100 cm**: warning after two consecutive valid readings.
- Urgent falls to warning after two valid readings at or above **60 cm**.
- Two consecutive valid readings at or above **120 cm** clear that sensor's warning.
- Forward warnings affect both motors; side warnings affect the corresponding motor.
- Warning pulses: 65 ms every 410 ms. Urgent pulses: 65 ms every 170 ms.
- ToF readings expire after 500 ms; sonar after 2.6 seconds. A recent warning can persist briefly after an invalid reading.
- Without a recent warning, a side becomes **UNKNOWN** unless forward coverage and that side's sonar reading are fresh and valid. After one continuous second of UNKNOWN, that side produces one double-pulse (80 ms on, 80 ms off, 80 ms on) per alert-enable session. UNKNOWN remains visible in Serial Monitor. Send x then m to rearm this notification.

ECHO is captured using interrupts with a 27 ms timeout. Motor tests and servo updates continue while awaiting echoes. PWM configuration/write failures are reported; motor write failure disables alerts. Camera approach events are retained until the next report. Camera motion estimates cannot distinguish all body motion or lighting effects from object motion.

## Verification and remaining hardware work

This revision compiled for `esp32:esp32:esp32s3`, using core 3.3.0 and VL53L1X 1.3.1: 426,599 bytes flash and 43,584 bytes global RAM. Host regression tests passed thresholds, hysteresis, stale readings, timer rollover, servo easing, echo completion/timeout, motor test shutoff, stop commands and PWM failure handling.

Run the logic checks with Python 3 and g++ available:

```sh
python3 tests/test_logic.py
```

Compile with Arduino CLI and the dependencies installed:

```sh
arduino-cli compile --fqbn esp32:esp32:esp32s3 --warnings all EchoNav
```

Previous firmware produced working ToF/sonar readings, servo movement and camera status on the prototype. **The new revision still needs physical upload and testing. Neither vibration motor has yet been observed working.**

Assembly inspection reportedly found short header tails inserted into the breadboard, suggesting inadequate contact. This is an unconfirmed cause. A hardware teammate must check header seating, continuity, solder joints, driver enable, PWM inputs and the supply/output voltages under load. Disconnecting the servo, adding VCC-to-EEP and bypassing the regulator did not resolve the fault. Follow the PDF's acceptance checklist before wearable testing.

## Project goals

- Detect nearby obstacles in real time.
- Provide intuitive directional vibration and, later, audio feedback.
- Evaluate local camera inference and sensor fusion.
- Develop an affordable, compact wearable prototype.

## Team

Developed by the EchoNav project team.

## Prototype limitation

EchoNav is experimental and must not be relied on as the sole mobility aid. Quiet motors or a camera message do not establish a clear path.
