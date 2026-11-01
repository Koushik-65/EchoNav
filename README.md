
# EchoNav

### Obstacle Detection with Edge AI for the Visually Impaired

EchoNav is a wearable navigation assistance system designed to help visually impaired individuals detect obstacles and navigate their surroundings more safely.

The goal is to build an affordable, portable device that processes information locally on a microcontroller, without relying on cloud services or an internet connection.

## How It Works

EchoNav combines sensors with on-device AI to detect obstacles and provide real-time feedback.

1. **Detection:** Sensors and a camera collect information about nearby obstacles.
2. **Processing:** An ESP32-S3 microcontroller processes sensor readings and runs a lightweight AI model.
3. **Feedback:** Vibration motors and a buzzer alert the user to potential obstacles.

## Hardware

- **ESP32-S3:** Main microcontroller
- **HC-SR04:** Ultrasonic distance sensor
- **VL53L1X:** Time-of-Flight distance sensor
- **MPU6050:** Motion and orientation sensor
- **Camera Module:** Visual obstacle detection
- **Vibration Motors:** Haptic feedback
- **Buzzer:** Audio alerts

## Software

- C/C++
- FreeRTOS
- Embedded Systems Programming
- Edge AI / TinyML (planned)
- Sensor Data Processing

## Project Status

**Under Development**

EchoNav is currently in the prototyping stage. Initial development focuses on sensor integration, obstacle detection, and feedback mechanisms.

Future development will include camera-based AI detection, sensor fusion, and integration into a compact wearable device.

## Project Goals

- Detect nearby obstacles in real time
- Provide intuitive vibration and audio feedback
- Run AI inference locally without internet access
- Keep the system affordable and power-efficient
- Develop a compact, wearable prototype

## Team

Developed by the EchoNav project team.

## Disclaimer

EchoNav is an experimental prototype and is not intended to replace a white cane, guide dog, or other established mobility aids.
