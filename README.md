# 🤖 Autonomous Obstacle Avoidance Robot with Environmental Telemetry

An ESP32-based autonomous mobile robot that performs obstacle avoidance using ultrasonic sensing while simultaneously collecting and transmitting environmental telemetry (temperature, humidity, air quality, UV exposure) to a cloud dashboard via Blynk.

This project focuses on **embedded systems integration**, **real-time actuation**, and **system-level debugging** under mixed hardware and software loads.

---

## 🔧 System Overview

**Core Capabilities**

* Autonomous obstacle detection and avoidance
* Servo-based directional scanning
* DC motor control via L298N motor driver
* Real-time environmental monitoring
* IoT telemetry using Blynk dashboard
* Finite State Machine (FSM)–based navigation logic

---

## 🧠 Architecture & Design

### Hardware Components

* ESP32 microcontroller
* HC-SR04 ultrasonic distance sensor
* Servo motor (directional scanning)
* L298N motor driver + DC motors
* DHT11 temperature & humidity sensor
* MQ135 air quality sensor
* UV sensor
* External 12V motor power supply

### Software Stack

* Arduino IDE
* ESP32 core
* Blynk IoT framework
* FSM-based control logic
* Non-blocking timers using `BlynkTimer`

---

## 🔁 Control Logic (High Level)

The robot uses a **Finite State Machine** to manage navigation:

1. Move forward while continuously measuring distance
2. Stop and scan left using servo-mounted ultrasonic sensor
3. Scan right and compare distances
4. Decide turn direction based on available space
5. Move backward briefly
6. Turn and resume forward motion

This structured approach avoids ad-hoc delays and enables predictable behavior.

---

## 📡 Telemetry & Monitoring

The following data is transmitted to Blynk at fixed intervals:

* Temperature (DHT11)
* Humidity (DHT11)
* Air quality (MQ135 – raw ADC values)
* Obstacle distance (HC-SR04)

Sensor errors are detected and handled to avoid propagating invalid data.

---

## ⚠️ Known System Integration Issues

During **full-system robot integration**, the following issues were observed:

### Observed Symptoms

* Servo motor and DC motors interfere when operating simultaneously
* MQ135 and DHT sensors fail intermittently during motion
* Stable operation when each module is tested independently

### Root Cause Analysis (Initial)

The issue is attributed to **system-level electrical and timing interactions**, including:

* Power rail sag due to high current draw from servo and motors
* Electrical noise coupling into sensor ground and ADC reference
* Timing sensitivity of DHT sensor under WiFi, PWM, and servo load

These issues do **not** appear during isolated testing, indicating an integration-level challenge rather than individual module faults.

---

## 🔧 Planned Mitigations (In Progress)

The following improvements are currently being implemented and validated:

* Isolating power domains for motors, servo, and logic circuitry
* Adding local decoupling capacitors near high-current devices
* Improving sensor sampling strategy to avoid reads during actuator motion
* Enhancing ADC stability through oversampling and filtering

This phase focuses on improving **power integrity**, **noise isolation**, and **deterministic timing**.

---

## 📌 Learning Outcomes

Through this project, I gained hands-on experience in:

* System-level debugging in embedded robotics
* Power integrity challenges in mobile robots
* FSM-based control design
* Mixed-signal sensor integration on ESP32
* Real-world limitations of simultaneous actuation and sensing

---

## 🚧 Project Status

**Current Status:** Actively under refinement  
**Next Steps:** Hardware power isolation, sensor stabilization, and validation under load

---

## 📁 Repository Structure
```
/src
 └── obstacle_avoidance_telemetry.ino
/README.md
```

---

## 📎 Notes

This project intentionally documents **integration challenges and ongoing improvements**, reflecting real-world robotics development rather than a polished demo-only build.

---