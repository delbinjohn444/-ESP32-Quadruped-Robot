# 🤖 iSMART Spider

> **ESP32-Based Quadruped Walking Robot with Custom Gait Control, OLED Expressions, and Wi-Fi Web Interface**

<p align="center">
  <img src="images/robot.jpg" width="700" alt="iSMART Spider">
</p>

<p align="center">

![Platform](https://img.shields.io/badge/Platform-ESP32-blue)
![Language](https://img.shields.io/badge/Language-C++-00599C)
![IDE](https://img.shields.io/badge/IDE-Arduino-success)
![Status](https://img.shields.io/badge/Status-Active%20Development-brightgreen)
![License](https://img.shields.io/badge/License-MIT-yellow)

</p>

---

# 📖 Overview

**iSMART Spider** is a custom-built quadruped walking robot developed using the **ESP32 DevKit V1**. The project focuses on embedded systems, robotics, motion control, and intelligent automation.

The robot features a custom walking engine, smooth servo interpolation, OLED facial expressions, and a Wi-Fi web interface for wireless control. It is designed as a modular robotics platform that can later be expanded with AI, computer vision, and autonomous navigation capabilities.

---

# 🎥 Demo

> *(Add your robot demonstration video or GIF here.)*

Example:

```
Media/demo.gif
```

or

```
https://youtu.be/your-video-link
```

---

# ✨ Features

- 🕷️ Quadruped walking robot
- ⚡ ESP32-based controller
- 🎮 Wi-Fi Web UI (Access Point Mode)
- 🤖 Custom gait engine
- 🔄 Smooth servo interpolation
- 😀 OLED animated facial expressions
- 🔧 PCA9685 servo controller
- 🛠 Modular firmware architecture
- 🚀 Future-ready AI platform

---

# 🛠 Hardware

| Component | Description |
|-----------|-------------|
| ESP32 DevKit V1 | Main Controller |
| PCA9685 | 16-Channel Servo Driver |
| 8 × MG90S Servos | Robot Leg Actuation |
| SSD1306 OLED | Animated Face Display |
| Li-ion Battery | Power Supply |
| 3D Printed Chassis | Mechanical Structure |

---

# 🔌 Hardware Architecture

```
                 Wi-Fi Web UI
                       │
                ESP32 DevKit V1
                       │
         ┌─────────────┴─────────────┐
         │                           │
     PCA9685 Servo Driver       SSD1306 OLED
         │
         │
   8 × MG90S Servo Motors
         │
    Quadruped Locomotion
```

---

# ⚙️ Servo Mapping

| Channel | Joint |
|---------|----------------|
| CH0 | Front Left Hip |
| CH1 | Front Left Knee |
| CH2 | Front Right Hip |
| CH3 | Front Right Knee |
| CH4 | Rear Left Hip |
| CH5 | Rear Left Knee |
| CH6 | Rear Right Hip |
| CH7 | Rear Right Knee |

---

# 📡 I2C Configuration

### Bus 0

| Device | SDA | SCL |
|---------|-----|-----|
| PCA9685 | GPIO21 | GPIO22 |

### Bus 1

| Device | SDA | SCL |
|---------|-----|-----|
| SSD1306 OLED | GPIO25 | GPIO26 |

---

# 💻 Software

- Arduino IDE
- ESP32 Arduino Framework
- C++
- Git & GitHub

### Libraries

- Adafruit PWM Servo Driver
- Adafruit SSD1306
- Adafruit GFX
- WiFi
- WebServer
- Wire

---

# 🚀 Firmware

**Current Version:** **v3.9.5**

### Highlights

- Optimized quadruped gait engine
- Smooth walking and turning
- Servo interpolation
- Wi-Fi Web Controller
- OLED facial animations
- Independent servo calibration
- Improved front-knee kinematics
- Efficient I2C communication
- Optimized firmware performance

---

# 📂 Repository Structure

```
iSMART-Spider/

├── Firmware/
│   └── iSMART_Spider.ino
│
├── Images/
│   ├── robot.jpg
│   └── gallery/
│
├── Media/
│   ├── demo.gif
│   └── demo.mp4
│
├── Documentation/
│   ├── WiringDiagram.png
│   ├── Architecture.pdf
│   └── Calibration.md
│
├── README.md
└── LICENSE
```

---

# 🎯 Roadmap

### Completed

- ✅ Quadruped locomotion
- ✅ Walking
- ✅ Turning
- ✅ OLED expressions
- ✅ Wi-Fi control
- ✅ Servo calibration
- ✅ Smooth interpolation

### Planned

- 🔲 ESP32-CAM integration
- 🔲 Computer Vision
- 🔲 Object Tracking
- 🔲 Voice Commands
- 🔲 Edge AI
- 🔲 TinyML
- 🔲 Autonomous Navigation
- 🔲 SLAM

---

# 📚 Skills Demonstrated

- Robotics Engineering
- Embedded Systems
- ESP32 Development
- Servo Motor Control
- Motion Planning
- Gait Algorithm Design
- Firmware Development
- Electronics
- Mechanical Integration
- Wireless Communication
- System Debugging

---

# 👨‍💻 Author

**Delbin John**

B.E. Artificial Intelligence & Machine Learning

Aspiring Robotics Engineer | Embedded Systems | AI | Computer Vision

LinkedIn: *(Add your LinkedIn URL)*

GitHub: *(Add your GitHub URL)*

---

# ⭐ Support

If you found this project interesting, consider giving it a **Star ⭐**.

It helps support my work and motivates me to continue building robotics and embedded systems projects.
