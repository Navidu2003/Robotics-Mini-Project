# EC6090 Mini Project: Autonomous Mobile Robot

![Project Preview](1.jpeg)

## 📌 Project Overview
This repository contains the source code and documentation for our mini-project: **"Design and Development of Integrated Line-Following Mobile Robot with Obstacle Avoidance and Color-based Pick and Place"**. This project was completed as part of the **EC6090 – Robotics and Automation** module at the **Department of Electrical and Electronic Engineering, University of Jaffna**.

The objective of this project was to design, build, and program an autonomous mobile robot capable of navigating a complex arena.

## 🚀 Key Features
*   **PID Line Following:** Utilizes an array of 5 analog IR sensors and a finely-tuned PID control algorithm (`Kp`, `Kd`) for smooth and reliable navigation along a predefined yellow track.
*   **Obstacle Avoidance:** Employs an HC-SR04 ultrasonic sensor coupled with color detection to identify static obstacles (red cubes) and execute an autonomous bypass maneuver to rejoin the track.
*   **Color Detection & Object Handling:** Integrates an Adafruit `TCS34725` RGB color sensor with multi-sample normalized calibration to accurately identify target objects (green cubes) and trigger specific handling routines.
*   **Advanced Recovery Logic:** Includes sharp turn detection and a lost-line recovery system to ensure continuous operation without manual intervention.

## 🧰 Hardware Stack
*   **Microcontroller:** ESP32 Development Board
*   **Vision/Color:** Adafruit TCS34725 RGB Color Sensor
*   **Distance:** HC-SR04 Ultrasonic Sensor
*   **Line Tracking:** 5-Channel IR Sensor Array
*   **Actuation:** Smart Car Chassis Kit (DC Motors) & Motor Driver

## 📂 Repository Structure
*   📁 `hariiiiiiiii_final/`: Contains the complete, integrated final codebase combining all modules.
*   📁 `green colour detection/`: Contains isolated development code used for testing and calibrating the TCS34725 color sensor.
*   📁 `only line following code/`: Contains the initial development phase of the PID-based line follower logic.
*   📄 `1.jpeg`, `2.jpeg`, `3.jpeg`: Group photos and project media.

## 💻 Code Highlights
The robot utilizes calibrated thresholding for precise environmental reading. For instance, the IR array operates via dynamic analog thresholds rather than simple digital signals:
```cpp
void normalPIDTracking() {
  // ... PID calculations based on IR sensor states ...
  float derivative = error - lastError;
  float correction = (Kp * error) + (Kd * derivative);
  lastError        = error;

  int leftSpeed  = constrain(baseSpeed + (int)correction, minSpeed, maxSpeed);
  int rightSpeed = constrain(baseSpeed - (int)correction, minSpeed, maxSpeed);

  moveForward(leftSpeed, rightSpeed);
}
```

## 👥 Team
Successfully developed and executed by our dedicated team! (See `1.jpeg`, `2.jpeg`, `3.jpeg` for group photos). We handled everything from the mechanical assembly and wiring to the complex sensor integration and control logic.
