## 🚗 Autonomous Line Following & Parking Arduino Car
## 📌 Project Overview

This project presents the design and development of an autonomous mobile robot capable of:

Line following
Obstacle detection
Automatic parking

The system is built using an Arduino Uno (ATmega328P) and integrates multiple sensors with real-time decision-making logic to navigate a predefined path safely and efficiently.

## 🎯 Objectives
Develop a reliable line-following robot
Implement obstacle detection for safety
Design an automatic parking mechanism
Apply embedded systems concepts using AVR programming
Evaluate system performance through testing
## 🏗️ System Architecture
🔹 Input Layer
IR Sensors (Left, Middle, Right) – Line detection
IR Sensor – Parking detection
Ultrasonic Sensor – Obstacle detection
🔹 Processing Layer
Arduino Uno (ATmega328P)
🔹 Output Layer
TB6612FNG Motor Driver
DC Motors
## ⚙️ Hardware Components
Arduino Uno
IR Sensor Modules
Ultrasonic Sensor (HC-SR04)
TB6612FNG Motor Driver
DC Gear Motors
Car Chassis
Li-ion Battery (7.4V)
Battery Holder & Switch
Connecting Wires
## 🔌 Pin Configuration
Pin	Function
D2	Left IR Sensor
D3	Middle IR Sensor
D4	Right IR Sensor
D5	Left Motor PWM
D6	Right Motor PWM
D7	Motor Driver Standby
D8–D11	Motor Direction Control
D12	Parking IR Sensor
A1	Ultrasonic Echo
A2	Ultrasonic Trigger
## 🧠 System Functionality
 ## 🚦 Line Following Logic
010 → Move Forward
011 / 001 → Turn Left
110 / 100 → Turn Right
000 → Recover line
111 → Detect junction / parking
 ## 🚧 Obstacle Detection
Continuously measures distance
Stops immediately when obstacle detected
Resumes movement when path is clear
 ## 🅿️ Parking System
Detects parking zone
Executes predefined movement sequence:
Move forward
Turn
Enter parking slot
Stop
 ## 🔄 Control Strategy (Priority-Based)
Obstacle Detection (Highest Priority) → Stop
Line Following → Navigation control
Parking → Final positioning
## 🧪 Testing & Results
Smooth performance on straight paths
Minor deviations on sharp curves
Reliable obstacle detection
Successful parking with slight alignment variations
## ⚠️ Challenges & Improvements
Challenges:
Limited turning accuracy (due to few sensors)
Slight delay in obstacle detection
Parking misalignment (timing-based control)
Improvements:
Add more IR sensors for better tracking
Use PID control for smoother motion
Implement sensor-based parking instead of timing
Improve power stability
## 📊 Conclusion

This project demonstrates a simple yet effective autonomous system using embedded hardware and real-time control logic. It successfully integrates sensing, processing, and actuation to perform complex tasks without human intervention.

## 🚀 Future Enhancements
PID-based motor control
Camera-based vision system
AI-based path planning
Fully autonomous navigation in dynamic environments
## 👨‍💻 Team Members
Kurukuladithya H D P (IT23689862)
Hansana K K H (IT23690684)
L.A.S.S.S Sampath (IT23619562)
## 📎 License

This project is for academic purposes.
