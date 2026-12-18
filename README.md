# EyeSpy

![OpenMV H7](https://img.shields.io/badge/Vision-OpenMV%20H7-00979D?style=flat-square)
![Arduino Uno](https://img.shields.io/badge/Control-Arduino%20Uno-00878F?style=flat-square)
![Kinematics](https://img.shields.io/badge/Control-Forward%20%26%20Inverse%20Kinematics-E16737?style=flat-square)
![Course](https://img.shields.io/badge/LiU-TNE100-00B9E7?style=flat-square)

A face-tracking robotic camera arm using **closed-loop visual servoing** — combining onboard computer vision on an **OpenMV H7** with real-time forward/inverse kinematics on an **Arduino Uno**, built for the Microprocessor Project course (`TNE100`) at Linköping University.

| CAD Model | Built Hardware |
| :---: | :---: |
| <img src="assets/frontpage.png" alt="EyeSpy CAD Render" width="280"/> | <img src="assets/built_arm.png" alt="Constructed EyeSpy Robotic Arm" width="280"/> |

---

## System Architecture

Vision processing and motion control are decoupled across two processors communicating over UART:

1. **Onboard Face Detection & Depth Estimation (`OpenMV H7`)**  
   Runs MicroPython at ~10 FPS using Haar cascades (`frontalface` → `profileface` → horizontally mirrored `profileface` for right-side profiles). Distance to the face is approximated from bounding-box pixel height:
   $$L_{\text{face}} \approx \frac{h_{\text{mm}} \cdot f_c}{h_{\text{px}}} \quad (h_{\text{mm}} \approx 250\text{ mm},\; f_c \approx 195)$$
2. **Custom Binary UART Protocol (`9600 baud`)**  
   Streams compact, checksum-validated binary packets (`struct` packed: `start '$'`, `name`, `err_x`, `err_y`, `dist`, `checksum`) from the OpenMV H7 to the Arduino Uno.
3. **Closed-Loop Kinematics & Motion (`Arduino Uno`)**  
   On each packet, the controller computes the current $(x, y, z)$ pose via **forward kinematics**, adds the scaled vision error, and solves **inverse kinematics** for the next joint angles. Smooth, non-blocking trajectories are driven via `ServoEasing` interrupts, with an 8-second watchdog returning the arm to its home position `(0, 200, 250)` when no face is detected.

---

## Mechanical & Electrical Design

- **Degrees of Freedom:** 3-DOF articulated arm (`3× MG996R`, 11 kg·cm @ 6.0 V) + 2-DOF camera mount (`2× MG90S`, 2.2 kg·cm @ 6.6 V).
- **Kinematics Geometry:** Equal link lengths (`L1 = L2 = 200 mm`) to simplify analytical inverse kinematics.
- **Torque Sizing:** Worst-case load at Servo 2 calculated to `5.52 kgf·cm`, giving ~2× safety margin with the MG996R actuators.
- **Lightweight Construction:** 3D-printed **PLA** hubs/joints paired with laser-cut **balsa wood** arm links.

---

## Results & Engineering Takeaways

- **Achieved:** Real-time 3-DOF face-centering with smooth continuous trajectory updates and automatic home-return watchdog.
- **Limitations & Future Work:** Camera yaw/pitch rotation to face the user head-on was locked forward in v1. Mechanical backlash in the hobby servos caused slight wobble at target positions — future iterations could upgrade to stepper/BLDC motors with encoders or **Capstan drives** to eliminate play.

---

## Repository Structure

```text
EyeSpy/
├── Arduino Uno/            # C++ kinematics/control firmware, servo calibration & UART test sketches
├── Arm CAD/                # 3D CAD assemblies, hubs, links & electronics models
├── OpenMV H7/              # MicroPython vision pipeline (main.py) & Haar cascade conversion scripts
├── simulated_angles.m      # MATLAB angle/kinematics simulation
├── EyeSpy Project Report.pdf
└── LICENSE