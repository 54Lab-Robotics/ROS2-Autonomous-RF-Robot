<div align="center">

# Autonomous RF-Mapping & Cognitive Radio Rover

**An autonomous indoor rover that maps and classifies real-world RF signals using ROS2, SDR and Edge AI.** <br>
*Built for **Jugend forscht 2026/2027***

[![ROS2](https://img.shields.io/badge/ROS2-Jazzy-22314E?style=flat-square&logo=ros)](https://docs.ros.org/en/jazzy/)
[![Python](https://img.shields.io/badge/Python-3.12-3776AB?style=flat-square&logo=python&logoColor=white)](https://www.python.org/)
[![Edge AI](https://img.shields.io/badge/Jetson-Orin-nano)]()
[![Hardware](https://img.shields.io/badge/Revision-r0.3.5-2ea44f?style=flat-square)]()

**r0.3.5** (newest – SICK picoScan150 Pro LOC)
<br><br>
<img src="assets/render_r0.3.5.png" alt="Rover Rev 0.3.5 CAD Render with SICK picoScan150 Pro LOC" width="60%" />

**r0.2/r0.3.1**
<br><br>
<img src="assets/render_v02.png" alt="Rover Rev 0.2 CAD Render with OAK-D Lite and TPU Bumper" width="48%" />
<img src="assets/cad-screen.png" alt="Rover Rev 0.3 CAD Picture with Jetson Orin Nano" width="48%" />

**r0.1** (legacy)
<br><br>
<img src="assets/render.png" alt="Rover Rev 0.1 CAD Render" width="48%" />
<img src="assets/360-spin.gif" alt="Rover 360 Spin" width="48%" />
</div>

## What is this?

Most RF mapping tools only log basic signal strength (RSSI), which tells you *how strong* a signal is, but not *what* is actually transmitting or causing interference.

This rover combines a **HackRF One** Software Defined Radio (SDR) with autonomous 2D/3D SLAM to map indoor environments and classify RF protocols (**Wi-Fi, BLE, Zigbee, LoRa**) in real time. Instead of just logging raw power, it runs a custom CNN directly on the rover to overlay classified RF heatmaps onto the floor plan.

## Why we're building it

Wireless interference in schools, offices, and homes is invisible, yet almost everything relies on the 2.4 / 5 GHz and 868 MHz bands. We wanted to build a practical tool for **Jugend forscht 2026/2027** that can autonomously drive through a building and show where different protocols are active, where dead zones are and where signals interfere.

**Why Revision 0.3 upgrades to an NVIDIA Jetson Orin Nano:**  
Our physical r0.2 prototype currently runs on a Raspberry Pi 5 (1 GB). Even when offloading compute over Wi-Fi, the live stereo depth stream from the OAK-D Lite and SLAM are already pushing it to its limits, so adding a continuous HackRF stream plus real-time CNN inference simply won't fit in 1 GB RAM or over Wi-Fi bandwidth.


## System Architecture

### Hardware Stack (r0.3.5)
| Subsystem | Components |
| :--- | :--- |
| **Compute & Edge AI** | NVIDIA Jetson Orin Nano Super (upgrading from r0.2 Raspberry Pi 5 1 GB) |
| **SDR + Antenna** | HackRF One + UWB Omni-Antenna |
| **SLAM & Vision** | SICK picoScan150 Pro LOC (upgraded from RPLidar C1) + Luxonis OAK-D Lite (Stereo Depth) + Built-in IMU / BNO085 |
| **Drivetrain** | 2× NEMA 14 (42 mm), 1.77:1 metal GT2 pulley drive, 50 mm TPE wheels, 2× AS5600 magnetic encoders |
| **Motor Control** | ESP32-S3 Zero + 2× TMC2209 stepper drivers |
| **Power** | USB-C PD Powerbank + 5V 10A Buck Converter |
| **Chassis** | Custom 3D-printed PETG multi-deck frame (updated r0.3.5 top plate for picoScan100 series), PA12-CF motor mounts (heat/rigidity), TPU 95A front bumper |

### Software Stack
- **OS & Middleware:** Ubuntu 24.04 LTS, ROS2 Jazzy
- **SLAM, Vision & Navigation:** Cartographer ROS, Nav2, DepthAI ROS
- **Signal Processing:** GNU Radio, SciPy, NumPy (SigMF standard)
- **Machine Learning:** TensorFlow 2, Keras
  

### Project Status & Roadmap (Work in Progress)

| Component / Milestone | Progress | Current Status & Next Steps |
| :--- | :--- | :--- |
| **Rev. 0.1 Physical Prototype** | ![100%](https://geps.dev/progress/100) | **Completed:** Initial chassis build and mechanical validation. |
| **Rev. 0.2 Physical Prototype** | ![100%](https://geps.dev/progress/85) | **Completed:** Integrated OAK-D Lite mount, custom TPU 95A camera bumper and upgraded to metal GT2 pulleys to eliminate backlash. |
| **Rev. 0.3 CAD Prototype** | ![100%](https://geps.dev/progress/95) | Redesigned the CAD to fit an NVIDIA Jetson Orin Nano, raised the main compute deck by 5 mm for proper fan clearance and cleaned up all CAD assembly naming and structure. |
| **Rev. 0.3.5 CAD Update** | ![100%](https://geps.dev/progress/100) | **Completed:** Updated top plate for the SICK picoScan100 series and integrated the SICK picoScan150 Pro LOC into the assembly. |
| **Autonomous Navigation (Nav2 & SLAM)** | ![85%](https://geps.dev/progress/95) | **Finalizing:** 2D LiDAR SLAM, DepthAI integration & sub-0.2ms telemetry link validated; fine-tuning odometry with metal pulleys. |
| **RF Signal Classification (CNN & Calibration)** | ![10%](https://geps.dev/progress/20) | **In Progress:** Pipeline architecture set up; 360° antenna calibration routine using 2.4 GHz BLE Beacon reference source underway |

### Electronics & Wiring
Instead of a fabricated PCB, the ESP32-S3 + TMC2209 motor/encoder controller is hand wired on a 5×7 cm perfboard based on our EasyEDA schematic.

<div align="left">
  <img src="electronics/schematic.png" alt="EasyEDA Schematic" width="61%" />
  <img src="electronics/pcb.jpeg" alt="Hand wired Perfboard" width="32%" />
</div>


## Bill of Materials (BOM)

The full BOM with direct links to every part is available in [`bom.csv`](./bom.csv).

---

### How to use it
Power on via the USB-C PD powerbank → launch ROS2 SLAM/Nav2 + HackRF capture node → rover maps the room and logs classified RF detections → export RF heatmap

## Contact

**Team:**
- **Ben Bluhm** – Lead Developer
- **Laura Übele** – Developer
- **Email:** [hello@54lab.dev](mailto:hello@54lab.dev)

**Get in Touch & Follow the Build:**

[![Email](https://img.shields.io/badge/Email-hello%4054lab.dev-blue?style=for-the-badge&logo=minutemailer&logoColor=white)](mailto:hello@54lab.dev)
[![Instagram](https://img.shields.io/badge/Instagram-%4054lab.dev-E4405F?style=for-the-badge&logo=instagram&logoColor=white)](https://www.instagram.com/54lab.dev/)

*Follow [@54lab.dev](https://www.instagram.com/54lab.dev/) on Instagram for regular build logs, 3D printing updates, and live testing videos!*


## Repository Structure

```text
├── cad/           # Source assembly (.f3z / .step)
├── electronics/   # Wiring diagram and schematics
├── firmware/      # ESP32-S3 motor/encoder firmware
├── ros2_ws/       # Code from our ROS2 Workspace 
└── bom.csv        # Full Bill of Materials with links
