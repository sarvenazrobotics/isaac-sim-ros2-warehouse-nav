# Isaac Sim ROS 2: Autonomous Warehouse Navigation

![Isaac Sim Version](https://img.shields.io/badge/Isaac_Sim-5.1.0-blue)
![ROS 2 Version](https://img.shields.io/badge/ROS_2-Jazzy-green)
![Docker](https://img.shields.io/badge/Docker-Enabled-2496ED)
![Environment](https://img.shields.io/badge/Environment-Warehouse_Logistics-orange)
![Visualization](https://img.shields.io/badge/Remote_Visualization-noVNC-purple)

##  Overview
This repository contains a fully containerized, reproducible simulation pipeline for autonomous mobile robots (AMRs) operating in warehouse environments. Built on **NVIDIA Isaac Sim 5.1.0** and **ROS 2 Jazzy**, the project features the **Nova Carter** robot navigating a photorealistic digital twin of a logistics warehouse.

Because this project is designed for deployment on remote HPC/GPU clusters (like the IIT workstation), it includes a custom **Headless-to-GUI (noVNC) architecture**. This completely bypasses the standard Isaac Sim WebRTC UDP port restrictions, allowing developers to access the full GUI directly through a web browser on any local machine.

*(Insert your recorded GIF/MP4 of the robot mapping the warehouse here)*

---

##  The Challenge & Solution: WebRTC vs. noVNC
During development, we encountered a known bug in Isaac Sim 5.1.0 where the WebRTC streaming server successfully binds the TCP signaling port (`49100`) but silently fails to open the UDP media port (`47998`). This prevents the Omniverse Streaming Client from connecting.

**The Solution:** We bypassed WebRTC entirely by implementing a virtual framebuffer (`Xvfb`), piping the GUI through `x11vnc`, and serving it over HTTP via `noVNC`. This requires only a standard TCP port (e.g., `6080`), making it 100% compatible with university and corporate firewalls.

---

##  Key Features
- **Photorealistic Digital Twin:** Dynamic warehouse environment with forklifts and obstacles.
- **Full ROS 2 Bridge:** Automated OmniGraph setup wiring `/scan`, `/odom`, `/tf`, and `/cmd_vel` directly to the ROS 2 network.
- **Autonomous SLAM & Navigation:** Ready for real-time mapping and autonomous path planning using the ROS 2 Navigation Stack (Nav2).
- **Fully Containerized:** Entirely Docker-based for zero-dependency, reproducible deployments across any NVIDIA GPU workstation.
- **Zero-Latency Remote GUI:** Custom noVNC pipeline for remote visualization without relying on Omniverse WebRTC.

---

##  Technology Stack
- **Simulation Engine:** NVIDIA Isaac Sim 5.1.0 (Omniverse)
- **Middleware:** ROS 2 Jazzy (rclpy)
- **Robot Model:** Nova Carter
- **Infrastructure:** Docker, Docker Compose
- **Remote Visualization:** Xvfb, x11vnc, noVNC, Websockify
- **Visualization Client:** Foxglove Studio (for ROS 2 topics)

---
https://github.com/user-attachments/assets/c57f19d0-d1ff-4f4b-8dea-d18ff325fe98


## Phase 2: ROS 2 Teleoperation & Custom Bridge

To enable real-time control of the Nova Carter in the simulated warehouse, I developed a custom Python bridge running directly inside the Isaac Sim container. This bridge translates ROS 2 velocity commands into USD kinematic transforms.



https://github.com/user-attachments/assets/ab5e3d5e-4130-43c3-96cb-fe7624cd9ada



###  Technical Implementation
- **Custom `rclpy` Bridge:** A background Python node (`carter_brain.py`) subscribes to the standard `/cmd_vel` topic.
- **Direct USD Manipulation:** Because standard physics wrappers failed in the headless Docker environment, the bridge directly manipulates the robot's `xformOp:translate` and `xformOp:rotateZ` SDF attributes at ~60Hz.
- **Headless Streaming:** The entire simulation runs in a Docker container, streamed to the browser via `Xvfb` and `noVNC` over pure TCP, bypassing WebRTC/UDP firewall restrictions.
- **ROS 2 Integration:** Fully integrated with ROS 2 (Domain ID 42), allowing seamless communication with external ROS nodes like `teleop_twist_keyboard`.

###  How to Run Teleop
1. Start the Isaac Sim container: `docker compose up -d isaac`
2. Connect via noVNC and load the `teleop_v7.py` script in the Script Editor.
3. Launch the keyboard controller from the ROS container:
   ```bash
   docker compose exec ros /ros_entrypoint.sh bash -c "ros2 run teleop_twist_keyboard teleop_twist_keyboard"
4.Use i (forward), , (backward), and j/l (steering) to drive the Nova Carter through the warehouse.

## Getting Started

### 1. Prerequisites
- Docker and Docker Compose installed on the host machine.
- NVIDIA Container Toolkit installed.
- An NVIDIA GPU with RT Cores (e.g., RTX series or A-series) for RTX rendering.


