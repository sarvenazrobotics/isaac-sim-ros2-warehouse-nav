#  Isaac Sim ROS 2: Autonomous Warehouse Navigation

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

# Phase 3:SLAM Pipeline — Isaac Sim → ROS 2 → Map

Bridges an Isaac Sim warehouse scene to a ROS 2 SLAM stack (`slam_toolbox` + `nav2_map_server`) and produces a `.pgm`/`.yaml` occupancy grid of the warehouse.

```
┌──────────────────┐   /odom, /tf, /scan    ┌──────────────┐   /map   ┌───────────┐
│  Isaac Sim       │ ─────────────────────▶ │ slam_toolbox │ ───────▶ │ map_saver │
│  (slam_bridge)   │ ◀───────────────────── │              │          │           │
└──────────────────┘       /cmd_vel         └──────────────┘          └───────────┘
```

## Components

| File | Role |
| :--- | :--- |
| `sim/slam_bridge_v17.py` | Runs **inside Isaac Sim** (Script Editor). Attaches to the Carter prim, builds an occupancy grid from USD meshes, simulates LiDAR, publishes `/odom`, `/tf`, `/scan`, subscribes `/cmd_vel`. |
| `config/slam_toolbox.yaml` | `slam_toolbox` parameters — `base_frame=base_link`, teleop-speed tuning, `num_threads=4`. |
| `maps/warehouse_map.{pgm,yaml}` | The output: a 392×597 @ 5 cm occupancy grid (~19.6 m × 29.9 m). |
| `sim/teleop_v7.py` | Keyboard teleop publisher for `/cmd_vel`. |

## Prerequisites

- Isaac Sim with a warehouse scene loaded, Carter robot present (prim name contains `carter`).
- ROS 2 (Humble or later) reachable from Isaac Sim — **same `ROS_DOMAIN_ID`** on both sides (default in these scripts: `42`).
- Docker Compose stack with `slam_toolbox` and `nav2_map_server` available.

## Running the pipeline

### 1. Start the bridge (inside Isaac Sim)

Open the **Script Editor** (Window → Script Editor) and paste:

```python
# load and run sim/slam_bridge_v17.py
```

Or execute from Isaac's Python:

```python
exec(open("/path/to/sim/slam_bridge_v17.py").read())
```

Expected log:

```
OLD LOOPS STOPPED: <n>, GEN=<n>
FOUND ROBOT: /World/carter  yaw0=<deg>deg
GRID: <N> obstacle prims, <M> occupied cells
SLAM BRIDGE v17 ACTIVE - sliding collision, wall-clock dt, orient-aware, larger bounds
```

`M` should be in the thousands for a warehouse. If `M < 500`, the grid is dropping walls — see *Troubleshooting* below.

### 2. Start slam_toolbox (in the ROS 2 container)
<img width="728" height="314" alt="Slam" src="https://github.com/user-attachments/assets/2fa6b6c1-79bd-4054-b333-1bee12204df0" />

```bash
docker compose exec ros /ros_entrypoint.sh bash -c '
export ROS_DOMAIN_ID=42
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=/ros_ws/config/slam_toolbox.yaml \
  use_sim_time:=false
'
```

> **Important:** always use `/ros_entrypoint.sh bash -c '...'`, not plain `bash -c '...'`.
> The entrypoint sources `/opt/ros/*/setup.bash` — without it, `ros2: command not found`.

### 3. Drive the robot

In another terminal:
<img width="438" height="376" alt="image" src="https://github.com/user-attachments/assets/50978937-7f9f-4e7a-a175-4bdaa0558fd4" />


```bash
docker compose exec ros /ros_entrypoint.sh bash -c '
export ROS_DOMAIN_ID=42
ros2 run teleop_twist_keyboard teleop_twist_keyboard
'
```

Use `i` / `j` / `l` / `,` to drive. Acknowledge SLAM needs **≥ 0.1 m of travel** before it processes scans (`minimum_travel_distance` in the config).

### 4. Verify data is flowing

```bash
docker compose exec ros /ros_entrypoint.sh bash -c '
export ROS_DOMAIN_ID=42
echo "== /scan:"; timeout 5 ros2 topic hz /scan --window 5
echo "== /map:";  timeout 5 ros2 topic echo /map --qos-durability transient_local --once 2>&1 | head -10
'
```

Expected: `/scan` ≈ 10 Hz, `/map` prints a YAML header with `resolution: 0.05`.

> **Note:** `ros2 topic hz /map` will **not** work. `slam_toolbox` publishes `/map` as `TRANSIENT_LOCAL` (latched), and `topic hz` subscribes with the default `VOLATILE` QoS — it never sees the message. Use `topic echo --qos-durability transient_local` instead.

### 5. Save the map

```bash
docker compose exec ros /ros_entrypoint.sh bash -c '
export ROS_DOMAIN_ID=42
cd /tmp
ros2 run nav2_map_server map_saver_cli \
  -f warehouse_map \
  --ros-args -p map_subscribe_transient_local:=true
'
```

The `map_subscribe_transient_local:=true` flag is **required** — without it, `map_saver` times out with `Failed to spin map subscription` because of the same QoS mismatch.

Expected output ends with:

```
[INFO] [map_io]: Map saved
[INFO] [map_saver]: Map saved successfully
```

### 6. Copy the map out

```bash
docker cp $(docker compose ps -q ros):/tmp/warehouse_map.pgm  ./maps/
docker cp $(docker compose ps -q ros):/tmp/warehouse_map.yaml ./maps/
```

---

## Troubleshooting

| Symptom | Cause | Fix |
| :--- | :--- | :--- |
| `ros2: command not found` | Plain `bash -c` skips ROS setup | Use `/ros_entrypoint.sh bash -c` |
| `Failed to compute odom pose` (slam_toolbox) | `base_frame` set to `base_footprint`, but bridge publishes `base_link` | `base_frame: base_link` in `config/slam_toolbox.yaml` |
| `Failed to spin map subscription` (map_saver) | QoS mismatch on `/map` (VOLATILE vs TRANSIENT_LOCAL) | Add `-p map_subscribe_transient_local:=true` |
| Robot passes through walls | Grid builder skipped `wall`-named prims / only handled `Mesh` | Use `slam_bridge_v17.py` (handles Cube/Cylinder/Sphere, keeps walls) |
| Robot moves barely | Hardcoded `dt=1/60` under slow Isaac tick | v17 uses wall-clock `dt` (clamped to 0.2 s) |
| Robot stops dead on contact | v16 dead-stopped on any collision | v17 retries sliding along X-only / Y-only |
| `/map` "not published" but slam_toolbox is running | `ros2 topic hz` blind to latched publisher | `ros2 topic echo /map --qos-durability transient_local --once` |
| Isaac log shows `GRID: 0 obstacle prims` | Walls are in an unrecognized prim type | Run the counter snippet below, add missing type to `geom_types` in v17 |

### Grid debugging snippet

Run in the Isaac Script Editor **before** the bridge starts:

```python
from collections import Counter
c = Counter()
for p in omni.usd.get_context().get_stage().Traverse():
    c[p.GetTypeName()] += 1
print(c.most_common(15))
```

If walls show up as a type not in `v17`'s `geom_types` (`Mesh`, `Cube`, `Sphere`, `Cylinder`, `Capsule`, `Cone`), add it there.

---

## Architecture notes

**Frame tree** published by the bridge:

```
map ──(slam_toolbox)──▶ odom ──(bridge)──▶ base_link ──(static)──▶ laser_frame
```

- `odom → base_link` and `base_link → laser_frame` are published by the bridge.
- `map → odom` is published by `slam_toolbox` once it processes its first scan.
- `use_sim_time: false` — the bridge uses wall-clock timestamps (`time.time()`). Do not enable `use_sim_time` on slam_toolbox unless you also publish `/clock` from Isaac.

**QoS contract:**

| Topic | Publisher | Durability | Subscriber needs |
| :--- | :--- | :--- | :--- |
| `/tf` | bridge | VOLATILE | default |
| `/tf_static` | bridge | TRANSIENT_LOCAL | default |
| `/scan` | bridge | default | default |
| `/map` | slam_toolbox | **TRANSIENT_LOCAL** | **TRANSIENT_LOCAL** (map_saver, AMCL, RViz) |

Getting the `/map` QoS wrong is the #1 source of "it's not publishing" confusion.





