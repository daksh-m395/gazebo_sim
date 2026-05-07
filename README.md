# Gazebo Worlds — Robotics Simulation Lab

A progressive series of Gazebo Harmonic simulation environments built using SDFormat (SDF), developed as part of a robotics course. Each file builds on the previous, introducing new concepts step by step.

---

## What is SDF?

SDFormat (Simulation Description Format) is an XML-based format used to describe objects, robots, and environments for robot simulators like Gazebo. It defines geometry, physics, sensors, plugins, and more.

---

## File Index

| File | Description |
|------|-------------|
| `01_basics.sdf` | Minimal world with physics and core plugins |
| `02_lights.sdf` | Added directional sunlight |
| `03_ground.sdf` | Orange ground plane with material colors |
| `04_box.sdf` | Blue vehicle chassis (box geometry) with inertia |
| `lidar_wall.sdf` | LiDAR sensor robot inside a walled arena |
| `camera_red_track.sdf` | Camera-equipped robot on red-strip track |
| `camera_aruco_track.sdf` | Camera robot on ArUco marker track |
| `camera_aruco_track0.sdf` | ArUco track variant 0 |
| `camera_aruco_track1.sdf` | ArUco track variant 1 |
| `lidar_node.cc` | C++ obstacle avoidance node using gz-transport14 |
| `camera_node.cc` | C++ camera subscriber node |
| `camera_aruco_node.cc` | C++ ArUco detection node |
| `camera_aruco_node1.cc` | ArUco detection node variant |
| `CMakeLists.txt` | Build configuration for C++ nodes |
| `sdf_snippets.xml` | Reusable SDF code snippets |
| `aruco0.png / .svg` | ArUco marker 0 (image + vector) |
| `aruco1.png / .svg` | ArUco marker 1 (image + vector) |
| `aruco2.png / .svg` | ArUco marker 2 (image + vector) |
| `aruco3.png / .svg` | ArUco marker 3 (image + vector) |

---

## Concepts Covered

- SDF world structure: physics, plugins, lights, ground plane
- Model building: links, geometry (box, cylinder, sphere), materials (RGBA)
- Inertia matrices and simulation stability
- Joints: revolute (wheels), ball (caster), fixed (camera)
- Differential drive plugin for keyboard-controlled movement
- Triggered publisher plugins for arrow key input mapping
- Rectangular track with colored markings
- Gazebo Fuel model integration
- Camera sensor with image display in Gazebo GUI
- GPU LiDAR sensor for obstacle detection
- ArUco marker detection with camera node

---

## How to Run

```bash
# Set resource path
export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:~/gazebo_worlds

# Launch a world
gz sim lidar_wall.sdf
```

Control robot via terminal:
```bash
gz topic -t /cmd_vel -m gz.msgs.Twist -p "linear: {x: 0.5}"
```

Use arrow keys via **Key Publisher** in the Gazebo GUI (3-dot menu), then press play.

If Gazebo freezes:
```bash
pkill -f gz
```

---

## Build C++ Nodes

```bash
cd ~/gazebo_worlds
mkdir build && cd build
cmake ..
make
```

---

## Robot Structure

The robot (`vehicle_blue`) consists of:
- **Chassis** — blue box body
- **Left & Right Wheels** — red cylinders with revolute joints
- **Caster Wheel** — green sphere with ball joint
- **Camera** — red box mounted on chassis front
- **LiDAR** — GPU ray sensor for obstacle detection

---

## Tools Used

- Gazebo Harmonic (gz-sim)
- SDFormat 1.10
- gz-transport14
- C++
- VS Code
