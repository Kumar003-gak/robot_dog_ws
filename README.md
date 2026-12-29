## Project Overview

`robot_dog_ws` is a full-stack **ROS 2** quadruped robot project that bridges physics-based simulation in **Gazebo (Fortress)** with physical embedded hardware (**ESP32** and **ESP32-CAM**). Unlike simulation-only quadruped demos, this workspace is engineered for **sim-to-real parity**—sharing a unified parametric geometry model, Central Pattern Generator (CPG) gait logic, inverse kinematics (IK), and automated parity tests between the simulated `ros2_control` stack and the physical microcontroller firmware.

---

## System Architecture

The workspace is organized inside the `robot_description` package across five core subsystems:

### 1. Mechanical Design & URDF Description (`urdf/`, `meshes/`, `config/robot_geometry.yaml`)
- **Modular Xacro Architecture:** Separates kinematics, links, and joints (`robot.xacro`), reusable leg/limb macros (`macro.xacro`), visual materials (`materials.xacro`), and Gazebo-specific plugins (`robot.gazebo`).
- **Custom 3D Geometry:** Uses custom STL meshes (`mainbody.stl`, `frontpart.stl`, `backpart.stl`, `lshoulder.stl`/`rshoulder.stl`, `larm.stl`/`rarm.stl`, `lfoot.stl`/`rfoot.stl`, and `rplidar_main.stl`) for accurate collision bounds, visual fidelity, and LiDAR mounting.
- **Parametric Kinematics:** Centralizes physical link lengths and joint offsets in `robot_geometry.yaml` so both the simulation and hardware nodes reference a single source of truth.

### 2. Simulation & `ros2_control` Stack (`worlds/`, `config/controllers.yaml`, `launch/`, `rviz/`)
- **Gazebo Fortress Integration:** `robot_sim.launch.py` spawns the quadruped into `empty_world.world` via `ros_gz_sim` and bridges simulation topics through `ros_gz_bridge`.
- **Actuator Control:** Uses `ign_ros2_control` with `joint_state_broadcaster` and `joint_trajectory_controller` (configured in `controllers.yaml`) to execute smooth, time-parameterized joint trajectories.
- **Visualization:** Includes a pre-configured RViz2 layout (`rviz/robot.rviz`) for inspecting TF frames, URDF geometry, and live joint states.

### 3. Locomotion, Monitoring & Hardware Bridge (`scripts/`)
- **CPG Gait Generator (`cpg_walk.py`):** Implements a Central Pattern Generator coupled with inverse kinematics to produce rhythmic, stable quadruped walking gaits and publish joint trajectory commands.
- **Physical Hardware Bridge (`esp32_bridge.py`):** Translates ROS 2 joint/gait commands into serial/wireless packets for the onboard ESP32, allowing the exact same high-level locomotion stack to drive the real robot.
- **Diagnostics (`joint_monitor.py`):** Tracks real-time joint states, limits, and controller feedback during simulation and hardware bring-up.

### 4. Embedded Firmware (`firmware/`)
- **Actuator Controller (`firmware/robot_esp32/`):** Runs on the main ESP32 to receive target joint angles/commands from `esp32_bridge.py` and drive the physical leg servos.
- **Vision Module (`firmware/esp32_cam/`):** Dedicated firmware for the onboard ESP32-CAM to handle camera streaming/perception.
- **Utilities (`firmware/tools/`):** Calibration and flashing helper tools for hardware setup.

### 5. Verification & Sim-to-Real Testing (`test/`)
- **Kinematics & Gait Validation (`test_cpg_ik.py`):** Verifies that CPG phase outputs and inverse kinematics calculations stay within valid workspace and joint limits.
- **Stability Testing (`test_heading_hold.py`):** Validates heading-hold / yaw correction behavior during locomotion.
- **Sim-to-Real Parity (`test_firmware_parity.py`):** Ensures mathematical and coordinate-frame consistency between the ROS 2 Python nodes and the ESP32 firmware implementation.

---

## End-to-End Operational Pipeline

1. **Simulation Bring-Up:** `robot_sim.launch.py` parses `robot.xacro`, spawns the quadruped in Gazebo Fortress, and loads `joint_state_broadcaster` and `joint_trajectory_controller`.
2. **Gait Generation:** `cpg_walk.py` reads physical dimensions from `robot_geometry.yaml`, computes periodic foot trajectories via CPG + IK, and publishes joint commands.
3. **Monitoring & Verification:** `joint_monitor.py` and RViz2 track live joint execution while the `test/` suite validates IK math, heading hold, and firmware parity.
4. **Hardware Deployment:** `esp32_bridge.py` forwards the same joint commands from ROS 2 to `firmware/robot_esp32` on the physical quadruped.
