# Rover Autonomy Stack 🚀

This is the **cleaned and unified** repository for the Mars Rover project. It consolidates previous development efforts into a structured production-ready package.

> **Original Repository**: [https://github.com/ShyamKrishna33/gps_ws](https://github.com/ShyamKrishna33/gps_ws) (For historical reference)

---

## 🌳 Branch Guide (Read This First)

We have organized the code into **Semantic Branches** to avoid confusion.

| Branch Name | Status | Description |
| :--- | :--- | :--- |
| **`main`** | **🟢 Active** | The new standard. Contains the `rover_autonomy` package. |
| `legacy/simulation` | 🟡 Archived | Original `isaac-sim` branch code. Use for reference only. |
| `legacy/drivers` | 🟡 Archived | Original `deploy-branch` code (NTRIP/GPS configs). Use for reference only. |

---

## 💻 Connecting to the Robot

The rover's onboard computer (Alienware Laptop) is accessible via the NUS Lab Network.

### Prerequisites
1.  **Cisco AnyConnect VPN**: You must be connected to the NUS VPN.
2.  **SSH Key**: Ensure your public key is added to the robot (`ssh-copy-id` has been run).

### Connection Details
*   **IP Address**: `10.249.152.149`
*   **User**: `autonav`
*   **Password**: `autonav@mr` (Only needed if SSH key fails)

### Quick Command
```bash
ssh autonav@10.249.152.149
```

---

## 🛠️ Development Workflow

The code lives in `~/ros2_ws/src/emerald_aphelion` on the robot.

### 1. Sync Code
Use the provided script to send your local changes to the robot:
```bash
./scripts/sync_to_remote.sh
```

### 2. Build on Robot
```bash
ssh autonav@10.249.152.149
cd ros2_ws
colcon build --packages-select rover_autonomy --symlink-install
source install/setup.bash
```

### 3. Launch
```bash
# Launch the full stack (canonical SAR path)
ros2 launch rover_bringup full_system.launch.py

# Legacy differential launch (non-canonical)
ros2 launch rover_autonomy rover_bringup.launch.py
```

## ⚙️ Swerve Drive Hardware

The rover uses a **4-wheel swerve drive** with diagonal servo pairing:
- **4 independent wheel motors** (velocity-independent)
- **2 diagonal servo pairs**: FL+RR share one PWM servo, FR+RL share another
- Servo range: **45°–225°** (hardware), **±90°** (software), center = **135°**

See [`swerve_drive_controller/README.md`](src/swerve_drive_controller/README.md) for full kinematics and topic details.

## 📡 System Inputs Required

For the full autonomy stack to work, these external data sources must be provided:

| Input | ROS 2 Topic | Message Type | Source |
|:--|:--|:--|:--|
| GPS position | `/gnss/fix` | `sensor_msgs/NavSatFix` | u-blox GPS receiver |
| IMU orientation | `/imu/data` | `sensor_msgs/Imu` | IMU sensor |
| Camera images | `/zed/.../image_rect_color` | `sensor_msgs/Image` | ZED camera |
| 3D point cloud | `/zed/.../point_cloud/cloud_registered` | `sensor_msgs/PointCloud2` | ZED camera |
| Wheel encoder feedback | `/wheel_velocities_feedback` | `std_msgs/Float64MultiArray` | Motor encoders |
| Steering feedback | `/steering_angles_feedback` | `std_msgs/Float64MultiArray` | Servo encoders |
| Mission start | `/start_mission` | `std_msgs/Bool` | Operator (manual) |