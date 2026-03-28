# Vision Robot Simulation
### ROS 2 Jazzy + Gazebo Harmonic

A fully simulated vision-controlled differential-drive mobile robot that replicates a real distributed hardware setup:

| Real Hardware | Simulated As |
|---|---|
| **Jetson Nano** | `vision_node.py` — HSV colour detection via OpenCV |
| **Raspberry Pi** | `control_node.py` — Motor control logic |
| **Ultrasonic Sensor** | GPU Lidar plugin — Collision avoidance |
| **Camera** | Gazebo camera sensor — RGB feed |

---

## How It Works
```
Camera Feed (Gazebo)
      │
      ▼
vision_node (OpenCV HSV masking)
      │  /color_detection
      ▼
control_node (decision logic)
      │  /cmd_vel
      ▼
Gazebo Diff Drive (robot moves)
```

**Colour Logic:**
- 🟢 **GREEN detected** within 2.5m → Turn Right
- 🔴 **RED detected** within 2.5m → Turn Left  
- ⬜ **NONE** → Drive Forward
- 🚨 **Obstacle < 0.4m** → Emergency Stop / Spin in place

---

## Prerequisites

| Requirement | Version |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy Jalisco |
| Gazebo | Harmonic |
| Python | 3.12 |

---

## Installation

### 🐧 Native Ubuntu 24.04

#### 1. Install ROS 2 Jazzy
```bash
sudo apt update && sudo apt install -y ros-jazzy-desktop
```

#### 2. Install Gazebo Harmonic + dependencies
```bash
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-cv-bridge \
  ros-jazzy-rqt-image-view \
  python3-opencv \
  python3-numpy \
  python3-rosdep
```

#### 3. Clone the repository
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/sayan1506/vision_robot_sim.git
```

#### 4. Set up rosdep
```bash
sudo rosdep init       # skip if already initialised
rosdep update
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
```

#### 5. Build
```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select vision_robot_sim
```

#### 6. Source (add to ~/.bashrc to make permanent)
```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

#### 7. Launch
```bash
ros2 launch vision_robot_sim vision_robot_launch.py
```

---

### 🪟 WSL 2 (Windows Subsystem for Linux)

WSL needs a few extra steps because it doesn't have native GPU/display support out of the box.

#### 1. Make sure you are on WSL 2 (not WSL 1)
Open **PowerShell** on Windows and run:
```powershell
wsl --list --verbose
```
If it shows `VERSION 1` next to your distro, upgrade it:
```powershell
wsl --set-version Ubuntu-24.04 2
```

#### 2. Enable WSLg (GUI support)
WSLg is built into Windows 11 and recent Windows 10 builds.
Update WSL from PowerShell:
```powershell
wsl --update
wsl --shutdown
```
Then reopen Ubuntu. GUI apps should now work automatically.

#### 3. Install ROS 2 Jazzy inside WSL
Open your Ubuntu WSL terminal and follow the **exact same steps** as Native Ubuntu above (Steps 1–6).

#### 4. Fix Gazebo display for WSL
Gazebo needs these environment variables set. Add them to your `~/.bashrc`:
```bash
echo "export DISPLAY=:0" >> ~/.bashrc
echo "export LIBGL_ALWAYS_SOFTWARE=1" >> ~/.bashrc
echo "export MESA_GL_VERSION_OVERRIDE=3.3" >> ~/.bashrc
source ~/.bashrc
```

> **Note:** `LIBGL_ALWAYS_SOFTWARE=1` forces software rendering.
> Gazebo will run slower than native Ubuntu but will work correctly.
> If you have an NVIDIA GPU and the WSL CUDA driver installed,
> you can remove this line for hardware acceleration.

#### 5. Clone and build (same as Ubuntu)
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/sayan1506/vision_robot_sim.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-select vision_robot_sim
source ~/.bashrc
```

#### 6. Launch
```bash
ros2 launch vision_robot_sim vision_robot_launch.py
```

> **WSL Tip:** If Gazebo opens but shows a black screen,
> try resizing the window or pressing **View → Reset Camera**.

---

## Running the Simulation

### Single command launch (recommended)
```bash
ros2 launch vision_robot_sim vision_robot_launch.py
```

This starts everything automatically:

| Delay | What starts |
|---|---|
| 0s | Gazebo Harmonic (maze world + robot) |
| 3s | ros_gz_bridge (camera + cmd_vel + lidar) |
| 5s | vision_node (colour detection) |
| 5s | control_node (motor decisions) |

---

## Monitoring Tools

Open separate terminals for each:
```bash
# Live colour detection state
ros2 topic echo /color_detection

# Live velocity commands
ros2 topic echo /cmd_vel

# Raw ultrasonic distance readings
ros2 topic echo /ultrasonic/range --field ranges

# Camera feed with colour overlays
ros2 run rqt_image_view rqt_image_view
# then select /camera/debug_image from the dropdown

# Node connection graph
ros2 run rqt_graph rqt_graph

# All active topics
ros2 topic list
```

---

## Package Structure
```
vision_robot_sim/
├── worlds/
│   └── color_world.sdf          # Maze world with colour markers
├── models/
│   └── vision_robot/
│       ├── model.sdf            # Robot with camera + ultrasonic
│       └── model.config
├── launch/
│   └── vision_robot_launch.py  # Main launch file
├── config/
│   └── bridge_params.yaml      # ROS-Gazebo bridge config
├── vision_robot_sim/
│   ├── vision_node.py          # Jetson Nano: HSV detection
│   └── control_node.py         # Raspberry Pi: motor control
├── package.xml
├── setup.py
└── setup.cfg
```

---

## HSV Colour Ranges (OpenCV scale)

| Colour | H min | H max | S min | V min |
|---|---|---|---|---|
| Red (low) | 0 | 10 | 80 | 50 |
| Red (wrap) | 170 | 179 | 80 | 50 |
| Green | 35 | 85 | 80 | 50 |

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `Package not found` | Run `source ~/ros2_ws/install/setup.bash` |
| Gazebo black screen (WSL) | Add `export LIBGL_ALWAYS_SOFTWARE=1` to `~/.bashrc` |
| Robot not moving | Check bridge: `gz topic -e -t /model/vision_robot/cmd_vel` |
| Detection always NONE | Lower pixel threshold in launch file: `pixel_threshold:=300` |
| Emergency stop immediately | Obstacle too close at start — check `ros2 topic echo /ultrasonic/range` |
| `cv_bridge` import error | `sudo apt install ros-jazzy-cv-bridge` |
| Gazebo won't open (WSL) | Run `wsl --update` in PowerShell then restart WSL |

---

## Team

Built with ROS 2 Jazzy + Gazebo Harmonic.
Simulates a Jetson Nano + Raspberry Pi distributed robotics pipeline.
