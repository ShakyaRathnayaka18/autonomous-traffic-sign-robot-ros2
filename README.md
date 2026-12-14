# Autonomous Traffic Sign Recognition Mobile Robot (ROS 2 Jazzy + Dual ESP32 + Hybrid AI)

A fully wireless 2WD autonomous mobile robot that recognises road traffic signs in real time and translates detections into deterministic wheel motion via **ROS 2 Jazzy**, **dual ESP32 wireless edge nodes**, and a **two-stage Hybrid Deep Learning pipeline (YOLOv8 + GTSRB Vision Transformer)**.

<p align="center">
  <img src="docs/images/robot_hero.jpg" alt="Assembled 2WD Traffic Sign Recognition Robot" width="680"/>
</p>

---

## Key Highlights

- **Untethered Dual-ESP32 Hardware:**
  - **AI-Thinker ESP32-CAM (OV3660):** Dedicated Wi-Fi MJPEG vision node (`16 MHz XCLK` harmonic fix + `WIFI_PS_NONE` -> **28 ms average ping**, **0% packet loss**).
  - **ESP32-C3 SuperMini:** Dedicated motor controller (L298N H-bridge on conflict-free `GPIO 5, 8, 10, 20`) + onboard **1.44" SPI TFT (`KMR1441_SPI V2`, ST7735S)** digital traffic-sign simulator for repeatable closed-loop testing.
- **Two-Stage Hybrid AI Vision Pipeline (`vision_bridge/esp32_cam_sign_bridge.py`):**
  - **Stage 1 (Scene Detection):** Fine-tuned YOLOv8 (`ankitjha07/Traffic-Sign-Detection-YOLOv8`, 36 road-sign classes) for bounding-box detection at road distance.
  - **Stage 2 (Close-Up Fallback):** 44-class GTSRB Vision Transformer (`bazyl/gtsrb-model`, including explicit `None` background class) achieving **99.9–100% confidence** on close-up signs.
  - **3-Thread Pure-Python MJPEG Engine:** Eliminates OpenCV/FFmpeg stalls and boosts live throughput from 0.5 FPS to **10.4 FPS** (SVGA 800×600, 4:3).
- **Native ROS 2 Jazzy Middleware (`ros2_ws/src/traffic_sign_robot`):**
  - Runs on Ubuntu 24.04 (WSL 2) with `rosbridge_websocket` (`ws://localhost:9090`), publishing `/traffic_sign` (`std_msgs/msg/String`) and `/cmd_vel` (`geometry_msgs/msg/Twist`) to `robot_motor_subscriber`.

---

## System Architecture

<p align="center">
  <img src="docs/images/system_architecture.png" alt="System Architecture" width="760"/>
</p>

## Circuit Schematic (KiCad 10)

Editable KiCad project files are included in [`hardware/kicad/`](hardware/kicad/).

<p align="center">
  <img src="docs/images/circuit_schematic.png" alt="KiCad Circuit Schematic" width="760"/>
</p>

> **Power Engineering Note:** Motor power (dedicated 3.2V 18650 battery feeding the L298N) is isolated from the 5V logic rail and joined only at a single Common Ground. Bench testing showed that the ESP32-CAM suffered brownout resets and overheating even on direct 5V USB power, and ran reliably only when powered through the **ESP32-CAM-MB (CH340C) TTL adapter board** with a `1000 µF 16V` decoupling capacitor.

---

## Repository Structure

```text
├── firmware/
│   ├── esp32_cam/                 # AI-Thinker ESP32-CAM (OV3660) MJPEG firmware (16 MHz XCLK fix)
│   └── esp32_c3/                  # ESP32-C3 SuperMini L298N motor controller + 1.44" ST7735S TFT sign rig
├── vision_bridge/
│   ├── esp32_cam_sign_bridge.py   # 3-thread MJPEG reader + Hybrid YOLOv8/ViT AI + rosbridge publisher
│   └── requirements.txt           # Python 3.13 dependencies
├── ros2_ws/src/traffic_sign_robot/
│   ├── launch/robot_system.launch.py
│   └── traffic_sign_robot/
│       ├── robot_motor_subscriber.py
│       └── sign_command_publisher.py
├── hardware/kicad/                # KiCad 10 schematic & PCB project files
└── docs/images/                   # Hardware photos, architecture diagram, KiCad export & test results
```

---

## Verified Experimental Results

| Metric | Initial Baseline | After Engineering Fix | Solution Applied |
| :--- | :--- | :--- | :--- |
| **ESP32-CAM Wi-Fi Ping** | 1,000 ms avg (2,527 ms max) | **28 ms avg** (22 ms min, 0% loss) | Lowered `xclk_freq_hz` 20 MHz -> 16 MHz + `WIFI_PS_NONE` |
| **Live Stream Throughput** | 0.5 – 0.9 FPS (UI freezing) | **10.4 FPS** (zero UI freeze) | 3-thread pure-Python MJPEG reader + SVGA (800×600) |
| **Close-Up "Ahead Only"** | 18.1% (YOLOv8 alone) | **99.9 – 100%** (Hybrid ViT) | Added Stage 2 GTSRB ViT fallback + manual exposure |
| **Motor Halt Reliability** | 1 wheel stuck spinning | **100% clean halt** | Moved L298N off `GPIO9` (BOOT) & `GPIO21` (U0TXD) to `5, 8, 10, 20` |

### Live Detection & ROS 2 Verification

| Ahead Only (100%) | Turn Left Ahead (99%) | Stop (100%) |
| :---: | :---: | :---: |
| ![Ahead Only](docs/images/demo_ahead.png) | ![Turn Left](docs/images/demo_left.png) | ![Stop](docs/images/demo_stop.png) |

<p align="center">
  <img src="docs/images/ros2_terminal.png" alt="ROS 2 Jazzy Terminal" width="760"/>
</p>

---

## Quick Start

### 1. Flash ESP32 Firmware (Arduino IDE)
1. Open `firmware/esp32_cam/CameraWebServer.ino` and `firmware/esp32_c3/TrafficSignDisplay.ino`.
2. Replace `YOUR_WIFI_SSID` and `YOUR_WIFI_PASSWORD` with your Wi-Fi credentials.
3. Flash `CameraWebServer.ino` to the **AI-Thinker ESP32-CAM** and `TrafficSignDisplay.ino` to the **ESP32-C3 SuperMini**, and note their assigned IP addresses from Serial Monitor / TFT display.

### 2. Build & Launch ROS 2 Jazzy (Ubuntu 24.04 / WSL 2)
```bash
sudo apt install ros-jazzy-ros-base ros-jazzy-rosbridge-server python3-colcon-common-extensions
mkdir -p ~/ros2_ws/src
cp -r ros2_ws/src/traffic_sign_robot ~/ros2_ws/src/
cd ~/ros2_ws && colcon build --symlink-install
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 launch traffic_sign_robot robot_system.launch.py
```

### 3. Run the Python Hybrid AI Vision Bridge
```bash
pip install -r vision_bridge/requirements.txt
python vision_bridge/esp32_cam_sign_bridge.py
```

---

## License

Developed as part of **CIS044-3 Advanced Robotics** at the University of Bedfordshire.
