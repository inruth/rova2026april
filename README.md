# Autonomous EKF + Vision Soil Analysis Rover (ROS 2 Jazzy)

> **Status: Archived.** Physical hardware testing has concluded.
>
> **Important Notice on Code & Evidence:**
>
> * **Field runs (June–August 2026):** The rover was rebuilt and tested indoors and outdoors (47 trials);
> * Hardware variances (wiring, motor drivers, chassis geometry, or encoder ticks) will require code adjustments.

An autonomous, GPS-denied ground rover built with low-cost off-the-shelf hardware for visual line following, EKF state estimation, and automated soil probing.

---

## System Architecture

* **High-Level Compute:** Raspberry Pi 4B running ROS 2 Jazzy (built from source with Python 3.10.20 on Debian Trixie CLI).
* **Low-Level Control:** Arduino Nano (ATmega328P) connected via USB UART serial bridge for motor control and high-rate sensor polling.
* **Locomotion:** 4-wheel skid-steer DC drive powered through an L298N motor driver with wheel encoders (front: OE-28, rear: OE-775).
* **State Estimation:** Extended Kalman Filter (EKF) via `robot_localization`, fusing wheel encoder odometry with MPU-6050 IMU angular velocity.
* **Obstacle Avoidance:** HC-SR04 ultrasonic sensor for forward collision stop.
* **Vision:** Monocular OpenCV pipeline using a Raspberry Pi Camera Module V2 for dark-line tracking and green destination marker detection.
* **Soil Sensing & Actuation:** Linear actuator driven by a BTS7960 H-bridge deploying a waterproof DS18B20 temperature probe and an SP Electron soil moisture sensor (digital wet/dry by default; optional analog readout via ADS1115).

---

## Repository Layout

| Directory | Description |
| :--- | :--- |
| `pi/` | ROS 2 packages (`pi/src/`) and Arduino Nano C++ firmware running on or flashed from the Raspberry Pi. |
| `rover_evidence/` | Photos, RViz/development screenshots, sensor samples, and field-run observations from the physical rover. |

---

## Core Packages (`pi/src/`)

* **`rover_control`**: Serial hardware interface, behavior state machine ("Mother Node"), EKF configuration, launch files, and soil telemetry.
* **`rover_vision`**: OpenCV ROI cropping, line centroid tracking, green marker detection, and lost-line direction memory.
* **`nano_firmware`**: C++ Arduino Nano firmware for motor PWM, encoder reading, MPU-6050 I2C polling, and ultrasonic sensing.

---

## Setup & Bringup

Tested on **Raspberry Pi OS / Debian Trixie (CLI only)** with **ROS 2 Jazzy** built from source on **Python 3.10.20**.

### 1. Raspberry Pi Setup

```bash
# Install base build tools and dependencies
sudo apt update
sudo apt install -y build-essential git wget curl python3-pip python3-venv locales python3-serial

# Configure UTF-8 locale
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Install ROS 2 cv_bridge (via ROS 2 apt repo or source overlay)
sudo apt install -y ros-jazzy-cv-bridge
```

Clone the repository and build the workspace:

```bash
git clone https://github.com/inruth/rova2026april.git
mkdir -p ~/rover_ws/src
cp -r rova2026april/pi/src/* ~/rover_ws/src/

cd ~/rover_ws
colcon build --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

Launch the rover stack:

```bash
ros2 launch rover_control rover_bringup.launch.py
```

### 2. Laptop Teleoperation (Same Network)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/teleop_cmd
```

Use `t` / `b` to manually raise and lower the soil probe.

---

## Launch Parameters

Pass parameters at startup as `name:=value`, e.g.:

```bash
ros2 launch rover_control rover_bringup.launch.py probe_lower_sec:=6.0 brake_duration_sec:=0.15
```

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `probe_lower_sec` | `8.0` | Seconds spent lowering the probe. Match to the actuator's physical stroke time. |
| `probe_sample_sec` | `10.0` | Seconds the probe remains deployed in soil before retracting. |
| `probe_raise_sec` | `12.0` | Seconds spent raising the probe. Keep longer than `probe_lower_sec` to ensure full retraction before driving. |
| `brake_speed_rad_s` | `0.8` | Reverse-pulse angular velocity command upon line re-acquisition during search. |
| `brake_duration_sec` | `0.15` | Reverse-pulse duration (quantized to the nearest 50 ms). |
| `use_ads1115` | `false` | Enable optional analog soil moisture readout via ADS1115 (see below). |
| `moisture_dry_voltage` | *(unset)* | Calibrated ADS1115 voltage in dry soil (`0%`). |
| `moisture_wet_voltage` | *(unset)* | Calibrated ADS1115 voltage in saturated soil (`100%`). |

---

## Optional Analog Moisture Sensing (ADS1115)

By default, `/soil/moisture_alert` publishes only a binary wet/dry state from the sensor module's digital comparator output (`GPIO 27`). To read a continuous moisture level, wire the sensor module's analog output through an **ADS1115** ADC over I2C:

| ADS1115 Pin | Connect To |
| :--- | :--- |
| `VDD` | Raspberry Pi **3.3 V** *(do not use 5 V)* |
| `GND` | Raspberry Pi `GND` (common ground with sensor) |
| `SDA` | `GPIO 2` (Physical Pin 3) |
| `SCL` | `GPIO 3` (Physical Pin 5) |
| `ADDR` | `GND` (I2C address `0x48`) |
| `A0` | Moisture sensor module analog output (`AO`) |

> **Hardware Safety:** Power the moisture sensor module from **3.3 V** so its analog output cannot exceed the ADS1115's 3.3 V `VDD`. If previously powered from 5 V, re-adjust the module's onboard wet/dry threshold potentiometer.

### Enable I2C & Calibrate

```bash
# Enable I2C and reboot
sudo raspi-config nonint do_i2c 0
sudo reboot

# Verify ADS1115 appears at 0x48
i2cdetect -y 1

# Install smbus2 (use pip if ROS 2 was built against a non-system Python)
sudo apt install -y python3-smbus2
# or: python3 -m pip install smbus2
```

1. Launch with ADS1115 enabled and read settled voltages in dry soil and fully wet soil:

   ```bash
   ros2 launch rover_control rover_bringup.launch.py use_ads1115:=true
   ros2 topic echo /soil/moisture_voltage
   ```
2. Restart with both calibration endpoints (either value may be higher):

   ```bash
   ros2 launch rover_control rover_bringup.launch.py \
     use_ads1115:=true \
     moisture_dry_voltage:=<dry_volts> \
     moisture_wet_voltage:=<wet_volts>
   ```

`/soil/moisture_percent` publishes a linear interpolation from `0` (dry) to `100` (wet)—a relative reading between your calibration points, not absolute volumetric water content. No percentage is published until both voltages are provided. Read errors log a warning and suppress output; an unconnected `A0` pin floats and returns invalid readings.

---

## Hardware Trial Results (June–August 2026)

Physical trials conducted indoors on flat tile and outdoors on flat dirt:

| Metric | Indoor (Tile) | Outdoor (Flat Dirt) |
| :--- | :---: | :---: |
| **Total trials** | 20 | 27 |
| **Successful traversals** | 15 (75.0%) | 14 (51.9%) |
| **Failed: line loss** | 4 | 8 |
| **Failed: safety stop (camera freeze)** | 1 | 3 |
| **Failed: lighting / threshold** | 0 | 2 |

> **Evidence Note:** Detailed qualitative failure observations are documented in `rover_evidence/README.md`.

---

## Changelog

### December 2026

* Added complete `robot_localization` EKF configuration.
* Added additional evidence for tests that were run.
