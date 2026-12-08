# Tech Context

Setup and run commands live in the [README](../README.md). This file holds the facts an agent needs to reason about the system.

## Platform

- Raspberry Pi 5, Ubuntu 24.04, GNOME 46, ROS 2 Jazzy. Hostname `robotpi`, user `robotpi`.
- Workspace on the Pi: `~/ws_lidar` (= repo root). A Python venv `ros_venv` is active in the user's shell; its role is not documented.
- Dev machine: Windows without ROS.

## Hardware

| Device | Details |
|---|---|
| RPLidar C1 | USB, `/dev/ttyUSB0`, 460800 baud, `frame_id=laser`. Needs user in `dialout`. |
| MPU6050 | 7-pin breakout without AD0. I2C bus 1 (`/dev/i2c-1`), address `0x68`, pins 1/3/5/6. Needs I2C enabled and user in `i2c`. Pinout: `docs/imgs/mpu6050-7pin-pinout.png`. |
| LSM9DS1 (planned, not wired) | Adafruit 4634 (STEMMA QT). I2C addresses `0x6B` accel/gyro, `0x1E` magnetometer. Pinout: `docs/imgs/lsm9ds1-adafruit-4634-pinout.png`. |
| SG90 servo (test only) | Signal on GPIO18 (pin 12), GND pin 14, **hardware PWM** (RP1 PWM0 channel 2, see below). Intended to pitch the LiDAR later. 83° = LiDAR horizontal with the current lever/deck mounting. Powered from a power bank output with common ground to the Pi; the power bank's 5 V must never go to the Pi's 5 V pin. |

## Drivers (git submodules, pinned commits)

- `src/rplidar_ros`: Slamtec, commit `24cc9b6`.
- `src/ros2_mpu6050_driver`: hiwad-aziz, commit `ffddef8`. Publishes `/imu` at 100 Hz, `frame_id=base_link`. **Gyro in deg/s** (verified in `mpu6050sensor.cpp`), accel in m/s². Orientation field is zero. Calibrates on every start (device flat, z up, still).

Decision: [ADR 0004](../docs/adr/0004-drivers-as-git-submodules.md).

## Dependencies

- slam_toolbox from apt (`ros-jazzy-slam-toolbox`), not from source: [ADR 0005](../docs/adr/0005-slam-toolbox-from-apt.md).
- `libi2c-dev` for the IMU driver.
- Python: `rclpy`, `sensor_msgs_py`, `tf2_ros`, `geometry_msgs`. `package.xml` does not declare `geometry_msgs`, `tf2_ros`, `sensor_msgs_py` yet.

## Parameter files

- `config/mapper_params_online.yaml`: slam_toolbox, wrapped in `slam_toolbox: ros__parameters:`. Installed via `setup.py` (`config/*.yaml`).
- `voxel_size` for the fusion node: set in `launch/fusion_launch.py`, default 0.05 m. Read once at start.

## Raspberry Pi system setup

`raspi_config/` mirrors system files (paths relative to `/`). Decision: [ADR 0006](../docs/adr/0006-x11vnc-with-xorg-and-forced-hdmi.md).

- `etc/gdm3/custom.conf`: autologin `robotpi`, `WaylandEnable=false`.
- `etc/systemd/system/x11vnc.service` + `usr/local/bin/x11vnc-auto.sh`: x11vnc on port 5900, attaches to the running Xorg.
- `boot/firmware/cmdline.txt`: `video=HDMI-A-1:1920x1080@60D` forces an output for headless VNC. Consequence: a real monitor must use **HDMI0**.
- `home/robotpi/.vnc/passwd`: placeholder text only, no password.
- `boot/firmware/overlays/pi5-pwm-gpio18.dts` (+ compiled `.dtbo`): own device tree overlay for **hardware PWM on GPIO18**, loaded with `dtoverlay=pi5-pwm-gpio18` in `/boot/firmware/config.txt`. Installed and working on the Pi (2026-11-14).

### Hardware PWM on the Pi 5 (GPIO18)

- A device tree overlay is not a program: it patches the device tree the kernel reads at boot (which hardware exists, which function each pin has). This one switches GPIO18 to function `pwm0` and enables RP1 PWM0 (`rp1_pwm0`, `pwm@98000`). The pulses then come from the RP1 PWM block, not from CPU timing.
- GPIO18 = RP1 PWM0 **channel 2**.
- Ubuntu 24.04's stock `pwm-2chan`/`pwm` overlays are BCM2835-only (no `bcm2712` fragments, verified with `dtc`). `dtoverlay pwm-2chan` prints `no matching platform found` and still half-applies wrong nodes; remove with `sudo dtoverlay -r pwm-2chan`. `pinctrl` (raspi-utils) is not packaged for Ubuntu 24.04.
- After the failed runtime `pwm-2chan` load, `pwm@98000` got `status=okay` and, some minutes later and without a reboot, appeared as `pwmchip2` (`1f00098000.pwm`, 4 channels). Its `pinctrl-0` points to the bogus BCM2835-style `pwm_pins` node (`brcm,pins`), which the RP1 pin driver probably ignores, so GPIO18 is probably **not** muxed to PWM (not verified: needs root for `/sys/kernel/debug/pinctrl`). Use `config.txt` + reboot with `pi5-pwm-gpio18`; runtime overlays are gone after a reboot anyway.
- Existing chips before the overlay: `pwmchip0` = RP1 PWM1 (`1f0009c000.pwm`, 4 channels, pin group `rp1_pwm1_gpio45`, fan), `pwmchip1` = BCM2712 PWM (`107d517a80.pwm`, 2 channels). With the overlay, RP1 PWM0 came up as `pwmchip0` (seen 2026-11-14), so the numbering does shift: always find it with `ls -l /sys/class/pwm/ | grep 98000` (`servo_test.py` does this itself).
- sysfs test: `export` 2, `period` 20000000 ns, `duty_cycle` 500000 (0°) … 1450000 (≈90°) … 2400000 (180°), `enable` 1.

## Helper scripts

- `build_fusion.sh`: build + source; only works with `source build_fusion.sh`.
- `watch_ws_lidar.sh`: rebuild on change, needs `inotify-tools`. First line has a typo (`#1/bin/bash`).
