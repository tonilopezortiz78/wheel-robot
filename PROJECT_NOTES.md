# Heavy-Payload Cargo Wheel Robot — Research Findings (v3, teleop-first)

## 1. Revised Goal (v3)

A 3- or 4-wheel, **non-balancing** cargo robot. Starts as a **teleoperated** vehicle driven from the Thinkpad on top. The Arduino/ESP32 is a **safety-critical co-processor** that holds the deadman switch, watchdog, e-stop, and motor gating. Heavy "thinking" (teleop UI, mapping, autonomy later) lives on the laptop.

**The MVP is teleop, not autonomy.** Autonomy, mapping, Nav2, etc. are added later without changing the safety-critical layer.

### Design targets

| Parameter             | Target                                |
|-----------------------|---------------------------------------|
| Payload               | 80-150 kg                             |
| Total loaded mass     | 120-200 kg                            |
| Top speed             | 1.5 m/s indoor                        |
| Robot height          | 1.6-1.9 m                             |
| Wheelbase / track     | 0.6 m / 0.55 m                        |
| Wheels                | 2 driven (differential) + 1 caster    |
| Wheel size            | 8" or 10" hoverboard wheels           |
| Battery               | 36 V hoverboard pack                  |
| Range                 | 10-15 km flat                         |
| Mode                  | Teleop first, autonomy later          |

## 2. Why teleop-first, and why a microcontroller at all

Two important engineering reasons to keep an Arduino/ESP32 between the laptop and the motors even though "the laptop could just talk to the hoverboard mainboard":

### Reason 1: Linux is not a real-time OS
A laptop can pause for 200 ms during a garbage collector, a WiFi retry, a desktop notification, a kernel scheduler hiccup. A 200 kg cargo robot at 1.5 m/s moves **30 cm** in that window. The microcontroller keeps the safety state machine and runs a 100 Hz watchdog — if the laptop stops sending heartbeats, the robot **stops**, it does not coast.

### Reason 2: Two independent stop paths
- **Hardware e-stop** -> cuts motor power via a relay on the mainboard's power button / enable line. Works even if everything else is dead.
- **Software e-stop** -> a `/safety_stop` topic or serial command. Works while the SBC is up.

The microcontroller is the only place both paths converge. If you put the e-stop logic in the laptop, a frozen laptop = no e-stop.

### Who does what

| Function                                | Laptop (Thinkpad) | MCU (ESP32 / Arduino) | Hoverboard mainboard |
|-----------------------------------------|:-----------------:|:---------------------:|:--------------------:|
| Gamepad/keyboard input                  |       yes         |          no           |          no          |
| Velocity command generation             |       yes         |          no           |          no          |
| ROS 2 nodes, Nav2, SLAM, foxglove       |       yes         |          no           |          no          |
| Watchdog heartbeat                      |    sends 50 Hz    |    expects + acts     |          no          |
| Deadman switch logic                    |     status only   |     enforced          |          no          |
| Motor gating / enable                   |        no         |     yes (relay/PWM)   |          no          |
| E-stop relay control                    |        no         |     yes               |        power         |
| E-stop switch input                     |        no         |     yes               |          no          |
| Battery current/voltage monitoring       |    displays       |    samples + alarms   |          no          |
| Low-level speed -> hub motor PWM        |        no         |    no                 |        yes           |
| Odometry back                           |    consumes       |    forwards           |     source           |

The laptop is the **brain**. The MCU is the **spinal cord**. The hoverboard mainboard is the **muscle**.

## 3. Architecture (v3, teleop-first)

```
+-------------------------- THINKPAD (operator, on top of robot) ---------------------------+
|                                                                                          |
|  [Gamepad / keyboard]                                                                    |
|        |                                                                                 |
|        v                                                                                 |
|  [ROS 2 Jazzy nodes]                                                                    |
|    - joy_node + teleop_twist_joy   (gamepad -> /cmd_vel)                                 |
|    - safety_monitor node           (watches /estop, /battery, /heartbeat)               |
|    - foxglove_bridge               (web diagnostics)                                     |
|    - foxglove_studio (browser)     (live view)                                           |
|                                                                                          |
|  Publishes:   /cmd_vel  (Twist, 50 Hz)                                                   |
|               /heartbeat (std_msgs/Header, 50 Hz)  -- THE LIFE-LINE                    |
|  Subscribes:  /odom, /battery, /imu, /estop_state, /scan                                |
|                                                                                          |
|        |  USB serial @ 115200 baud (tethered for MVP, WiFi later)                       |
+--------|---------------------------------------------------------------------------------+
         |
+--------|------------------ ESP32 / Arduino (safety co-processor) -----------------------+
|        |                                                                                 |
|        v                                                                                 |
|  [Serial link @ 115200]  <-- "watchdog" 50 Hz                                          |
|        |                                                                                 |
|  [Safety state machine]                                                                  |
|    - if no heartbeat in 200 ms  ->  set motors = 0  (laptop frozen)                      |
|    - if e-stop GPIO high        ->  set motors = 0  AND drop enable relay               |
|    - if battery low (< 33 V)    ->  ramp speed limit down                              |
|        |                                                                                 |
|        v                                                                                 |
|  [Serial to hoverboard mainboard USART @ 115200]                                         |
|    UART frame: speed, steer, enable, checksum                                            |
|        |                                                                                 |
|        v                                                                                 |
|  [Hoverboard mainboard #1, #2 (if 4WD)]  -- FOC motor control                          |
|        |                                                                                 |
|   [Left hub]   [Right hub]   (8" or 10" wheels, ~17 Nm each)                            |
+--------|---------------------------------------------------------------------------------+
         |
+--------|------------------ FRAME & PAYLOAD -------------------------------------------+
|        |                                                                                 |
|  [2040 aluminium base, 4040 verticals]                                                   |
|  [1.6 m tall tiered shelves, 80-150 kg capacity]                                        |
|  [Thinkpad mount tray at ~1.4 m height]                                                 |
|  [Hardware e-stop button on the side, wired to MCU + 5 V relay coil]                    |
|        |                                                                                 |
|        v                                                                                 |
|  [36 V hoverboard battery pack, BMS, fuse, 36 V -> 5 V DC-DC for SBC + MCU]            |
+---------------------------------------------------------------------------------------+

Wired tether (USB) for MVP, wireless later with a small WiFi AP on the ESP32 or an
external router. Wireless adds a 50-200 ms latency tail, so the heartbeat interval
and the e-stop response time need to be tuned to it.
```

## 4. The MCU choice: ESP32 > Arduino

For this project, use an **ESP32-S3** (or original ESP32, or ESP32-S3 DevKitC).

Why not Arduino Uno/Nano for v3:

| Criterion                  | Arduino Nano/Mega          | ESP32-S3                          |
|----------------------------|----------------------------|-----------------------------------|
| Cost                       | $5-15                      | $5-12                             |
| USB CDC serial             | yes (Uno/Mega)             | yes, native                       |
| USB OTG / host mode        | no                         | yes (S3)                          |
| WiFi / Bluetooth           | no (need ESP8266 add-on)   | built-in                          |
| 50 Hz ROS 2 heartbeat      | fine                       | fine                              |
| micro-ROS support          | experimental               | first-class, official             |
| Hardware timers for safety | 1-2                        | 4+, hardware watchdog             |
| ROS 2 future path          | custom serial protocol     | drop in micro-ROS later           |
| Bootloader reliability     | good                       | good (need to set `EN` correctly) |

For v3 (teleop MVP): **ESP32-S3 with simple serial protocol**. No need to commit to micro-ROS yet.

For v3.1 (when you add ROS 2 on the laptop): **add micro-ROS** on the same ESP32, you can have both raw serial to the laptop and a DDS-XRCE agent for ROS 2 if you want native ROS topics on the MCU.

## 5. ROS 2 — Yes, Still the Standard

ROS 1 Noetic EOL'd in **May 2025**. Use **ROS 2 Jazzy Jalisco** on **Ubuntu 24.04** (current LTS, supported until 2029).

What you need from ROS 2 for the MVP (teleop):

| Package                      | Purpose                                          |
|------------------------------|--------------------------------------------------|
| `ros-jazzy-ros-core`         | base                                             |
| `ros-jazzy-joy`              | gamepad driver                                   |
| `ros-jazzy-teleop-twist-joy` | gamepad -> /cmd_vel                              |
| `ros-jazzy-teleop-twist-keyboard` | keyboard -> /cmd_vel                        |
| `ros-jazzy-foxglove-bridge`  | browser-based live view                          |
| `ros-jazzy-tf2-ros`          | coordinate frames (for later, odom->base_link)   |
| `ros-jazzy-rmw-cyclonedds`   | DDS, fast default on Debian/Ubuntu               |

For later (autonomy):

| Package                          | Purpose                                      |
|----------------------------------|----------------------------------------------|
| `ros-jazzy-slam-toolbox`         | mapping                                      |
| `ros-jazzy-nav2-bringup`         | Nav2 stack                                   |
| `ros-jazzy-ros2-control`         | controller framework                         |
| `ros-jazzy-diff-drive-controller`| differential drive abstraction              |
| `ros-jazzy-robot-localization`   | sensor fusion (IMU + wheel odom)             |

## 6. CAD

**FreeCAD 1.1** (https://www.freecad.org) — same as before. Three workbenches you will use:
- **Part Design** for the motor clamps, caster mount, Thinkpad tray.
- **Assembly** for the full robot.
- **TechDraw** for 2D drawings to take to the saw.

For frame sizing under 100-200 kg static load, use:
- **Vention deflection calculator** (https://vention.io/tools/calculators/deflection).
- **MISUMI 2010 aluminium extrusion load capacity PDF** (https://us.misumi-ec.com/pdf/fa/2010/p2433.pdf).

### Recommended extrusion mix
- Base rectangle: **4040** or **4080** (4 of 0.6 m) — supports the battery and drive wheels.
- Vertical posts (4 of them, 1.6 m): **4040** (not 2020/2040, will deflect).
- Shelf frames: **2020** is fine for shelves, **2040** for the top.
- Cross-bracing: **2020** diagonals on the sides.
- 3D-printed gussets at every joint in PETG or ASA, never PLA on structural joints.

## 7. Motor + ESC — Revised path

**Pick: hoverboard-firmware-hack on the stock mainboard** (https://github.com/lucysrausch/hoverboard-firmware-hack).

- Two hoverboard mainboards for 2WD; four for 4WD.
- Each mainboard has its own STM32 running FOC, takes `speed` and `steer` over USART2/USART3.
- Cable from mainboard to ESP32: just GND + TX + RX, 3 wires.

The ESP32 should:
- Hold a `heartbeat_missed` counter.
- On heartbeat miss -> send `(0, 0, enable=0)` to the mainboards, drop the safety relay.
- On heartbeat present -> send `(cmd.linear.x, cmd.angular.z, enable=1)` clamped to safe limits.

### Why not just let the laptop talk to the mainboard directly?

You could, with a USB-to-UART adapter. The reasons to add an ESP32 between them:

1. The ESP32 is the place the **hardware e-stop switch** is wired to. If the laptop is frozen, the e-stop still works.
2. The ESP32 is the place the **enable line** (relay coil) is driven from. The laptop doesn't touch the safety relay.
3. The ESP32 enforces **per-command max current / max speed** caps, regardless of what the laptop sends.
4. The ESP32 is the place the **battery monitor** lives (INA219 over I2C, low-voltage alarm).
5. The ESP32 can also do the serial-to-USB for the laptop; no extra UART adapter needed.

If the laptop can't be trusted, neither can the laptop's serial port. The ESP32 is the only thing that should hold the relay coil.

## 8. The Deadman Switch (critical)

The deadman switch is a button (often the right trigger of a gamepad, or a physical handle button) that **must be held** to keep the robot moving. Release -> zero speed immediately.

Implementation in the ESP32:
- A boolean `deadman_ok` in the serial protocol.
- The laptop sends `deadman=1` only while the trigger is held.
- If `deadman=0` for > 100 ms -> ESP32 commands zero speed.
- If the heartbeat itself is missing -> ESP32 commands zero speed and drops the relay.

This means a **dropped gamepad, a network glitch, or a frozen gamepad driver** all result in an immediate stop. The robot cannot run away.

## 9. The safety/teleop serial protocol (proposed, simple, MVP)

A tiny framed binary protocol on the USB CDC between the laptop and the ESP32, 50 Hz:

```
Laptop -> ESP32  (10 bytes):
  [0xAA, 0x55]   header
  [v_l_lo, v_l_hi]  linear vel mm/s (signed, little-endian)
  [w_lo, w_hi]      angular vel mrad/s (signed, little-endian)
  [deadman, flags]  bit0=enable, bit1=deadman, bit2=estop
  [seq, checksum]

ESP32 -> Laptop  (24 bytes):
  [0xBB, 0x66]   header
  [seq_ack]
  [battery_mv_lo, battery_mv_hi]  in mV
  [motor_current_ma_lo, motor_current_ma_hi]  total
  [wheel_rpm_l_lo, wheel_rpm_l_hi, wheel_rpm_r_lo, wheel_rpm_r_hi]
  [state, flags]  bit0=estop_active, bit1=heartbeat_ok, bit2=fault
  [imu_yaw_lo, imu_yaw_hi, imu_pitch_lo, imu_pitch_hi]  centi-deg
  [scan_summary_lo, scan_summary_hi]  optional, nearest obstacle cm
  [seq, checksum]
```

Keep it that small, you can wire it in 2 evenings. Reuse it when you add micro-ROS.

## 10. Simulator (for v3.1, after MVP teleop works)

For the MVP you don't need a sim. Once you want to add mapping/autonomy:

**Pick: Gazebo Sim Harmonic** (formerly Ignition Gazebo), bridged to ROS 2 via `ros-jazzy-ros-gz`.

Quick path:
- Export the FreeCAD assembly as URDF (free the URDF add-on).
- Drop in `ros2 launch` files for `diff_drive_controller`, `slam_toolbox`, `nav2_bringup`.
- `ros-jazzy-ros-gz` to connect Gazebo to the ROS 2 control loop.

Visualizer while developing (no install on the robot): **Foxglove Studio** desktop or https://studio.foxglove.dev in the browser, talking to the laptop via `foxglove_bridge`. You see lidar, camera, odometry, battery voltage, all live.

## 11. Bill of Materials (revised, teleop MVP)

| Item                                                 | Qty | ~Cost USD |
|------------------------------------------------------|-----|-----------|
| Used hoverboard (2 motors + 1 mainboard + battery)   | 1   | 50-90     |
| 2nd hoverboard (4WD) or use one for 2WD              | 1   | 0/50      |
| 4040 aluminium extrusion (1 m)                       | 6   | 90        |
| 2040 aluminium extrusion (1 m)                       | 6   | 50        |
| 2020 aluminium extrusion (1 m)                       | 4   | 25        |
| T-slot nuts, M5 screws (assortment box)              | -   | 30        |
| ESP32-S3 DevKitC                                     | 1   | 12        |
| BNO055 IMU                                           | 1   | 15        |
| INA219 current/voltage sensor (battery monitor)      | 1   | 5         |
| Hardware e-stop button (mushroom, twist-to-release)  | 1   | 10        |
| 5 V relay module (1-2 channels, opto-isolated)       | 1   | 5         |
| DC-DC 36 V -> 5 V (5-10 A) for SBC + ESP32           | 1   | 15        |
| RPLIDAR A1 (for v3.1 autonomy, skip for MVP)         | 1   | 100       |
| Thinkpad (used) + charger                            | 1   | 100-200   |
| ST-Link V2 (only if flashing the stock mainboard)    | 1   | 5         |
| USB gamepad (Xbox/PS/8BitDo)                         | 1   | 25        |
| Caster wheel, 100 mm, swivel, M8 mount               | 1   | 10        |
| 3D-printed motor clamps, brackets, gussets (PETG)    | -   | ~10       |
| Wiring, fuses, terminals                             | -   | 50        |

**MVP total: ~$500-700** (no RPLIDAR yet, no autonomy).

## 12. License Summary

| Component                    | License      |
|------------------------------|--------------|
| ROS 2 (core)                 | Apache-2.0 / various BSD |
| Gazebo Sim (Harmonic)        | Apache-2.0   |
| FreeCAD                      | LGPL-2       |
| Nav2, slam_toolbox           | Apache-2.0 / BSD |
| Foxglove Studio / Bridge     | MPL-2.0      |
| hoverboard-firmware-hack     | GPL-3.0      |
| Bipropellant                 | GPL-3.0      |
| hoverboard-driver            | MIT          |
| Robaka 2                     | Apache-2.0   |
| ROMR paper                   | CC-BY        |
| micro-ROS                    | Apache-2.0   |
| ESP32 Arduino core           | LGPL-2.1     |
| Ubuntu 24.04                 | Various open |

Note: the hoverboard firmware is GPL-3, but it runs on a separate microcontroller and is not linked into your ESP32 or laptop code, so it does not impose GPL-3 on your project.

## 13. Build order (teleop MVP first)

1. **Salvage / buy a donor hoverboard.** Confirm motors spin, BMS is alive.
2. **Flash the mainboard** with `hoverboard-firmware-hack`. Bench-test on blocks with a USB-UART cable and the firmware's serial protocol.
3. **Build the ESP32 safety co-processor** on a breadboard:
   - 50 Hz timer that sends `(0, 0, enable=0)` if heartbeat is missing.
   - E-stop switch wired to a GPIO, drives the relay.
   - INA219 reads battery, alarms on undervoltage.
   - LED + buzzer to show state.
4. **Install ROS 2 Jazzy** on the Thinkpad. `sudo apt install ros-jazzy-ros-base ros-jazzy-joy ros-jazzy-teleop-twist-joy ros-jazzy-foxglove-bridge`.
5. **Plug a USB gamepad in.** `ros2 launch teleop_twist_joy teleop.launch.py`. Move the sticks and watch `/cmd_vel` in `ros2 topic echo /cmd_vel`.
6. **Write a tiny laptop-side bridge** in Python (`rclpy`): reads `/cmd_vel`, sends the 10-byte frame to the ESP32 at 50 Hz. Reads the 24-byte reply, republishes it as `/battery`, `/odom`, `/safety_state` topics.
7. **Wire ESP32 -> hoverboard mainboard UART.** Now the gamepad drives a wheel. **On blocks, with the robot in the air.** Verify the safety state machine works: kill the Python process, the wheels stop in < 200 ms.
8. **Add the second drive wheel**, calibrate direction and trim.
9. **Add the caster.** Lower the robot. Drive in a straight line, verify no crabbing.
10. **Build the aluminium frame** in FreeCAD. Cut. Bolt together. **Do not load cargo yet.**
11. **Run a tether test.** Drive the empty robot around the house with the gamepad. Verify the deadman switch works. Verify the e-stop cuts power. Verify the battery alarm trips.
12. **Now load cargo.** Start light (10 kg), work up to 100+ kg in steps. Watch motor current on Foxglove, watch tip-over stability.
13. **Add RPLIDAR + slam_toolbox** (v3.1). Save a map.
14. **Add Nav2** (v3.2). Set goals.
15. **Add RealSense camera** (v3.3). Object detection, follow-me mode.

## 14. References

- **ROMR paper**: Llanes et al., "ROMR: A ROS-based open-source mobile robot", *SoftwareX* 23, 2023. https://www.sciencedirect.com/science/article/pii/S2468067223000330
- **Robaka 2**: https://developer.nvidia.com/embedded/community/jetson-projects/robaka_2
- **Hoverboard-firmware-hack**: https://github.com/lucysrausch/hoverboard-firmware-hack
- **Hoverboard ROS 2 driver (humble branch)**: https://github.com/hoverboard-robotics/hoverboard-driver
- **micro-ROS for Arduino / ESP32**: https://github.com/micro-ROS/micro_ros_arduino
- **micro-ROS on ESP32 tutorial**: https://www.hackster.io/514301/micro-ros-on-esp32-using-arduino-ide-1360ca
- **Hardware watchdogs & heartbeats** (HB Robotics KB): https://wimblerobotics.github.io/hardware/hardware-watchdogs-and-heartbeats/
- **Friedl 2025** (TU Wien, modular micro-ROS hardware integration): https://repositum.tuwien.at/bitstream/20.500.12708/219937/1/Friedl-2025-A%20Modular%20and%20Configurable%20Architecture%20for%20ROS%202%20Hardware%20In...-vor.pdf
- **FreeCAD**: https://www.freecad.org
- **Vention extrusion deflection calculator**: https://vention.io/tools/calculators/deflection
- **MISUMI extrusion load PDF**: https://us.misumi-ec.com/pdf/fa/2010/p2433.pdf
- **ROS 2 Jazzy docs**: https://docs.ros.org/en/jazzy/
- **Gazebo Sim Harmonic**: https://gazebosim.org

---

## Converting to PDF

This file is Markdown. To turn it into a PDF locally on Linux:

```bash
# Option 1: pandoc + LaTeX
sudo apt install texlive-xetex pandoc
pandoc PROJECT_NOTES.md -o PROJECT_NOTES.pdf

# Option 2: pandoc + weasyprint (no LaTeX needed)
pip install --user weasyprint
pandoc PROJECT_NOTES.md -o PROJECT_NOTES.pdf --pdf-engine=weasyprint
```

Want me to install `pandoc` and generate the PDF now? Or shall I start scaffolding the ESP32 firmware skeleton in /home/tony/software/wheel_robot/?
