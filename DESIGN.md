# Heavy-Payload Cargo Wheel Robot — Design Document v0.1

> **Source of truth.** Edit this file. The PDF (`DESIGN.pdf`) is generated from it by `make pdf`.

---

## Document purpose

This is the working design document for a 3- or 4-wheel, non-balancing, teleoperated cargo robot built on aluminium 20/40-series extrusion, driven by salvaged hoverboard hub motors, with a Thinkpad on top as the operator interface.

**Two formats, same content, pick whichever fits the moment:**

- **Markdown (`DESIGN.md`)** — the source of truth. Edit it, diff it, link to images and figures, embed Mermaid diagrams. Version-control friendly. Read in any editor.
- **PDF (`DESIGN.pdf`)** — generated from the Markdown by `make pdf`. Use it for sharing, printing, embedding CAD renders and schematics. **This is the format you send to anyone who just wants to read it.**

Rebuild the PDF any time with:

```bash
make pdf
```

---

## 1. Goals and constraints (the one-page summary)

### 1.1 One-paragraph statement

Build a tall (1.6 m+), 3- or 4-wheel, non-balancing, teleoperated cargo robot that can carry 80–150 kg of mixed load (water-bottle cases, parts bins, etc.) on tiered shelves, drive at walking pace indoors and on smooth outdoor surfaces, and be controlled from a Thinkpad mounted on the operator tray. Safety is enforced by a dedicated microcontroller (ESP32-S3), not the laptop. The MVP is **teleop, not autonomy** — and the MVP uses **plain WebSockets** between laptop and ESP32, not ROS 2. ROS 2 is added in v0.2 only when SLAM and Nav2 need it.

*Note (v0.3): we are not writing software yet. This document is the design specification only. FreeCAD will be the working tool for the mechanical design — see §3 and Appendix A for the modelling plan.*

### 1.2 Goals (what success looks like)

| #  | Goal                                                                | Acceptance                                          |
|----|---------------------------------------------------------------------|-----------------------------------------------------|
| 1  | Carry 100 kg of cargo on tiered shelves                            | Static load test, 30 min, no deformation > 5 mm     |
| 2  | Drive at 1.5 m/s flat, 0.5 m/s up a 5° ramp                        | Measured with wheel odometry + stopwatch            |
| 3  | Teleop latency < 50 ms end-to-end over USB tether                  | Oscilloscope on heartbeat pin                       |
| 4  | Safety: e-stop cuts motor power in < 200 ms                        | Hardware test, all conditions                       |
| 5  | Safety: deadman switch on the gamepad; release = stop              | Verified by lifting finger off trigger              |
| 6  | Safety: laptop freeze = stop                                       | `kill -9` the bridge process, wheels stop < 200 ms  |
| 7  | 30 min continuous operation at 50 kg load on one battery          | Measured                                            |
| 8  | Frame can be assembled / disassembled in < 1 h with hand tools     | Build a 2nd robot (later)                           |
| 9  | All software open source, no proprietary dependencies             | `make licenses` prints the list                     |
| 10 | Cost < $1000 for the MVP (teleop, no autonomy, no lidar)           | BOM spreadsheet                                     |

### 1.3 Non-goals (out of scope for v0)

- Outdoor / off-road operation.
- Stairs, curbs, or thresholds > 30 mm.
- Rain / IP rating.
- High-speed (> 2 m/s).
- Autonomous navigation beyond "go to GPS waypoint on a prebuilt map".
- Multiple robots coordinating.
- Onboard arm / manipulator.

### 1.4 Constraints

| Constraint                          | Reason                                            |
|-------------------------------------|---------------------------------------------------|
| Total mass (loaded) < 200 kg        | Caster and frame rated for this                   |
| Indoor footprint 0.7 m x 0.7 m      | Fits through standard doors                       |
| Battery 36 V nominal, Li-ion + BMS  | Reuses hoverboard pack                            |
| All structural fasteners M5 / T-slot| Standard 20/40-series aluminium                   |
| No SMD / reflow                     | Off-the-shelf only                                |
| ROS 2 Jazzy (Ubuntu 24.04)          | Current LTS until 2029                            |
| All software OSI-approved licences  | Project policy                                    |

---

## 2. The 30-second architecture

```
+----------------------- THINKPAD (operator, on top) -----------------------+
| [gamepad] -> [browser or python] -> [WebSocket client]                   |
|                                                            |              |
|                                50 Hz JSON over WS (or raw USB CDC)        |
+----------------------------------------|----------------------------------+
                                         |
+----------------------------------------|----------------------------------+
| ESP32-S3 safety co-processor                                                |
|   - WebSocket server (ws://esp32.local:8765) when wireless, OR              |
|   - USB CDC serial listener when tethered                                    |
|   - 50 Hz heartbeat watchdog -> motor gating                                 |
|   - e-stop GPIO -> 5 V relay on motor power                                  |
|   - deadman switch logic                                                     |
|   - INA219 battery monitor (undervoltage alarm)                              |
|   - BNO055 IMU for tip-over detection (later)                                |
|                                        |                                    |
|                       UART @ 115200 to hoverboard mainboard                 |
+----------------------------------------|----------------------------------+
                                         |
+----------------------------------------|----------------------------------+
| Hoverboard mainboard (stock, flashed with hoverboard-firmware-hack)         |
|   FOC motor control, 36 V, hall sensors                                      |
|                                        |                                    |
|              [Left hub]   [Right hub]  (8"-10" wheels)                     |
+----------------------------------------|----------------------------------+
                                         |
+----------------------------------------|----------------------------------+
| Frame: 4040 base + 4040 verticals + 2020 bracing, 1.6 m tall                 |
| Shelves: 2-3 tiers, 80-150 kg total                                          |
| 36 V hoverboard battery + 36 V->5 V DC-DC for electronics                   |
| Hardware e-stop mushroom button, twist-to-release                           |
+----------------------------------------------------------------------------+
```

The laptop is the **brain** (UI, gamepad, video, planning).  
The ESP32 is the **spinal cord** (safety state machine, deadman, watchdog, web server).  
The hoverboard mainboard is the **muscle** (FOC motor control).  
The aluminium frame is the **skeleton**.  

**v0.1 uses plain WebSockets / USB CDC, not ROS 2.** The ESP32 speaks a simple binary or JSON protocol. The laptop is just a WebSocket client. ROS 2 is added in v0.2, when SLAM and Nav2 need it. The safety layer (ESP32) is the same in both versions.

The three layers must fail independently. If the laptop freezes, the robot stops. If the ESP32 freezes, the hardware watchdog resets it AND the relay drops. If the mainboard loses UART, the motors idle (no command = zero throttle in the firmware).

---

## 3. Design decisions and rationale

This section records the *why* behind the choices. The detail specs follow in section 4.

### 3.1 Why 3 wheels, not 2 or 4

- **2 wheels, self-balancing** — rejected. Top-heavy 1.6 m + 100 kg cargo + differential steering is asking for a tip-over. The 2018-2024 generation of hoverboard robot projects hits a payload wall around 30 kg.
- **4 wheels, 4WD skid-steer** — works, but for a 200 kg robot you need bigger motors, more battery, and a wider track. Overkill for the MVP.
- **3 wheels, 2 driven + 1 caster** — chosen. Statically stable (no balancing). Simple kinematics. Standard `diff_drive_controller` model. Easy to upgrade to 4WD later by adding a second hoverboard mainboard in the rear.

### 3.2 Why an ESP32 between the laptop and the motors

The laptop runs a non-real-time OS. A 200 ms hiccup (garbage collector, WiFi retry, kernel scheduler, desktop notification) at 1.5 m/s = 30 cm of uncontrolled motion with 200 kg on top. The ESP32 is a 240 MHz dual-core microcontroller with hardware timers and a deterministic loop. It is the **only** place the e-stop relay is driven from. The laptop cannot be the only stop path.

This is exactly the same architecture as a certified industrial AGV: PLC holds the safety chain, laptop holds the HMI.

### 3.3 Why a wired USB tether for the MVP

- No WiFi interference, no roaming, no encryption overhead.
- Latency < 1 ms, no jitter tail.
- The USB cable *is* the deadman: pulled out = heartbeat stops = ESP32 commands zero.
- Adds wireless later (5G M.2 module on the laptop) without changing the safety layer.

### 3.4 Why WebSockets for v0.1, ROS 2 for v0.2

*Note (v0.3): software layer decisions are recorded for the future; no code is being written at the design stage. The mechanical design in FreeCAD is what we are working on now.*

**v0.1 (this build) is teleop only.** A gamepad, a serial port, and a state machine. ROS 2 would be 500 MB of packages, a DDS configuration, a custom QoS profile, and a half-day of `colcon build` — for what is essentially `inputs + websockets + pyserial`.

The v0.1 protocol between the laptop and the ESP32 is:

- **Tethered mode**: USB CDC serial, 50 Hz, 10-byte binary frame (see §4.5).
- **Wireless mode**: WebSocket on the ESP32 at `ws://esp32.local:8765`, 50 Hz, the same payload as JSON.

The laptop side is a tiny Python script (or a browser tab) that:
1. Reads the gamepad via the `inputs` library.
2. Serializes `{v_lin, v_ang, deadman, flags}` and sends it at 50 Hz.
3. Receives telemetry `{battery_v, current_a, rpm_l, rpm_r, imu, estop, fault}` and displays it.

**v0.2 adds ROS 2 Jazzy** when we want SLAM (`slam_toolbox`) and goal-driven navigation (`nav2`). At that point:
- Keep the same ESP32 firmware and same physical link.
- Add `ros-jazzy-rosbridge-server` on the laptop, which speaks WebSocket to the browser *and* ROS 2 topics.
- The browser tab still drives the robot; the difference is that the laptop also has a `ros2_control` node, a `slam_toolbox` node, and a `nav2_bringup` stack.
- The 10-byte serial frame becomes a `Twist` message on `/cmd_vel`, and the telemetry is published as `BatteryState`, `Imu`, `JointState...` etc.

Why Jazzy when v0.2 comes: ROS 1 Noetic end-of-life: May 2025. Jazzy Jalisco is the current LTS, supported until May 2029, on Ubuntu 24.04.

### 3.5 Why FreeCAD 1.1

Native Linux, parametric 3D, can export URDF for the simulator, has a `TechDraw` workbench for 2D drawings to take to the saw. Only serious open-source CAD on Linux with assembly support.

### 3.6 Why hoverboard-firmware-hack on the stock mainboard

- Two 350 W BLDC motors + mainboard + 36 V battery for ~$50 used.
- Reflashed with `hoverboard-firmware-hack` it accepts `speed` + `steer` over UART.
- FOC with hall sensors is already tuned, the STM32 FOC stack is good.
- Bipropellant fork is a more reliable mission-control variant.

### 3.7 Indoor MVP vs outdoor 5G + GPS

- **MVP (indoor, no autonomy)**: USB tether, no 5G, no GPS, no RPLIDAR. ~$500–700.
- **Outdoor (later)**: add a **SIM8262E-M2 5G M.2 module** in a USB3 enclosure (~$100), data-only SIM, and the same module's GNSS for GPS. Runs natively on Ubuntu 24.04 via `qmi_wwan` / `ModemManager`.
- **Why not a phone**: the phone can't be the brain. You need ROS 2 + Foxglove + terminal + editor on the operator side. The phone is fine as a 5G hotspot, but you'd still need the laptop.
- **Why not a USB 5G dongle**: many "5G" USB sticks are actually LTE Cat-12 rebadged. The SIM8262E / RM520N is the genuine Sub-6 GHz 5G module, ~$100, with GPS, Ethernet-over-USB, and a proper Linux driver.

### 3.8 Phone as 5G hotspot vs 5G M.2 module

A 5G-capable phone (e.g. used Pixel 7, $150-200) is tempting because it bundles 5G + GNSS + WiFi + battery in one device. But for this project the phone is the wrong tool for the role:

| | Phone as 5G source | SIM8262E-M2 5G M.2 module |
|--|--|--|
| 5G modem | yes | yes |
| GPS out (NMEA on serial for `nmea_navsat_driver`) | need a workaround (USB tether, gnirehtet, or reverse-tether MTP) | native `/dev/ttyUSB*` NMEA |
| Ethernet-over-USB to ROS 2 | needs extra setup | native, driver is `cdc_mbim` or `qmi_wwan` |
| Power on robot | its own battery (you'd charge it), not power-on from robot | powered from USB 5V, comes on with the robot |
| Hotspot for the laptop's other traffic | yes | yes (over USB) |
| Robustness in a moving robot | screen, glass, antenna orientation all matter | industrial M.2 module, external antenna, robust |

**Pick the M.2 module for the outdoor v0.2.** You can keep a phone as a backup hotspot for the operator to watch Foxglove on a tablet, but the robot's main 5G + GPS is the M.2 module.

---

## 4. Detailed spec

### 4.1 Mechanical (frame)

Extrusion: Bosch-Rexroth-compatible 20-series and 40-series T-slot.

| Part                     | Profile | Length  | Qty | Notes                              |
|--------------------------|---------|---------|-----|------------------------------------|
| Base long rail           | 4040    | 0.6 m   | 2   | front + back                       |
| Base cross rail          | 4040    | 0.55 m  | 2   | left + right                       |
| Vertical post            | 4040    | 1.6 m   | 4   | corners                            |
| Diagonal brace           | 2020    | ~0.7 m  | 4   | sides                              |
| Top frame                | 2020    | 0.6 m   | 2   | top rails                          |
| Top cross                | 2020    | 0.55 m  | 2   | top                                |
| Shelf frame              | 2020    | 0.5 m   | 8   | 2 shelves x 4 rails                |
| Thinkpad tray cross      | 2020    | 0.5 m   | 2   | at 1.4 m height                    |

Total aluminium ~$170.

Casters: 100 mm swivel caster, M8 stem, 1 per robot. Mounted under the rear centre of the base.

Wheels: hoverboard hub motors, 6.5" (165 mm) or 8" (200 mm). 6.5" gives more top speed, 8" gives better obstacle clearance and torque. Pick 8" for the MVP.

### 4.2 Drive

- 2× hoverboard hub motors, 36 V, 350 W nominal each, ~17 Nm peak torque.
- 2× stock hoverboard mainboards, reflashed with `hoverboard-firmware-hack`.
- Motor clamps: 3D-printed PETG/ASA, see `figures/motor_clamp.STEP` (to add once modelled).
- No gear reduction (hub motors).

### 4.3 Electrical

| Rail         | Source                       | Current        | Loads                      |
|--------------|------------------------------|----------------|----------------------------|
| 36 V nominal | Hoverboard battery, 4–8 Ah   | 30 A peak      | Hoverboard mainboards      |
| 5 V / 5 A    | 36 V → 5 V DC-DC (Mean Well) | 5 A            | ESP32, RPLIDAR (later), relay coil, fan |
| 3.3 V        | LDO on ESP32                 | 0.5 A          | IMU, INA219                |

Fuse: 30 A inline on the 36 V rail, immediately after the battery. Hardware e-stop cuts the 36 V rail *before* the fuse.

### 4.4 Electronics

| Item                                | Part                              | Interface            | Connected to     |
|-------------------------------------|-----------------------------------|----------------------|------------------|
| Safety co-processor                 | ESP32-S3 DevKitC                  | USB CDC + GPIO       | Laptop + relays  |
| IMU                                 | Adafruit BNO055                   | I2C                  | ESP32            |
| Battery monitor                     | INA219 (Adafruit)                 | I2C                  | ESP32            |
| E-stop                              | Mushroom button, twist-to-release | GPIO (active low)    | ESP32 + 5V relay |
| Safety relay                        | 1-channel 5V opto relay           | GPIO                 | ESP32            |
| Motor driver (left)                 | Hoverboard mainboard #1           | UART 115200          | ESP32            |
| Motor driver (right)                | Hoverboard mainboard #2           | UART 115200          | ESP32            |
| Onboard SBC (MVP = laptop)          | Thinkpad T480/T490                | USB CDC              | ESP32            |
| Gamepad                             | Xbox/PS/8BitDo over USB           | USB HID              | Laptop           |
| 5G + GPS (outdoor, later)           | SIM8262E-M2 5G M.2 + USB3 carrier | USB3 / NMEA on serial | Laptop           |
| LiDAR (later, v0.2)                 | RPLIDAR A1                        | USB                  | Laptop           |
| Camera (later, v0.3)                | Intel RealSense D435i             | USB 3                | Laptop           |

### 4.5 Serial protocol (Laptop ↔ ESP32)

A 10-byte frame, 50 Hz.

| Byte | Name        | Meaning                                            |
|------|-------------|----------------------------------------------------|
| 0    | header_lo   | 0xAA                                              |
| 1    | header_hi   | 0x55                                              |
| 2–3  | v_lin       | linear velocity, mm/s, signed LE                   |
| 4–5  | v_ang       | angular velocity, mrad/s, signed LE                |
| 6    | deadman     | 0 = no, 1 = yes                                    |
| 7    | flags       | bit0=enable, bit1=estop, bit2=soft_estop           |
| 8    | seq         | 0–255 rolling                                     |
| 9    | checksum    | XOR of bytes 2–8                                  |

ESP32 → Laptop, 24 bytes:

| Byte | Name        | Meaning                                            |
|------|-------------|----------------------------------------------------|
| 0–1  | header      | 0xBB 0x66                                          |
| 2    | seq_ack     | last received seq                                  |
| 3–4  | bat_mv      | battery mV                                         |
| 5–6  | cur_ma      | total current, mA                                  |
| 7–8  | rpm_l       | left wheel RPM                                     |
| 9–10 | rpm_r       | right wheel RPM                                    |
| 11   | state       | bit0=estop, bit1=heartbeat_ok, bit2=fault          |
| 12   | flags       | reserved                                           |
| 13–14| imu_yaw     | centi-degrees, signed LE                           |
| 15–16| imu_pitch   | centi-degrees, signed LE                           |
| 17–18| imu_roll    | centi-degrees, signed LE                           |
| 19–20| nearest_cm  | distance to nearest obstacle (from LiDAR, later)   |
| 21–22| reserved    | 0                                                  |
| 23   | checksum    | XOR of bytes 2–22                                  |

### 4.6 Software

Laptop:
- Ubuntu 24.04 LTS
- ROS 2 Jazzy Jalisco
- `ros-jazzy-joy`, `ros-jazzy-teleop-twist-joy`, `ros-jazzy-teleop-twist-keyboard`
- `ros-jazzy-foxglove-bridge`
- `ros-jazzy-rmw-cyclonedds`
- Python 3.12 + `rclpy` for the laptop-side bridge script

ESP32:
- Arduino-ESP32 framework, PlatformIO or Arduino IDE
- Pure C++ safety state machine, no OS, no allocator on the hot path
- Hardware timer for 50 Hz heartbeat
- Hardware watchdog timer (1 s timeout)

Hoverboard mainboard (flashed once, never touched again):
- `hoverboard-firmware-hack`, configured for UART input

---

## 5. Safety analysis (informal, FMEA-style)

| Hazard                                          | Severity | Probability | Mitigation                                               |
|-------------------------------------------------|----------|-------------|----------------------------------------------------------|
| Laptop freezes                                   | High     | Medium      | 200 ms heartbeat timeout in ESP32 → zero motor command   |
| ESP32 freezes                                    | High     | Low         | Hardware watchdog resets ESP32; relay drops on GPIO low  |
| E-stop button stuck (not pressed on demand)     | High     | Low         | Hardware: button is in series with relay coil            |
| E-stop button stuck (pressed, not released)     | Medium   | Low         | Software: estop_state must be cleared by message         |
| WiFi / network loss (outdoor mode)              | High     | Medium      | Same heartbeat, longer timeout (500 ms) over wireless    |
| Battery dies mid-run                             | Medium   | Low         | BMS cuts off, robot stops, no recovery (acceptable)      |
| Wheel command exceeds safe limit                | High     | Low         | ESP32 clamps `v_lin` and `v_ang` to configurable max     |
| Current draw exceeds motor spec                 | Medium   | Medium      | INA219 alarm in ESP32 → soft derate                      |
| Tip-over (top-heavy load)                        | High     | Medium      | Tipping alarm from IMU pitch in ESP32 → cut motors       |
| Cargo falls off shelves                          | Medium   | Medium      | Shelf lips, bungee cords, low CoG                        |
| Cable snag / operator pulled toward robot       | High     | Low         | E-stop on tether, USB cable < 3 m                        |

---

## 6. Bill of materials (MVP, indoor teleop, no autonomy)

| Item                                          | Qty | USD  |
|-----------------------------------------------|-----|------|
| Used hoverboard (1 mainboard + 2 wheels + 36 V battery) | 1 | 60 |
| 4040 aluminium extrusion 0.6 m                | 2   | 30   |
| 4040 aluminium extrusion 0.55 m               | 2   | 28   |
| 4040 aluminium extrusion 1.6 m                | 4   | 130  |
| 2020 aluminium extrusion 0.5 m                | 8   | 40   |
| 2020 aluminium extrusion 0.7 m (brace)        | 4   | 25   |
| T-slot nuts, M5×10, M5×12, M5×16 (assorted)   | 1   | 25   |
| ESP32-S3 DevKitC                              | 1   | 12   |
| Adafruit BNO055 IMU                           | 1   | 15   |
| Adafruit INA219 board                         | 1   | 5    |
| Mushroom e-stop button (twist release)        | 1   | 10   |
| 5 V opto relay module, 1-ch                   | 1   | 5    |
| 30 A inline fuse + holder                     | 1   | 5    |
| 36 V → 5 V DC-DC, 5–10 A                      | 1   | 15   |
| Caster wheel 100 mm, M8 stem                  | 1   | 10   |
| Thinkpad (used T480/T490)                     | 1   | 150  |
| Xbox / 8BitDo gamepad                         | 1   | 25   |
| USB-A to USB-C cable (data, 2 m)              | 1   | 5    |
| 3D-printed clamps, gussets, tray (PETG)       | —   | 10   |
| Wire, terminals, heat-shrink                  | —   | 30   |
| **Total MVP**                                 |     | **~635** |

### 6.1 Optional v0.2 add-ons (outdoor + autonomy)

| Item                                | USD  |
|-------------------------------------|------|
| RPLIDAR A1                          | 100  |
| SIM8262E-M2 5G + USB3 carrier       | 110  |
| Data-only SIM (first year)          | 120  |
| 2nd hoverboard (4WD upgrade)        | 60   |
| Intel RealSense D435i               | 300  |

---

## 7. Open-source licences

| Component                    | Licence      |
|------------------------------|--------------|
| ROS 2 (core)                 | Apache-2.0 / various BSD |
| FreeCAD 1.1                  | LGPL-2       |
| Gazebo Sim Harmonic          | Apache-2.0   |
| Nav2, slam_toolbox           | Apache-2.0 / BSD |
| Foxglove Studio / Bridge     | MPL-2.0      |
| hoverboard-firmware-hack     | GPL-3.0      |
| Bipropellant                 | GPL-3.0      |
| hoverboard-driver (ROS 2)    | MIT          |
| micro-ROS                    | Apache-2.0   |
| ESP32 Arduino core           | LGPL-2.1     |
| Ubuntu 24.04                 | Various open |

The hoverboard firmware is GPL-3, but it runs on a separate microcontroller and is not linked into our code, so it does not impose GPL-3 on this project.

---

## 8. Build order

1. Salvage a donor hoverboard, confirm motors and BMS.
2. Flash the mainboard with `hoverboard-firmware-hack`. Bench-test the wheels with a USB-UART cable.
3. Build the ESP32 safety co-processor on a breadboard: heartbeat, e-stop, INA219.
4. Install ROS 2 Jazzy on the Thinkpad. Plug in the gamepad. Run `teleop_twist_joy`.
5. Write the Python bridge: `/cmd_vel` → serial → ESP32. ESP32 → serial → ROS topics.
6. Wire ESP32 → hoverboard mainboard. Verify safety: kill the Python process, wheels stop in < 200 ms.
7. Add the second drive wheel. Calibrate direction.
8. Add the caster. Lower the robot. Drive in a straight line, no crab.
9. Build the aluminium frame in FreeCAD. Cut. Bolt.
10. Tether test. Verify deadman, e-stop, battery alarm.
11. Add cargo gradually: 10, 30, 60, 100 kg.
12. v0.2: add RPLIDAR + slam_toolbox.
13. v0.2: add 5G module + GPS.
14. v0.3: add Nav2.
15. v0.3: add RealSense + object detection.

---

## 9. References

- ROMR paper, Llanes et al., *SoftwareX* 23, 2023. https://www.sciencedirect.com/science/article/pii/S2468067223000330
- Robaka 2 (NVIDIA / Makarov). https://developer.nvidia.com/embedded/community/jetson-projects/robaka_2
- hoverboard-firmware-hack. https://github.com/lucysrausch/hoverboard-firmware-hack
- Bipropellant. https://github.com/bipropellant
- hoverboard-driver (ROS 2 humble branch). https://github.com/hoverboard-robotics/hoverboard-driver
- micro-ROS for Arduino / ESP32. https://github.com/micro-ROS/micro_ros_arduino
- Hardware watchdogs & heartbeats (HB Robotics KB). https://wimblerobotics.github.io/hardware/hardware-watchdogs-and-heartbeats/
- FreeCAD 1.1. https://www.freecad.org
- ROS 2 Jazzy docs. https://docs.ros.org/en/jazzy/
- Gazebo Sim Harmonic. https://gazebosim.org
- Vention extrusion deflection calculator. https://vention.io/tools/calculators/deflection
- MISUMI extrusion load PDF. https://us.misumi-ec.com/pdf/fa/2010/p2433.pdf
- Nav2 GPS tutorial. https://docs.nav2.org/tutorials/docs/navigation2_with_gps.html
- Foxglove Studio. https://foxglove.dev

---

## 10. Figures

| Figure                                          | File                                      | Status  |
|-------------------------------------------------|-------------------------------------------|---------|
| 4040 T-slot extrusion, isometric                | `figures/frame_preview_iso.png`           | DONE    |
| 4040 T-slot extrusion, top view                 | `figures/frame_preview_top.png`           | DONE    |
| 4040 T-slot extrusion, front view               | `figures/frame_preview_front.png`         | DONE    |
| Base frame assembly, isometric                 | `figures/base_frame_iso.png`              | DONE    |
| Base frame assembly, top view                   | `figures/base_frame_top.png`              | DONE    |
| Base frame assembly, side view                  | `figures/base_frame_side.png`             | DONE    |
| Full robot v0.1, isometric                     | `figures/robot_full_iso.png`             | DONE    |
| Full robot v0.1, side view                     | `figures/robot_full_side.png`            | DONE    |
| Full robot v0.1, front view                    | `figures/robot_full_front.png`           | DONE    |
| Full robot v0.1, top view                      | `figures/robot_full_top.png`             | DONE    |
| Motor clamp detail                              | `figures/motor_clamp.png`                 | TODO    |
| Caster mount detail                             | `figures/caster_mount.png`                | TODO    |
| Thinkpad tray detail                            | `figures/thinkpad_tray.png`               | TODO    |
| Full robot render with shelves + Thinkpad       | `figures/robot_full_iso.png`              | TODO    |
| Wiring diagram (ESP32 + relays + battery)       | `figures/wiring.png`                      | TODO    |
| Electrical schematic (KiCad)                    | `figures/schematic.pdf`                   | TODO    |
| PCB for the safety MCU                          | `figures/safety_pcb.png`                  | TODO    |
| URDF model in RViz                              | `figures/urdf_rviz.png`                   | TODO    |
| Gazebo simulation                               | `figures/gazebo.png`                      | TODO    |

Each figure is generated by running the corresponding build script in `tools/`. To rebuild the ones marked DONE:

```bash
# 4040 extrusion + base frame
QT_QPA_PLATFORM=offscreen freecadcmd tools/build_extrusion.py
QT_QPA_PLATFORM=offscreen freecadcmd tools/build_base_frame.py
python3 tools/render_preview_png.py
python3 tools/render_base_frame.py
```

---

## 11. FreeCAD modelling plan

This is the work-in-progress part of the design. The goal is to produce a parametric FreeCAD model of the robot that we can:
1. Render and inspect to validate clearances, sizes, and aesthetics.
2. Export as STEP for sharing with anyone who has a different CAD tool.
3. Export as STL for 3D-printing the custom clamps and brackets.
4. Export as URDF for the simulator (v0.2).

### 11.1 File layout

```
wheel_robot/
  cad/
    wheel_robot.FCStd            # master assembly
    parts/
      extrusion_4040_0p6m.FCStd  # a single length of 4040 extrusion, parametric
      extrusion_4040_0p55m.FCStd
      extrusion_4040_1p6m.FCStd
      extrusion_2020_0p5m.FCStd
      extrusion_2020_0p7m.FCStd
      caster_100mm.FCStd         # the rear caster (approximation)
      wheel_8in_hoverboard.FCStd  # the 8" hoverboard wheel (approximation)
      hub_motor_8in.FCStd         # the BLDC hub motor (approximation)
      shelf_0p5x0p5.FCStd         # a tiered shelf, parametric
      thinkpad_tray.FCStd         # operator tray, parametric
      motor_clamp_4040.FCStd      # 3D-printable clamp that adapts hub to extrusion
      tslot_corner_bracket.FCStd  # standard bracket
    drawings/
      frame_overall.TechDraw.pdf
      motor_clamp_detail.TechDraw.pdf
      shelf_detail.TechDraw.pdf
    exports/                     # STEP/STL/URDF outputs
  figures/                       # screenshots of the FreeCAD renders
  DESIGN.md
  DESIGN.pdf
  Makefile
```

The master assembly `wheel_robot.FCStd` references each part as a `Part Reference` (so editing the part file updates the assembly). Every length is a parameter in a spreadsheet, so the whole frame can be resized by changing one number.

### 11.2 Parts to model first (priority order)

| # | Part                      | Why first                                          |
|---|---------------------------|----------------------------------------------------|
| 1 | 4040 extrusion (parametric)| Without this, nothing else fits. Use `Part Design` + Spreadsheet. |
| 2 | 2020 extrusion (parametric)| Same, smaller profile.                              |
| 3 | 8" hoverboard wheel (approx)| A cylinder + hub + tire, dimensions from the hoverboard. No need to be perfect for the layout study. |
| 4 | Base frame (assembly)     | The 0.6 × 0.55 m rectangle of 4040. Confirms the wheels fit and the caster sits at the rear. |
| 5 | Vertical post (one of 4)  | 1.6 m of 4040. Visual sanity check on the height.   |
| 6 | Top frame                 | 0.6 × 0.55 m rectangle of 2020. Closes the box.     |
| 7 | Shelves (2 of them)       | 0.5 × 0.5 m, with 30 mm lips. Check fit and headroom. |
| 8 | Thinkpad tray             | At 1.4 m, hinged. Check the operator can reach the gamepad. |
| 9 | Motor clamp               | 3D-printable, bolts to the 4040 base. Confirms hub-to-frame interface. |
| 10| Caster                    | 100 mm, M8 stem.                                   |

Once 1-7 are in place, the robot is recognisable as a 3D model. Items 8-10 add detail. After that, the model is a working design document.

### 11.3 Dimensions and source of truth

| Dimension                   | Value                | Source                                              |
|-----------------------------|----------------------|-----------------------------------------------------|
| Wheel diameter (8" wheel)   | 200 mm (tyre OD)     | standard 8" hoverboard wheel                        |
| Hub motor width             | ~70 mm               | standard 6.5"/8" hoverboard hub motor               |
| 4040 extrusion              | 40 × 40 mm, slot 10  | Bosch Rexroth 40-series                             |
| 2020 extrusion              | 20 × 20 mm, slot 6   | Bosch Rexroth 20-series                             |
| T-slot nut                  | M5 hammer nut        | standard                                            |
| Base long rail length       | 0.6 m                | fits between the two hub motors with 50 mm overhang each side |
| Base cross rail length      | 0.55 m               | wheel track 0.5 m + 50 mm overhang each side        |
| Vertical post length        | 1.6 m                | design target                                       |
| Thinkpad tray height        | 1.4 m                | design target                                       |
| Caster offset from rear     | 0 mm                 | centred under the rear cross rail                   |
| Thinkpad footprint          | ~330 × 230 mm        | typical 14" laptop                                  |
| Shelf size                  | 500 × 500 mm         | standard parts-bin footprint                        |
| Shelf height (between)      | 0.5 m                | fits a case of water bottles (330 mm) with 150 mm clearance |

### 11.4 Workbench choices

- **Part Design** for everything parametric. Sketches + Pad/Pocket.
- **Spreadsheet** for the dimensions, referenced by expressions in the sketches.
- **Assembly** for the full robot, with `Part Reference` to each part file. Joints are simple but adequate.
- **TechDraw** for the 2D drawings (cut lists to take to the saw).
- **Part** for importing STEP files if we get a real wheel or caster STEP from a vendor.

### 11.5 First assembly test

Once the 10 parts above are modelled, the assembly will be inspected for:
- All 4 vertical posts line up at the corners.
- The 2 hub motors sit between the long base rails, with 20 mm clearance.
- The caster sits under the rear cross rail.
- A case of water bottles (a 330 × 240 × 230 mm box as a stand-in) fits on the bottom shelf with 50 mm of headroom to the next shelf.
- The Thinkpad fits on the tray with 20 mm of clearance each side.
- Total height, from floor to top of the Thinkpad, is 1.6 m ± 50 mm.

This becomes the "first design review" check before we cut any aluminium.

---

## 12. Installed tools and environment

- **OS**: Pop!_OS 24.04 LTS (Ubuntu 24.04 compatible)
- **FreeCAD 1.1.1** (AppImage) at `tools/FreeCAD-1.1.1-Linux-x86_64-py311.AppImage`, runnable as `freecad`
- **ROS 2 Jazzy Jalisco** installed via apt (398 packages, 2.4 GB on disk), `ros-base` + `demo-nodes-cpp/py` + v0.2 stack
  - RMW: `rmw_cyclonedds_cpp` (Cyclone DDS 0.10.x, vendor-bundled as `gz_tools_vendor` is separate)
  - Cyclone DDS config at `~/.ros/cyclonedds.xml`, forces `lo` interface for loopback discovery (fix for Pop!_OS 24.04 default-discovery issue)
  - Setup line in `~/.bashrc`: `source /opt/ros/jazzy/setup.bash`
- **Gazebo Sim 8.11.0 (Harmonic)** installed via the ROS 2 vendor packages, plus `ros_gz` bridge, `ros_gz_sim`, `ros_gz_bridge`, `ros_gz_image`, `ros_gz_interfaces`, `gz_ros2_control`
- **RViz 2 + rqt** with common plugins, tf tree, etc.
- **Pandoc + TeX Live** for the PDF build (`make pdf`)
- **Python 3.12** with `trimesh`, `numpy`, `matplotlib` (in `~/.local/lib/`) for headless rendering of FreeCAD STL exports
- **ESP32 toolchain** (ready when we get to flashing the hoverboard mainboards):
  - `arm-none-eabi-gcc 13.2.1`
  - `stlink-tools` (`st-flash`, `st-info` v1.8.0)
  - `openocd 0.12.0`
  - `platformio 6.1.19` (preferred for ESP32 firmware work)
  - `micro-ROS` (apt: `ros-jazzy-micro-ros-agent` — install when needed)
- **Build tools**: `colcon`, `rosdep`, `python3-argcomplete`, `python3-colcon-common-extensions`

### v0.2 ROS 2 packages installed

For the autonomous / mapping / outdoor layer (deferred from v0.1, but installed):

| Package                                | Purpose                                       |
|----------------------------------------|-----------------------------------------------|
| `ros-jazzy-joy`                        | Generic gamepad driver                        |
| `ros-jazzy-teleop-twist-joy`           | Gamepad → `/cmd_vel`                          |
| `ros-jazzy-teleop-twist-keyboard`      | Keyboard → `/cmd_vel`                         |
| `ros-jazzy-teleop-tools`               | `teleop-launch` + helpers                     |
| `ros-jazzy-foxglove-bridge`            | Web live diagnostics (Foxglove Studio)        |
| `ros-jazzy-rosbridge-server`           | Alt web bridge (rosbridge protocol)           |
| `ros-jazzy-slam-toolbox`               | 2D SLAM                                       |
| `ros-jazzy-nav2-bringup`               | Nav2 stack (with `nav2_minimal_tb3_sim`)      |
| `ros-jazzy-robot-localization`         | IMU + wheel odom fusion (EKF/UKF)            |
| `ros-jazzy-xacro`                      | URDF macros                                   |
| `ros-jazzy-joint-state-publisher`      | Publish joint states for URDF                 |
| `ros-jazzy-joint-state-publisher-gui`  | GUI slider for manual joint testing           |
| `ros-jazzy-robot-state-publisher`      | Publish TF from URDF                          |
| `ros-jazzy-ros2-control`               | `ros2_control` framework                      |
| `ros-jazzy-ros2-controllers`           | `diff_drive_controller` + `joint_state_broadcaster` + `imu_sensor_broadcaster` |
| `ros-jazzy-diff-drive-controller`      | Differential drive abstraction                |
| `ros-jazzy-twist-mux`                  | Mux multiple `/cmd_vel` sources (e.g. teleop + nav) |
| `ros-jazzy-twist-stamper`              | Stamp Twist with timestamp + frame_id         |
| `ros-jazzy-rviz2`                      | 3D visualisation of URDF + sensors            |
| `ros-jazzy-rqt`, `rqt-common-plugins`  | GUI dashboard                                 |
| `ros-jazzy-rqt-tf-tree`                | Visualise the TF tree                         |
| `ros-jazzy-ros-gz`, `ros-gz-sim`, etc. | Gazebo Sim integration                        |

### Disk usage

```
/opt/ros/jazzy            ~2.4 GB
~/.ros                    <  10 MB
tools/ (FreeCAD appimage)  820 MB
```

---

- 6.5" vs 8" wheels for the MVP? **Recommend 8"** for the higher torque, can swap later.
- 2WD vs 4WD for v0.1? **Recommend 2WD** for cost, add 4WD in v0.2.
- 36 V battery: reuse donor or buy a new 36 V hoverboard pack? **Reuse if BMS is healthy** (load test 30 min).
- Where does the Thinkpad live physically? On a top tray at 1.4 m, or a swing arm? **Top tray for now**, swing arm later.
- Outdoor 5G: when? **v0.2**, not v0.1.
- Self-balancing for a 1.6 m tall heavy robot? **No**, tip-over is not solvable with a narrow base and a high CoG. Static stability only.
- Phone vs 5G M.2 module for outdoor? **M.2 module**, see §3.8.
- WebSockets vs ROS 2 for the laptop side? **WebSockets for v0.1**, see §3.4.

---

## Appendix A: How this document is built

```
wheel_robot/
  DESIGN.md            # source Markdown
  DESIGN.tex           # generated by pandoc, intermediate
  DESIGN.pdf           # final PDF, the thing you read
  Makefile             # `make pdf` rebuilds the PDF
  cad/                 # FreeCAD models (assembly + parts)
    wheel_robot.FCStd
    parts/
    drawings/
    exports/
  figures/             # CAD renders, schematics, photos
    *.png, *.svg, *.pdf
  tools/               # downloaded tools (FreeCAD AppImage etc.)
  firmware/            # ESP32 sketch (TODO, future)
  host/                # laptop-side bridge (TODO, future)
```

Rebuild the PDF:

```bash
make pdf
```

Requires `pandoc` and `texlive-xetex` (apt install pandoc texlive-xetex texlive-latex-extra texlive-fonts-recommended).

---

## Appendix B: Revision history

| Version | Date       | Author | Notes                                                                         |
|---------|------------|--------|-------------------------------------------------------------------------------|
| v0.0    | 2026-06-18 | tony   | Initial research dump                                                         |
| v0.1    | 2026-06-18 | tony   | Restructured as proper design doc with goals, architecture, BOM, build order, FMEA |
| v0.2    | 2026-06-18 | tony   | Added §3.7 (MVP vs outdoor), §3.8 (phone vs 5G M.2), LaTeX build for PDF       |
| v0.3    | 2026-06-18 | tony   | FreeCAD 1.1 installed. Switched v0.1 protocol to WebSockets. Added §11 FreeCAD modelling plan, §12 open questions. Reverted: no software commits yet, design stage only. |
| v0.4    | 2026-06-18 | tony   | First two FreeCAD parts built: 4040 extrusion (300 mm test length) and base frame assembly (0.6 m × 0.55 m rectangle with 2 wheels + caster). Both rendered as iso/top/side PNGs in `figures/`. |
| v0.5    | 2026-06-18 | tony   | ROS 2 Jazzy installed (`ros-base` + `demo-nodes-cpp/py`). Cyclone DDS configured for loopback. Talker/listener end-to-end verified. §12 added: installed tools and environment. |
| v0.6    | 2026-06-18 | tony   | Full v0.2 stack installed: 398 ROS 2 packages, Gazebo Sim 8.11.0 (Harmonic) + `ros_gz` bridge, RViz2 + rqt, ESP32 toolchain (gcc-arm-none-eabi, stlink, openocd, PlatformIO 6.1.19). §12 expanded with v0.2 package list. |
| v0.7    | 2026-06-18 | tony   | Full robot assembly built in FreeCAD: base + 4 vertical 4040 posts + top frame + 2 shelves + Thinkpad tray + Thinkpad + 2 drive wheels + caster + battery + MCU box + e-stop. Rendered as iso, side, front, top PNGs. |
