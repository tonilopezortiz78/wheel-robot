# Heavy-Payload Cargo Wheel Robot

**A teleoperated 150 kg-class cargo robot, designed end-to-end as an engineering study.**
Aluminium 20/40-series extrusion, salvaged hoverboard hub motors, a 36 V lithium pack with BMS,
and an **ESP32-S3 running the safety state machine** — deliberately *not* the laptop.

> **Status: design specification, v0.1.** The mechanical model, the electrical architecture, the
> safety case and the acceptance criteria are complete. **No hardware has been built, and no
> firmware is written yet** — the `firmware/`, `host/` and `tools/` directories are intentionally
> empty placeholders. This repository is the design, honestly labelled as such.

📄 **Read [`DESIGN.md`](DESIGN.md)** — the source of truth (~1,000 lines). `DESIGN.pdf` is generated
from it with `make pdf`. Research notes and the rationale behind each revision are in
[`PROJECT_NOTES.md`](PROJECT_NOTES.md).

## Why it is interesting

**Safety is enforced in hardware, not in the application.** The operator laptop is treated as
untrusted: it can freeze, crash or be killed, and the robot still stops. A dedicated
microcontroller holds the deadman switch, the watchdog and the motor gating, with **two
independent stop paths**.

| Acceptance criterion | Target | How it is proven |
|---|---|---|
| Payload | **100 kg** on tiered shelves | Static load test, 30 min, no deformation > 5 mm |
| Speed | 1.5 m/s flat · 0.5 m/s on a 5° ramp | Wheel odometry + stopwatch |
| Teleop latency | **< 50 ms** end-to-end | Oscilloscope on the heartbeat pin |
| E-stop | motor power cut **< 200 ms** | Hardware test, all conditions |
| Deadman | release the trigger → stop | Verified by lifting a finger |
| **Laptop freeze → stop** | **< 200 ms** | `kill -9` the bridge process |
| Endurance | 30 min continuous at 50 kg | Measured |
| Assembly | **< 1 h with hand tools** | Build a second unit |
| Dependencies | all open source | `make licenses` |
| **Cost** | **< $1,000** for the teleop MVP | BOM spreadsheet |

Ten numbered goals, each with a falsifiable acceptance test. A design that cannot fail a test is
not a design.

## Deliberate engineering choices

- **Non-balancing, three or four wheels.** A self-balancing platform is a controls problem that
  adds nothing to a cargo use case and fails unsafely under load.
- **Plain WebSockets for the MVP, not ROS 2.** ROS 2 arrives in v0.2 when SLAM and Nav2 actually
  need it. Shipping a message bus before there is anything to bus is cost without capability.
- **Teleop first, autonomy later** — and the safety layer does not change when autonomy lands.
- **Salvaged hoverboard hub motors.** Cheap, geared, widely documented, and they put the drive
  electronics inside the wheel.

## Repository layout

```
DESIGN.md         the design document — source of truth
DESIGN.tex        LaTeX source for the typeset build
DESIGN.pdf        generated: make pdf
PROJECT_NOTES.md  research findings and revision rationale
cad/              FreeCAD model (wheel_robot_full.FCStd), parts, drawings, exports
figures/          rendered frame views used in the document
Makefile          make pdf
```

## How it was built

The mechanical model, the electrical architecture and the safety case were produced
**in collaboration with AI coding agents**, directed by the engineer, over a few weeks.
That process is the point as much as the robot is: the interesting measurement is **where the
AI-generated design was wrong and a human with hardware experience had to correct it** — power
budgets, thermal margins, brownout under peak torque, and the integration details that only show
up when something has to physically work.

## Author

**Antonio López** — power electronics and battery systems, 20 years across Spain, China,
Hong Kong and Kazakhstan. Named inventor on a granted battery-management-system patent
(per-cell voltage sensing on the interconnect board; employee invention, assigned, now lapsed).
Previously ROS navigation at a robotics lab in Shenzhen, and technical lead of a lithium
battery division.

## Licence

No licence has been chosen yet, so **all rights are reserved by default**. Open an issue if you
want to use any of it.
