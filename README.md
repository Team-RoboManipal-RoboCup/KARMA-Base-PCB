# Base Power Distribution & Isolated Sensor PCB

A modular 24V power distribution, hierarchical kill-switch, and galvanically isolated sensor interface PCB for autonomous mobile robots, engineered by RoboManipal for the RoboCup SML/@work 2026 competition. The architecture separates high-current motor power routing from sensitive inertial and optical navigation sensors using a continuous physical isolation moat, isolated DC-DC power conversion, and digital bus isolators.

![Base Power Distribution PCB 3D Top View](images/pcb_3d_top.png)

## Menu
- [System Architecture Overview](#system-architecture-overview)
- [Repository Structure](#repository-structure)
- [Power & Kill-Switch Architecture](#power--kill-switch-architecture)
- [Galvanic Isolation Architecture (`GND` vs `ISOGND`)](#galvanic-isolation-architecture-gnd-vs-isognd)
- [Sensor Suite: Roles & Integration](#sensor-suite-roles--integration)
- [Control & Actuation Topology](#control--actuation-topology)
- [PCB Layout, Physical Partitioning & Removed Solder Mask](#pcb-layout-physical-partitioning--removed-solder-mask)
- [Design Considerations](#design-considerations)
- [Summary](#summary)
## System Architecture Overview

The board is partitioned into two electrically distinct domains separated by a continuous copper clearance moat on a 2-layer PCB:

1. **Primary Power & Control Domain (`GND`):** Handles 6S LiPo (`24V_BATTERY`) distribution through compact XT30 connectors, hardware safety kill-switch loops, external buck converter routing (`+12V` and `+5V`), motor driver PWM/direction control, quadrature encoder interfacing, and the host **STM32F411 Blackpill** controller.
2. **Galvanically Isolated Sensor Island (`ISOGND`):** Houses the **7Semi BNO085 9-DOF IMU** and **dual LiteWing optical flow + Time-of-Flight (ToF) modules**, powered by an isolated `5V_ISO` / `3.3V_ISO` supply chain and bridged across the moat exclusively through digital isolators.

![Main Controller and Sensor Schematic](images/schematic_main.png)

## Repository Structure
```text
├── Gerbers/                           # Production Gerber and drill output files
├── Symbols and footprints/            # Custom KiCad symbol and footprint libraries
├── images/                            # PCB 3D renders, layout captures & schematic exports
│   ├── pcb_3d_top.jpg                 # Top 3D render (XT30 connectors, Blackpill, BNO085, JSTs)
│   ├── pcb_3d_bottom.png              # Bottom 3D render (ROBOMANIPAL silkscreen, LDO, exposed copper)
│   ├── pcb_layout_full.png            # Full 2D KiCad PCB layout with silkscreen
│   ├── pcb_copper_zones.png           # 2D copper zone split between GND and ISOGND
│   ├── isolation_moat_closeup.png     # Close-up of ISO7640FMDW, ISO7721D & ISO1540 moat crossing
│   ├── optical_flow_polyfuses.png     # Close-up of LiteWing headers & 0603 PTC polyfuses
│   ├── schematic_main.png             # Sheet 1 schematic export (base_pcb.kicad_sch)
│   ├── schematic_ports.png            # Sheet 2 schematic export (ports.kicad_sch)
│   └── schematic_isolators.png        # Digital isolator schematic block export
├── .gitignore                         # Ignores local KiCad backups, .kicad_prl & .history
├── Gerbers.zip                        # Zipped fabrication package ready for manufacturing
├── README.md                          # Project architecture & documentation
├── base_pcb.kicad_pcb                 # 2-layer PCB layout with GND / ISOGND isolation moat
├── base_pcb.kicad_pro                 # KiCad 10 project file
├── base_pcb.kicad_sch                 # Sheet 1: Sensors, Power, Isolators, MCU & Motor Control
├── ports.kicad_sch                    # Sheet 2: XT30 Power Distribution, Kill Switches & Mounting Holes
└── sch_data.json                      # Schematic netlist / metadata export
```

## Power & Kill-Switch Architecture

High-current distribution and subsystem isolation are structured as a cascaded XT30 power tree with dedicated hardware kill-switch loops so individual robot subsystems can be de-energized independently during testing and competition:

![Power Ports and Kill Switches Schematic](images/schematic_ports.png)

- **Main Battery & Master Kill (`J11` → `J10`):** Raw `24V_BATTERY` enters via XT30 (`J11`) and passes through the `MAIN KILL` loop (`J10`) to energize the primary `+24V` bus (indicated by `D1` via `10 kΩ` `R1`).
- **External Regulation Stages:**
  - **24V → 12V Buck (`J18` / `J22`):** Steps `+24V` down to `+12V` to supply the arm 12V kill loop, auxiliary `12V` port (`J27`), and the primary input of the isolated DC-DC converter (`IB2`).
  - **24V → 5V Buck (`J15` / `J21`):** Fed from the switched `24V_BASE` rail to generate `+5V` (indicated by `D2` via `1 kΩ` `R2`) for quadrature encoders, current sensing, the STM32F411 Blackpill, and auxiliary `5V` port (`J28`).
- **Subsystem Kill Hierarchy:**
  - **Base Kill (`J17`):** Gates `+24V` into `24V_BASE`, isolating the base logic buck and motor kill loop from the main bus.
  - **Base Motor Kill (`J26`):** Gates `24V_BASE` into `24V_BASE_M`, feeding the four base motor XT30 outputs (`J6`, `J7`, `J13`, `J14`).
  - **Jetson Kill (`J24`):** Independently switches `+24V` to `24V_Jetson` (`J9`) for the onboard compute module.
  - **DPDT Arm Kill (`J23` & `J25`):** Simultaneously switches both `+24V` → `24V_ARM` (`J8` Stepper/BLDC power) and `+12V` → `12V_ARM` (`J30` 2-pin arm controller power) from a single dual-pole emergency switch.

## Galvanic Isolation Architecture (`GND` vs `ISOGND`)

To prevent high-$di/dt$ PWM switching currents from the four base motors and arm actuators from coupling into ground references or corrupting IMU and optical flow readings, the sensor domain is fully isolated across a physical PCB clearance slot:

![Galvanic Isolation Moat Close-Up](images/isolation_moat_closeup.png)

### 1. Isolated Power Stage (`+12V` → `5V_ISO` → `3.3V_ISO`)
- **Isolated DC-DC Converter (`IB2` — `B1205S-1W`, SIP-4):** Provides `1500 VDC` galvanic isolation between primary `+12V` (`GND`) and `5V_ISO` (`ISOGND`), filtered with `2.2 µF` (`C1`) at the input and `10 µF` (`C2`) at the output (`D3` power indicator via `1 kΩ` `R3`).
- **Low-Noise Post-Regulation (`U4` — `AMS1117-3.3`):** Steps `5V_ISO` down to a clean `3.3V_ISO` rail (`10 µF` input/output decoupling `C6`, `C10`), suppressing switching ripple from the unregulated `B1205S-1W` output before reaching sensitive analog/MEMS sensor circuitry.

### 2. Digital Bus Isolation (`U1`, `U2`, `U3`)
Only three digital isolator ICs bridge the moat between the STM32F411 (`+3.3V` / `GND`) and the sensor island (`3.3V_ISO` / `ISOGND`):

![SPI and I2C Digital Isolators Schematic](images/schematic_isolators.png)

- **Quad Unidirectional Isolator (`U3` — `ISO7640FMDW`):** Transfers high-speed clock and control signals from the MCU to the sensor island (`CLK`, `CS1`, `CS2`, and `LW_LED`), with `10 kΩ` pull-ups (`R8`, `R9`) on both chip-select lines to keep SPI slaves deselected during MCU reset.
- **Dual Bidirectional Isolator (`U2` — `ISO7721D`):** Handles full-duplex SPI data (`MOSI` forward, `MISO` return) across the barrier.
- **Bidirectional I2C Isolator (`U1` — `ISO1540`):** Splits `SDA` and `SCL` into unidirectional open-drain channels with `2.2 kΩ` pull-up resistors on both the `+3.3V` side (`R6`, `R7`) and `3.3V_ISO` side (`R4`, `R5`).

### 3. Chassis Earthing Partition
- Mounting holes `H5` and `H6` are tied to primary `GND` for chassis bonding, while `H8` (located inside the sensor island) is tied to `ISOGND` and requires nylon standoffs when mounted to a conductive frame so the isolation barrier is not bridged externally.

## Sensor Suite: Roles & Integration

The board fuses complementary inertial, optical, and proprioceptive sensors so the mobile base maintains accurate localization even when wheels slip or floor lighting changes:

![LiteWing Headers and 0603 Polyfuses](images/optical_flow_polyfuses.png)

- **Dual LiteWing Positioning Modules (`J12`/`J16` & `J5`/`J4` — PMW3901 Optical Flow + VL53L1X ToF):**
  - **Why Optical Flow + ToF:** Wheel odometry alone drifts during high-acceleration maneuvers, braking, or lateral wheel scrub. The **PMW3901** measures direct ground-plane displacement ($\Delta X, \Delta Y$) visually, while the co-located **VL53L1X Time-of-Flight (ToF)** laser measures exact sensor-to-floor height ($Z$) to convert raw angular pixel flow into true metric velocity ($v = \omega \cdot h$).
  - **Why Dual Modules:** Running two LiteWing modules at known chassis offsets provides sensor redundancy against low-texture floor patches and allows differential lateral flow to cross-validate chassis yaw rate against the IMU.
  - **How They Interface:** Both modules share a single isolated SPI bus (`CLK`, `MOSI`, `MISO` via `U2`/`U3`) with independent chip-select lines (`CS1`, `CS2`). Their integrated WS2812B LEDs draw power from `5V_ISO` and receive isolated control data via `LW_LED` (`PC13`) to illuminate the floor beneath the chassis in dim lighting.
- **7Semi BNO085 9-DOF IMU (`B2`):**
  - **Why It Is Used:** Combines a 3-axis accelerometer, gyroscope, and magnetometer with an onboard sensor-fusion processor to output drift-stabilized quaternion orientation and heading—anchoring global yaw where optical flow would otherwise accumulate angular error.
  - **How It Interfaces:** Communicates over the isolated bidirectional I2C bus (`ISO_SDA`, `ISO_SCL` via `U1` `ISO1540`) inside the `ISOGND` domain.
- **Proprioceptive Drive Feedback (`+5V` Primary Domain):**
  - **Quadrature Encoders & Current Sensing:** Powered from the regulated `+5V` bus on the primary `GND` domain to track wheel-level velocity and motor phase/bus current draw, providing high-rate wheel odometry and overcurrent diagnostics alongside the isolated inertial and optical navigation suite.

## Control & Actuation Topology

The primary `GND` domain centralizes host compute, low-level motor signaling, and multi-rail actuator power distribution:

- **Host Microcontroller (`STM32F411 Blackpill`):** Coordinates PWM/direction outputs to the four base motor drivers, reads quadrature encoder channels and current-sense feedback on the `+5V` domain, and bridges isolated SPI (`U2`, `U3`) and I2C (`U1`) buses to the sensor island.
- **Four-Wheel Base Drive (`J6`, `J7`, `J13`, `J14`):** Four XT30 power ports fed from the switched `24V_BASE_M` bus supply the mobile base motor drivers, paired with logic-level PWM and direction control lines from the STM32F411.
- **Manipulator & Compute Power Feeds:** Dedicated switched outputs route `24V_ARM` (`J8`) and `12V_ARM` (`J30`) for robotic arm actuators and controllers, `24V_Jetson` (`J9`) for high-level autonomy compute, and auxiliary `+12V` (`J27`) and `+5V` (`J28`) headers for peripheral payloads.

## PCB Layout, Physical Partitioning & Removed Solder Mask

The 2-layer layout (`base_pcb.kicad_pcb`) enforces physical separation between noisy high-current paths and sensitive navigation sensors:

![Full 2D PCB Layout](images/pcb_layout_full.png)

- **Continuous Copper Zone Split (`GND` vs `ISOGND`):** Top and bottom ground pours are partitioned by an uninterrupted clearance moat spanned solely by `IB2`, `U1`, `U2`, and `U3`, preventing motor PWM return currents from circulating beneath the IMU or optical flow headers.

![2D Copper Zone Partition](images/pcb_copper_zones.png)

- **Removed Solder Mask for High-Current Busbars:** Solder mask openings are intentionally removed over high-current `24V` distribution tracks on the bottom layer so solder tinning or copper reinforcement can be applied to increase ampacity and thermal dissipation without enlarging board footprint.

![Bottom 3D Render with Exposed Copper Busbars](images/pcb_3d_bottom.png)

- **Per-Module Overcurrent Protection:** Dedicated `0603` PTC resettable polyfuses protect the dual LiteWing headers against short circuits on the `5V_ISO` LED and sensor rails.

![LiteWing Headers and 0603 PTC Polyfuses](images/optical_flow_polyfuses.png)

## Design Considerations

- **Maintaining the Isolation Barrier During Mounting:** Mounting hole `H8` connects to `ISOGND` inside the sensor island, whereas `H5` and `H6` connect to primary `GND`. Use non-conductive nylon standoffs and hardware on `H8` whenever mounting to a metallic chassis to avoid shorting `GND` to `ISOGND`.
- **Unregulated DC-DC Ripple Filtering:** Because the `B1205S-1W` (`IB2`) is an unregulated isolated converter whose output ripple varies with load, the downstream `AMS1117-3.3` LDO (`U4`) with `10 µF` decoupling (`C6`, `C10`) is essential to keep `3.3V_ISO` clean for the BNO085 and PMW3901 sensors.
- **Reset-Safe Bus States:** `10 kΩ` pull-ups (`R8`, `R9`) on `CS1` and `CS2` prevent SPI bus contention while the STM32F411 pins float during reset or firmware flashing, and symmetric `2.2 kΩ` pull-ups on both sides of `U1` (`ISO1540`) preserve I2C edge rates across the isolation barrier.
- **Incremental Bring-Up:** Verify the `MAIN KILL`, `Base Kill`, `Base Motor Kill`, `Jetson Kill`, and `DPDT Arm Kill` loops and check `+24V`, `+12V`, `+5V`, `5V_ISO`, and `3.3V_ISO` indicator LEDs (`D1`–`D3`) before plugging in the STM32F411 Blackpill, Jetson, or sensor modules.

## Summary

Instead of treating power routing and sensor interfacing as an unstructured wiring harness, this PCB is built as a modular, fault-tolerant backbone designed for safe testing and rapid iteration. Combining a hierarchical XT30 kill-switch tree with a galvanically isolated sensor island, it cleanly separates high-current drivetrain and manipulator loads from sensitive inertial and optical navigation hardware on a single compact board. This makes it easier to bring up and debug individual subsystems independently, preserve clean localization data under heavy actuator transients, and adapt power delivery across evolving payload configurations. Ultimately, the goal of this design is not just to distribute power, but to provide a resilient, competition-ready electrical foundation for RoboManipal at RoboCup SML/@work 2026.
