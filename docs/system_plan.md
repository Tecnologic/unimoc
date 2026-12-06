# System Plan: Manned Cart with Four Wheel Drives

> **Status:** the plan of the cart. Built: the drive firmware (first Jacobi
> boards on the bench), the VDC firmware with the pedal control, the
> board definitions of Jacobi, Zuse and Drais, the Drais schematic. The cart itself is not
> built. The board decisions of the VDC and its periphery are in
> `docs/zuse_plan.md`, section 0; the mechanics in
> `docs/cart_mechanics_plan.md`.

## 1. Goal

A manned cart with up to four direct wheel drives, torque vectoring and
drift assist, and later an electric steering assist. UNIMOC supplies the
wheel drives (and later the steering servo); a central vehicle dynamics
controller (VDC) coordinates them. Standard modules are reused where they
connect to the VDC directly (IMU, steering angle sensor, display).

The mechanics of the first cart (a 1.2 m × 1.0 m kart on a 24 V LiFePO4
pack: frame, suspension, steering, mechanical brake, the drive thresholds
for 24 V and where the nodes sit) are in `docs/cart_mechanics_plan.md`.

## 2. Repositories

| Repository | Role in this plan |
|---|---|
| [Tecnologic/unimoc](https://github.com/Tecnologic/unimoc) (this repository, branch `develop`) | Firmware on Zephyr for all bus nodes: wheel drives, VDC, pedal unit and BMS controller. FOC hot path, observers, settings, vehicle dynamics, `native_sim` simulation, tests. |
| [Tecnologic/unimoc_jacobi](https://github.com/Tecnologic/unimoc_jacobi), [unimoc_zuse](https://github.com/Tecnologic/unimoc_zuse), [unimoc_drais](https://github.com/Tecnologic/unimoc_drais) | KiCad 10 hardware of the wheel drive, the VDC and the pedal unit. Jacobi descends from the 4850 drive ([Tecnologic/hardware_4850](https://github.com/Tecnologic/hardware_4850), an STM32F730 logic board and the power stage of the legacy quad). |
| [Tecnologic/unimoc_old_software, branch `electric_quad`](https://github.com/Tecnologic/unimoc_old_software/tree/electric_quad) | Legacy firmware (ChibiOS, STM32F730) of the 1.6 kW children's quad on the 4850 hardware. Source for proven settings and features to port (section 9); not built any more. |
| [Tecnologic/unimoc_volta](https://github.com/Tecnologic/unimoc_volta) | Volta hardware: BMS controller with brake chopper (section 5.5). Planning only; the plan with swappable packs is in [`docs/design.md`](https://github.com/Tecnologic/unimoc_volta/blob/main/docs/design.md). |
| `lib/cymon` (submodule) | Tracing and monitoring over Cyphal (`docs/cymon_integration_plan.md`); host tool: cymon. |

## 3. System Architecture

```text
   IMU (on board)  Aux port (UART)  Steering angle (PWM)  Display (RS-485, Cyphal/serial)
        \              |                |                 /
         +-------------+----------------+----------------+
         |   Vehicle dynamics controller (VDC): Zuse      |   STM32H7, Zephyr
         |   lights, indicators, E-stop loop sense        |
         +----------------------+-------------------------+
                                |
     ======================= CAN FD (Cyphal/CAN) ========================
        |            |            |            |             |              |
   Drive FL      Drive FR     Drive RL     Drive RR      Pedal unit     BMS controller
   UNIMOC        UNIMOC       UNIMOC       UNIMOC        Drais (drive + (Volta: cells,
   Jacobi        Jacobi       Jacobi       Jacobi        brake pedal,   contactor, brake
                                                         STM32G473)     chopper, H7)

   (later: steering assist as another UNIMOC node)

   USB CAN FD adapter ──► PC tools (pycyphal) on the same bus
   Hard-wired E-stop loop ──► external enable / break input of every power stage
                              (opened by the E-stop buttons only; Zuse senses it)
   12 V aux DC/DC (no MCU) ──► Zuse, display, sensors, lights; drives have their own supply
   Mechanical emergency brake ──► independent of bus and electronics
```

| Node | Hardware | Function |
|---|---|---|
| VDC | Zuse: STM32H7, Zephyr (`docs/zuse_plan.md`) | Driver inputs, vehicle state estimation (IMU, GNSS, wheel speeds, steering angle), torque distribution, torque vectoring, drift assist, lights, display link, logging |
| Wheel drives (2 or 4) | Jacobi: 4850 power stage + new H743 logic | Torque control per wheel (drive and regenerative braking), wheel speed, limp-home mode (section 7) |
| Pedal unit | Drais: small STM32G473CBT6 board (`docs/zuse_plan.md`, section 6) | Publishes drive and brake pedal positions (one three-wire Hall sensor per pedal, range-checked); sends no commands |
| BMS controller | STM32H7 board in the battery (section 5.5) | Cell monitoring, contactor and precharge, state of charge, charge and discharge current limits, brake chopper on the DC link |
| Steering angle sensor | AS5048A on a small passive board at the steering column, PWM cable to the VDC | Steering angle for the vehicle dynamics; no bus node |
| IMU, GNSS | ICM-42688-P on the VDC board; no GNSS for now, a universal port on the VDC takes one later | No bus node |
| Display | Gutenberg: WT32-SC01 Plus (ESP32-S3), Zephyr | Cyphal node on RS-485 to the VDC (Cyphal/serial), not on the CAN bus |
| 12 V supply | A bought DC/DC module, separate (XL7015 at hand; a potted 3 to 5 A vehicle converter proposed for the lights) | Supply of the VDC, the pedal unit, display, sensors and lights; no MCU, no bus node |
| Steering assist | Later: UNIMOC | Out of scope until a steering concept exists |
| EESM excitation | Later: own module (section 5.2.1) | Field current of an EESM drive, commanded by its drive over the bus |
| NUCLEO-H743ZI (`apps/vehicle/boards/nucleo_h743zi.*`) | ST evaluation board | Bench board of the VDC until Zuse exists; not part of the cart |

## 4. Decisions

| Topic | Decision | Reason |
|---|---|---|
| Control structure | One central VDC. If it fails, the drives fall back to the pedal unit (section 7). | The vehicle dynamics need all sensors in one place; a VDC failure must still let the driver brake. |
| Brakes | Mechanical emergency brake; the service brake is regenerative only, through the drives. | Consequences in section 7.1. |
| BMS and brake chopper | **One node, one more application in this repository** (`apps/bms/`): the BMS controller also drives the brake chopper. The chopper reacts to the DC-link voltage locally, without the bus. | Braking energy the battery cannot take (full battery, cold battery, open contactor) goes into the resistor; the BMS knows when that is the case. |
| Steering | Mechanical steering. First rides: steering angle sensor on the VDC only. A steering assist (UNIMOC) follows later with its own plan. | No complete steering concept yet. |
| Protocol | **Cyphal v1.0**, libraries pinned in `west.yml`: libcanard 4.x, Nunavut for DSDL, pycyphal for tools and tests. | All bus nodes are own nodes; publish/subscribe like DDS without a broker; settings already use register names (`unimoc.motor.pole_pairs`). Cyphal v1.1 (cy, libcanard 5) is alpha and wire-compatible with Cyphal/CAN v1.0; revisit after its release. |
| Cart transport | **Cyphal/CAN-FD**, one bus for all nodes, bit rates in section 6.3. | Mature in Zephyr (STM32 FDCAN driver) and in Cyphal (libcanard), robust next to the drives, priority arbitration, cheap transceivers, enough bandwidth (section 6.3). Section 6.5 compares it with SPE. |
| Message size | Every message fits in **one CAN FD frame** (at most 63 bytes payload). | No multi-frame transfers in the control loop; a later move to UDP or SPE only swaps the transport. |
| Single Pair Ethernet | Later option, not in the first cart (section 6.5). | The Zephyr drivers and the Cyphal/UDP library are young. |
| Simulation and PC transport | Cyphal/CAN-FD as well: `native_sim` on SocketCAN `vcan` or slcan pseudo terminals, PC tools on a USB CAN FD adapter (section 6.4). | One transport everywhere; the simulation tests the transport of the cart. |
| Drive MCU | **STM32H743VIT6** on Jacobi (`docs/jacobi_plan.md`). | Three ADCs for simultaneous phase currents, FDCAN, TIM1/TIM8, 2 MB dual-bank flash for the firmware update, headroom for the control step on every sample. The 512 KB STM32G4 parts were not available, and 128 KB does not hold the drive firmware. |
| VDC firmware | **In this repository**, as a second Zephyr application (`apps/vehicle/`) with a portable `lib/vehicle/`. The MCU is an STM32H7 (section 5.3, board Zuse); a Raspberry Pi or an ESP32-P4 are out, they do not run this repository's Zephyr build. | One toolchain, one CI, shared libraries and DSDL, the whole cart in the simulation. |
| Cyphal/serial | A lean own transport in `lib/cyphal` (single-frame transfers, COBS, CRC-32C) for the display on RS-485 (`docs/zuse_plan.md` section 4.2). | No maintained C implementation (libserard); the display (ESP32-S3) has no CAN FD. |
| USB | Firmware update (DFU) recovery only. No console, no shell: the bench log is on RTT and goes out as `uavcan.diagnostic.Record`. | One operating interface; USB stays the recovery path. |
| Settings | Cyphal registers on the existing `SettingsStore` (`docs/settings_plan.md`). | Already designed that way. |
| Excitation and brake chopper | Not on the drive: Jacobi has three phases only. The EESM excitation is a separate module on the bus, the brake chopper sits in the BMS (section 5.2.1). | Keeps the logic board and the power board connector simple. Without a local chopper a PMSM keeps charging the DC link through the body diodes after a trip (section 7.1), so the BMS chopper must hold the DC link. |
| Firmware update | Over Cyphal: `BEGIN_SOFTWARE_UPDATE`, the image read with `uavcan.file.Read` into slot 1 of **MCUboot** (swap using move, ECDSA P-256, downgrade prevention, test swap with self-confirmation after 10 s on the bus); an image carries a UNIMOC header (magic, version, size, board name, CRC32), checked before the swap. The pedal unit (128 KB) stages the image in RAM instead (`docs/zuse_plan.md`, section 6.2). USB DFU as recovery. Workflow: `docs/zephyr_workflow.md`, "Bootloader and firmware update". | Update all nodes over the bus without opening the cart. |

## 5. Hardware Plan

### 5.0 Hardware names

Every hardware gets the name of a pioneer of electric drives or computing.
The Zephyr board is `unimoc_<name>` in `boards/unimoc/<name>/`,
the Cyphal node name `org.unimoc.<name>`; later board revisions use Zephyr
board revisions (`unimoc_jacobi@B`). The ratings stay in the board's
documentation, not in the name. A role that runs on the board of another
name gets its own name too (Gramme: the pedal generator on a Jacobi); it is
a role on the bus, not a board. Jacobi is laid out, Zuse and
Drais are in design, the others are proposals.

| Name | Hardware | After |
|---|---|---|
| **Jacobi** | 36 V / 45 A drive (100 A peak phase current, 60 V FETs; Tecnologic/unimoc_jacobi), section 5.2 | Moritz Hermann Jacobi, first practical electric motor (1834), electric boat on the Neva (1838) |
| Barlow | small drive (steering, pedal generator) | Peter Barlow, Barlow's wheel (1822) |
| Dolivo | high-power drive | Michail Dolivo-Dobrowolsky, three-phase motor and system (1889) |
| **Zuse** | VDC (`docs/zuse_plan.md`) | Konrad Zuse, first working programmable computer |
| **Drais** | pedal unit (`docs/zuse_plan.md`) | Karl Drais, Laufmaschine (1817) |
| Gramme | pedal generator: a Jacobi (later Barlow) run as a generator by the VDC, no board or firmware of its own (section 7.2.3) | Zénobe Gramme, the first practical dynamo (1871); at Vienna in 1873 one Gramme machine drove another as a motor |
| Mercator | steering | Gerardus Mercator, the map everyone navigates by |
| Gutenberg | display (WT32-SC01 Plus) | Johannes Gutenberg |
| Volta | BMS controller with brake chopper (Tecnologic/unimoc_volta, planning; section 5.5) | Alessandro Volta, the voltaic pile (1800) |
| Otto | throttle | Nikolaus Otto |

### 5.1 One MCU family

Every board with a hot path, and the VDC, is STM32H7 based (one platform,
`hardware/zephyr_stm32h7`, one timing baseline). Small nodes without a hot
path may use the STM32G473CBT6 (the pedal unit, `docs/zuse_plan.md`
section 6).

### 5.2 Jacobi: the wheel drive (STM32H743VIT6)

The 36 V / 45 A drive with its own logic and power board
([Tecnologic/unimoc_jacobi](https://github.com/Tecnologic/unimoc_jacobi);
the firmware side in `docs/jacobi_plan.md`): TIM1 for the phases with
the break input, one phase current per ADC for simultaneous sampling with
INA240A1 inline amplifiers, phase voltage taps, FDCAN1 with a TCAN334, USB,
SWD, Hall and temperature inputs, settings in the MCU flash. The board
differences (pins, ADC channels, timer, dead time, sample times, limits)
live in the devicetree (`boards/unimoc/jacobi/`, node `foc0`). Three phases
only: no excitation or chopper output (section 5.2.1).

#### 5.2.1 Excitation module and brake chopper

The EESM field winding is fed by a separate excitation module on the bus;
the brake chopper of the cart sits in the BMS controller (section 5.5).

The link between the drive and the excitation module:

- **The field current loop runs in the module** (`ExcitationController`,
  `ExcitationObserver`). The drive publishes a field current command
  (`unimoc.excitation.Command.0.1`: field current, enable) and subscribes
  the module's status (`unimoc.excitation.Status.0.1`: measured field
  current, field voltage, fault). `native_sim` runs a simulated module.
- **The drive decides the field current** from its operating point (the
  rated field current, reduced in field weakening, within
  `unimoc.excitation.i_f_min`/`i_f_max`); an excitation setpoint on the bus
  overrides it while fresh, like the other setpoints.

Requirements of the module, to settle in its schematic (nothing is designed
yet):

- **Bridge:** a half or asymmetric H bridge on the DC link, gate drivers as
  on Jacobi where the rating fits, a break input on the E-stop loop.
- **Measurement:** the field current and the DC-link voltage.
- **Ratings:** field current and field voltage of the intended EESM.
- **Field decay:** with the field current at zero the EESM has no back-EMF,
  so a trip cannot charge the DC link once the field has decayed. A half
  bridge only freewheels the field current, which decays slowly; whether a
  faster de-excitation (asymmetric H bridge, a freewheeling resistor) is
  needed depends on the field time constant. Not checked against a real
  machine.

### 5.3 VDC

The VDC has no zero-latency hot path: a 250 to 500 Hz control loop, sensor
drivers, the display link and logging. Its firmware is `apps/vehicle/` with the
portable `lib/vehicle/`; its board is Zuse (STM32H743VIT6,
`docs/zuse_plan.md`); until then it runs on `native_sim` and the
NUCLEO-H743ZI (`hardware/vdc_platform.hpp`, a `vdc_platform.cpp` per
platform).

What it does today ([`vdc_reference.md`](vdc_reference.md)):

- Node-ID 1 from the build, registers in RAM.
- The readiness of each wheel drive on 1024 + its node-ID.
- The drive status of each wheel collected (`vehicle::DriveMonitor`): a
  wheel is available while its status is fresh, the drive engaged, without
  a trip and not in limp-home.
- The torque request from the pedal state and the gear
  (`vehicle::PedalMap`): brake first, reverse, neutral and three forward
  gears with a speed limit and a speed ramp each, the higher gears only
  with the volatile release from the display or a phone, regenerative
  braking above the speed limit, gentle braking on a lost pedal state.
- The gear buttons R, N, 1, 2, 3 with lamps (`vehicle::GearButtons`).
- The wheel command at 250 Hz (`vehicle::SplitTorque()`): a front share,
  the same torque on both wheels of an axle within the smaller torque
  window, the rest to the other axle; an unavailable wheel takes its axle
  out (section 7, "one drive lost": the variant without a yaw moment).

Open: the lights, the E-stop sense and the display link of Zuse; the fault display of a lost drive, the battery
status, stored registers, the control loop in a thread of its own, the
vehicle model and the multi-node simulation (`TODO.md`).

### 5.4 Pedal unit

Drais (`docs/zuse_plan.md` section 6):

- Small board with an **STM32G473CBT6** (128 KB flash, 128 KB SRAM;
  `docs/zuse_plan.md` section 6.3) and a CAN FD transceiver. An exception to section 5.1 for a node
  without a hot path: a board definition and Zephyr's own drivers, no
  hot-path platform.
- Pedals: two bought three-wire Hall pedals (5 V, about 1 V released to
  4.6 V pressed), **one channel per pedal**; instead of the two-channel
  plausibility a range check (open wire, short), a check of the sensor
  supply and "both pressed counts as brake".
- Firmware in this repository (planned application). Firmware update over
  Cyphal without a bootloader of our own: the image is staged in SRAM,
  checked, then copied into flash by a routine in RAM (proposal,
  `docs/zuse_plan.md` section 6.2); USB DFU of the ROM bootloader is the
  first flash and the recovery.
- Limp-home on the pedal state stays (section 7).

### 5.5 BMS controller with brake chopper

The hardware is **Volta**, planned in
[Tecnologic/unimoc_volta](https://github.com/Tecnologic/unimoc_volta)
([`docs/design.md`](https://github.com/Tecnologic/unimoc_volta/blob/main/docs/design.md)):
board `boards/unimoc/volta/` (`unimoc_volta`), Cyphal node `org.unimoc.volta`.
Decided there (2026-11-29): the cart stays in the **24 V class** (8S
LiFePO4, `docs/cart_mechanics_plan.md`); Volta takes **swappable packs**, the
LiFePO4 block for electric driving or a 6S LiPo as a light buffer for the
pedal generator, each with its own profile chosen by pack identification
(connector, coding pin, cell count), never by the pack voltage.

- **Board:** STM32H7 with a CAN FD transceiver, a cell monitoring front end
  (part to choose), current measurement in the battery path, contactor and
  precharge drivers, and a brake chopper switch (MOSFET or half bridge) with
  a resistor on the DC link. The drives have no chopper of their own
  (section 5.2.1), so the BMS chopper is required; an EESM drive also relies
  on the de-excitation by its excitation module.
- **Firmware:** `apps/bms/` in this repository, with a portable
  `lib/battery/` (state of charge, current limits from cell voltage and
  temperature, chopper control) and ztest suites in `tests/lib/battery/`.
- **Brake chopper control:**
  - The chopper switches on the DC-link voltage measured on the BMS board,
    not on a bus message, so it also works without the VDC and the bus.
  - First stage in hardware: an H7 comparator (COMP) with a DAC threshold
    drives the chopper timer directly (hysteresis or PWM without the CPU).
    The firmware sets the thresholds and monitors the resistor temperature
    and energy. Whether this fits the H7 comparator and timer routing is to
    be checked in the schematic.
  - The chopper is the backstop: the drives limit the regenerative torque to
    the charge limit the BMS publishes, so the chopper only takes what the
    battery cannot (section 7.1).
  - Software in the chopper path follows the same rules as the hot path if
    it runs in an interrupt: no kernel calls, no logging, no locks.
- **Resistor:** sized from the cart mass, the top speed and the longest
  braking (open, section 12); an overtemperature limit protects it.
- **Contactor:** the BMS announces an opening in advance where it can
  (overcurrent and cell faults may need an immediate opening); the drives
  then ramp the regenerative torque down and the chopper holds the DC link.

## 6. Network

### 6.1 Bus

- One CAN FD bus through the cart: VDC, two or four drives, pedal unit, later
  the steering; a USB CAN FD adapter for the PC. Line topology, short stubs,
  120 Ω termination at both ends (split termination).
- Node IDs are static (settings register per node), no plug-and-play
  allocation at runtime, so the cart starts without an allocator node.

### 6.2 Messages

The DSDL namespace is `dsdl/unimoc/` (port-IDs as registers with defaults
in `lib/cyphal/cyphal_interface.hpp`); the cart messages are in
`dsdl/unimoc/cart/`. The drive subscribes the wheel command, the pedal
state and the battery status and publishes the drive status
([`drive_reference.md`](drive_reference.md), "Cart wheel drive"); the VDC
(section 5.3) publishes the wheel command and subscribes the drive status
and the pedal state; the pedal unit and the BMS do not exist yet. Every message fits in one CAN FD frame; a
ztest in `unimoc.lib.cyphal` checks it for every type of the namespace.

| Message | Type | From → to | Rate | Payload | Content |
|---|---|---|---|---|---|
| Wheel command | `unimoc.cart.WheelCommand.0.1` | VDC → drives | 250 to 500 Hz | 8 bytes | Torque per wheel (front left, front right, rear left, rear right) in the forward direction of the cart, negative brakes; one message for all wheels, applied on reception |
| Drive status | `unimoc.cart.DriveStatus.0.3` | each drive → VDC | same | 18 bytes | Wheel index, wheel speed, torque estimate, drive and brake torque limits, DC-link voltage and current, temperatures, power stage state, engaged, limp-home, regen derated, trips, thermally derated (0.2), undervoltage derated (0.3) |
| Pedal state | `unimoc.cart.PedalState.0.1` | pedal unit → VDC and drives | same | 9 bytes | Drive and brake pedal travel 0 to 1, both channels, plausibility flags |
| Battery status | `unimoc.cart.BatteryStatus.0.1` | BMS → VDC and drives | 50 to 100 Hz | 15 bytes | Pack voltage and current, state of charge, charge and discharge current limits, cell temperature, contactor state (with the announced opening), chopper state and temperature |
| Heartbeat | all | 1 Hz (standard) | Health, mode |
| Registers, GetInfo, file update | VDC/PC ↔ all | on demand, low priority | Settings, version, firmware update |
| Diagnostics | all | event, low priority | `uavcan.diagnostic.Record` instead of the USB log |

The wheel command gets the highest Cyphal priority, then the pedal state and
the drive status; services, file transfers and diagnostics run at low
priority and cannot delay the control loop.

Design of the cart messages:

- **`float16` values** in SI base units (N m, rad/s, V, A, K; pedal travel
  and state of charge as ratios), NaN for a value a node does not measure.
  `float16` keeps the frames short; its 11 significant bits (0.05 % of the
  value) are finer than the measurements. The drive-internal
  `unimoc.drive.Telemetry` stays `float32`.
- **Directions in the cart frame:** positive torque and speed drive the cart
  forward. Each drive maps them to its own rotor direction (a settings
  register of the drive, with the wheel index; defined with the drive side).
- **Arming stays with `reg.udral.service.common.Readiness`**; the wheel
  command carries no mode. Each drive has its own readiness subject, 1024 +
  node-ID by default, so the VDC arms the drives one by one.
  Limp-home is decided by each drive (section 7) and reported in the drive
  status.
- **`@extent 63 * 8`** instead of `@sealed`: a later minor version can add
  fields within the one frame and older receivers still accept it.
- **Own types instead of the UDRAL battery service** (`reg.udral.service.battery`):
  it spreads the state over several subjects and carries more than the
  drives need; one battery status frame is enough for the cart.
- Port-IDs are registers (`uavcan.sub.*.id`, `uavcan.pub.*.id`) as for the
  existing types; they are defined with the node that uses a message.
- Field names do not start with `is` or `to` followed by a lowercase letter:
  C reserves them and Nunavut escapes them with a leading `_` (hence
  `wheel_torque` and `estimated_torque`).

### 6.3 Bit rates and bus load (estimate, to verify by measurement)

One extended CAN FD frame with a 16-byte payload takes about 100 µs at
1 Mbit/s arbitration and 4 Mbit/s data (about 150 µs at 2 Mbit/s data),
including stuff bits and the inter-frame space. Six frames per cycle (one
command, four drive status, pedal; the later steering adds one). The battery
status at 50 to 100 Hz adds less than 1 % and is not in the table:

| Cycle rate | 1 / 4 Mbit/s | 1 / 2 Mbit/s | Classic CAN 1 Mbit/s (for comparison) |
|---|---|---|---|
| 250 Hz | about 15 % | about 25 % | about 30 % |
| 500 Hz | about 30 % | about 45 % (tight) | about 60 % (too high) |

- Start with 1 Mbit/s arbitration and 4 Mbit/s data on the cart (the TCAN334
  and the STM32H7 FDCAN support it; transmitter delay compensation on), and
  2 Mbit/s data as the fallback if the signal quality on the cart harness is
  not good enough.
- 250 Hz for the vehicle dynamics loop as the start; 500 Hz if the
  measurements in phase C2 leave room. Keep the bus load below about 50 %.
- Status messages may run at a lower rate than the command if the load is
  tight.

### 6.4 Simulation and PC tools

- **Single-process tests** (`tests/sim/`): no network, virtual time.
- **Multi-node simulation:** one `native_sim` process per node on a SocketCAN
  `vcan` interface (CAN FD MTU), pycyphal on the same interface
  (`scripts/sim_cluster.sh`); a coordinator in one process is planned
  (`docs/software_in_loop_plan.md`).
- **Without `vcan`:** the simulation offers slcan (Lawicel) on four pseudo
  terminals that form one classic CAN bus; pycyphal and yakut use them with
  their python-can slcan media.
- **Cart:** pycyphal on a USB CAN FD adapter (SocketCAN on Linux).

### 6.5 Single Pair Ethernet (10BASE-T1S), a later option

CAN FD is the bus of the cart: a mature STM32 FDCAN driver in Zephyr,
libcanard, priority arbitration with bus-off for a faulty node, decades of
experience next to power stages, cheap transceivers. 10BASE-T1S gives
10 Mbit/s and frames up to about 1400 bytes, but its Zephyr drivers and the
Cyphal/UDP library are young, and PLCA depends on a coordinator node.

SPE becomes interesting when the cart needs more bandwidth (camera, lidar,
a Linux display node). Because every message fits in one CAN FD frame and
the application sits behind `lib/cyphal`'s `Transport`, the change is a
transport swap plus hardware; a CAN-to-Ethernet gateway can also add such a
node without changing the drives.

## 7. Fault Reactions

The pedal unit only publishes measurements. Each drive decides on its own:

| Situation | Reaction |
|---|---|
| VDC alive | Drives follow the VDC torque (drive and regenerative braking). |
| VDC times out (for example three missed cycles) | Drives: limp-home mode, torque from the pedals, brake pedal has priority, the same torque on all wheels, reduced limit, no torque vectoring, ramped. |
| VDC comes back | Back to normal only at standstill. |
| Pedal unit lost, VDC alive | VDC ramps the drive torque to zero and brakes gently by regeneration. |
| VDC and pedal unit lost | Each drive brakes its wheel to standstill with a moderate regenerative torque, as far as the DC-link voltage and the charge limit allow; the mechanical emergency brake covers the rest. |
| One drive lost | VDC removes the opposite wheel of the axle too (or redistributes the torque without a yaw moment), limits the speed, shows the fault. |
| Drive in bus-off | The drive treats it like a VDC and pedal timeout: it brakes to standstill; it tries to rejoin the bus. |
| Steering angle sensor lost | VDC switches off torque vectoring and drift assist, equal torque distribution. |
| BMS lost (timeout) | Drives fall back to a conservative regenerative limit stored in their settings; VDC limits the speed and shows the fault. The chopper keeps working locally. |
| BMS opens the contactor | Drives ramp the regenerative torque to zero; the chopper holds the DC link; the VDC shows the fault and the driver uses the mechanical brake. |
| Chopper overtemperature | BMS lowers the published charge limit; drives brake less, the mechanical brake covers the rest. |
| Battery empty (contactor closed, low state of charge) | BMS lowers the discharge limit, each drive also derates its drive current on the DC-link voltage (section 7.2); regenerative braking stays at full strength and charges the battery; VDC limits the speed and shows it. |
| No battery (contactor open, pack removed or dead) with the pedal generator | Generator holds the DC link, drives take only what it delivers (undervoltage derating), no regenerative braking, mechanical brake only (section 7.2). |
| No battery without the pedal generator | No DC link, nothing runs; the mechanical brake stops the cart. |
| E-stop | Hard-wired to the external enable and break input of every power stage; independent of the bus. The mechanical brake stops the cart. |

The fallback logic runs in a Zephyr thread of the drive, never in the hot
path (`AGENTS.md`, zero-latency rules).

Implemented in the drive (`src/drive/cart_control.*`, tested in the
simulation, not on hardware):

- **VDC timeout:** limp-home after `unimoc.cart.timeout` without a wheel
  command, while the pedal state is fresh. Each drive applies the pedal
  torque to its own wheel (the same torque on all wheels when all drives
  have the same `unimoc.cart.limp_home_torque`). The readiness timeout waits
  during limp-home, so the drive stays engaged without the VDC; the cart
  timeout must not exceed the command timeout (settings validation).
- **VDC comes back:** a fresh wheel command takes over again only at
  standstill (`unimoc.cart.standstill_speed`).
- **VDC and pedal unit lost:** the drive brakes the cart to standstill with
  `unimoc.cart.stop_torque`, against the motion and fading out below the
  standstill speed; its regen derating towards the overvoltage trip and the
  charge limit cut the torque where the DC link cannot take the energy.
  The readiness timeout waits until the cart stands and the torque is zero,
  then disengages the drive. A stop torque of 0 lets the cart coast.
- **Bus-off:** every cart input counts as lost at once (the drive brakes to
  standstill, no limp-home on old pedal states). The controller rejoins the bus
  by itself (no `CONFIG_CAN_MANUAL_RECOVERY_MODE`); the drive counts it in
  `unimoc.can.bus_off_count` and logs the return.
- **BMS lost:** the battery limits of the settings apply again; the BMS
  limits are scaled by `unimoc.cart.battery_share` for the drives of one
  battery. With the contactor open or precharging the drive takes no
  battery current; an announced opening (`CONTACTOR_OPENING`) keeps the
  published limits, which the BMS ramps down itself.
- Open: the VDC reaction to a lost drive beyond the torque split (speed
  limit, fault display), and the limp-home with a direction selector (the
  drive pedal only drives forward).

### 7.1 Consequences of pure regenerative braking

- **Bus or VDC failure:** the brake pedal must keep working through the
  limp-home path (pedal unit → drives directly). That path becomes a safety
  function, not a comfort feature.
- **Full battery or opened contactor:** the battery cannot take the braking
  current (the Jacobi profile allows only 20 A charge). The drives limit the
  regenerative torque to the charge limit the BMS publishes; the brake
  chopper of the BMS takes what is left (section 5.5); the mechanical brake
  covers the rest.
- **DC-link overvoltage:** with the battery disconnected during braking the
  DC link rises fast; Jacobi carries 60 V FETs (NCEP6080AG). The chopper
  limits the voltage, and each drive has its own overvoltage limit: a
  regenerative derating and a hard trip per sample, per board from the
  devicetree (45 V / 48 V on Jacobi; to verify on the bench with the
  chopper disconnected). The trip switches all transistors off, so at high speed the motor still
  charges the DC link through the body diodes; accepted as a known risk on
  Jacobi. The brake chopper of the BMS (section 5.5) and, with an EESM, the
  de-excitation by the excitation module mitigate it, section
  5.2.1.
- **Low speed and standstill:** regeneration fades near zero speed and
  cannot hold the cart; holding torque at standstill costs battery energy.
  Parking needs the mechanical brake (or a parking brake).
- **Power stage off (fault, E-stop):** no electric braking at all; the
  mechanical emergency brake must stop the cart from top speed on its own.

### 7.2 Empty battery, no battery and the pedal generator

Proposal, nothing of it is built. It covers three cases that
look alike on the DC link but need different reactions:

| Case | What the battery can do | DC link |
|---|---|---|
| **Empty battery** | Contactor closed, low state of charge. Gives little power, sags under load, takes charge current at full rate. | Stiff, low (about 30 to 33 V on 3 × 12 V lead-acid or 10S Li-ion), sags with the load. |
| **No battery** | Contactor open (BMS deep-discharge cut-off, fault), pack removed or failed open. Takes and gives nothing. | Only the bulk capacitors of the drives (a few hundred µF): at 200 W they hold the voltage for milliseconds. |
| **BMS lost** | Unknown; the battery itself is fine (existing case, section 7). | Stiff. |

An empty battery is the good case for braking: it takes regenerative
current better than a full one. A missing battery is the bad case: no
buffer and no sink.

#### 7.2.1 Undervoltage derating in the drive

Implemented 2026-11-29 (`DcLinkLimit::WithUndervoltageDerating()`, the
outer loop with a 5 ms filter, registers
`unimoc.drive.battery.drive_derate_voltage` and `.cutoff_voltage`,
factory 24 / 22 V for the 24 V cart), tested in the simulation, not on
hardware; the flag is in `unimoc.cart.DriveStatus.0.3`.

The drive gets the mirror image of the regenerative derating of
`DcLinkLimit` (`lib/motor_control/src/dc_link_limit.hpp`): the **drive
(discharge) current** falls linearly from its full value at
`unimoc.drive.battery.drive_derate_voltage` to zero at
`unimoc.drive.battery.cutoff_voltage`. The charge current is not derated
at low voltage, so braking and the pedal generator keep charging an empty
battery.

- **Local, every control cycle, in every mode** (VDC, limp-home,
  accelerator), like the overvoltage derating. It does not need the
  bus, the VDC or the BMS, so it also holds the DC link while those nodes
  boot or are lost.
- **Values depend on the battery, not on the board:** settings registers
  with factory values for the 36 V cart (to check on the real pack; the
  cart moves to a 24 V pack, so they have to be scaled):
  derate from 33 V, zero at 30 V. That is about 1.83 to 1.67 V per cell on
  18 lead-acid cells under load, and 3.3 to 3.0 V per cell on 10S Li-ion.
  The cut-off must stay above the voltage at which the logic and the gate
  supply drop out (about 13 V on Jacobi: LM5008 in dropout, `PWM_EN` needs
  12 V).
- **Stable against the internal resistance:** the derating is a droop. With
  the battery resistance R and the summed drive current limit I of all
  drives on the pack, the loop gain is R × I / (derate band); it must stay
  below 1, so the band must be wider than R × I (0.05 Ω × 45 A ≈ 2.3 V, hence
  3 V). The DC-link reading is low-pass filtered (a few ms) for this limit
  only; the overvoltage check keeps the raw value.
- **Sag is not empty:** a cold or high-resistance battery sags at high
  current and gets derated as well. That is wanted, it protects the cells;
  the state of charge comes from the BMS, not from the drive.
- **Status:** the drive status has an `undervoltage_derated` flag next to
  `regen_derated` (`unimoc.cart.DriveStatus.0.3`).
- **Without a BMS** (the 3 × 12 V lead-acid cart today) this derating is the
  only deep-discharge protection besides the key switch.

#### 7.2.2 Empty battery

- **BMS:** lowers `discharge_current_limit` with the state of charge and the
  cell voltage under load; at the cell cut-off it publishes 0 but keeps the
  contactor closed, so braking and the pedal generator can still charge.
  It opens the contactor (announced, `CONTACTOR_OPENING`) only at the hard
  deep-discharge limit, because the logic of the cart keeps drawing about
  10 to 15 W. From then on it is the "no battery" case.
- **Drives:** take the smaller of the BMS limit (times
  `unimoc.cart.battery_share`) and the undervoltage derating. Limp-home works
  as before: the brake pedal brakes at the full charge limit, the drive
  pedal gets what the battery still gives.
- **VDC:** shows the state of charge, lowers the speed limit and the torque
  request with the discharge limit, and adds the power of the pedal
  generator to the budget (7.2.4).
- **Pedal generator:** charges the battery with what the rider delivers
  (7.2.3); the drives may take that power on top of the discharge limit.

#### 7.2.3 Pedal generator (Gramme)

A Jacobi (later Barlow) with a hoverboard motor behind a gearbox on the
pedals. It is a plain drive on the bus, with the firmware of every other
drive: the VDC (Zuse) runs it as a generator, as it runs the wheel drives
as motors. The generator logic sits in the vehicle (`apps/vehicle/`), the
protections that must hold without the bus stay in the drive. The same
split makes an e-bike: a chainless bicycle is a vehicle with a generator
drive at the cranks, one wheel drive at the hub and the VDC between them,
no role and no build variant ([`vdc_reference.md`](vdc_reference.md),
"Pedal generator and e-bike").

- **Self-start:** with no battery the switched-off bridge rectifies the
  back-EMF through the body diodes. From about 10 V on the DC link the
  logic boards boot, from about 13 V the drives can be enabled. Gear the
  pedals so the highest cadence of a rider stays below about 45 V
  (hoverboard motor about 36 V line-to-line peak at 350 rpm, so about 4 to
  5:1 for 60 to 90 rpm); firmware cannot stop the body diodes.
- **Engage by the VDC:** the VDC engages the generator through its
  readiness with the wheel drives and commands its braking torque on its
  torque setpoint subject (subject 114); the wheel command stays for the
  wheels. Until the VDC is up the generator stays disengaged and the body
  diodes charge the DC link.
- **Braking torque = the smaller of** the rider law of the VDC (a pedal
  resistance: torque proportional to the generator speed, so the pedal
  power rises with the square of the cadence) and the **DC-link limit of
  the drive**: its
  regenerative derating (`unimoc.drive.battery.regen_derate_voltage` and
  `trip_voltage`, `DcLinkLimit`) set above the derate band of 7.2.1
  (proposal 38 V) acts as the voltage loop, every control cycle and
  without the bus. With a battery connected the limit is not reached and
  the rider law sets the power, so it charges the battery. Without a
  battery the limit sets the torque and the pedal resistance follows the
  load of the cart. No mode switch is needed.
- **Overvoltage:** above the setpoint plus a margin (proposal 42 V) the
  drive shorts the motor through the low-side switches (zero vector)
  instead of tripping, a drive setting; a trip would leave the body diodes
  charging the DC link. The short-circuit current of the motor (ψ / L) must
  stay below the phase current limit; to check on the motor.
- **Exception to "contactor open, no battery current":** the generator keeps
  feeding the DC link with the contactor open, limited by its DC-link
  limit (its battery share of the BMS limits does not apply to charging
  with the contactor open).
- **Status:** the drive status of the generator (`unimoc.cart.DriveStatus`:
  speed, torque estimate, DC-link voltage and current, `regen_derated`
  while the DC-link limit cuts its torque). The VDC measures the pedal
  power from it (torque estimate times speed) and adds a share of it to the
  torque request of the wheels (the assist); it is to set "no battery"
  while the generator is derated by its DC-link limit or the BMS reports
  the contactor open.
- **Coaster brake:** pedaled backward, the VDC holds the cranks with a high
  pedal resistance and brakes the wheels with the holding torque, like the
  brake pedal (`docs/vdc_reference.md`, "Coaster brake"). Backward
  pedaling never adds assist.
- **Exchangeable inserts:** in the cart the pedal unit (Drais) and the
  generator sit on the same pedal slides and replace each other. With
  pedal control the VDC takes the one that reports as the rider input and
  changes it only at standstill; with the generator alone the assist is
  the throttle and the coaster brake the brake. The generator insert
  carries a mechanical brake as well (no electric brake without a
  battery, 7.2.4).

#### 7.2.4 No battery

- **Wheel drives:** while the VDC sees "no battery" (7.2.3) it publishes
  the battery status in place of the missing BMS (proposal: the same
  `unimoc.cart.BatteryStatus`, contactor closed, charge limit 0, the
  discharge limit from the power budget), so the charge limit of the drives
  is 0 (there is no sink; the generator cannot motor) and their drive
  current is limited by the undervoltage derating of 7.2.1 and the budget.
  The generator's setpoint (38 V) sits above the derate band (33 to 30 V),
  so the drives take full power while the generator keeps up and fade to
  zero before the logic drops out. Without that status the existing rule
  stays: contactor open, no battery current.
- **Braking:** mechanical only. Should a drive brake anyway (no VDC), the
  overvoltage derating (45 to 48 V on Jacobi) bounds it; with the small bulk capacitance the DC link rises by about 20 V per
  ms at 10 A, so this is a last line, not a brake.
- **VDC:** the power budget is the pedal power of the generator's drive
  status minus a margin, split over the wheels as the torque split does today;
  regenerative braking off, speed limit low, "no battery" on the display.
  The VDC smooths the use of the power; the drives' local derating holds
  the DC link. The VDC is too slow for that itself (250 Hz wheel command
  plus bus latency against milliseconds of capacitor buffer) and boots
  last.
- **Supplies:** the VDC, the pedal unit and the display need a supply from
  the DC link that starts at about 10 V: the 12 V aux net, fed from the pack
  and the DC link through a diode OR (`docs/zuse_plan.md`, section 3).
- **Hardware:** a larger bulk capacitor on the shared DC link (a few mF) and
  a clamp or chopper that works without the BMS, since the BMS and its
  chopper are usually gone with the battery.
- **Power:** 200 W at the pedals gives about 120 to 140 W at the wheels after
  gearbox, generator, inverters, wheel motors and about 10 to 15 W of
  logic: walking to jogging pace on the flat.

#### 7.2.5 Who does what

| Item | Where | Why |
|---|---|---|
| Undervoltage derating of the drive current | Each drive (`DcLinkLimit`) | Milliseconds; must work without bus, VDC and BMS |
| DC-link limit (regenerative derating) and short-circuit clamp of the generator | Generator drive (Gramme) | Same, and it must hold before the VDC is up |
| Rider law, engagement and assist of the generator | VDC (`lib/vehicle/`) | The pedal feel and the assist are vehicle logic |
| Charge limit 0 without battery | Drives, from the battery status the VDC publishes without a BMS | The drives take their limits from one status |
| Detect empty and no battery, power budget, speed limit, display | VDC (`lib/vehicle/`) | System state, not time-critical |
| Discharge limit over state of charge, contactor kept closed when empty | BMS | Knows the cells |
| Bulk capacitance, clamp without BMS, gearing for at most 45 V | Hardware | Firmware cannot stop the body diodes |

#### 7.2.6 Hardware: no change on Jacobi

Checked against the Jacobi schematic. Everything of 7.2 runs
on the existing board; the additions sit outside it:

- **Logic from the DC link:** the LM5008 is fed from `+BATT` of the power
  board (J103 pin 1 → `+BATT_LOGIC` → J501), not from a separate battery
  input, so the generator powers the logic of every drive through the
  shared DC link. Its operating range starts at 6 V (9.5 V recommended).
- **Generator:** the low-side short of the clamp, the current in the short
  (phase shunts, ±160 A) and a flying start on a turning motor (phase
  voltage sense Va/Vb/Vc, Hall input) are all on the board.
- **Undervoltage derating:** the Vdc divider reads up to 73.8 V with 16 bits;
  enough resolution at 30 V.
- **Bulk capacitance:** 6 × 56 µF + 3 × 10 µF ≈ 370 µF per power board, about
  1.8 mF for four wheel drives and the generator: 0.3 J between 38 V and
  33 V, 1.6 ms at 200 W. Enough for the local derating (a control cycle is
  62.5 µs); more capacitance goes on the shared DC link outside the
  drives, if the bench asks for it.
- **Outside Jacobi:** the clamp or chopper without the BMS (fits the
  separate excitation and chopper module of section 5.2.1), the supply of
  the VDC, pedal unit and display from about 10 V (the 12 V aux net), the gearbox of the
  generator, and the wiring of `PWM_EN` (J501 pin 3) from the DC link side
  through the key switch, so the enable has 12 V as soon as the generator
  turns.
- **To check on the bench** (no change expected): the start-up of the logic
  on a slowly rising supply (a weak source that sags when the MCU starts can
  make the logic restart a few times until the rider pedals faster; if it
  stays in that loop, a start threshold on the LM5008 `RON/SD` pin is the
  fix), and the brown-out level of the H743 in the option bytes.

**Tests in the simulation:** the DC-link model (`unimoc.sim.dc_link_*`,
`battery_resistance`, `contactor_closed`) covers the empty battery (low
open-circuit voltage, high resistance) and the open contactor for one
drive now. A single generator drive needs a load on the simulated DC link
(proposed `unimoc.sim.dc_link_load`, a power or a resistance; the pedals are
`unimoc.sim.imposed_speed` or `load_torque` on the shaft) and the VDC (or a
pycyphal client in its place) that commands it. The generator with the
wheel drives needs the multi-node coordinator
(`docs/software_in_loop_plan.md`).

## 8. Software Architecture

| Part | Where | Content |
|---|---|---|
| FOC core | `lib/motor_control`, `src/current_control` | Unchanged, shared by all UNIMOC drives |
| Drive application | `apps/drive/` (Jacobi; also the pedal generator Gramme) | Torque mode with regenerative braking, wheel speed, DC-link limits, limp-home mode, Cyphal node |
| Vehicle application | `apps/vehicle/` (Zuse) with `lib/vehicle/` | Torque distribution, vehicle state estimation, lights, display link, logging; the pedal generator (rider law, assist): an e-bike is a vehicle with one wheel drive and a generator |
| Pedal application | planned (Drais, STM32G473CBT6) | Pedal sensors, range check, publishing; Cyphal update staged in RAM |
| Display application | planned (Gutenberg, WT32-SC01 Plus, ESP32-S3) | LVGL screens, Cyphal/serial node on RS-485 to the VDC |
| BMS application | planned (Volta) with `lib/battery/` | Cell monitoring, contactor and precharge, state of charge, current limits, brake chopper |
| Platforms | `hardware/zephyr_stm32h7` (Jacobi), `hardware/zephyr_sim` | Hot path per MCU, the rest shared through `hardware/zephyr_common` |
| Cyphal layer | `lib/cyphal` | `Transport` with a CAN-FD implementation (libcanard), register service on `SettingsStore`, heartbeat, GetInfo, file update; planned: a lean Cyphal/serial transport for the display |
| Simulation | `native_sim` | Single-process deterministic tests (`tests/sim/`), plus multi-process runs: one `native_sim` per node on `vcan` (section 6.4) |
| Vehicle model | `lib/sim`, planned (`docs/software_in_loop_plan.md`) | Four wheels, tyres, steering angle, shared battery; needed for VDC tests |
| Tools | Python, pycyphal | Register access, telemetry, scenarios, the operator GUI and CLI [cypilot](https://github.com/Tecnologic/cypilot) (contract: `docs/gui_plan.md`) over CAN FD |
| Steering assist | Later | Own plan once the steering concept exists |

## 9. Porting from the `electric_quad` Firmware

| Legacy ([`src/`](https://github.com/Tecnologic/unimoc_old_software/tree/electric_quad/src)) | In this plan |
|---|---|
| Motor and battery parameters in [`settings.cpp`](https://github.com/Tecnologic/unimoc_old_software/blob/electric_quad/src/settings.cpp) (for example Rs 0.15 Ω, L 0.22/0.25 mH, ψ 1.9 mWb, 7 pole pairs, 40 A, 32 kHz PWM, 1000 ns dead time; to check against the actual quad motor) | Starting point of the settings profiles |
| "High power mode" in [`management.cpp`](https://github.com/Tecnologic/unimoc_old_software/blob/electric_quad/src/management.cpp) (80 A, unlocked by a switch sequence at power-up) | A settings register or profile selected by the VDC, within the hardware capabilities |
| Throttle mapping and dead zones (`SetThrottleSetpoint`) | Pedal unit and VDC (pedal map); limp-home mode in the drive |
| PAS ([`pas.cpp`](https://github.com/Tecnologic/unimoc_old_software/blob/electric_quad/src/pas.cpp)) | Not needed in the cart |
| Hall, flux and HFI observers, mechanical observer ([`observer.cpp`](https://github.com/Tecnologic/unimoc_old_software/blob/electric_quad/src/observer.cpp)) | Already in `lib/motor_control`, fused with the Hall sensors; HFI is not ported, the Hall sensors cover standstill |
| AS5048 encoder ([`as5048b.cpp`](https://github.com/Tecnologic/unimoc_old_software/blob/electric_quad/src/as5048b.cpp)) | Steering angle on the VDC: now the AS5048A PWM output on a timer capture (`docs/zuse_plan.md`, section 5) |
| FreeMASTER over USB | Cyphal registers and cymon traces |
| EEPROM settings (24LC04) | Zephyr settings on ZMS (`docs/settings_plan.md`) |

## 10. Roadmap

Each phase keeps `check_format.sh` and `twister_sca.sh` green. Done: the
hot path, the Cyphal node, the STM32H7 platform (brought up on a
NUCLEO-H743ZI), the cart messages in the drive, the VDC with the pedal
control, Jacobi laid out and the first boards built.

| Phase | Content | Hardware | Exit criterion |
|---|---|---|---|
| C2 | CAN FD bus test: the NUCLEO-H743ZI and evaluation boards on a cart-length harness, 1/4 and 1/2 Mbit/s, bus load and latency at 250 and 500 Hz | NUCLEO-H743ZI, evaluation boards, USB CAN FD adapter | Measured load and latency; bit rate and cycle rate chosen |
| D | Jacobi built and brought up: closed current loop, regenerative braking with DC-link limits | Jacobi, hub motor | Braking into a full battery and with the battery disconnected on the bench |
| E | VDC (Zuse), pedal unit (Drais), display (Gutenberg) and steering angle sensor (`docs/zuse_plan.md`) | VDC, pedal unit, display | Pedal and angle on the bus, the VDC commands a drive on the bench, the display shows the cart state |
| E2 | BMS controller with brake chopper: board, `apps/bms/`, `lib/battery/`, chopper thresholds, contactor sequence | BMS board, battery, resistor | Regenerative braking into a full battery and with an open contactor on the bench, DC link held below the limit |
| F | Multi-node simulation with the vehicle model, the fault reactions of section 7 in the sim | none, then VDC | All fault cases of section 7 pass in the sim |
| G | Cart integration: two wheels first, then four; torque vectoring and drift assist | cart | Driving tests with the fault cases on a closed area |
| later | Steering assist as a UNIMOC node; SPE if the bandwidth is needed (section 6.5) | | Own plans |

## 11. Safety Outline

Not a safety concept; a list of what one must cover.

- E-stop and power-stage cutoff hard-wired, never only over the bus. The
  loop is opened by the E-stop buttons only; the VDC senses it and has no
  contact in it. It is fed from the DC link through a small fuse, so it works without the VDC and the 12 V net; every input
  on it must take about 10 to 60 V (`docs/zuse_plan.md`, section 2.1).
- Mechanical emergency brake able to stop the cart from top speed on its own
  (section 7.1).
- The regenerative service brake keeps working without the VDC (limp-home
  path); its limits (full battery, disconnected battery, low speed) are known
  to the VDC and shown to the driver.
- Steering stays mechanical.
- Setpoint timeouts in every receiver; ramps instead of steps on mode changes.
- Pedals with two channels and a plausibility check. The first pedals have
  one Hall channel each, with a range and supply check only
  (`docs/zuse_plan.md`, section 6.1); a second channel is the upgrade.
- Check the applicable standard for a manned light vehicle (for example
  EN 17128 or ISO 13849) before the cart phase G.

## 12. Open Questions

1. **Jacobi:** the silicon revision of the bought parts, the points of
   `docs/jacobi_plan.md` section 6.
2. **Bit rates and cycle rate:** 1/4 or 1/2 Mbit/s, 250 or 500 Hz; from the
   bus test C2.
3. **BMS board (Volta):** planned in
   [Tecnologic/unimoc_volta](https://github.com/Tecnologic/unimoc_volta);
   24 V class (8S LiFePO4, 6S LiPo) decided 2026-11-29. Open there: the cell
   monitoring front end, contactor or MOSFET disconnect, how the drives get
   the pack-dependent thresholds.
4. **Display:** the bench test of the 8080 bus and the screens
   (`docs/zuse_plan.md` section 4).
5. **Brake resistor:** power and energy rating from the cart mass, top speed
   and longest braking; chopper switch and its cooling.
6. **Steering assist:** concept, torque sensor, interface (later).
7. **Excitation module:** placement, field ratings, de-excitation of the
   EESM (section 5.2.1).
8. **Empty and no battery (section 7.2):** the undervoltage thresholds on
   the real pack, the generator setpoint and clamp, the gear ratio of the
   pedal generator, the battery status of the VDC without a BMS, the bulk
   capacitance and the clamp without the BMS.
9. **48 V (later):** a 48 V pack (13S, 54.6 V full plus the regenerative
   rise) needs a Jacobi power board variant with 80 to 100 V FETs and
   capacitors, and the thresholds of section 7.2 scaled to the pack. Zuse
   and the 12 V supply are laid out for 48 V from the start
   (`docs/zuse_plan.md`, section 3).

## 13. Risks

- **Cyphal library churn:** every library is moving to v1.1 at the same time.
  Mitigation: libcanard 4.x pinned (Cyphal/CAN v1.1 stays wire-compatible
  with v1.0), the application behind `lib/cyphal`'s `Transport` and a thin own
  protocol layer.
- **Bus load and signal quality at 4 Mbit/s data:** measured in phase C2 on a
  cart-length harness; fallback 2 Mbit/s data and 250 Hz.
- **Simulation network:** `vcan` is missing in some WSL2 kernels; the slcan
  pseudo terminals and the planned coordinator do without it.
- **Pure regenerative braking:** the service brake depends on the drives,
  the battery state and the bus; covered by the limp-home path, the brake
  chopper and the mechanical emergency brake (section 7.1).
- **No battery:** without a battery the DC link has milliseconds of buffer;
  the cart only runs from the pedal generator if every drive derates on
  undervoltage and the generator clamps overvoltage (section 7.2). Until
  both exist, a missing battery means a dead cart, and a pedal generator
  driven hard can push the DC link past the trip through the body diodes.
- **Chopper in hardware:** the comparator-to-timer path of the H743 has to be
  confirmed in the schematic (BMS and the separate excitation and chopper
  board);
  otherwise the chopper needs a fast interrupt.
- **ASM and EESM only in the sim:** plants and runtime paths exist (sensorless ASM, EESM with a simulated excitation module); no
  real machine has run on them, and the sensorless ASM at standstill depends
  on exact motor parameters.
- **Vehicle model effort:** the VDC cannot be tested in the sim without it
  (phase F).
