# UNIMOC — Universal Motor Control

[![Zephyr CI (main)](https://github.com/Tecnologic/unimoc/actions/workflows/ci-zephyr.yml/badge.svg?branch=main&event=push)](https://github.com/Tecnologic/unimoc/actions/workflows/ci-zephyr.yml?query=branch%3Amain+event%3Apush)
[![Zephyr CI (develop)](https://github.com/Tecnologic/unimoc/actions/workflows/ci-zephyr.yml/badge.svg?branch=develop&event=push)](https://github.com/Tecnologic/unimoc/actions/workflows/ci-zephyr.yml?query=branch%3Adevelop+event%3Apush)
[![Release](https://img.shields.io/github/v/release/Tecnologic/unimoc?include_prereleases)](https://github.com/Tecnologic/unimoc/releases/latest)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![C++ Standard](https://img.shields.io/badge/C%2B%2B-20-blue.svg)](https://en.cppreference.com/w/cpp/20)

**UNIMOC** (**UNI**versal **MO**tor **C**ontrol) is a platform-independent
C++ library and [Zephyr RTOS](https://zephyrproject.org/) firmware for
Field-Oriented Control (FOC) of multi-phase electric motors.  It targets
embedded micro-controllers (STM32 series, first the STM32H743 of the Jacobi
36 V / 45 A drive).  The algorithm code is portable and tested with Zephyr's ztest
and twister on `native_sim`.

Zephyr is the primary OS: logging, Cyphal/CAN FD, and settings run in
Zephyr threads.  Only the FOC hot path runs in zero-latency interrupts.  The
same firmware runs on Linux through Zephyr's `native_sim` with a motor
simulation.

---

## Table of Contents

1. [Features](#features)
2. [Supported Motor Types](#supported-motor-types)
3. [Library Structure](#library-structure)
4. [Cyphal (UAVCAN v1) Interface](#cyphal-uavcan-v1-interface)
   - [Node ID and Plug-and-Play](#node-id-and-plug-and-play)
   - [Node Identity](#node-identity)
   - [Settings via Registers](#settings-via-registers)
   - [Setpoints via Subjects](#setpoints-via-subjects)
   - [Telemetry Subjects](#telemetry-subjects)
5. [Motor Temperature](#motor-temperature)
6. [NVM-Backed Settings](#nvm-backed-settings)
7. [Hardware Bring-Up Guide](#hardware-bring-up-guide)
   - [Equipment Required](#equipment-required)
   - [Phase 1 — No Motor Connected](#phase-1--no-motor-connected)
   - [Phase 2 — Motor Connected](#phase-2--motor-connected)
   - [Calibration Results and NVM Commit](#calibration-results-and-nvm-commit)
   - [Aborting or Recovering from FAULT](#aborting-or-recovering-from-fault)
8. [Motor Identification](#motor-identification)
9. [Getting Started](#getting-started)
   - [Running the Tests](#running-the-tests)
   - [Generating the API Documentation](#generating-the-api-documentation)
   - [Building Firmware (Zephyr)](#building-firmware-zephyr)
9. [Contributing](#contributing)
10. [License](#license)

---

## Features

| Category | Capability |
|---|---|
| **Motor types** | PMSM, ASM (induction), EESM (wound-rotor synchronous) |
| **Observers** | Back-EMF / PLL (PMSM) fused with Hall sensors, ASM rotor-flux Luenberger, EESM excitation LPF; with the outputs open the PMSM observer follows the coasting motor from the measured phase voltages, so the drive engages on a spinning motor without Hall sensors |
| **Control** | MTPA, field-weakening, ASM flux PI, EESM excitation PI (current or flux mode) |
| **Protection** | Motor current limit, battery drive current limit with the copper losses (also at standstill), charge limit, regenerative derating with the DC-link voltage, winding temperature estimate (two thermal masses, stator resistance correction at low speed) with current derating |
| **Position** | Absolute multi-turn tracker (±4096+ rev), cascaded P+PI position controller, homing state machine |
| **Modulation** | Space Vector PWM (SVPWM), dead-time compensation; current PI every half PWM period, every period (valley sample, symmetric pulses) or every second or fourth period (control divider, the fastest the processor runs by default); PWM frequency selectable from the motor inductance; inline current sensors or low-side shunts (foc0 `current-sense`: valley sample in PWM mode 2, no step every half period, duty capped for the sample) |
| **Network** | Cyphal (UAVCAN v1) over CAN FD — every setting a register, arming, setpoints, telemetry, traces (cymon) and the log on the bus, also for the simulation (see [Cyphal](#cyphal-uavcan-v1-interface)) |
| **Persistence** | Live RAM settings for tuning; one flash entry per changed register (Zephyr settings on ZMS); saving only while the power stage is disabled |
| **Platform** | HAL-free algorithms; tested with Zephyr's ztest and twister on `native_sim`; Zephyr firmware for the Jacobi drive (STM32H743), the NUCLEO-H743ZI and `native_sim` |
| **Runtime** | Zephyr threads for logging, Cyphal, and settings; zero-latency IRQs only for the FOC hot path |

---

## Supported Motor Types

### PMSM — Permanent-Magnet Synchronous Motor
Surface-mount and interior-PM motors.
Control path: MechanicalObserver (back-EMF PLL) → MTPA → FieldWeakening → SVM.
Low speed and standstill: Hall sensors (edges and sector) fused with the back-EMF observer.
Outputs open (disengaged, tripped): the flux observer integrates the measured
phase voltages, the back-EMF of the open terminals, and their magnitude and
sense of rotation give the speed, so the estimate stays with a coasting motor
(also reversed or stopped) and the next engage starts from the right angle
and speed. Below about 0.3 V of back-EMF the voltages only bound the speed.
The filter delays of the current and voltage sense (foc0) are compensated.

### ASM — Asynchronous (Induction) Motor
Squirrel-cage induction motors, sensorless (`unimoc.motor.type` 1, decided 2026-11-08: sensorless first).
Control path: AsmFluxObserver (full-order, current model with the stator current correction
`unimoc.observer.asm_flux.g_i`; `g_flux` is 0 by default) with a speed adaptation (current error
crossed with the rotor flux) → the rotor flux angle (libm-free `Atan2`) is the field frame and the
adapted rotor speed plus the slip its speed → AsmFluxController (`unimoc.control.asm_flux.*`, flux
reference `psi_r`) sets i_d → SVM. Until the flux reaches half its reference the frame stands. The Hall
sensors are not fused (they see the rotor, not the field). The outer loop reports the rotor speed.

### EESM — Electrically Excited Synchronous Machine
Wound-rotor synchronous motors (`unimoc.motor.type` 2). The field winding is fed by a separate
excitation module on the bus (docs/system_plan.md, section 5.2.1), which runs the field current loop:
- The drive publishes `unimoc.excitation.Command.0.1` (`uavcan.pub.excitation_command.id`, 100 Hz):
  the field current of its operating point (`unimoc.control.excitation.i_f_max`, reduced where the
  field's back-EMF reaches 0.95 V_dc / sqrt(3), at least `i_f_min`), enabled while engaged.
- A field current setpoint on `uavcan.sub.excitation_setpoint.id`
  (`uavcan.si.unit.electric_current.Scalar.1.0`) overrides it while fresh.
- The module's `unimoc.excitation.Status.0.1` (`uavcan.sub.excitation_status.id`) gives the measured
  field current: psi_f = L_m i_f (`unimoc.control.excitation.L_m`) is the flux of the observer and the
  torque constant. Without a fresh status the drive does not engage; a lost status or a module fault
  disengages it.
- `native_sim` runs a simulated module in process (`hardware/zephyr_sim/sim_excitation.hpp`).

---

## Library Structure

```
lib/
├── motor_control/src/            # Portable control, observers and coordinate systems
│   ├── current_controller.hpp    # d/q current PI
│   ├── speed_controller.hpp      # Speed PI of the outer loop
│   ├── position_controller.hpp   # Cascaded P+PI position/speed controller + homing FSM
│   ├── position_tracker.hpp      # Absolute multi-turn position + homing
│   ├── mtpa.hpp                  # Maximum-Torque-Per-Ampere (IPMSM)
│   ├── field_weakening.hpp       # Voltage-headroom field-weakening integrator
│   ├── dc_link_limit.hpp         # Battery current and regenerative DC-link limits
│   ├── svm.hpp                   # Space Vector PWM modulator
│   ├── dead_time_compensation.hpp  # Inverter dead-time compensation
│   ├── mechanical_observer.hpp   # Back-EMF observer + PLL (PMSM / shared with ASM)
│   ├── pmsm_flux_observer.hpp    # PMSM flux observer
│   ├── hall_decoder.hpp, hall_capture.hpp, hall_fusion.hpp  # Hall sensors fused with the observer
│   ├── asm_flux_observer.hpp, asm_flux_controller.hpp       # ASM rotor flux
│   ├── excitation_observer.hpp, excitation_controller.hpp   # EESM excitation
│   ├── motor_thermal_model.hpp, stator_resistance_estimator.hpp  # Winding temperature
│   ├── resistance_regression.hpp, impedance_estimator.hpp, coast_down_meter.hpp  # Motor identification
│   └── rotor_angle.hpp, rotor_system.hpp, stator_system.hpp, three_phase_system.hpp  # Coordinate systems
├── cyphal/                       # Portable Cyphal stack (libcanard + O1Heap, Nunavut DSDL)
│   ├── can_media.hpp             # CAN interface boundary (frames in and out)
│   ├── canard_transport.hpp      # Cyphal/CAN transport on libcanard + O1Heap
│   ├── transport.hpp             # Transfer-level transport contract (CAN, later serial, tests)
│   ├── node.hpp                  # Node services: heartbeat, GetInfo, registers, commands, PnP, log, clients
│   ├── cyphal_interface.hpp      # Register names + subject port IDs + command codes
│   ├── file_service.hpp          # uavcan.file.Read server and the download client
│   ├── firmware_update.hpp, firmware_image.hpp  # Firmware update and the UNIMOC image header
│   ├── register_description.hpp  # Unit, limits, effect and help of a register (registers.json)
│   └── register_value.hpp, control_mode.hpp, node_identity.hpp, sw_version.hpp
├── settings/                     # Settings store, profile, registers, control timing
├── units/units.hpp               # SI units with dimension exponents
├── ebike/src/                    # E-bike: pedal observer, assist law, Kunteng display codec
├── sim/src/                      # Motor plant for native_sim: inverter, PMSM/ASM/EESM, shaft, Hall, DC link
├── vehicle/src/                  # VDC: wheels, the drive monitor, the torque split (apps/vdc)
└── cymon/                        # Submodule: traces over Cyphal
```

---

## Firmware Architecture

The firmware of the bus nodes is one Zephyr application each in `apps/`:
`apps/drive/` (the motor drive on Jacobi, described here) and `apps/vdc/`
(the vehicle dynamics controller for the board Zuse, below); each has a
`README.md`. The pedal unit (Drais), the display (Gutenberg) and the BMS
(Volta) are planned (`docs/zuse_plan.md`, section 8). At 32 kHz PWM the execution contexts of the drive
are (details in [`docs/hotpath_plan.md`](docs/hotpath_plan.md)):

| Context | Runs | Latency |
|---|---|---|
| Sample ISR (ADC end of injected sequence, every half PWM period) | Overcurrent and overvoltage check on raw counts; every `control_divider` half periods (after every sample, or after the valley) the control step: Park, PI, inverse Park, SVM, duties into the CCR preload (taken over at the next boundary or peak) | Zero-latency IRQ |
| Observer (after 1, 2, 4 or 8 control steps, at most 16 kHz) | Flux observer, Kalman, Hall fusion, angle reference of the next cycle (`SlowUpdate`) | Software-pended normal-priority IRQ |
| Zephyr threads | Speed and position control (about 2 kHz, planned), logging (RTT), the Cyphal node, settings, startup sequencing | Normal scheduling |

Zero-latency handlers may not call kernel APIs, log, or lock.  The
hardware-specific parts are selected by the board and Kconfig, not by
`#ifdef`.  The integration status and the open items are in
[`docs/zephyr_port_plan.md`](docs/zephyr_port_plan.md) and
[`docs/zephyr_workflow.md`](docs/zephyr_workflow.md).

## Cyphal (UAVCAN v1) Interface

UNIMOC is configured, commanded and traced over
[Cyphal](https://opencyphal.org/) v1.0 on CAN FD.  The same node code runs on
the STM32H7 boards (FDCAN1) and on `native_sim`; only the CAN
interfaces and the simulation registers are platform specific.

> **Status:** integrated and tested on `native_sim` (ztest scenarios
> `unimoc.lib.cyphal` and `unimoc.sim.cyphal_drive`, and by hand with yakut).
> The NUCLEO-H743ZI runs the node on FDCAN1 with a transceiver module and a
> CAN FD adapter (2026-11-09: plug-and-play, registers, subjects, traces, the
> engage, persistence; manual pytest `tests/integration/cyphal_hw/`,
> `docs/zephyr_workflow.md`, "Cyphal on the NUCLEO-H743ZI"). Jacobi builds with
> the node on FDCAN1 but has not run on a board; CAN FD frames run at 1 Mbit/s
> without bit rate switch (`boards/unimoc/jacobi/unimoc_jacobi.dts`).  The firmware update over
> Cyphal (`BEGIN_SOFTWARE_UPDATE`, `uavcan.file.Read` from the commanding
> node, the UNIMOC image header checked, `unimoc.update.*`) runs on
> `native_sim` into a RAM bank and, with MCUboot (`west build --sysbuild`), on the
> NUCLEO-H743ZI into flash slot 1 and swaps the new image in at the next restart
> (`docs/zephyr_workflow.md`, "Bootloader and firmware update"; Jacobi builds, not run).  The simulation serves its register description
> file as `registers.json` over `uavcan.file.Read`.  Speed, position and UDRAL servo
> setpoints run the outer loop in the control thread; the startup FSM runs
> over the commissioning commands and status message (Hardware Bring-Up Guide).  The cymon traces run on both
> platforms; their cost in the control cycle is not yet measured on the board.

### Stack

| Layer | Where | Content |
|---|---|---|
| DSDL | `dsdl/unimoc/`, `lib/cymon/dsdl/cymon/` + OpenCyphal public types | Vendor types `unimoc.drive.CurrentSetpoint.0.1`, `unimoc.drive.Telemetry.0.1`, `unimoc.sim.Plant.0.1`, the cart types `unimoc.cart.*.0.1`, the trace types `cymon.*.0.1`; Nunavut generates the C serialization at configure time |
| Transport | `lib/cyphal/canard_transport.*` | libcanard 4.0 with an O1Heap arena, one TX queue per CAN interface (redundant interfaces, mixed MTU) |
| Node | `lib/cyphal/node.*` | Heartbeat, `uavcan.node.port.List`, GetInfo, `uavcan.register.List/Access`, ExecuteCommand, plug-and-play (`uavcan.pnp.NodeIDAllocationData.1.0`), `uavcan.diagnostic.Record`, application services on register-assigned IDs (`AddServer()`) |
| Drive application | `src/drive/` | Settings registers, arming, setpoints, telemetry, commands, the cart wheel drive (`cart_control.*`) |
| Traces | `src/trace/`, `lib/cymon/` (cymon-lib 0.2) | cymon services, float mirror of the control state sampled in the control cycle |
| Zephyr glue | `hardware/zephyr_common/` | Cyphal thread, CAN interface on the chosen `zephyr,canbus`, log backend to `uavcan.diagnostic.Record` |
| Platform | `hardware/zephyr_stm32h7/`, `hardware/zephyr_sim/` | STM32H7: transceiver standby pin. Sim: slcan pseudo terminals, plant registers and plant trace, the register description file (`register_file.cpp`) |

libcanard, O1Heap and the public regulated data types are pinned in
`west.yml`; Nunavut is a Python requirement
(`pip install -r unimoc/scripts/requirements-cyphal.txt`).

### Node ID, identity and plug-and-play

`uavcan.node.id` is 0 on a fresh drive: the node then requests an ID with
`uavcan.pnp.NodeIDAllocationData.1.0` (an allocator such as
`yakut monitor --plug-and-play <db>` answers) and stores the allocated ID.
The simulation starts with node-ID 10 (`--node-id=<n>` overrides it per
process, `--cart-wheel=<n>` the cart wheel).  GetInfo reports the name from `uavcan.node.description`, the
hardware version of the platform, the software version from `apps/drive/VERSION`, the
git hash as `software_vcs_revision_id` and the hwinfo device ID as unique-ID
(also the register `uavcan.node.unique_id`).  A changed node-ID or port-ID
takes effect after a restart.

### Settings via registers

Every persistent setting (`ForEachRegister()` in
`lib/settings/settings_registers.hpp`, 155 registers) is a Cyphal register
under the same name; `yakut rl <node>` lists them.  Units and floats are
`real32[1]`, counts and enums `natural8[1]`, `uavcan.node.id` and the port-IDs
`natural16[1]`, the name a string; writes accept any numeric type.  A write is
validated against the hardware capabilities and changes the RAM settings
only; a rejected write answers with the unchanged value.  The drive applies
new settings to the controller while it is disengaged (at the latest when it
engages).  While engaged, the gains of the current, speed and position loops
(`unimoc.control.current.*`, `unimoc.control.speed.*`, the position gains,
limits and tolerances), the telemetry rate and the command timeout take
effect at once without a restart (live tuning); any other change waits for
the disengage and also holds back live tuning until then.  Such a write is
reported with a `uavcan.diagnostic.Record` warning ("settings wait for the
disengage: <register>", then "waiting settings applied"), and the read-only
`unimoc.settings.pending` (bit) reads 1 while changes wait.  `ExecuteCommand STORE_PERSISTENT_STATES` (65530) saves them to
flash, refused (`BAD_STATE`) while the power stage is enabled.

### Register description file

Every register is described next to its definition: the settings in
`ForEachRegister()`, the other registers in their provider
(`RegisterProvider::Describe()`). The description holds the unit (taken from
the unit type of a setting where it has one), the limits of the validation
that hold for the register alone, when a write takes effect (`immediate`,
also while engaged; `disengaged`; `restart`) and one line of help. The
simulation writes all of it as JSON and exits:

```sh
unimoc/apps/drive/build/sim/zephyr/zephyr.exe -flash=/tmp/fresh.bin --describe-registers=registers.json
```

One entry per register in the order of `uavcan.register.List`: name, value
type and size, `mutable`, `persistent`, the value of a fresh simulated node as
`default`, `unit`, `min`, `max`, `applies` and `help`; the schema is in
`docs/settings_plan.md`. The firmware CI and every release attach it as
`unimoc-registers-<version>.json`. Tools such as
[cypilot](https://github.com/Tecnologic/cypilot) pick it by the software
version and VCS revision of GetInfo. The limits are a hint: the node's
validation decides, also on limits between registers or of the hardware
(named in the help).

### Ports of the drive

| Register | Default | Type | Function |
|---|---|---|---|
| `uavcan.sub.readiness.id` | 65534: 1024 + node-ID | `reg.udral.service.common.Readiness.0.1` | `ENGAGED` (3) releases the power stage, `SLEEP`/`STANDBY` disable it; one subject per drive (below) |
| `uavcan.sub.current_setpoint.id` | 107 | `unimoc.drive.CurrentSetpoint.0.1` | d/q current setpoint [A] |
| `uavcan.sub.torque_setpoint.id` | 100 | `uavcan.si.unit.torque.Scalar.1.0` | Torque [N m], converted to i_q with 3/2 p ψ_PM |
| `uavcan.sub.speed_setpoint.id` | 101 | `uavcan.si.unit.angular_velocity.Scalar.1.0` | Mechanical speed [rad/s], speed loop of the control thread, limited to the motor speed range |
| `uavcan.sub.position_setpoint.id` | 102 | `uavcan.si.unit.angle.Scalar.1.0` | Mechanical position [rad] from home (the estimate at start, or the stop of the last homing run); the drive plans the move ([Positioning](#positioning)) |
| `uavcan.sub.servo_setpoint.id` | 108 | `reg.udral.physics.dynamics.rotation.Planar.0.1` | UDRAL servo: the commanded (non-NaN) field selects position, speed or torque; position with velocity (and torque) is an external trajectory ([Positioning](#positioning)) |
| `uavcan.pub.telemetry.id` | 212 | `unimoc.drive.Telemetry.0.1` | Current controller trace at `unimoc.telemetry.rate` (20 Hz) |
| `uavcan.sub.wheel_command.id` | 110 | `unimoc.cart.WheelCommand.0.1` | Cart: torque per wheel from the VDC; the drive takes `unimoc.cart.wheel` |
| `uavcan.sub.pedal_state.id` | 111 | `unimoc.cart.PedalState.0.1` | Cart: pedals for limp-home mode |
| `uavcan.sub.battery_status.id` | 112 | `unimoc.cart.BatteryStatus.0.1` | Cart: current limits of the BMS, replace `unimoc.battery.limits.*` while fresh |
| `uavcan.pub.drive_status.id` | 214 | `unimoc.cart.DriveStatus.0.2` | Cart: wheel speed, torque, drive and brake torque limits, DC link, flags at `unimoc.cart.status_rate` (50 Hz) |
| `uavcan.pub.commissioning.id` | 215 | `unimoc.drive.CommissioningStatus.0.1` | Commissioning (startup aid, motor identification): step, state, needs, progress, passed and failed steps; on every change, 2 Hz in a run, 0.5 Hz otherwise ([Commands and Status](#commands-and-status)) |
| `uavcan.pub.homing_state.id` | 204 | `uavcan.primitive.scalar.Natural8.1.0` | Homing: 0 IDLE, 1 SEARCHING, 3 DONE, 4 FAULT; on every change, 2 Hz while searching, 0.5 Hz otherwise ([Homing](#homing)) |
| `uavcan.pub.sim_plant.id` (sim only) | 213 | `unimoc.sim.Plant.0.1` | Plant truth: phase currents, shaft angle and speed, torque, Hall code |
| `uavcan.srv.cymon_variables.id` | 120 | `cymon.GetVariableList.0.1` | Trace variables: index -> name and unit |
| `uavcan.srv.cymon_buffer_info.id` | 121 | `cymon.GetBufferInfo.0.1` | Capture limits and the tick period (62.5 us) |
| `uavcan.srv.cymon_setup.id` | 122 | `cymon.SetupCapture.0.1` | Channels, sample period, samples, pre-trigger depth |
| `uavcan.srv.cymon_arm.id` | 123 | `cymon.ArmTrigger.0.1` | Arm (rising, falling, hysteresis, immediate) or disarm |
| `uavcan.srv.cymon_read.id` | 124 | `cymon.ReadSamples.0.1` | Capture state; once complete, the frames page by page |
| `uavcan.pub.cymon_trigger.id` | 65535 | `cymon.TriggerEvent.0.1` | Published when a capture triggers (disabled by default) |
| `uavcan.sub.cymon_trigger.id` | 65535 | `cymon.TriggerEvent.0.1` | Triggers the armed capture on another node's event (disabled by default) |

Each port has a read-only `.type` register.  Two enabled ports may not share
a subject-ID (or two services a service-ID): such a write is rejected, so to
swap two IDs, disable one port (65535) first.  The cymon trigger is the
exception: publishing and subscribing one shared trigger subject lets every
node of a bus trigger the others.  Readiness and setpoints must be
refreshed within `unimoc.control.command_timeout` (0.5 s): a missing
readiness disengages the drive, a missing setpoint falls back to zero
current.  The current vector is limited to `unimoc.motor.limits.i_max`.

The current limit falls with the estimated winding temperature (see
[Motor temperature](#motor-temperature)) from `unimoc.motor.thermal.derate_start`
to zero at `unimoc.motor.thermal.limit`.

The battery current is limited as well, in every mode: the drive estimates
it from the mechanical power of the q current and the copper losses at the
estimated winding temperature ((k_t i_q ω + 3/2 R_s(T) |i|²) / V_dc,
inverter losses ignored) and limits i_q, every step of the control thread
at the present speed, to `unimoc.battery.limits.drive_current` when
motoring and to `unimoc.battery.limits.charge_current` when braking. With
the copper losses the drive limit also holds at standstill; the charge
limit takes the mechanical power alone, so the losses only lower the real
charge current.  The
charge limit falls linearly from `unimoc.battery.limits.regen_derate_voltage`
(factory values from the board: 45 V on Jacobi and the NUCLEO-H743ZI, 55 V in
the simulation) to zero at `unimoc.battery.limits.trip_voltage` (48 V on the
H7 boards, at most 50 V; 58 V in the simulation), where the control cycle trips the power stage.  The trip
switches all transistors off: above the line-to-line back-EMF peak the
motor still feeds the DC link through the body diodes, so the trip level
must stay above the battery voltage and a brake chopper has to hold the
DC link (section 7.1 of `docs/system_plan.md`).  Jacobi has none; the
brake chopper sits in the BMS controller, and the excitation of an EESM
becomes its own Cyphal node (section 5.2.1).  The voltages are accepted values, to be checked against
the schematic during bring-up.

### Cart wheel drive

The cart messages (`dsdl/unimoc/cart/`, section 6.2 of
`docs/system_plan.md`) make the drive one wheel of the cart:

- **Wheel command.** The first wheel command after the engage makes the
  drive a cart drive until it disengages: the torque of its wheel
  (`unimoc.cart.wheel`, 0 front left to 3 rear right; `unimoc.cart.reversed`
  for a mirrored wheel) replaces the other setpoints and applies on
  reception, limited like a torque setpoint.  Arming stays with the readiness.
- **Limp-home.** Without a wheel command for `unimoc.cart.timeout` (0.1 s,
  at most the command timeout) the torque comes from the pedal state:
  brake pedal first, against the motion and fading out below
  `unimoc.cart.standstill_speed` (1 rad/s), drive pedal forward only, both
  up to `unimoc.cart.limp_home_torque` (5 N m) and ramped at
  `unimoc.cart.torque_ramp` (50 N m/s).  The readiness timeout waits during
  limp-home.  Without the pedals too the torque ramps to zero and then the
  readiness timeout disengages.  A fresh wheel command takes over again
  only at standstill.
- **Battery limits.** A fresh battery status replaces
  `unimoc.battery.limits.drive_current` and `.charge_current` by the BMS
  limits times `unimoc.cart.battery_share` (the drives of one battery share
  them); with the contactor open or precharging the drive takes no battery
  current.  Without the BMS the registers apply again.
- **Drive status.** Wheel speed and torque estimate in the cart frame, the
  torque the drive can apply now with and against the motion (motor
  current limit and battery power window), DC-link voltage and estimated
  battery current (mechanical power and copper losses), temperatures in K
  (the motor: the sensor, else the estimated winding temperature; NaN when
  not measured), the power
  stage, engaged, limp-home, regen derated, thermally derated (0.2) and
  trip flags.
- **Bus-off.** The CAN controller leaves bus-off on its own; the drive
  drops every cart input at once (the torque ramps to zero), counts it in
  `unimoc.can.bus_off_count` and logs the return to the bus.

An overcurrent or overvoltage trip or a power stage fault while engaged disengages the drive;
it engages again only after a readiness other than `ENGAGED` (re-arm).
`STANDBY` while disengaged acknowledges a latched trip or fault without
releasing the outputs; the settings can only be stored without one.

### Vehicle dynamics controller (VDC)

`apps/vdc/` is the second application: the central node of the cart
(`docs/system_plan.md`, section 5.3), on `native_sim` and the NUCLEO-H743ZI
for now; its board Zuse and the periphery around it (display, pedal unit,
steering angle sensor, 12 V supply) are planned in `docs/zuse_plan.md`. It has no hot path; its Cyphal node runs in a Zephyr thread
(`hardware/zephyr_common/vdc_runtime.cpp`, application core
`src/vdc/vdc_node.cpp`, portable logic in `lib/vehicle/`). The skeleton:

- **Readiness.** For each wheel drive of `unimoc.vdc.drive_node_ids`
  (default 10, 11, 12, 13; 255: no drive) the readiness on 1024 + its
  node-ID at `unimoc.vdc.readiness_rate` (10 Hz): `ENGAGED` while
  `unimoc.vdc.engage` is 1, `STANDBY` otherwise.
- **Drive status.** The `unimoc.cart.DriveStatus` of each wheel, from the
  node configured for it. A wheel is available while its status is not
  older than `unimoc.vdc.status_timeout` (0.1 s), the drive is engaged with
  its power stage on, without a trip and not in limp-home.
- **Wheel command.** At `unimoc.vdc.cycle_rate` (250 Hz) the torque
  request `unimoc.vdc.torque_request` (N m, positive forward) split onto the
  available wheels: `unimoc.vdc.front_share` (0.5) on the front axle, both
  wheels of an axle the same torque within the smaller torque window of the
  two, so a lost drive takes its axle out and the other axle takes the
  request (no yaw moment). Zero for every wheel while not engaged.
- **Pedal control.** With `unimoc.vdc.pedal_control` 1 the request comes
  from the `unimoc.cart.PedalState` of the pedal unit (subject 111) and the
  gear instead of `unimoc.vdc.torque_request`
  (`lib/vehicle/src/pedal_map.hpp`):
  - brake first: the brake pedal brakes against the motion with up to
    `unimoc.vdc.brake_torque` (30 N m), fading out below 0.15 m/s, so it
    never drives the other way;
  - gears: `unimoc.vdc.gear` (-1 reverse, 0 neutral, 1 to 3; neutral after
    every start), `unimoc.vdc.active_gear` shows the one in effect. A
    change of direction waits in neutral until the cart stands. Forward
    gears above the first need the release `unimoc.vdc.gear_release`
    (1 to 3, volatile: 1 after every start, set from the display or a
    phone); a gear above it is refused, and lowering it lowers the gear at
    once;
  - the drive pedal asks for up to `unimoc.vdc.drive_torque` (30 N m) in
    every gear, so the cart climbs a slope in the first gear too. The gears
    differ in `.speed_limit` [m/s] and the speed ramp `.acceleration`
    [m/s^2, 0: none] under `unimoc.vdc.reverse.*` and
    `unimoc.vdc.gear1.*` to `gear3.*` (factory 4 km/h 0.5 m/s^2, 6 km/h
    0.5 m/s^2, 12 km/h 1 m/s^2, 20 km/h without a ramp). With a ramp the
    limit starts at the speed of the cart when the pedal is pressed and
    rises at most 0.3 m/s ahead of it: gentle on the flat, the full torque
    uphill where the cart lags;
  - speed limit: the drive torque fades out over the top 10 % below the
    limit and turns into regenerative braking above it; rolling against the
    gear or in neutral is held to the limit of that direction by braking;
  - without a pedal state for `unimoc.vdc.pedal_timeout` (0.1 s) the VDC
    brakes gently (0.2 of the brake torque) and reports ADVISORY.

  The speed of the cart `unimoc.vdc.cart_speed` [m/s] is the mean wheel
  speed of the fresh drives (cart frame) times the rolling radius
  `unimoc.vdc.rolling_radius` [m/rad, 0.165 for the 4.00-6 tyre].
- **State.** `unimoc.vdc.drive_available`, `.wheel_speed`,
  `.estimated_torque` and `.wheel_torque` (per wheel, read-only); the
  heartbeat health is ADVISORY while a configured drive is not available.

The registers live in RAM: every start begins with the defaults; the
node-ID is `CONFIG_UNIMOC_VDC_NODE_ID` (1; `--node-id=<n>` in the
simulation). The port-IDs are the ones of the drives (wheel command 110,
drive status 214, pedal state 111) and read-only.

### Board inputs and the accelerator

The drive reads the slow inputs of its board every spin
(`hardware/board_inputs_interface.hpp`); a board without an input does not
gate on it (the NUCLEO-H743ZI has none):

- Power board detect (Jacobi: `PWR_DET` on PE4, low while the power board is plugged in) and the
  gate driver supply +12P (Jacobi: PC5 through 10k / 2k2). Without the power board or below the engage
  limit of the gate supply (Jacobi: 10.5 V) the drive does not engage, reports the power stage `BLOCKED`
  (telemetry, drive status, heartbeat) and the health `WARNING`. While engaged, the loss of the power
  board or a gate supply below the trip limit (10 V) for 5 ms trips the power stage: a latched fault,
  re-armed like a trip. The limits are the devicetree property `gate-supply-millivolts` of `foc0`.
- Read-only registers: `unimoc.board.power_board`, `unimoc.board.gate_supply` [V],
  `unimoc.board.accelerator` [V], `unimoc.board.brake` [V] (NaN without the input) and `unimoc.board.ready`.
- Accelerator and brake lever (Jacobi: J601, `AIN_ACC` on PC0 and `AIN_DCC` on PC4, sensors on 3.3 V):
  with `unimoc.accel.mode` 1 (accelerator) or 2 (with the brake lever) a drive without the e-bike takes
  its torque from them, as the e-bike does from the pedals. The accelerator gives up to
  `unimoc.accel.torque_max`, the brake lever wins and brakes regeneratively up to
  `unimoc.accel.brake_torque_max` against the motion, fading out below 10 rad/s; the travel is
  calibrated by `unimoc.accel.throttle_min`/`throttle_max` and `brake_min`/`brake_max` [V]. The control
  engages the drive on demand and holds it for `unimoc.accel.engage_hold`; `STANDBY` and `SLEEP`
  release it until both inputs read released, as a trip or a refused engage do. A sensor voltage 0.3 V outside its calibrated range (a broken wire or a short)
  drops the torque until both inputs read released again.
- `native_sim`: the board inputs are registers (volatile): `unimoc.sim.power_board`,
  `unimoc.sim.gate_supply` [V, 12 at the start], `unimoc.sim.accelerator` and `unimoc.sim.brake`
  [V, 0.8 at the start].

### E-bike

With `CONFIG_UNIMOC_EBIKE=y` (off by default) the drive becomes the motor of a
pedal-assist e-bike ([`docs/ebike_plan.md`](docs/ebike_plan.md)). The crank torque and cadence sensor (E-Rider
T9N) and the display (KT-LCD8, Kunteng protocol) feed the assist law (`lib/ebike/`, `src/ebike/`):

- Low speed: the motor torque follows the pedal torque (`unimoc.ebike.torque_ratio`); above the crossover speed
  the motor power follows the pedal power. The assist ratio is the base ratio of the display level
  (`unimoc.ebike.gain_1` to `gain_5`) times `exp(pedal power / unimoc.ebike.power_scale)`, limited to
  `unimoc.ebike.max_ratio`. It fades out below the speed limit of the display, stays within the torque limit of
  the drive and ramps (`rise_time`, `fall_time`).
- The e-bike control engages the drive on demand: while the crank turns at a display level above 0, and for
  `unimoc.ebike.engage_hold` afterwards. The readiness `ENGAGED` of the bus no longer engages it; `SLEEP` and
  `STANDBY` release it and keep it released until the pedals stood still for `unimoc.ebike.rearm_time`, as a trip
  or a refused engage do. Without a display request for `unimoc.ebike.display_timeout` the level counts as 0.
- Registers (all persistent): `unimoc.ebike.pulses_per_rev`, `wheel_circumference` [m], `gear_ratio`,
  `battery_cells`, `nominal_voltage`, `gain_1` to `gain_5`, `power_scale`, `max_ratio`, `torque_ratio`,
  `torque_deadband`, `min_cadence`, `speed_taper`, `rise_time`, `fall_time`, `engage_hold`, `rearm_time`,
  `display_timeout`, `torque_offset` [N m]; the direction is `unimoc.cart.reversed`. A change while engaged
  waits for the disengage. The defaults are untuned starting values: try them on the bench first.
- Torque sensor offset: `unimoc.ebike.torque_offset` is the reading at zero load the pedal observer starts
  with; it learns the offset while the crank stands still. While the drive is disengaged and not requested, the
  drive saves the learned value once it moved 0.1 N m, at most once a minute. If other register changes are not
  saved yet, the offset only changes in RAM and goes to flash with them at the next `STORE_PERSISTENT_STATES`.
- Hardware: none at the moment; a drive with a crank sensor and a display port adds an `ebike_io.cpp` to its platform.
- `native_sim`: a simulated rider and display (`hardware/zephyr_sim/sim_ebike.hpp`) drive the control in the
  tests (`sim_cyphal_drive` attaches the control itself); the simulation app keeps the bus readiness for the
  pytest integration tests, so `CONFIG_UNIMOC_EBIKE` is off there too. Built with it
  (`-DCONFIG_UNIMOC_EBIKE=y`, the pytest scenario `unimoc.app.drive.cyphal_integration.ebike`), the simulated rider
  and display are registers (volatile): `unimoc.sim.pedal_cadence` [rad/s, 0: standstill],
  `unimoc.sim.pedal_torque` [N m, at standstill the sensor offset], `unimoc.sim.display_on` (bit: the display
  polls), `unimoc.sim.display_level` (0 to 7), `unimoc.sim.display_max_speed` [km/h, 10 to 63],
  `unimoc.sim.display_light` and the read-only `unimoc.sim.display_frames` (status frames the drive answered).

### Readiness per drive and the heartbeat status

The factory value of `uavcan.sub.readiness.id` is 65534, "follows the
node-ID": the drive subscribes the readiness on subject 1024 + node-ID (1034
for node 10), so each drive of a bus is armed on its own subject, and a tool
or the VDC arms several drives by publishing on each of their subjects.
Writing another subject-ID fixes it (65535 disables it), writing 65534
returns to the node-ID; the register keeps the written value. A drive
without a node-ID (plug-and-play) subscribes once the ID is allocated. Two
ports on one subject are rejected, including the readiness subject of the
node-ID. Settings saved before this scheme keep their readiness subject
until a factory reset.

The vendor-specific status code of the heartbeat gives the drive state
without any other subscription (`cyphal::vendor_status`,
`docs/gui_plan.md`, section 3):

| Bits | Meaning |
|---|---|
| 0 to 2 | Power stage: 0 disabled, 1 enabled, 2 fault, 3 blocked (external enable missing, or the board inputs refuse the engage) |
| 3 | Engaged |
| 4 | Trip latched (overcurrent or overvoltage); `STANDBY` acknowledges it |
| 5 | Emergency stop latched until a restart (health CAUTION as well) |
| 6 | Settings wait for the disengage (`unimoc.settings.pending`) |
| 7 | Local control: the e-bike or the accelerator engages the drive, the bus readiness does not |

### Commands (uavcan.node.ExecuteCommand)

| Command | Effect |
|---|---|
| 65535 RESTART | Disengages and restarts (the simulation re-executes itself) |
| 65532 FACTORY_RESET | Factory settings in RAM and flash; refused while engaged |
| 65531 EMERGENCY_STOP | Disengages; engaging is refused until a restart |
| 65530 STORE_PERSISTENT_STATES | Saves the RAM settings to flash; refused while engaged |
| 768 (`0x0300`) RESET_TIMING | New statistics of the interrupt timing (below), in every state |
| 1024 (`0x0400`) START_HOMING | Starts a homing run ([Homing](#homing)); refused unless engaged in position control |
| 512..517 (`0x0200`..`0x0205`) | The commissioning commands of the startup aid and the motor identification ([Commands and Status](#commands-and-status)) |

Codes below `0x8000` are UNIMOC's own: `0x0200`..`0x02FF` commissioning,
`0x0300`..`0x03FF` diagnostics, `0x0400`..`0x04FF` motions; `0x0001`..`0x01FF` held the former
`CMD_GET_*` and `CMD_MEASURE_*` codes and are not reused.  A one-shot action is a command, not a
register write; enabling stays on the readiness subject, which the drive
needs refreshed (a lost master disengages it), and stopping is
EMERGENCY_STOP or readiness SLEEP.

### Positioning

A position setpoint runs in one of two ways, chosen by each setpoint:

- **External trajectory.** A UDRAL servo setpoint with a finite
  `angular_position` and `angular_velocity` (and optionally `torque`) is the
  reference of a master that plans the motion itself.  The drive follows it:
  speed demand = velocity + `unimoc.control.pos.kp` · (position − measured),
  and the torque is added to the speed controller's output as feedforward
  (a NaN torque counts as 0).  The drive plans nothing; only the motor speed
  range and the motor and battery torque limits apply.
- **Planned move.** A position alone (`uavcan.sub.position_setpoint`, or a
  servo setpoint with only `angular_position`) makes the drive plan a
  trapezoidal speed profile to the target: it accelerates and decelerates
  with `unimoc.control.pos.accel_limit` and cruises at
  `unimoc.control.pos.speed_limit` (a short move stays a triangle).  The
  torque of the move is bounded by `unimoc.control.pos.torque_limit` (0: only
  the motor and battery limits), and so is the acceleration: at most that
  torque over `unimoc.motor.mechanics.J`.  The profile's acceleration torque J · a is fed
  forward; the speed demand stays within the speed limit.  The profile is
  planned anew from its own state every step, so a new target during a move,
  a reversal or a start from a turning shaft continue without a jump in speed.

Switching from a trajectory to a planned move continues from the last
trajectory reference.  `in_position` compares the shaft with the final
target (`unimoc.control.pos.position_tolerance` and `.speed_tolerance`).  All
positioning limits are live-tunable.

### Homing

The position counts from the estimate at the start until a homing run sets
the home at a mechanical stop.  START_HOMING (`yakut cmd 10 1024`), while
engaged in position control, runs the shaft at `unimoc.control.pos.homing_speed`
(5 rad/s; the sign is the direction) with at most
`unimoc.control.pos.homing_current` (2 A; 0 turns homing off).  When the
shaft stalls against the stop, 0.1 s at that current below half the homing
speed, the stop becomes position zero and the drive holds it until the
position setpoint changes; the next setpoint is in the new frame.  A
disengage or another control mode ends a run in FAULT; a new run may start
at any time.  A restart of the controller (settings applied, power cycle)
returns the home to the start position (IDLE).

### Traces (cymon)

The drive records up to 8 signals of the control cycle into a RAM ring
buffer (8 KB, `CONFIG_UNIMOC_TRACE_*`) and a tool reads the capture back over
the bus: the cymon protocol of [cymon-lib](lib/cymon) (`lib/cymon`, 0.2),
driven by the **Scope** page of the host tool
[cymon](https://github.com/Tecnologic/cymon).  The control cycle copies its
state into a float mirror (`src/trace/trace_signals.hpp`) and samples it with
`cymon::Device::Tick()` at 16 kHz (zero latency: no lock, no kernel call, no
function pointer); the services run in the Cyphal thread
(`src/trace/trace_node.*`).

| IDs | Variables |
|---|---|
| 0..11 | `i_d`, `i_q`, `i_d_ref`, `i_q_ref` [A], `u_d`, `u_q` [V], `electrical_angle` [rad, 0 to 2 pi], `electrical_speed` [rad/s] (observer, one cycle late), `dc_link_voltage` [V], `i_a`, `i_b`, `i_c` [A] (newest sample) |
| 12..15 | Thermal model: `winding_temperature`, `stator_temperature` [degC], `rs_estimate` [Ohm] (the last stator resistance window of the observer), `rs_temperature` [degC] (its winding temperature; for the bench check of the dead-time compensation) |
| 16.. (sim only) | Plant truth: `sim.i_a`..`sim.i_c`, `sim.i_d`, `sim.i_q`, `sim.electrical_angle`, `sim.electrical_speed`, `sim.mechanical_speed`, `sim.torque` |

The sample period is a whole multiple of the control cycle; a capture of
8 channels by 256 frames takes about 0.4 s of bus time at 1 Mbit/s.

### Interrupt timing (M0)

With `CONFIG_UNIMOC_HOT_PATH_TIMING=y` the platform measures every sample
interrupt (including its control step), the control step alone
(`.control_cycle`) and the observer in cycles of the DWT counter (400 MHz on the
STM32H7; `hardware/hot_path_timing.hpp`).  Read-only registers:

| Register | Type | Content |
|---|---|---|
| `unimoc.timing.sample_isr`, `.control_cycle`, `.observer` | natural32[4] | min, mean, max [cycles], number of records |
| `unimoc.timing.overruns` | natural32[2] | duties written after the peak they were meant for, control cycles that ended while the observer still ran |
| `unimoc.timing.clock_hz` | natural32[1] | the timestamp clock |
| `unimoc.timing.pwm` | real32[5] | running PWM frequency, control-step rate, observer rate [Hz], control divider in half periods, highest duty the current sensing allows (1 inline, below 1 on low-side shunts; also without the timing build) |
| `unimoc.timing.pwm_suggestion` | real32[3] | PWM frequency for the inductance of the running settings [Hz], the ripple there and at the running frequency [A peak to peak] |

```sh
west build -b unimoc_jacobi unimoc/apps/drive -d unimoc/apps/drive/build/jacobi -- -DCONFIG_UNIMOC_HOT_PATH_TIMING=y
yakut call 10 uavcan.register.access '{name: {name: unimoc.timing.control_cycle}}'
yakut cmd 10 768                               # RESET_TIMING: new statistics
```

The times start at the first instruction of the handler (the 12 cycles of
the exception entry are not included).  On `native_sim` the counts are real,
the times are 0: simulated time stands still inside a cycle.

```sh
cymon serve -i socketcan:vcan0 --dsdl unimoc/dsdl/unimoc --open      # simulation
cymon serve -i canable:/dev/ttyACM0 --dsdl unimoc/dsdl/unimoc --open # drive, CANable 2.0
```

### Logging

The bench log of Jacobi goes to SEGGER RTT (the NUCLEO-H743ZI: the ST-LINK
virtual COM port); USB and the shell are not used.
Every Zephyr log line up to `CONFIG_UNIMOC_CYPHAL_LOG_LEVEL` (info) and the
drive events (engaged, disengaged and why) are also published as
`uavcan.diagnostic.Record`.

### Simulation over Cyphal

The simulation (`native_sim`) runs in real time with the PMSM plant and has
two kinds of CAN interfaces:

- **SocketCAN `vcan0`** (CAN FD), the same Zephyr CAN driver path as the
  board.  Needs the `vcan` kernel module; `--can-if=<name>` selects another
  interface.
- **slcan pseudo terminals** (classic CAN), for hosts without `vcan` (WSL2
  kernels without CAN): `uart_1` to `uart_4`, one tool process each; the
  terminals form one bus. Each port buffers 16 KB for a tool that falls
  behind; beyond that it loses whole frames.

```sh
pip install -r unimoc/scripts/requirements-cyphal-tools.txt   # yakut, python-can
west build -b native_sim/native/64 unimoc/apps/drive -d unimoc/apps/drive/build/sim

# with vcan (once, as root): modprobe vcan; ip link add vcan0 type vcan;
#                            ip link set vcan0 mtu 72 up
unimoc/apps/drive/build/sim/zephyr/zephyr.exe        # prints "uart_1 connected to pseudotty: /dev/pts/N"

. unimoc/scripts/sim_yakut_env.sh             # vcan0, or: . unimoc/scripts/sim_yakut_env.sh /dev/pts/N
yakut call 10 uavcan.node.getinfo
yakut rl 10                                   # all registers
yakut reg 10 unimoc.sim.shaft_mode 1          # imposed speed (0 rad/s: locked rotor)
yakut pub --period 0.05 1034:reg.udral.service.common.Readiness '{value: 3}' \
              107:unimoc.drive.CurrentSetpoint '{i_d: 0, i_q: 5}'    # second terminal
yakut sub 212:unimoc.drive.Telemetry 213:unimoc.sim.Plant           # third terminal
yakut sub uavcan.diagnostic.Record
yakut cmd 10 65530                            # store the settings (flash.bin in the working directory)
```

Several drives on one bus: `unimoc/scripts/sim_cluster.sh` starts N drives
(default 4) on `vcan0`, drive k with node-ID 10 + k, its own flash file and
unique-ID, and cart wheel k mod 4 (`--cart-wheel=<n>`, like `--node-id`, sets
`unimoc.cart.wheel` of one process); `--setup-vcan` creates the interface
with sudo, `--help` lists the options. Ctrl+C stops all of them.

With slcan, each yakut process needs its own terminal (`/dev/pts/N`,
`N+1`, ...); the terminal numbers can change when the simulation restarts.
Simulation registers (volatile): `unimoc.sim.shaft_mode` (0 free, 1 imposed
speed), `unimoc.sim.imposed_speed` [rad/s], `unimoc.sim.load_torque` [N m],
`unimoc.sim.dc_link_voltage` [V], `unimoc.sim.external_enable`, and
`unimoc.sim.plant_follows_settings` (the plant takes the motor parameters of
the settings when they are applied).

DC link: by default the simulated DC link is an ideal source at
`unimoc.sim.dc_link_voltage`. A capacitance in `unimoc.sim.dc_link_capacitance`
[F] (refused while the outputs are released; the plant restarts at
standstill) turns it into a capacitor fed by the battery
(`unimoc.sim.dc_link_voltage`, open-circuit) through
`unimoc.sim.battery_resistance` [Ohm] and a contactor
(`unimoc.sim.contactor_closed`). Then the drive's own current moves the DC
link, an open contactor leaves the capacitor alone with the inverter, and a
spinning permanent-magnet motor charges it through the body diodes of the
switched-off bridge once its line-to-line back-EMF exceeds the DC link (an
averaged six-step rectifier), so the overvoltage trip and the regenerative
derating can be exercised. The plant message reports the DC-link voltage.

Motor heating: `unimoc.sim.motor_heating` (bit; refused while the outputs
are released, the plant restarts) heats the simulated winding with the same
two-mass network as the drive's estimate (the factory thermal parameters)
and lets its stator resistance follow the winding temperature;
`unimoc.sim.motor_temperature` [°C] reads the winding temperature of the
plant and sets winding and stator (a motor still warm);
`unimoc.sim.motor_sensor` (bit) fits a motor temperature sensor that reads
the stator temperature of the plant. `unimoc.sim.motor_thermal.C_winding`,
`.C_stator` [J/K], `.R_winding`, `.R_stator` [K/W] set the network of the
simulated motor (factory 150, 1500, 0.4, 0.8) and `unimoc.sim.dead_time` [s,
up to 5 µs] the dead time of the simulated bridge; each restarts the plant
and is refused while the outputs are released.

Deterministic runs: `unimoc.sim.paused` (bit) stops the cycle timer, also
across a settings restart of the controller; then a write of
`unimoc.sim.advance` (natural32, at most 16000 = 1 s) runs that many control
cycles before the response.  `unimoc.sim.cycle_count` and
`unimoc.sim.cycle_period_ns` (62500 at 32 kHz PWM) give the virtual time; the
count restarts with the controller.  A write of 1 to `unimoc.sim.reset`
(refused while the power stage is enabled) puts the plant back to
standstill, the virtual time to 0 and restarts the controller with the
applied settings; register inputs and a pause stay.  A write of
`unimoc.sim.run_until` (natural32, a cycle count at most 16000 ahead) runs a
paused simulation up to that count and stops early after a cycle in which
the power stage left the enabled state (a trip, a lost enable).

While paused, the drive's timeouts (readiness, setpoints, cart commands)
follow the virtual time: the real time of the pause does not count, an
advance does. They are checked between two register writes, so advance in
steps shorter than `unimoc.control.command_timeout` while the drive is
engaged and the readiness is published. The heartbeat, the telemetry and the
other publications stay in real time.

The rotor angle of the controller comes from its observer only (the Hall
fusion is milestone M5/M6 of `docs/hotpath_plan.md`); at standstill the
estimate drifts, so the current loop is meaningful in the controller frame
(telemetry), not yet as a torque on the simulated shaft.

---

## Motor Temperature

The drive estimates the winding temperature without a sensor
(`control::MotorThermalModel`, `docs/motor_thermal_plan.md`): two thermal
masses, the winding (`unimoc.motor.thermal.C_winding` [J/K]) and the stator
with the housing (`.C_stator`), coupled by `.R_winding` [K/W] and cooled to
`.ambient` [°C] through `.R_stator`, heated by the copper losses
3/2 R_s(T) |i|². The stator resistance follows the winding temperature
(copper, 0.393 %/K) from `unimoc.motor.stator.R`, measured at
`unimoc.motor.stator.R_temperature` (default 25 °C). The model steps every
0.1 s in the control thread with the mean |i|² of the observer.

At low speed (`.rs_speed_max`, electrical) and enough current
(`.rs_current_min`) the observer estimates the stator resistance from the
power balance of the rotor frame over windows of 64 ms; the temperature it
stands for pulls the estimate in with the time constant
`.rs_correction_time` (0 off). A drive started with a warm motor thus finds
its temperature once it carries current at low speed. The current limit
falls linearly from `.derate_start` to zero at `.limit`, and with it the
torque limits of `unimoc.cart.DriveStatus` (flag `thermally_derated`,
version 0.2). Where the platform measures the motor temperature (Jacobi: a
10k NTC on PC5; an open or shorted input counts as none), the sensor
corrects the stator mass with `.sensor_correction_time` (0: only reported)
and the bus reports the sensor; otherwise the estimate. The resistance at
the estimated temperature also goes to the flux observer.

The stator resistance estimate rests on the dead-time compensation
(`unimoc.control.dtc.*`, measured by M1): without it a dead time looks like
a hot winding. An estimate outside [ambient − 40 K, `.limit` + 40 K] or more
than 80 K from the model is not used. Read-only registers for the bench:
`unimoc.motor.temperature.winding`, `.stator`, `.rs` (the temperature of the
last resistance estimate; NaN: none) [°C], `.current` [A RMS] and
`.rs_rejected` (the gates refused the last estimate); the cymon
traces 12 to 15 carry the same. The factory thermal parameters are a guess
for the hoverboard hub motor: `scripts/thermal_log.py` logs a heat run and
`scripts/thermal_fit.py` fits the four parameters to it (procedure:
`docs/motor_thermal_plan.md`, section 6).

## NVM-Backed Settings

All settings are aggregated in `unimoc::settings::NvmSettings`
(`lib/settings/nvm_settings.hpp`).  Runtime ownership is provided by
`unimoc::settings::SettingsStore`.  The design is:

- **Validated** by target capability and cross-field checks, before a change
   becomes live and when the stored registers are loaded. Unusable stored
   registers are replaced by the target factory profile.
- **Complete** — every tunable parameter from every controller and observer
  lives in a single flat struct.
- **Live and persistent** — operations change the RAM copy at once (live
  tuning, no flash access). `SettingsOperations::SaveToFlash()` writes only the
  registers that changed since the last load or save, one flash entry per
  register under its Cyphal register name; a register that is back at its
  factory value is erased. It is refused (`kPersistBlocked`) unless the power
  stage is disabled, because a flash write can stall the zero-latency control
  cycle. A register that is not stored has its factory value, so new firmware can
  add registers without invalidating stored settings.
- **Factory motor** — the motor defaults describe the cart wheel: a 6.5"
  36 V hoverboard hub motor with a 3.50-6 pneumatic tyre (15 pole pairs,
  0.15 Ω, 0.35 mH, ψ 23 mWb, k_t 0.52 N m/A, 15 A, current PI at about
  320 Hz). These are typical values, not a measurement of the actual motor;
  the platform profiles leave them as they are and only set the power stage
  limits. The simulation runs this motor too; the sim tests that were written
  for a smaller motor load it from `tests/common/sim_test_motor.hpp`.
- **Platform-agnostic** — the hardware layer supplies an immutable profile and
   a key/value storage adapter. The Zephyr platforms use the settings
   subsystem on ZMS in the `storage_partition` (`hardware/zephyr_common/
   zephyr_settings_storage.cpp`); on `native_sim` that is the flash simulator.
- **Read-only to application code** — control code receives a
   `SettingsSnapshot`; only an explicitly passed `SettingsOperations` capability
   can commit changes.
- **Explicitly serialized** — unit wrappers are encoded through their numeric
   values as little-endian floats, one value per register
   (`lib/settings/settings_registers.hpp`). The C++ object layout is not persisted.

```cpp
#include "hardware_interface.hpp"
#include "settings_store.hpp"

unimoc::settings::SettingsStore settings_store{
      unimoc::hardware::kSettings.GetSettingsProfile(),
      unimoc::hardware::kSettings.GetSettingsStorage()};

const auto load_status = settings_store.Load();
const auto settings = settings_store.GetSnapshot();

// Application consumers receive only a const settings record.
current_control.Init(settings.Get(), timer_clock_hz);

// Operation endpoints such as Cyphal receive the mutation capability.
const auto operations = settings_store.GetOperations();
operations.SetMotorCurrentLimit(unimoc::unit::Current{20.0F});
if (load_status == unimoc::system::SettingsStatus::kStorageError) {
      // Handle a storage failure before enabling the drive.
}
```

The target profile is compiled into the hardware adapter as a `const` object,
so stock parameters and immutable safety capabilities are included in the
firmware image. The writable settings are separate and are never allowed
to raise those capabilities.

---

## Hardware Bring-Up Guide

> **Status:** runs on `native_sim` (ztests `unimoc.sim.cyphal_drive` and
> `unimoc.sim.overcurrent`, the pycyphal integration test); not yet run on the board.  The FSM is driven by
> the commissioning commands (`uavcan.node.ExecuteCommand`) and stepped in the Cyphal thread.  Log lines go to the
> Zephyr log on SEGGER RTT and as `uavcan.diagnostic.Record` on the bus.

`HwStartup` is a step-by-step bring-up wizard for commissioning a new UNIMOC
board.  It verifies the ADC signal chain, gate drivers, and DC-link voltage
measurement **before** any motor is connected, then performs current-sense and
ADC-trigger calibration with the motor attached.  All calibration results are
committed to NVM automatically when the sequence completes.

The FSM **never advances on its own**.  Each step completes its measurement,
logs the result through the Zephyr log, then pauses and waits for the command
CONTINUE before moving on.  This gives you time to review scope
traces and enter external meter readings.

The motor parameters (R, L, flux, Hall offset, inertia) are entered by hand
for now; their measurement is planned as a second assisted flow
(`docs/motor_identification_plan.md`).

**From cypilot** (the operator app): select the drive, open the Control view
and use the **Startup aid** card (take control first). It shows the step and
what to do, takes the meter readings, and asks for the confirmation that the
motor is connected before phase 2. STOP ALL, the E-stop and a lost control
lease abort the run. The commands below are the same over yakut.

While the aid runs it owns the outputs: it releases the power stage itself,
so readiness SLEEP does not stop it. Abort it with the command ABORT,
the emergency stop or a restart.

### Commands and Status

The aid is driven by `uavcan.node.ExecuteCommand` (service 435) with the
codes of `unimoc.drive.CommissioningStatus.0.1`. The answer says at once
whether the action was taken; a refusal carries the reason in the output text
(for example `the step is still measuring`, `engaged: disengage first`,
`outputs not released: external enable missing`).

| Command | Code | Parameter | Effect |
|---------|------|-----------|--------|
| START_STARTUP_AID | `0x0200` (512) | none | starts from IDLE, DONE or FAULT; refused while engaged, while it runs or after an emergency stop |
| CONTINUE | `0x0202` (514) | the confirmation the step needs, else none | next step; refused while the step measures or waits for its reading |
| SET_READING | `0x0203` (515) | `vdc=<V>` or `current=<A>` | an external meter reading in V or A |
| ABORT | `0x0204` (516) | none | FAULT, outputs off; no change when nothing runs |

With yakut (node 42 as an example):

```
y cmd 42 512                       # START_STARTUP_AID
y cmd 42 514                       # CONTINUE
y cmd 42 514 motor-connected       # CONTINUE at CONNECT_MOTOR
y cmd 42 515 vdc=48.2              # SET_READING
y cmd 42 516                       # ABORT
```

The progress is the status message `unimoc.drive.CommissioningStatus.0.1` on
subject 215 (`uavcan.pub.commissioning.id`), published on every change, at
2 Hz while the aid runs and at 0.5 Hz otherwise: the step, its state
(MEASURING, WAITING, NEEDS_READING, DONE, FAILED, ABORTED), what it needs
(a reading, `motor-connected`), the progress of the measurement in %, one bit
per passed and per failed step, and the reason of a fault. Follow it with
`y sub 215:unimoc.drive.CommissioningStatus.0.1`.

### Equipment Required

| Item | Used in step(s) |
|------|-----------------|
| Cyphal/UAVCAN v1 bus + tool (e.g. **Yakut**, **Cymon**) | All steps |
| Oscilloscope (optional but recommended) | PWM_DISABLE, DUTY_FORCE_\* |
| Digital multimeter — DC voltage | DC_LINK_VOLTAGE_CHECK |
| AC/DC clamp-meter (or shunt + oscilloscope) | CURRENT_SENSE_CALIBRATION |
| Motor with UVW + PE leads, motor shaft free to rotate | Phase 2 steps |

---

### Phase 1 — No Motor Connected

> **Caution:** Do **not** connect a motor until the `CONNECT_MOTOR` step
> instructs you to do so.

#### Step 0 — Start the FSM

Power on the drive without a motor connected.  Using your Cyphal tool, send
START_STARTUP_AID:

```
y cmd 42 512
```

The firmware logs:

```
[STARTUP] Hardware bring-up sequence started.
[STARTUP] Phase 1 — NO MOTOR CONNECTED.
[STARTUP] Continue each step with the commissioning
[STARTUP]   command CONTINUE (0x0202)
```

The FSM immediately enters **PWM_DISABLE**.

---

#### Step 1 — PWM_DISABLE

All gate-driver outputs are held at 50 % neutral duty.  The log confirms
the duty is applied and invites you to verify on a scope.

**Action:** Confirm PWM signals are toggling correctly on the scope, then
advance:

```
y cmd 42 514
```

---

#### Step 2 — ADC_OFFSET_CAL

The firmware samples 1024 ADC readings on both current-sense channels
(phases A and B) with zero current flowing and computes the mean offset.

The log reports:

```
[STARTUP] ADC_OFFSET_CAL: offset_a=<value> A, offset_b=<value> A
```

A warning is printed if either offset exceeds `offset_threshold_A` (default
0.5 A).  The results are stored in `StartupResults::adc_offset_a/b` and
written to `NvmSettings::adc_offset_a/b` at the end of the sequence.

**Action:** Review the offsets.  Values > ±0.5 A suggest a hardware problem.
Advance:

```
y cmd 42 514
```

---

#### Step 3 — ADC_NOISE_FLOOR

1024 samples are collected again.  The standard deviation (RMS noise) is
computed for each channel and compared against `noise_threshold_A` (default
0.1 A).

The log reports:

```
[STARTUP] ADC_NOISE_FLOOR: rms_a=<value> A, rms_b=<value> A
```

A warning is printed if noise exceeds the threshold.

**Action:** Review the noise figures.  High noise may indicate a power-supply
or layout problem.  Advance:

```
y cmd 42 514
```

---

#### Steps 4–6 — DUTY_FORCE_LOW / MID / HIGH

Three forced-duty steps (5 %, 50 %, 95 %) check that the gate driver and
bootstrap circuit produce valid PWM across the full duty range.  Each step
holds the duty for 1000 samples, then waits.

The log reports the applied duty:

```
[STARTUP] DUTY_FORCE_LOW: duty=0.05 — verify current/scope. Press NEXT to continue.
[STARTUP] DUTY_FORCE_MID: duty=0.50 ...
[STARTUP] DUTY_FORCE_HIGH: duty=0.95 ...
```

**Action:** Observe gate-drive waveforms or check that the DC-link current
response looks correct for each duty level.  Advance after each step:

```
y cmd 42 514
```

---

#### Step 7 — DC_LINK_VOLTAGE_CHECK

The firmware reads the DC-link voltage ADC channel while the PWM is running.
Before continuing you must enter a reference measurement from a voltmeter;
the status shows NEEDS_READING (DC_LINK_VOLTAGE) until then.

**Action:**

1. Measure the DC-link voltage with a calibrated multimeter.
2. Write the reading:
   ```
   y cmd 42 515 vdc=48.2            # the measured voltage in V
   ```
3. Advance:
   ```
   y cmd 42 514
   ```

The firmware computes `gain_vdc = adc_vdc / vdc` and reports it.  A
warning is printed if the error exceeds `vdc_gain_tolerance` (default 2 %).
The correction factor is stored in `NvmSettings::adc_gain_vdc` at DONE.

---

#### Step 8 — GATE_DRIVER_ENABLE_CHECK

The firmware briefly disables then re-enables the gate-driver enable signal
while measuring the ADC response on the current-sense inputs.  This confirms
that the enable pin is wired correctly and that the gate driver is live.

The log reports:

```
[STARTUP] GATE_DRIVER_ENABLE_CHECK: delta_ia=<value> A — gate driver responding.
```

A warning is printed if the response is smaller than twice the measured noise
floor (gate driver may not be wired or may be faulty).

**Action:** Advance:

```
y cmd 42 514
```

---

#### CONNECT_MOTOR barrier

The aid switches the outputs **off** at this barrier and keeps the logic
running: the run survives connecting the motor, a power cycle would end it
(the drive restarts in IDLE).

> ⚠️ **Before advancing past this step:**
>
> 1. **Connect** the motor (UVW + protective earth) with the outputs off.
>    Keep the logic powered; switch the DC link off only if the logic has a
>    supply of its own. Pulling the external enable while wiring is fine.
> 2. Ensure the motor shaft is **free to rotate**.

The log prints a prominent warning:

```
[STARTUP] !!  PHASE 1 COMPLETE - PREPARE FOR PHASE 2       !!
[STARTUP] !!  The outputs are OFF now.                      !!
[STARTUP] !!    1. CONNECT the motor (UVW + PE). Keep the   !!
[STARTUP] !!       logic powered: a power cycle ends the    !!
[STARTUP] !!       run. ...                                 !!
[STARTUP] !!    2. CONTINUE with motor-connected            !!
```

Then confirm with CONTINUE and the parameter `motor-connected` (a CONTINUE
without it is refused); the aid releases the outputs again at neutral duty
(acknowledging a break of the external enable during the barrier) and starts
phase 2, or goes to FAULT when the external enable is still missing:

```
y cmd 42 514 motor-connected
```

---

### Phase 2 — Motor Connected

> ⚠️ **Caution:** Phase 2 injects live voltages into the motor windings.  An
> over-current (OC) trip limit equal to `oc_fraction × max_phase_current_A`
> (default 10 %) is active throughout.  The FSM transitions immediately to
> FAULT if this limit is exceeded.  Independently, the fast ISR trips the power
> stage at the hard limit `max_phase_current` (foc0 `max-phase-current-amps`: 120 A on Jacobi, 60 A
> with the legacy 4850 power board on the NUCLEO-H743ZI) and latches a
> fault until it is cleared.

---

#### Step 10 — PHASE_ADC_ALIGNMENT

The firmware sweeps the ADC trigger offset by ±5 µs in 0.5 µs steps
(21 positions) while injecting a small voltage, measuring the current-sense
noise at each position.  The injection is that of step 11 (`v_cal_fraction`,
0.2 % duty on the alpha axis, about 1 A in a 0.1 Ohm motor at 48 V).

In every step of a run the phase currents are checked against 10 % of the
hardware current limit (`oc_fraction`): a current in phase 1 means a motor is
still connected, and the run goes to FAULT.  The position with the lowest noise is selected as the
optimal ADC sampling instant.

The log reports:

```
[STARTUP] PHASE_ADC_ALIGNMENT: best_pos=<n>, optimal_ticks=<value>
[STARTUP] Suggest writing adc_trigger_offset=<value> to hardware HAL.
```

The optimal offset is stored in `StartupResults::adc_trigger_offset_optimal`
for the application to commit to the hardware timer configuration.

**Action:** Note the suggested `adc_trigger_offset` value.  Advance:

```
y cmd 42 514
```

---

#### Step 11 — CURRENT_SENSE_CALIBRATION

A small voltage (fraction `v_cal_fraction` of V_dc, default 0.2 %) is forced
on the α-axis to produce a small but measurable current.  The firmware reads
the phase-A ADC while a reference clamp-meter provides the true current.

**Action:**

1. Attach a clamp-meter (or calibrated shunt + scope) to phase A.
2. Write the clamp-meter reading:
   ```
   y cmd 42 515 current=0.85        # the clamp-meter reading in A
   ```
   The reading may come before or after the measurement; the status shows
   NEEDS_READING (PHASE_CURRENT) once the step has measured without it.
3. The firmware computes `gain_a = (adc_mean_ia - adc_offset_a) / current`
   (phase B against `-current / 2`) and reports it; the stored correction
   is `adc_gain_a = 1 / gain_a`.
   A warning is printed if the error exceeds `gain_tolerance` (default 5 %).
4. Advance:
   ```
   y cmd 42 514
   ```

The gain correction factors are stored in `NvmSettings::adc_gain_a` and
`adc_gain_b` at DONE.

> **Note:** CONTINUE is refused until the reading is there (`the step needs
> its meter reading`); ABORT ends the run without a gain correction.

---

### Calibration Results and NVM Commit

When the sequence reaches **DONE** the firmware automatically commits the
calibration through its authorized `SettingsOperations` capability:

1. Builds one candidate settings record containing:

   | NvmSettings field | Source |
   |---|---|
   | `adc_offset_a` | Mean phase-A ADC reading at zero current |
   | `adc_offset_b` | Mean phase-B ADC reading at zero current |
   | `adc_offset_c` | Mean phase-C ADC reading at zero current |
   | `adc_gain_vdc` | `1 / gain_vdc` computed in DC_LINK_VOLTAGE_CHECK |
   | `adc_gain_a` | `1 / gain_a` computed in CURRENT_SENSE_CALIBRATION |
   | `adc_gain_b` | `1 / gain_b` computed in CURRENT_SENSE_CALIBRATION |
   | `adc_gain_c` | `1 / gain_c` computed in CURRENT_SENSE_CALIBRATION |

   The control cycle applies them to every sample from the next settings
   restart (the next engage): `i = (i_raw - adc_offset) * adc_gain` per phase,
   `v = v_raw * adc_gain_vdc`. The aid itself measures the raw samples, so a
   second run measures from scratch instead of correcting the first.

2. Validates the candidate and applies it to the live settings as one
   transaction. A rejected candidate leaves the active settings unchanged and puts
   the startup FSM into `FAULT`. The calibration is not written to flash: save it
   with `SettingsOperations::SaveToFlash()` once the power stage is disabled.

3. Prints a full summary to the Zephyr log:
   ```
   [STARTUP] HARDWARE STARTUP AID — SUMMARY
   [STARTUP]   PWM_DISABLE:               PASS
   [STARTUP]   ADC_OFFSET_CAL:            PASS
   ...
   [STARTUP] adc_offset_a  = 0.012 A
   [STARTUP] adc_offset_b  = -0.007 A
   [STARTUP] gain_vdc      = 1.003
   [STARTUP] gain_a        = 0.997
   [STARTUP] adc_trig_opt  = 176 ticks
   [STARTUP] NVM calibration fields updated.
   ```

Individual step results can also be read back at any time via:

```
unimoc.startup.results      # uint8 array; 1=pass, 0=fail/pending per step index
unimoc.startup.gain_a
unimoc.startup.gain_b
unimoc.startup.gain_vdc
unimoc.startup.adc_offset_a
unimoc.startup.adc_offset_b
```

---

### Aborting or Recovering from FAULT

To **abort** the sequence at any time, send ABORT:

```
y cmd 42 516
```

The FSM enters FAULT and disables the power stage; the drive releases the
forced duties and returns to its control loop. ABORT when no run is active
changes nothing, so a tool may abort every drive on a stop.

To **restart** from scratch after a fault or abort, send START_STARTUP_AID:

```
y cmd 42 512
```

This resets all accumulators and results, then re-enters PWM_DISABLE from the
beginning.

---

## Motor Identification

The drive measures the electrical data of a PMSM at standstill and its flux
linkage by a coast-down
([docs/motor_identification_plan.md](docs/motor_identification_plan.md),
milestones I0 to I3). Run it after the startup aid, disengaged, with the
nameplate current limit in `unimoc.motor.limits.i_max`; the motor may jerk
once while it aligns, the shaft need not be locked for M1 and M2. M3 spins
the motor: it runs only when requested and only once the operator confirmed
the free shaft.

| Command | Code | Parameter | Effect |
|---------|------|-----------|--------|
| START_IDENTIFICATION | `0x0201` (513) | `M1`, `M2`, `M3` or a list such as `M1,M2,M3` (empty: `M1,M2`) | releases the outputs and runs the measurements; refused while engaged, while the startup aid runs or after an emergency stop |
| CONTINUE | `0x0202` (514) | `shaft-free` | M3 waits for it (state WAITING, needs SHAFT_FREE), then spins the motor up |
| ABORT | `0x0204` (516) | none | ends the run with the outputs off |

- **M1, stator resistance and dead time:** a d current at five levels of each
  sign (10 % to 50 % of the current limit) at 0, 120 and 240 degrees
  electrical, without the dead-time compensation; the regression
  u = R i + U_dt sign(i) gives R from the slope and the dead time from the
  step at zero. The three slopes must agree within 10 %. The dead time is a
  time (`unimoc.control.dtc.dead_time`); the compensation takes its share of
  the period at the PWM frequency the timer runs, also the automatic one
  (`unimoc.control.pwm_frequency` 0, chosen from the inductance).
- **M2, L_d and L_q:** a d bias of 20 % of the limit at angle 0, the current PI
  frozen, a sine at f_pwm / 64 (500 Hz at 32 kHz PWM) on the d axis, then on
  the q axis, its amplitude scaled until the current answers with 10 % of the
  limit; the impedance U / I gives L from its imaginary part, its real part
  must agree with R of M1 within 20 %.
- **M3, psi_PM by coast-down (shaft free, at rest):** after the confirmation a
  q current of 30 % of the limit aligns the rotor at a forced angle and an I/f
  ramp (half the forward speed limit in 5 s) spins it up until the back-EMF
  estimate |u - R i - j omega L i| reaches 25 % of the DC link line to line
  for about 0.1 s (at most half the speed limit). Then all switches open and
  the motor coasts: the phase-voltage sense measures the back-EMF, the
  frequency of each electrical period from the zero crossings and its mean
  magnitude, so psi = |e| / omega needs neither the pole pairs nor R or L.
  The periods above 10 % of the start speed count; it passes with at least
  three within 3 % of their mean. The run ends when the speed fell below
  10 % of the start, when the shaft turns the other way, at standstill or
  after 60 s; the outputs stay off.

The progress is the commissioning status message with procedure
IDENTIFICATION (step 1 M1, 2 the d axis, 3 the q axis, 6 M3, 4 DONE, 5 FAULT),
the results are read-only registers, NaN until measured:
`unimoc.identify.result.R`, `.dead_time`, `.dead_time_voltage`, `.L_d`,
`.L_q`, `.L`, `.R_ac` (the M2 check), `.flux_pm` and `.flux_pm_spread` (the
M3 check). The run writes no setting; apply the
reviewed values to `unimoc.motor.stator.R`, `unimoc.motor.pmsm.L_d`, `.L_q`,
`unimoc.motor.stator.L`, `unimoc.motor.pmsm.flux_pm` and `unimoc.control.dtc.dead_time` (APPLY_IDENTIFICATION,
the gains and the cypilot card follow, milestone I6). Every wait of the run
is counted in control cycles, so it takes the same virtual time in a paused
simulation. Not run on the board yet; M3 needs a bench check of the
gate-driver idle levels (both gates of a leg low while MOE = 0) and of the
phase-voltage sense with open terminals first.

```
y cmd 42 513 M1,M2                 # START_IDENTIFICATION
y r 42 unimoc.identify.result.R
y cmd 42 513 M3                    # coast-down: the motor spins
y cmd 42 514 shaft-free            # CONTINUE once the shaft turns freely
y r 42 unimoc.identify.result.flux_pm
```

---

## Getting Started

### Building Firmware (Zephyr)

Requirements: Zephyr 4.5.0 with the Zephyr SDK 1.0.1 (`arm-zephyr-eabi`),
CMake ≥ 3.28 (Zephyr's minimum since 4.5), Ninja, Python 3 with `west`.  On Windows, run the build in WSL2.
The setup steps are in [`docs/zephyr_workflow.md`](docs/zephyr_workflow.md).

Run these from the west workspace root, which contains `unimoc/` and `zephyr/`:

```bash
# Linux host simulation (native_sim)
west build -b native_sim/native/64 unimoc/apps/drive -d unimoc/apps/drive/build/sim

# Jacobi, 36 V / 45 A drive (STM32H743VI)
west build -b unimoc_jacobi unimoc/apps/drive -d unimoc/apps/drive/build/jacobi

# STM32H7 platform on a NUCLEO-H743ZI (bring-up for Jacobi)
west build -b nucleo_h743zi unimoc/apps/drive -d unimoc/apps/drive/build/h743

# The vehicle dynamics controller (VDC): simulation and NUCLEO-H743ZI
west build -b native_sim/native/64 unimoc/apps/vdc -d unimoc/apps/vdc/build/sim
west build -b nucleo_h743zi unimoc/apps/vdc -d unimoc/apps/vdc/build/h743

```

Jacobi (`boards/unimoc/jacobi/`) is the H7 redesign of the hardware_4850 logic
board without the fourth half bridge, with its own power board. The layout is
routed (rev 0.3, Tecnologic/unimoc_jacobi) and the devicetree matches its
netlist; the board is not built yet.

The NUCLEO-H743ZI build (`hardware/zephyr_stm32h7`, pins in
`apps/drive/boards/nucleo_h743zi.overlay`) runs on the bench: the M0 timing
(2026-11-03), the Cyphal node, the settings and the firmware update
(2026-11-09); the motor through the 4850 power board is next. It
runs the core at 400 MHz, the limit of silicon rev. Y of the first Nucleo
revision; PE15 (TIM1_BKIN) is the external enable and has to be tied to 3V3
to release the outputs. The log is on the ST-LINK virtual COM port.

### Running the Tests

All tests run under twister on `native_sim`; there is no hosted test build.
`tests/lib/<library>/` (ztest) covers the libraries, `tests/sim/` (ztest) runs
the application core against the simulated drive, `tests/vdc/` the VDC node on
an in-memory bus, and `tests/integration/cyphal_sim/` and `vdc_sim/` (pytest
with pycyphal) drive the running simulations of the drive and the VDC over
Cyphal. From the west workspace root:

```bash
# All scenarios on native_sim, unimoc_jacobi and nucleo_h743zi, with clang-tidy as static analysis (as in CI)
unimoc/scripts/twister_sca.sh

# clang-format check of all C/C++ sources (--fix to apply)
unimoc/scripts/check_format.sh

# pycyphal integration tests of the simulation (needs scripts/requirements-cyphal-tools.txt)
west twister -T unimoc/apps/drive -p native_sim/native/64 --scenario unimoc.app.drive.cyphal_integration
west twister -T unimoc/apps/vdc -p native_sim/native/64 --scenario unimoc.app.vdc.cyphal_integration

# One suite without static analysis, while iterating
west twister -T unimoc/tests/lib/motor_control -p native_sim/native/64
```

Prebuilt firmware: every CI run uploads the Jacobi image (`unimoc-jacobi`), the NUCLEO-H743ZI
image (`unimoc-nucleo_h743zi`) and the
`native_sim` executable (`unimoc-native_sim`) as artifacts of the
[Zephyr workflow](https://github.com/Tecnologic/unimoc/actions/workflows/ci-zephyr.yml).
Releases (below) attach the same files with checksums, the twister report and
the API documentation.

### Releases

A release is made by merging a pull request from `develop` into `main` (merge
commit). Nothing is tagged by hand ([docs/release_plan.md](docs/release_plan.md)):

- The version is in the Zephyr version file `apps/drive/VERSION`. While the
  `develop` to `main` pull request is open, the *Release prepare* workflow
  commits the next version and `CHANGELOG.md` to `develop` and comments the
  release on the pull request. The label `release-as:X.Y.Z` forces a version.
- Versions follow [semantic versioning](https://semver.org) and come from the
  [conventional commits](https://www.conventionalcommits.org) of the squash
  merges into `develop` (the pull request title is checked):

  | Title | Version (below 1.0) |
  |---|---|
  | `fix: ...`, `perf: ...`, `refactor: ...` | patch |
  | `feat: ...`, `feat!: ...` | minor |
  | `docs:`, `test:`, `ci:`, `build:`, `chore:` | none |

  A change of the DSDL types or of register and subject IDs is always `feat!`
  or `fix!`, because it changes the bus protocol.
- The merge runs the Zephyr workflow on `main`. After the tests and all
  firmware builds passed, its `release` job creates the tag `vX.Y.Z` and the
  GitHub release with the change log and every build (Jacobi, `native_sim`,
  later ones), `SHA256SUMS`, the twister report and the Doxygen HTML. The
  release is a step of that CI run, so the badge of `main` shows it.

`twister_sca.sh` needs `clang-tidy` (LLVM 18) and CodeChecker
(`pip install codechecker`) in addition to the Zephyr setup;
`check_format.sh` needs exactly clang-format 22.1.1
(`pip install clang-format==22.1.1`).

### Generating the API Documentation

Requirements: Doxygen and Graphviz (`dot`).

```bash
mkdir -p build && doxygen docs/Doxyfile
```

The generated HTML documentation is placed in `build/doxygen/html/` and
contains only UNIMOC-owned C++ code.

---

## Contributing

Contributions are welcome, also small or rough ones (see [License](#license)
for why). Please:

1. Fork the repository and create a feature branch.
2. Follow the existing code style (`.clang-format` is provided).
3. Add ztest coverage for new algorithm headers in `tests/lib/`.
4. Run `scripts/check_format.sh` and `scripts/twister_sca.sh` before opening a
   pull request — CI runs the same two steps.
5. Open a pull request against `main`.

---

## License

UNIMOC is released under the **Apache License 2.0** (since 2026-11-29;
GPL-3.0-or-later before). See the [`LICENSE`](LICENSE) file for the full
text. The hardware of the cart (Jacobi, Zuse, Drais) is released under the
CERN Open Hardware Licence v2, permissive (CERN-OHL-P-2.0), in its own
repositories.

### Why permissive

Use it, copy it, build it into your own product, commercial or not: that is
what the licence is for, and you owe nothing back. The code is not secret
know-how; much of it was written together with AI tools, and protecting it
is worth less than making it easy to use.

If you add a feature or fix a bug, a pull request is very welcome, even a
rough one. If you would rather not share it, that is fine too: a good idea
we see in use gets rebuilt here, and maybe better. Either way the project
gains, so just open a pull request.
