# UNIMOC Project Glossary

Document for consistent language in code, documentation, reviews,
and agent instructions. Use the preferred terms below unless a protocol or
external API requires different wording.

## Project Terms

| Preferred term | Meaning and usage |
|---|---|
| **UNIMOC** | The complete project: portable motor-control library plus firmware and hardware integrations. |
| **drive** | One physical motor-control device, including its power electronics, controller, firmware, and motor interface. |
| **controller** | A software control algorithm or, when the context is explicit, the drive electronics. Prefer **drive** for the complete device. |
| **motor** | The electromechanical machine being controlled. Do not use **motor** for the drive electronics. |
| **portable library** | The HAL-free code in `lib/`, intended to work on the host and on embedded targets. |
| **firmware** | A Zephyr application in `apps/` (`apps/drive/`, `apps/vehicle/`) and the code it builds from `src/`, `hardware/`, and `boards/`. |
| **VDC** | The vehicle dynamics controller: the **vehicle** node, the central node of the cart that arms the wheel drives and sends them the wheel command (`apps/vehicle/`, `src/vdc/`, `lib/vehicle/`; `docs/system_plan.md`, section 5.3); in the e-bike build the controller of an e-bike. Its registers are `unimoc.vehicle.*`. Not a drive. |
| **node kinds** | The kinds of nodes on the bus and the namespaces of their application registers: **drive** (Jacobi, also the pedal generator), **vehicle** (Zuse, `unimoc.vehicle.*`), **battery** (Volta, `unimoc.battery.*`, planned), **throttle** (Drais, `unimoc.throttle.*`, planned) (`docs/cyphal_interface.md`). |
| **Zephyr** | The RTOS that runs the firmware. It is the primary OS for everything outside the hot path. |
| **twister scenario** | One test application under `tests/` (or an application of `apps/`) with a `testcase.yaml`, built and run by Zephyr's twister (ztest on `native_sim`, build-only on `unimoc_jacobi`, `unimoc_zuse` and `nucleo_h743zi`). |
| **SCA** | Zephyr static code analysis; here clang-tidy through CodeChecker (`scripts/twister_sca.sh`). |
| **native_sim** | Zephyr's Linux simulation target. It runs the firmware application against the PMSM plant on the host. |
| **unit type** | A `unit::Unit` of `lib/units/units.hpp` (`Current`, `Voltage`, ...): a `float` with a period and a **dimension**. Prefer it to a raw `float` for every physical quantity. |
| **dimension** | The exponents of kg, m, s, A, K and rad of a unit type. Products and quotients derive it at compile time, so rad/s and Hz are different types and a gain has the type of its formula. Torque is N m/rad and inertia kg m^2/rad^2; the **electromechanical coupling** drops one radian where the electrical and the mechanical side meet (rad/s times Wb is V, Wb times A is N m/rad). |
| **hardware layer** | Platform-specific code that connects the portable library to ADCs, PWM, timers, NVM, gate drivers, and other peripherals. Its platform is `zephyr_stm32h7` or `zephyr_sim`. |
| **Jacobi** | The 36 V / 45 A drive (100 A peak phase current, 60 V FETs): the STM32H743 redesign of the hardware_4850 logic board with its own power board (Tecnologic/unimoc_jacobi), built with `-b unimoc_jacobi`. Drive hardware is named after pioneers of electric drives (`docs/system_plan.md`). |
| **Zuse** | The planned VDC board (`docs/zuse_plan.md`): an STM32H7 with the IMU, the steering angle, the universal port, display, lights and E-stop sense connections. Until it exists the VDC runs on the NUCLEO-H743ZI and `native_sim`. |
| **Drais** | The planned pedal unit, the **throttle** node: an STM32G473CBT6 node that publishes the pedal state of two three-wire Hall pedals; no hot path, a Cyphal update staged in RAM (`docs/zuse_plan.md`, section 6). |
| **Gramme** | The planned pedal generator: a Jacobi (later Barlow) with a motor on the pedal cranks, a plain drive that the VDC runs as a generator (rider law in the VDC, the DC-link limit and the clamp in the drive); no board or firmware of its own (`docs/system_plan.md`, section 7.2.3). |
| **role** | What a vehicle node was built for (`cart`, or `ebike` with `CONFIG_UNIMOC_EBIKE`), fixed by the build and reported by the read-only register `unimoc.vehicle.role`. A drive has no role: the vehicle decides whether it drives a wheel, the pedal generator or an e-bike. |
| **Gutenberg** | The display: a WT32-SC01 Plus (ESP32-S3) with a Zephyr firmware, a Cyphal node on RS-485 to the VDC over Cyphal/serial, not on the CAN bus (`docs/zuse_plan.md`, section 4). |
| **aux net** | The 12 V auxiliary supply of the VDC, the display, the sensors and the lights; a DC/DC without MCU. The drives have their own supply from the DC link (`docs/zuse_plan.md`, section 3). |
| **plant** | The simulated motor with its inverter, shaft and position sensor (`MotorSimulation` in `lib/sim/`). The firmware controls it on `native_sim`, including the ztest scenarios in `tests/sim/`. |
| **winding temperature estimate** | The temperature of the motor winding from the two-mass thermal model of the copper losses (`control::MotorThermalModel`), corrected at low speed by the measured **stator resistance** (`docs/motor_thermal_plan.md`). It derates the motor current and sets R_s(T) of the battery current estimate. |
| **power stage** | The inverter output stage behind `PowerStageInterface`: enable, disable, trip, and a latched fault. |

## Runtime Terms

| Preferred term | Meaning and usage |
|---|---|
| **hot path** | The FOC work that runs in zero-latency IRQs: the sample ISR and its control step. Only this runs at zero latency. |
| **zero-latency IRQ** | An interrupt that bypasses the Zephyr scheduler and kernel locking (`IRQ_ZERO_LATENCY`). It may not call kernel APIs, log, or lock. |
| **sample ISR** | The end of the injected ADC sequence (JEOS), once per half PWM period. It checks the raw currents and the DC link against the trip limits; after a valley sample (at divider 1 after every sample) it calls the control step. |
| **control step** | The fast current control of one sample, every `control_divider` PWM half periods: Park, PI, inverse Park, SVM, duties into the CCR preload, taken over at the next boundary (divider 1) or the next peak (divider 2, 4, 8). `CurrentControlIsr::OnSample()` in code. |
| **low-side shunts** | Current sensing with a shunt in the source of each low-side switch (`settings::CurrentSense::kLowSide`, foc0 `current-sense = "low-side"`): valid only while that low side conducts. The STM32H7 runs PWM mode 2 so the valley sample is the middle of the low-side pulses; no control step every half period, and the duty is capped at 1 − f_pwm · `min_low_side_time`. Jacobi has inline sensors. |
| **control divider** | PWM half periods per control step (1: every peak and valley, 2: every valley, 4, 8; `unimoc.control.divider`, 0 the smallest the board's `max_control_frequency` allows). `settings::ResolveControlTiming()` resolves it with the PWM frequency. |
| **control cycle** | A power of two of control steps (at most 16 kHz), the period of the observer. The last step of a cycle hands its record (samples, mean current and voltage) to the observer. |
| **PWM suggestion** | The lowest PWM frequency from 20 kHz on whose ripple (0.15 V_dc / (L f)) stays within 30 % of `motor_i_max`; `pwm_frequency` 0 runs it, `unimoc.timing.pwm_suggestion` reports it. |
| **hot-path interface** | `hardware/hot_path_interface.hpp`: the hardware access of the control step (`hot_path::GetSample`, `SetDuties`, `TripPowerStage`) and the two handlers the platform calls (`SampleHandler`, `ObserverHandler`). Bound at link time per platform, no function pointers. |
| **observer** | The flux observer, Kalman filter and Hall fusion after each control cycle, in a software-pended normal-priority interrupt. It hands the control steps the angle reference of the next cycle. `SlowUpdate` in code. |
| **Zephyr thread** | Any work outside the zero-latency IRQs: logging, the Cyphal thread, settings, and startup sequencing. |
| **trip** | An overcurrent or fault stop that switches the power stage off. A trip latches a fault until it is cleared. |
| **dead time** | The gap between the switching edges of a half-bridge that prevents shoot-through. It is set in the `foc0` devicetree node. |

## Motor-Control Terms

| Preferred term | Meaning and usage |
|---|---|
| **FOC** | Field-Oriented Control: control of motor currents in a rotating `d/q` reference frame. |
| **PMSM** | Permanent-Magnet Synchronous Motor. Includes surface-mounted and interior permanent-magnet motors. |
| **IPMSM** | Interior Permanent-Magnet Synchronous Motor. Use when discussing saliency (L_d differs from L_q, MTPA). |
| **ASM** | Asynchronous Motor, also called an induction motor. Use **ASM** in code and project documentation. |
| **EESM** | Electrically Excited Synchronous Machine, or wound-rotor synchronous motor. |
| **stator** | The stationary electrical part of the motor. Stator resistance, inductance, voltage, and current use the stator terminology. |
| **rotor** | The rotating part of the motor. Rotor flux, rotor angle, rotor speed, and EESM excitation use the rotor terminology. |
| **phase current** | Current in a physical motor phase, normally `a`, `b`, or `c`. |
| **d/q current** | Current components after transforming the phase quantities into the rotating rotor reference frame. Prefer `i_d` and `i_q` when the axes matter. |
| **electrical angle/speed** | Angle or speed in the electrical reference frame. It includes the motor pole-pair relationship. |
| **mechanical angle/speed** | Physical shaft angle or speed. Do not call it electrical unless it has been transformed. |
| **stator reference** | The stationary `alpha/beta` reference frame. |
| **rotor reference** | The rotating `d/q` reference frame. |
| **SVM** | Space Vector Modulation, the modulation step that converts voltage demand into phase duty cycles. Use **SVPWM** when referring to the PWM method in prose. |
| **field weakening** | Reducing effective air-gap flux or `i_d` to keep the demanded voltage within the available DC-link voltage at higher speed. |
| **MTPA** | Maximum Torque Per Ampere, the current-reference strategy used primarily for salient PMSM control. |

## Control-Loop Terms

| Preferred term | Meaning and usage |
|---|---|
| **setpoint** | An external command received at the system boundary, normally through a Cyphal subject. Setpoints are runtime inputs and are not persisted. |
| **reference** | An internal desired value used by a control loop, such as a `d/q` current reference or rotor-angle reference. |
| **measurement** | A value directly obtained from hardware or a sensor, such as phase current or DC-link voltage. |
| **estimate** | A value calculated by an observer from measurements and a model. |
| **hot-path interface** | `hardware/hot_path_interface.hpp`: the hardware access of the control step (`hot_path::GetSample`, `SetDuties`, `TripPowerStage`) and the two handlers the platform calls (`SampleHandler`, `ObserverHandler`). Bound at link time per platform, no function pointers. |
| **observer** | An algorithm that estimates an unmeasured state, such as rotor angle, speed, or flux. It does not directly command the inverter. |
| **controller** | An algorithm that compares a reference with a measurement or estimate and produces a control output. |
| **inner loop** | The fast current or torque loop that remains active across the outer control modes. |
| **outer loop** | The speed or position loop that generates a torque or current reference. |
| **control mode** | The active outer-loop selection: `TORQUE`, `SPEED`, or `POSITION`. |
| **torque mode** | Direct torque or `q`-axis current command without a speed or position outer loop. |
| **speed mode** | A speed PI loop that generates the torque/current demand. |
| **position mode** | A cascaded position and speed loop. It requires a homed position tracker. |
| **external trajectory** | Position mode with position, velocity (and torque) from a master that plans the motion; the drive follows with speed and torque feedforward. |
| **planned move** | Position mode with a position alone: the drive plans a trapezoidal speed profile within the positioning speed, acceleration and torque limits (`control::TrapezoidProfile`). |
| **drive time** | The clock of the drive's timeouts and ramps (`DriveNode::Spin(now_us, drive_us)`, `CyphalPlatformDriveTimeUs()`). On the board it is the uptime; in the simulation it leaves out the real time of a pause and adds the virtual time advanced while paused. The heartbeat and the publication periods stay in real time. |
| **forced angle** | An electrical angle (fixed or a ramp) that `SlowUpdate` writes into the angle buffers instead of the observer's estimate, for the motor identification. |
| **measurement window** | A number of control cycles over which `SlowUpdate` sums the means and the injection phasors for the motor identification (`RequestWindow()`, `TakeWindow()`). |
| **homing** | The process of finding and latching the machine's mechanical zero position. |
| **fault** | A state in which operation must be stopped or limited because a safety or validity condition failed. Use `FAULT` for the enum/state name. |

## Network And Configuration Terms

| Preferred term | Meaning and usage |
|---|---|
| **Cyphal** | The network protocol used by UNIMOC. Write **Cyphal (UAVCAN v1)** when introducing it; use **Cyphal** afterward. |
| **node** | One networked drive on the Cyphal bus. |
| **node ID** | The numeric Cyphal identity in the range `1..127`; `0` in `uavcan.node.id` means that plug-and-play allocation is requested. |
| **register** | A named entry accessed through the Cyphal register service: a persistent setting, a port-ID, a read-only type name or a volatile simulation input. |
| **subject** | A Cyphal publish/subscribe data channel. Use **input subject** for a subscribed command and **output subject** for published telemetry. |
| **service** | A Cyphal request/response interaction, distinct from a subject. |
| **setpoint subject** | An input subject carrying a runtime command such as torque, speed, position, or excitation. |
| **telemetry** | Runtime output published by the drive, such as estimated angle, speed, current, or DC voltage. |
| **NVM** | Non-volatile memory used to retain configuration across power cycles. Use `NvmSettings` for the aggregate settings type. |
| **persistent setting** | A configuration value exposed through a register. It is live in RAM at once and reaches flash only through an explicit save. |
| **live settings** | The RAM copy of `NvmSettings` that the controller uses and that live tuning changes without any flash access. |
| **save gate** | The `SettingsSaveGate` that allows writing settings to flash only while the power stage is disabled. |
| **runtime value** | A value used during operation but not retained in NVM, such as a setpoint or telemetry sample. |
| **factory default** | The value of a register that is not stored: the factory profile of the platform. A register at its factory value is erased from flash on save. |
| **engaged** | The drive state in which the power stage is released for the setpoint. Entered on readiness `ENGAGED` (`reg.udral.service.common.Readiness`, on the drive's own subject, 1024 + node-ID by default), left on `SLEEP`/`STANDBY`, a readiness timeout, a trip or a power stage fault. Use **disengaged** for the opposite, not "disarmed". |
| **outputs open** | All switches of the bridge off (disengaged, tripped, the coast of M3). The terminals then carry the back-EMF alone; on a platform with a **phase-voltage sense** the observer follows the **coasting** motor from it, so the next engage starts from the right angle and speed. Use "coast" for the motor turning with the outputs open. |
| **re-arm** | After a trip or fault while engaged, the drive engages again only after a readiness other than `ENGAGED`. |
| **command timeout** | `unimoc.control.command_timeout`: the drive disengages without readiness and falls back to zero current without setpoints for longer than this time. |
| **cart drive** | A drive that follows the wheel command of the vehicle dynamics controller (**VDC**). It becomes one with the first wheel command after the engage and stays one until it disengages (`src/drive/cart_control.*`). |
| **wheel command** | `unimoc.cart.WheelCommand`: the torque of every wheel from the VDC; a drive takes the entry of `unimoc.cart.wheel`. Torques and speeds of the cart messages are in the **cart frame** (positive drives the cart forward); `unimoc.cart.reversed` maps it to the rotor frame. |
| **stop** | The cart drive mode without the VDC and the pedal state (or after a bus-off): the drive brakes the cart to standstill with `unimoc.cart.stop_torque`, as far as the DC-link and battery limits allow, then disengages. |
| **limp-home** | The cart drive mode without the VDC: the torque comes from the pedal state, brake pedal first, ramped and limited to `unimoc.cart.limp_home_torque`. The readiness timeout waits meanwhile; the VDC takes over again only at standstill. |
| **e-bike control** | The torque request and the engagement of the VDC in the e-bike build (`src/ebike/ebike_control.*`, `VdcNode::AttachEbike()`): it combines the **pedal observer**, the **assist law** and the display link and asks for the drives **on demand**; the drives stay plain drives on the bus. |
| **accelerator control** | The local control of a drive (`src/drive/accelerator_control.*`, `unimoc.accel.mode`): the torque from the accelerator, the brake lever braking regeneratively; it engages the drive on demand while the bus does not own it. |
| **board inputs** | The slow inputs of the drive board (`hardware/board_inputs_interface.hpp`): power board detect, gate driver supply, accelerator, brake lever. The board is **ready** while they allow the engage; otherwise the power stage reads `BLOCKED`. |
| **pedal observer** | `ebike::PedalObserver`: crank angle and cadence from the cadence pulses (Kalman filter), the pedal torque averaged over half a crank revolution (no pedal-stroke ripple) and the pedal power. Its torque offset follows the reading at standstill within a small window. |
| **assist level** | The base assist ratio selected on the display (0 is off; `unimoc.vehicle.ebike.gain_1` to `gain_5`). The **assist ratio** is motor power over pedal power, raised exponentially with the pedal power. |
| **engage on demand** | The e-bike asks for the engaged drives only while the crank turns at an assist level above 0 and for the engage hold afterwards; a fault latches it off until the pedals stood still (**re-arm** by the pedals). |
| **bus-off** | The CAN fault confinement state in which a controller leaves the bus (`cyphal::CanBusState`). The controller recovers on its own; the drive treats a bus-off as the loss of every cart input. |
| **CAN interface** | One CAN connection of a node behind `cyphal::CanMedia`: a CAN controller (FDCAN, SocketCAN) or the slcan pseudo terminals of the simulation. Several interfaces are redundant interfaces of one node. |
| **DSDL** | The Cyphal data type definitions. Standard types come from the OpenCyphal public regulated data types, UNIMOC types from `dsdl/unimoc/`; Nunavut generates their C serialization. |
| **trace** | A recording of drive signals over Cyphal with cymon (`src/trace/`, `lib/cymon`). Use **trace variable** for one registered float signal and **telemetry** for the periodic `unimoc.drive.Telemetry` subject, not "trace". |
| **capture** | One cymon recording: up to `CONFIG_UNIMOC_TRACE_CHANNELS` trace variables, a sample period that is a multiple of the control cycle, a pre-trigger part and the samples after the trigger, read back with `cymon.ReadSamples`. |
| **trigger** | The condition that ends the pre-trigger part of a capture: rising, falling, hysteresis or immediate on one trace variable, or a `cymon.TriggerEvent` of another node. |
| **firmware update** | `BEGIN_SOFTWARE_UPDATE` with the image path: the drive reads the image with `uavcan.file.Read` from the node that sent the command into the **update bank** (slot 1 of MCUboot in flash bank 2; a RAM buffer on `native_sim`) and checks its **image header** (magic `UNIM`, version, payload size, board name, CRC32; `lib/cyphal/firmware_image.hpp`; the payload behind it is the signed MCUboot image). A checked image that is newer than the running one is requested as a **test swap**: after the next restart MCUboot runs it on trial, and it must confirm itself or the old image comes back. The state is in `unimoc.update.*`; the drive does not engage while it downloads. |
| **slcan** | The Lawicel ASCII serial-line CAN protocol; the simulation offers it on pseudo terminals for tools on hosts without `vcan`. |

## Unit Boundaries

Calculations stay in unit types (**unit type**, **dimension**). A raw `float`
appears only where the value leaves or enters the typed world. Each boundary
converts in one place, in the base unit (period 1: A, V, rad, rad/s, N m/rad,
s), and keeps its count in `scripts/unit_escapes_baseline.txt`
(`check_unit_escapes.py`). Anything else that unwraps a unit is a defect, not
a boundary.

| Boundary | Where | What crosses |
|---|---|---|
| **Bus (DSDL)** | `src/drive/drive_node.cpp`, `src/drive/commissioning.cpp`, `hardware/zephyr_sim/cyphal_platform.cpp` | `unimoc.drive.Telemetry`, `unimoc.sim.Plant`, the `uavcan.si.*` setpoints and the sim inputs: `float32` fields in base units, the electrical angle wrapped to [0, 2 pi). The cart messages (`unimoc.cart.*`) use `float16` fields in base units. |
| **Registers** | `lib/settings/settings_registers.hpp`, `src/drive/settings_register_provider.cpp` | A unit setting is one `real32` register in its base unit (`EncodeRegisterValue()`/`DecodeRegisterValue()`). |
| **Traces** | `src/trace/trace_signals.cpp`, the plant trace in `hardware/zephyr_sim/hardware_interface.cpp` | The cymon float mirror: one `float` per trace variable, sampled after the control cycle. |
| **ADC and timer counts** | `hardware/zephyr_stm32h7/analog_scaling.hpp`, `hardware/zephyr_stm32h7/hardware_interface.cpp` | ADC counts in, units out (`CountsToCurrent()`, ...); the overcurrent and the overvoltage limit back to ADC counts, a duty to compare counts. |
| **Timer periods and timestamps** | `hardware/zephyr_stm32h7/foc_stm32h7.cpp`, `hardware/zephyr_sim/hardware_interface.cpp`, `src/current_control/current_control_isr.cpp`, `src/current_control/slow_update.cpp`, `src/drive/drive_node.cpp`, `hardware/zephyr_common/cyphal_runtime.cpp`, `src/identification/motor_identification.cpp` (a settle time in control cycles) | The PWM frequency in whole Hz for the timer setup, timestamp offsets in ticks, Hall edge times in ns, the telemetry and trace periods in us. |
| **Fixed-point angle** | `lib/motor_control/src/rotor_angle.hpp`, `sin_cos.hpp`, `angle_wrap.hpp` | The Q1.31 phase of `RotorAngle`, the sine-table index, the wrap loops; their public API is typed. |
| **Mixed-unit filter state** | `lib/motor_control/src/mechanical_observer.hpp` | The Kalman covariance and gain (one state vector of rad/s, rad and N m/rad) stay `float`. The measurement noise is typed up to `Correct()` (`unit::AngleVariance`, `unit::AngularVelocityVariance`; the speed weight of the flux noise is `unit::AngleVarianceSpeedWeight`), which unpacks innovation and noise once. |
| **libm** | `lib/motor_control/src/asm_flux_observer.hpp` | `atan2` of the flux angle (not in the firmware yet). Sine and cosine come from `system::SinCos`. |
| **Startup accumulators** | `src/startup/hw_startup.cpp` | The four `double` sums of the startup aid (sample, square; phase A and B, the DC link in the first). In float the variance E[x²] − E[x]² of the alignment sweep (256 samples with amperes through phase A) is 25 to 220 % off; the means alone would do. `CollectSample()` and the DC-link step add the plain values, `MeanCurrent()`, `MeanVoltage()` and `RmsCurrent()` return units. |
| **Logs** | `src/startup/hw_startup.cpp` (`LogValue()`), test messages | `%f` arguments of the log and of ztest messages. |
| **Electromechanical coupling in the plant** | `lib/sim/src/pmsm_model.hpp` | The electrical rotation per step enters the backward-Euler matrix as a plain number (the radian dropped once, as in the coupling rules). |
| **Tests** | `tests/common/unimoc_test.hpp` | The float checks compare the plain values of two values of one unit; tests otherwise compare units (`UNIMOC_EXPECT_NEAR(i, 2.0_A, 1e-3_A)`). |

Not a boundary, but still counted: some headers build constants with
`unit::Ratio{0.5F}` where a literal would do.

## Naming Rules

- Use the exact code names `MotorType`, `ControlMode`, `NvmSettings`,
	`MechanicalObserver`, `PositionTracker`, and `CyphalInterface` when naming
	those types.
- Use `i_d` and `i_q` for rotating-frame current components, `R` and `L` for
	resistance and inductance only when the surrounding motor context is clear,
	and include units in prose or API names where ambiguity is possible.
- Use **command** or **setpoint** for data coming into the drive; use
	**telemetry**, **measurement**, or **estimate** for data leaving it.
- Use **current limit**, **voltage limit**, and **duty limit** for distinct
	constraints. Do not shorten all of them to **limit** in documentation.
