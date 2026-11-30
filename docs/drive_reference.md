# Drive Reference

What the drive application (`apps/drive/`) does beyond the bus interface:
the motor types, the execution contexts, the cart wheel drive, the local
inputs, the e-bike, positioning, the motor temperature and the settings.
The bus interface is in [`cyphal_interface.md`](cyphal_interface.md), the
commissioning in [`bring_up_guide.md`](bring_up_guide.md).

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
Squirrel-cage induction motors, sensorless (`unimoc.motor.type` 1).
Control path: AsmFluxObserver (full-order, current model with the stator current correction
`unimoc.observer.asm_flux.g_i`; `g_flux` is 0 by default) with a speed adaptation (current error
crossed with the rotor flux) → the rotor flux angle (libm-free `Atan2`) is the field frame and the
adapted rotor speed plus the slip its speed → AsmFluxController (`unimoc.control.asm_flux.*`, flux
reference `psi_r`) sets i_d → SVM. Until the flux reaches half its reference the frame stands. The Hall
sensors are not fused (they see the rotor, not the field). The outer loop reports the rotor speed.

### EESM — Electrically Excited Synchronous Machine
Wound-rotor synchronous motors (`unimoc.motor.type` 2). The field winding is fed by a separate
excitation module on the bus ([`system_plan.md`](system_plan.md), section 5.2.1), which runs the field current loop:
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

## Execution Contexts

At 32 kHz PWM the drive runs in three contexts (details in
[`hotpath_plan.md`](hotpath_plan.md) and [`zephyr_workflow.md`](zephyr_workflow.md)):

| Context | Runs | Latency |
|---|---|---|
| Sample ISR (ADC end of injected sequence, every half PWM period) | Overcurrent and overvoltage check on raw counts; every `control_divider` half periods (after every sample, or after the valley) the control step: Park, PI, inverse Park, SVM, duties into the CCR preload (taken over at the next boundary or peak) | Zero-latency IRQ |
| Observer (after 1, 2, 4 or 8 control steps, at most 16 kHz) | Flux observer, Kalman, Hall fusion, angle reference of the next cycle (`SlowUpdate`) | Software-pended normal-priority IRQ |
| Zephyr threads | Speed and position control (control thread), logging (RTT), the Cyphal node, settings, startup sequencing | Normal scheduling |

Zero-latency handlers may not call kernel APIs, log, or lock.  The
hardware-specific parts are selected by the board and Kconfig, not by
`#ifdef`.


## Cart wheel drive

The cart messages (`dsdl/unimoc/cart/`, section 6.2 of
[`system_plan.md`](system_plan.md)) make the drive one wheel of the cart:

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
  limp-home.  A fresh wheel command takes over again only at standstill.
- **Stop without VDC and pedals.** Without the pedal state too (or after a
  bus-off) the drive brakes the cart to standstill: against the motion with
  `unimoc.cart.stop_torque` (2.5 N m), ramped at `unimoc.cart.torque_ramp`
  and fading out below the standstill speed like the brake pedal.  The
  DC-link and battery limits of the drive cut the braking torque (regen
  derating towards the overvoltage trip, the charge limit; none with the
  contactor open), so it brakes as far as the DC link takes the energy and
  the cart coasts for the rest.  The braking direction is that of the
  motion when the stop begins; the stop is done below a tenth of the
  standstill speed or when the motion reverses, so a noisy estimate at rest
  or a roll-back is not braked.  The readiness timeout waits until the stop
  is done and the torque is zero, then disengages.  A stop torque of 0 lets
  the cart coast: the torque ramps to zero and the drive disengages.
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
  drops every cart input at once (it brakes to standstill as above), counts it in
  `unimoc.can.bus_off_count` and logs the return to the bus.

An overcurrent or overvoltage trip or a power stage fault while engaged disengages the drive;
it engages again only after a readiness other than `ENGAGED` (re-arm).
`STANDBY` while disengaged acknowledges a latched trip or fault without
releasing the outputs; the settings can only be stored without one.

## Board inputs and the accelerator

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

## E-bike

With `CONFIG_UNIMOC_EBIKE=y` (off by default) the drive becomes the motor of a
pedal-assist e-bike ([`ebike_plan.md`](ebike_plan.md)). The crank torque and cadence sensor (E-Rider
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

## Positioning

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

## Homing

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

## Interrupt timing (M0)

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

## Motor Temperature

The drive estimates the winding temperature without a sensor
(`control::MotorThermalModel`, [`motor_thermal_plan.md`](motor_thermal_plan.md)): two thermal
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
torque limits of `unimoc.cart.DriveStatus` (flag `thermally_derated`). Where the platform measures the motor temperature (Jacobi: a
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
[`motor_thermal_plan.md`](motor_thermal_plan.md), section 6).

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
