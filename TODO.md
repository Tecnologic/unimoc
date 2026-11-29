# Open Topics

Only what is still to do. Decisions and how things work are in `docs/`
(index in `README.md`); finished work is in the git history and
`CHANGELOG.md`.

Hardware on the bench: a NUCLEO-H743ZI (timing, Cyphal, settings, firmware
update; the 4850 power board through the Nucleo adapter in preparation).
Jacobi is laid out (rev 0.3) but not built; Zuse and Drais are defined as
devicetrees, their schematics are next.

## Next, without hardware

In this order:

1. **Lean Cyphal/serial transport** in `lib/cyphal` (`docs/zuse_plan.md`
   section 4.2): single-frame transfers, COBS, header CRC and CRC-32C, Zuse
   as the master of the half-duplex link; ztests of the codec, a
   `native_sim` test over a pseudo terminal.
2. **Gear buttons and lamps on Zuse:** `lib/vehicle/src/gear_buttons.hpp`
   and `vdc_gear_io` of PR #67 (merged into `feat/vdc-pedal-map`, not into
   `develop`) into `develop`, their pins into
   `boards/unimoc/zuse/unimoc_zuse.dts`, and `docs/vdc_hardware_plan.md` of
   that PR folded into `docs/zuse_plan.md`.
3. **Undervoltage derating of the drive current** (system plan section
   7.2.1): `DcLinkLimit` gets the mirror of the regen derating, the drive
   current falls from `unimoc.battery.limits.undervoltage_derate_voltage` to
   zero at `unimoc.battery.limits.cutoff_voltage` (factory values for the
   24 V pack), charge current not derated; a low-pass filtered DC-link
   reading for this limit only; settings validation (band wider than
   battery resistance × drive current, cut-off above the logic drop-out,
   below the regen derate start); an "undervoltage derated" flag in a new
   minor version of `unimoc.cart.DriveStatus`. ztest, and a sim scenario with
   a low, soft battery that settles in the band without oscillation.
4. **Multi-node coordinator** (`docs/software_in_loop_plan.md`, "Next"): N
   drive nodes and the VDC in one process on one virtual clock, a barriered
   step, shared loads, reset; twister scenarios for it.
5. **Pedal unit (Drais)** (`docs/zuse_plan.md` section 6): an application
   on `unimoc_drais` (so twister builds the board), the pedal state from one
   three-wire Hall sensor per pedal (range and supply check, both pressed
   counts as brake), the Cyphal update staged in RAM (a RAM `FirmwareBank`
   and the copy routine in RAM, first on `native_sim`), the jump to the ROM
   DFU bootloader.
6. **Display application (Gutenberg)** on Zephyr for the WT32-SC01 Plus
   (`docs/zuse_plan.md` sections 4.3 and 4.4): board definition, the panel
   init sequence, LVGL screens, `hal_espressif` and `lvgl` in the west
   allowlist, the ESP32-S3 toolchain and `esptool` in CI.
7. **Pedal generator, single node** (system plan section 7.2.3): local engage
   while the cranks turn, braking torque = min of the rider law and a
   DC-link voltage loop, a low-side short above the clamp voltage instead of
   a trip, runs with the contactor open; `unimoc.cart.GeneratorStatus`
   (pedal power, cadence, DC-link voltage, "no battery"). Sim: a DC-link load
   (`unimoc.sim.dc_link_load`), the pedals as `unimoc.sim.imposed_speed`.
8. **VDC: battery status and power budget** (system plan sections 7.2.2 and
   7.2.4): the battery and generator status into the speed limit and the
   torque request, regen off without a battery, the drives' charge limit 0
   on "no battery"; then the no-battery scenario on the coordinator.

## Cart

- **VDC:** the lights, the E-stop sense and the display link of Zuse; the
  fault display of a lost drive; the battery status; stored registers
  (settings storage, ExecuteCommand, plug-and-play); the firmware update and
  a release artifact; the control loop in its own thread; yaw-rate control
  and state estimation in `lib/vehicle/`; a gear switch on the bus for a
  later steering node.
- **Limp-home** with a direction selector (the drive pedal only drives
  forward), and the VDC reaction to a lost drive beyond the torque split
  (speed limit, fault display).
- **Zuse and Drais schematics and layouts** in KiCad 10
  (`docs/zuse_plan.md` sections 2.9, 6.4, 7.2) in `unimoc_zuse` and
  `unimoc_drais`; open choices: the 12 V converter for the lights, the BTS
  parts (lamp currents), the enclosures.
- **Zuse bring-up on the NUCLEO-H743ZI** with breakouts
  (`docs/zuse_plan.md` section 7): IMU (MPU-9250, then ICM-42688-P), AS5048A
  PWM on a timer capture, RS-485 to the SC01 Plus.
- **Jacobi `PWM_EN` input** on the E-stop loop fed from the DC link
  (`docs/zuse_plan.md` section 2.1): rated 12 to 40 V; check the LED
  current and the resistor power up to 60 V, a current-limited input on a
  later revision.
- **BMS controller (Volta)** as `apps/bms/` with `lib/battery/` (system plan
  section 5.5): board, cell monitoring front end, contactor and precharge,
  the battery status, the brake chopper.
- **Excitation module** (system plan section 5.2.1): the board and its
  firmware for `unimoc.excitation.Command.0.1` / `Status.0.1` (command
  timeout, fault latching).
- **Empty and no battery** (system plan section 7.2): the undervoltage
  thresholds on the real pack, the generator setpoint and clamp, the
  generator gearbox (at most 45 V at the highest cadence), the bulk
  capacitance and a clamp without the BMS.

## Bus

- **CAN FD bit timing** per board in the devicetree: 1 Mbit/s arbitration
  and 4 Mbit/s data with transmitter delay compensation (TCAN334), 2 Mbit/s
  data as the fallback; all boards run 1/1 Mbit/s until the bus test.
- **Firmware update:** the release key in CI is untested until the next
  release, and the boards need a bootloader with its public half flashed
  once over SWD; a watchdog so that an image that hangs before it confirms
  is swapped back; run on Jacobi; the VDC has no update yet; USB DFU as
  recovery; the heartbeat during the sector erases of the download (about a
  second each); an automatic restart after a checked image; the status of a
  node that runs on trial.
- **The settings save gate** on a board that powers up tripped or blocked:
  the allocated node-ID is not stored (the gate needs `kDisabled`), so the
  drive re-allocates after every restart until the break is released and
  the trip is acknowledged. Decide whether the node-ID save should wait and
  retry once the gate opens, and whether STANDBY should clear a trip that
  the inputs re-latch at once.
- **pycyphal tests** for every new bus feature.
- **The compressed register description** in the flash of the boards
  (`docs/gui_plan.md`, section 4).
- **cypilot** follows a UNIMOC release with the commissioning status and the
  homing state (`DEFAULT_UNIMOC_REF`).

## Drive

- **Current PI gains** per motor at the bandwidth of the running timing
  (kp = L · ω_c, ω_c = (π / 6) / T_d; `docs/hotpath_plan.md` section 3); the
  hoverboard default is still 2000 rad/s. Derive them from L, R and the
  timing once the identification results are applied.
- **Hot path:** the hot-path data in DTCM and `-O2` or not
  (`docs/hotpath_plan.md` section 4: 1727 cycles mean, 1908 worst at `-Os`,
  1426 / 1679 at `-O2`); the cost of the trace `Tick()` with an armed
  capture (target below 1 µs).
- **64 kHz PWM on Jacobi:** the dead time down to 200 to 300 ns (measured on
  the scope, then `dead-time-ns` in the devicetree), the hot path at `-O2`,
  then the factory frequency; revisit `svm_duty_min/max` and
  `min_low_side_time`.
- **Positioning:** the Hall observer lags the shaft by up to 10 rad/s at
  1000 rad/s² (`test_position_speed_stays_below_the_limit`), so the shaft
  overshoots the speed limit of a planned move by about a third; recheck
  with the observer gains and on the board.
- **Motor identification** (`docs/motor_identification_plan.md`): the
  phase-voltage gains in the startup aid's DUTY_FORCE steps; a damped I/f
  for M3; I4 pole pairs and Hall offset; I5 inertia and friction; I6 derived
  gains, review and apply in cypilot, motor profiles.
- **Sensored ASM** (Hall or encoder plus the slip), and a check of the
  sensorless ASM at low speed with parameter errors (R_r drifts with
  temperature).

## Simulation

- The vehicle model (wheels, tyres, steering angle, shared battery and DC
  link, road load) for the VDC tests.
- Telemetry and heartbeat with explicit virtual-time semantics (published
  in real time today).
- Snapshots, fault injection (Hall faults, a lost node, a bus-off), startup,
  observer, field-weakening, homing and mode-change scenarios.
- `vcan` (CAN FD MTU) on WSL2, `scripts/sim_cluster.sh` and multi-node
  pycyphal tests on it; in CI if the runner has `vcan`.

## On the board

- **NUCLEO-H743ZI with the 4850 power board** through the Nucleo adapter
  (`docs/zephyr_workflow.md`, "Nucleo adapter bring-up"). The adapter
  README (unimoc_jacobi) still says two shunts per phase: the power board
  has three.
- **M8:** preload timing, start at ARR/2, peak/valley detection from `CNT`
  and the ADC alignment on the scope (outputs off), including a settings
  restart; then the Hall table and the closed current loop.
- **M0** with the flux observer and Hall fusion running.
- **Settings on the H7:** the flash stall during a save, the garbage
  collection and a power loss during a write (`docs/settings_plan.md`).
- **Jacobi:** build it; Cyphal (the TCAN334 standby, the bit timing), the
  board inputs (PWR_DET, +12P against a meter, the accelerator and brake
  lever voltages, the 11k / 100n settling).
- **Trip while engaged** and the commissioning sequence in
  `tests/integration/cyphal_hw/`.
- **Regenerative braking** on a dyno: the estimated speed in the limit (the
  observer's torque model expects the shaft to slow; it settles within
  about 300 ms in the sim).
- **Motor identification** on the board: the rotor alignment at each M1
  angle with a free shaft, the settle time, the M2 amplitude adaptation on a
  real winding; I7, the bench comparison (LCR meter, 4-wire R, a scope
  coast-down; the gate-driver idle levels for the coast).
- **Bench with two coupled hoverboard motors**
  (`docs/motor_thermal_plan.md` section 6): the R_s check, the heat run and
  the fit, the motor NTC of Jacobi.
- **CAN FD bus test** (system plan, phase C2): a cart-length harness, 1/4
  and 1/2 Mbit/s, bus load and latency at 250 and 500 Hz; choose the bit
  rate and the cycle rate.
- **No battery on the bench:** the logic start-up of Jacobi on a slowly
  rising supply (restart loop, brown-out level), the generator with a
  hoverboard motor (short-circuit current, flying start).

## Repository

- Add the check `firmware (nucleo_h743zi)` of `build-firmware.yml` to the
  required checks of the `develop` ruleset, if it is not there yet.
- Keep the focused three-phase validation green; ask before widening the
  validated scope in `AGENTS.md` to more paths.
