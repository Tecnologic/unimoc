# Open Topics

Only what is still to do. Decisions and how things work are in `docs/`
(index in `README.md`); finished work is in the git history and
`CHANGELOG.md`. Every section is in order of priority; the priority follows
the path to the first drive of the cart on the 6S LiPo without a BMS.

Hardware on the bench: the first Jacobi boards (rev 0.3, STM32H743 rev. V
at 480 MHz) on a bench with two coupled hoverboard motors; a NUCLEO-H743ZI
for the VDC until Zuse exists. Drais has its schematic (rev 0.1), Zuse its
devicetree.

## Next, without hardware

In this order:

1. **Pedal unit (Drais)**, the throttle node (`docs/zuse_plan.md` section
   6): an application on `unimoc_drais` (so twister builds the board), its
   registers under `unimoc.throttle.*`, the pedal state from one
   three-wire Hall sensor per pedal (range and supply check, both pressed
   counts as brake), the Cyphal update staged in RAM (a RAM `FirmwareBank`
   and the copy routine in RAM, first on `native_sim`), the jump to the ROM
   DFU bootloader. Without the pedal state on the bus neither the VDC nor
   the limp-home of the drives can move the cart.
2. **Watchdog** on the STM32H7 boards: an independent watchdog (IWDG) fed
   only while the sample interrupt, the control thread and the Cyphal
   thread are alive, so a hang breaks the outputs and resets the board
   (today nothing resets a hung board, and a trial image that hangs before
   it confirms is not swapped back, `docs/zephyr_workflow.md`); the same
   for the VDC. Decide whether the ADC analog watchdog becomes a second
   overcurrent path next to the per-sample check (`docs/hotpath_plan.md`,
   "Overcurrent only in software").
3. **VDC for the cart:** stored registers (settings storage, ExecuteCommand,
   plug-and-play), the firmware update over Cyphal, the VDC in
   `build-firmware.yml` (NUCLEO-H743ZI and `native_sim`) with a release
   artifact, the register description (`--describe-registers`) and a
   `.type` register per port (`docs/gui_plan.md`, "Open" 4), storing the
   learned torque offset of the e-bike (`EbikeControl::OffsetToStore()`).
   Today the VDC loses its settings at every restart.
4. **Current PI gains** per motor at the bandwidth of the running timing
   (kp = L · ω_c, ω_c = (π / 6) / T_d; `docs/hotpath_plan.md` section 3); the
   hoverboard default is still 2000 rad/s. Derive them from L, R and the
   timing, so the first closed current loop on the board starts from
   consistent gains.
5. **The settings save gate** on a board that powers up tripped or blocked:
   the allocated node-ID is not stored (the gate needs `kDisabled`), so the
   drive re-allocates after every restart until the break is released and
   the trip is acknowledged. Decide whether the node-ID save waits and
   retries once the gate opens, and whether STANDBY clears a trip that the
   inputs re-latch at once. It hits every restart on the bench.
6. **Undervoltage band check** (system plan section 7.2.1): a check of the
   derate band against battery resistance × summed drive current, which
   needs the battery resistance as a setting.
7. **Lean Cyphal/serial transport** in `lib/cyphal` (`docs/zuse_plan.md`
   section 4.2): single-frame transfers, COBS, header CRC and CRC-32C, Zuse
   as the master of the half-duplex link; ztests of the codec, a
   `native_sim` test over a pseudo terminal.
8. **Display application (Gutenberg)** on Zephyr for the WT32-SC01 Plus
   (`docs/zuse_plan.md` sections 4.3 and 4.4): board definition, the panel
   init sequence, LVGL screens (gear release, faults, battery), `hal_espressif`
   and `lvgl` in the west allowlist, the ESP32-S3 toolchain and `esptool` in
   CI.
9. **Multi-node coordinator** (`docs/software_in_loop_plan.md`, "Next"): N
   drive nodes, the pedal unit and the VDC in one process on one virtual
   clock, a barriered step, shared loads, reset; twister scenarios for it.
10. **VDC: battery status and power budget** (system plan sections 7.2.2 and
    7.2.4): the battery status and the generator's drive status into the
    speed limit and the torque request, regen off without a battery, the
    drives' charge limit 0 on "no battery"; then the no-battery scenario on
    the coordinator.
11. **Pedal generator Gramme** (system plan section 7.2.3): a plain drive
    that the VDC runs as a generator. In the VDC: the generator's node-ID,
    its engagement while the cranks turn and its braking torque from the
    rider law on its torque setpoint subject (`lib/vehicle/`), pedal power
    and cadence from its drive status, "no battery" and the battery status
    the VDC publishes without a BMS. In the drive: the low-side short above
    the clamp voltage instead of a trip (a setting), charging with the
    contactor open; the regenerative derating is the DC-link voltage loop.
    Sim: a DC-link load (`unimoc.sim.dc_link_load`), the pedals as
    `unimoc.sim.imposed_speed`; then the chainless bicycle (the e-bike build
    with the generator) on the coordinator.

## On the board

In the order of the bench:

1. **Jacobi, logic and Cyphal** (`docs/zephyr_workflow.md`, "Jacobi
   bring-up") on a current-limited 24 V supply: the 480 MHz clock tree
   (the power stage refuses a rev. Y part), Cyphal (the TCAN334, the bit
   timing), the board inputs (PWR_DET, +12P against a meter, the
   accelerator and brake lever voltages, the 11k / 100n settling).
2. **M8:** preload timing, start at ARR/2, peak/valley detection from `CNT`
   and the ADC alignment on the scope (outputs off), including a settings
   restart; the ADC at 30 MHz on rev. V (PRESC /2 and the internal /2, as
   fast as on the Nucleo measurements) and its sequences against the half
   period. Then M5 (Hall offset
   and map) and M4 (one revolution at the set pole pairs,
   `docs/bring_up_guide.md`) and the closed current loop.
3. **M0** at 480 MHz with the flux observer and Hall fusion running.
4. **Settings on the H7:** the flash stall during a save, the garbage
   collection and a power loss during a write (`docs/settings_plan.md`).
5. **Trip while engaged** and the commissioning sequence in
   `tests/integration/cyphal_hw/`.
6. **Motor identification** on the board: the rotor alignment at each M1
   angle with a free shaft, the settle time, the M2 amplitude adaptation on a
   real winding; I7, the bench comparison (LCR meter, 4-wire R, a scope
   coast-down; the gate-driver idle levels for the coast).
7. **Regenerative braking** on a dyno: the estimated speed in the limit (the
   observer's torque model expects the shaft to slow; it settles within
   about 300 ms in the sim).
8. **Bench with two coupled hoverboard motors**
   (`docs/motor_thermal_plan.md` section 6): the R_s check, the heat run and
   the fit, the motor NTC of Jacobi.
9. **CAN FD bus test** (system plan, phase C2): a cart-length harness, 1/4
    and 1/2 Mbit/s, bus load and latency at 250 and 500 Hz; choose the bit
    rate and the cycle rate.
10. **Undervoltage derating on the real pack:** the 6S LiPo under load, the
    thresholds against the sag at full current.
11. **No battery on the bench:** the logic start-up of Jacobi on a slowly
    rising supply (restart loop, brown-out level), the generator with a
    hoverboard motor (short-circuit current, flying start).

## Cart

- **Drais layout** (the schematic rev 0.1 is in `unimoc_drais`): the
  board 70 × 50 mm, the enclosure, then the production data; check the
  pedal pinout against the bought pedals and the buck at USB VBUS only.
- **Zuse schematic and layout** in KiCad 10 (`docs/zuse_plan.md` sections
  2.9, 7.2) in `unimoc_zuse`; open choices: the 12 V converter for the
  lights, the BTS parts (lamp currents), the enclosure.
- **Zuse bring-up on the NUCLEO-H743ZI** with breakouts
  (`docs/zuse_plan.md` section 7): IMU (MPU-9250, then ICM-42688-P), AS5048A
  PWM on a timer capture, RS-485 to the SC01 Plus.
- **VDC, the rest:** the lights, the E-stop sense and the display link of
  Zuse; the fault display of a lost drive; the control loop in its own
  thread; yaw-rate control and state estimation in `lib/vehicle/`; a gear
  switch on the bus for a later steering node; a radio bridge or the
  display's WLAN for setting the gear release from a phone.
- **Lost drive and limp-home:** the VDC reaction to a lost drive beyond
  the torque split (speed limit, fault display); a direction selector for
  the limp-home of the drives (the drive pedal only drives forward).
- **Jacobi `PWM_EN` input** on the E-stop loop fed from the DC link
  (`docs/zuse_plan.md` section 2.1): rated 12 to 40 V; check the LED
  current and the resistor power up to 60 V, a current-limited input on a
  later revision.
- **Empty and no battery** (system plan section 7.2): the generator
  setpoint and clamp, the generator gearbox (at most 45 V at the highest
  cadence), the bulk capacitance and a clamp without the BMS.
- **BMS controller (Volta)**, the battery node (registers
  `unimoc.battery.*`), as `apps/bms/` with `lib/battery/` (system plan
  section 5.5): board, cell monitoring front end, contactor and precharge,
  the battery status, the brake chopper.
- **Excitation module** (system plan section 5.2.1): the board and its
  firmware for `unimoc.excitation.Command.0.1` / `Status.0.1` (command
  timeout, fault latching).

## Drive

- **Hot path:** the hot-path data in DTCM and `-O2` or not
  (`docs/hotpath_plan.md` section 4: 1727 cycles mean, 1908 worst at `-Os`,
  1426 / 1679 at `-O2`); the cost of the trace `Tick()` with an armed
  capture (target below 1 µs).
- **Motor identification** (`docs/motor_identification_plan.md`): the
  phase-voltage gains in the startup aid's DUTY_FORCE steps; a damped I/f
  for M3; the cypilot card for the pole pairs (entered, checked by M4); I5 inertia and friction; I6 derived
  gains, review and apply in cypilot, motor profiles.
- **64 kHz PWM on Jacobi:** the dead time down to 200 to 300 ns (measured on
  the scope, then `dead-time-ns` in the devicetree), the hot path at `-O2`,
  then the factory frequency; revisit `svm_duty_min/max` and
  `min_low_side_time`.
- **Positioning:** the Hall observer lags the shaft by up to 10 rad/s at
  1000 rad/s² (`test_position_speed_stays_below_the_limit`), so the shaft
  overshoots the speed limit of a planned move by about a third; recheck
  with the observer gains and on the board.
- **Sensored ASM** (Hall or encoder plus the slip), and a check of the
  sensorless ASM at low speed with parameter errors (R_r drifts with
  temperature).
- **Low-side shunts:** no board has them; the cap on the middle phase only
  with the highest phase reconstructed, and `min_low_side_time` and the
  amplifier sign measured once a board has them (`docs/hotpath_plan.md`).

## Bus

- **Firmware update:** the release key in CI is untested until the next
  release, and the boards need a bootloader with its public half flashed
  once over SWD; run on Jacobi; the heartbeat during the sector erases of
  the download (about a second each); an automatic restart after a checked
  image; the status of a node that runs on trial; USB DFU as recovery.
- **CAN FD bit timing** per board in the devicetree: 1 Mbit/s arbitration
  and 4 Mbit/s data with transmitter delay compensation (TCAN334), 2 Mbit/s
  data as the fallback; all boards run 1/1 Mbit/s until the bus test.
- **pycyphal tests** for every new bus feature: the pedal unit and the VDC
  gear buttons once they are on the bus.
- **cypilot** follows a UNIMOC release with the commissioning status, the
  homing state, `DriveStatus.0.3`, the VDC gears, the vehicle registers
  `unimoc.vehicle.*` with the e-bike under `unimoc.vehicle.ebike.*` and the
  role `unimoc.vehicle.role` (the drive has no `unimoc.drive.role`)
  (`DEFAULT_UNIMOC_REF`).
- **Register namespaces** (`docs/cyphal_interface.md`, "Nodes and register
  namespaces"): the drive's battery limits `unimoc.battery.limits.*` lie in
  the namespace of the planned battery node (Volta); decide before Volta
  whether they move (for example to `unimoc.drive.battery.*`).
- **The compressed register description** in the flash of the boards
  (`docs/gui_plan.md`, section 4).

## Simulation

- The vehicle model (wheels, tyres, steering angle, shared battery and DC
  link, road load) for the VDC tests.
- Fault injection (Hall faults, a lost node, a bus-off), snapshots,
  startup, observer, field-weakening, homing and mode-change scenarios.
- `vcan` (CAN FD MTU) on WSL2, `scripts/sim_cluster.sh` and multi-node
  pycyphal tests on it; in CI if the runner has `vcan`.
- Telemetry and heartbeat with explicit virtual-time semantics (published
  in real time today).

## Repository

- **Release v0.6.0** from `develop`: the pedal control with gears, the
  planned moves, the undervoltage derating and `DriveStatus.0.3` wait since
  v0.5.0; it also tests the release key in CI.
- Lower the unit escapes of `src/drive/drive_node.cpp` (41),
  `src/vdc/vdc_node.cpp` (38) and `src/vdc/ebike_registers.cpp` (27) with
  typed register and DSDL helpers.
