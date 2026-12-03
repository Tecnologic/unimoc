# Software-in-the-Loop Plan

The real UNIMOC firmware runs on the host against simulated motors: the
Zephyr `native_sim` platform (`hardware/zephyr_sim/`) with the plant library
`lib/sim/`, deterministic in virtual time, reachable over Cyphal like a
board. The operator GUI is [cypilot](https://github.com/Tecnologic/cypilot)
(its contract with the firmware: [`gui_plan.md`](gui_plan.md)).

## What exists

- **One drive per process** on `native_sim`: the real current-control
  runtime with its sample interrupt cadence and the observer, the plant in
  place of the power stage. The simulation is a Cyphal node on SocketCAN
  `vcan0` or on slcan pseudo terminals; its registers, the virtual-time
  controls (pause, advance, run-until, reset) and the DC-link, heating and
  rider models are in [`cyphal_interface.md`](cyphal_interface.md),
  "Simulation over Cyphal".
- **Several drives** as several processes on `vcan0`
  (`scripts/sim_cluster.sh`), in real time; the VDC simulation
  (`apps/vehicle/`) joins the same bus.
- **Tests:** ztest scenarios in `tests/sim/` run the application core
  against the plant in virtual time; the pytest scenarios
  (`tests/integration/cyphal_sim/`, `tests/integration/vdc_sim/`) drive the
  running simulation over Cyphal.

## Plant library (`lib/sim/`)

The header-only target `unimoc_sim` (`unimoc::sim`), not linked into
`unimoc_lib`; the `native_sim` platform binds it.

- `MotorSimulation` is the one API for every motor type. `Configure()` takes
  `SimulationParameters`; `ParametersFromSettings()` (or the `NvmSettings`
  overload of `Configure()`) makes the motor follow the settings.
- Per step (normally half a PWM period): the averaged inverter voltage from
  the held duties with the dead time of the bridge, the electrical model
  step with the mechanical state held, the shaft step, the Hall evaluation.
  `Output()` returns the sample at the end of the step: phase currents and
  voltages, DC-link voltage, torque, mechanical and electrical angle and
  speed, and the Hall signals.
- Electrical models fulfil the `MotorModel` concept (`motor_model.hpp`) and
  are held in a `std::variant` (no heap, no virtual dispatch): `PmsmModel`
  (backward-Euler d/q model with saliency), `AsmModel` (squirrel cage,
  stator and rotor flux linkages in the rotor frame) and `EesmModel` (d/q
  with saliency and the field winding, `psi_f = L_m i_f`, the field voltage
  from the simulated excitation module). The EESM field winding is derived
  (coupling 0.8, field time constant 25 ms), since the excitation module,
  not the drive, knows the real winding.
- `DcLinkModel`: an ideal source, or a capacitor fed by a battery with an
  internal resistance through a contactor, with the body-diode charging of
  the open bridge as an averaged six-step rectifier.
- `MechanicalModel` integrates inertia, load torque, viscous and Coulomb
  friction, or imposes a speed (dynamometer, locked rotor).
- `HallSensor` models three digital Hall sensors 120 degrees electrical apart
  with a mounting offset; it reports the code and the interpolated age of
  the last edge, as a timer-captured Hall input would.

Not modelled: saturation, Hall faults, sensor noise.

## Next

1. **Multi-node coordinator** (`TODO.md`, "Next"): N drive nodes and
   the VDC in one process on one virtual clock, with a barriered step so no
   result depends on the update order:
   1. deliver all inputs,
   2. sample all motors,
   3. run all control steps,
   4. advance all plants,
   5. update the shared loads,
   6. run the due observers,
   7. publish one coherent snapshot.

   The Cyphal side stays per node; the coordinator adds the shared clock and
   the reset. Multi-process runs on `vcan` stay for real-time work.
2. **Vehicle model** for the VDC tests (`docs/system_plan.md`, section 8):
   four wheels with tyres, the steering angle, the shared battery and DC
   link, the road load. Separate system models next to the motor plants, so
   the vehicle never enters the motor equations.
3. **Snapshots** of the whole simulation state for replay, and fault
   injection (Hall faults, a lost node, a bus-off).

## Risks

- `vcan` is missing in some WSL2 kernels: the slcan pseudo terminals carry
  one node per terminal without a kernel module; the multi-node coordinator
  removes the need for a shared bus in tests.
- Real-time multi-process runs are not deterministic; tests that compare
  traces belong in the coordinator.
