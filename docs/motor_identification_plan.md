# Motor Identification Plan

> **Status:** C0 and I0 to I3 are in the firmware, tested on `native_sim`
> (`tests/sim/identification`, pycyphal); not run on the board. I4 to I7
> are open (section 8). How to run it:
> [`bring_up_guide.md`](bring_up_guide.md), "Motor Identification".

UNIMOC needs the electrical and mechanical parameters of the connected
motor: the current loop, the observers, the field weakening and the speed
loop are computed from them (registers `unimoc.motor.*`, defaults of a
hoverboard motor). The old firmware
([unimoc_old_software](https://github.com/Tecnologic/unimoc_old_software),
`src/measurement.cpp`, `docs/*.m`) measured R, L and psi; this plan carries
those algorithms over, fills the gaps and runs them as an assisted flow like
the hardware startup aid ([`bring_up_guide.md`](bring_up_guide.md)), driven from
cypilot.

## 1. Scope

- PMSM first. ASM and EESM follow; section 4.9 names what they add.
- Commissioning, not online adaptation: the drive measures once, the
  operator reviews the results and applies and stores them.
- The flow starts after the startup aid has run (calibrated current and
  DC-link sense, a found ADC trigger) on a drive that is not engaged.

## 2. What the drive needs

| Parameter | Register | Used by | Measured by |
|---|---|---|---|
| Stator resistance R_s | `unimoc.motor.stator.R` | current PI (ki), decoupling, flux observer | M1 |
| Dead-time voltage | `unimoc.control.dtc.dead_time` (as a time) | dead-time compensation | M1 (intercept) |
| L_d, L_q (and the mean `stator.L`) | `unimoc.motor.pmsm.L_d`, `L_q`, `unimoc.motor.stator.L` | current PI (kp), decoupling, MTPA, flux observer | M2 |
| Flux linkage psi_PM | `unimoc.motor.pmsm.flux_pm` | torque constant, flux observer, field weakening, mechanical observer | M3 |
| Pole pairs p | `unimoc.motor.pole_pairs` | everything mechanical | entered, checked by M4 |
| Hall offset, Hall order | `unimoc.observer.hall.offset` | Hall fusion | M5 |
| Inertia J, friction | `unimoc.motor.mechanics.J` (friction: new, optional) | mechanical observer, speed PI | M6 |
| Current and speed PI gains | `unimoc.control.current.kp_d` ..., `unimoc.control.speed.kp`, `.ki` | the loops | derived (M7) |

The phase-balance registers `unimoc.motor.balance.gain_a/b/c` were never
applied and are removed (decision 2): the startup aid measures the gain of
each phase (`unimoc.startup.gain_a/b/c`, applied in the control cycle).

## 3. The old firmware

`management::thread` ran the measurements as states of its 1 ms thread
(`MEASURE_RS`, `MEASURE_LS`, `MEASURE_PSI`, flag `measure::all`), each a
small state machine in `measurement.cpp`:

- **R** (`measurement::r`): open-loop voltage on the d-axis at the angles 0,
  +120 and -120 degrees, raised by 100 mV every 25 ms until i_d reached 75 %
  of the current limit (or u > 50 % of the battery voltage); R = mean(u/i)
  over the three angles. Then kp = L_d / (2 T_f) and T_n = L_q / R_s.
  `docs/linear_reg_resistance.m` shows the better estimate: a regression of
  several (i, u) points, R from the slope and the dead-time voltage from the
  intercept (`dt = 2 a / U_dc`). The single point u/i of the firmware carries
  the dead-time voltage in R.
- **L** (`measurement::l`): an open-loop voltage vector rotating at 800 Hz
  (u_q raised in 100 mV steps until |i| > 3 A), Goertzel on i_d at DC and at
  twice the frequency: L_d = u / (w (I_0 + I_2)), L_q = u / (w (I_0 - I_2))
  (`docs/l_measure_goerzel.m` simulates it). Marked "TODO needs rework: phase
  lag of current vector is motor dependent": R is neglected and the phase of
  the 2f component is not used, so the axis assignment is a guess.
- **psi** (`measurement::psi`): current control with i_q = 50 % of the limit
  at an open-loop angle whose speed rose by 1 rad/s every 100 ms (I/f) until
  the voltage exceeded 25 % of the battery or the speed 50 % of its limit;
  psi = |u - R i - j w L i| / w at that one point; then a slow ramp down.
- The Hall flag `measure::hall` existed but was never implemented; inertia
  was not measured.

What carries over: the sequence (R, then L, then psi), the three angles of
R, the Goertzel evaluation, the I/f spin-up, the stop handling (every
measurement ends in a clean state on a stop request). What changes: regression
instead of single points, closed-loop current where the old code ramped open-
loop voltage, the evaluation in a thread instead of the 1 ms loop, results
reviewed before they are applied.

## 4. Measurements

Each measurement has preconditions the operator confirms (section 6), a
limit on current, voltage and speed, plausibility checks, and a simulation
test against the plant truth (`lib/sim`, section 7).

### 4.1 M1: stator resistance and dead-time voltage (standstill)

- Current control at a forced angle (section 5.1), i_q = 0, i_d at five
  levels from 10 % to 50 % of `motor.limits.i_max` (both signs), each held
  until the PI has settled (about 5 tau = 5 L/R), then the mean of u_d and
  i_d over 50 ms.
- At the angles 0, 120 and 240 degrees, as the old code: each phase carries
  the full current once, so a bad connection or a broken strand shows as one
  outlier (the check: the three slopes within 10 %).
- Regression u_d = R_s i_d + U_dt sign(i_d): R_s from the slope, the
  dead-time voltage U_dt from the step at zero (`linear_reg_resistance.m`);
  t_dead = U_dt / U_dc times the PWM period, written to the dead-time
  compensation.
- The rotor aligns with the d current at the first level (a d current
  produces no torque once aligned); a PMSM needs no shaft lock.

### 4.2 M2: L_d and L_q (standstill)

- Rotor held aligned by a DC d current (20 % of the limit) at a forced angle.
- A sinusoidal voltage of f_inj (default 500 Hz: 32 control cycles per period) on the
  d-axis, then on the q-axis, amplitude raised until the AC current reaches
  10 % of the limit. The q-axis injection averages to zero torque; the d bias
  holds the rotor.
- Goertzel at f_inj on the recorded u and i of the axis (section 5.2): the
  complex impedance Z = U / I gives R from the real and w L from the imaginary
  part, so neither R nor the phase lag of the old method is assumed.
  L_d from the d injection, L_q from the q injection; `stator.L` is their mean.
- Optional: L_d at three d bias levels (saturation), reported, not stored.
- Check: R from M2 within 20 % of M1 (both measure the same winding).

### 4.3 M3: flux linkage by coast-down (shaft free)

The fixed-angle (I/f) estimate of the old firmware was inaccurate on the
bench: it rests on R and L and on the load angle of a rotor that lags the
forced angle (decision 4). M3 measures the back-EMF itself instead:

- Spin-up: I/f (current control at a forced angle with a speed ramp,
  i_q = 30 % of the limit) to the speed where the line-to-line back-EMF is
  about 25 % of the DC link, at most 50 % of the speed limit.
- Coast: the outputs off (all switches open, `PowerStageInterface::Disable()`;
  on the STM32H7 MOE = 0 drives the idle levels OIS = 0 of active-high outputs, so
  both gates of each leg are low: check the gate-driver polarity on the bench,
  a driven low side would short the motor instead of letting it coast).
  The motor terminals then carry the back-EMF alone; the phase-voltage sense
  (`va`, `vb`, `vc` of the STM32H7 foc0 node) samples them at the PWM rate as
  before (the timer runs on, only the outputs are off).
- Per electrical period: the frequency from the zero crossings of the line-to-
  line voltages (no pole pairs, no speed estimate needed) and the amplitude of
  the line-to-line fundamental (Goertzel at the measured frequency over whole
  periods). psi = U_ll,peak / (sqrt(3) w_e), from each period while the shaft
  slows; the mean over the periods above 10 % of the start speed is the result,
  their spread the check (within 3 %).
- The speed decay of the same coast is the friction data of M6.
- Below the threshold speed the run waits for standstill (the outputs stay off).
- Check: no current flows while coasting (the body diodes conduct only above
  the DC link: the spin-up speed keeps the back-EMF at 25 % of it).

**As built (I3).** `MotorIdentification` step 6 (after DONE and
FAULT, which stay 4 and 5 on the bus), only when "M3" is requested (an empty
START_IDENTIFICATION parameter stays M1,M2):

- The step first waits with the outputs on at zero current for CONTINUE
  "shaft-free" (state WAITING, needs SHAFT_FREE). Then the q current aligns
  the rotor at angle 0 for 0.5 s, and the forced angle ramps (a ramp of
  `SlowUpdate`'s forced angle, `SetForcedAngle(angle, speed, acceleration)`)
  at half the forward speed limit per 5 s. Every 32 ms the window of the
  observer gives the back-EMF estimate |u - R i - j omega L i| (R and L from
  M1/M2 when they ran, else the settings); at the target in three windows in
  a row (a light rotor swings about the forced angle, I/f has no damping but
  the friction: a single peak of the swing must not end the ramp), or at half
  the speed limit, the speed holds for 0.2 s and the outputs open. The
  current PI's decoupling takes the forced speed (docs/hotpath_plan.md,
  "Handover from a forced angle").
- `CoastDownMeter` (lib/motor_control) evaluates the Clarke vector of the
  phase voltages instead of the line-to-line voltages: the common mode drops
  out the same way. The period comes from the rising zero crossings of its
  alpha component (30 % hysteresis, interpolated between the samples), the
  amplitude is the mean magnitude of the vector over the period, so no
  Goertzel is needed (the 5th and 7th harmonics ripple the magnitude at
  6 omega and drop out of the mean: 5 % of 5th harmonic changes psi by less
  than 0.1 % in the test).
- The run ends when a period is slower than 10 % of the first one, when a
  period turns the other way (a load drives the shaft: a free coast does not
  reverse; such periods are not counted), at standstill (the back-EMF below
  0.3 V for 1600 cycles) or after 60 s; it does not wait for standstill after
  the 10 %. The outputs stay off. I/f does not catch a shaft that turns
  already: the step expects it at rest (an I/f that loses the rotor ends in
  an overcurrent fault or without periods, a failed M3). The result registers
  are `unimoc.identify.result.flux_pm` and `.flux_pm_spread`.
- During the coast the observer follows the motor from the same voltages
  (docs/hotpath_plan.md, "Outputs open"), so a later engage starts from the
  right angle.
- Simulation: psi within 0.01 % of the plant (163 periods, spread 9 ppm);
  over the bus (pycyphal, `test_identification_m3_measures_the_flux_by_a_coast_down`)
  within 3 %, with the estimate on the plant's speed during the coast. The
  plant gives the terminal voltages of the open bridge: the back-EMF with
  its lowest phase at the negative rail (the low-side body diode carries the
  divider current; its drop is not modelled). On the board the lowest
  terminal may sit a diode drop below 0 V, where the ADC clips: a bench item,
  with the gate-driver polarity above.

### 4.4 M4: pole pairs, measured or entered and checked (shaft free, operator assisted)

Both ways (decision 3); the operator chooses in cypilot:

- **Measured:** the operator marks the shaft. The drive turns a slow forced
  angle (one electrical revolution per second, d current at 30 % of the
  limit) and counts the electrical revolutions; the operator confirms when the
  mark is back (cypilot sends the confirmation, section 5.3), and p is the
  count rounded. With Hall sensors the drive also counts the Hall edges
  (6 p per mechanical revolution) and reports a mismatch.
- **Entered and checked (built):** the operator enters p in cypilot
  (`unimoc.motor.pole_pairs`); "M4" turns exactly p electrical revolutions
  with the current and speed of M5, ramped up and down, and holds the rotor
  1 s; the operator confirms in cypilot that the shaft turned exactly once
  (Yes, No and correct p, Repeat). The drive has no mechanical sensor, so
  the confirmation stays with the operator; `.turn_pole_pairs` names the p
  it turned with. Step 8, after M5 and before M3 (one shaft-free
  confirmation for all three).

The measured variant is not built: without a mechanical sensor it needs the
operator's stop as well and adds nothing to the check.

### 4.5 M5: Hall offset and order (shaft free)

- A slow forced rotation (2 electrical revolutions per second), d current at
  30 % of the limit, forward then backward, two revolutions each way. The
  speed is reached by a ramp (0.5 s) and held 0.25 s before the recording:
  a step of the speed leaves the rotor swinging about the field (the d
  current is a spring without damping), which scattered the edges by more
  than 10 degrees in the simulation; with the ramp they stay within 3.
- The Hall events with their timestamps against the forced angle: the six
  edge angles of each direction; the mean of both directions cancels the lag
  of the rotor behind the forced angle. `hall.offset` follows; the order of
  the codes checks the wiring (a swapped pair of Hall lines or of phases
  shows as the reversed sequence and is reported, not stored: the code table
  of `HallDecoder` is fixed).
- Checks: every edge seen, each within 10 degrees of the 60 degree grid.

### 4.6 M6: inertia and friction (shaft free)

- Friction from the coast-down of M3: the speed from the back-EMF frequency,
  least squares on J dw/dt = -B w - T_c gives B / J and T_c / J.
- J from torque steps: with the observer running (psi known from M3, or Hall
  from M5) and the speed loop off, +T and -T (T from 20 % of the current limit)
  between two speeds; J dw/dt = T - B w - T_c sign(w) with B / J and T_c / J
  from the coast gives J, then B and T_c. The speed stays below 30 % of its
  limit.
- Check: J of the acceleration and of the deceleration within 15 %.

### 4.7 M7: derived settings

From the measured values, as the defaults of `nvm_settings.hpp` already do
it from the hoverboard motor:

- current PI: kp = L w_c, ki = R w_c per axis with the current bandwidth w_c
  (today the constant `kHoverboardCurrentBandwidth`, 2000 rad/s, behind the
  defaults; a new register `unimoc.control.current.bandwidth`);
- speed PI from J and the speed bandwidth;
- the torque constant follows from psi and p (no register).

They are results of the run like the measured values and are applied with
them (section 5.4).

### 4.8 Not measured

Temperature dependence of R and psi, magnetic saturation beyond the M2
option, cogging, the encoder (none on Jacobi yet; the SPI3 angle sensor pins are reserved).

### 4.9 ASM and EESM (later)

ASM: R_s as M1, the leakage inductance from M2 (at standstill the rotor
short-circuits it), R_r and L_m from a no-load run and a locked-rotor
injection. EESM: the field winding (R_f, L_f from a step of the excitation
module, a separate board), L_m from the back-EMF at a known field current. Both wait for the
runtime paths.

## 5. Firmware

### 5.1 Forced angle

The measurements need current control at an angle the FSM gives instead of
the observer's: a fixed angle (M1, M2), a ramp (I/f: M3 to M5). The angles
of the control cycle come from `SlowUpdate` (the observer interrupt, not zero
latency, section "Observer" of `docs/hotpath_plan.md`), so the forced angle is
a mode of `SlowUpdate`: it writes theta and omega of the forced angle into the
angle buffers instead of the mechanical observer's. The zero-latency control
cycle does not change. The observer keeps running in the background (M6 needs
it, and its estimate can be compared with the forced angle).

### 5.2 Recording and the phase-voltage sense

The estimators need per-cycle data (16 kHz): means of u and i (M1, M3), the
Goertzel terms of u and i at f_inj (M2), w(t) (M6). A buffer of 2048 cycles
of i_dq, u_dq, angle and DC link is 48 KB, not worth it next to the cymon
buffer even with the 1 MB of the STM32H743 (DTCM is for the hot path). So `SlowUpdate` accumulates them online (a few
multiply-adds per cycle in the observer interrupt, not at zero latency) into a
small result block the FSM reads in the Cyphal thread once the window is
complete; M6 decimates w(t) to 1 kHz (2 s in 8 KB). cymon traces of the
same signals show the run in cypilot's scope.

**Phase voltages (M3).** The STM32H7 samples `va`, `vb`, `vc` with every
conversion; since I3 the sample interrupt reads them with the currents
(`foc_stm32h7::SampleRaw`) and the sample carries them
(`CurrentSample::phase_voltages`, scaled like the DC link, 33k/1k, with its
calibration gain); the control step puts their Clarke vector into the cycle
record and `SlowUpdate` evaluates it during the coast (`CoastDownMeter`). Their gain is calibrated by the startup aid: in
DUTY_FORCE_LOW/MID/HIGH the phase voltage must be the duty times the
calibrated DC link, which also turns the manual scope check of those steps
into a measured one (`unimoc.startup.gain_va/vb/vc`, new persistent
registers). The simulation needs the terminal voltages of a motor with open
outputs (`lib/sim`: back-EMF plus the star point, the inverter without
conduction while the back-EMF stays below the DC link). The 4850 board's
voltage sense is open (TODO.md, cart system).

M2's injection is the one change of the control step: it adds a sine of
the FSM's amplitude, axis and frequency to the voltage of every step
(`OnSample()`), from a table of `RotorAngle` (no libm), and stays within the
zero-latency rules. With new duties every half period a sine of up to
f_pwm / 2 is possible; 500 Hz leaves 32 cycles per period for Goertzel.


### 5.3 The identification FSM

`src/identification/` (`MotorIdentification`), in the style of `HwStartup`:
steps, results, one sample per FSM run in the Cyphal thread, the outputs
released by the FSM and never while engaged, the overcurrent limit of the run,
abort on the abort command, on the E-stop and on a trip. The estimators
(regression, Goertzel, zero crossings, the least squares of M6) are portable
code in `lib/motor_control/src/` (`resistance_regression.hpp`,
`impedance_estimator.hpp`, `coast_down_meter.hpp`) with ztests.

### 5.4 Bus interface: commands, a status message and registers

How does a tool know that a step has measured, waits for the operator, has
finished or has failed? Registers alone (as the startup aid until C0) give the
state only when polled, cannot tell "measuring" from "waiting for the
operator", and answer a refused write with the unchanged value, which looks
like an accepted one (the startup aid's former `step` register answered with
the step, not with the written 1). The `CMD_MEASURE_*` commands of the older
design answered "started" and published one result message at the end, but
had no progress, no operator input and nothing for a client that joins late.
So each of the three Cyphal mechanisms does what it is good at (decision 1):

**Actions: `uavcan.node.ExecuteCommand`** (vendor codes 0x0200 .. 0x02FF,
replacing `CMD_MEASURE_RS/LD_LQ/PSI` 0x0100 .. 0x0102). The answer says at
once whether the action was taken, with the reason in `output` (46 bytes):
SUCCESS; BAD_STATE (engaged, another procedure runs, a precondition is
missing); BAD_PARAMETER (a reading out of range, an unknown confirmation);
FAILURE (the power stage was not released).

| Code | Command | Parameter |
|---|---|---|
| 0x0200 | START_STARTUP_AID | - (decision 5) |
| 0x0201 | START_IDENTIFICATION | the measurements, e.g. `M1,M2,M3,M4,M5,M6`; `p=15` for M4 "entered" |
| 0x0202 | CONTINUE | the confirmation the step waits for: `motor-connected`, `shaft-free`, `one-turn`, `not-one-turn` |
| 0x0203 | SET_READING | `vdc=48.1`, `current=0.85` (the meter readings of the startup aid) |
| 0x0204 | ABORT | - (also from a client without the control lease) |
| 0x0205 | APPLY_IDENTIFICATION | the results to apply, `R,dead_time,L_d,L_q,L,flux_pm,hall` (empty: every passed one); validated, one transaction |

**Progress and completion: a status message** `unimoc.drive.CommissioningStatus.0.1`
(new DSDL type, one CAN FD frame, subject `uavcan.pub.commissioning.id`),
published on every change of state, at 2 Hz while a procedure runs and at
0.5 Hz otherwise, so a tool reacts without polling and a client that joins
late has the state within 0.5 s during a run and 2 s otherwise (default subject
215; the DSDL in `dsdl/unimoc/drive/CommissioningStatus.0.1.dsdl` is the
reference):

```
uint8 procedure        # NONE, STARTUP_AID, IDENTIFICATION
uint8 step             # the step of the procedure
uint8 state            # IDLE, MEASURING, WAITING (for CONTINUE), NEEDS_READING, DONE, FAILED, ABORTED
uint8 needs            # NONE, DC_LINK_VOLTAGE, PHASE_CURRENT, MOTOR_CONNECTED, SHAFT_FREE, ONE_TURN
uint8 progress         # 0 .. 100 % of the step
uint32 passed          # one bit per step
uint32 failed          # one bit per step: a check did not hold
uint8 fault            # NONE, ABORTED, EMERGENCY_STOP, OVERCURRENT, TRIP, ENABLE_LOST, APPLY_FAILED
uint32 counter         # electrical revolutions of M4, events of the step
```

**Values: registers** (`unimoc.identify.result.*`, real32 in base units, read
only, not persistent: `R`, `L_d`, `L_q`, `flux_pm`, `pole_pairs`,
`hall_offset`, `J`, `friction_viscous`, `friction_coulomb`, `dead_time`, the
derived gains), readable at any time with units and descriptions from the
register description file, so a review, a profile or a script does not depend
on having seen a message.

The `uavcan.pub.meas_*` subjects 208 .. 210 are removed with the old codes.

### 5.5 Results and apply

The run writes nothing to the settings by itself (decision 5): the cypilot
operator reviews the results, compares them with the present settings and
approves them; cypilot sends APPLY_IDENTIFICATION with the names of the
approved results, then STORE. The drive applies its own measured values,
only those whose measurement passed, all or none. Applying while engaged waits for the disengage, as every motor
setting does.

## 6. The flow in cypilot

A "Motor identification" card next to the startup aid (the Control view, or
a "Commissioning" view holding both), on the interface of section 5.4 (actions as commands, the status message
for progress and completion, the result registers for the review), with
the same safety rules: the operator's control lease, stop all, the E-stop and
a lost lease abort the run, the abort is open to every client, the
preconditions are confirmed per step. `cypilot-ctl identify NODE [run|abort|
status|apply]` is the same at the terminal.

1. **Before:** the startup aid has run on this drive (its calibration is
   stored; cypilot reads `unimoc.startup.results` and the calibration
   registers), the motor type is PMSM, the nameplate values are entered:
   pole pairs, current limit, speed limit (the measurement limits follow).
2. **Standstill (M1, M2):** "The motor may jerk once while it aligns. The
   shaft need not be locked." Live plot of i_d and u_d; the regression of M1
   as a chart.
3. **Free shaft (M3 to M6):** "The motor will spin up to <speed>. Remove the
   load, keep the area clear." A separate confirmation before the first
   rotation, like CONNECT_MOTOR of the startup aid. M4: "Measure" (mark the
   shaft, press Stop when the mark is back; cypilot shows the counted
   electrical revolutions) or "Enter and check" (enter p, then "did the shaft
   turn exactly once?" with Yes, No and Repeat). M3 shows the coast-down: the
   back-EMF amplitude over the frequency and psi per period.
4. **Review:** a table of each value with the present setting, the
   difference and the checks; the derived gains. The operator approves the
   values one by one or all; Apply, then Store, and "save as profile" (the
   profile of a motor type, `cypilot` profiles).
5. **Several drives:** identify one drive per motor type, copy the profile to
   the others (the profile copy of cypilot), run M5 (Hall) on each.

## 7. Tests

- `tests/lib/motor_control`: the estimators on synthetic data (regression with
  noise and a dead-time step, Goertzel of a known impedance, least squares of
  a known J and friction).
- `tests/sim/identification`: each measurement against `MotorSimulation` with
  known R, L_d != L_q, psi, J, friction and Hall offset: within 2 % (R, L,
  psi), 5 % (J), 2 degrees (Hall). The inverter model of `lib/sim` has no dead
  time yet; M1's dead-time estimate needs it (a dead-time voltage in
  `InverterModel`). M3 needs the terminal voltages of the motor with open
  outputs in the plant (section 5.2).
- `tests/sim/cyphal_drive` and the pycyphal integration test: the commands
  with their refusals, the status message (every change, 2 Hz, a late
  subscriber), the result registers, abort and apply; cypilot: unit tests on
  the demo device, a sim test on the real simulation (as the startup aid).

## 8. Milestones

| | Content | Needs |
|---|---|---|
| C0 | The bus contract of section 5.4: the command codes, `unimoc.drive.CommissioningStatus.0.1` and its publisher; the startup aid on it (decision 5); cypilot event-driven on the status message | — |
| I0 | Forced angle in `SlowUpdate`, the online accumulation, the identification FSM skeleton on C0, the result registers, the cypilot card and `cypilot-ctl identify` | C0 |
| I1 | M1 R_s and dead-time voltage; dead time in the sim inverter | I0 |
| I2 | M2 L_d, L_q | I0 |
| I3 | Phase voltages in the sample (`CurrentSample::phase_voltages`, STM32H7 and sim plant with open outputs) and M3 psi by coast-down; open: their calibration in the startup aid's DUTY_FORCE steps | I0 |
| I4 | M4 pole pairs, entered and checked (built); M5 Hall offset and map (built) | I0 (the forced rotation) |
| I5 | M6 J and friction (the coast of M3, the torque steps) | I3 |
| I6 | M7 derived gains; review, approval and apply in cypilot; profile | I1 .. I5 |
| I7 | Bench: the hoverboard motor (data sheet values) and the 4850 motor; compare with an LCR meter (L), a 4-wire measurement (R), a coast-down on the scope (psi) | board access |

### 8.1 As implemented (C0, I0 to I3)


- **Forced angle:** `SlowUpdate::SetForcedAngle()` (fixed angle or a ramp),
  `ReleaseForcedAngle()`; the mechanical observer runs on in the background.
- **The control cycle under the identification:**
  `CurrentControlIsr::SetIdentificationDrive()` (`src/current_control/identification_drive.hpp`):
  its own current reference instead of the outer loop's, the current PI frozen
  on request (its last output held), the dead-time compensation off, and the
  sine of M2 on one axis, added per duty entry at the phase of the entry's
  middle from the integer phase of the hot path's sine table (no libm). The
  sine has a fixed period of 128 PWM half periods, f_pwm / 64 (500 Hz at
  32 kHz) whatever the control divider, counted from the first control
  cycle, so the
  observer knows the phase of every current sample exactly; this replaces the Goertzel recursion
  by its single-bin sum (`identification::PhasorAccumulator`).
- **Online accumulation:** `SlowUpdate::RequestWindow()` / `TakeWindow()`
  sum, over a number of control cycles, the mean d/q current, voltage demand
  and DC link and the phasors of the injected voltage and the current of the
  axis. Every wait of the FSM is such a window, so a run is counted in control
  cycles (the same virtual time in a paused simulation).
- **FSM:** `src/identification/motor_identification.*` in the Cyphal thread;
  the estimators `resistance_regression.hpp`, `impedance_estimator.hpp` and
  `coast_down_meter.hpp` in `lib/motor_control/src/`.
- **Dead time:** with the current along one phase (the angles of M1) the
  dead-time compensation's error is 4/3 t_dead f_pwm V_dc on the d axis, so
  t_dead = 3/4 U_dt / (V_dc f_pwm) (`unimoc.identify.result.dead_time`, the
  unit of `unimoc.control.dtc.dead_time`). The sim inverter has the dead time
  (`InverterParameters::dead_time`, d - sign(i) t_dead f_pwm per phase).
- **M5:** step 7, after the standstill measurements and before M4 and M3
  (one confirmation "shaft-free" for all). `SlowUpdate` records
  every Hall edge of the platform's queue against the forced angle of the
  cycle while `StartHallSweep()` runs (`identification::HallSweep`,
  `lib/motor_control/src/hall_sweep.hpp`: unit vectors per sector boundary
  and direction); the FSM pauses the recording while the field turns
  round. Results `unimoc.identify.result.hall_offset`, `.hall_deviation`,
  `.hall_lag`, `.hall_map`. The sweep evaluates every edge as wired and
  with B and C swapped (`observer::MapHallCode()`); the map whose codes
  follow the field and its offset are the result, so swapped lines need no
  rewiring (`unimoc.observer.hall.map`, applied by `HallFusion`). The simulation can swap Hall B and C
  (`sim::SetHallLinesSwapped()`).
- **Bus:** START_IDENTIFICATION with `M1`, `M2`, `M3`, `M5` or a list; CONTINUE
  `shaft-free` for M5 and M3; ABORT; the status message with procedure
  IDENTIFICATION; the result registers `unimoc.identify.result.*`; APPLY_IDENTIFICATION
  ([`bring_up_guide.md`](bring_up_guide.md)).
- **Open:** the cypilot card and `cypilot-ctl identify` (cypilot repository),
  the derived gains (I6), the saturation option of
  M2, I5, and the board: the shaft moves when the rotor aligns at the
  first level of each M1 angle (the sim test holds the shaft); the settle time
  is five L/R of the present settings, at least 20 ms.

## 9. Decisions

1. **Bus interface:** actions as ExecuteCommand with their status codes,
   progress and completion as the status message, values as registers
   (section 5.4).
2. **Pole pairs:** entered in cypilot and checked by one revolution (M4); a
   measurement needs a mechanical sensor the drive does not have.
3. **psi:** coast-down on the phase-voltage sense (M3); the fixed-angle
   estimate was inaccurate.
4. **Apply:** reviewed, compared and approved by the cypilot operator
   (section 5.5).
5. **The startup aid on the same contract** (milestone C0): its run, step, ext_current_A and ext_vdc_V registers
   became the START_STARTUP_AID, CONTINUE (`motor-connected` at
   CONNECT_MOTOR), SET_READING and ABORT commands and the status message; the
   results (`unimoc.startup.results`) and the calibration stay registers. A
   CONTINUE is refused while the step measures or waits for its reading, so a
   queued click cannot cross the CONNECT_MOTOR barrier. cypilot follows with a
   UNIMOC release.
