# Bring-Up Guide

Commissioning a drive board: the startup aid (`HwStartup`) before and with
the motor, then the motor identification. Both run on `native_sim` (ztests,
pycyphal); neither has run on a board yet. The FSM is driven by the
commissioning commands (`uavcan.node.ExecuteCommand`) and stepped in the
Cyphal thread; its log lines go to RTT and to `uavcan.diagnostic.Record`.

`HwStartup` is a step-by-step bring-up wizard for commissioning a new UNIMOC
board.  It verifies the ADC signal chain, gate drivers, and DC-link voltage
measurement **before** any motor is connected, then performs current-sense and
ADC-trigger calibration with the motor attached.  All calibration results are
committed to NVM automatically when the sequence completes.

The FSM **never advances on its own**.  Each step completes its measurement,
logs the result through the Zephyr log, then pauses and waits for the command
CONTINUE before moving on.  This gives you time to review scope
traces and enter external meter readings.

The motor parameters are measured by the motor identification (below) or
entered by hand.

**From cypilot** (the operator app): select the drive, open the Control view
and use the **Startup aid** card (take control first). It shows the step and
what to do, takes the meter readings, and asks for the confirmation that the
motor is connected before phase 2. STOP ALL, the E-stop and a lost control
lease abort the run. The commands below are the same over yakut.

While the aid runs it owns the outputs: it releases the power stage itself,
so readiness SLEEP does not stop it. Abort it with the command ABORT,
the emergency stop or a restart.

## Commands and Status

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

## Equipment Required

| Item | Used in step(s) |
|------|-----------------|
| Cyphal/UAVCAN v1 bus + tool (e.g. **Yakut**, **Cymon**) | All steps |
| Oscilloscope (optional but recommended) | PWM_DISABLE, DUTY_FORCE_\* |
| Digital multimeter — DC voltage | DC_LINK_VOLTAGE_CHECK |
| AC/DC clamp-meter (or shunt + oscilloscope) | CURRENT_SENSE_CALIBRATION |
| Motor with UVW + PE leads, motor shaft free to rotate | Phase 2 steps |


## Phase 1 — No Motor Connected

> **Caution:** Do **not** connect a motor until the `CONNECT_MOTOR` step
> instructs you to do so.

### Step 0 — Start the FSM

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


### Step 1 — PWM_DISABLE

All gate-driver outputs are held at 50 % neutral duty.  The log confirms
the duty is applied and invites you to verify on a scope.

**Action:** Confirm PWM signals are toggling correctly on the scope, then
advance:

```
y cmd 42 514
```


### Step 2 — ADC_OFFSET_CAL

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


### Step 3 — ADC_NOISE_FLOOR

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


### Steps 4–6 — DUTY_FORCE_LOW / MID / HIGH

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


### Step 7 — DC_LINK_VOLTAGE_CHECK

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


### Step 8 — GATE_DRIVER_ENABLE_CHECK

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


### CONNECT_MOTOR barrier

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


## Phase 2 — Motor Connected

> ⚠️ **Caution:** Phase 2 injects live voltages into the motor windings.  An
> over-current (OC) trip limit equal to `oc_fraction × max_phase_current_A`
> (default 10 %) is active throughout.  The FSM transitions immediately to
> FAULT if this limit is exceeded.  Independently, the fast ISR trips the power
> stage at the hard limit `max_phase_current` (foc0 `max-phase-current-amps`: 120 A on Jacobi) and latches a
> fault until it is cleared.


### Step 10 — PHASE_ADC_ALIGNMENT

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


### Step 11 — CURRENT_SENSE_CALIBRATION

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


## Calibration Results and NVM Commit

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


## Aborting or Recovering from FAULT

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



## Motor Identification

The drive measures the electrical data of a PMSM at standstill, its flux
linkage by a coast-down and the Hall offset by a slow forced rotation
([`motor_identification_plan.md`](motor_identification_plan.md),
milestones I0 to I3 and M5 of I4). Run it after the startup aid, disengaged, with the
nameplate current limit in `unimoc.motor.limits.i_max`; the motor may jerk
once while it aligns, the shaft need not be locked for M1 and M2. M3 spins
the motor, M5 and M4 turn it slowly: they run only when requested and only
once the operator confirmed the free shaft (one confirmation for all; M5,
then M4, then M3).

| Command | Code | Parameter | Effect |
|---------|------|-----------|--------|
| START_IDENTIFICATION | `0x0201` (513) | `M1` to `M5` or a list such as `M1,M2,M5,M4,M3` (empty: `M1,M2`) | releases the outputs and runs the measurements; refused while engaged, while the startup aid runs or after an emergency stop |
| CONTINUE | `0x0202` (514) | `shaft-free` | M5, M4 and M3 wait for it once (state WAITING, needs SHAFT_FREE), then turn the motor |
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
- **M5, Hall offset and order (shaft free):** after the confirmation a d
  current of 30 % of the limit aligns the rotor at angle 0; the field ramps
  in 0.5 s to two electrical revolutions per second, settles for 0.25 s and
  turns two revolutions while the observer records every Hall edge against
  the forced angle; then it ramps through zero to the other direction and
  records two revolutions backward. Each edge is a sample of the offset
  (the boundary of the decoder's sector at offset + 60 degrees times the
  sector); the mean of both directions cancels the lag of the rotor behind
  the field, half their difference is that lag. It passes when every sector
  boundary was seen both ways within 10 degrees of the 60 degree grid. A
  swapped pair of Hall lines or of motor phases reverses the code sequence:
  M5 evaluates the edges as wired and with B and C swapped and reports the
  map whose codes follow the field, with the offset for it
  (`unimoc.observer.hall.map` 0 as wired, 1 B and C swapped; no rewiring).
  A rotated order of the lines only moves the offset. Without the Hall
  enable (`unimoc.observer.hall.enable` 0) the edges are recorded all the
  same, so M5 comes before the Hall fusion is switched on.
- **M4, one revolution at the set pole pairs (shaft free):** after M5 (one
  confirmation for M5, M4 and M3) the field turns exactly
  `unimoc.motor.pole_pairs` electrical revolutions with the current and
  speed of M5, ramped up and down, and holds the rotor 1 s at the end. With
  the right pole pairs the shaft made one revolution and stands where it
  started; the drive has no mechanical sensor to see it, so the operator
  checks a mark on the shaft (cypilot asks and lets the operator correct
  the pole pairs). The step always passes; `.turn_pole_pairs` names the
  pole pairs it turned with.

The progress is the commissioning status message with procedure
IDENTIFICATION (step 1 M1, 2 the d axis, 3 the q axis, 6 M3, 7 M5, 8 M4, 4 DONE,
5 FAULT; the counter of M5 is the number of edges recorded, of M4 the
electrical revolutions once turned),
the results are read-only registers, NaN until measured:
`unimoc.identify.result.R`, `.dead_time`, `.dead_time_voltage`, `.L_d`,
`.L_q`, `.L`, `.R_ac` (the M2 check), `.flux_pm` and `.flux_pm_spread` (the
M3 check), `.hall_offset` [rad] (NaN unless M5 passed), `.hall_deviation`,
`.hall_lag` [rad], `.hall_map` (NaN unless M5 passed) and `.turn_pole_pairs` (M4). The run writes no setting.
After the review, APPLY_IDENTIFICATION (`0x0205`, 517) writes the results
into the settings in one validated transaction, like a register write
(while engaged it waits for the disengage where a register write would);
STORE keeps them. Its parameter names the results: `R`
(`unimoc.motor.stator.R`), `dead_time` (`unimoc.control.dtc.dead_time`),
`L_d`, `L_q` (`unimoc.motor.pmsm.*`), `L` (`unimoc.motor.stator.L`),
`flux_pm` (`unimoc.motor.pmsm.flux_pm`), `hall`
(`unimoc.observer.hall.offset` and `.map`) or a list such as
`R,L_d,L_q,L,hall`; empty applies every result whose measurement passed.
A named result that has not passed (not measured in the last run, or its
check failed) refuses the whole command
with BAD_STATE, as does a running procedure; nothing is applied then. The
Hall fusion stays as it is: `unimoc.observer.hall.enable` 1 switches it on,
and `unimoc.motor.stator.R_temperature` stays the operator's (the winding
temperature of the M1 run). Every wait of the run
is counted in control cycles, so it takes the same virtual time in a paused
simulation. M3 needs a bench check of the
gate-driver idle levels (both gates of a leg low while MOE = 0) and of the
phase-voltage sense with open terminals first.

```
y cmd 42 513 M1,M2                 # START_IDENTIFICATION
y r 42 unimoc.identify.result.R
y cmd 42 513 M3                    # coast-down: the motor spins
y cmd 42 514 shaft-free            # CONTINUE once the shaft turns freely
y cmd 42 513 M5                    # Hall offset: the motor turns slowly both ways
y cmd 42 514 shaft-free
y r 42 unimoc.identify.result.hall_offset   # then into unimoc.observer.hall.offset
y r 42 unimoc.identify.result.hall_map      # and into unimoc.observer.hall.map
y cmd 42 513 M4                    # one shaft revolution at the set pole pairs: check the mark
y cmd 42 514 shaft-free
y r 42 unimoc.identify.result.flux_pm
y cmd 42 517 R,dead_time,L_d,L_q,L,flux_pm,hall   # APPLY_IDENTIFICATION (empty: all passed)
y cmd 42 65530                     # STORE
```
