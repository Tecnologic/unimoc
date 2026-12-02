# Plan: Pedal Assist

> **Status:** implemented and tested under twister on `native_sim`
> (`lib/ebike/`, `src/ebike/`, `tests/lib/ebike/`, `tests/ebike/`, the e-bike
> tests of `tests/vdc/vdc_node`, the pytest scenario
> `unimoc.app.vdc.cyphal_integration.ebike` with the simulated rider). No
> board carries the e-bike inputs yet: `CONFIG_UNIMOC_EBIKE` depends on
> `native_sim`, and a VDC board with a crank sensor and a display port adds
> an `ebike_io.cpp` to its platform. Nothing is verified on hardware or on a
> real KT-LCD8.

## 1. Goal

An e-bike is a vehicle like the cart: the vehicle node (the VDC, later on
Zuse) reads an E-Rider T9N torque and cadence sensor in the bottom bracket,
talks to a KT-LCD8 display and commands a drive (Jacobi) on the hub or
mid-drive motor over the bus. The assist is computed in the vehicle: pedal
torque at low speed, pedal power at higher speed, with a gain that rises
exponentially with the pedal power. The base assist level comes from the
display. With a pedal generator (Gramme, `system_plan.md` section 7.2.3) as
a second drive the same vehicle builds a chainless bicycle.

## 2. Decisions

- **The vehicle decides, the drive drives.** The e-bike is a build variant
  of the VDC application (`CONFIG_UNIMOC_EBIKE`, role `ebike`): its torque
  is the torque request of the VDC, split onto the drives like the cart's
  (one drive on a single-track axle takes it alone), and its engagement is
  the readiness of the VDC. The drives run their normal firmware and know
  nothing of the e-bike, so every drive feature (limits, derating, trips,
  the wheel command timeout) holds for it, and the same drives serve the
  cart, the e-bike and the pedal generator.
- **Portable logic in `lib/ebike/`** (no Zephyr, ztest coverage), the
  control in `src/ebike/` (no Zephyr), drivers in the platform
  (`ebike_io.cpp`), fake pedal and display inputs for `native_sim`.
- **Nothing in a zero-latency context.** The VDC has none; the crank torque
  is read by its Cyphal thread, the cadence pulse is captured by a GPIO
  interrupt with a timestamp. The bus adds a wheel command period (4 ms at
  250 Hz) to the assist, far below its ramps (0.15 s down, 0.5 s up).
- **The display stays a replaceable driver.** The KT-LCD8 (Kunteng UART
  protocol) first, behind an interface of telemetry out and user input in
  (assist level, light, wheel size, speed limit, current limit). The protocol
  is implemented from its frame layout; the EBiCS firmware is a reference only,
  it carries no license file, so its code is not copied.

## 3. Sensor

E-Rider T9N (ebikes.ca product page):

| | |
|---|---|
| Torque | 1.5 V to 3.5 V, 70 Nm/V, both pedals |
| Cadence | single wire, 36 poles per revolution (10 degrees); a vendor text gives 18, so the pulse count is a parameter |
| Direction | not available (single wire), so no back-pedal detection |

Wiring: pin 1 +12 V (the sensor accepts 5 to 15 V), the cadence pulse (pull-up to 3V3), the torque (through a
2/3 divider, so 3.5 V at the sensor is 2.3 V at the ADC), ground. The `ebike_io.cpp` of the board undoes the divider and
converts to torque above the nominal 1.5 V rest voltage. The offset of the individual sensor is trimmed by the
observer.

## 4. Pedal observer (`lib/ebike/src/pedal_observer.hpp`)

- **Cadence:** Kalman filter on crank angle and cadence. Each pulse is an angle
  measurement (pulse index times pulse angle, modulo one revolution). The
  platform hands in the age of each pulse, so the estimate does not depend on
  the step jitter. An overdue pulse limits the cadence, so it decays during a
  stop; without pulses for 0.5 s the crank counts as standing still.
- **Torque:** the samples are averaged per pulse interval; the mean over the
  last half revolution cancels the twice-per-revolution pedal-stroke ripple at
  any cadence (delay up to half a stroke, in angle, not time). A plain
  low-pass (20 ms) is provided for display and diagnosis.
- **Power:** mean torque times cadence.
- **Offset:** follows the reading while the crank stands still, only within
  3 Nm of the current offset (a foot on a pedal is not a zero), time constant
  30 s after 1 s of standstill. The register `unimoc.vehicle.ebike.torque_offset`
  is the initial offset. `EbikeControl::OffsetToStore()` offers the learned
  one for storing (at standstill, while the drives are not requested, once it
  moved 0.1 N m from the stored value and at most once a minute, for flash
  wear); the VDC keeps its registers in RAM so far, so the learned offset is
  lost at a restart until the VDC stores its registers.

## 5. Assist law (`lib/ebike/src/assist_controller.hpp`)

With the pedal torque after a deadband, the cadence and the pedal power
`P_p = torque * cadence`:

- Assist ratio `g = min(g_level * exp(P_p / P_scale), g_max)`, with a base
  ratio per display level (level 0 is off).
- Motor torque `g * torque * rho`, `rho = min(rho_max, cadence / motor_speed)`.
  At low speed the motor torque follows the pedal torque (`rho_max`, "torque
  ratio"); above the crossover speed `cadence / rho_max` the motor power equals
  `g` times the pedal power. The two regimes join without a step.
- Fades out over a speed range below the display's speed limit, limited to
  the torque limit (display current limit and drive limits), ramps slowly up
  (0.5 s to the limit) and quickly down (0.15 s).
- Zero without pedaling, below the minimum cadence, at level 0, and without a
  valid speed or torque limit.

The defaults are a starting point (level gains 0, 0.3, 0.6, 1.0, 1.5, 2.0;
`P_scale` 300 W; maximum ratio 4; torque ratio 0.5; deadband 2 Nm), none is
tuned. They are the `unimoc.vehicle.ebike.*` registers ([`vdc_reference.md`](vdc_reference.md), "E-bike"). The speed
limit of the display (km/h) becomes a wheel speed of the drives with the wheel
circumference and the gear ratio. The display's current limit code is not used
yet: the torque limit is the drive torque limit of the drives' status (motor and battery limits).

## 6. Display protocol (`lib/ebike/src/kunteng_protocol.hpp`)

The Kunteng protocol of the KT-LCD3/5/8 family, implemented from its frame
layout (the EBiCS firmware was read as a reference, nothing was copied).

- Display to controller, 13 bytes about every 100 ms: assist level, light,
  wheel size code, speed limit, motor characteristic, power assist mode, current
  limit code. End bytes `0x32` or `0x37`, then `0x0E`. Checksum: xor of all bytes
  except byte 5, xored with a constant (10 for most displays; the decoder adopts
  another constant after two frames in a row show it).
- Controller to display, 12 bytes as the answer to each valid request: battery
  bars, nominal voltage, wheel period (the display derives the speed with its
  own wheel size, so the wheel size setting of the display and the
  controller's circumference have to match), error code, mode bits, battery
  current in quarter amps, motor temperature minus 15.
- `DisplayDecoder` finds frames in the UART byte stream with a sliding 13-byte
  window, so it needs no DMA length tricks and resynchronizes by itself.

Unverified against a real KT-LCD8: the temperature offset, the wheel size
code mapping (kept raw), the error codes (any fault reports code 1) and the
checksum constant of this display.

## 7. Integration

**Engagement on demand** (`src/ebike/ebike_control.*`, `VdcNode::AttachEbike()`): the e-bike asks for the
drives while the crank turns at a display level above 0 and for the engage hold (2 s) afterwards; the VDC then
publishes their readiness `ENGAGED` (while `unimoc.vehicle.engage` is set, 1 by default in this build) and its
torque as the wheel command. A trip or a power stage fault in a drive status latches the e-bike off until the
pedals stood still for the re-arm time (1 s), so a persistent fault cannot re-engage the drives in a loop. A
silent display (2 s) counts as level 0, so there is no assist without a display. The assist torque ramps up in
0.5 s and down in 0.15 s. The status for the display comes from the drive status (DC-link voltage, wheel
speed, battery current, motor temperature).

**Hardware:** the display needs a UART (9600 8N1). Without a free UART receive pin, `EdgeUartDecoder`
rebuilds the bytes from timestamped edges of a GPIO in a thread. Not verified: the logic levels of the display
(5 V on the receive line?), the interrupt latencies.

**Switch.** `CONFIG_UNIMOC_EBIKE` is off by default, because the assist parameters are untuned and the vehicle
engages the drives by itself. The pytest scenario `unimoc.app.vdc.cyphal_integration.ebike` builds the simulated
VDC with it: the simulated rider and display are the volatile registers `unimoc.sim.pedal_cadence`,
`pedal_torque`, `display_on`, `display_level`, `display_max_speed`, `display_light` and `display_frames`
([`vdc_reference.md`](vdc_reference.md), "E-bike"), for pytest and yakut; the client plays the rear-wheel
drive (`tests/integration/vdc_sim/test_ebike_vdc.py`, marker `ebike`).

## 8. Open points

Tuning on the bench and on the road; the display on a real KT-LCD8; a VDC
board with the e-bike inputs and its `ebike_io.cpp` (cadence capture,
display line, UART); the logic levels; brake, light and throttle inputs;
the display's current limit code; storing the learned torque offset once
the VDC stores its registers.
