# VDC Reference

What the VDC application (`apps/vehicle/`) does on the bus: the vehicle node,
the central node of the cart ([`system_plan.md`](system_plan.md), section
5.3) and, in the e-bike build, the controller of an e-bike. Its registers
are `unimoc.vehicle.*`. It has no hot
path; its Cyphal node runs in a Zephyr thread
(`hardware/zephyr_common/vdc_runtime.cpp`, application core
`src/vdc/vdc_node.cpp`, portable logic in `lib/vehicle/`). The board is
planned in [`zuse_plan.md`](zuse_plan.md).

- **Readiness.** For each wheel drive of `unimoc.vehicle.drive_node_ids`
  (default 10, 11, 12, 13; 255: no drive) the readiness on 1024 + its
  node-ID at `unimoc.vehicle.readiness_rate` (10 Hz): `ENGAGED` while
  `unimoc.vehicle.engage` is 1 (with the e-bike: and the e-bike asks for
  the drives), `STANDBY` otherwise.
- **Drive status.** The `unimoc.cart.DriveStatus` of each wheel, from the
  node configured for it. A wheel is available while its status is not
  older than `unimoc.vehicle.status_timeout` (0.1 s), the drive is engaged with
  its power stage on, without a trip and not in limp-home.
- **Wheel command.** At `unimoc.vehicle.cycle_rate` (250 Hz) the torque
  request `unimoc.vehicle.torque_request` (N m, positive forward) split onto the
  available wheels: `unimoc.vehicle.front_share` (0.5) on the front axle, both
  wheels of an axle the same torque within the smaller torque window of the
  two, so a lost drive takes its axle out and the other axle takes the
  request (no yaw moment). A wheel without a drive (255) does not count: an
  axle with one drive is single-track (a bicycle) and that drive takes the
  axle's torque alone. Zero for every wheel while not engaged.
- **Pedal control.** With `unimoc.vehicle.pedal_control` 1 the request comes
  from the `unimoc.cart.PedalState` of the pedal unit (subject 111) and the
  gear instead of `unimoc.vehicle.torque_request`
  (`lib/vehicle/src/pedal_map.hpp`):
  - brake first: the brake pedal brakes against the motion with up to
    `unimoc.vehicle.brake_torque` (30 N m), fading out below 0.15 m/s, so it
    never drives the other way;
  - gears: `unimoc.vehicle.gear` (-1 reverse, 0 neutral, 1 to 3; neutral after
    every start), `unimoc.vehicle.active_gear` shows the one in effect. A
    change of direction waits in neutral until the cart stands. Forward
    gears above the first need the release `unimoc.vehicle.gear_release`
    (1 to 3, volatile: 1 after every start, set from the display or a
    phone); a gear above it is refused, and lowering it lowers the gear at
    once;
  - the drive pedal asks for up to `unimoc.vehicle.drive_torque` (30 N m) in
    every gear, so the cart climbs a slope in the first gear too. The gears
    differ in `.speed_limit` [m/s] and the speed ramp `.acceleration`
    [m/s^2, 0: none] under `unimoc.vehicle.reverse.*` and
    `unimoc.vehicle.gear1.*` to `gear3.*` (factory 4 km/h 0.5 m/s^2, 6 km/h
    0.5 m/s^2, 12 km/h 1 m/s^2, 20 km/h without a ramp). With a ramp the
    limit starts at the speed of the cart when the pedal is pressed and
    rises at most 0.3 m/s ahead of it: gentle on the flat, the full torque
    uphill where the cart lags;
  - speed limit: the drive torque fades out over the top 10 % below the
    limit and turns into regenerative braking above it; rolling against the
    gear or in neutral is held to the limit of that direction by braking;
  - without a pedal state for `unimoc.vehicle.pedal_timeout` (0.1 s) the VDC
    brakes gently (0.2 of the brake torque) and reports ADVISORY.

  **Gear buttons.** One illuminated button per gear (R, N, 1, 2, 3) on
  GPIOs of the VDC (devicetree `zephyr,user`: `gear-button-gpios`,
  `gear-lamp-gpios`; the hardware in [`zuse_plan.md`](zuse_plan.md),
  section 2.7). A press requests its gear like the register; two buttons
  at once select nothing, a button held longer than 2 s counts as stuck
  (ignored, ADVISORY). Lamps: lit = active gear, slow blinking = waiting
  (reverse while rolling), fast blinking for a second = not released.

  The speed of the cart `unimoc.vehicle.cart_speed` [m/s] is the mean wheel
  speed of the fresh drives (cart frame) times the rolling radius
  `unimoc.vehicle.rolling_radius` [m/rad, 0.165 for the 4.00-6 tyre].
- **State.** `unimoc.vehicle.drive_available`, `.wheel_speed`,
  `.estimated_torque` and `.wheel_torque` (per wheel, read-only); the
  heartbeat health is ADVISORY while a configured drive is not available.

## E-bike

With `CONFIG_UNIMOC_EBIKE=y` (off by default, only on `native_sim` until a
board has the inputs) the VDC is the controller of a pedal-assist e-bike
([`ebike_plan.md`](ebike_plan.md)); `unimoc.vehicle.role` reads `ebike`
instead of `cart`. The crank torque and cadence sensor (E-Rider T9N) and the
display (KT-LCD8, Kunteng protocol) are inputs of the VDC and feed the
assist law (`lib/ebike/`, `src/ebike/`); its torque is the torque request,
split onto the drives as above. The drives stay plain drives: one on the
rear wheel is `unimoc.vehicle.drive_node_ids` 255, 255, its node-ID, 255.

- Low speed: the motor torque follows the pedal torque
  (`unimoc.vehicle.ebike.torque_ratio`); above the crossover speed the motor
  power follows the pedal power. The assist ratio is the base ratio of the
  display level (`unimoc.vehicle.ebike.gain_1` to `gain_5`) times
  `exp(pedal power / unimoc.vehicle.ebike.power_scale)`, limited to
  `unimoc.vehicle.ebike.max_ratio`. It fades out below the speed limit of
  the display, stays within the drive torque limit of the drives (their
  drive status) and ramps (`rise_time`, `fall_time`).
- Engagement on demand: the VDC engages the drives while the crank turns at
  a display level above 0, and for `unimoc.vehicle.ebike.engage_hold`
  afterwards; `unimoc.vehicle.engage` (1 by default in this build) is the
  switch above it. A trip or a power stage fault of a drive latches the
  e-bike off until the pedals stood still for
  `unimoc.vehicle.ebike.rearm_time`. Without a display request for
  `unimoc.vehicle.ebike.display_timeout` the level counts as 0.
- The display gets its status from the drive status: the battery bars from
  the DC-link voltage, the speed from the wheel speed, the battery current
  (sum) and the motor temperature (highest), the error code on a fault.
- Registers (`unimoc.vehicle.ebike.*`, in RAM like every VDC register):
  `pulses_per_rev`, `wheel_circumference` [m], `gear_ratio` (revolutions of
  the drive's wheel speed per wheel revolution), `battery_cells`,
  `nominal_voltage`, `gain_1` to `gain_5`, `power_scale`, `max_ratio`,
  `torque_ratio`, `torque_deadband`, `min_cadence`, `speed_taper`,
  `rise_time`, `fall_time`, `engage_hold`, `rearm_time`, `display_timeout`,
  `torque_offset` [N m]. A write applies at once and restarts the pedal
  observer and the assist ramp. The direction of the motor is the drive's
  `unimoc.cart.reversed`. The defaults are untuned starting values: try them
  on the bench first.
- Torque sensor offset: `unimoc.vehicle.ebike.torque_offset` is the reading
  at zero load the pedal observer starts with; it learns the offset while
  the crank stands still. The learned value is lost at a restart until the
  VDC stores its registers.
- Hardware: none at the moment; a VDC board with a crank sensor and a
  display port adds an `ebike_io.cpp` to its platform.
- `native_sim`: the simulated rider and display
  (`hardware/zephyr_sim/sim_ebike.hpp`) are registers (volatile):
  `unimoc.sim.pedal_cadence` [rad/s, 0: standstill],
  `unimoc.sim.pedal_torque` [N m, at standstill the sensor offset],
  `unimoc.sim.display_on` (bit: the display polls),
  `unimoc.sim.display_level` (0 to 7), `unimoc.sim.display_max_speed`
  [km/h, 10 to 63], `unimoc.sim.display_light` and the read-only
  `unimoc.sim.display_frames` (status frames the VDC answered). The pytest
  scenario `unimoc.app.vehicle.cyphal_integration.ebike` builds it and plays the
  rear-wheel drive.

## Storage and node-ID

The registers live in RAM: every start begins with the defaults; the
node-ID is `CONFIG_UNIMOC_VEHICLE_NODE_ID` (1; `--node-id=<n>` in the
simulation). The port-IDs are the ones of the drives (wheel command 110,
drive status 214, pedal state 111) and read-only.
