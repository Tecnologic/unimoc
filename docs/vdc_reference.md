# VDC Reference

What the VDC application (`apps/vehicle/`) does on the bus: the vehicle node,
the central node of the cart ([`system_plan.md`](system_plan.md), section
5.3), of an e-bike too. Its registers are `unimoc.vehicle.*`. It has no hot
path; its Cyphal node runs in a Zephyr thread
(`hardware/zephyr_common/vdc_runtime.cpp`, application core
`src/vdc/vdc_node.cpp`, portable logic in `lib/vehicle/`). The board is
planned in [`zuse_plan.md`](zuse_plan.md).

- **Readiness.** For each wheel drive of `unimoc.vehicle.drive_node_ids`
  (default 10, 11, 12, 13; 255: no drive) the readiness on 1024 + its
  node-ID at `unimoc.vehicle.readiness_rate` (10 Hz): `ENGAGED` while
  `unimoc.vehicle.engage` is 1, `STANDBY` otherwise.
- **Drive status.** The `unimoc.cart.DriveStatus` of each wheel, from the
  node configured for it. A wheel is available while its status is not
  older than `unimoc.vehicle.status_timeout` (0.1 s), the drive is engaged with
  its power stage on, without a trip and not in limp-home.
- **Axles and drives** are the setting `unimoc.vehicle.drive_node_ids`
  (front left, front right, rear left, rear right; 255: no drive): a cart
  with four drives, phase 1 with the two rear wheels, a bicycle with one
  drive on the rear wheel.
- **Wheel command.** At `unimoc.vehicle.cycle_rate` (250 Hz) the torque
  request `unimoc.vehicle.torque_request` (N m, positive forward) plus the
  assist of the pedal generator, split onto the available wheels:
  `unimoc.vehicle.front_share` (0.5) on the front axle, both wheels of an
  axle the same torque within the smaller torque window of the two, so a
  lost drive takes its axle out and the other axle takes the request (no
  yaw moment). A wheel without a drive does not count: an axle with one
  drive is single-track (a bicycle) and that drive takes the axle's torque
  alone. Zero for every wheel while not engaged.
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
  - rider input: the pedal unit and the pedal generator are exchangeable
    inserts. The VDC takes the one that reports (the pedal unit first) as
    the rider input, read-only `unimoc.vehicle.rider_input` (0 none, 1 the
    pedals, 2 the pedal generator). With the generator alone its assist
    drives and its coaster brake brakes (below), without drive pedal and
    reverse; with the pedal unit a generator still adds its assist and its
    coaster brake (the larger brake counts). The input changes only at
    standstill; the first one is taken at once;
  - without a fresh rider input for `unimoc.vehicle.pedal_timeout` (0.1 s,
    the status timeout for the generator) the VDC brakes gently (0.2 of the
    brake torque, no assist) and reports ADVISORY; a lost input is not
    handed to the other one while the cart rolls.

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

## Pedal generator and e-bike

The pedal generator (Gramme, [`system_plan.md`](system_plan.md) section
7.2.3) is a plain drive that the VDC runs as a generator. A vehicle with one
wheel drive and a generator is a chainless e-bike: no role, no build
variant, only the settings `unimoc.vehicle.drive_node_ids` (the rear wheel)
and `unimoc.vehicle.generator_node_id`.

- **Generator.** `unimoc.vehicle.generator_node_id` (255: none) names the
  drive. The VDC sends its readiness with the wheel drives (on 1024 + its
  node-ID, `uavcan.pub.readiness_generator.id`) and at the cycle rate its
  braking torque on subject 114 (`uavcan.pub.generator_torque.id`,
  `uavcan.si.unit.torque.Scalar.1.0`): `unimoc.vehicle.generator.resistance`
  [N m s/rad, 0.1] times its speed, against the motion, so the pedal power
  rises with the square of the cadence. Zero while not engaged or without a
  fresh drive status of the generator (ADVISORY then, unless pedal control
  runs on the pedal unit: the generator insert is out).
- **Generator drive setup:** `uavcan.sub.torque_setpoint.id` 114,
  `uavcan.sub.wheel_command.id` 65535 (it is no wheel),
  `unimoc.cart.reversed` 0 (the VDC commands in its rotor frame). Its
  DC-link limit and trips hold without the VDC.
- **Pedal power.** The braking torque estimate times the speed of the
  generator's drive status, read-only `unimoc.vehicle.generator.pedal_power`
  [W].
- **Assist.** `unimoc.vehicle.generator.assist_ratio` (1.0, 0 to 20) times
  the pedal power at the mean wheel speed (at least 1 rad/s) is added to the
  torque request, forward only, at most `unimoc.vehicle.drive_torque`. With
  ratio 1 the wheels get the pedal power, as a chain would give it. Only
  forward pedaling counts: pedaled backward the generator takes power too,
  but that asks for the coaster brake.
- **Coaster brake** (`vehicle::CoasterBrake`, with pedal control). Pedaled
  backward faster than `unimoc.vehicle.generator.coaster_speed` [rad/s of
  the generator shaft, 2; 0: off] the generator holds the cranks with
  `unimoc.vehicle.generator.coaster_resistance` [N m s/rad, 2] instead of
  the pedal resistance: they barely turn while the rider pushes back. The
  holding torque per `unimoc.vehicle.generator.coaster_torque` [N m, 5] is
  the brake travel (0 to 1), braked like the brake pedal: against the
  motion with up to `unimoc.vehicle.brake_torque`, fading out at
  standstill. Pushing harder turns the cranks a little faster and brakes
  harder; letting go releases the brake; the first forward turn ends it.
  It needs a fresh generator: without one (or without a battery,
  system plan section 7.2.4) only a mechanical brake is left.

## Storage and node-ID

The registers live in RAM: every start begins with the defaults; the
node-ID is `CONFIG_UNIMOC_VEHICLE_NODE_ID` (1; `--node-id=<n>` in the
simulation). The port-IDs are the ones of the drives (wheel command 110,
drive status 214, pedal state 111) and read-only.
