# Cyphal Interface

How UNIMOC nodes are configured, commanded and traced over Cyphal/CAN FD:
the stack, the registers, the ports of the drive, the commands, the traces
and the simulation as a Cyphal node. The cart messages are in
[`system_plan.md`](system_plan.md), section 6; the VDC and its registers
(`unimoc.vehicle.*`) in [`vdc_reference.md`](vdc_reference.md).

[Cyphal](https://opencyphal.org/) v1.0 on CAN FD. The same node code runs on
the STM32H7 boards (FDCAN1) and on `native_sim`; only the CAN interfaces and
the simulation registers are platform specific. Every frame runs at
1 Mbit/s in both phases for now.

Where it runs: on `native_sim` (ztest, pytest with pycyphal, yakut); the
drive ran on a NUCLEO-H743ZI with a transceiver module and a CAN FD adapter
([`zephyr_workflow.md`](zephyr_workflow.md), "Cyphal on a NUCLEO-H743ZI").
On Jacobi the manual pytest `tests/integration/cyphal_hw/` is the first
check. The firmware update over Cyphal is in
[`zephyr_workflow.md`](zephyr_workflow.md), "Bootloader and firmware update".

## Stack

| Layer | Where | Content |
|---|---|---|
| DSDL | `dsdl/unimoc/`, `lib/cymon/dsdl/cymon/` + OpenCyphal public types | Vendor types `unimoc.drive.CurrentSetpoint.0.1`, `unimoc.drive.Telemetry.0.1`, `unimoc.sim.Plant.0.1`, the cart types `unimoc.cart.*.0.1`, the trace types `cymon.*.0.1`; Nunavut generates the C serialization at configure time |
| Transport | `lib/cyphal/canard_transport.*` | libcanard 4.0 with an O1Heap arena, one TX queue per CAN interface (redundant interfaces, mixed MTU) |
| Node | `lib/cyphal/node.*` | Heartbeat, `uavcan.node.port.List`, GetInfo, `uavcan.register.List/Access`, ExecuteCommand, plug-and-play (`uavcan.pnp.NodeIDAllocationData.1.0`), `uavcan.diagnostic.Record`, application services on register-assigned IDs (`AddServer()`) |
| Drive application | `src/drive/` | Settings registers, arming, setpoints, telemetry, commands, the cart wheel drive (`cart_control.*`) |
| Traces | `src/trace/`, `lib/cymon/` (cymon-lib 0.2) | cymon services, float mirror of the control state sampled in the control cycle |
| Zephyr glue | `hardware/zephyr_common/` | Cyphal thread, CAN interface on the chosen `zephyr,canbus`, log backend to `uavcan.diagnostic.Record` |
| Platform | `hardware/zephyr_stm32h7/`, `hardware/zephyr_sim/` | STM32H7: transceiver standby pin. Sim: slcan pseudo terminals, plant registers and plant trace, the register description file (`register_file.cpp`) |

libcanard, O1Heap and the public regulated data types are pinned in
`west.yml`; Nunavut is a Python requirement
(`pip install -r unimoc/scripts/requirements-cyphal.txt`).

## Node ID, identity and plug-and-play

`uavcan.node.id` is 0 on a fresh drive: the node then requests an ID with
`uavcan.pnp.NodeIDAllocationData.1.0` (an allocator such as
`yakut monitor --plug-and-play <db>` answers) and stores the allocated ID.
The simulation starts with node-ID 10 (`--node-id=<n>` overrides it per
process, `--cart-wheel=<n>` the cart wheel).  GetInfo reports the name from `uavcan.node.description`, the
hardware version of the platform, the software version from `apps/drive/VERSION`, the
git hash as `software_vcs_revision_id` and the hwinfo device ID as unique-ID
(also the register `uavcan.node.unique_id`).
A changed node-ID or port-ID takes effect after a restart.

## Nodes and register namespaces

Each kind of node has its application registers under one namespace, so a
tool tells the nodes of a vehicle apart by them:

| Node | Hardware | Registers |
|---|---|---|
| drive | Jacobi (wheels, the pedal generator Gramme) | the settings of the motor and its control (`unimoc.motor.*`, `unimoc.control.*`, `unimoc.cart.*`, ...), `unimoc.drive.*` (with the battery limits `unimoc.drive.battery.*`) |
| vehicle | Zuse (on the NUCLEO-H743ZI until it exists) | `unimoc.vehicle.*` ([`vdc_reference.md`](vdc_reference.md)) |
| battery | Volta (planned) | `unimoc.battery.*` (planned) |
| throttle | Drais, the pedal unit (planned) | `unimoc.throttle.*` (planned) |

No node has a role register. A drive is a drive whatever it moves: the
vehicle decides whether it runs a wheel or the pedal generator. What a
vehicle is (a cart with four drives, an e-bike with one wheel drive and a
generator) is its settings: the drives per axle
(`unimoc.vehicle.drive_node_ids`) and the generator
(`unimoc.vehicle.generator_node_id`).

## Settings via registers

Every persistent setting (`ForEachRegister()` in
`lib/settings/settings_registers.hpp`, 138 registers) is a Cyphal register
under the same name; `yakut rl <node>` lists them.  Units and floats are
`real32[1]`, counts and enums `natural8[1]`, `uavcan.node.id` and the port-IDs
`natural16[1]`, the name a string; writes accept any numeric type.  A write is
validated against the hardware capabilities and changes the RAM settings
only; a rejected write answers with the unchanged value.  The drive applies
new settings to the controller while it is disengaged (at the latest when it
engages).  While engaged, the gains of the current, speed and position loops
(`unimoc.control.current.*`, `unimoc.control.speed.*`, the position gains,
limits and tolerances), the telemetry rate and the command timeout take
effect at once without a restart (live tuning); any other change waits for
the disengage and also holds back live tuning until then.  Such a write is
reported with a `uavcan.diagnostic.Record` warning ("settings wait for the
disengage: <register>", then "waiting settings applied"), and the read-only
`unimoc.settings.pending` (bit) reads 1 while changes wait.  `ExecuteCommand STORE_PERSISTENT_STATES` (65530) saves them to
flash, refused (`BAD_STATE`) while the power stage is enabled.

## Register description file

Every register is described next to its definition: the settings in
`ForEachRegister()`, the other registers in their provider
(`RegisterProvider::Describe()`). The description holds the unit (taken from
the unit type of a setting where it has one), the limits of the validation
that hold for the register alone, when a write takes effect (`immediate`,
also while engaged; `disengaged`; `restart`) and one line of help. The
simulation writes all of it as JSON and exits:

```sh
unimoc/apps/drive/build/sim/zephyr/zephyr.exe -flash=/tmp/fresh.bin --describe-registers=registers.json
```

One entry per register in the order of `uavcan.register.List`: name, value
type and size, `mutable`, `persistent`, the value of a fresh simulated node as
`default`, `unit`, `min`, `max`, `applies` and `help`; the schema is in
[`settings_plan.md`](settings_plan.md). The firmware CI and every release attach it as
`unimoc-registers-<version>.json`. Tools such as
[cypilot](https://github.com/Tecnologic/cypilot) pick it by the software
version and VCS revision of GetInfo. The limits are a hint: the node's
validation decides, also on limits between registers or of the hardware
(named in the help).

## Ports of the drive

| Register | Default | Type | Function |
|---|---|---|---|
| `uavcan.sub.readiness.id` | 65534: 1024 + node-ID | `reg.udral.service.common.Readiness.0.1` | `ENGAGED` (3) releases the power stage, `SLEEP`/`STANDBY` disable it; one subject per drive (below) |
| `uavcan.sub.current_setpoint.id` | 107 | `unimoc.drive.CurrentSetpoint.0.1` | d/q current setpoint [A] |
| `uavcan.sub.torque_setpoint.id` | 100 | `uavcan.si.unit.torque.Scalar.1.0` | Torque [N m], converted to i_q with 3/2 p ψ_PM |
| `uavcan.sub.speed_setpoint.id` | 101 | `uavcan.si.unit.angular_velocity.Scalar.1.0` | Mechanical speed [rad/s], speed loop of the control thread, limited to the motor speed range |
| `uavcan.sub.position_setpoint.id` | 102 | `uavcan.si.unit.angle.Scalar.1.0` | Mechanical position [rad] from home (the estimate at start, or the stop of the last homing run); the drive plans the move ([Positioning](drive_reference.md#positioning)) |
| `uavcan.sub.servo_setpoint.id` | 108 | `reg.udral.physics.dynamics.rotation.Planar.0.1` | UDRAL servo: the commanded (non-NaN) field selects position, speed or torque; position with velocity (and torque) is an external trajectory ([Positioning](drive_reference.md#positioning)) |
| `uavcan.pub.telemetry.id` | 212 | `unimoc.drive.Telemetry.0.1` | Current controller trace at `unimoc.telemetry.rate` (20 Hz) |
| `uavcan.sub.wheel_command.id` | 110 | `unimoc.cart.WheelCommand.0.1` | Cart: torque per wheel from the VDC; the drive takes `unimoc.cart.wheel` |
| `uavcan.sub.pedal_state.id` | 111 | `unimoc.cart.PedalState.0.1` | Cart: pedals for limp-home mode |
| `uavcan.sub.battery_status.id` | 112 | `unimoc.cart.BatteryStatus.0.1` | Cart: current limits of the BMS, replace `unimoc.drive.battery.*` while fresh |
| `uavcan.pub.drive_status.id` | 214 | `unimoc.cart.DriveStatus.0.3` | Cart: wheel speed, torque, drive and brake torque limits, DC link, flags at `unimoc.cart.status_rate` (50 Hz) |
| `uavcan.pub.commissioning.id` | 215 | `unimoc.drive.CommissioningStatus.0.1` | Commissioning (startup aid, motor identification): step, state, needs, progress, passed and failed steps; on every change, 2 Hz in a run, 0.5 Hz otherwise ([Commands and Status](bring_up_guide.md#commands-and-status)) |
| `uavcan.pub.homing_state.id` | 204 | `uavcan.primitive.scalar.Natural8.1.0` | Homing: 0 IDLE, 1 SEARCHING, 3 DONE, 4 FAULT; on every change, 2 Hz while searching, 0.5 Hz otherwise ([Homing](drive_reference.md#homing)) |
| `uavcan.pub.sim_plant.id` (sim only) | 213 | `unimoc.sim.Plant.0.1` | Plant truth: phase currents, shaft angle and speed, torque, Hall code |
| `uavcan.srv.cymon_variables.id` | 120 | `cymon.GetVariableList.0.1` | Trace variables: index -> name and unit |
| `uavcan.srv.cymon_buffer_info.id` | 121 | `cymon.GetBufferInfo.0.1` | Capture limits and the tick period (62.5 us) |
| `uavcan.srv.cymon_setup.id` | 122 | `cymon.SetupCapture.0.1` | Channels, sample period, samples, pre-trigger depth |
| `uavcan.srv.cymon_arm.id` | 123 | `cymon.ArmTrigger.0.1` | Arm (rising, falling, hysteresis, immediate) or disarm |
| `uavcan.srv.cymon_read.id` | 124 | `cymon.ReadSamples.0.1` | Capture state; once complete, the frames page by page |
| `uavcan.pub.cymon_trigger.id` | 65535 | `cymon.TriggerEvent.0.1` | Published when a capture triggers (disabled by default) |
| `uavcan.sub.cymon_trigger.id` | 65535 | `cymon.TriggerEvent.0.1` | Triggers the armed capture on another node's event (disabled by default) |

Each port has a read-only `.type` register.  Two enabled ports may not share
a subject-ID (or two services a service-ID): such a write is rejected, so to
swap two IDs, disable one port (65535) first.  The cymon trigger is the
exception: publishing and subscribing one shared trigger subject lets every
node of a bus trigger the others.  Readiness and setpoints must be
refreshed within `unimoc.control.command_timeout` (0.5 s): a missing
readiness disengages the drive, a missing setpoint falls back to zero
current.  The current vector is limited to `unimoc.motor.limits.i_max`.

The current limit falls with the estimated winding temperature (see
[Motor temperature](drive_reference.md#motor-temperature)) from `unimoc.motor.thermal.derate_start`
to zero at `unimoc.motor.thermal.limit`.

The battery current is limited as well, in every mode: the drive estimates
it from the mechanical power of the q current and the copper losses at the
estimated winding temperature ((k_t i_q ω + 3/2 R_s(T) |i|²) / V_dc,
inverter losses ignored) and limits i_q, every step of the control thread
at the present speed, to `unimoc.drive.battery.drive_current` when
motoring and to `unimoc.drive.battery.charge_current` when braking. With
the copper losses the drive limit also holds at standstill; the charge
limit takes the mechanical power alone, so the losses only lower the real
charge current.  The
charge limit falls linearly from `unimoc.drive.battery.regen_derate_voltage`
(factory values from the board: 45 V on Jacobi, 55 V in
the simulation) to zero at `unimoc.drive.battery.trip_voltage` (48 V on
Jacobi, at most 50 V; 58 V in the simulation), where the control cycle trips the power stage.  The trip
switches all transistors off: above the line-to-line back-EMF peak the
motor still feeds the DC link through the body diodes, so the trip level
must stay above the battery voltage and a brake chopper has to hold the
DC link (section 7.1 of [`system_plan.md`](system_plan.md)): the brake
chopper sits in the BMS controller, not in the drive.

The drive limit falls the same way at low voltage (section 7.2.1 of
[`system_plan.md`](system_plan.md)): linearly from
`unimoc.drive.battery.drive_derate_voltage` to zero at
`unimoc.drive.battery.cutoff_voltage` (factory 24 V and 22 V for the 24 V
cart, 8S LiFePO4), on a DC-link
reading low-pass filtered with 5 ms, in every mode and without the BMS or
the bus. It also caps a drive limit of the BMS. The charge limit is not
derated at low voltage, so braking still charges an empty battery. Without
a BMS (the 6S LiPo of the first cart tests) it is the only deep-discharge
protection on the cart.

## Readiness per drive and the heartbeat status

The factory value of `uavcan.sub.readiness.id` is 65534, "follows the
node-ID": the drive subscribes the readiness on subject 1024 + node-ID (1034
for node 10), so each drive of a bus is armed on its own subject, and a tool
or the VDC arms several drives by publishing on each of their subjects.
Writing another subject-ID fixes it (65535 disables it), writing 65534
returns to the node-ID; the register keeps the written value. A drive
without a node-ID (plug-and-play) subscribes once the ID is allocated. Two
ports on one subject are rejected, including the readiness subject of the
node-ID.

The vendor-specific status code of the heartbeat gives the drive state
without any other subscription (`cyphal::vendor_status`,
[`gui_plan.md`](gui_plan.md), section 3):

| Bits | Meaning |
|---|---|
| 0 to 2 | Power stage: 0 disabled, 1 enabled, 2 fault, 3 blocked (external enable missing, or the board inputs refuse the engage) |
| 3 | Engaged |
| 4 | Trip latched (overcurrent or overvoltage); `STANDBY` acknowledges it |
| 5 | Emergency stop latched until a restart (health CAUTION as well) |
| 6 | Settings wait for the disengage (`unimoc.settings.pending`) |
| 7 | Local control: the accelerator engages the drive, the bus readiness does not |

## Commands (uavcan.node.ExecuteCommand)

| Command | Effect |
|---|---|
| 65535 RESTART | Disengages and restarts (the simulation re-executes itself) |
| 65532 FACTORY_RESET | Factory settings in RAM and flash; refused while engaged |
| 65531 EMERGENCY_STOP | Disengages; engaging is refused until a restart |
| 65530 STORE_PERSISTENT_STATES | Saves the RAM settings to flash; refused while engaged |
| 768 (`0x0300`) RESET_TIMING | New statistics of the interrupt timing (below), in every state |
| 1024 (`0x0400`) START_HOMING | Starts a homing run ([Homing](drive_reference.md#homing)); refused unless engaged in position control |
| 512..517 (`0x0200`..`0x0205`) | The commissioning commands of the startup aid and the motor identification ([Commands and Status](bring_up_guide.md#commands-and-status)) |

Codes below `0x8000` are UNIMOC's own: `0x0200`..`0x02FF` commissioning,
`0x0300`..`0x03FF` diagnostics, `0x0400`..`0x04FF` motions; `0x0001`..`0x01FF` are
reserved.  A one-shot action is a command, not a
register write; enabling stays on the readiness subject, which the drive
needs refreshed (a lost master disengages it), and stopping is
EMERGENCY_STOP or readiness SLEEP.

## Traces (cymon)

The drive records up to 8 signals of the control cycle into a RAM ring
buffer (8 KB, `CONFIG_UNIMOC_TRACE_*`) and a tool reads the capture back over
the bus: the cymon protocol of [cymon-lib](../lib/cymon) (`lib/cymon`, 0.2),
driven by the **Scope** page of the host tool
[cymon](https://github.com/Tecnologic/cymon).  The control cycle copies its
state into a float mirror (`src/trace/trace_signals.hpp`) and samples it with
`cymon::Device::Tick()` at 16 kHz (zero latency: no lock, no kernel call, no
function pointer); the services run in the Cyphal thread
(`src/trace/trace_node.*`).

| IDs | Variables |
|---|---|
| 0..11 | `i_d`, `i_q`, `i_d_ref`, `i_q_ref` [A], `u_d`, `u_q` [V], `electrical_angle` [rad, 0 to 2 pi], `electrical_speed` [rad/s] (observer, one cycle late), `dc_link_voltage` [V], `i_a`, `i_b`, `i_c` [A] (newest sample) |
| 12..15 | Thermal model: `winding_temperature`, `stator_temperature` [degC], `rs_estimate` [Ohm] (the last stator resistance window of the observer), `rs_temperature` [degC] (its winding temperature; for the bench check of the dead-time compensation) |
| 16.. (sim only) | Plant truth: `sim.i_a`..`sim.i_c`, `sim.i_d`, `sim.i_q`, `sim.electrical_angle`, `sim.electrical_speed`, `sim.mechanical_speed`, `sim.torque` |

The sample period is a whole multiple of the control cycle; a capture of
8 channels by 256 frames takes about 0.4 s of bus time at 1 Mbit/s.

```sh
cymon serve -i socketcan:vcan0 --dsdl unimoc/dsdl/unimoc --open      # simulation
cymon serve -i canable:/dev/ttyACM0 --dsdl unimoc/dsdl/unimoc --open # drive, CANable 2.0
```

## Logging

The bench log of Jacobi goes to SEGGER RTT; USB and the shell are not used.
Every Zephyr log line up to `CONFIG_UNIMOC_CYPHAL_LOG_LEVEL` (info) and the
drive events (engaged, disengaged and why) are also published as
`uavcan.diagnostic.Record`.

## Simulation over Cyphal

The simulation (`native_sim`) runs in real time with the PMSM plant and has
two kinds of CAN interfaces:

- **SocketCAN `vcan0`** (CAN FD), the same Zephyr CAN driver path as the
  board.  Needs the `vcan` kernel module; `--can-if=<name>` selects another
  interface.
- **slcan pseudo terminals** (classic CAN), for hosts without `vcan` (WSL2
  kernels without CAN): `uart_1` to `uart_4`, one tool process each; the
  terminals form one bus. Each port buffers 16 KB for a tool that falls
  behind; beyond that it loses whole frames.

```sh
pip install -r unimoc/scripts/requirements-cyphal-tools.txt   # yakut, python-can
west build -b native_sim/native/64 unimoc/apps/drive -d unimoc/apps/drive/build/sim

# with vcan (once, as root): modprobe vcan; ip link add vcan0 type vcan;
#                            ip link set vcan0 mtu 72 up
unimoc/apps/drive/build/sim/zephyr/zephyr.exe        # prints "uart_1 connected to pseudotty: /dev/pts/N"

. unimoc/scripts/sim_yakut_env.sh             # vcan0, or: . unimoc/scripts/sim_yakut_env.sh /dev/pts/N
yakut call 10 uavcan.node.getinfo
yakut rl 10                                   # all registers
yakut reg 10 unimoc.sim.shaft_mode 1          # imposed speed (0 rad/s: locked rotor)
yakut pub --period 0.05 1034:reg.udral.service.common.Readiness '{value: 3}' \
              107:unimoc.drive.CurrentSetpoint '{i_d: 0, i_q: 5}'    # second terminal
yakut sub 212:unimoc.drive.Telemetry 213:unimoc.sim.Plant           # third terminal
yakut sub uavcan.diagnostic.Record
yakut cmd 10 65530                            # store the settings (flash.bin in the working directory)
```

Several drives on one bus: `unimoc/scripts/sim_cluster.sh` starts N drives
(default 4) on `vcan0`, drive k with node-ID 10 + k, its own flash file and
unique-ID, and cart wheel k mod 4 (`--cart-wheel=<n>`, like `--node-id`, sets
`unimoc.cart.wheel` of one process); `--setup-vcan` creates the interface
with sudo, `--help` lists the options. Ctrl+C stops all of them.

With slcan, each yakut process needs its own terminal (`/dev/pts/N`,
`N+1`, ...); the terminal numbers can change when the simulation restarts.
Simulation registers (volatile): `unimoc.sim.shaft_mode` (0 free, 1 imposed
speed), `unimoc.sim.imposed_speed` [rad/s], `unimoc.sim.load_torque` [N m],
`unimoc.sim.dc_link_voltage` [V], `unimoc.sim.external_enable`, and
`unimoc.sim.plant_follows_settings` (the plant takes the motor parameters of
the settings when they are applied).

DC link: by default the simulated DC link is an ideal source at
`unimoc.sim.dc_link_voltage`. A capacitance in `unimoc.sim.dc_link_capacitance`
[F] (refused while the outputs are released; the plant restarts at
standstill) turns it into a capacitor fed by the battery
(`unimoc.sim.dc_link_voltage`, open-circuit) through
`unimoc.sim.battery_resistance` [Ohm] and a contactor
(`unimoc.sim.contactor_closed`). Then the drive's own current moves the DC
link, an open contactor leaves the capacitor alone with the inverter, and a
spinning permanent-magnet motor charges it through the body diodes of the
switched-off bridge once its line-to-line back-EMF exceeds the DC link (an
averaged six-step rectifier), so the overvoltage trip and the regenerative
derating can be exercised. The plant message reports the DC-link voltage.

LiPo battery: `unimoc.sim.battery_cells` (0: fixed voltage) and
`unimoc.sim.battery_capacity` [Ah] (both restart the plant) make the
battery LiPo cells in series whose open-circuit voltage follows the state
of charge (3.30 V empty to 4.20 V full per cell); the battery current
discharges and charges them, `unimoc.sim.battery_soc` (0 to 1) reads and
sets the state of charge, and `unimoc.sim.dc_link_voltage` no longer sets
the battery. With 6 cells, 3 Ah, 45 mOhm and 0.74 mF it is the 6S 3000 mAh
hobby LiPo of the first cart tests (`sim::kHobbyLipo6s3000`).

Motor heating: `unimoc.sim.motor_heating` (bit; refused while the outputs
are released, the plant restarts) heats the simulated winding with the same
two-mass network as the drive's estimate (the factory thermal parameters)
and lets its stator resistance follow the winding temperature;
`unimoc.sim.motor_temperature` [°C] reads the winding temperature of the
plant and sets winding and stator (a motor still warm);
`unimoc.sim.motor_sensor` (bit) fits a motor temperature sensor that reads
the stator temperature of the plant. `unimoc.sim.motor_thermal.C_winding`,
`.C_stator` [J/K], `.R_winding`, `.R_stator` [K/W] set the network of the
simulated motor (factory 150, 1500, 0.4, 0.8) and `unimoc.sim.dead_time` [s,
up to 5 µs] the dead time of the simulated bridge; each restarts the plant
and is refused while the outputs are released.

Deterministic runs: `unimoc.sim.paused` (bit) stops the cycle timer, also
across a settings restart of the controller; then a write of
`unimoc.sim.advance` (natural32, at most 16000 = 1 s) runs that many control
cycles before the response.  `unimoc.sim.cycle_count` and
`unimoc.sim.cycle_period_ns` (62500 at 32 kHz PWM) give the virtual time; the
count restarts with the controller.  A write of 1 to `unimoc.sim.reset`
(refused while the power stage is enabled) puts the plant back to
standstill, the virtual time to 0 and restarts the controller with the
applied settings; register inputs and a pause stay.  A write of
`unimoc.sim.run_until` (natural32, a cycle count at most 16000 ahead) runs a
paused simulation up to that count and stops early after a cycle in which
the power stage left the enabled state (a trip, a lost enable).

While paused, the drive's timeouts (readiness, setpoints, cart commands)
follow the virtual time: the real time of the pause does not count, an
advance does. They are checked between two register writes, so advance in
steps shorter than `unimoc.control.command_timeout` while the drive is
engaged and the readiness is published. The heartbeat, the telemetry and the
other publications stay in real time.
