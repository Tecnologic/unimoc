# GUI contract (cypilot)

The operator GUI and CLI for UNIMOC nodes is
[cypilot](https://github.com/Tecnologic/cypilot) (`cypilot`, `cypilot-ctl`),
in its own repository. Its plan, decisions and phases are in
[docs/plan.md](https://github.com/Tecnologic/cypilot/blob/main/docs/plan.md)
there. This file keeps what the firmware owns: what cypilot relies on in
UNIMOC and the firmware work for it. A change here changes the bus contract;
cypilot follows a UNIMOC release (`DEFAULT_UNIMOC_REF` in `cypilot.dsdl`).

Section numbers of the cypilot plan: 2.1 license, 5.1 register description
file, 6 status, 7.1 readiness per node, 7.9 motor temperature and heat run,
9 firmware support.

## 1. What each repository owns

| This repository (`unimoc`) | cypilot |
|---|---|
| DSDL namespace `dsdl/unimoc/` (cymon DSDL from cymon-lib) | No copy: downloads the DSDL of the pinned UNIMOC release at run time and compiles it |
| Registers, port defaults, vendor status bits, GetInfo names | Discovery, capabilities, the status model |
| Register description file: schema, generator, serving it | Reader of the file, editor hints |
| `native_sim` and its release artifact, `scripts/sim_cluster.sh` | Integration tests against the released `native_sim` |
| Its own pycyphal tests (`tests/integration/cyphal_sim`) for the firmware | GUI and CLI tests |


## 2. License

**Everything permissive:** the firmware, the DSDL (`dsdl/unimoc/`),
cymon-lib and cypilot are **Apache-2.0**; the hardware (Jacobi, Zuse,
Drais) is **CERN-OHL-P-2.0**.

- Any tool, also a closed one, may speak the UNIMOC protocol and load the
  DSDL; the GUI carries it without a license question.
- Apache-2.0 against MIT: both allow any use; Apache-2.0 adds an explicit
  patent grant and asks for notices of changes. It matches Zephyr, which the
  firmware is built on.
- pycyphal and pyqtgraph are MIT, PySide6 is LGPL-3.0 (used as an installed
  Python package; a PyInstaller bundle ships Qt as separate, replaceable
  libraries, so no one-file bundle).
- For mostly AI-written code the copyright position is unclear in several
  jurisdictions. A permissive license makes that question matter little:
  users get the same rights either way. (This is no legal advice.)

## 3. Status in the heartbeat

The status line of each node is built from what the node publishes, in this
order of freshness:

| Source | Rate | Content |
|---|---|---|
| Heartbeat | 1 Hz | Health, mode, uptime, vendor status (below) |
| `unimoc.cart.DriveStatus` | 50 Hz | Engaged, power stage, limp-home, regen derated, thermally derated (0.2), overcurrent and overvoltage trips, temperatures (the motor: sensor, else the estimate), DC link |
| `unimoc.drive.Telemetry` | 20 Hz | Engaged, power stage, overcurrent trip, currents, voltages, speed, DC link |
| Registers, polled at about 1 Hz while the node is selected | — | `unimoc.can.bus_off_count` |
| `uavcan.diagnostic.Record` | event | Last warning or error in the row, full text in the log |

Vendor status code of the heartbeat (`DriveNode::UpdateStatus()`):

| Bits | Meaning |
|---|---|
| 0 to 2 | Power stage state: 0 disabled, 1 enabled, 2 fault, 3 blocked (as in `unimoc.drive.Telemetry`) |
| 3 | Engaged |
| 4 | Trip latched (overcurrent or overvoltage), cleared by `STANDBY` |
| 5 | Emergency stop latched, cleared by a restart |
| 6 | Settings pending (`unimoc.settings.pending`) |
| 7 | Local control: the node engages by itself (the accelerator of a drive) |

With them the heartbeat alone gives the full status of any UNIMOC node, also
without `DriveStatus` or `Telemetry` enabled. A non-drive application (VDC,
BMS) that has no power stage sets bits 0 to 4 to zero and keeps 5 to 7 with the
same meaning where they apply.

States shown as colored chips: **Offline** (no heartbeat for 3 s),
**Disabled**, **Engaged**, **Blocked** (external enable missing, the E-stop
loop is open), **Tripped**, **Fault**, **E-stop latched**, **Limp-home**,
**Settings pending**, **Local control**, plus health and mode.

## 4. Register description file

A scan gives names, types and values, but no unit, range, default or help
text. The firmware owns that knowledge, so the firmware owns the file:

- **Source:** `ForEachRegister()` (`lib/settings/settings_registers.hpp`) and
  the register providers of the applications get a unit, the limits of the
  validation, when a write takes effect (`immediate`, i.e. live-tunable,
  `disengaged` or `restart`) and one line of help per register, next to the
  register itself; the default is the value of a fresh simulated node. Each application (drive, vehicle
  with its e-bike build, battery, throttle) describes its own registers in the same way.
- **Generator:** the simulation writes it (`--describe-registers=<file>`:
  schema version, firmware version and VCS revision, one entry per
  register). A twister pytest checks that every register on the bus has an
  entry and the other way round.
- **Delivery:** the CI attaches `registers.json` to the firmware
  artifacts and the release as `unimoc-registers-<version>.json`, next to
  `unimoc-jacobi-*.elf` and `unimoc-native_sim-*.tar.gz`. The GUI picks it by the software version and
  VCS revision of `GetInfo`, from a local folder or the release.
- **Served by the node:** the simulation serves it as `registers.json` over
  `uavcan.file.Read`; the boards are to serve it compressed
  (`unimoc/registers.json.gz`, a few KB in flash), so the description always
  matches the running firmware.
- **The schema** is documented in this repository (`docs/settings_plan.md`)
  and versioned; the GUI accepts the versions it knows and falls back to the
  bare scan otherwise.

## 5. Readiness per node

Every drive has its **own readiness subject**, so the GUI (and the VDC) can
enable each drive alone ([`cyphal_interface.md`](cyphal_interface.md),
"Readiness per drive and the heartbeat status"):

- **Default:** `uavcan.sub.readiness.id` is 65534
  (`cyphal::kReadinessFollowsNodeId`): the drive subscribes
  `kSubReadinessBase + node-ID`, 1024 to 1151 for the CAN node-IDs 0 to 127,
  clear of the other default port-IDs (`cyphal::EffectiveReadinessId()`).
  Writing an ID fixes it, writing 65534 or a factory reset returns to the
  node-ID. A node-ID change moves the readiness subject with it after the
  restart, like every port; a plug-and-play drive subscribes once its ID is
  allocated.
- **The register keeps the written value (65534), not the effective ID**: a settings profile copied from one drive
  to another must not carry a fixed subject, and the value reads back as it
  was written. A tool computes the subject as 1024 + `uavcan.node.id`; it also
  shows in the node's `uavcan.node.port.List`.
- **Collision check:** the check of the port registers includes the subject
  of the node-ID (for a node with a node-ID); 65534 is accepted for the
  readiness only.
- **GUI:** "Enable" publishes `ENGAGED` on the subject of each selected drive,
  "Enable all" on all of them; readiness costs one frame per drive and period
  (about 4 frames at 20 Hz for four drives).
- **Cart:** the VDC arms each drive on its subject (system plan section 6.2).
- **Setpoints** stay on shared subjects: only an engaged drive applies them,
  so per-node readiness already allows "this drive runs, the others are off".
  Different setpoints for several engaged drives at once (not the cart, which
  has one torque per wheel in `WheelCommand`) would need the same scheme for
  the setpoint subjects; open point 4 of the cypilot plan.
- **No two masters:** if any other node publishes on a drive's readiness or
  setpoint subject (seen in its `port.List`), the GUI shows it and does not
  publish there; it still offers STANDBY through an override with a
  confirmation.

## 6. Firmware work

Done: the vendor status bits, the readiness per node, the `.type` register
of every port, the register description file (generator, CI and release
asset, served by the simulation), `scripts/sim_cluster.sh`, the motor
temperature registers, traces and simulated heating with the R_s check
([`motor_thermal_plan.md`](motor_thermal_plan.md), section 6). The GetInfo
name is the user's role label (`uavcan.node.description`); a tool
recognizes a UNIMOC node by its `unimoc.` registers.

Open:

1. The compressed register description in the flash of the boards
   (section 4).
2. Per-node setpoint subjects for several engaged drives with different
   setpoints (open point 4 of the cypilot plan); the cart does not need them.
3. The multi-node checks on `vcan` (`TODO.md`).
4. Each new application (VDC, pedal unit, BMS) describes its registers and
   gives every port a `.type` register.
