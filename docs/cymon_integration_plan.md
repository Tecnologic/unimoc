# Traces with cymon

The hot path is recorded at the control-cycle rate over the bus, with no
extra hardware: a tool chooses up to 8 signals and a trigger, the drive
records them into a RAM ring buffer and the tool reads the capture back page
by page. The library is [cymon-lib](https://github.com/Tecnologic/cymon-lib)
(submodule `lib/cymon`, 0.2), the host tool
[cymon](https://github.com/Tecnologic/cymon) (its **Scope** page). The
variables, the service IDs and the commands are in
[`cyphal_interface.md`](cyphal_interface.md), "Traces (cymon)".

## What cymon-lib provides

| Item | Where |
|---|---|
| `cymon::Device`: variable registry, capture, trigger, atomic state machine | `lib/cymon/include/cymon/device.hpp` |
| `Tick()`: no allocation, no locks, no function pointers, no libm; copies at most `CYMON_MAX_CHANNELS` floats | same |
| Service handlers `HandleSetupCapture()`, `HandleArmTrigger()`, `HandleReadSamples()`, `HandleGetBufferInfo()`, `GetVariable()` | same |
| DSDL root namespace `cymon` (5 services, `TriggerEvent`, 3 enums), generated with the other namespaces | `lib/cymon/dsdl/cymon/` |

cymon-lib builds with the UNIMOC warning set, `.clang-tidy` and
`.clang-format`; its own tests run in its CI. UNIMOC tests the integration
with ztest (`unimoc.lib.cymon`, `unimoc.lib.cyphal`) and pytest.

## How it is wired

- `CyphalNode::AddServer()` takes a `ServiceHandler` whose
  `OnRequest(const Transfer&, std::span<std::byte>)` returns
  `std::optional<std::size_t>`: `std::nullopt` sends no response (a request
  that does not deserialize). A taken, standard or invalid (> 511)
  service-ID is refused.
- One `trace::TraceNode` (`src/trace/trace_node.*`) serves all five services
  and tells them apart by the port-ID. The `.id` registers are settings
  (`NvmSettings::srv_cymon_*_id`, `pub_/sub_cymon_trigger_id`). The trigger
  publication and subscription may share one subject: every node of a bus
  then triggers the captures of the others; a node does not receive its own
  transfers. All other ports must have distinct IDs.
- `Tick()` runs in the sample interrupt right after the last control step of
  each control cycle, through `trace::OnControlCycle()`, also while tripped
  or in force-duty mode. The mirror `trace::TraceSignals` is filled from the
  controller state.
- The device is constructed in `.bss` (a `std::optional`) by the Cyphal
  thread before the services start; as a constant-initialized object its
  defaults would put about 8.9 KB into `.data` and flash. The control cycle
  samples it once it is published through an atomic pointer.
- The tick period is the control cycle of the controller, set at start and
  again after the drive applied new settings (another PWM frequency).
- Simulation: `hardware/zephyr_sim` fills `sim::PlantTrace` at the end of
  every cycle and registers it as `sim.*` (IDs from 16).

A full 8-channel capture of 1024 frames is 8192 floats, 128 `ReadSamples`
responses of about 270 bytes: roughly 0.4 s of bus time at 1 Mbit/s.

## Open points

- The cost of `Tick()` with an armed capture on the STM32H7 (M0) and its
  placement (control cycle or observer interrupt).
- Whether the trace signals should include the observer outputs, which are
  computed after the control cycle (one cycle late in the capture).
