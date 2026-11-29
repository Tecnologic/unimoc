# UNIMOC Agent Notes

UNIMOC is a platform-independent C++ motor-control library and Zephyr firmware
for field-oriented control (FOC) of multi-phase electric motors. One drive
typically controls one motor; multiple drives can be networked through Cyphal
(UAVCAN v1) over CAN-FD (`docs/system_plan.md`). Drive hardware is named
after pioneers of electric drives; the first is Jacobi, a 36 V / 45 A drive
(100 A peak phase current) on the STM32H743 (`docs/system_plan.md`, hardware names).

Read `README.md` for the overview and the documentation index, and
`CONTEXT.md` for the project's domain vocabulary. The cart and its nodes are
in `docs/system_plan.md`; the VDC board Zuse, the display, the pedal unit
and the 12 V supply in `docs/zuse_plan.md`. Each application in `apps/` has
a `README.md` with its boards. The Zephyr decisions, the build and the interrupt layout are in
`docs/zephyr_workflow.md`, and the hot-path design in `docs/hotpath_plan.md`.

## Runtime Scope

- **Zephyr is the primary OS.** Logging (RTT on Jacobi), the Cyphal node,
  settings storage, startup sequencing, and all other high-level code run in
  Zephyr threads. USB and the shell are not used (USB returns for DFU).
  The same drive application runs on the Jacobi drive, the NUCLEO-H743ZI and on
  `native_sim` for host simulation; the VDC application (`apps/vdc/`) runs on
  the NUCLEO-H743ZI and on `native_sim` and has no zero-latency context.
- **Only the FOC hot path runs in zero-latency IRQs.** The hot path is the
  sample ISR (ADC end of injected sequence, once per half PWM period: raw
  overcurrent and overvoltage check) and the control step it runs every
  `control_divider` half periods (at the factory 32 kHz PWM after every
  sample, 64 kHz; at 64 kHz PWM after every valley: Park, PI, inverse Park,
  SVM, the duties into the CCR preload, taken over at the next boundary or
  the next peak). A power of two of steps forms a
  control cycle (at most 16 kHz); the observer (`SlowUpdate`) runs after each
  control cycle in a software-pended normal-priority interrupt, not at zero
  latency (`docs/hotpath_plan.md`, `lib/settings/control_timing.hpp`). The trace sampling (`trace::OnControlCycle()`,
  cymon `Tick()`) runs right after the last step of each control cycle
  (`docs/cymon_integration_plan.md`).
  Do not add other work to a zero-latency context.

## Project Layout

- `lib/motor_control/` contains the portable coordinate systems, control
  algorithms, and observers. Its public headers live in `src/`; its tests are
  in `tests/lib/motor_control/`.
- `lib/sim/` is the portable motor plant simulation (`MotorSimulation`: inverter,
  motor models, shaft, Hall sensors) for `native_sim`. It is not part of
  `unimoc_lib`.
- `lib/ebike/` is the portable e-bike logic (pedal observer, assist law, Kunteng display codec, software UART
  receiver; docs/ebike_plan.md); its tests are in `tests/lib/ebike/`. `src/ebike/` is the e-bike control that
  the drive attaches (`tests/ebike/`).
- `lib/vehicle/` is the portable vehicle logic of the VDC (wheels, the drive
  monitor, the torque split without a yaw moment); its tests are in
  `tests/lib/vehicle/`.
- `lib/settings/`, `lib/units/`, and `lib/cyphal/` are separate library
  dependencies. The Zephyr build links them through `unimoc_lib`
  (`cmake/UnimocZephyr.cmake`). `lib/cyphal/` is the portable Cyphal stack:
  libcanard and O1Heap (west projects, `modules/lib/`), the C serialization
  that Nunavut generates at configure time from the public regulated data
  types and `dsdl/unimoc/`, the transport, the node services (servers and
  clients) and the file service with the firmware update
  (`file_service.*`, `firmware_update.hpp`, `firmware_image.hpp`).
- `dsdl/unimoc/` is the UNIMOC DSDL namespace (every message fits in one CAN
  FD frame). Changing a type there changes the bus protocol.
- `src/` contains the application cores: `vdc/` (the VDC: `vdc_node.*`, the
  Cyphal application of the vehicle dynamics controller, and its `main.cpp`)
  and, for the drive, `current_control/` (hot-path ISR and
  slow update), `startup/` (startup FSM), `drive/` (the Cyphal application:
  settings registers, arming, setpoints, telemetry, commands), `trace/` (the
  cymon traces: float mirror sampled in the control cycle, the `cymon.*`
  services) and `main.cpp`.
  It stays free of Zephyr headers.
- `zephyr/` makes the repository a Zephyr module: `module.yml` (board and
  devicetree roots, test roots), `Kconfig` (`CONFIG_UNIMOC`, the platform
  choice `CONFIG_UNIMOC_PLATFORM_*`, the log level) and `CMakeLists.txt`,
  which declares the library targets (`unimoc_lib`, `unimoc_sim`) through
  `cmake/UnimocZephyr.cmake` when `CONFIG_UNIMOC=y`.
- `apps/` holds the Zephyr applications, one per bus node
  (`docs/system_plan.md`, section 5.3): `apps/drive/` is the motor drive
  (`CMakeLists.txt`, `prj.conf`, `VERSION`, the board configurations in
  `boards/`), `apps/vdc/` the vehicle dynamics controller (on `native_sim`
  and the NUCLEO-H743ZI, later its board Zuse; registers in RAM, no hot
  path). The pedal unit (Drais, STM32G473CBT6), the display (Gutenberg,
  ESP32-S3) and the BMS (Volta) are planned, not built. Platform sources are
  selected from the board's Kconfig symbol (`CONFIG_UNIMOC_PLATFORM_*`), not
  with `#ifdef`. `main()` sets the node up and returns; the drive's control
  runs in interrupts, everything else in threads. One release version for
  all: `scripts/release_version.py` writes every `apps/*/VERSION`.
- `boards/unimoc/jacobi/` is the Jacobi board definition (board
  `unimoc_jacobi`, STM32H743VIT6, the H7 redesign of the hardware_4850 logic
  board, `docs/drive4850_h7_plan.md`). `unimoc_jacobi.dts` (node `foc0`)
  holds the pinout, timers, ADC trigger, dead time, and sample times.
  `boards/unimoc/zuse/` (`unimoc_zuse`, the VDC board, STM32H743VIT6) and
  `boards/unimoc/drais/` (`unimoc_drais`, the pedal unit, STM32G473CBT6) hold
  the pin assignment of boards not drawn yet (`docs/zuse_plan.md`); their
  schematics live in `unimoc_zuse` and `unimoc_drais` and follow them.
- `hardware/zephyr_stm32h7/` is the STM32H7 platform (node `foc0`, compatible
  `unimoc,foc-stm32h7`) of Jacobi, brought up first on a NUCLEO-H743ZI
  (`apps/drive/boards/nucleo_h743zi.overlay`). Its hot path runs from ITCM:
  `hot_path_itcm.ld` names the functions by mangled name, so check it when
  renaming or adding a hot-path function (call-graph check,
  `docs/hotpath_plan.md` section 8).
  `hardware/zephyr_sim/` is the `native_sim` platform. `hardware/zephyr_common/`
  is the shared Zephyr glue (system interface, settings storage and lock, the
  Cyphal thread, the CAN interface on the chosen `zephyr,canbus`, the log
  backend to `uavcan.diagnostic.Record`). All Cyphal code is shared between
  the platforms except `cyphal_platform.cpp` of each platform (STM32H7:
  transceiver standby pin, `can_transceiver.cpp`; sim: slcan pseudo terminals, `slcan_ports.cpp`, `unimoc.sim.*` registers,
  plant trace, the register description file `register_file.cpp` written by
  `--describe-registers` and served as `registers.json` over `uavcan.file.Read`;
  the RAM bank of the firmware update). `hardware/hardware_interface.hpp`,
  `hardware/power_stage_interface.hpp`, `hardware/board_inputs_interface.hpp`
  (power board detect, gate supply, accelerator, brake lever) and
  `hardware/cyphal_platform.hpp` are the platform-independent boundaries.
  The VDC has its own Cyphal thread (`hardware/zephyr_common/vdc_runtime.cpp`)
  and boundary (`hardware/vdc_platform.hpp`, `vdc_platform.cpp` of each
  platform, sharing `slcan_ports.cpp` and `can_transceiver.cpp`).
- `hardware/hot_path_interface.hpp` is the link-time bound hardware access of
  the zero-latency hot path.
- `tests/` contains all tests, as ztest suites run by twister:
  `tests/lib/<library>/` covers `lib/<library>`, `tests/sim/<name>/` runs the
  application core against the `native_sim` platform and the motor plant
  (cycle cadence, overcurrent, closed loop, the Cyphal drive),
  `tests/drive/<name>/` tests parts of `src/drive/` alone (the cart control,
  the accelerator control and the board input supervision),
  `tests/vdc/<name>/` tests `src/vdc/` (the VDC node against a second node
  on the in-memory CAN bus).
  `tests/common/`
  holds the shared float checks and the in-memory CAN bus of the Cyphal
  tests. `tests/integration/cyphal_sim/` are pytest integration tests: twister
  starts the real application on `native_sim` (scenario
  `unimoc.app.drive.cyphal_integration` in `apps/drive/testcase.yaml`, pytest harness; the
  e-bike build in `unimoc.app.drive.cyphal_integration.ebike`, marker `ebike`) and
  a pycyphal node drives it over an slcan pseudo terminal;
  `tests/integration/cyphal_hw/` is a manual pytest of a real board on a CAN FD adapter (not
  twister, not CI; `--hardware`, README there); `tests/integration/vdc_sim/` does the same for the VDC (scenario
  `unimoc.app.vdc.cyphal_integration` in `apps/vdc/testcase.yaml`, the client
  plays the wheel drives; the DSDL compile is shared in
  `tests/integration/unimoc_dsdl.py`). They are skipped
  without pycyphal (`scripts/requirements-cyphal-tools.txt`).
- `scripts/` holds the validation scripts (`check_format.sh`,
  `twister_sca.sh`) that CI runs as well (`check_format.sh` also runs the
  unit-escape ratchet `check_unit_escapes.py` against
  `unit_escapes_baseline.txt`), the Python requirements of the
  Cyphal build (`requirements-cyphal.txt`, Nunavut) and tools
  (`requirements-cyphal-tools.txt`, yakut), `sim_yakut_env.sh`, and
  `sim_cluster.sh` (N simulated drives on `vcan0`).
- `docs/` contains the plans and the workflow notes. `TODO.md` lists open topics.
- `lib/cymon/` is a submodule (cymon-lib, target `cymon`, linked into
  `unimoc_lib`; limits from `CONFIG_UNIMOC_TRACE_*`). Its DSDL namespace
  `cymon` is generated with the others. Do not modify `lib/cymon/` unless
  the task explicitly concerns that dependency.

## Build And Test

### Zephyr only: twister, ztest, clang-tidy as SCA

Everything is built and tested with Zephyr tooling. There is no hosted CMake
build, no CMake preset and no GoogleTest. The workflow is in
[the zephyr-build-test skill](.github/skills/zephyr-build-test/SKILL.md).
Run from the west workspace root, which contains `unimoc/` and `zephyr/`
(setup in `docs/zephyr_workflow.md`; on Windows in WSL2):

```sh
unimoc/scripts/check_format.sh     # clang-format check (--fix to apply) and the unit-escape ratchet
unimoc/scripts/twister_sca.sh      # all scenarios, native_sim + unimoc_jacobi + unimoc_zuse + nucleo_h743zi, with clang-tidy
```

These two are the standard validation and exactly what CI
(`.github/workflows/ci-zephyr.yml`) runs. Focused loops while iterating:

```sh
west twister -T unimoc/tests/lib/motor_control -p native_sim/native/64
west build -b native_sim/native/64 unimoc/apps/drive -d unimoc/apps/drive/build/sim   # host simulation
west build -b unimoc_jacobi unimoc/apps/drive -d unimoc/apps/drive/build/jacobi         # Jacobi drive
west build -b nucleo_h743zi unimoc/apps/drive -d unimoc/apps/drive/build/h743           # STM32H7 bring-up
west build -b native_sim/native/64 unimoc/apps/vdc -d unimoc/apps/vdc/build/sim       # VDC simulation
west build -b nucleo_h743zi unimoc/apps/vdc -d unimoc/apps/vdc/build/h743             # VDC on the NUCLEO-H743ZI
```

### Getting it right in a new session

Earlier sessions lost time on these points; do them from the start:

- **Set up the workspace first** when `west` or `zephyr/` is missing: a
  Python venv with `west`, `codechecker` and `clang-format==22.1.1` (pinned:
  `check_format.sh` refuses other versions), `west init -l unimoc && west
  update` from the parent directory of the repository (it also fetches
  libcanard, O1Heap and the public regulated data types), then the Python
  requirements (`zephyr/scripts/requirements-*.txt` and
  `unimoc/scripts/requirements-cyphal.txt`: Nunavut, without it the
  configuration fails) and the Zephyr SDK
  (minimal bundle plus `arm-zephyr-eabi`, `setup.sh -t arm-zephyr-eabi -h -c`).
  Initialize the `lib/cymon` submodule. Do not fall back to a hosted build.
- **`check_format.sh` only checks files known to git** (`git ls-files`): run
  clang-format on new files before they are added.
- **Tests are ztest under twister.** Never add GoogleTest, a hosted CMake
  target or a test that only runs outside twister. The one exception to ztest
  is the twister pytest harness for black-box tests of the running
  simulation over Cyphal (pycyphal); prefer it where a behavior is visible on
  the bus. New tests go into the
  matching `tests/lib/<library>/src/` or a new `tests/<area>/<name>/`
  scenario. Use `zexpect_*`/`zassert_*`, plus `UNIMOC_EXPECT_FLOAT_EQ` /
  `UNIMOC_EXPECT_NEAR` from `tests/common/unimoc_test.hpp` for floats; they
  also take two values (and a tolerance) of one unit, e.g.
  `UNIMOC_EXPECT_NEAR(current, 2.0_A, 1e-3_A)`, without `.Value()`.
- **`twister_sca.sh` must pass** (clang-tidy included) and
  **`check_format.sh` must pass** before a change is done or a PR is opened.
  Do not treat a successful build or editor diagnostics as a substitute.
- **Naming as enforced by `.clang-tidy`:** `PascalCase` types and functions
  (also methods), `snake_case` variables, parameters and members (private
  members end in `_`), `kPascalCase` for every `const`/`constexpr` variable
  that is not a parameter (also locals) and for enumerators.
- **Unit escapes may only go down:** a file with more `.Value()` calls or
  raw unit constructions than its line in `scripts/unit_escapes_baseline.txt`
  fails `check_format.sh`. Keep the calculation in the unit types; at a real
  boundary (DSDL, cymon mirror, registers, ADC counts) raise the baseline
  with `scripts/check_unit_escapes.py --update` in the same change, and run
  `--update` after removing escapes to lock the reduction in.
- **`NOLINT`** only with the check name and a reason in the same comment.
  The directory `.clang-tidy` files in `hardware/zephyr_*` and `tests/` only
  waive checks that Zephyr's own macros cannot meet; do not widen them.

## Coding Guidelines

- prefer #pragma once over include guards. remove include guards when applicable.
- Use the Google C++ style configured in `.clang-format`.
- Run the repository's clang-format configuration when changing C++.
- Use `snake_case` for all file names, including C++ headers and sources.
- Use Google C++ identifier naming in code: `PascalCase` for types and
	functions, `snake_case` for variables and data members, and `kPascalCase`
	for constants and enumerators.
- Use C++20 as the project baseline (`docs/zephyr_workflow.md`). The root
	`CMakeLists.txt` is set to C++20, so do not rely on
	C++23-only features.
- Keep algorithms deterministic, portable, and free of HAL and Zephyr dependencies.
- In embedded numeric code, keep calculations in the project's unit types and
	use their operators instead of extracting scalar values and rebuilding units.
	Avoid `double` and hand-written unit scale conversions unless a documented
	precision requirement needs them and the target supports them; prefer an
	existing typed API such as `RotorAngle::AbsoluteAngle()`.
- Prefer small, focused changes. Preserve public APIs unless the task requires
	a breaking change, and avoid unrelated refactors.
- Add or update ztest coverage in `tests/lib/` for changes to control,
	observer, system, or unit behavior.
- Treat compiler warnings as errors in project code and keep it compatible
	with the strict warning set. Zephyr and vendored headers are not held to
	that set (`cmake/UnimocZephyr.cmake`).
- Be especially careful with current limits, PWM, dead time, the power-stage
	enable, startup, NVM settings, devicetree pin mapping, and Cyphal register or
	subject IDs. Do not assume hardware behavior from the tests or the
	simulation; document hardware-specific assumptions and validate firmware
	changes with the appropriate target build.

### Zero-latency rules

Code reachable from a zero-latency IRQ (the sample ISR, the control cycle, and
their callbacks) must not:

- call Zephyr kernel or driver APIs, take locks, or allocate;
- log, print, or touch Cyphal, the CAN driver, or settings;
- call libm functions (use `-fno-math-errno` and builtins) or use function
  pointers for the hot-path hardware access (`docs/hotpath_plan.md`).

Everything else runs in a Zephyr thread. The zero-latency handlers reach the
hardware only through `hardware/hot_path_interface.hpp` (functions bound at
link time per platform, no function pointers); the thread context uses the
`HardwareInterface` callbacks. The Zephyr build compiles with
`-fno-math-errno` (`cmake/UnimocZephyr.cmake`).

## Documentation

- **`README.md` stays short:** what UNIMOC is, the features in a table, the
  boards, getting started, the documentation index, contributing and the
  license. Registers, ports, commands, procedures, design decisions,
  measurements and history do not belong there; they go into `docs/` and
  the README links to them. The app READMEs (`apps/*/README.md`) only list
  their boards, the build commands and links.
- **Where things go:** the drive's functions in `docs/drive_reference.md`,
  the bus interface and registers in `docs/cyphal_interface.md`, the VDC in
  `docs/vdc_reference.md`, commissioning in `docs/bring_up_guide.md`, design
  and decisions in the `docs/*_plan.md` of the topic, the vocabulary in
  `CONTEXT.md`, open work in `TODO.md`. A new document gets a line in the
  index of `README.md`.
- **Current state only:** describe how it is, not how it came to be. No
  "changed on", "was", "dropped", "superseded" or done-lists; remove a plan
  or a section once it is implemented or dropped, and keep only the
  decision and its reason. The history is in git and `CHANGELOG.md`.
  `TODO.md` lists open work only.

## Git Safety

- Commit and push each finished working step on the agent's own working
  branch (the branch the session was given, or one created for the task), so
  no work is lost. Use clear commit messages; `check_format.sh` and
  `twister_sca.sh` must pass before a PR, not before every working commit.
- Never commit to or push `main`, `develop` or another person's branch; if the
  session starts on one of them, create an own working branch first. Never
  force-push, amend, or rebase pushed commits unless the user asks.
- Do not reset, checkout files, abort, or continue a merge or rebase unless
  the user explicitly requests that operation.
- Leave the working tree and merge state available for the user when a workflow
  reaches a git lifecycle boundary.

## Change Checklist

Before finishing a change:

1. Run `unimoc/scripts/check_format.sh` and `unimoc/scripts/twister_sca.sh`
	 from the west workspace root (twister on `native_sim`, `unimoc_jacobi`, `unimoc_zuse` and `nucleo_h743zi`, clang-tidy
	 as Zephyr SCA). Use a focused `west twister -T ...` run while iterating.
	 If a step cannot run, report the blocker and the checks that did run.
2. Fix clang-tidy findings in the change, or add a `NOLINT` with the check
	 name and a justification.
3. Check the diff for accidental changes to generated files, build output, or
	 submodules. The west workspace (`zephyr/`, `modules/`) is not part of this
	 repository; `build/`, `apps/*/build/` and `twister-out/` are git-ignored.
4. Update the affected `docs/` file, `CONTEXT.md` and, for a new document,
   the index in `README.md` when
	 user-visible behavior, configuration, build steps, hardware bring-up
	 behavior, or a planned decision changes.

## Skills

Based on [mattpocock's skills](https://github.com/mattpocock/skills), adapted for
VS Code Copilot and this project. Skills are organized under `.github/skills/`:

- [Zephyr build and test](.github/skills/zephyr-build-test/SKILL.md) —
	west builds, twister (ztest), clang-tidy as Zephyr SCA, and clang-format.
- [File docs](.github/skills/file-docs/SKILL.md) — Doxygen comments and file headers
	for C++ headers and sources.

Use the repository's `SKILL.md` files as the source of truth for these
workflows.
