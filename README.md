# UNIMOC — Universal Motor Control

[![Zephyr CI (main)](https://github.com/Tecnologic/unimoc/actions/workflows/ci-zephyr.yml/badge.svg?branch=main&event=push)](https://github.com/Tecnologic/unimoc/actions/workflows/ci-zephyr.yml?query=branch%3Amain+event%3Apush)
[![Zephyr CI (develop)](https://github.com/Tecnologic/unimoc/actions/workflows/ci-zephyr.yml/badge.svg?branch=develop&event=push)](https://github.com/Tecnologic/unimoc/actions/workflows/ci-zephyr.yml?query=branch%3Adevelop+event%3Apush)
[![Release](https://img.shields.io/github/v/release/Tecnologic/unimoc?include_prereleases)](https://github.com/Tecnologic/unimoc/releases/latest)
[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![C++ Standard](https://img.shields.io/badge/C%2B%2B-20-blue.svg)](https://en.cppreference.com/w/cpp/20)

**UNIMOC** (**UNI**versal **MO**tor **C**ontrol) is a portable C++20 library
and [Zephyr](https://zephyrproject.org/) firmware for field-oriented control of
electric motors, and the firmware of a cart built from them: four wheel
drives, a vehicle dynamics controller and a pedal unit on one Cyphal/CAN FD
bus. The same firmware runs on the boards and on Linux (`native_sim`) against
a motor simulation.

## Features

| | |
|---|---|
| **Motors** | PMSM (Hall sensors fused with a back-EMF observer, engage on a coasting motor), ASM sensorless, EESM with a separate excitation module |
| **Control** | Current PI in the zero-latency hot path every half or full PWM period, SVPWM with dead-time compensation, MTPA, field weakening, speed and position control with planned moves and homing |
| **Protection** | Motor and battery current limits, regenerative derating with the DC-link voltage, overcurrent and overvoltage trip per sample, winding temperature estimate with derating |
| **Bus** | Cyphal v1.0 on CAN FD: every setting a register, arming, setpoints, telemetry, traces (cymon), the log, firmware update; the cart messages for wheel drives, VDC and pedal unit |
| **Commissioning** | Assisted startup (ADC, gate drive, current sense) and motor identification (R, L, flux linkage, dead time) |
| **Testing** | ztest and twister on `native_sim` with a motor plant, pycyphal integration tests, clang-tidy |

## Hardware

| Board | Node | Status | Repository |
|---|---|---|---|
| **Jacobi** | 36 V / 45 A wheel drive, STM32H743 | First boards on the bench | [unimoc_jacobi](https://github.com/Tecnologic/unimoc_jacobi) |
| **Zuse** | Vehicle dynamics controller, STM32H743 | Pins defined, schematic next | [unimoc_zuse](https://github.com/Tecnologic/unimoc_zuse) |
| **Drais** | Pedal unit, STM32G473 | Schematic rev 0.1, layout next | [unimoc_drais](https://github.com/Tecnologic/unimoc_drais) |
| NUCLEO-H743ZI | Bench board of the VDC until Zuse exists | Builds | — |

The applications are `apps/drive/` (the wheel drive) and `apps/vehicle/` (the
VDC); each has a README with its boards and build commands.

## Getting Started

Requirements: Zephyr 4.5.0, the Zephyr SDK 1.0.1 (`arm-zephyr-eabi`), CMake
3.28 or newer, Ninja, Python 3 with `west`; on Windows inside WSL2. The setup
is in [`docs/zephyr_workflow.md`](docs/zephyr_workflow.md). From the west
workspace root, which contains `unimoc/` and `zephyr/`:

```sh
west build -b native_sim/native/64 unimoc/apps/drive -d unimoc/apps/drive/build/sim   # drive simulation
west build -b unimoc_jacobi unimoc/apps/drive -d unimoc/apps/drive/build/jacobi       # Jacobi
west build -b native_sim/native/64 unimoc/apps/vehicle -d unimoc/apps/vehicle/build/sim       # VDC simulation

unimoc/scripts/check_format.sh     # clang-format and the unit-escape ratchet
unimoc/scripts/twister_sca.sh      # all tests on all platforms, with clang-tidy (as CI)
```

Every CI run uploads the firmware images and the simulation as artifacts;
releases attach them with checksums, the register description and the API
documentation.

## Documentation

| Topic | Document |
|---|---|
| The cart: nodes, bus messages, fault reactions | [`docs/system_plan.md`](docs/system_plan.md) |
| The VDC board Zuse, display, pedal unit, 12 V supply | [`docs/zuse_plan.md`](docs/zuse_plan.md) |
| The mechanics of the cart | [`docs/cart_mechanics_plan.md`](docs/cart_mechanics_plan.md) |
| The drive's functions (motor types, limits, positioning, settings) | [`docs/drive_reference.md`](docs/drive_reference.md) |
| The bus interface, registers, commands, traces, the simulation over Cyphal | [`docs/cyphal_interface.md`](docs/cyphal_interface.md) |
| The VDC (vehicle node) on the bus, the e-bike | [`docs/vdc_reference.md`](docs/vdc_reference.md) |
| Commissioning and motor identification | [`docs/bring_up_guide.md`](docs/bring_up_guide.md) |
| Build, flash, bootloader, tests, interrupts | [`docs/zephyr_workflow.md`](docs/zephyr_workflow.md) |
| The hot path | [`docs/hotpath_plan.md`](docs/hotpath_plan.md) |
| Jacobi and the STM32H7 platform | [`docs/jacobi_plan.md`](docs/jacobi_plan.md) |
| Settings and storage | [`docs/settings_plan.md`](docs/settings_plan.md) |
| Motor identification, motor temperature, e-bike | [`docs/motor_identification_plan.md`](docs/motor_identification_plan.md), [`docs/motor_thermal_plan.md`](docs/motor_thermal_plan.md), [`docs/ebike_plan.md`](docs/ebike_plan.md) |
| Traces, simulation, operator GUI | [`docs/cymon_integration_plan.md`](docs/cymon_integration_plan.md), [`docs/software_in_loop_plan.md`](docs/software_in_loop_plan.md), [`docs/gui_plan.md`](docs/gui_plan.md) |
| Releases | [`docs/release_plan.md`](docs/release_plan.md) |
| Vocabulary | [`CONTEXT.md`](CONTEXT.md) |
| Open topics | [`TODO.md`](TODO.md) |

## Contributing

Contributions are welcome, also small or rough ones (see [License](#license)
for why). Fork, branch, keep the style (`.clang-format`, the rules in
[`AGENTS.md`](AGENTS.md)), add ztest coverage, run `check_format.sh` and
`twister_sca.sh`, and open a pull request against `develop`. The pull request
title is a [conventional commit](https://www.conventionalcommits.org); it
sets the next version ([`docs/release_plan.md`](docs/release_plan.md)).

## License

UNIMOC is released under the **Apache License 2.0**. See the [`LICENSE`](LICENSE) file for the full
text. The hardware of the cart (Jacobi, Zuse, Drais) is released under the
CERN Open Hardware Licence v2, permissive (CERN-OHL-P-2.0), in its own
repositories.

### Why permissive

Use it, copy it, build it into your own product, commercial or not: that is
what the licence is for, and you owe nothing back. The code is not secret
know-how; much of it was written together with AI tools, and protecting it
is worth less than making it easy to use.

If you add a feature or fix a bug, a pull request is very welcome, even a
rough one. If you would rather not share it, that is fine too: a good idea
we see in use gets rebuilt here, and maybe better. Either way the project
gains, so just open a pull request.
