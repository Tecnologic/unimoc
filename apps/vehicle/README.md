# Vehicle application

The vehicle dynamics controller (VDC), the vehicle node: the central node of
a cart or an e-bike. It arms the wheel drives and the pedal generator,
collects their status and sends the wheel command at 250 Hz.
It has no hot path; the Cyphal node runs in a Zephyr thread
(`hardware/zephyr_common/vdc_runtime.cpp`, `src/vdc/`, `lib/vehicle/`).

The torque request comes from the pedal state and the gear and from the
pedal power of the generator; which wheels have a drive and whether there
is a generator are settings, so an e-bike is the same application. The
registers (`unimoc.vehicle.*`) live in RAM. What it does on the bus: [`docs/vdc_reference.md`](../../docs/vdc_reference.md).

## Boards

| Board | Build target | Status |
|---|---|---|
| **Zuse**: the VDC board, STM32H743VIT6 ([`docs/zuse_plan.md`](../../docs/zuse_plan.md)) | `unimoc_zuse` | Pin assignment as a devicetree (built by twister); schematic not drawn |
| NUCLEO-H743ZI (`boards/nucleo_h743zi.*`): the bench board until Zuse exists; flashed over its ST-LINK with `boards/nucleo_h743zi_openocd.cfg` | `nucleo_h743zi` | Builds; only FDCAN1 is used |
| Simulation (`boards/native_sim_native_64.*`) | `native_sim/native/64` | ztests and the pycyphal integration test |

Around Zuse: the display Gutenberg (WT32-SC01 Plus
on RS-485, Cyphal/serial), the pedal unit Drais (its own node on the bus),
the steering angle sensor (AS5048A, PWM), the IMU ICM-42688-P, a universal port (UART, I2C), the
lights and the E-stop loop sense.

## Build

From the west workspace root:

```sh
west build -b native_sim/native/64 unimoc/apps/vehicle -d unimoc/apps/vehicle/build/sim   # node-ID 1
west build -b nucleo_h743zi unimoc/apps/vehicle -d unimoc/apps/vehicle/build/h743
west build -b unimoc_zuse unimoc/apps/vehicle -d unimoc/apps/vehicle/build/zuse
```

The twister scenarios are in `testcase.yaml` (`unimoc.app.vehicle.*`).

## More

- The VDC on the bus, its registers: [`docs/vdc_reference.md`](../../docs/vdc_reference.md).
- The cart, the messages and the fault reactions: [`docs/system_plan.md`](../../docs/system_plan.md).
- The board and its periphery: [`docs/zuse_plan.md`](../../docs/zuse_plan.md).
