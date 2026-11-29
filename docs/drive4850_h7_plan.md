# Jacobi and the STM32H7 Platform

Jacobi is the 36 V / 45 A drive (100 A peak phase current): an
STM32H743VIT6 logic board and its own power board (NCEP6080AG 60 V FETs,
two per switch, 0.5 mΩ shunts with INA240A1, ±160 A). The schematic and the
layout (rev 0.3) are in
[Tecnologic/unimoc_jacobi](https://github.com/Tecnologic/unimoc_jacobi)
(`docs/h743_logic_board.md` there); the board is not built yet. This file
is the firmware side: the MCU, the pins, the board inputs, the platform
`hardware/zephyr_stm32h7/` and its bring-up on a NUCLEO-H743ZI.

## 1. The MCU

| Item | STM32H743VIT6 | Use |
|---|---|---|
| Core | Cortex-M7, 480 MHz (silicon rev. V; rev. Y 400 MHz), double-precision FPU, I/D cache, ITCM 64 KB, DTCM 128 KB | Hot path from ITCM; 400 MHz |
| Flash | 2 MB, two banks of 1 MB, 128 KB sectors, 256 bit write | MCUboot and the image in bank 1; the update slot and the settings in bank 2 (an erase in bank 2 does not stall the code in bank 1; `dts/unimoc/stm32h743_flash_layout.dtsi`) |
| RAM | AXI SRAM 512 KB, SRAM1..3 288 KB (D2), SRAM4 64 KB (D3) | |
| ADC | ADC1, ADC2 (D2), ADC3 (D3), 16 bit, injected group, JEXTSEL 8 = TIM1_TRGO2 | Three phase currents sampled at once, one per ADC |
| Timers | TIM1, TIM8, TIM2..TIM5 | TIM1 for the phases with the break input |
| CAN | FDCAN1, FDCAN2 | FDCAN1 with a TCAN334 |
| USB | OTG FS (PA11/PA12) | DFU recovery |
| Package | LQFP100, 14 x 14 mm | |

Board-level points: two VCAP pins with their capacitors, LDO supply only
(no SMPS on the H743), VREF+ on its own pin, supply current well above
100 mA at full clock.

## 2. Pins

The devicetree `boards/unimoc/jacobi/unimoc_jacobi.dts` follows the netlist
of the layout and is the reference for the firmware: PWM on PA8 to PA10 /
PB13 to PB15 (TIM1); Ia PA2 (ADC1), Ib PA3 (ADC2), Ic PC2_C (ADC3); Va PB1,
Vb PB0, Vc PC3_C; Vdc PC1 (ADC3); both temperatures on ADC1 (PA0 motor, PA1
bridge); +12P on PC5; `PWM_EN` is the optocoupler on PE15 (TIM1_BKIN, 12 to
40 V on J501); LEDs PE0 RUN, PE1 ERROR, PE2 MODE, PE3 PWM; PWR_DET PE4;
FDCAN1 on PD0/PD1, the TCAN334 standby not connected (PD2 reserved); Hall
A/B/C on PD12 to PD14; a 20 MHz oscillator in bypass on PH0.

## 3. Board inputs

The slow inputs of the schematic and what the firmware does with them
(`hardware/board_inputs_interface.hpp`, `src/drive/accelerator_control.hpp`):

| Input | Pin | Front end (schematic) | Firmware |
|---|---|---|---|
| `PWR_DET` | PE4 | 10k pull-up R612, GND on the power board (J110 pin 9) | `power-board-gpios` of `zephyr,user`, active low |
| +12P sense `V12P_SNS` | PC5, ADC2_INP8 | 10k / 2k2 (R109/R110) at the drivers, 4k7 / 10n | `foc0` io-channel `gate-supply`, `gate-supply-divider-ohms`, `gate-supply-millivolts` |
| `AIN_ACC` (accelerator) | PC0, ADC3_INP10 | J601 pin 3, sensor on +3.3VADC, 11k / 100n | `foc0` io-channel `accelerator` |
| `AIN_DCC` (brake lever) | PC4, ADC2_INP4 | J601 pin 2, sensor on +3.3VADC, 11k / 100n | `foc0` io-channel `brake` |

The board inputs are injected conversions like the temperatures: Vdc is on
ADC3 (PC1 is on all three ADCs), so ADC2 takes +12P and the brake lever
(ADC1/2-only pins) and ADC3 the accelerator. Each ADC has four conversions;
ADC1 stays the longest sequence.

Decisions:

- **Without the power board** the drive refuses the engage and reports it
  (power stage `BLOCKED`, health `WARNING`, `unimoc.board.ready`, a record).
  The loss while engaged trips the power stage (latched fault).
- **+12P** gates the engage below 10.5 V and trips an engaged power stage
  below 10 V (5 ms filter). The LM5109B lockout is at about 6.7 V; the
  NCEP6080AG is specified at 10 V gate drive and the high side gets +12P
  less the bootstrap diode.
- **PC0 is the accelerator, PC4 the brake lever.** The brake lever is
  proportional: regenerative braking up to `unimoc.accel.brake_torque_max`,
  against the motion only, fading out below 10 rad/s (no reverse at
  standstill); any travel of the brake lever zeroes the accelerator.
- **The accelerator is a local torque setpoint** (`unimoc.accel.mode`, off
  by factory default) with calibrated released/pressed voltages, engaged on
  demand like the e-bike, and readable on the bus (`unimoc.board.*`).
- **Separate from the e-bike:** the e-bike build ignores both inputs.
- **Cyphal before the board's ADC:** a readiness `ENGAGED` on the bus
  overrides the accelerator; while it is fresh the drive follows the bus
  setpoints, afterwards the accelerator takes over again once released.

## 4. Platform `hardware/zephyr_stm32h7/`

- Above `hardware/hot_path_interface.hpp` and
  `hardware/power_stage_interface.hpp` the code is shared with the
  simulation.
- The TIM programming, `hardware/stm32_dead_time.hpp` (BDTR coding) and the
  break logic; the H7 ADC (clock and boost, linear and offset calibration,
  16 bit data or the 12 bit mode for shorter conversions), ADC3 in the D3
  domain; the cache and MPU setup; the hot path linked into ITCM
  (`hot_path_itcm.ld`; data in DTCM is open).
- The control step runs on every sample or every valley
  (`control_divider`, `docs/hotpath_plan.md`), a configuration of the
  platform, not a second hot path.

## 5. Bring-up on a NUCLEO-H743ZI

The platform runs on a first-revision NUCLEO-H743ZI (silicon rev. Y) until
Jacobi is built. The board is Zephyr's
`nucleo_h743zi`; `apps/drive/boards/nucleo_h743zi.overlay` and `.conf` add the
UNIMOC parts. It runs with the outputs off (M0 timings in `docs/hotpath_plan.md`, section 4); the bench steps below are tracked in `TODO.md`.

- Clock: 400 MHz core (rev. Y limit), HCLK 200 MHz, TIM1 200 MHz; ADC
  kernel clock PLL2 P 120 MHz / 4 = 30 MHz; FDCAN1 from PLL2 Q (80 MHz).
- Platform `hardware/zephyr_stm32h7/` (binding `unimoc,foc-stm32h7`): the
  H7 ADC driver (asynchronous clock, boost by silicon
  revision, linearity calibration, channel preselection `PCSEL`, 12 bit),
  one to four injected conversions per ADC (by signal name), the unlocked
  M7 cycle counter. The control step writes the CCR preload in the sample
  interrupt (no duty DMA); measured on the Nucleo in `docs/hotpath_plan.md`,
  section 4. The hot path runs from ITCM (`hot_path_itcm.ld`, both H7 boards
  choose `zephyr,itcm`); DTCM for its data is open.
- Image: 191 KB flash, 77 KB RAM (bank 1); settings (ZMS, 2 x 128 KB) and
  the DFU slot in bank 2.

Nucleo pins (the Ethernet PHY, the LEDs and the ST-LINK UART take some of
the 4850 proposal):

| Signal | Pin | ADC input / function |
|---|---|---|
| PWM CH1..CH3, CH1N..CH3N | PE9, PE11, PE13, PE8, PE10, PE12 | TIM1 |
| Break (external enable) | PE15 | TIM1_BKIN, pull-down: tie to 3V3 to release |
| ia, va, bridge temperature | PA6, PF11, PF12 | ADC1 INP3, INP2, INP6 |
| ib, vb, motor temperature | PB1, PF13, PF14 | ADC2 INP5, INP2, INP6 |
| ic, vdc, vc | PC2_C, PC3_C, PF10 | ADC3 INP0, INP1, INP6 |
| Hall A, B, C | PD12, PD13, PD14 | GPIO with interrupt |
| CAN | PD0 (RX), PD1 (TX) | FDCAN1, to an external transceiver module |
| Log | PD8, PD9 | USART3, ST-LINK virtual COM port |

All analog inputs take 0 to 3.3 V only. Wired to the 4850 power board, the
INA240 outputs and the dividers need a check of their range first.

Steps on the board: (1) boot and log, settings saved and read back after a
reset; (2) PWM and dead time on the scope with PE15 high, break by pulling
PE15 low; (3) ADC samples with potentiometers, `unimoc.timing.*` with
`CONFIG_UNIMOC_HOT_PATH_TIMING=y`; (4) Cyphal over a CAN transceiver
module; (5) the 4850 power board through an adapter.

## 6. Open points

1. Silicon revision of the bought parts (rev. V for 480 MHz).
2. Hardware overcurrent: the firmware checks every sample; a comparator
   path to BKIN needs one comparator per phase (only COMP1/2 on chip).
3. Dead time: the Jacobi power stage is designed for 200 ns. The devicetree
   keeps 1 µs until it is measured on the scope; 200 ns allows 64 kHz PWM
   (`docs/hotpath_plan.md`, section 3). The factory dead-time compensation
   takes `dead-time-ns`.
4. The `PWM_EN` input is rated 12 to 40 V; the E-stop loop on the DC link
   can exceed that while braking near the overvoltage derating
   (`docs/zuse_plan.md`, section 2.1).
5. Later: a 48 V variant with 80 to 100 V FETs on the power board
   (`docs/system_plan.md`, open question 9).
