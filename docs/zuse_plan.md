# Zuse: VDC Board and the Cart Periphery

> **Status:** draft. Nothing is drawn or built. Zuse is the
> vehicle dynamics controller (VDC) board of the cart (`docs/system_plan.md`,
> sections 3, 5.0 and 5.3). Its firmware is `apps/vehicle/`, today on the
> NUCLEO-H743ZI and `native_sim`. This file also collects what was decided
> on the same day for the nodes around it: the display (Gutenberg), the
> pedal unit (Drais) and the 12 V supply.

## 0. Decisions

| Topic | Decision | Section |
|---|---|---|
| Battery | **24 V** pack for now; Zuse and the 12 V supply are laid out for **48 V** nominal. A 48 V Jacobi (80 to 100 V FETs) comes later. | 3 |
| 12 V supply | A **12 V auxiliary net** from a bought **XL7015 buck module**, separate (not on Volta): **no MCU, no bus node**; replaced by a stronger module if needed. Jacobi keeps its own supply from the DC link. | 3 |
| Display | Panlee **WT32-SC01 Plus** (3.5", ESP32-S3) on **RS-485** to Zuse, a **lean own Cyphal/serial transport**, firmware on **Zephyr**. | 4 |
| Pedal unit | Drais, an own Cyphal/CAN-FD node on an **STM32G473CBT6** (128 KB), firmware update over Cyphal (RAM staging proposed, section 6.2), USB DFU as recovery. Two three-wire Hall pedals (1 to 4.6 V), one channel each, range-checked. Limp-home on the pedals stays. | 6 |
| Steering angle sensor | AS5048A on a small passive board at the steering column, cable to Zuse; **not** a bus node, not on the Zuse board. | 5 |
| E-stop loop | Zuse **senses** it with the optocoupler input of Jacobi; only the E-stop buttons open it, **Zuse has no contact in the loop**. | 2.1 |
| Lights | **Switched by Zuse**: Infineon BTS high-side switches (PROFET) with current sense; the part is chosen with the schematic. | 2.2 |
| IMU | **TDK ICM-42688-P**. | 2.4 |
| Connectors | **JST PH** (2.0 mm) for signals as on Jacobi, **Molex Micro-Fit 3.0** for the supply and the lights. | 2.3 |
| Enclosure | 3D printed in **ABS / ASA**. | 2.5 |
| Names | The applications keep their names (`apps/drive/`, `apps/vehicle/`); the board code names are in the documentation (`apps/*/README.md`). | 8 |
| MCU | Zuse gets the **STM32H743VIT6** of Jacobi (one part, one platform). | 2 |
| Boards | Zuse is a **stack of two boards**: the logic board and a light board with the high-side switches. Made at **JLCPCB**, components on **one side, 0603** and larger; the boards are sized for that. | 2, 2.2 |
| Mounting | **Zuse at the bottom, in the middle of the cart**; **Drais at the front between the pedals**. Both run from the **12 V aux net**. | 2.5, 6 |
| CAN connector | **The same connector and pinout on every node** (that of Jacobi), so one harness fits all. | 2 |
| GNSS | **None for now**: the speed comes from the wheel speeds and the IMU. Zuse gets a **universal port** (UART, I2C, PPS, 5 V) for a GNSS module or anything else later. | 2.6 |
| microSD | **Yes**, for logging. | 2 |
| Lamps | 12 V LED garden lamps as headlights; indicators and tail lights to buy (12 V LED); **no horn**; the indicators **blink in software**. | 2.2 |
| E-stop loop supply | **The DC link through a small fuse**, so the loop works without the VDC and the 12 V net (limp-home). | 2.1 |
| Logic board | **An own board**; no flight controller (none with CAN FD at a reasonable price). | 2.8 |
| Controls | **Gear buttons R, N, 1, 2, 3 with lamps**, light and indicators **on Zuse**, and **optionally from the display**. | 2.7 |
| 12 V converter | A **potted 24 V to 12 V / 10 A converter**. With a 48 V pack later it is replaced by one with a 48 V input. | 3 |
| Board sizes | **Drais 70 × 50 mm**: the pedal connectors on the short sides (left and right), CAN in, CAN out and the supply on the inner long side. **Zuse 80 × 80 mm** per board of the stack. | 2.9, 6.4 |
| Status LEDs | On both boards, **visible from outside** through transparent PETG in the printed enclosure. | 2.5 |
| KiCad | **KiCad 10** and the rules and libraries of unimoc_jacobi; repositories `unimoc_zuse` and `unimoc_drais`. | 7.2 |
| Devicetrees | `boards/unimoc/zuse/` and `boards/unimoc/drais/` hold the pin assignment before the schematic; twister builds Zuse with the VDC application. | 2.9, 6.4 |

Checked by builds (nothing run on hardware): the pedal
application fits a G4 with 128 KB, not one with 64 KB (section 6.3), and Zephyr 4.5 has every driver the
SC01 Plus needs (section 4.4). No blocker, if the pedal G4 has 128 KB.

## 1. Function

- Cyphal/CAN-FD node (node-ID 1), the VDC application `apps/vehicle/`.
- Driver inputs on Zuse: the gear buttons with their lamps, key switch,
  engage, light, indicators, the switch of the mechanical brake (section 2.7). The pedals come over the bus
  (`unimoc.cart.PedalState` from Drais).
- Vehicle state: IMU on the board, steering angle, wheel speeds
  from the drive status.
- Torque distribution, later torque vectoring and drift assist
  (`lib/vehicle/`).
- Lights and indicators (on the light board of the stack).
- The display link (Gutenberg) and logging to a microSD card.
- Senses the E-stop loop; never opens, closes or bridges it.

## 2. Interfaces

| Connector | Signals | Level / protection | MCU peripheral (STM32H743VIT6) |
|---|---|---|---|
| Supply in (Micro-Fit) | +VIN, GND | 9 to 60 V (12 V aux net, or the pack directly on the bench), reverse polarity protection, TVS, fuse | ADC: VIN sense |
| CAN FD ×2 (same bus, daisy chain) | CANH, CANL, GND | Transceiver with standby pin, switchable split termination 2 × 60 Ω, ESD | FDCAN1 |
| CAN 2 (optional) | CANH, CANL, GND | Footprint only | FDCAN2 |
| E-stop sense | Loop in, loop return | Optocoupler circuit of Jacobi (section 2.1) | GPIO (EXTI) |
| Display (SC01 Plus) | RS-485 A, B, GND, +5 V | Half-duplex transceiver, switchable 120 Ω, ESD; +5 V switched and current limited (≥ 0.5 A) | USART2 with hardware DE, GPIO for the 5 V switch |
| Universal port (GNSS or other) | +5 V, GND, UART TX and RX, I2C SCL and SDA, PPS | Series resistors, ESD; switched supply | USART3, I2C1, TIM3 input capture (PPS) |
| Steering angle sensor | +5 V, GND, PWM (baseline); SPI lines reserved | Shielded cable, RC filter, ESD; switched supply | TIM input capture; SPI2 option |
| Driver inputs | Key switch (wake), engage, light, indicator left, indicator right, mechanical brake switch, 2 spare: 8 (section 2.7) | 12 to 60 V tolerant, switched to GND | GPIO |
| Gear buttons and lamps | 5 buttons (R, N, 1, 2, 3) to GND, 5 lamp outputs (low side, 5 V), lamp supply, GND: one Micro-Fit 2 × 6 | 10k pull-ups, 1k / 100n, ESD; one N-MOSFET per lamp, polyfuse on the lamp supply | GPIO (section 2.7) |
| Stack connector to the light board | 12 V and GND for the lamps, the enable of each output, the current sense lines | Board-to-board header | GPIO, ADC (sense) |
| microSD | SDMMC 4 bit | Card detect | SDMMC1 |
| Debug | SWD, SWO, NRST | Tag-Connect TC2050 (as Jacobi) | SWD (RTT log) |
| USB-C | USB FS | DFU recovery | OTG_FS |
| Status LEDs | RUN, ERROR, CAN, MODE | | GPIO |

The pin assignment is in section 2.9 (devicetree
`boards/unimoc/zuse/unimoc_zuse.dts`).

### 2.1 E-stop loop

The loop stays hard-wired to the break input of every power stage
(`docs/system_plan.md`, sections 3 and 7) and is opened by the E-stop
buttons only. Zuse has no contact in the loop: a fault of Zuse can never
stop the drives through the loop, and the drives keep their limp-home on
the pedal unit (section 6).

Zuse senses the loop with the optocoupler input of Jacobi (the `PWM_EN`
optocoupler on PE15, schematic in Tecnologic/unimoc_jacobi) at the end of
the loop, so it sees "loop open" no matter which button opened it, shows it
on the display and logs it. The sense input loads the loop like one more
drive.

**Supply of the loop: the DC link**, through a small
fuse, not the 12 V aux net. The loop then works whenever the drives have
power, also without the VDC, the 12 V converter or a battery (the pedal
generator), so limp-home keeps its enable (`docs/system_plan.md`, section
7.2.6: `PWM_EN` from the DC link side through the key switch).

Consequences for every optocoupler input on the loop (the drives and Zuse):

- The loop voltage spans about 10 V (the generator boots the logic) to the
  full pack plus the regenerative rise: about 30 V on the 24 V pack, up to
  60 V with 48 V. Jacobi's `PWM_EN` input (J501 pins 3/4, TLP291 with a
  10k / 0.25 W input resistor R1115) is rated **12 to 40 V** (unimoc_jacobi
  README): enough for the 24 V pack while it stays below 40 V. The
  overvoltage derating of Jacobi starts at 45 V (trip 48 V), so a braking
  that lifts the DC link above 40 V overloads R1115 for that time (0.36 W
  at 60 V), and a 48 V pack needs a new input. Proposal for Zuse (and a later Jacobi revision): a current-limited
  input (a two-transistor or JFET current source, or a current-limiting
  diode, about 2 to 5 mA) in front of the LED, with a Zener or TVS against
  the transients of the DC link.
- The loop is at DC-link potential and runs around the cart: the small
  fuse sits right at the DC link tap, the wire is protected against
  chafing, and the E-stop buttons are rated for the DC voltage (DC breaks
  arc more than AC).

### 2.2 Light board (second board of the stack)

The light outputs sit on their own board under or above the logic board,
connected by a board-to-board header (12 V in, the enables and the current
sense lines). The lamp currents then stay off the logic board, and a
burnt output costs the small board only. The lamp connectors (Micro-Fit)
are on the light board.

Six protected high-side outputs at 12 V (aux net):

| Output | Lamp |
|---|---|
| 1 | Headlights (12 V LED garden lamps, at hand) |
| 2 | Tail lights (12 V LED, to buy) |
| 3 | Brake lights (12 V LED, to buy; may share the tail lamp with two brightness levels by PWM) |
| 4 | Indicators left (front and rear) |
| 5 | Indicators right (front and rear) |
| 6 | Spare |

- **Switches:** Infineon BTS high-side switches (PROFET family, dual
  channel) with the current sense (IS) pin on an ADC input of Zuse. The LED
  loads draw little (a few hundred mA per output), so the smallest parts
  of the family do; their current sense is coarse at such currents, enough
  to tell a missing lamp from a working one, which the indicators need
  (a fast blink shows a broken indicator, as in a car).
- **Indicators blink in software** (about 1.5 Hz), with the hazard lights
  (both sides) on a fault, for example the E-stop loop open.
- **The brake light** follows the brake pedal and the regenerative brake
  torque, not only a pedal switch.
- No horn.

### 2.3 Connectors

- **Signals: JST PH (2.0 mm)** as on Jacobi. PH locks by friction only; in
  the vehicle the enclosure holds the plugs (a rib above them) or a drop of
  hot glue does. PH carries 2 A per contact.
- **Supply and lights: Molex Micro-Fit 3.0** (3.0 mm, latching, up to about
  5 A per contact depending on the wire and the pin count; parts at hand).
- **CAN: the same connector and pinout on every node**, those of Jacobi
  (two per board, in and out, for the daisy chain).
- **Assembly:** JLCPCB, all parts on one side, 0603 and larger.

### 2.4 IMU: TDK ICM-42688-P

Low gyro noise, an anti-alias filter in the part, SPI up to 24 MHz, known
from flight controllers; Zephyr driver `invensense,icm42688` (check against
the Zephyr version in `west.yml`). The MPU-9250 breakout at hand serves the
first bench steps (Zephyr driver `invensense,mpu9250`); it is discontinued
and not for the board. No magnetometer: the heading comes from the gyro (no
GNSS for now, section 2.6).

Placement: in the middle of the board, away from mounting holes and
connectors, axes on the silkscreen, the interrupt on an EXTI or timer pin.
The firmware gets a mounting rotation register (calibrated at standstill
from gravity, the heading axis from a straight acceleration), so the board
does not need to sit level. Mount the board rigidly near the centre of
gravity of the cart.

### 2.5 Enclosure, water and heat

Printed in ABS or ASA (ASA for outdoor use: UV stable). The board stack
sits on screws in brass heat-set inserts, not on foam, so the IMU sees the
cart and not the enclosure. Zuse is mounted at the bottom in the middle of
the cart (close to the centre of gravity, good for the IMU; exposed to
spray water and dirt from the road); Drais at the front between the
pedals.

**Water:** a printed part is not watertight by itself; the water creeps
between the layers. Splash water (about IP54) is reachable, immersion is
not. What helps:

- Thick walls (four or more perimeters, 100 % infill near the sealing
  faces), printed hot and slow for good layer bonding; ASA and ABS can be
  smoothed with acetone vapour, which closes the surface, or coated (epoxy
  coating).
- A lid with a groove and a gasket (printed TPU or an O-ring cord), and
  screws close together.
- The cables leave through cable glands (PG7 / M12), the JST PH and
  Micro-Fit plugs stay inside; or sealed connectors in the wall (Deutsch
  DT, Superseal) for the harness. USB-C and the microSD inside, under the
  lid.
- A pressure-equalisation vent (a membrane vent), so that warming and
  cooling do not pump humid air in through the seals; openings at the
  bottom, not at the top.
- Conformal coating of the boards as a second line, except the connectors
  and the IMU.

**Heat:** no cooling needed. Zuse dissipates about 2 to 3 W (the H743 at
400 MHz well below 1 W, the 5 V buck and the transceivers about 1 W, the
high-side switches with LED loads almost nothing; the 12 V converter
outside). In a closed box under the cart that raises the inside by about
10 to 20 K; ABS and ASA soften only near 100 °C. Keep the 12 V converter in
its own (potted) housing outside the box.

### 2.6 Universal port instead of GNSS

No GNSS for now: the speed of the cart comes from the wheel
speeds of the drives and the IMU, which is what the vehicle dynamics need.
A GNSS adds the absolute position and a speed over ground that does not
slip; useful for logging laps, not needed to drive.

Zuse gets a universal port instead (JST PH 7-pin: +5 V switched, GND, UART
TX and RX, I2C SCL and SDA, PPS on a timer capture). A drone GNSS module
(u-blox M10: 5 V, UART at 3.3 V, PPS on some modules) fits it later, on top
of the cart where it sees the sky; so does any other UART or I2C sensor.

### 2.7 Driver controls

**Gear buttons.** Five illuminated buttons, one per gear (R, N, 1, 2, 3), on
the dashboard (`lib/vehicle/src/gear_buttons.hpp`,
`hardware/zephyr_common/vdc_gear_io.cpp`; behaviour in
[`vdc_reference.md`](vdc_reference.md)). A press requests its gear like the
register `unimoc.vehicle.gear`; two buttons at once select nothing, a button
held longer than 2 s counts as stuck (ignored, ADVISORY). The lamps show
the state: lit = active gear, slow blinking = waiting (reverse while the
cart rolls), fast blinking for a second = not released.

- Inputs: the contact between the input and GND, a 10 kΩ pull-up to 3.3 V
  on the board (long wires: not the internal pull-ups), 1 kΩ in series and
  100 nF to GND at the pin, a TVS array; the 20 ms debounce is in software.
- Lamps: arcade buttons with a 5 V LED module (series resistor inside), one
  low-side N-MOSFET per lamp (logic level, about 20 mA), a gate pull-down so
  the lamps stay dark during a reset, the lamp supply through a polyfuse.
- Connector: Micro-Fit 3.0 2 × 6 (5 buttons, GND, 5 lamps, lamp supply).

**Switches.** Key (wake), engage, light, indicator left, indicator right
and the switch of the mechanical brake are switches to GND on the driver
inputs.

**Display.** The display can request the same over its Cyphal link (light,
indicators, the gear, the gear release). It is a request, not a command:
Zuse applies the same rules as for a button (a change of direction waits in
neutral until the cart stands, a gear above the release is refused), and
the buttons win over the display.

### 2.8 No flight controller

A flight controller with an STM32H743 (ICM-42688-P, microSD) was
considered as the logic board; none with a CAN FD transceiver at a
reasonable price was found, and they lack RS-485, the E-stop input and
protected 12 V inputs anyway. Zuse is an own board.

### 2.9 Pins and size of the logic board

The devicetree `boards/unimoc/zuse/unimoc_zuse.dts` holds the pin
assignment (before the schematic). Twister builds it with the
VDC application (`apps/vehicle/testcase.yaml`), and a build of every driver
(CAN FD, SPI with the ICM-42688-P, ADC, PWM, PWM capture, UARTs with DE,
I2C, SDMMC) passed; no pin is used twice.

| Pin | Function |
|---|---|
| PD0, PD1 | FDCAN1 RX, TX (as Jacobi) |
| PE4 | CAN transceiver standby |
| PA2, PA3, PA1 | USART2 TX, RX, DE: RS-485 to the display |
| PB4 | Display 5 V enable |
| PA5, PA6, PD7, PA4 | SPI1 SCK, MISO, MOSI, CS: ICM-42688-P |
| PA8 | IMU INT1 |
| PA15 | TIM2 CH1: steering angle PWM (capture) |
| PB13, PB14, PB15, PC7 | SPI2 and CS: steering angle over SPI (option) |
| PB10, PB11 | USART3 TX, RX: universal port |
| PB6, PB7 | I2C1 SCL, SDA: universal port |
| PC6 | TIM3 CH1: universal port PPS (capture) |
| PB5 | Sensor 5 V enable (steering angle, universal port) |
| PB12 | E-stop loop sense |
| PD3, PD4, PD9, PD10, PD11, PD12, PD13, PD14 | Driver inputs: key, engage, light, indicator left, indicator right, brake switch, spare 1, spare 2 |
| PD5, PD6, PD8, PD15, PE7 | Gear buttons R, N, 1, 2, 3 |
| PB8, PB9, PE10, PE12, PE15 | Gear lamps R, N, 1, 2, 3 (low-side MOSFETs) |
| PE9, PE11, PE13, PE14 | TIM1 CH1..CH4: headlight, tail, brake, indicator left (to the light board) |
| PE5, PE6 | TIM15 CH1, CH2: indicator right, spare (to the light board) |
| PE8 | DEN of the BTS switches (current sense on) |
| PA0, PB0, PB1, PC4, PC5, PA7 | ADC1: current sense of the six light outputs |
| PC0, PC1 | ADC1: VIN, 5 V |
| PC8..PC12, PD2 | SDMMC1 D0..D3, CK, CMD: microSD |
| PC13 | microSD card detect |
| PA11, PA12 | USB DM, DP (DFU recovery) |
| PA13, PA14, PB3 | SWDIO, SWCLK, SWO |
| PE0, PE1, PE2, PE3 | LED RUN, ERROR, CAN, MODE |
| PH0 | 20 MHz oscillator (bypass) |
| free | PA9, PA10 (USART1, a debug UART), PB2, PC2_C, PC3_C, PC14, PC15 |

**80 × 80 mm fits.** The logic board carries the LQFP100 (16 × 16 mm with
the leads), the IMU in the middle, two transceivers (CAN, RS-485), the
5 V buck and the 3.3 V regulator, the input protection of thirteen inputs,
five lamp MOSFETs and the optocoupler, the microSD socket, USB-C and the Tag-Connect, all
0603 on the top side: about 150 parts, comfortable on four layers. The
connectors need about 140 mm of the 320 mm edge (CAN 2 × 10, display 10,
steering 8, universal port 16, inputs 16, gear buttons 15, E-stop 6, supply 10, USB-C 9,
microSD 15 mm). The light board carries six BTS switches, the lamp
connectors and the stack header. Both boards have the four M3 holes in the
corners at the same positions.

## 3. Power

- **12 V aux net** for Zuse, Drais, the display, the sensors and the
  lights. Budget (estimate, LED lamps, no horn): Zuse 2 to 3 W,
  Drais 0.5 W, display 1 W, lights 10 to 20 W (headlights, tail and brake
  lights, indicators); about 15 to 25 W, so 12 V / 2 A.
- **Converter: a potted 24 V to 12 V / 10 A module**,
  separate, outside the Zuse enclosure; plenty of margin and its own water
  protection. It takes the 24 V pack only: with a 48 V pack later it is
  replaced by a converter with a 48 V input (and the diode OR below takes
  the higher voltage too). The XL7015 at hand is no longer needed.
- **No MCU, no bus node.** Zuse and the display hang on this net; a converter regulated by
  firmware would take them down on every crash, update or reset of its MCU.
  Zuse measures the 12 V itself (VIN sense) and knows the load of every
  light output.
- Its input is a diode OR of the pack (after the key switch, fused) and the
  DC link, so it runs before the contactor closes and without a battery
  when the pedal generator holds the link (`docs/system_plan.md`, section
  7.2.3). Input range 16 to 60 V (a 100 V controller for the regenerative
  rise; with the 24 V converter: its rating). It sits alone, not on the BMS
  board (Volta).
- **Zuse takes 9 to 60 V**, so it runs from the 12 V net or straight from
  the pack on the bench. On board: a wide-input buck to 5 V (display,
  steering sensor, universal port), then 3.3 V.
- **Jacobi keeps its own supply from the DC link** (LM5008 / LMR12010 of
  the 4850 logic, +12P gate supply). It is not redundant with the 12 V net:
  - the pedal generator boots the drives from the DC link alone at about
    10 V (`docs/system_plan.md`, section 7.2.3);
  - the gate supply stays local to the power stage, not on a long harness
    with the switching currents of four drives;
  - a failed aux converter would otherwise stop all four drives at once.
  A 12 V aux input on a later Jacobi revision (diode OR into the logic
  supply, for configuration and updates without the DC link) is an option.
- **24 V now, 48 V later:** Jacobi has 60 V FETs (NCEP6080AG) and is rated
  36 V. A 24 V pack (LiFePO4 8S, 29.2 V full, `docs/cart_mechanics_plan.md`) is within the rating. A 13S pack
  reaches 54.6 V when full, plus the rise during regenerative braking, so
  48 V needs a Jacobi power board variant with 80 to 100 V FETs and
  capacitors (`docs/system_plan.md`, open question 11). The voltage
  thresholds of section 7.2 of the system plan (33 / 30 / 38 / 42 V) are
  for a 36 V system and have to be scaled to the pack.

Display budget: 4.7 to 5.5 V, 170 to 190 mA at full backlight from the
datasheet (WT32-SC01 Plus V1.3, table 9); WLAN peaks come on top, so the
5 V output to the display is rated for at least 0.5 A.

## 4. Display (Gutenberg = WT32-SC01 Plus)

From the datasheet (V1.3): ESP32-S3 (WT32-S3-WROVER-N16R2: 16 MB flash,
2 MB PSRAM), 480 × 320 IPS, ST7796UI over 8 bit 8080, FT6336U capacitive
touch over I2C, I2S amplifier 2.5 W at 4 Ω, microSD over SPI, USB-C.
The RS-485 connector (table 6) carries A, B, GND and +5 V ("power supply
or output"); the ESP32-S3 drives it with RXD GPIO 1, TXD GPIO 42 and RTS
(driver enable) GPIO 2. Six spare 3.3 V GPIOs on the extended IO
connector. Not in the datasheet: the RS-485 transceiver part and whether
the display terminates the line.

### 4.1 Why RS-485 and not the cart CAN

The ESP32-S3 has a classic CAN controller (TWAI), no CAN FD. A classic CAN
node on the cart bus would answer every FD frame with an error frame. So
the display stays off the cart bus and talks to Zuse point to point.

### 4.2 Link protocol: lean Cyphal/serial

This replaces "Cyphal/serial: not used" of `docs/system_plan.md`, section 4
(no maintained C implementation, libserard): instead of a library, an own
lean transport in `lib/cyphal`.

- Single-frame transfers only (every UNIMOC message fits in 63 bytes
  anyway): the Cyphal/serial header with its CRC, COBS framing and the
  CRC-32C of the payload, behind the `Transport` of `lib/cyphal`.
- The display is a Cyphal node like any other: it subscribes to the
  messages Zuse sends it, publishes its inputs, and has registers, GetInfo
  and the firmware update. Zuse forwards the subjects the display needs
  between the CAN bus and the serial link (no transparent bridge).
- RS-485 is half duplex: **Zuse is the master.** It sends its frames
  cyclically (10 to 20 Hz) and the display answers only in the window after
  them (touch inputs, mode selection). Baud rate 115200 to 1 Mbit/s, fixed
  with the bench test.
- Tested with ztest on the frame codec and on `native_sim` over a pseudo
  terminal, as the slcan ports.

The display shows and asks; no safety function depends on it.

On the ESP32-S3 the RS-485 driver enable is the UART's own half-duplex
mode: the Zephyr UART driver switches RTS (GPIO 2) by itself
(`hw-rs485-hd-mode` of the ESP32 UART binding). On Zuse the STM32 USART
drives DE in hardware the same way.

### 4.3 Display firmware on Zephyr

A third Zephyr application (Gutenberg) with LVGL for the screens; it shares
`lib/cyphal`, `lib/units`, `lib/settings`, the DSDL and the release
version with the other applications. To do:

- A board definition for the SC01 Plus: the pins of section 4 (8080 bus,
  touch I2C, RS-485 UART with RTS as driver enable, microSD over SPI, I2S).
- Check against the Zephyr version in `west.yml`: the ST7796 driver on the
  8080 (MIPI DBI) bus of the ESP32-S3, the FT6336 touch (FocalTech FT5336
  driver family), the PSRAM for the LVGL frame buffers.
- The ESP32 toolchain (`xtensa-espressif_esp32s3_zephyr-elf` of the Zephyr
  SDK) and the Espressif HAL as west projects; CI builds the display too.
- The screens show what a driver needs at a glance (speed, battery, mode,
  faults of the drives, the BMS and the E-stop loop), and the settings of
  the cart behind a menu.

### 4.4 Zephyr check

Zephyr 4.5 (the revision of `west.yml`) with `hal_espressif` and `lvgl`:
the LVGL sample built for `esp32s3_devkitc/esp32s3/procpu` with a
devicetree overlay of the SC01 Plus pins (datasheet V1.3), 601 KB flash.
Built only, not run.

| Part | Zephyr | Result |
|---|---|---|
| ST7796UI panel | `sitronix,st7796s` (`CONFIG_ST7796S`) | Builds |
| 8 bit 8080 bus | `espressif,esp32-lcd-cam-mipi-dbi` on the LCD-CAM block, `MIPI_DBI_MODE_8080_BUS_8_BIT`, DMA; the pins through the GPIO matrix (`LCD_CAM_DATA_OUT*`, `LCD_CAM_LCD_CLK_GPIO47`, `LCD_CAM_DC_GPIO0`) | Builds; **no board in the Zephyr tree uses this driver yet**, so it is the bring-up risk |
| FT6336U touch | `focaltech,ft5336` (`CONFIG_INPUT_FT5336`), as the M5Stack Core2 and CoreS3 do for their FT6336U | Builds |
| 2 MB PSRAM | `psram0`, `CONFIG_ESP_SPIRAM` | Builds |
| RS-485 | ESP32 UART with `hw-rs485-hd-mode` (RTS as driver enable) | In the driver |
| LVGL | `lvgl` module | Builds |

Open: the panel's init sequence (gamma, inversion, orientation) from the
vendor's example code, GPIO 0 and 46 are boot strapping pins used by the
bus (the vendor board works with that), the workspace needs `hal_espressif`
and `lvgl` in the `west.yml` allowlist and `esptool` for the build. If the
8080 driver fails on the board, a bitbang MIPI DBI driver
(`zephyr,mipi-dbi-bitbang`) is the slow fallback.

## 5. Steering angle sensor

The steering column is neither horizontal nor vertical, so the board does
not sit on the column (the IMU would be tilted and far from the centre of
gravity). The sensor is a small passive board at the end of the column:
AS5048A (as in the legacy firmware; breakout at hand) with the diametric
magnet on the column. No MCU, not a bus node.

- **Baseline: the PWM output** of the AS5048A (12 bit, about 1 kHz) over a
  shielded three-wire cable (+5 V, GND, PWM) into a timer input capture of
  Zuse. Robust over a metre or two and enough for the 250 to 500 Hz loop.
- **Option: SPI over RS-422** line drivers on both ends, for the 14 bit
  value and the diagnostics.
- A second sensor channel for a plausibility check is optional; a lost or
  implausible sensor switches torque vectoring and drift assist off
  (`docs/system_plan.md`, section 7). Zero and end stops are calibrated in
  registers.

## 6. Pedal unit (Drais) on the STM32G473CBT6

### 6.1 Pedals

Two bought pedals (drive and brake), each a three-wire Hall sensor: +5 V,
GND and the signal, about 1 V released to 4.6 V fully pressed (user's
measurement). One channel per pedal, so the plausibility check
of two channels per pedal is not possible with them. Instead:

- **Range check:** with a pull-down at the input an open wire reads 0 V and
  a short to the supply 5 V; below about 0.5 V or above about 4.8 V the
  pedal is faulty and its travel counts as 0 (drive) or as a fault the VDC
  shows (brake). The thresholds and the released and pressed voltages are
  registers, calibrated on the real pedals.
- **Supply check:** the 5 V sensor supply (switched, current limited, one
  per pedal) is measured too; a sensor reading is only valid while its
  supply is.
- **Both pedals:** drive pedal and brake pedal pressed together counts as
  brake (the drive request goes to 0), as in the drive's limp-home.
- **ADC:** a divider from the 0 to 5 V signal to the 3.3 V ADC (for example
  10 kΩ / 20 kΩ: 4.6 V gives 3.07 V), a small RC filter, ESD.
- `unimoc.cart.PedalState` carries both channels; the second channel is NaN
  and the flags report the range check.

Limp-home on the pedals after a VDC failure stays as in section 7 of the
system plan. A second sensor per pedal (a second Hall throttle on the same
pedal, opposite slope) is the later upgrade if the single channel proves
too weak for the safety of the brake.

### 6.2 MCU and firmware update

The G4 of the former BCC is an exception to "every board is STM32H7"
(`docs/system_plan.md`, section 5.1) for small nodes **without a hot
path**: no hot-path platform (the removed `hardware/zephyr_bcc` was one),
only a board definition, Zephyr's own drivers (FDCAN, ADC) and a
`cyphal_platform.cpp`.

**The part: STM32G473CBT6**: 128 KB flash, 128 KB SRAM,
LQFP48, FDCAN, USB. (A 64 KB G4 would not hold the node, section 6.3.)

**Firmware update over Cyphal (proposal).** Two MCUboot slots
do not fit into 128 KB, but the update does not need them:

- **Proposal: stage the image in RAM.** The download client of
  `lib/cyphal` (`FirmwareUpdate`) writes into a `FirmwareBank`; on the G4
  that bank is a buffer in SRAM, as on `native_sim`. The header and the
  CRC32 are checked there, before anything in flash changes. `activate()`
  then runs a short routine from RAM (`__ramfunc`, interrupts off): erase
  the application pages, copy the buffer, reset. No bootloader of our own,
  the whole flash minus the settings pages for the application.
  - RAM: the image (about 60 to 70 KB) plus the running node. The node
    must shrink to about 50 KB RAM (measured 59 KB, 38 KB with a smaller
    libcanard heap and Cyphal stack, section 6.3); the buffer gets the rest.
  - Risk: a power loss during the copy (about a second) leaves no
    application. The ROM bootloader is always there, so the node is
    recovered over USB DFU; the cart is parked for an update anyway (no
    pedal state while it runs).
  - The settings pages stay outside the copied range.
- **Alternative: a single-slot Cyphal bootloader** (for example
  [Kocherga](https://github.com/Zubax/kocherga)) that survives a power loss
  during the update, at the cost of 16 to 32 KB flash; the application then
  has 88 to 104 KB, which still fits.

**USB DFU** of the STM32 ROM bootloader (BOOT0 button, or an
ExecuteCommand that jumps to it) is the first flash and the recovery in
both cases; SWD on the bench.

### 6.3 Size check

The VDC application stands in for the pedal application: both are a Cyphal
node without a hot path (heartbeat, registers, subjects, the log on the
bus); the pedal unit adds the ADC and the range check and takes out the
torque split. Built for `nucleo_g474re` (same core and FDCAN as every G4),
with the STM32H7 platform choice opened to the G4 for the measurement only
(not committed):

| Build | Flash | RAM |
|---|---|---|
| VDC on the NUCLEO-H743ZI (reference, debug log) | 70.5 KB | 59.9 KB |
| G474, debug log | 64.7 KB | 59.0 KB |
| G474, warning log, no asserts, LTO | 58.8 KB | 58.8 KB |
| G474, as before, with the settings on ZMS | 66.4 KB | 59.1 KB |
| G474, minimal: error log on the bus only, no console, no printk, nano printf, LTO, settings on ZMS | 55.9 KB | 58.8 KB |
| as minimal, libcanard heap 8 KB, Cyphal stack 4 KB, smaller log buffer | 55.9 KB | 37.8 KB |

What this means for the part:

- **128 KB or more (G473CB and up):** fits with a wide margin, also with
  the debug log.
- **64 KB:** the minimal build plus the ADC and the pedal logic comes to
  about 58 to 60 KB, and ZMS needs at least two 2 KB pages for the
  settings: about 0 to 2 KB left. **Too tight**; it would only fit without
  the settings subsystem (the pedal calibration in one own flash page) and
  with the log off, and every later feature hurts.
- **32 KB SRAM (G431):** the RAM above (38 KB even trimmed) does not fit
  without shrinking the Cyphal node further.

The part: the STM32G473CBT6 (128 KB flash, 128 KB SRAM).

### 6.4 Board and pins

70 × 50 mm, two layers, all parts on the top side (0603 and larger),
between the pedals. The drive pedal connector on the left short side, the
brake pedal on the right (JST PH 3-pin each); CAN in, CAN out (JST PH 4-pin,
the pinout of Jacobi) and the 12 V supply (Micro-Fit 2-pin) on the inner
long side; USB-C on the outer long side; the LEDs RUN, ERROR and CAN behind
a window of transparent PETG.

The devicetree `boards/unimoc/drais/unimoc_drais.dts` holds the pins. It
builds (Zephyr `hello_world` with CAN FD, ADC and ZMS);
no application uses it yet, so twister does not build it. The schematic
rev 0.1 in [unimoc_drais](https://github.com/Tecnologic/unimoc_drais)
follows it (generated by its `scripts/schematic/build.py`, ERC clean):
12 V in through a polyfuse, a TVS and a Schottky; an LMR14206 buck to
3.3 V; one switched, current-limited AP2204K-5.0 per pedal sensor; the
signals through 10k / 20k, the sensor supplies through 10k / 15k and the
12 V through 68k / 10k to the ADC; a TCAN334 with a split termination
behind solder jumpers; USB-C for the ROM DFU, a TC2050 for SWD.

| Pin | Function |
|---|---|
| PA0, PA1 | ADC1: drive pedal, brake pedal (10k / 20k divider, pull-down) |
| PA2, PA3 | ADC1: 5 V of the drive pedal, of the brake pedal (10k / 15k) |
| PB1 | ADC1: 12 V supply in (68k / 10k) |
| PB4, PB5 | 5 V enable of the drive pedal, of the brake pedal |
| PB12, PB13 | FDCAN2 RX, TX (FDCAN1 would take the USB pins or BOOT0) |
| PB14 | CAN transceiver standby |
| PB10, PB11, PB15 | LED RUN, ERROR, CAN |
| PA11, PA12 | USB DM, DP (ROM DFU) |
| PA13, PA14, PB3 | SWDIO, SWCLK, SWO |
| PB8 | BOOT0 button |
| PF0, PF1 | 24 MHz crystal |

Flash: 120 KB for the application (and its update staged in RAM), the
last 8 KB (four pages) for the settings.

## 7. Order of work

Code and schematic run side by side; the layout waits for the bench.

1. **Now, without new hardware:** the Cyphal/serial transport (section
   4.2), the display application on the SC01 Plus (a finished board,
   section 4.3), the pedal logic (range check, pedal map) in a library with
   ztests, the RAM-staged update (section 6.2) on `native_sim`.
2. **Bench on the NUCLEO-H743ZI with breakouts:** IMU (MPU-9250 first,
   ICM-42688-P later), AS5048A (PWM on a timer capture), RS-485 to the
   SC01 Plus, CAN FD transceiver (`apps/vehicle/boards/nucleo_h743zi.overlay`).
   This proves the Zephyr drivers and the pin functions before they are
   frozen in copper.
3. **Pin assignment as a devicetree:** the Zuse and Drais board
   definitions (`boards/unimoc/zuse/`, `boards/unimoc/drais/`) written from
   the CubeMX pinout before the schematic is final; twister builds them, so
   a pin conflict shows up as a build error.
4. **Schematics** of both boards (the pedal board first, it is small), in
   parallel with 2 and 3.
5. **Layout** after the bench has confirmed the interfaces and the
   enclosure sizes are known.

## 7.1 Information still needed

Answered: JLCPCB, one side 0603, 12 V for
both boards, the same CAN connector, the mounting places, microSD, no GNSS
(universal port), lamps, controls, KiCad 10, the board sizes (section 0).
Still open:

- The enclosure designs (Zuse at the bottom in the middle, Drais between
  the pedals), from them the exact connector positions.
- The current of the real lamps (garden LEDs, the indicators and tail
  lights to buy), for the BTS parts.
- Jacobi's `PWM_EN` input above 40 V (section 2.1): only with braking near
  the overvoltage derating on the 24 V pack, and for 48 V.

## 7.2 Hardware repositories

One repository per board, like Tecnologic/unimoc_jacobi: `unimoc_zuse`
and `unimoc_drais`. KiCad 10, the schematic and layout rules of
unimoc_jacobi (`AGENTS.md` there, adapted), own footprints in
`footprints/<board>.pretty`, the rest from the KiCad standard libraries as
in Jacobi. The firmware (board definitions, devicetrees) stays in this
repository; a pin change is made in both.

[Tecnologic/unimoc_zuse](https://github.com/Tecnologic/unimoc_zuse)
and [Tecnologic/unimoc_drais](https://github.com/Tecnologic/unimoc_drais)
are on GitHub (CERN-OHL-P-2.0) with the README (board, connectors, pins),
`AGENTS.md` and the folders. The KiCad 10 projects follow.

## 8. Applications and boards

The applications keep their names; the board code names
(`docs/system_plan.md`, section 5.0) are in their READMEs.

| Application | Node (registers) | Boards |
|---|---|---|
| `apps/drive/` | drive: the wheels, the pedal generator Gramme and the motor of an e-bike, all run by the vehicle | Jacobi (`unimoc_jacobi`), `native_sim`; later Barlow, Dolivo |
| `apps/vehicle/` | vehicle (`unimoc.vehicle.*`): the VDC of the cart; the e-bike as a build variant | Zuse (planned, STM32H743VIT6), NUCLEO-H743ZI (bench board until Zuse exists), `native_sim` |
| planned | throttle (`unimoc.throttle.*`): the pedal unit | Drais (STM32G473CBT6) |
| planned | Display | Gutenberg (WT32-SC01 Plus) |
| planned | battery (`unimoc.battery.*`): the BMS controller | Volta |

## 9. Open Points

1. The 12 V converter for a 48 V pack later (section 3).
2. The BTS part for the lights, after the lamp currents (section 2.2).
3. The SC01 Plus on the bench: the 8080 driver and the panel init
   sequence (section 4.4).
4. The update of the pedal unit: RAM staging (proposal) or a single-slot
   bootloader (section 6.2).
5. The information of section 7.1; the KiCad projects in the hardware
   repositories (section 7.2).
6. Later: a Jacobi power board variant for 48 V (80 to 100 V FETs).
