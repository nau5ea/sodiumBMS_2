# 3S sodium-ion BMS firmware (STM32G071C8T6)

Bare metal C, no vendor libraries besides the CMSIS headers in `cmsis/`.

    make          # build/bms.hex, build/bms.bin (needs arm-none-eabi-gcc)
    make test     # tests on this computer (needs gcc)
    make flash    # ST-Link on J3, needs openocd

All limits are in `src/config.h`. **Check the temperature limits against the datasheet of your cells.**

| File | Job |
|---|---|
| `main.c` | main loop, telemetry |
| `bms_logic.c` | every decision: cutoffs, temperature, overload, balancing, shutdown |
| `afe.c` | BQ76905: cell voltages, current, hardware cutoffs |
| `charger.c` | BQ25798: charge voltage and current, input limit and input current |
| `pd.c`, `ucpd.c` | USB PD sink: protocol, and the UCPD peripheral |
| `hal.c` | clock, pins, I2C, ADC, UART, watchdog |

## Who enforces what

| Limit | Hardware (BQ76905) | Firmware |
|---|---|---|
| Cell low | both FETs' discharge path opens below 1.900 V after ~0.5 s | output off at 1.900 V, back at 2.100 V |
| Cell high | charge path opens above 4.050 V after ~0.25 s | charging stops at 4.040 V, target 4.020 V per cell |
| Output 1 A | 2.6 A / 4 A / 8 A backup levels | off above 1.1 A for 200 ms, 3 tries |
| Firmware stops | both FETs open after 5 s | watchdog restart after 2 s |

The limits live in the BQ76905's volatile memory. The firmware loads and reads them back at each start and
keeps the pack disconnected until that succeeds.

## Telemetry (J4, 115200 8N1, one JSON line a second)

`cell_mV`, `cell_mA` (+ charging), `cell_dC` (0.1 degC), `in_mV`/`in_mA` (USB), `out_mA`, `pd_mV`/`pd_mA`
(contract), `chg_phase`, `chg`, `out`, `bal` (bit 0 = cell 1), `afe` (BQ76905 safety status A, B) and `faults`:

| Bit | Meaning | Bit | Meaning |
|---|---|---|---|
| 0 | cell undervoltage | 6 | output overload, retrying |
| 1 | cell overvoltage | 7 | battery monitor not answering |
| 2 | cell below 1.0 V: damaged or missing | 8 | charger not answering |
| 3 | thermistor open or shorted | 9 | battery monitor protection tripped |
| 4 | temperature outside charge range | 10 | output locked after 3 overloads: plug in USB |
| 5 | temperature outside discharge range | 11 | charger fault |

## First power-up

The tests use models of the chips, not the real ones. Bring the first board up carefully:

1. No cells. USB from a current-limited 5 V supply: check 3.3 V, flash, read the telemetry.
2. A 9 V, 0.2 A bench supply and a three-resistor divider in place of the cells: compare each cell voltage with a meter.
3. Move the divider to push one "cell" below 1.9 V and above 4.05 V, and check that the FETs open.
4. Fit cells (check polarity: **a reversed cell can damage the board**), then a USB PD charger. Watch the first full charge.
