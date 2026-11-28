# Legacy: Apollo CM Rev1 firmware support

Rev1 support was removed from this repository after **v0.99.27** (commit `650ff0d`, 2026-11-23).
This file records what the firmware did for Rev1 boards at that point. It describes code that
no longer exists on `master`. To build for, or study, a Rev1 board, check out the tag:

```bash
git checkout v0.99.27
make clean REV1=1
make REV1=1             # ECN001 variant (the default)
make REV1=1 NO_ECN001=1 # pre-ECN001 variant
```

On current `master`, `make REV1=1` is a build error.

## Build configuration

- `REV1=1` added `-DREV1` and linked `common/pinout_rev1.c` and `common/softuart.c` into `cm_mcu`.
  Pin definitions came from `common/gpio_pins_rev1.def`, which TI PinMux generated from
  `common/TM4C129x_rev1.pinmux`.
- `ECN001` was defined by default in `FreeRTOSConfig.h`. `NO_ECN001=1` built the pre-ECN variant,
  and releases shipped both (`cm_mcu_rev1.bin` and `cm_mcu_noecn001_rev1.bin`). ECN001 is a
  hardware change note. In the firmware its only effect was on the power-up path (see below).
- `prod_test` was not built for Rev1, and the release workflow skipped its binaries.
- The ZynqMon address table came from `sm_cm_config/data/PL_MEM_CM_rev1.yml` (`revision: 1`).
  `mcu_generate.py` emitted it as the `#ifdef REV1` branch of `ZynqMon_addresses.c`.
  `mon_generate.py` shared the Rev2 `MON_I2C` table with Rev1 (`#if defined(REV1) || defined(REV2)`).
- The CI matrix built gcc × {REV1, REV2, REV3} × {DEBUG, release}, plus clang × three revisions.

## Board

On Rev1 the F1 FPGA was a **KU15P** and the F2 FPGA a **VU7P**. Signal names in the Rev1 code use
`K_`/`V_` prefixes for them, for example `K_FPGA_PROGRAM` and `_V_FPGA_DONE`. Two DIP switches,
`TM4C_DIP_SW_1` (PL1) and `TM4C_DIP_SW_2` (PQ2), indicated whether F1 and F2 were installed.
LEDs were on PJ0 (blue), PJ1 (green) and PP0 (red).

## UARTs and the CLI

| UART | Pins | Rev1 use |
|------|------|----------|
| UART1 | PB0/PB1 | `ZQ_UART`: Zynq-facing CLI (`CLIZY`) |
| UART4 | PA2/PA3 | `FP_UART`: front-panel CLI (`CLIFP`) |
| UART0 | PA0/PA1 | unused |
| UART7 | — | not present; no ProgCom |

- **Two CLIs.** Rev1 ran two `vCommandLineTask` instances, `CLIZY` on UART1 and `CLIFP` on UART4,
  each with its own stream buffer (`xUART1StreamBuffer`, `xUART4StreamBuffer`). The RX handlers
  were `UART1IntHandler` and `UART4IntHandler`. `Print()` wrote to both UARTs. Both CLIs shared
  the function-local pagination `static`s and the single `m[SCRATCH_SIZE]` buffer in
  `CommandLineTask.c`, so concurrent use of both could tear output. That was a known
  Rev1-only race (former TODO item 7).
- **No ProgCom.** `ProgComTask` and UART7 existed only on Rev2/3. On Rev1 the translation unit
  compiled away.
- **Boot loader.** The boot loader used UART1 by default. Defining `APOLLO_BL_UART_FP` in
  `bl_config.h` switched it to UART4 on the front panel.

## ZynqMon: software UART

Rev1 had no free hardware UART for the Zynq monitoring stream, so `ZynqMonTask` ran a
**transmit-only software UART** (TI `softuart`) at 115200 baud on **PM6**:

- `InitSUART()` configured `tSoftUART g_sUART` with a 16-byte TX buffer. It also set TIMER0A
  as a periodic bit-time timer (`SysClock / 115200 − 1`) at interrupt priority **0x80**.
  That priority deliberately sat above the FreeRTOS-managed level, which was safe only
  because `Timer0AIntHandler` called no FreeRTOS API (it just ran `SoftUARTTxTimerTick`).
- `ZynqMonTask` enabled `INT_TIMER0A` only while transmitting. After each frame it polled
  until the soft UART TX buffer drained (10 ms steps), then disabled the interrupt again.
- The Rev1 data map sent 25 Firefly temperatures as `int8` (sensors 0–24, via
  `zm_set_firefly_temps`), PSMON fp16 data from sensor 32, then ADC monitoring and the rest.
  Rev2/3 use hardware UART4 and a different map.

## I2C

| Bus | Rev1 use |
|-----|----------|
| I2C0 | slave to the IPMC, `0x40` (same as Rev2/3) |
| I2C1 | DCDC (PMBus) |
| I2C2 | clock-source control I/O expanders |
| I2C3 | VU7P (F2) optics |
| I2C4 | KU15P (F1) optics |
| I2C6 | **FPGA monitoring** (PA6/PA7), `g_sMaster6`, `eStatus6`, `i2c6_sem`, `SMBusMasterIntHandler6` |

I2C5 was not used, because its pins (PB0/PB1) were UART1. `sem_ctl` and the per-bus mutexes
covered buses 1–6.

- **DCDC supplies.** These were behind a mux at `0x70` on I2C1: `3V3/1V8` dual supply at `0x40`,
  `KVCCINT1`/`KVCCINT2` at `0x44`/`0x43`, and `VVCCINT1`/`VVCCINT2` at `0x46`/`0x45`.
- **FPGA monitoring.** `fpga_args` used `g_sMaster6`, with devices `VU7P` (SLR0, `0x36`),
  `KU15P` (`0x36`) and `VU7PSL1` (`0x34`) behind mux `0x70`. That is 3 devices when both
  FPGAs are present, 1 when only F1 is, and 2 when only F2 is.
- **Fireflies.** There were 25 in total. F1 had 11 (8 twelve-channel, 3 four-channel) and F2 had
  14 (4 twelve-channel, 10 four-channel), behind muxes `0x70`/`0x71`. `readFFpresentSignals()`
  read PRESENT bits from I/O expanders `0x20`/`0x21` on I2C4 (F1) and I2C3 (F2). It packed them
  into a 25-bit `ff_combined_present` and stored the **inverted** value in EEPROM, under the
  `0x1FFFFFF` mask. Rev2/3 store the non-inverted value under `0xFFFFF`.
- **Clocks.** `init_registers_clk()` set up the clock-source I/O expanders (U93 at `0x20` and U92
  at `0x21` behind mux `0x70` on I2C2) so that the clock muxes selected the SM clocks and
  synthesizer/TTC resets were negated. `init_registers_ff()` set up the optics expanders and
  released the Firefly resets. `InitTask` waited until power was `POWER_ON` before running
  them, because the Rev1 clock devices were not reachable before 3.3 V was on.
- **No monitoring tasks for Fireflies or clocks.** The `MonitorTaskI2C` instances for F1 and F2
  Fireflies and for clocks (`ff_f1_args`, `ff_f2_args`, `clk_args`) were created only on
  Rev2/3. Clock CLI commands (`clkprog`, `clkmon`, `loadclock`, …), most `ff_*` diagnostics,
  `fpga_flash`, `jtag_sm`, `time` and `v38` were likewise Rev2/3-only.
- **Bus release on power-down.** `disable_ps()` waited 500 ms after dropping the supplies, so
  that I2C tasks could finish. Rev1 I2C pull-ups were not on management power.

## Power sequencing

Rev1 had 16 enables and 14 power-good inputs (`N_PS_ENABLES 16`, `N_PS_OKS 14` in
`power_ctl.h`), in five levels:

| Level | Enables | PG/OK checked |
|-------|---------|---------------|
| L1 | F1/F2 VCCINT | `F1/F2_VCCINT_PG_A/B` |
| L2 | VCC_1V8, VCC_3V3 | `VCC_1V8_PG`, `VCC_3V3_PG` |
| L3 | MGTY/MGTH VCCAUX (F1 and F2) | none (no PG on these supplies) |
| L4 | MGTY/MGTH AVCC | `*_AVCC_OK` |
| L5 | MGTY/MGTH AVTT | `*_AVTT_OK` |

`PowerSupplyTask` went `L1ON … L5ON → POWER_ON`; Rev2/3 add `L6ON`. On success `POWER_L5ON` asserted
`blade_power_ok` and moved to `POWER_ON`.

`POWER_CONFIG` behaviour depended on ECN001:

- **ECN001 (default):** run `LGA80D_init()` with the supplies off, as Rev2/3 do now.
- **NO_ECN001:** skip it and go straight to `turn_on_ps_at_prio(…, 1)` and `POWER_L1ON`.

## ADC and voltage alarms

`ADCMonitorTask` had 20 voltage channels plus the internal temperature sensor. Each FPGA's rails
were split into separate MGTY/MGTH (F1) and MGTY1/MGTY2 (F2) AVCC, AVTT and VCCAUX channels, plus
`VCC_12V`, `VCC_2V5`, `VCC_M3V3`, `VCC_3V3`, `VCC_1V8`, `VCC_M1V8` and F1/F2 `VCCINT`. The full
channel table is in `ADCMonitorTask.c` at v0.99.27.

- There were **no FPGA die-temperature ADC channels**.
- The voltage-alarm masks in `AlarmUtilities.c` were `VALM_BASE 0x00025`, `GEN 0x0001A`,
  `F1 0xCCC80` and `F2 0x33340`, with highest voltage channel 19.
- The F1/F2 masks are interleaved, so the error-log packing (`VALM_GRP`) truncated the F1/F2
  detail on Rev1. The alarm decision itself was correct.

## Temperatures, IPMC and logging

- **Temperature alarm.** The FPGA and Firefly checks were skipped while power was not
  `POWER_ON`, and their latched warnings were cleared. Rev2/3 evaluate the FPGA alarm in every
  power state, using the ADC diode channels.
- **IPMC slave.** `I2CSlaveTask` returned `0xFF` for the F1/F2 FPGA temperature registers
  (`0x12`, `0x14`). There was no diode measurement on Rev1.
- **Timestamps.** There was no RTC: the hibernation-module RTC was not initialized on Rev1. Log
  and error-buffer timestamps used `xTaskGetTickCount()` instead of RTC seconds.

## Front-panel / version banner

At boot the banner printed `Rev1 build`, plus `Includes ECN001 code mods` when ECN001 was
defined. With two CLIs it went to both the front-panel and Zynq UARTs.
