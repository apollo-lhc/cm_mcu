# TODO: Large-Scale Improvements for `projects/cm_mcu`

**Last verified against the tree:** 2026-11-02, `master` @ `c6c4f2d` (after #322). Line numbers in
the open items match that commit.
Items under **Retracted** and **Resolved** quote the code as it stood when they were written, so their
line numbers are historical and deliberately left alone.

Item numbers are kept stable across revisions of this file (so #6 is absent, and resolved or
retracted items move to the bottom rather than being deleted — #1 was demoted to Lower Priority and
mostly retracted on 2026-08-12).

## High Priority

### 2. Pervasive Copy-Paste Code — OPEN (partly reduced)

| Location | Duplication | Scope |
|---|---|---|
| `ADCMonitorTask.c:235,253,269,285` | 4 identical ADC trigger/wait/read blocks | ~16 lines each |
| `FireflyUtils.c:385` `getFFoptpow()` | 12 identical `case` blocks in a switch | ~40 lines |
| `ZynqMonTask.c:395` `zm_set_firefly_info()` | 6 nearly identical getter + stale-check blocks | ~70 lines |
| `InterruptHandlers.c:54,96,144,185` | **4** near-identical UART ISRs (UART0, UART7, UART1, UART4) | ~40 lines each |

The UART ISR count went from 3 to 4 with the addition of `UART7IntHandler` for ProgCom, so the
duplication is growing rather than shrinking. That makes the ISRs the best candidate of the four
rows.

**Action:** Refactor each into a data-driven loop or a parameterized helper. `getFFoptpow()` becomes
a loop over channel index; the ADC blocks become a loop over a config struct array; the UART ISRs
become one body parameterized by `{base, queue, notify-target}`.


### 5. Monitor Task Data Array Indexing — No Bounds Checking — OPEN (one of two fixed)

`MonitorTask.c:170` still computes a flat index with 3-level nesting and no bounds validation:

```c
int index = ps * (args->n_commands * args->n_pages) + page * args->n_commands + c;
```

`MonitorTaskI2C.c` has since gained a `devtype_mask == 0` guard (`:140-143`) and a `devtype` bound
check (`:149-153`) but still carries a `FIXME: this is backwards` (`:145`) on the
`31 - __builtin_clz(devtype_mask)` selection.

**Action:** Add a bounds-check macro or accessor wrapping the index calculation in `MonitorTask.c`.
Separately, resolve the `devtype_mask` FIXME — a wrong device type silently reads the wrong command
table.

## Medium Priority

### 8. ADC Task: Hard Assert on Timeout — OPEN

`ADCMonitorTask.c` calls `configASSERT(0)` on notification timeout at `:246`, `:262`, `:279`,
`:296`, and `configASSERT(got == …)` on short reads at `:242`, `:258`, `:275`, `:292`. Any transient
timeout resets the MCU with no diagnostics.

**Action:** Replace the timeout asserts with error logging and graceful degradation (mark affected
channels stale, keep monitoring the rest). The length asserts are arguably fine to keep under DEBUG.

### 9. Watchdog Subsystem is Entirely Dead — OPEN (needs a decision, not a fix)

Not merely "the feed is commented out" — the subsystem is dead at six independent levels, and no
watchdog protection exists today at all:

| Layer | Location | State |
|---|---|---|
| Task creation | `cm_mcu.c:314` | commented out — `WatchdogTask` never runs |
| Hardware feed | `WatchdogTask.c:40` | commented out |
| Hardware peripheral init | *nowhere in the tree* | `WDOG0` is never clocked, enabled, or `WatchdogResetEnable`d; the only `WATCHDOG0_BASE` reference is inside the dead feed |
| Task registration | `MonitorTaskI2C.c:38` | only `kWatchdogTaskID_MonitorI2CTask` registers; `FireFly`, `XiMon`, `PSMon` IDs are declared (`Tasks.h:390-393`) but unused |
| Task feeding | `MonitorTaskI2C.c:226` | the sole `task_watchdog_feed_task()` call site is commented out |
| CLI status | `commands/SoftwareCommands.c:183` | `watchdog_ctl` is inside `#if 0` |

**The naive re-enable is guaranteed to brick the board into a reset loop.** Rows 4 and 5 are
inconsistent by construction: `s_registered_tasks` gets bit 1 set, `s_fed_tasks` never does, so

```c
if ((s_fed_tasks & s_registered_tasks) == s_registered_tasks)  // (0 & 2) == 2 → always false
```

always takes the else branch. Uncommenting only `cm_mcu.c:314` + `WatchdogTask.c:40` (plus adding
the missing peripheral init) yields a reset every watchdog period, unconditionally.

Two further hazards for any revival:

- `MonitorTaskI2C` unregisters/re-registers around power-down (`:101`, `:110`) — the correct
  pattern. No other task does. Registering `FireFly`/`XiMon`/`PSMon` without equivalent power-state
  handling would stall the watchdog whenever the board is powered down.
- `task_watchdog_{register,unregister,feed}_task()` use `taskDISABLE_INTERRUPTS()` /
  `taskENABLE_INTERRUPTS()`, which unconditionally re-enable rather than save/restore. Safe in the
  current task-context-only call sites; unsafe the moment a feed is added to an ISR or nested in a
  critical section.

**This needs a decision, not an incremental fix.** Three defensible options:

1. **Delete it.** Remove `WatchdogTask.c`, the four `kWatchdogTaskID_*` enums, the `task_watchdog_*`
   prototypes, the `MonitorTaskI2C` register/unregister calls, and the `#if 0` CLI command. Honest
   about the status quo and stops the file from implying a working safety net exists. Costs nothing
   operationally, since nothing works today.
2. **Coarse watchdog only.** Enable `WDOG0` and feed it from a single low-priority task or the idle
   hook, with no per-task bookkeeping. Catches total scheduler death and priority-inversion
   starvation; does *not* catch one hung task. Near-zero misfire risk, small and reviewable.
3. **Full per-task watchdog.** The original intent. Requires a feed call in every registered task's
   main loop *and* power-state-aware register/unregister for each, or it misfires.

**Option 3 was evaluated and rejected (wittich).** The coordination cost of getting per-task
register/unregister correct across all power states was judged not worth the benefit. The
half-finished state in the tree is the residue of that decision, not an unfinished task — the
subsystem stalled precisely at `MonitorTaskI2C`, the one task where the power-state handling was
worked out. Do not reopen option 3 without new motivation; the reason it looks abandoned is that it
was, deliberately.

Remaining choice is (1) delete or (2) coarse-only. Recommendation: (1), unless coarse scheduler-death
protection is independently wanted — (2) adds a live reset path that has to be right, to catch
failure modes that are visible through other channels on this board.

### 10. `readFFpresentSignals()` — Monolithic Bit Manipulation — OPEN (renamed)

The function was split in `310def6`: `readFFpresent()` (`FireflyUtils.c:229`) is now a 4-line
wrapper, but the body moved to `readFFpresentSignals()` (`:89`), still ~135 lines of hardcoded bit
shifts with no named constants, across two revision branches (REV2, REV3).

**Action:** Define the bit positions in a per-revision table (array of `{register, shift, mask}`)
and iterate. Turns ~135 lines of fragile bit manipulation into a ~20-line loop.

### 11. Power Supply Task Acknowledged Hacks — OPEN (queue-drain TODO fixed, one FIXME has since gone)

`PowerSupplyTask.c`:

- `:158-164` — force both FPGAs enabled if neither detected (`// HACK` … `// end HACK`)
- `:218` — **fixed** (2026-12-13): the `xQueueReceive` in the main loop now drains the queue
  (`while` instead of `if`), so a backlog — e.g. messages queued during the 1 s delay in
  `POWER_L6ON` — is applied in one pass instead of one message per 30 ms cycle, so a full queue
  clears in one cycle rather than ~300 ms. The queue can still fill during the stall itself, so
  ProgCom's zero-timeout sends can still return `MCU_REG_QUEUE_FULL` then. The handlers only set
  or clear flags; queue order is preserved and the last message for each flag wins. A powerdown
  request (`PS_OFF` or `PS_PROGCOM_OFF`) made while the supplies are on or ramping up is latched
  in `powerdown_pending` until `POWER_ON` acts on it, so an off/on pair — in one backlog, or
  released before ramp-up finished, which the old code also lost — gives one full ramp-down and
  ramp-up, never a partial one. The latch clears on reaching `POWER_OFF` or `POWER_FAILURE`.
- `:247` — `bool ignorefail = false; // HACK THIS NEEDS TO BE FIXED TODO FIXME`
- `:395` — `case POWER_L3ON: { // FIXME allow this transition to fail on Rev2`

The second REV2-transition FIXME previously noted around line 408 is no longer present.

**Action:** Audit each, determine whether hardware changes have resolved the underlying issue, and
either formalize the workaround with documentation or remove it.

### 12. EEPROM Error Handling — OPEN

`EEPROMTask.c` ignores the return codes of `MAP_EEPROMProgram()` (`:28`) and `MAP_EEPROMRead()`
(`:35`, `:44`). A failed write is silently lost. The Block 1 `unlock → write → lock` sequence
(`:79-87`) is not atomic — another task's message could interleave between the unlock and the lock.

**Action:** Check return codes and report errors (error buffer or return queue). Make the
unlock/write/lock sequence a single compound message type to guarantee atomicity.

### 24. prod_test: LGA80D PAGE-to-Command Gap Not Guaranteed — OPEN

This item is in `projects/prod_test`, not cm_mcu. The ZL8802 needs 5 ms between commands to the same
device (2 ms READ to READ; zl8802.pdf p.52). cm_mcu enforces it with `lga80d_settle()`; prod_test has
no equivalent. Its `apollo_pmbus_rw()` (`prod_test/I2CCommunication.c:184`) polls with
`vTaskDelay(pdMS_TO_TICKS(10))`, which is one tick at 100 Hz, so a call returns at the next tick
boundary: the gap after PAGE to the next command is about 0.3-10 ms, under 5 ms roughly half the time.
Affected: PAGE then USER_DATA_00 (`PowerI2CCommands.c:101`) and PAGE then READ_VOUT (`:229`). That is
the PAGE-to-read gap the ABA soak tied to the LGA80D -0.50 C temperature glitch in cm_mcu (#307/#308);
in prod_test it would show as a bad VOUT delta or a USER_DATA readback mismatch (inferred, not observed).

`pdMS_TO_TICKS(5)` truncates to 0 at 100 Hz, so the delay must be a literal tick count.
`apollo_pmbus_rw()` is only used for the LGA80Ds, so a delay there touches nothing else.

**Action:** Either change the poll delay at line 203 to `vTaskDelay(2)` (10-20 ms, but skipped if the
transfer is already done at the first status check, e.g. after a time-slice switch to another
equal-priority task), or add an unconditional `vTaskDelay(2)` after the poll loop (always >= 10 ms,
one to two ticks extra per transaction). The second is the only one that guarantees the gap.

### 25. I2C Slave ISR Assert at Boot — FIX MERGED (#320), not yet confirmed on hardware

Seen once, on one REV3 board running DEBUG `21eb54d` (2026-10-21): error log entry
`Assertion failed (pc) 0x00 0x01 0x3e 0x7a` at uptime 00:00. A rebuild of that commit (DEBUG, REV3,
gcc 14.2) puts `GET_PC`'s `mov r3, pc` at 0x13E76, which reads 0x13E7A, inside
`configASSERT(TaskNotifyI2CSlave != NULL)` in `I2CSlave0Interrupt()`. In a release build that is
`disable_ps_failsafe()` plus a reset, triggered by traffic from the IPMC.

Cause (best explanation, not reproduced): a boot-time race, needing only one interrupt. Before #320,
`SystemInitInterrupts()` (called from `main()` after the tasks are created) enabled the slave
(`initI2C0()` -> `I2CSlaveInit` sets SFE and DA), set address 0x40 and enabled INT_I2C0, while the
handle was set only when `I2CSlaveTask` first ran. FreeRTOS masks kernel-priority interrupts (BASEPRI)
from the first API call until the first task starts, so an IPMC read of 0x40 during the rest of
`main()` (including the busy-wait startup banner, roughly 25 ms by estimate) stays pending in the
NVIC. It fires as soon as the first task starts, which is VALM (the last-created +4 task), not I2CS0,
and finds the handle NULL. The window then stayed open until I2CS0 first ran. Uptime 00:00 fits.
The boot loader does not touch I2C0 (`I2C_ENABLE_UPDATE` is off), and every reset gates its clock.

The earlier theory, a second DATA interrupt between the ISR NULLing the handle and the task
re-arming it, is not needed to explain this and remains unexplained: the slave stretches SCL until
I2CSDR is serviced (I2CSCSR TREQ/RREQ, datasheet p.1311), and the task re-armed before servicing it.

Fix (#320, `15a1405`): `I2CSlaveTask` sets the handle first, then does all I2C0 setup itself
(`initI2C0`, address 0x40, IRQ priority, DATA interrupt mask, `IntEnable(INT_I2C0)`); `cm_mcu.c` no
longer touches I2C0. The ISR no longer NULLs the handle and the task no longer re-arms it, so the
`configASSERT` is now a pure invariant check, and duplicate DATA interrupts collapse into one wake
(`eSetValueWithOverwrite`; the task services whatever I2CSCSR shows). During CM boot the slave is
off, so the IPMC gets a NACK instead of a stretched SCL. The other ISRs were checked and do not have
this pattern: the SMBus masters and ADC only interrupt after their task starts an operation, and
the UARTs write to stream buffers created before their interrupts are enabled.

**Still open:** confirm on hardware by resetting/power-cycling the CM while the IPMC polls, with
`i2cerr 1` on the IPMC (status 2 = timeout; NACKs during boot are expected). Since #322 the
diagnostics block also counts duplicate DATA interrupts, timeouts and unhandled statuses
(`I2CS_DUP_IRQ`, `I2CS_TIMEOUTS`, `I2CS_UNHANDLED`, slots 558-560), so a fleet that stays at zero
across reboots is supporting evidence too.

Context: IPMC fw `b412689` (apollo-ipmc main, 2026-10-08) added five reads of 0x40 per Zynq publish
and PIM refresh, run at IPMC startup and after FPGA DONE drops (`e91ca93`, `fc2627c`). The IPMC's I2C3
has a 25 ms SMBus SCL-low timeout (`TIMEOUTR` 0x84C4 at a 100 MHz I2CCLK).

Related, not this assert: a Quick Command read sets QCMDST, so I2CSCSR reads 0x12, the task's exact
`status == I2C_SLAVE_ACT_TREQ` test fails, I2CSDR is never written, and SCL is held low.

### 28. Out-of-Band Validity for Status Words over ZynqMon — OPEN

Added 2026-10-24 (follow-up to PR #321). `zm_set_psmon` sends a raw `PM_STATUS` word as 0xFFFF when
there is no data (power-off sentinel -999, NaN after a read error, or stale), and the YAML decodes
bit 8 as `NO_DATA`. That only works because the LGA80D leaves bits 8 and 10 unused; generic PMBus
devices use them (UNKNOWN, FANS), and a register that uses all 16 bits has no free value at all.

**Action:** Send validity outside the word, e.g. one slot per block with a bit per device/page
(decoded with `bitfields:`) or the age of the PSMON data in seconds, and gate the status bits on it.
Needed before decoding other status registers (PMBus STATUS_VOUT/IOUT/INPUT/TEMPERATURE, the
Firefly alarm masks, the clock INT_STATUS/STICKY_FLG). Firmware change plus new slots in the
ZynqMon map, so a schema/layout change.

### 30. DCDC Temperature Alarm Follow-ups (from item 23) — OPEN

Added 2026-11-05. Item 23 (alarm and IPMC `0x18` use max(TEMP_1, TEMP_3)) is resolved; these points
were left open.

- **The 70 °C default threshold:** with the max, the alarm trips earlier under load (TEMP_3 is
  +7 °C over TEMP_1 at 24 A). TEMP_3 on VCCINT at full FPGA load is unmeasured (only about 4 A per
  phase so far). Check against a fully loaded board before shipping, to avoid nuisance shutdowns.
- **IPMC register `0x18` is an external interface:** it now reports max(TEMP_1, TEMP_3). Check
  whether the Service Module side has thresholds tuned to the old TEMP_1-only value.
- **0x18 staleness:** it checks `dcdc_args.updateTick`, but the value now comes from TALM via
  `getCurrentTemperature()`. If TALM stalls while PSMON keeps running, 0x18 serves an old value
  without reporting 0xFE.
- **Positional indexes:** TEMP_1/TEMP_3 are still assumed to be `pm_command_dcdc[]` indexes 0 and 1
  (the "I am assuming the indices stay this way" comment in `TempStatus()`). A lookup by command
  code (0x8D/0x8F) would remove that assumption.
- **PAGE-write failure:** that path in `MonitorTask()` (`continue` after the PAGE write) still
  leaves the whole device/page stale. Predates item 23.

Prerequisite (met in practice): TEMP_3 is only meaningful with VMON/TMON in temperature mode
(USER_GLOBAL_CONFIG bit 12). That was read on one module; all 7 modules give plausible TEMP_3
values.

Optional, separate: MFR_VMON_OV_FAULT_LIMIT is R/W (protectable). Setting it to a real
temperature would give module-level power-stage protection, but the voltage-to-°C scaling of the
limit is unconfirmed, the response is auto-restart (`0xBF`), and the warning-threshold wording in
the TRN is contradictory. Test before relying on it.

## Lower Priority

### 1. Firefly Enable-Mask Pair Read Non-Atomically — OPEN (demoted from High; scope corrected)

*This item previously claimed a broad "global mutable state without synchronization" problem across
`currentTemp[]`, `status_T`, `currentState` and the FF masks, and called it the most serious
systemic issue. That was wrong and has been retracted — see "Retracted" below. Only the following
survives, and it is minor.*

`setFFmask()` (`FireflyUtils.c:41-54`) writes two globals in sequence:

```c
ff_USER_mask = current;
ff_PRESENT_mask = data;
```

`isEnabledFF()` (`:287-295`) reads both in one expression:

```c
if (!((1 << ff) & ff_PRESENT_mask) || !((1 << ff) & ff_USER_mask))
```

This is the one place in the listed set with a genuine **two-variable invariant** read without
atomicity, so a reader can observe the new USER mask against the old PRESENT mask. It is a real
cross-task race: `readFFpresent()` → `setFFmask()` is called at **runtime** from
`PowerSupplyTask.c:469` during a power transition (not only at init, as this item used to claim),
while readers span the CLI (`FireflyCommands.c`, 11 sites), the monitor tasks
(`MonUtils.c:199,214`, as `presentCallback`) and `ProgComTask.c:288`.

**Consequence is negligible.** For at most one cycle a Firefly is misclassified: wrongly enabled →
an I2C read to an absent device → NACK, already handled by the monitor error path; wrongly disabled
→ one skipped sample. Nothing latches, nothing is corrupted.

**Action (optional):** Pack the two masks into a single `uint32_t` pair updated with one store, or
wrap `setFFmask()`/`isEnabledFF()` in a brief `taskENTER_CRITICAL`. Low value — fix only if touching
this code anyway.

**Separate, non-concurrency nit — done:** `currentState` (`PowerSupplyTask.c:37`) was a
non-`static` global despite `getPowerControlState()` existing; it is now `static`.

### 15. I2CSlaveTask Computes Hottest Temperature on Every Read — OPEN (0x18 done, 0x16 optional)

`getSlaveData()` (`I2CSlaveTask.c:47`) loops over all Fireflies at register `0x16` (`:86-105`) and
over all DCDC devices × pages at `0x18` (`:106-127`) on every I2C register read from the external
master. No caching.

**0x18 done** (`fix/lga80d_tempmon`, with item 23): it now reads `getCurrentTemperature(DCDC)`, the
range-checked max that `TempStatus()` stores once per 1 s cycle. The loop in `I2CSlaveTask.c` is
gone. Its staleness check still uses `dcdc_args.updateTick` (see item 30).

**0x16 left as is, possibly for good.** Reusing `currentTemp[FF]` would be a detour: the Firefly
temperatures are `int16_t`, `TempStatus()` stores their max as a `float`, and 0x16 would convert it
back to an integer. That path also isn't a drop-in replacement: on REV2/REV3, `TempStatus()`
returns before the Firefly block when power is not fully on, so `currentTemp[FF]` keeps its last
value, while 0x16 gates on `isFFStale()`. The current loop is 0x16's only cost, and it is small.
If it is ever changed, an integer getter for the Firefly max would avoid the round trip.

### 16. Magic Number Cleanup — OPEN (one reference corrected)

- `MAX_TRIES = 500` (`Semaphore.c:61`) — see #3
- `pdMS_TO_TICKS(250)` polling interval (`MonitorTask.c`)
- Hardcoded 5 suppliers: `ZynqMonTask.c:576`, `for (int j = 0; j < 5; ++j) // FIXME hardcoded value`
  (this was previously mis-attributed to `SensorControl.c`)
- `cm_mcu.c:10` — `// TODO: break this out into separate files. Too much clutter here.`

**Action:** Extract into named `#define` constants in the appropriate headers.

### 17. ProgCom I2C Stall Can Starve the UART7 RX Path — OPEN (partial mitigation landed)

`progcom_access_clk()` (`ProgComTask.c:419`) and `progcom_access_fpga()` (`:469`) each hold a bus
mutex (`i2c2_sem`, `i2c5_sem`) across 3-4 chained I2C transactions (mux select, page select, data,
mux clear). The clock path now clears the mux unconditionally, even after a failed step, so its
failure path always issues that last transaction too. Any transaction hitting an unresponsive/NAK'ing device blocks the full
`I2C_TIMEOUT_MS` (250 ms, `I2CCommunication.c:98`) via `ulTaskNotifyTake()` — worst case
~750-1000 ms per ProgCom command, all inside `ProgComTask`, the same task that drains
`xUART7StreamBuffer`.

While stalled, `UART7IntHandler` keeps pushing incoming bytes into the 128-byte buffer with nobody
to service it. `376aae2` ("overflow in uart7") landed detection for the resulting overflow: the ISR
sets `progcom_rx_overflow` (`InterruptHandlers.c:50,120,127`) when `xStreamBufferSendFromISR()`
can't take every byte, and `add_progcom_char()` (`ProgComTask.c:592`) discards through the next line
and replies `"e uart overflow, resync\n"` instead of silently splicing two commands together into a
different, valid-looking one. **That closes the corruption failure mode, not the stall.** Two things
are still true:

- The command in flight during the stall is simply lost — the Zynq side must notice the error
  string and retry; nothing here retries automatically.
- Any other task sharing the same I2C bus (e.g. `MonitorTaskI2C` polling clock-synth or FPGA status)
  blocks on the same mutex for the same window, so one unresponsive ProgCom target can also stall
  unrelated monitoring on that bus.

**Action:** Fully closing this means moving the I2C work off `ProgComTask` onto a separate
queue-driven worker so the task servicing UART7 never blocks on I2C, or bounding the exposure with a
protocol-level ack/retry. Both are larger, cross-cutting changes — treat as a separate follow-up from
the overflow-detection mitigation already landed.

### 22. Latched Voltage-Alarm Rail Not Exposed via ProgCom — OPEN

Added 2026-10-08 (issue 301 work, branch `fix/vmon`). `VoltErrorLog()` (`AlarmUtilities.c`) now
latches the worst rail of the most recent voltage alarm (`latch_volt_*`: ADC channel, measured
value, target, % off), held until `ALM_CLEAR_ALL`. Only the CLI shows it (`alm status`, via
`getVoltAlarmLatch()`).

ProgCom still exposes only the alarm task state and the `currentVoltStatus[]` group bits
(`MCU_Reg.c:351-356`, `ALM_OFF_VOLT_*`). Those group bits are rewritten on the next `VoltStatus()`
pass in `POWER_OFF`/`POWER_ON`, so after a fault a remote client can't reliably tell which supply
tripped.

**Action:** Add the latched channel (and optionally value/target/%) to the alarm register page in
`MCU_Reg.c`/`MCU_Reg.h`, with the matching decoder change in `../cm_interface`.

### 29. Firefly page select delays for B04 - OPEN

The datasheet for the Firefly B04 (4 channel transceivers) says that there is a long (600 ms) delay needed between setting upper page numbers before the data being valid. This is currently not respected in the FW. From a cursory inspection none of the other 12 channel datasheets we use list any similar restriction. The Monitoring isn't affected right now because those are all on the lower 128 registers (don't need page select.)

## Retracted

### 4. Hardware Revision Abstraction Layer — DROPPED (superseded by the REV1 retirement plan)

Dropped 2026-08-12. Plan of record is to **retire REV1** (done 2026-11-26); a new abstraction layer
is not the right response to what remains. Measured burden at the time of the decision:

| | REV1 refs | REV2 refs | REV3 refs |
|---|---|---|---|
| `projects/cm_mcu` + `common` | 114 | 166 | 121 |

The three examples this item used to cite do not support it:

- **`PowerSupplyTask.c`** — exactly *one* `#ifdef REV1` (`:375`). The "different power levels per
  revision" claim was overstated.
- **`ADCMonitorTask.c`** — 4 revision sites, but two (`:119`, `:121`) are a REV2-vs-REV3 split.
  Retiring REV1 removes 2 of 4 and leaves the divergence that actually matters.
- **`readFFpresentSignals()`** (`FireflyUtils.c:96`) — a genuine three-way split (`:129`, `:141`,
  `:178`, `:189`, `:230`), reducing to two-way. Real, but this is item #10's problem, not an
  argument for a new layer.

The actual REV1 hotspots were never named by this item: `LocalTasks.c` (20 refs) and `cm_mcu.c` (14).

**The decisive argument is not "REV1 leaves, so it shrinks."** ~30 REV2-vs-REV3 branch sites survive
REV1 retirement, concentrated in `LocalTasks.c`, `FireflyUtils.c`, `MonUtils.c` and the generated
address tables. But that residue is almost entirely **data** — I2C addresses, device counts, clock
chip identities, Firefly populations — and the repo already has *three* mechanisms for exactly that:

- `common/gpio_pins_rev2.def` + `common/pinout_rev2.c` + `TM4C129x_rev2.pinmux`
- YAML-generated `MonI2C_addresses.c` (from `MON_I2C*.yml`)
- YAML-generated `ZynqMon_addresses.c/.h` (from `PL_MEM*.yml`)

A `board_config.h` layer would be a fourth mechanism redundant with these. Note also that there is
no `gpio_pins_rev3.def` / `pinout_rev3.c` — REV3 already shares REV2's, which is evidence the
existing mechanism handles revision sharing fine.

**If revision divergence becomes painful again, extend the existing per-revision `.def` / pinout /
YAML tables. Do not introduce a new abstraction layer.**

**Bonus:** the second CLI task instance was REV1-only, so REV1 retirement also closed item 7's
race (see Resolved).

### 1a. "Unsynchronized `currentTemp[]` / `status_T` / `currentState`" — NOT A DEFECT

Retracted 2026-08-12 after checking the actual access patterns. Recorded here so it does not get
re-filed from a fresh read of the declarations.

- **Aligned 32-bit access is single-copy atomic on ARMv7-M.** `float`, `uint32_t` and `enum` reads
  never tear. The only possible hazard in this whole class is a mixed-vintage *snapshot* across
  several variables, never a garbage value.
- **`currentTemp[4]` has no cross-task reader whatsoever.** It is `static` (`AlarmUtilities.c:51`)
  with no accessor. All references are inside `TempStatus()` (writes) and `TempErrorLog()` (reads);
  those, plus `TempClearErrorLog()`, are reachable only as function pointers in the `tempAlarmTask`
  struct (`:268-270`), bound to the single `"TALM"` task (`cm_mcu.c:312`). Single task throughout.
- Even hypothetically, a mixed snapshot would be harmless: each sensor is compared against its own
  independent threshold, so there is no cross-element invariant to violate. Getting TM4C from sweep
  *n* and DCDC from sweep *n-1* changes no decision.
- **`status_T` and `warnLatch`** are likewise single-task read-modify-write (only the temp alarm
  task); the volt alarm task uses separate state (`currentVoltStatus[]`, `AlarmUtilities.c:299`).
  The sole cross-task read is `getTempAlarmStatus()` from `AlarmCommands.c:44` (CLI) — an atomic
  `uint32_t` load feeding a diagnostic printout. A mutex could not make that value fresher than the
  1 s alarm period already does.
- **`currentState`** has ~18 readers across many tasks, but every consumer does
  `if (getPowerControlState() != POWER_ON)`. That is an inherent TOCTOU: the state may change the
  instant after the check whether or not a lock is held. Locking cannot fix it; re-checking each
  cycle (which the monitor tasks already do) is the correct and existing mitigation.

**Lesson for future entries in this file:** "no lock is held" is not a finding. A concurrency item
needs a concrete failure mode — a torn value, a lost update, or a violated multi-variable invariant
— demonstrated against real call sites. Absent that, do not file it.

## Resolved

### 3. I2C Semaphore Polling Loop — resolved (chore/i2csem, 2026-11-10)

was: `acquireI2CSemaphoreTime()` (`Semaphore.c:63-78`) calls `xSemaphoreTake()` in a loop up to
`MAX_TRIES` (500, `Semaphore.c:61`) times. FreeRTOS semaphores already block efficiently, and since
the loop passes the *same* `tickWaits` each iteration the effective timeout is `500 × tickWaits` —
almost certainly not what any caller intends.

### 7. CLI Pagination State via `static` Variables — RESOLVED by REV1 retirement (2026-11-26)

Ten sites keep pagination state in function-local `static`s: `BufferCommands.c:40`,
`ClockCommands.c:27,93`, `FireflyCommands.c:437,580,845,1129,1161`, `PowerCommands.c:84,111`.
`FireflyCommands.c:580` sits inside the `FF_TABLE_CMD` macro, which is instantiated 11 times
(`:765-1089`), so it alone accounts for 11 separate handler `static`s. Related:
`CommandLineTask.c:24` shares one `static char m[SCRATCH_SIZE]` scratch buffer —
same root cause, worse consequence.

The race existed only on REV1, which ran a second CLI task (`CLIFP`, front-panel UART4) alongside
`CLIZY`. REV2/REV3 have always run a single CLI task, so the `static`s have exactly one user.

REV1 support was removed on 2026-11-26, taking the second CLI task with it. If a second CLI task
is ever added, fix the shared scratch buffer first, since a torn CLI response is worse than
confused pagination.

### 23. DCDC Temperature Alarm Uses Only the Controller-Die Sensor — RESOLVED (#324, 2026-11-05)

The DCDC over-temperature alarm and IPMC register `0x18` used only READ_TEMPERATURE_1 (0x8D,
controller die). The power-stage sensor READ_TEMPERATURE_3 (0x8F, DrMOS TMON) was read but unused.
Measured 2026-10-10 (TEMP_3 − TEMP_1): within about ±2 °C up to about 8 A per output, +7 °C on
F1AVTT/CC at 24 A. The module's own OT limits also apply to TEMP_1 only, and the TMON fault limit
(MFR_VMON_OV_FAULT_LIMIT, 2.4 V default) corresponds to about 225 °C.

`TempStatus()` now takes the max of TEMP_1 and TEMP_3 over all devices/pages. Both are range-checked
against `LGA80D_TEMP_MIN_C`/`MAX_C`, each sensor has its own `dcdcInvalidMask` bit, and the logs name
the sensor. The max is built in a local and stored to `currentTemp[DCDC]` once. Register `0x18` reads
it through the new `getCurrentTemperature()`, so it is range-checked too; `currentTemp[]` starts at
-99, so 0x18 reports 0xFF before the first alarm cycle. On a read NACK, MonitorTask sets the failing
command and all later ones for that device/page to NaN, so a TEMP_3 left over from an earlier cycle
no longer feeds the alarm. Side effect: a TEMP_1 NACK logs "invalid temp" for both sensors, printed
as 0.00 C (`float_to_ints()` maps NaN to 0). Since #322 the diag block counts out-of-range TEMP_1
and TEMP_3 words per sensor (`CM_DIAG_LGA80D`, slots 564-571). Open points: item 30.

### 26. Fleet Diagnostics Block over ZynqMon — RESOLVED (#322, `c6c4f2d`, 2026-10-26)

All phases merged, including phase 6 (LGA80D bad-temperature counters). REV2/REV3 only, ZynqMon
slots 512-571, `DIAG_SCHEMA` 8. Layout, what to alarm on and what explains an alarm: ZynqMon section
of `projects/cm_mcu/README.md` and the `CM_DIAG*` blocks in `PL_MEM_CM_rev{2,3}.yml`. Grafana
dashboards for it are in `grafana/`. Slot 537 is unused; slot 545 is reserved for an `LGA80D_init()`
failure mask, deferred until such failures are seen. The design notes (`diag_blob_plan.md`) were
never committed.

Codegen constraints that still apply to any new block:

- `xml_generate.py` advances one slot per name, so a 32-bit block must hold exactly one name and
  start at an even slot; otherwise the Zynq XML maps two values onto one word. Values can share a
  slot if each one is listed under `bitfields:` in the YAML.
- `mcu_generate.py`: one type per block, `count` must match the names, every block needs an
  `mcu_extra_call` key, and blocks must be in ascending address order (the overlap check only
  compares neighbours). No C enum is generated; the order of `names` is the contract with the C code.
- Bump `DIAG_SCHEMA` on any layout change; `grafana_cm_fleet` hard-codes 8.

Follow-ups not yet done: a GDB fatal-entry injection test of `PREV_FATAL_ENTRY`, and alarming on
`MCU_UPTIME` (slot 162) not advancing on the Zynq/Grafana side, to catch a starved ZMON.

### 27. Zynq XML Maps LGA80D TEMP1 and TEMP3 to the Same Column — RESOLVED (#322)

`xml_generate.py` set `Column=TEMP_C` for any id containing "temp", so the psmon TEMP1 and TEMP3 of
each rail shared one cell and BUTool kept the later one (most likely TEMP3). A per-block `columns:`
override now sends them to TEMP1_C / TEMP3_C. Grafana panels on `CM_MON.<rail>.TEMP_C` must move
to TEMP1_C / TEMP3_C.

### 13. Misplaced GPIO Logic in LED Task — RESOLVED

`LedTask.c` no longer references `BLADE_POWER_OK` or handles `PS_BAD`/`PS_GOOD`. The GPIO writes now
live in `common/power_ctl.c` (`:173`, `:188`, `:205`, `:242`), driven from the power path. The LED
task only drives LEDs.

### 14. ZynqMonTask `zm_set_psmon()` Bug

Fixed by PR #286

Line 580 uses loop variable `l` instead of data index `ll` in the NaN-check condition.

**Action:** Fix `data[l].data.f` to `data[ll].data.f`.

### 21. SMBus ISR Silently Overwrites Real NACK Status with `SMBUS_OK`

(Fixed by PR #293)

`SMBusMasterIntHandlerCore()` (`InterruptHandlers.c:195`) does `*status = SMBusMasterIntProcess(master);`
unconditionally, on every interrupt for a transaction. For a device that address-NACKs (e.g. an
unprogrammed FPGA SLR sysmon address), the *first* interrupt correctly returns `SMBUS_ADDR_ACK_ERROR`
(`common/smbus.c:2406`), but the transfer-in-progress flag is still set at that point (a STOP is issued
instead, `smbus.c:2387-2389`), so `SMBusMasterIntHandlerCore` does not yet notify the waiting task. The
STOP's completion fires a *second* interrupt, which lands in the `SMBUS_STATE_IDLE` case
(`smbus.c:2433-2451`), clears the flag, and falls through to the function's default `return(SMBUS_OK)`
(`smbus.c:3250`). That second write to `*status` clobbers the real error, and — because it coincides with
the flag finally clearing — it's the value the waiting task actually observes via `i2c_wait_for_transfer`.

Effect: `apollo_i2c_ctl_reg_w`/`_r` (`I2CCommunication.c`) report `SMBUS_OK` for transactions that
genuinely NACK'd. Every `r != SMBUS_OK` check downstream (e.g. the stale-data invalidation in
`MonitorTask.c`) is checking a status that was already corrupted before it got there, so those checks
never fire. Concretely: `fpga_args.pm_values[]` (`FPGACommands.c`'s `fpga` command, and the max-temp scan
in `AlarmUtilities.c`) never gets invalidated when an FPGA SLR goes from programmed back to absent after
a reset/reprogram — the last successfully-read temperature just sits there looking live.

This is a shared ISR used by all six I2C buses, not FPGA-specific — already flagged as open item #3 in
[`i2c_lockup_notes.md`](i2c_lockup_notes.md) ("NACK error recovery overwrites error status with
SMBUS_OK"), which notes it "masks real errors" but was not part of the fixes landed in PR #284.

**Action:** Latch the genuine error status (`SMBUS_ADDR_ACK_ERROR`/`SMBUS_DATA_ACK_ERROR`) the first time
it's seen and don't let the subsequent STOP-completion interrupt's default `SMBUS_OK` overwrite it —
e.g. only assign `*status` in `SMBusMasterIntHandlerCore` when the transfer is actually complete, or have
`SMBusMasterIntProcess` remember a latched error across calls for the same transaction. Needs care: this
is core interrupt-handler code touching every I2C bus in the system.

### 20. Duplicate `RX_POWER_ALARM` / `POWER_ALARM_0` Entries

`MON_I2C_rev{2,3}.yml` defined `RX_POWER_ALARM` and `POWER_ALARM_0` as byte-for-byte identical entries
(same address, size, mask, devicetypes) — `POWER_ALARM_0` was added later as part of a rename/rework
and the old entry was never removed. The duplication was not harmless: these are latched clear-on-read
registers, and `MonitorTaskI2C` walks the command table in order within one poll pass, so the earlier
`RX_POWER_ALARM` read cleared the bytes and the later `POWER_ALARM_0` read stored 0. `val0` in
`ff_power_alarm_status` therefore read `0x0000` on every 25G4 and 25G12 part, always.

Resolved by deleting `RX_POWER_ALARM` (kept `POWER_ALARM_0`/`POWER_ALARM_1`, which together cover the
full 3-byte 25G12 field at bytes 14-16; `RX_POWER_ALARM` only ever read 2 of the 3) and repointing
`ff_rx_power_alarm_row` at `get_FF_POWER_ALARM_0_data`.

## FireFly Register Map (from the 2026-09-12 CERNB/25G4/25G12 audit)
Found while fixing the 25G4 `LOS_ALARM`/`CDR_LOL_ALARM` address/size bug (see the PR for `fix/ff-register-sizes`). These were deliberately deferred rather than folded into that fix — two
are structural and one is an open question needing hardware knowledge. (Item 20, a duplicate-entry
cleanup, was resolved on 2026-09-26 and has moved to **Resolved** above.)

### 18. FireFly Tx/Rx Sub-Device Register Collision (CERNB, 25G12)

CERNB and 25G12 optical modules are each wired as two separate I2C sub-devices — Tx at address 0x50, Rx at
0x54 (`LocalTasks.c`) — but `MonUtils.c`'s `FireflyType()` assigns both sides the same device-type bit, so
every register-table entry in `MON_I2C_rev{2,3}.yml` is polled identically on both. Most entries really are
identical on both sides (`STATUS_REG`, `TEMPERATURE_ALARM`, `VCC3V3_ALARM`, `TEMPERATURE`, `VCC3V3` —
confirmed against all three datasheets), but two are not:

- `LOS_ALARM` for CERNB: correct on the Rx map (addr 7-8) but reads *reserved* memory on the Tx map — the
  real Tx-side laser-fault register (addr 9-10) has no entry of its own for CERNB at all, so CERNB's
  Tx-side fault alarm is never read by any entry today.
- `TX_FAULT_ALARM` / `POWER_ALARM_0` for 25G12: each is correctly addressed for one
  side (Tx fault at addr 9, Rx power at addr 14) but polled on both, so `ff_tx_fault_alarm` shows garbage
  on Rx devices and `ff_rx_power_alarm`/`ff_power_alarm_status` show garbage on Tx devices.

`ff_optpow` (`FireflyCommands.c`, ~line 851) already has an `isTx = strstr(name,"Tx")` guard for exactly
this kind of split — the likely pattern to extend, or a device-type split (e.g.
`DEVICE_25G12_TX`/`DEVICE_25G12_RX`), done carefully so as not to break the entries that are genuinely
shared.

**Action:** Design a Tx/Rx-aware register mechanism (display-side filter or device-type split) and add the
missing CERNB Tx-side fault-alarm entry.

### 19. 25G12 `OPT_POWER_CH1`..`CH12` Channel-Number Order (needs schematic review)

Firmware's channel numbering runs opposite to the datasheet's Rx0..Rx11 address order (CH1→datasheet's
Rx11, CH12→Rx00), while the 25G4 table runs forward (CH1→Rx1). Every individual address is itself
correctly sized/paged — nothing is misread — so this may be an intentional physical-fiber-numbering
convention rather than a bug.

**Action:** Confirm against the board schematic/pinout whether "channel 1" as displayed by `ff_optpow` is
meant to match the physical fiber labeled 1; fix the YAML ordering if not.
