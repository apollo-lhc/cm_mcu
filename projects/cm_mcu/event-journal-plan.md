# Error log: absolute-time references (minimal plan)

Status: implemented, bench test pending. Goal: let the existing error log's uptime-minute timestamps be
mapped to absolute (RTC local) time. No change to the record format, EEPROM
layout, ProgCom protocol, or host tools.

## Idea

The error log stores, per entry, uptime in minutes since boot. Add one entry type
that records "at this uptime minute, the RTC read T". Within a boot, any entry's
absolute time is then

```text
abs = T_ref + (entry_minutes - ref_minutes) * 60
```

accurate to about ±1 minute (the entry timestamp resolution). Never apply a
reference across an `EBUF_RESTART`. Entries before the first reference of a boot
are reported as uptime only, never as a guessed date.

## Encoding

- New code `EBUF_TIME_REF` = 22 (codes 1–21 are in use; the field holds 0–31),
  plus its string in `ebuf_errstrings[]`.
- Payload: 24-bit local minutes since `EBUF_TIME_REF_EPOCH` (2026-01-01 00:00,
  good to 2057), MSB first: the `EBUF_TIME_REF` entry's 8-bit data plus two
  `EBUF_CONTINUATION` entries — the pattern `EBUF_ASSERT` uses for the PC. Minutes,
  not seconds: entry timestamps are minutes, so seconds bought nothing. A time
  before the epoch logs no reference.
- Three entries per reference, out of the 64-entry ring (blocks 2–5). The first
  version used 32-bit seconds in four entries; those records misdecode under this
  format, so clear the log on bench boards that ran it.

## Writers

`errbuffer_time_ref(seconds)` (`utils.c`, next to the other continuation wrappers)
logs the three entries. Task context only (blocks on the EEPROM gatekeeper). The RTC
read is `RTCGetLocalSeconds()` (`LocalTasks.c`): false unless `HIB_CAL1_VALID` is set
and `ROM_HibernateCalendarGet()` succeeds. Called:

1. after the RTC is set over ProgCom (`MCU_Reg.c`), directly from ProgComTask. A
   reference is 6 gatekeeper writes, so `xEPRMQueue_in` is 12 deep (was 5); ProgCom
   waits only if other tasks have the queue nearly full at that moment;
2. after the CLI `time set` (`BoardCommands.c`, `ROM_HibernateCalendarSet()`);

   both set paths skip the reference if the RTC was valid and within 60 s of the new
   value (`RTCChangeIsSmall()`): at minute resolution it adds nothing. On a bench
   board, time references took 40 of the 64 ring words, mostly back-to-back
   duplicates (boot reference followed by a host set in the same minute);
3. once at boot in `InitTask`, after `EBUF_RESTART` is logged, if the RTC is valid.

The MCU does not write periodic references from its own RTC: that would only re-state
the RTC's own error. Absolute time, and drift correction, come from the host setting
the RTC over ProgCom. A clock correction is just a new reference; old entries are
not rewritten.

## Decoder

CLI `errorlog N` reads the whole ring (so a reference older than the last N
entries is still found), walks oldest to newest, tracks the latest reference since
the last `EBUF_RESTART`, and prints the last N entries. The uptime column is kept;
` [YYYY-MM-DD HH:MM]` is appended when a reference applies, including on the
reference line itself (its two continuations are not printed raw). The 24-bit
value is reassembled from the continuations as `errbuffer_find_prev_fatal()` does
for the assert PC.

## Pitfalls to handle

- **Repeat collapsing: not an issue.** `errbuffer_put()`'s new-code branch sets
  `ebuf->last` for continuations too, so after a reference `last` is
  `EBUF_CONTINUATION` and a second reference is never folded into the first. No
  exemption needed.
- **Interleaving.** `errbuffer_put()` has no lock, so another task's entry can land
  inside the four-entry record (as with `errbuffer_temp_high()`). The decoder
  ignores a reference not followed by three continuations.
- **Uptime wrap.** The minute field is 16 bits (wraps at ~45.5 days) and
  `tick * portTICK_PERIOD_MS` overflows 32 bits at ~49.7 days, which resets the
  minute to 0 (not a mod-65536 wrap). The decoder takes the difference modulo 65536
  and applies the reference only if it is ≤ 45 days (`EBUFFOUT_REF_MAX_MIN`), just
  inside the 16-bit wrap, and entries after the tick overflow stay uptime-only until the
  next reference. Fixing the timestamp itself is out of scope.
- **Ring wrap.** A busy boot can push its reference out of the 64-entry ring;
  older entries then fall back to uptime only. The next host RTC set bounds the
  loss only if it moves the RTC by 60 s or more; otherwise it is skipped, and
  entries stay uptime-only until the next reboot or a larger correction.
- **RTC across reset.** The RTC keeps running across an MCU reset but not a power
  cycle. After a reset the boot reference is valid immediately; after a power
  cycle `HIB_CAL1_VALID` is clear, no boot reference is written, and that boot's
  entries stay uptime-only until the host sets the time.

## Size

Roughly 70–90 lines of firmware: the code and string, the helpers (including a
tm→seconds inverse of `RTCSetLocalSeconds()`), four call sites, and the decoder in
`errorlog`.
