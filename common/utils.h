/*
 * util.h
 *
 *  Created on: May 9, 2019
 *      Author: wittich
 */

#ifndef COMMON_UTILS_H_
#define COMMON_UTILS_H_

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <sys/_types.h>

#include <math.h>   // IWYU pragma: keep (for fmaxf, fmax, fmaxl)
#include <stdlib.h> // IWYU pragma: keep (for abs, labs, llabs, fabs, fabsf)

// write, read or toggle GPIO pin by name
void write_gpio_pin(int pin, uint8_t value);
uint8_t read_gpio_pin(int pin);
uint8_t toggle_gpio_pin(int pin);

void setupActiveLowPins(void);

// EEPROM
#define EEPROM_ID_SN_ADDR        0x40
#define EEPROM_ID_FF_ADDR        (EEPROM_ID_SN_ADDR + 4) // 0x44
#define EEPROM_ID_PS_IGNORE_MASK (EEPROM_ID_FF_ADDR + 4) // 0x48

void write_eeprom(uint32_t data, uint32_t addr);
void write_eeprom_if_diff(uint32_t data, uint32_t addr);
// Non-blocking write_eeprom_if_diff(): returns false, and queues nothing, if the
// gatekeeper queue is full. For callers that must never stall (ProgCom).
bool write_eeprom_if_diff_try(uint32_t data, uint32_t addr);
uint32_t read_eeprom_single(uint32_t addr);
uint64_t read_eeprom_multi(uint32_t addr);

// EEPROM buffer
#define EBUF_MINBLK 2
#define EBUF_MAXBLK 5

#define ERRDATA_OFFSET 8 // Number of bits reserved for error data
#define ERRCODE_OFFSET 5 // Number of bits reserved for error codes
#define COUNTER_OFFSET \
  (16 - ERRDATA_OFFSET - ERRCODE_OFFSET) // Number of bits reserved for message counter

#define ERRDATA_MASK ((1 << (ERRDATA_OFFSET)) - 1)
#define ERRCODE_MASK ((1 << (ERRDATA_OFFSET + ERRCODE_OFFSET)) - 1 - ERRDATA_MASK)
#define COUNTER_MASK \
  ((1 << (ERRDATA_OFFSET + ERRCODE_OFFSET + COUNTER_OFFSET)) - 1 - ERRDATA_MASK - ERRCODE_MASK)

// Number of repeated entries that initiates a hardware counter update (re-write entry)
#define EBUF_COUNTER_UPDATE 19

// error codes without data; the fatal ones are also the PREV_FATAL_NAME list in
// sm_cm_config/data/PL_MEM_CM_rev{2,3}.yml
#define EBUF_RESTART        1
#define EBUF_RESET_BUFFER   2
#define EBUF_POWER_OFF      3
#define EBUF_POWER_OFF_TEMP 4
#define EBUF_POWER_ON       5
#define EBUF_TEMP_NORMAL    6
#define EBUF_HARDFAULT      7
#define EBUF_ASSERT         8
#define EBUF_STACKOVERFLOW  9
#define EBUF_VOLT_NORMAL    10

// error codes with data
#define EBUF_WITH_DATA         11 // value used to determine which codes have data
#define EBUF_CONTINUATION      11
#define EBUF_PWR_FAILURE       12
#define EBUF_TEMP_HIGH         13
#define EBUF_MARK              14
#define EBUF_I2C               15
#define EBUF_PWR_FAILURE_CLR   16
#define EBUF_VOLT_HIGH         17
#define EBUF_CLKINIT_FAILURE   18
#define EBUF_PS_OFF_TIMEOUT    19
#define EBUF_POWER_CONFIG_FAIL 20
#define EBUF_MALLOC_FAIL       21
#define EBUF_TIME_REF          22          // minutes since EBUF_TIME_REF_EPOCH: bits 23:16 here, 2 continuations follow
#define EBUF_TIME_REF_EPOCH    1767225600U // 2026-01-01 00:00:00 local, in seconds since 1970

// Restart Reasons, values of reset cause (RESC) register,
// at 0x5c offset in TM4C1290NCPDT
#define EBUF_RESTART_WDOG (SYSCTL_CAUSE_WDOG1 | SYSCTL_CAUSE_WDOG0)
#define EBUF_RESTART_SW   SYSCTL_CAUSE_SW
#define EBUF_RESTART_POR  SYSCTL_CAUSE_POR
#define EBUF_RESTART_EXT  SYSCTL_CAUSE_EXT

// macros for decoding error data
#define EBUF_ENTRY(w)   (0xFFFF & (w))
#define EBUF_ERRCODE(w) (((EBUF_ENTRY(w) & ERRCODE_MASK) >> ERRDATA_OFFSET))
#define EBUF_DATA(w)    (EBUF_ENTRY(w) & ERRDATA_MASK)
#define EBUF_COUNTER(w) (EBUF_ENTRY(w) >> (16 - COUNTER_OFFSET))

#define EBUF_ENTRY_TIMESTAMP(w)       (0xFFFF & ((w) >> 16))           // time in minutes
#define EBUF_ENTRY_TIMESTAMP_DAYS(w)  (EBUF_ENTRY_TIMESTAMP(w) / 1440) // 1440 minutes/day
#define EBUF_ENTRY_TIMESTAMP_HOURS(w) (EBUF_ENTRY_TIMESTAMP(w) / 60 % 24)
#define EBUF_ENTRY_TIMESTAMP_MINS(w)  (EBUF_ENTRY_TIMESTAMP(w) % 60) // minutes in the hour

void errbuffer_init(uint8_t minblk, uint8_t maxblk);
void errbuffer_reset(void);
void errbuffer_put(uint16_t errcode, uint16_t errdata);
void errbuffer_get(const uint32_t num, uint32_t (*arrptr)[num]);

// this version bypasses the gatekeeper task and should only be used in ISR only
void errbuffer_put_raw(uint16_t errcode, uint16_t errdata);

uint32_t errbuffer_capacity(void);
uint32_t errbuffer_minaddr(void);
uint32_t errbuffer_maxaddr(void);
uint32_t errbuffer_head(void);
uint16_t errbuffer_last(void);
// newest fatal entry (assert, hard fault, stack overflow, malloc failure) logged during the
// previous boot, found by errbuffer_init(); 0 if none. For an assert, also its PC.
uint16_t errbuffer_prev_fatal(void);
uint32_t errbuffer_prev_assert_pc(void);
uint16_t errbuffer_counter(void);
uint16_t errbuffer_continue(void);

uint32_t errbuffer_entry(uint16_t errcode, uint16_t errdata);

// Clamp an accumulated snprintf length to the buffer size. snprintf returns the
// length it WOULD have written, so on truncation the running total exceeds the
// buffer and the next append gets a pointer past the end with a size_t size that
// has wrapped. Clamping to s leaves a remaining size of 0, which snprintf handles
// by writing nothing, and m + s is a valid one-past-end pointer.
int clamp_copied(int copied, size_t s);

// put the error string into the provided buffer and return
// the number of chars copied into the buffer. when, if not NULL, is printed in the
// first column (e.g. "YYYY-MM-DD HH:MM"), before the uptime.
int errbuffer_get_messagestr(const uint32_t word, const char *when, char *m, size_t s);

// specific error functions
void errbuffer_temp_high(uint8_t tm4c, uint8_t fpga, uint8_t ffly, uint8_t dcdc);
void errbuffer_volt_high(uint8_t genfpga, uint8_t fpga1, uint8_t fpga2);
void errbuffer_power_fail(uint16_t failmask);
void errbuffer_power_fail_clear(void);
void errbuffer_time_ref(uint32_t seconds); // EBUF_TIME_REF: local seconds since 1970, logged in minutes

// timers used for FreeRTOS accounting
void stopwatch_reset(void);
uint32_t stopwatch_getticks(void);

// freertos tick compare including rollover
bool checkStale(unsigned oldTime, unsigned newTime);

// increment a 16-bit diagnostic counter, saturating at UINT16_MAX instead of wrapping
static inline void sat_inc16(volatile uint16_t *counter)
{
  if (*counter != UINT16_MAX)
    ++*counter;
}

// print with "%s%d.%02d", sign, whole, fraction -- see utils.c
void float_to_ints(float val, const char **sign, int *whole, int *fraction);
// this will suffer from the double evaluation bug
// #define MAX(a,b) (a)>(b)?(a):(b)
// instead use these functions and a _generic macro
// this is overkill, but I'm parking it here because I never remember this exists.
inline int max(int const x, int const y)
{
  return y > x ? y : x;
}

inline unsigned maxu(unsigned const x, unsigned const y)
{
  return y > x ? y : x;
}

inline long maxl(long const x, long const y)
{
  return y > x ? y : x;
}

inline unsigned long maxul(unsigned long const x, unsigned long const y)
{
  return y > x ? y : x;
}

inline long long maxll(long long const x, long long const y)
{
  return y > x ? y : x;
}

inline unsigned long long maxull(unsigned long long const x, unsigned long long const y)
{
  return y > x ? y : x;
}

// clang-format off
#define MAX(X, Y) (_Generic((X) + (Y),   \
    int:                max,             \
    unsigned:           maxu,            \
    long:               maxl,            \
    unsigned long:      maxul,           \
    long long:          maxll,           \
    unsigned long long: maxull,          \
    float:              fmaxf,           \
    double:             fmax,            \
    long double:        fmaxl)((X), (Y)))
// clang-format on

/* this does not work with -pedantic, it is a gcc extension
#define MAX(a, b)                                                              \
   ({                                                                           \
     __typeof__(a) _a = (a);                                                    \
     __typeof__(b) _b = (b);                                                    \
     _a > _b ? _a : _b;                                                         \
  })
*/
// clang-format screws up the formatting of this.
// clang-format off
#define ABS(n)           \
  (_Generic((n),         \
  signed char: abs,      \
        short: abs,      \
          int: abs,      \
         long: labs,     \
    long long: llabs,    \
        float: fabsf,    \
       double: fabs)(n))
// clang-format on

// busy-loop delays from Tivaware ROM. SysCtlDelay is 3 clock cycles per loop.
// The caller needs configCPU_CLOCK_HZ (FreeRTOSConfig.h) and driverlib/rom.h.
// Use where FreeRTOS delays are not available (interrupts off, fault handlers).
// round the us number with this arithmetic.
#define DELAY_US(us) \
  ROM_SysCtlDelay((((us) * configCPU_CLOCK_HZ) + 1500000UL) / 3000000UL)
// same for ms; DELAY_US overflows 32 bits above ~100 us. Safe up to ~100 s.
#define DELAY_MS(ms) \
  ROM_SysCtlDelay((((ms) * (configCPU_CLOCK_HZ / 1000UL)) + 1UL) / 3UL)

#endif /* COMMON_UTILS_H_ */
