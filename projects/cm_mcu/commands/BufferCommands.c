/*
 * BufferCommands.c
 *
 *  Created on: Jan 14, 2021
 *      Author: fatimayousuf
 */

#include <time.h>
#include "BufferCommands.h"

// This command takes 1 arg, the data to be written to the buffer
BaseType_t errbuff_in(int argc, char **argv, char *m)
{
  int copied = 0;

  uint32_t data;
  data = strtoul(argv[1], NULL, 16);
  errbuffer_put(data, 0);
  copied +=
      snprintf(m + copied, SCRATCH_SIZE - copied, "Data written to EEPROM buffer: %lx\r\n", data);

  return pdFALSE;
}
#define EBUFFOUT_MAX_ENTRIES 64
// must exceed the longest errbuffer_get_messagestr() output: ~65-char header
// ("Temp High (TM4C FPGA FF DCDC)" + 16-char date time + uptime + count) + 20-char suffix
#define EBUFFOUT_MIN_REMAINING 100
// Apply a time reference to entries at most this many minutes after it (45 d). Every reference
// is written with the uptime anchored to the RTC, so the minutes after it are RTC-based; the
// limit stays inside the 16-bit minute field's 45.5 d wrap, beyond which dates are ambiguous.
#define EBUFFOUT_REF_MAX_MIN (45U * 1440U)
static void errbuff_abs_time(char *m, size_t s, uint32_t seconds)
{
  struct tm t;
  RTCSecondsToTm(seconds, &t);
  snprintf(m, s, "%04d-%02d-%02d %02d:%02d", t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, t.tm_hour,
           t.tm_min);
}
BaseType_t errbuff_out(int argc, char **argv, char *m)
{
  int copied = 0;

  uint32_t num = strtoul(argv[1], NULL, 10);
  if (num > EBUFFOUT_MAX_ENTRIES) {
    copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Please enter a number 64 or less \r\n");
    return pdFALSE;
  }
  // read the whole ring, oldest first, so a time reference older than the window is found
  uint32_t cap = errbuffer_capacity();
  if (cap > EBUFFOUT_MAX_ENTRIES)
    cap = EBUFFOUT_MAX_ENTRIES;
  if (num > cap)
    num = cap;
  uint32_t arr[EBUFFOUT_MAX_ENTRIES];
  uint32_t(*arrptr)[EBUFFOUT_MAX_ENTRIES] = &arr;
  errbuffer_get(cap, arrptr);
  const uint32_t first = cap - num; // first entry printed

  static uint32_t i = 0; // entries of the window already printed
  if (i == 0) {
    uint32_t now_s;
    if (RTCGetLocalSeconds(&now_s)) {
      char now[20];
      errbuff_abs_time(now, sizeof(now), now_s);
      copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Current time: %s\r\n", now);
    }
    else {
      copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Current time: RTC not set\r\n");
    }
    // same computation as the entry timestamps in errbuffer_put()
    uint16_t up = UptimeSeconds() / 60;
    copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Uptime:       %02u %02u:%02u\r\n",
                       up / 1440, up / 60 % 24, up % 60);
    // column headings, laid out like the entry lines in errbuffer_get_messagestr()
    copied += snprintf(m + copied, SCRATCH_SIZE - copied, " %-16s  %-8s \t %s %s", "Date/time",
                       "Uptime", "Cnt", "Message");
  }
  // time reference state, rebuilt from the oldest entry on every call
  bool have_ref = false;
  uint32_t ref_s = 0;
  uint16_t ref_min = 0;
  uint32_t consumed = 0; // continuations that belong to a time reference
  for (uint32_t j = 0; j < cap; ++j) {
    uint32_t word = (*arrptr)[j];
    uint16_t errcode = EBUF_ERRCODE(word);
    bool skip = false;
    if (consumed > 0) {
      --consumed;
      skip = true;
    }
    else if (errcode == EBUF_RESTART) {
      have_ref = false; // never across a reboot
    }
    else if (errcode == EBUF_TIME_REF && j + 2 < cap) {
      uint32_t s = EBUF_DATA(word);
      uint32_t b = 1;
      for (; b <= 2 && EBUF_ERRCODE((*arrptr)[j + b]) == EBUF_CONTINUATION; ++b)
        s = (s << 8) | EBUF_DATA((*arrptr)[j + b]);
      if (b == 3) { // complete record; an interleaved one is ignored
        have_ref = true;
        ref_s = EBUF_TIME_REF_EPOCH + s * 60U;
        ref_min = EBUF_ENTRY_TIMESTAMP(word);
        consumed = 2;
      }
    }
    if (j < first + i || skip)
      continue;
    // if this is a continuation and it's not the first entry we see
    if (errcode == EBUF_CONTINUATION && j != first) {
      uint16_t errdata = EBUF_DATA(word);
      copied += snprintf(m + copied, SCRATCH_SIZE - copied, " 0x%02x", errdata);
    }
    else {
      char when[20];
      const char *whenp = NULL;
      uint16_t dmin = (uint16_t)(EBUF_ENTRY_TIMESTAMP(word) - ref_min);
      // the reference line itself has dmin == 0
      if (have_ref && word != 0 && word != 0xFFFFFFFFU && dmin <= EBUFFOUT_REF_MAX_MIN) {
        errbuff_abs_time(when, sizeof(when), ref_s + dmin * 60U);
        whenp = when;
      }
      copied += errbuffer_get_messagestr(word, whenp, m + copied, SCRATCH_SIZE - copied);
    }
    i = j - first + 1;
    if ((SCRATCH_SIZE - copied) < EBUFFOUT_MIN_REMAINING && (i < num)) { // buffer almost full
      return pdTRUE;
    }
  }
  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "\r\n");
  i = 0;
  return pdFALSE;
}

// Takes no arguments
BaseType_t errbuff_info(int argc, char **argv, char *m)
{
  int copied = 0;
  uint32_t cap, minaddr, maxaddr, head;
  uint16_t last, counter, n_continue;

  cap = errbuffer_capacity();
  minaddr = errbuffer_minaddr();
  maxaddr = errbuffer_maxaddr();
  head = errbuffer_head();
  last = errbuffer_last();
  counter = errbuffer_counter();
  n_continue = errbuffer_continue();

  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Capacity:        %ld words\r\n", cap);
  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Min address:     0x%08lx\r\n", minaddr);
  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Max address:     0x%08lx\r\n", maxaddr);
  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Head address:    0x%08lx\r\n", head);
  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Last entry:      0x%08x\r\n", last);
  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Message counter: %d\r\n", counter);
  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Continue codes:  %d\r\n", n_continue);

  return pdFALSE;
}

// Takes no arguments
BaseType_t errbuff_reset(int argc, char **argv, char *m)
{
  errbuffer_reset();
  return pdFALSE;
}
