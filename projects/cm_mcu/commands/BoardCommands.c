/*
 * BoardCommands.c
 *
 *  Created on: Jan 18, 2021
 *      Author: fatimayousuf
 */
#include <time.h>
#include <stdint.h>
#include <stdbool.h>

#include <stdlib.h>
#include "FireflyUtils.h"
#include "commands/parameters.h"
#include "common/utils.h"
#include "driverlib/gpio.h" // IWYU pragma: keep
#include "BoardCommands.h"
#include "common/pinsel.h"
#include "inc/hw_hibernate.h"
#include "Tasks.h"
#include "Semaphore.h"

// This command takes no arguments
BaseType_t restart_mcu(int argc, char **argv, char *m)
{
  // interrupts off keeps PowerSupplyTask from turning supplies back on mid-shutdown
  taskDISABLE_INTERRUPTS();
  disable_ps_failsafe();
  // polled write to the CLI UART; Print() would take a mutex and re-enable interrupts
  UARTPrint(ZQ_UART, "Restarting MCU\r\n");
  while (MAP_UARTBusy(ZQ_UART))
    ;
  ROM_SysCtlReset(); // This function does not return
  __builtin_unreachable();
  return pdFALSE;
}

// Takes 3 arguments
BaseType_t set_board_id(int argc, char **argv, char *m)
{
  int copied = 0;

  uint64_t pass, addr, data;
  pass = strtoul(argv[1], NULL, 16);
  addr = strtoul(argv[2], NULL, 16);
  data = strtoul(argv[3], NULL, 16);
  uint64_t block = EEPROMBlockFromAddr(addr);
  if (block != 1) {
    copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Please input address in Block 1\r\n");
    return pdFALSE;
  }

  if (pass != 0x12345678) {
    copied += snprintf(m + copied, SCRATCH_SIZE - copied,
                       "Wrong password. Type eeprom_info to get password.");
  } // data not printing correctly?
  else {
    uint64_t unlock = EPRMMessage((uint64_t)EPRM_UNLOCK_BLOCK, block, pass);
    xQueueSendToBack(xEPRMQueue_in, &unlock, portMAX_DELAY);

    uint64_t message = EPRMMessage((uint64_t)EPRM_WRITE_SINGLE, addr, data);
    xQueueSendToBack(xEPRMQueue_in, &message, portMAX_DELAY);

    uint64_t lock = EPRMMessage((uint64_t)EPRM_LOCK_BLOCK, block << 32, 0);
    xQueueSendToBack(xEPRMQueue_in, &lock, portMAX_DELAY);

    if (addr == ADDR_FF) {
      ff_USER_mask = data;
    }
  }

  return pdFALSE;
}

// one-time use, has one function and takes 0 arguments
BaseType_t set_board_id_password(int argc, char **argv, char *m)
{
  int copied = 0;

  uint64_t message = EPRMMessage((uint64_t)EPRM_PASS_SET, 0, PASS);
  xQueueSendToBack(xEPRMQueue_in, &message, portMAX_DELAY);

  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Block locked\r\n");

  return pdFALSE;
}

BaseType_t board_id_info(int argc, char **argv, char *m)
{
  int copied = 0;

  uint32_t id;
  uint32_t rev;
  get_board_info(&rev, &id);

  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Board number: %lu\r\n", id);
  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Revision: %lu\r\n", rev);
  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Firefly USER config: %lx\r\n", ff_USER_mask);
  copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Firefly PRESENT config: %lx\r\n", ff_PRESENT_mask);

  uint32_t ps = read_eeprom_single(EEPROM_ID_PS_IGNORE_MASK);
  // copied += // this is here to remind you to update `copied` if you add more lines
  snprintf(m + copied, SCRATCH_SIZE - copied, "PS ignore mask: %lx\r\n", ps);

  return pdFALSE;
}

// set the board ID, revision, firefly USER mask and power supply ignore mask
BaseType_t set_mcu_id(int argc, char **argv, char *m)
{
  uint32_t board_id, rev, ps_mask, data;
  char *c;
  board_id = strtoul(argv[1], &c, 10);
  // make sure board_id is sensible and strtoul worked
  if (*c != '\0' || c == argv[1] || board_id == 0 || board_id > 0xFFFFU) {
    snprintf(m, SCRATCH_SIZE, "Invalid board ID %s\r\n", argv[1]);
    return pdFALSE;
  }

  rev = strtoul(argv[2], &c, 10);
  // make sure rev is sensible and strtoul worked
  if (*c != '\0' || c == argv[2] || rev == 0 || rev > 3) { // only rev 1-3 supported
    snprintf(m, SCRATCH_SIZE, "Invalid revision %s\r\n", argv[2]);
    return pdFALSE;
  }
  // we assume the ff_USER_mask and ps_mask are in hex and that the conversion is ok here
  ff_USER_mask = strtoul(argv[3], NULL, 16);
  ps_mask = strtoul(argv[4], NULL, 16);
  snprintf(m, SCRATCH_SIZE, "Registering board_id %lx revision %lx, USER ff mask %lx and PS ignore mask %lx \r\n", board_id, rev, ff_USER_mask, ps_mask);

  data = (board_id << 16) + rev;
  uint64_t block = EEPROMBlockFromAddr(ADDR_ID);

  uint64_t unlock = EPRMMessage((uint64_t)EPRM_UNLOCK_BLOCK, block, PASS);
  xQueueSendToBack(xEPRMQueue_in, &unlock, portMAX_DELAY);

  uint64_t message = EPRMMessage((uint64_t)EPRM_WRITE_SINGLE, ADDR_ID, data);
  xQueueSendToBack(xEPRMQueue_in, &message, portMAX_DELAY);

  data = ff_USER_mask;

  message = EPRMMessage((uint64_t)EPRM_WRITE_SINGLE, ADDR_FF, data);
  xQueueSendToBack(xEPRMQueue_in, &message, portMAX_DELAY);

  data = ps_mask;

  message = EPRMMessage((uint64_t)EPRM_WRITE_SINGLE, ADDR_PS, data);
  xQueueSendToBack(xEPRMQueue_in, &message, portMAX_DELAY);

  uint64_t lock = EPRMMessage((uint64_t)EPRM_LOCK_BLOCK, block << 32, 0);
  xQueueSendToBack(xEPRMQueue_in, &lock, portMAX_DELAY);

  return pdFALSE;
}

BaseType_t jtag_sm_ctl(int argc, char **argv, char *m)
{
  int copied = 0;
  if (argc == 2) {
    if (strncmp(argv[1], "on", 2) == 0) {
      copied += snprintf(m + copied, SCRATCH_SIZE - copied, "JTAG from SM enabled\r\n");
      write_gpio_pin(JTAG_FROM_SM, 1);
    }
    else if (strncmp(argv[1], "off", 3) == 0) {
      copied += snprintf(m + copied, SCRATCH_SIZE - copied, "JTAG from SM disabled\r\n");
      write_gpio_pin(JTAG_FROM_SM, 0);
    }
    else {
      copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Usage: %s on/off (got %s)\r\n", argv[0], argv[1]);
    }
  }
  else if (argc == 3) {
    BaseType_t pin = -1;
    if (strncmp(argv[1], "f1", 2) == 0) {
      pin = _F1_JTAG_BYPASS;
    }
    else if (strncmp(argv[1], "f2", 2) == 0) {
      pin = _F2_JTAG_BYPASS;
    }
    else {
      copied += snprintf(m + copied, SCRATCH_SIZE - copied, "%s: did not understand argument %s\r\n",
                         argv[0], argv[1]);
      return pdFALSE;
    }
    BaseType_t val = 1;
    if (strncmp(argv[2], "on", 2) == 0) {
      val = 1;
    }
    else if (strncmp(argv[2], "off", 3) == 0) {
      val = 0;
    }
    write_gpio_pin(pin, val);
  }
  else { // all other cases
    copied += snprintf(m + copied, SCRATCH_SIZE - copied, "JTAG from SM: %d\r\n", read_gpio_pin(JTAG_FROM_SM));
    copied += snprintf(m + copied, SCRATCH_SIZE - copied, "F1 BYPASS*: %d\r\n", read_gpio_pin(_F1_JTAG_BYPASS));
    copied += snprintf(m + copied, SCRATCH_SIZE - copied, "F2 BYPASS*: %d\r\n", read_gpio_pin(_F2_JTAG_BYPASS));
  }
  return pdFALSE;
}
BaseType_t time_ctl(int argc, char **argv, char *m)
{
  int copied = 0;
  if (argc == 4) {
    if (strncmp(argv[1], "set", 3) == 0) {
      // we don't have access to sscanf, let alone strptime, since it requires _sbrk ...
      // convert HH:MM:SS into three strings
      char *p = argv[2];
      char *pp[3] = {"\0", "\0", "\0"};
      pp[0] = p;
      int i = 1;
      while (*p != '\0') {
        if (*p == ':') {
          pp[i++] = p + 1;
          *p = '\0';
          if (i >= 3)
            break; // overflow, don't let it go past the end of pp
        }
        ++p;
      }
      BaseType_t hour, min, sec;
      hour = atoi(pp[0]);
      min = atoi(pp[1]);
      sec = atoi(pp[2]);
      // now convert MM/DD/YY into three strings
      p = argv[3];
      pp[0] = p;
      i = 1;
      while (*p != '\0') {
        if (*p == '/') {
          pp[i++] = p + 1;
          *p = '\0';
          if (i >= 3)
            break; // overflow, don't let it go past the end of pp
        }
        ++p;
      }

      BaseType_t month, year, day;

      month = atoi(pp[0]);
      day = atoi(pp[1]);
      year = atoi(pp[2]);
      struct tm t = {0};
      // no real checking of the values; just normalize it to the right range
      t.tm_hour = hour % 24;                              // 0-23
      t.tm_min = min % 60;                                // 0-59
      t.tm_sec = sec % 60;                                //
      t.tm_year = year >= 100 ? year - 1900 : year + 100; // years since 1900
      t.tm_mday = (day - 1) % 31 + 1;                     // 1-31
      t.tm_mon = (month - 1) % 12;                        // month goes from 0-11

      copied += snprintf(m + copied, SCRATCH_SIZE - copied, "New time: %02d:%02d:%02d %02d/%02d/%d\r\n",
                         t.tm_hour, t.tm_min, t.tm_sec, t.tm_mon + 1, t.tm_mday, t.tm_year + 1900);
      uint32_t secs = RTCTmToSeconds(&t);
      bool small = RTCChangeIsSmall(secs);
      RTCAnchorUptime(secs); // before the set, so the uptime does not jump
      ROM_HibernateCalendarSet(&t);
      if (!small)
        errbuffer_time_ref(secs);
    }
    else {
      copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Usage: %s set HH:MM:SS MM/DD/YYYY\r\n", argv[0]);
    }
  }
  else { // all other cases
    uint32_t ui32Date = HWREG(HIB_CAL1);
    if (!(ui32Date & HIB_CAL1_VALID)) {
      copied += snprintf(m + copied, SCRATCH_SIZE - copied, "%s: RTC state invalid\r\n", argv[0]);
    }
    else {
      struct tm now;
      ROM_HibernateCalendarGet(&now);
      copied += snprintf(m + copied, SCRATCH_SIZE - copied, "Time now: %02d:%02d:%02d %02d/%02d/%d\r\n",
                         now.tm_hour, now.tm_min, now.tm_sec, now.tm_mon + 1, now.tm_mday, now.tm_year + 1900);
    }
  }
  return pdFALSE;
}

BaseType_t gpio_ctl(int argc, char **argv, char *m)
{
  int port = -1;
  int pin = -1;
  // should either have three or four arguments
  if (!(argc == 3 || argc == 4)) {
    snprintf(m, SCRATCH_SIZE, "%s: usage: %s (set|get) <name of pin> <val>\r\n", argv[0], argv[0]);
    return pdFALSE;
  }
  /// X-Macro start
  // find the corresponding pins and ports
#define X(NAME, PPIN, PPORT, LOCALPIN, INPUT)        \
  if (strncmp(#NAME, argv[2], strlen(#NAME)) == 0) { \
    port = GPIO_PORT##PPORT##_BASE;                  \
    pin = GPIO_PIN_##LOCALPIN;                       \
  }
#include "common/gpio_pins_rev2.def"
  // X-Macro end
  // ensure we found a match
  if (pin == -1 || port == -1) {
    snprintf(m, SCRATCH_SIZE, "%s: couldn't find pin %s\r\n", argv[0], argv[2]);
    return pdFALSE;
  }
  if (argc == 4) {
    if (strncmp(argv[1], "set", 3) == 0) {
      // Check GPIOPinWrite docs for why this is so weird
      int pinval = atoi(argv[3]);
      if (pinval == 1)
        pinval = pin;
      else if (pinval != 0) {
        snprintf(m, SCRATCH_SIZE, "%s: value %s not understood\r\n", argv[0], argv[3]);
        return pdFALSE;
      }
      MAP_GPIOPinWrite(port, pin, pinval);
      snprintf(m, SCRATCH_SIZE, "%s: set %s to %s\r\n", argv[0], argv[2], argv[3]);
      return pdFALSE;
    }
    else {
      snprintf(m, SCRATCH_SIZE, "%s: command %s not understood\r\n", argv[0], argv[1]);
      return pdFALSE;
    }
  }
  else if (argc == 3) {
    if (strncmp(argv[1], "get", 3) == 0) {
      // see comments on the "set" command above
      uint32_t val = MAP_GPIOPinRead(port, pin);
      if (val == pin)
        val = 1;
      else
        val = 0;

      snprintf(m, SCRATCH_SIZE, "%s: pin %s reads %lu\r\n", argv[0], argv[2], val);
      return pdFALSE;
    }
    else {
      snprintf(m, SCRATCH_SIZE, "%s: command %s not understood\r\n", argv[0], argv[1]);
      return pdFALSE;
    }
  }
  m[0] = '\0';
  return pdFALSE;
}

// interface to 3.8 V
// interface: v38 on|off 1|2
BaseType_t v38_ctl(int argc, char **argv, char *m)
{
  // argument handling
  int copied = 0;
  bool turnOn = true;
  if (strncmp(argv[1], "off", 3) == 0)
    turnOn = false;
  BaseType_t whichFF = atoi(argv[2]);
  if (whichFF < 1 || whichFF > 2) {
    snprintf(m, SCRATCH_SIZE, "%s: should be 1 or 2 for F1/F2 (got %s)\r\n", argv[0], argv[2]);
    return pdFALSE;
  }
  UBaseType_t ffmask[2] = {0, 0};
  ffmask[whichFF - 1] = 0xe;
  int ret = enable_3v8(ffmask, !turnOn);
  if (ret != 0) {
    copied += snprintf(m + copied, SCRATCH_SIZE - copied, "enable 3v8 failed with %d\r\n", ret);
    if (ret == SEM_ACCESS_ERROR)
      snprintf(m + copied, SCRATCH_SIZE - copied, "please release semaphore \r\n");
    return pdFALSE;
  }
  snprintf(m + copied, SCRATCH_SIZE - copied, "%s: 3V8 turned %s for F%ld\r\n", argv[0],
           turnOn == true ? "on" : "off", whichFF);
  return pdFALSE;
}
