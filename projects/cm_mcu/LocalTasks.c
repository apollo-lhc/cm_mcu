/*
 * LocalTasks.c
 *
 *  Created on: Apr 23, 2020
 *      Author: wittich
 *
 *  Implementation files for various utilities for tasks
 *
 *  DUE TO LIMITATIONS OF MACOS this file is called LocalTasks.c not Tasks.c, as there is a FreeRTOS
 *  file called tasks.c and MacOS default file system can't tell these apart.
 */
#include <stdbool.h>
#include <stdint.h>
#include <string.h> // memset, memcpy
#include <time.h>   // struct tm

#include "FireflyUtils.h"
#include "MonitorTaskI2C.h"
#include "driverlib/hibernate.h"
#include "inc/hw_types.h"
#include "inc/hw_hibernate.h"

#include "Tasks.h"
#include "MonitorTask.h"
#include "InterruptHandlers.h"
#include "Semaphore.h"

#include "common/pinsel.h"
#include "common/smbus_units.h"
#include "common/smbus_helper.h"
#include "I2CCommunication.h"
#include "common/log.h"
#include "common/power_ctl.h"
#include "common/utils.h"

#if defined(REV2)
// -------------------------------------------------
//
// REV 2
//
// -------------------------------------------------
const struct dev_moni2c_addr_t ff_moni2c_addrs[NFIREFLIES] = {
    {"F1_1  12 Tx", FF_I2CMUX_1_ADDR, 0, 0x50}, //
    {"F1_1  12 Rx", FF_I2CMUX_1_ADDR, 1, 0x54}, //
    {"F1_2  12 Tx", FF_I2CMUX_1_ADDR, 3, 0x50}, //
    {"F1_2  12 Rx", FF_I2CMUX_1_ADDR, 4, 0x54}, //
    {"F1_3  12 Tx", FF_I2CMUX_2_ADDR, 3, 0x50}, //
    {"F1_3  12 Rx", FF_I2CMUX_2_ADDR, 4, 0x54}, //
    {"F1_4 4 XCVR", FF_I2CMUX_1_ADDR, 2, 0x50}, //
    {"F1_5 4 XCVR", FF_I2CMUX_2_ADDR, 0, 0x50}, //
    {"F1_6 4 XCVR", FF_I2CMUX_2_ADDR, 1, 0x50}, //
    {"F1_7 4 XCVR", FF_I2CMUX_2_ADDR, 2, 0x50}, //
    {"F2_1  12 Tx", FF_I2CMUX_1_ADDR, 0, 0x50}, //
    {"F2_1  12 Rx", FF_I2CMUX_1_ADDR, 1, 0x54}, //
    {"F2_2  12 Tx", FF_I2CMUX_1_ADDR, 3, 0x50}, //
    {"F2_2  12 Rx", FF_I2CMUX_1_ADDR, 4, 0x54}, //
    {"F2_3  12 Tx", FF_I2CMUX_2_ADDR, 3, 0x50}, //
    {"F2_3  12 Rx", FF_I2CMUX_2_ADDR, 4, 0x54}, //
    {"F2_4 4 XCVR", FF_I2CMUX_1_ADDR, 2, 0x50}, //
    {"F2_5 4 XCVR", FF_I2CMUX_2_ADDR, 0, 0x50}, //
    {"F2_6 4 XCVR", FF_I2CMUX_2_ADDR, 1, 0x50}, //
    {"F2_7 4 XCVR", FF_I2CMUX_2_ADDR, 2, 0x50}, //

};
const struct dev_moni2c_addr_t ff_moni2c_addrs_f1[NFIREFLIES_F1] = {
    {"F1_1  12 Tx", FF_I2CMUX_1_ADDR, 0, 0x50}, //
    {"F1_1  12 Rx", FF_I2CMUX_1_ADDR, 1, 0x54}, //
    {"F1_2  12 Tx", FF_I2CMUX_1_ADDR, 3, 0x50}, //
    {"F1_2  12 Rx", FF_I2CMUX_1_ADDR, 4, 0x54}, //
    {"F1_3  12 Tx", FF_I2CMUX_2_ADDR, 3, 0x50}, //
    {"F1_3  12 Rx", FF_I2CMUX_2_ADDR, 4, 0x54}, //
    {"F1_4 4 XCVR", FF_I2CMUX_1_ADDR, 2, 0x50}, //
    {"F1_5 4 XCVR", FF_I2CMUX_2_ADDR, 0, 0x50}, //
    {"F1_6 4 XCVR", FF_I2CMUX_2_ADDR, 1, 0x50}, //
    {"F1_7 4 XCVR", FF_I2CMUX_2_ADDR, 2, 0x50}, //
};
const struct dev_moni2c_addr_t ff_moni2c_addrs_f2[NFIREFLIES_F2] = {
    {"F2_1  12 Tx", FF_I2CMUX_1_ADDR, 0, 0x50}, //
    {"F2_1  12 Rx", FF_I2CMUX_1_ADDR, 1, 0x54}, //
    {"F2_2  12 Tx", FF_I2CMUX_1_ADDR, 3, 0x50}, //
    {"F2_2  12 Rx", FF_I2CMUX_1_ADDR, 4, 0x54}, //
    {"F2_3  12 Tx", FF_I2CMUX_2_ADDR, 3, 0x50}, //
    {"F2_3  12 Rx", FF_I2CMUX_2_ADDR, 4, 0x54}, //
    {"F2_4 4 XCVR", FF_I2CMUX_1_ADDR, 2, 0x50}, //
    {"F2_5 4 XCVR", FF_I2CMUX_2_ADDR, 0, 0x50}, //
    {"F2_6 4 XCVR", FF_I2CMUX_2_ADDR, 1, 0x50}, //
    {"F2_7 4 XCVR", FF_I2CMUX_2_ADDR, 2, 0x50}, //

};
#elif defined(REV3)
// -------------------------------------------------
//
// REV 3
//
// -------------------------------------------------
const struct dev_moni2c_addr_t ff_moni2c_addrs[NFIREFLIES] = {
    {"F1_1  12 Tx", FF_I2CMUX_1_ADDR, 0, 0x50}, //
    {"F1_1  12 Rx", FF_I2CMUX_1_ADDR, 1, 0x54}, //
    {"F1_2  12 Tx", FF_I2CMUX_1_ADDR, 3, 0x50}, //
    {"F1_2  12 Rx", FF_I2CMUX_1_ADDR, 4, 0x54}, //
    {"F1_3  12 Tx", FF_I2CMUX_2_ADDR, 0, 0x50}, //
    {"F1_3  12 Rx", FF_I2CMUX_2_ADDR, 1, 0x54}, //
    {"F1_4  12 Tx", FF_I2CMUX_2_ADDR, 3, 0x50}, //
    {"F1_4  12 Rx", FF_I2CMUX_2_ADDR, 4, 0x54}, //
    {"F1_5 4 XCVR", FF_I2CMUX_1_ADDR, 2, 0x50}, //
    {"F1_6 4 XCVR", FF_I2CMUX_2_ADDR, 2, 0x50}, //
    {"F2_1  12 Tx", FF_I2CMUX_1_ADDR, 0, 0x50}, //
    {"F2_1  12 Rx", FF_I2CMUX_1_ADDR, 1, 0x54}, //
    {"F2_2  12 Tx", FF_I2CMUX_1_ADDR, 3, 0x50}, //
    {"F2_2  12 Rx", FF_I2CMUX_1_ADDR, 4, 0x54}, //
    {"F2_3  12 Tx", FF_I2CMUX_2_ADDR, 0, 0x50}, //
    {"F2_3  12 Rx", FF_I2CMUX_2_ADDR, 1, 0x54}, //
    {"F2_4  12 Tx", FF_I2CMUX_2_ADDR, 3, 0x50}, //
    {"F2_4  12 Rx", FF_I2CMUX_2_ADDR, 4, 0x54}, //
    {"F2_5 4 XCVR", FF_I2CMUX_1_ADDR, 2, 0x50}, //
    {"F2_6 4 XCVR", FF_I2CMUX_2_ADDR, 2, 0x50}, //

};
const struct dev_moni2c_addr_t ff_moni2c_addrs_f1[NFIREFLIES_F1] = {
    {"F1_1  12 Tx", FF_I2CMUX_1_ADDR, 0, 0x50}, //
    {"F1_1  12 Rx", FF_I2CMUX_1_ADDR, 1, 0x54}, //
    {"F1_2  12 Tx", FF_I2CMUX_1_ADDR, 3, 0x50}, //
    {"F1_2  12 Rx", FF_I2CMUX_1_ADDR, 4, 0x54}, //
    {"F1_3  12 Tx", FF_I2CMUX_2_ADDR, 0, 0x50}, //
    {"F1_3  12 Rx", FF_I2CMUX_2_ADDR, 1, 0x54}, //
    {"F1_4  12 Tx", FF_I2CMUX_2_ADDR, 3, 0x50}, //
    {"F1_4  12 Rx", FF_I2CMUX_2_ADDR, 4, 0x54}, //
    {"F1_5 4 XCVR", FF_I2CMUX_1_ADDR, 2, 0x50}, //
    {"F1_6 4 XCVR", FF_I2CMUX_2_ADDR, 2, 0x50}, //
};
const struct dev_moni2c_addr_t ff_moni2c_addrs_f2[NFIREFLIES_F2] = {
    {"F2_1  12 Tx", FF_I2CMUX_1_ADDR, 0, 0x50}, //
    {"F2_1  12 Rx", FF_I2CMUX_1_ADDR, 1, 0x54}, //
    {"F2_2  12 Tx", FF_I2CMUX_1_ADDR, 3, 0x50}, //
    {"F2_2  12 Rx", FF_I2CMUX_1_ADDR, 4, 0x54}, //
    {"F2_3  12 Tx", FF_I2CMUX_2_ADDR, 0, 0x50}, //
    {"F2_3  12 Rx", FF_I2CMUX_2_ADDR, 1, 0x54}, //
    {"F2_4  12 Tx", FF_I2CMUX_2_ADDR, 3, 0x50}, //
    {"F2_4  12 Rx", FF_I2CMUX_2_ADDR, 4, 0x54}, //
    {"F2_5 4 XCVR", FF_I2CMUX_1_ADDR, 2, 0x50}, //
    {"F2_6 4 XCVR", FF_I2CMUX_2_ADDR, 2, 0x50}, //

};

#else
#error "Define Revision!"
#endif

// Clock arguments for monitoring task

struct clk_program_t clkprog_args[] = {
    {"", ""}, //
    {"", ""}, //
    {"", ""}, //
    {"", ""}, //
    {"", ""}, //
};

#ifdef REV2

const struct dev_moni2c_addr_t clk_moni2c_addrs[NDEVICES_CLK] = {
    {"r0a", 0x70, 0, 0x77, 0x45D},  // CLK R0A : Si5341-REVD with #regs = 378 (read at 0x1F7D in EEPROM) if change, addr 0x45D will have to change
    {"r0b", 0x70, 1, 0x6b, 0x264E}, // CLK R0B : Si5395-REVA #regs = 587 (read at 0x3F7D in EEPROM) if change, addr 0x264E will have to change
    {"r1a", 0x70, 2, 0x6b, 0x464E}, // CLK R1A : Si5395-REVA #regs = 587 (read at 0x5F7D in EEPROM) if change, addr 0x464E will have to change
    {"r1b", 0x70, 3, 0x6b, 0x664E}, // CLK R1B : Si5395-REVA #regs = 584 (read at 0x7F7D in EEPROM) if change, addr 0x664E will have to change
    {"r1c", 0x70, 4, 0x6b, 0x864E}, // CLK R1C : Si5395-REVA #regs = 587 (read at 0x9F7D in EEPROM) if change, addr 0x864E will have to change
};
#elif defined(REV3)
const struct dev_moni2c_addr_t clk_moni2c_addrs[NDEVICES_CLK] = {
    {"r0a", 0x70, 0, 0x6b, 0x064E}, // CLK R0A : Si5395-REVA #regs = 587 (read at 0x1F7D in EEPROM) if change, addr 0x064E will have to change
    {"r0b", 0x70, 1, 0x6b, 0x264E}, // CLK R0B : Si5395-REVA #regs = 587 (read at 0x3F7D in EEPROM) if change, addr 0x264E will have to change
    {"r1a", 0x70, 2, 0x6b, 0x464E}, // CLK R1A : Si5395-REVA #regs = 587 (read at 0x5F7D in EEPROM) if change, addr 0x464E will have to change
    {"r1b", 0x70, 3, 0x6b, 0x664E}, // CLK R1B : Si5395-REVA #regs = 584 (read at 0x7F7D in EEPROM) if change, addr 0x664E will have to change
    {"r1c", 0x70, 4, 0x6b, 0x864E}, // CLK R1C : Si5395-REVA #regs = 587 (read at 0x9F7D in EEPROM) if change, addr 0x864E will have to change
};

#endif // REV2

#define FPGA_MON_NDEVICES_PER_FPGA  2
#define FPGA_MON_NFPGA              2
#define FPGA_MON_NDEVICES           8
#define FPGA_MON_NCOMMANDS          1
#define FPGA_MON_NVALUES_PER_DEVICE 1
#define FPGA_MON_NVALUES            (FPGA_MON_NCOMMANDS * FPGA_MON_NDEVICES * FPGA_MON_NVALUES_PER_DEVICE)

#define LOG_FACILITY LOG_SERVICE

// FPGA arguments for monitoring task
// Note: the I2C address for SL0 is 0x32 and the PMBUS address for SL0 is 0x36.
// See UG580 table 3-20 and nearby (v1.10.1)
// Other SLRs are only accessible if explicitly programmed.
const struct dev_i2c_addr_t fpga_addrs[] = {
    {"F1_0", 0x70, 3, 0x36}, // F1 X0Y0
    {"F1_1", 0x70, 3, 0x34}, // F1 X0Y1
    {"F1_2", 0x70, 3, 0x47}, // F1 X1Y0
    {"F1_3", 0x70, 3, 0x45}, // F1 X1Y1
    {"F2_0", 0x70, 1, 0x36}, // F2 X0Y0
    {"F2_1", 0x70, 1, 0x34}, // F2 X0Y1
    {"F2_2", 0x70, 1, 0x47}, // F2 X1Y0
    {"F2_3", 0x70, 1, 0x45}, // F2 X1Y1
};
#define F1F2_NDEVICES 8

const struct dev_i2c_addr_t fpga_addrs_f1only[] = {
    {"F1_0", 0x70, 3, 0x36}, // F1 X0Y0
    {"F1_1", 0x70, 3, 0x34}, // F1 X0Y1
    {"F1_2", 0x70, 3, 0x47}, // F1 X1Y0
    {"F1_3", 0x70, 3, 0x45}, // F1 X1Y1
};
#define F1_NDEVICES 4

const struct dev_i2c_addr_t fpga_addrs_f2only[] = {
    {"F2_0", 0x70, 1, 0x36}, // F2 X0Y0
    {"F2_1", 0x70, 1, 0x34}, // F2 X0Y1
    {"F2_2", 0x70, 1, 0x47}, // F2 X1Y0
    {"F2_3", 0x70, 1, 0x45}, // F2 X1Y1
};
#define F2_NDEVICES 4

const struct pm_command_t pm_command_fpga[] = {
    {0x8d, 2, "READ_TEMPERATURE_1", "C",
     PM_LINEAR11},
};

// only one of these might be valid
float pm_fpga[FPGA_MON_NVALUES] = {0};

struct MonitorTaskArgs_t fpga_args = {
    .name = "XIMON",
    .devices = fpga_addrs,
    .n_devices = F1F2_NDEVICES,
    .commands = pm_command_fpga,
    .n_commands =
        FPGA_MON_NCOMMANDS,
    .pm_values = pm_fpga,
    .n_values =
        FPGA_MON_NVALUES,
    .n_pages = 1,
    .smbus = &g_sMaster5,
    .smbus_status = &eStatus5,
    .xSem = NULL,
    .ignoreNACK = true,
    .requirePower = true,
    .stack_size = 4096U,
};
#if defined(REV2) || defined(REV3)
// Power supply arguments for Monitoring task
// Supply Address | Voltages  | Priority
// ---------------+-----------|-----------
//       0x40     | 3.3 & 1.8 |     2
//       0x44     | F1VCCINT  |     1
//       0x43     | F1VCCINT  |     1
//       0x46     | F2VCCINT  |     1
//       0x45     | F2VCCINT  |     1

const struct dev_i2c_addr_t pm_addrs_dcdc[N_PM_ADDRS_DCDC] = {
    {"3V3/1V8", 0x70, 0, 0x40},   // Dual supply 1.8 / 3.3 V
    {"F1VCCINT1", 0x70, 1, 0x44}, // first vccint, F1
    {"F1VCCINT2", 0x70, 2, 0x43}, // second vccint, F1
    {"F2VCCINT1", 0x70, 3, 0x44}, // first vccint, F2
    {"F2VCCINT2", 0x70, 4, 0x43}, // second vccint, F2
    {"F1AVTT/CC", 0x70, 5, 0x40}, // AVCC/AVTT for F1
    {"F2AVTT/CC", 0x70, 6, 0x40}, // AVCC/AVTT for F2
};

#else
#error "Define Revision!"
#endif // REV

// this function is run once in the dcdc monitoring task
const struct pm_command_t extra_cmds[N_EXTRA_CMDS] = {
    {0x0, 1, "PAGE", "", PM_STATUS},
    {0x1, 1, "OPERATION", "", PM_STATUS},
    {0x33, 2, "FREQUENCY_SWITCH", "Hz", PM_LINEAR11},
    {0xEA, 32, "SNAPSHOP", "", PM_STATUS},
    {0xF3, 1, "SNAPSHOP_CONTROL", "", PM_STATUS},
    {0x28, 2, "VOUT_DROOP", "", PM_LINEAR11},
    {0xD5, 1, "MULTIPHASE_RAMP_GAIN", "", PM_STATUS},
    {0x21, 2, "VOUT_COMMAND", "V", PM_LINEAR16U},
};

// Does the snapshot transactions; assumes i2c1_sem is already held.
// Returns early (false) on the first failed transaction. Returns true only if
// the page select, control write and block read all succeeded and the block
// was a full 32 bytes. A short block is logged and returns false. No other I2C
// call may sit between the control write and the block read: the block read
// does no mux select.
static bool snapdump_locked(const struct dev_i2c_addr_t *add, uint8_t page, uint8_t snapshot[32])
{
  // page register
  int r = apollo_pmbus_rw(&g_sMaster1, &eStatus1, false, add, &extra_cmds[0], &page);
  if (r) {
    log_error(LOG_SERVICE, "page w fail, dev 0x%x (%s)\r\n", add->dev_addr, add->name);
    return false;
  }
  lga80d_settle(); // the LGA80D needs time after PAGE before the next command

  // actual command -- snapshot control copy NVRAM for reading
  uint8_t cmd = 0x1;
  r = apollo_pmbus_rw(&g_sMaster1, &eStatus1, false, add, &extra_cmds[4], &cmd);
  if (r) {
    log_error(LOG_SERVICE, "ctrl w fail, dev 0x%x (%s)\r\n", add->dev_addr, add->name);
    return false;
  }
  // The device needs time to copy NVRAM into the snapshot register after the
  // SNAPSHOT_CONTROL write. The old polling code provided ~20ms of implicit
  // delay via vTaskDelay(10ms) per poll. Without an explicit wait here the
  // device returns a zero-length block read (DATA_SIZE_ERROR).
  // 20 ms delay here caused regular failures, 2x that seems to be enough.
  vTaskDelay(pdMS_TO_TICKS(40));
  // actual command -- read snapshot (variable-length SMBus block read, via the
  // notification handshake)
  r = apollo_i2c_ctl_block_r(1, add->dev_addr, extra_cmds[3].command, &snapshot[0]);
  if (r != SMBUS_OK) {
    log_error(LOG_SERVICE, "block %d\r\n", r);
    return false;
  }
  // the driver accepts any block length 1-32; i2c1_sem is held, so the received
  // count of this transfer cannot be disturbed
  bool ok = (SMBusRxPacketSizeGet(&g_sMaster1) == 32);
  if (!ok) {
    log_error(LOG_SERVICE, "short snapshot, dev 0x%x (%s)\r\n", add->dev_addr, add->name);
  }
  return ok;
}

// Returns true if the snapshot in snapshot[] is a complete, valid read. On any
// failure snapshot[] is zeroed.
bool snapdump(const struct dev_i2c_addr_t *add, uint8_t page, uint8_t snapshot[32])
{
  // zero out snapshot buffer, in case of early return on error
  memset(snapshot, 0, 32);

  // grab the semaphore to ensure unique access to I2C controller
  if (acquireI2CSemaphore(i2c1_sem) == pdFAIL) {
    log_warn(LOG_SERVICE, "could not get semaphore in time\r\n");
    return false;
  }

  bool ok = snapdump_locked(add, page, snapshot);
  if (!ok) {
    memset(snapshot, 0, 32); // a short read has already written part of the buffer
  }

  // always release the semaphore, including on the helper's error paths
  if (xSemaphoreGetMutexHolder(i2c1_sem) == xTaskGetCurrentTaskHandle()) {
    xSemaphoreGive(i2c1_sem);
  }
  return ok;
}

// Sends the SNAPSHOT erase (SNAPSHOT_CONTROL = 3) to one page of an LGA80D.
// Returns true if both writes were ACKed. That does not prove the erase: the
// device ignores it while its output is on.
bool snapreset(const struct dev_i2c_addr_t *add, uint8_t page)
{
  if (acquireI2CSemaphore(i2c1_sem) == pdFAIL) {
    log_warn(LOG_SERVICE, "could not get semaphore in time\r\n");
    return false;
  }

  bool ok = false;
  int r = apollo_pmbus_rw(&g_sMaster1, &eStatus1, false, add, &extra_cmds[0], &page);
  if (r) {
    log_error(LOG_SERVICE, "page w fail, dev 0x%x (%s)\r\n", add->dev_addr, add->name);
  }
  else {
    lga80d_settle(); // the LGA80D needs time after PAGE before the next command
    uint8_t cmd = 0x3;
    r = apollo_pmbus_rw(&g_sMaster1, &eStatus1, false, add, &extra_cmds[4], &cmd);
    if (r) {
      log_error(LOG_SERVICE, "error reset %s\r\n", add->name);
    }
    else {
      ok = true;
    }
  }

  if (xSemaphoreGetMutexHolder(i2c1_sem) == xTaskGetCurrentTaskHandle()) {
    xSemaphoreGive(i2c1_sem);
  }
  return ok;
}

// ADC channel that monitors the same rail as each LGA80D device/page (order of pm_addrs_dcdc);
// its target value in ADCMonitorTask.c is the nominal for the VOUT_COMMAND check in LGA80D_init.
static const char *const vout_adc_names[NSUPPLIES_PS][2] = {
    {"VCC_1V8", "VCC_3V3"},     // 3V3/1V8
    {"F1_VCCINT", "F1_VCCINT"}, // F1VCCINT1
    {"F1_VCCINT", "F1_VCCINT"}, // F1VCCINT2
    {"F2_VCCINT", "F2_VCCINT"}, // F2VCCINT1
    {"F2_VCCINT", "F2_VCCINT"}, // F2VCCINT2
    {"F1_AVTT", "F1_AVCC"},     // F1AVTT/CC
    {"F2_AVTT", "F2_AVCC"},     // F2AVTT/CC
};

// how long to wait for the power-goods of one priority level to drop after its enables go low
#define PS_OFF_TIMEOUT_MS 100

// Initialization function for the LGA80D. These settings need to be written
// while the supply outputs are OFF. We expect that to be true on every path
// that gets here: every reset except a core-only VECTRESET tri-states the
// GPIOs, and the pull-downs on the enables hold them low through the boot
// loader window, and PowerSupplyTask only calls this from POWER_CONFIG, after
// POWER_OFF. Turning the enables off and checking the power-goods below makes
// that explicit; a "still hi (EN=0)" error means the assumption is broken
// (reset type changed, or a stuck PG), and the function returns false before
// any write.
// After the writes, the VOUT setpoints and the init writes are read back.
// Returns false on any PAGE/write/read failure, VOUT off nominal or readback
// mismatch, so that the power-up is blocked.
// Power-goods in the PS ignore mask are not waited on or checked.
bool LGA80D_init(void)
{
  log_info(LOG_SERVICE, "%s\r\n", __func__);
  bool abort = false;
  uint16_t ignore_mask = getPSWaitIgnoreMask();

  // turn off the enables, highest priority first like disable_ps(), and check
  // that the power-goods of each level drop.
  // In theory they should already be off before we call this function.
  for (int prio = PS_NUM_PRIORITIES; prio > 0; --prio) {
    for (int e = 0; e < N_PS_ENABLES; ++e) {
      if (enables[e].priority == prio) {
        write_gpio_pin(enables[e].pin_number, 0x0);
      }
    }
    for (TickType_t t = 0;; ++t) {
      bool timeout = (t >= pdMS_TO_TICKS(PS_OFF_TIMEOUT_MS));
      bool any_high = false;
      for (int o = 0; o < N_PS_OKS; ++o) {
        if (oks[o].priority == prio && (ignore_mask & (1U << o)) == 0 &&
            read_gpio_pin(oks[o].pin_number) == 1) {
          any_high = true;
          if (timeout) {
            log_error(LOG_SERVICE, "%s still hi (EN=0)\r\n", oks[o].name);
            abort = true; // we didn't power down in time
          }
        }
      }
      if (!any_high || timeout) {
        break;
      }
      vTaskDelay(1);
    }
  }
  // exit if any of the power-goods are still high, to avoid writing to a live supply
  if (abort) {
    return false;
  }

  // grab the semaphore to ensure unique access to I2C controller
  // otherwise, block its operations indefinitely until it's available
  acquireI2CSemaphoreBlock(i2c1_sem);

  abort = false; // it's already false right now, but make it explicit.
  // set up the switching frequency
  uint16_t freqlin11 = float_to_linear11(457.14f);
  uint16_t drooplin11 = float_to_linear11(0.0700f);
  // we do the same for all devices except the 0th one, which is the 1.8/3.3V device
  // The LGA80D needs time between commands to the same device, so the loops run over commands: each
  // command goes to all the devices, then settle once before the next one. That also spaces the PAGE
  // writes from the commands before and after them.
  uint8_t val = 0x7U; // multiphase_ramp_gain, by suggestion of Artesian
  const struct {
    const struct pm_command_t *cmd;
    uint8_t *value;
  } init_cmds[] = {
      {&extra_cmds[2], (uint8_t *)&freqlin11},  // frequency switch
      {&extra_cmds[5], (uint8_t *)&drooplin11}, // vout_droop
      {&extra_cmds[6], &val},                   // multiphase_ramp_gain
  };
  for (uint8_t page = 0; page < 2; ++page) {
    // the PAGE write includes device 0 for the VOUT readback below
    uint8_t page_ok = 0; // bit per device that ACKed the PAGE write
    for (int dev = 0; dev < NSUPPLIES_PS; dev += 1) {
      // page register
      uint8_t pg = page; // apollo_pmbus_rw wants a writable buffer
      int r = apollo_pmbus_rw(&g_sMaster1, &eStatus1, false,
                              pm_addrs_dcdc + dev, &extra_cmds[0], &pg);
      if (r) {
        log_debug(LOG_SERVICE, "dev = %d, page = %d, r= %d\r\n", dev,
                  page, r);
        log_error(LOG_SERVICE, "%s p%d: %s write failed\r\n", pm_addrs_dcdc[dev].name, page,
                  extra_cmds[0].name);
        abort = true;
      }
      else {
        page_ok |= 1U << dev;
      }
    }
    lga80d_settle();
    for (size_t c = 0; c < sizeof(init_cmds) / sizeof(init_cmds[0]); ++c) {
      for (int dev = 1; dev < NSUPPLIES_PS; dev += 1) {
        // skip devices whose PAGE write failed; the writes would go to the wrong page
        if (!(page_ok & (1U << dev))) {
          continue;
        }
        int r = apollo_pmbus_rw(&g_sMaster1, &eStatus1, false,
                                pm_addrs_dcdc + dev, init_cmds[c].cmd, init_cmds[c].value);
        if (r) {
          abort = true;
          log_error(LOG_SERVICE, "%s p%d: %s write failed\r\n", pm_addrs_dcdc[dev].name, page,
                    init_cmds[c].cmd->name);
        }
      }
      lga80d_settle(); // after the last write this also spaces it from the reads below
    }

    // read back the VOUT setpoints (issue #300), skipping devices whose PAGE write failed.
    // VOUT_COMMAND is LINEAR16U with the exponent fixed at -13 (LGA80D TRN, ZL8802 datasheet).
    for (int dev = 0; dev < NSUPPLIES_PS; dev += 1) {
      if (!(page_ok & (1U << dev))) {
        continue;
      }
      uint16_t vcmd;
      if (apollo_pmbus_rw(&g_sMaster1, &eStatus1, true, pm_addrs_dcdc + dev, &extra_cmds[7],
                          (uint8_t *)&vcmd)) {
        log_error(LOG_SERVICE, "%s p%d: %s read failed\r\n", pm_addrs_dcdc[dev].name, page,
                  extra_cmds[7].name);
        abort = true;
        continue;
      }
      float v = linear16u_to_float(vcmd);
      const char *sign;
      int whole, frac;
      float_to_ints(v, &sign, &whole, &frac);
      log_info(LOG_SERVICE, "%s p%d: VOUT %s%d.%02d V (0x%04x)\r\n",
               pm_addrs_dcdc[dev].name, page, sign, whole, frac, vcmd);
      int i = 0;
      while (i < ADC_CHANNEL_COUNT && strcmp(getADCname(i), vout_adc_names[dev][page]) != 0) {
        ++i;
      }
      configASSERT(i < ADC_CHANNEL_COUNT);
      float nom = getADCtargetValue(i);
      float diff = ABS(v - nom);
      if (diff > 0.01f * nom) {
        const char *nsign;
        int nwhole, nfrac;
        float_to_ints(nom, &nsign, &nwhole, &nfrac);
        log_warn(LOG_SERVICE, "%s p%d: VOUT off nominal %s%d.%02d V\r\n",
                 pm_addrs_dcdc[dev].name, page, nsign, nwhole, nfrac);
        abort = true; // don't continue power-on sequence
      }
    }
    lga80d_settle();

    // read back the init writes and warn on a mismatch. The raw words are compared: the device
    // returns the stored encoding unchanged (checked on F1VCCINT1 and F2VCCINT2)
    for (size_t c = 0; c < sizeof(init_cmds) / sizeof(init_cmds[0]); ++c) {
      const struct pm_command_t *cmd = init_cmds[c].cmd;
      uint16_t wr = 0;
      memcpy(&wr, init_cmds[c].value, cmd->size);
      for (int dev = 1; dev < NSUPPLIES_PS; dev += 1) {
        if (!(page_ok & (1U << dev))) {
          continue;
        }
        uint16_t rd = 0;
        if (apollo_pmbus_rw(&g_sMaster1, &eStatus1, true, pm_addrs_dcdc + dev, cmd, (uint8_t *)&rd)) {
          log_error(LOG_SERVICE, "%s p%d: %s read failed\r\n", pm_addrs_dcdc[dev].name, page, cmd->name);
          abort = true;
          continue;
        }
        if (rd != wr) {
          log_warn(LOG_SERVICE, "%s p%d: %s rd 0x%x wr 0x%x\r\n", pm_addrs_dcdc[dev].name, page,
                   cmd->name, rd, wr);
          abort = true; // don't continue power-on sequence
        }
      }
      lga80d_settle(); // the last one also spaces the reads from the next page's PAGE writes
    }
  }

  // if we have a semaphore, give it
  if (xSemaphoreGetMutexHolder(i2c1_sem) == xTaskGetCurrentTaskHandle()) {
    xSemaphoreGive(i2c1_sem);
  }
  if (abort) {
    return false;
  }
  return true;
}

// if you change the length of this array, you also need to change
// NCOMMANDS_PS in MonitorTask.h
const struct pm_command_t pm_command_dcdc[] = {
    {0x8d, 2, "READ_TEMPERATURE_1", "C", PM_LINEAR11},
    {0x8f, 2, "READ_TEMPERATURE_3", "C", PM_LINEAR11},
    {0x88, 2, "READ_VIN", "V", PM_LINEAR11},
    {0x8B, 2, "READ_VOUT", "V", PM_LINEAR16U},
    {0x8c, 2, "READ_IOUT", "A", PM_LINEAR11},
    {0x79, 2, "STATUS_WORD", "", PM_STATUS},
};
float dcdc_values[NSUPPLIES_PS * NPAGES_PS * NCOMMANDS_PS];

struct MonitorTaskArgs_t dcdc_args = {
    .name = "PSMON",
    .devices = pm_addrs_dcdc,
    .n_devices = NSUPPLIES_PS,
    .commands = pm_command_dcdc,
    .n_commands = NCOMMANDS_PS,
    .pm_values = dcdc_values,
    .n_values = NSUPPLIES_PS * NPAGES_PS * NCOMMANDS_PS,
    .n_pages = NPAGES_PS,
    .smbus = &g_sMaster1,
    .smbus_status = &eStatus1,
    .xSem = NULL,
    .ignoreNACK = false,
    .requirePower = false,
    .stack_size = 4096U,
};

static int fpga_f1 = -1;
static int fpga_f2 = -1;
int get_f1_index(void)
{
  return fpga_f1;
}
int get_f2_index(void)
{
  return fpga_f2;
}
void set_f1_index(int index)
{
  fpga_f1 = index;
  return;
}
void set_f2_index(int index)
{
  fpga_f2 = index;
  return;
}

void initFPGAMon(void)
{
  // check if we are to include both FPGAs or not
  bool f1_enable = isFPGAF1_PRESENT();
  bool f2_enable = isFPGAF2_PRESENT();
  write_gpio_pin(JTAG_FROM_SM, 1);
  write_gpio_pin(FPGA_CFG_FROM_FLASH, 0);
  write_gpio_pin(F1_FPGA_PROGRAM, 0);
#ifndef DEBUG // todo: just log this
  configASSERT(f1_enable || f2_enable);
#endif // DEBUG
  if (!f1_enable && f2_enable) {
    fpga_args.devices = fpga_addrs_f2only;
    fpga_args.n_devices = F2_NDEVICES;
    set_f2_index(0);
    write_gpio_pin(_F1_JTAG_BYPASS, 0);
    write_gpio_pin(_F2_JTAG_BYPASS, 1);
  }
  else if (!f2_enable && f1_enable) {
    fpga_args.devices = fpga_addrs_f1only;
    fpga_args.n_devices = F1_NDEVICES;
    set_f1_index(0);
    write_gpio_pin(_F1_JTAG_BYPASS, 1);
    write_gpio_pin(_F2_JTAG_BYPASS, 0);
  }
  else {
    set_f2_index(0);
    // previous FPGA has 4 SLR
    set_f1_index(4); // this should not be a magic number
    write_gpio_pin(_F1_JTAG_BYPASS, 1);
    write_gpio_pin(_F2_JTAG_BYPASS, 1);
  }
}

// initialize the real-time clock, which lives in the Hibernate Module in the TM4C1294NCPDT
extern uint32_t g_ui32SysClock;

void InitRTC(void)
{
  // Enable the RTC module
  ROM_SysCtlPeripheralEnable(SYSCTL_PERIPH_HIBERNATE);
  // wait for it to be ready
  while (!ROM_SysCtlPeripheralReady(SYSCTL_PERIPH_HIBERNATE)) {
  }
  // Enable the clocking. AFAIK the argument is not used
  ROM_HibernateEnableExpClk(g_ui32SysClock);
  // Set to use external crystal with 12 pF drive
  ROM_HibernateClockConfig(HIBERNATE_OSC_LOWDRIVE);
  // enable the RTC
  ROM_HibernateRTCEnable();
  // set the RTC to calendar mode
  ROM_HibernateCounterMode(HIBERNATE_COUNTER_24HR);
}

static bool is_leap_year(int year)
{
  return (year % 4 == 0 && year % 100 != 0) || year % 400 == 0;
}

static int RTCDaysInMonth(int year, int month)
{
  static const uint8_t days[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  return (month == 2 && is_leap_year(year)) ? 29 : days[month - 1];
}

void RTCSecondsToTm(uint32_t seconds, struct tm *t)
{
  memset(t, 0, sizeof(*t));
  uint32_t days = seconds / 86400U;
  uint32_t rem = seconds % 86400U;
  t->tm_hour = (int)(rem / 3600U);
  t->tm_min = (int)((rem / 60U) % 60U);
  t->tm_sec = (int)(rem % 60U);
  int year = 1970;
  while (days >= (is_leap_year(year) ? 366U : 365U)) {
    days -= is_leap_year(year) ? 366U : 365U;
    ++year;
  }
  int month = 1;
  while (days >= (uint32_t)RTCDaysInMonth(year, month)) {
    days -= (uint32_t)RTCDaysInMonth(year, month);
    ++month;
  }
  t->tm_year = year - 1900;
  t->tm_mon = month - 1;
  t->tm_mday = (int)days + 1;
}

// inverse of RTCSecondsToTm()
uint32_t RTCTmToSeconds(const struct tm *t)
{
  int year = t->tm_year + 1900;
  uint32_t days = 0;
  for (int y = 1970; y < year; ++y)
    days += is_leap_year(y) ? 366U : 365U;
  for (int m = 1; m < t->tm_mon + 1; ++m)
    days += (uint32_t)RTCDaysInMonth(year, m);
  days += (uint32_t)(t->tm_mday - 1);
  return days * 86400U + (uint32_t)(t->tm_hour * 3600 + t->tm_min * 60 + t->tm_sec);
}

// The calendar load is two register writes, so this and the CLI "time set"
// (not serialised) could leave one caller's time with the other's date.
void RTCSetLocalSeconds(uint32_t seconds)
{
  struct tm t;
  RTCSecondsToTm(seconds, &t);
  RTCAnchorUptime(seconds);
  ROM_HibernateCalendarSet(&t);
}

// inverse of RTCSetLocalSeconds(); false while the RTC is invalid (after a power cycle)
bool RTCGetLocalSeconds(uint32_t *seconds)
{
  struct tm now;
  if (!(HWREG(HIB_CAL1) & HIB_CAL1_VALID) || ROM_HibernateCalendarGet(&now) != 0)
    return false;
  *seconds = RTCTmToSeconds(&now);
  return true;
}

// true if the RTC is valid and within a minute of seconds: setting it then adds no error-log
// time reference, since references are logged in minutes
bool RTCChangeIsSmall(uint32_t seconds)
{
  uint32_t now;
  if (!RTCGetLocalSeconds(&now))
    return false;
  return (seconds > now ? seconds - now : now - seconds) < 60U;
}

// RTC seconds at boot; 0 until the RTC is valid. The tick runs off the PIOSC (+-4.5%), the
// RTC off the 32.768 kHz crystal, so the uptime switches to the RTC as soon as it can.
static uint32_t rtc_boot_s = 0;

// seconds since boot; safe from ISRs and the fault handler (no blocking, RTC validity checked)
uint32_t UptimeSeconds(void)
{
  uint32_t now;
  if (rtc_boot_s != 0 && RTCGetLocalSeconds(&now))
    return now - rtc_boot_s;
  return xTaskGetTickCountFromISR() * portTICK_PERIOD_MS / 1000U;
}

// Call with the RTC's value at boot, or with its new value just before it is set, so the
// uptime continues without a jump. An uptime read between this and the set is off by the
// correction.
void RTCAnchorUptime(uint32_t rtc_s)
{
  rtc_boot_s = rtc_s - UptimeSeconds();
}

int init_registers_clk(void)
{
  // initialize the external I2C registers for the clocks and for the optical devices.

  // =====================================================
  // CMv2 Schematic 4.03 I2C CLOCK CONTROL

  // 1a) U88 inputs vs. outputs (I2C address 0x20 on I2C channel #2)
  // The "/INT..." signals on P04 and P05 are inputs.
  // The unused signals on P06, P11, P16, and P17 should be inputs.
  // The remaining 10 signals are outputs.

  // grab the semaphore to ensure unique access to I2C controller
  // otherwise, block its operations indefinitely until it's available
  acquireI2CSemaphoreBlock(i2c2_sem);

  // # set I2C switch on channel 2 (U84, address 0x70) to port 6
  int status = apollo_i2c_ctl_w(2, 0x70, 1, 0x40);
  status += apollo_i2c_ctl_reg_w(2, 0x20, 1, 0x06, 1, 0x70); //  01110000 [P07..P00]
  status += apollo_i2c_ctl_reg_w(2, 0x20, 1, 0x07, 1, 0xc2); //  11000010 [P17..P10]

  // 1b) U88 default output values (I2C address 0x20 on I2C channel #2)
  // The outputs on P00, P01, P02, and P03 should default to "0".
  // This causes the muxes on sheet 2.08 to use clocks from synth R0A.
  // The outputs on P07 and P10 should default to "1".
  // This negates the active-lo "RESET" inputs on synths R0A and R0B.
  // The outputs on P12, P13, P14, and P15 should default to "0".
  // Selection of which input clock to use on synths R0A and R0B will be
  // defined in the configuration files for these chips. They will not be
  // switchable under program control.

  // # set I2C switch on channel 2 (U84, address 0x70) to port 6
  status += apollo_i2c_ctl_w(2, 0x70, 1, 0x40);
  status += apollo_i2c_ctl_reg_w(2, 0x20, 1, 0x02, 1, 0x80); //  10000000 [P07..P00]
  status += apollo_i2c_ctl_reg_w(2, 0x20, 1, 0x03, 1, 0x01); //  00000001 [P17..P10]

  // 2a) U83 inputs vs. outputs (I2C address 0x21 on I2C channel #2)
  // The "/INT..." signals on P04, P05, and P06 are inputs.
  // There ane no unused signals.
  // The remaining 13 signals are outputs.

  // # set I2C switch on channel 2 (U84, address 0x70) to port 7
  status += apollo_i2c_ctl_w(2, 0x70, 1, 0x80);
  status += apollo_i2c_ctl_reg_w(2, 0x21, 1, 0x06, 1, 0x70); //  01110000 [P07..P00]
  status += apollo_i2c_ctl_reg_w(2, 0x21, 1, 0x07, 1, 0x00); //  00000000 [P17..P10]

  // 2b) U88 default output values (I2C address 0x21 on I2C channel #2)
  // The outputs on P00, P01, P02, and P03 should default to "0".
  // This causes the muxes on sheet 2.08 to use clocks from synth R0A.
  // The outputs on P07, P10, and P11 should default to "1".
  // This negates the active-lo "RESET" inputs on synths R1A, R1B, and R1C.
  // The outputs on P12, P13, P14, P15, P16, and P17 should default to "0".
  // Selection of which input clock to use on synths R1A, R1B, and R1C
  // will be defined in the configuration files for these chips. They will
  // not be switchable under program control.

  // # set I2C switch on channel 2 (U84, address 0x70) to port 7
  status += apollo_i2c_ctl_w(2, 0x70, 1, 0x80);
  status += apollo_i2c_ctl_reg_w(2, 0x21, 1, 0x02, 1, 0x80); //  10000000 [P07..P00]
  status += apollo_i2c_ctl_reg_w(2, 0x21, 1, 0x03, 1, 0x03); //  00000011 [P17..P10]

  status += apollo_i2c_ctl_w(2, 0x70, 1, 0x0); // reset the mux

  // if we have a semaphore, give it
  if (xSemaphoreGetMutexHolder(i2c2_sem) == xTaskGetCurrentTaskHandle()) {
    xSemaphoreGive(i2c2_sem);
  }
  return status;
}

#ifdef REV2
int init_registers_ff(void)
{
  log_info(LOG_SERVICE, "%s\r\n", __func__);
  int result;
  // =====================================================
  // CMv2 Schematic 4.05 I2C FPGA#1 OPTICS

  // 3a) U15 inputs vs. outputs (I2C address 0x20 on I2C channel #4)
  // All signals are inputs.

  // grab the semaphore to ensure unique access to I2C controller
  // otherwise, block its operations indefinitely until it's available
  acquireI2CSemaphoreBlock(i2c4_sem);

  // # set first I2C switch on channel 4 (U14, address 0x70) to port 7
  result = apollo_i2c_ctl_w(4, 0x70, 1, 0x80);
  result += apollo_i2c_ctl_reg_w(4, 0x20, 1, 0x06, 1, 0xff); //  11111111 [P07..P00]
  result += apollo_i2c_ctl_reg_w(4, 0x20, 1, 0x07, 1, 0xff); //  11111111 [P17..P10]

  // clear first I2C switch on channel 4
  result += apollo_i2c_ctl_w(4, 0x70, 1, 0x0);

  // 3b) U15 default output values (I2C address 0x20 on I2C channel #4)
  // All signals are inputs so nothing needs to be done.

  // 4a) U18 inputs vs. outputs (I2C address 0x21 on I2C channel #4)
  // The "/F1_FF_RESET" signal on P10 is an output
  // The "EN_...3V8" signals on P11, P12, and P13 are outputs.
  // All other signals are inputs

  // # set second I2C switch on channel 4 (U17, address 0x71) to port 6
  result += apollo_i2c_ctl_w(4, 0x71, 1, 0x40);
  result += apollo_i2c_ctl_reg_w(4, 0x21, 1, 0x06, 1, 0xff); //  11111111 [P07..P00]
  result += apollo_i2c_ctl_reg_w(4, 0x21, 1, 0x07, 1, 0xf0); //  11110000 [P17..P10]

  // 4b) U18 default output values (I2C address 0x21 on I2C channel #4)
  // The output on P10 should default to "1".
  // This negates the active-lo "RESET" input on the FPGA#1 FireFlys
  // The outputs on P11, P12, and P13 should default to "0"
  // This disables the 3.8 volt power supplies on the three FireFly
  // 12-lane transmitter sites for FPGA#1.

  // # set second I2C switch on channel 4 (U17, address 0x71) to port 6
  result += apollo_i2c_ctl_w(4, 0x71, 1, 0x40);
  result += apollo_i2c_ctl_reg_w(4, 0x21, 1, 0x02, 1, 0x00); //  00000000 [P07..P00]
  result += apollo_i2c_ctl_reg_w(4, 0x21, 1, 0x03, 1, 0x01); //  00000001 [P17..P10]

  // clear 2nd I2C switch on channel 4
  result += apollo_i2c_ctl_w(4, 0x70, 1, 0x0);
  if (result) {
    log_error(LOG_SERVICE, "\tFailed to initialize FPGA#1 optics\r\n");
  }

  // if we have a semaphore, give it
  if (xSemaphoreGetMutexHolder(i2c4_sem) == xTaskGetCurrentTaskHandle()) {
    xSemaphoreGive(i2c4_sem);
  }

  // grab the semaphore to ensure unique access to I2C controller
  // otherwise, block its operations indefinitely until it's available
  acquireI2CSemaphoreBlock(i2c3_sem);
  int r1 = result;
  result = 0;
  // =====================================================
  // CMv2 Schematic 4.06 I2C FPGA#2 OPTICS

  // 5a) U10 inputs vs. outputs (I2C address 0x20 on I2C channel #3)
  // All signals are inputs.

  // # set first I2C switch on channel 3 (U9, address 0x70) to port 7
  result += apollo_i2c_ctl_w(3, 0x70, 1, 0x80);
  result += apollo_i2c_ctl_reg_w(3, 0x20, 1, 0x06, 1, 0xff); //  11111111 [P07..P00]
  result += apollo_i2c_ctl_reg_w(3, 0x20, 1, 0x07, 1, 0xff); //  11111111 [P17..P10]

  // clear first I2C switch on channel 3
  result += apollo_i2c_ctl_w(3, 0x70, 1, 0x0);

  // 5b) U10 default output values (I2C address 0x20 on I2C channel #3)
  // All signals are inputs so nothing needs to be done.

  // 6a) U12 inputs vs. outputs (I2C address 0x21 on I2C channel #3)
  // The "/F2_FF_RESET" signal on P10 is an output
  // The "EN_...3V8" signals on P11, P12, and P13 are outputs.
  // All other signals are inputs

  // # set second I2C switch on channel 3 (U11, address 0x71) to port 6
  result += apollo_i2c_ctl_w(3, 0x71, 1, 0x40);
  result += apollo_i2c_ctl_reg_w(3, 0x21, 1, 0x06, 1, 0xff); //  11111111 [P07..P00]
  result += apollo_i2c_ctl_reg_w(3, 0x21, 1, 0x07, 1, 0xf0); //  11110000 [P17..P10]

  // 6b) U12 default output values (I2C address 0x21 on I2C channel #3)
  // The output on P10 should default to "1".
  // This negates the active-lo "RESET" input on the FPGA#2 FireFlys
  // The outputs on P11, P12, and P13 should default to "0"
  // This disables the 3.8 volt power supplies on the three FireFly
  // 12-lane transmitter sites for FPGA#2.

  // # set second I2C switch on channel 3 (U11, address 0x71) to port 6
  result += apollo_i2c_ctl_w(3, 0x71, 1, 0x40);
  result += apollo_i2c_ctl_reg_w(3, 0x21, 1, 0x02, 1, 0x00); //  00000000 [P07..P00]
  result += apollo_i2c_ctl_reg_w(3, 0x21, 1, 0x03, 1, 0x01); //  00000001 [P17..P10]

  // clear 2nd I2C switch on channel 3
  result += apollo_i2c_ctl_w(3, 0x71, 1, 0x0);

  if (result) {
    log_error(LOG_SERVICE, "\tFailed to initialize FPGA#2 optics\r\n");
  }

  // if we have a semaphore, give it
  if (xSemaphoreGetMutexHolder(i2c3_sem) == xTaskGetCurrentTaskHandle()) {
    xSemaphoreGive(i2c3_sem);
  }
  return r1 + result;
}
#elif defined(REV3)
int init_registers_ff(void)
{
  log_info(LOG_SERVICE, "%s\r\n", __func__);
  int result;
  // =====================================================
  // CMv3 Schematic 4.05 I2C FPGA#1 OPTICS

  // 3a) U15 inputs vs. outputs (I2C address 0x20 on I2C channel #4)
  // All signals are inputs.

  // grab the semaphore to ensure unique access to I2C controller
  // otherwise, block its operations indefinitely until it's available
  acquireI2CSemaphoreBlock(i2c4_sem);

  // # set first I2C switch on channel 4 (U14, address 0x70) to port 7
  result = apollo_i2c_ctl_w(4, 0x70, 1, 0x80);
  result += apollo_i2c_ctl_reg_w(4, 0x20, 1, 0x06, 1, 0xff); //  11111111 [P07..P00]
  result += apollo_i2c_ctl_reg_w(4, 0x20, 1, 0x07, 1, 0xff); //  11111111 [P17..P10]

  // clear first I2C switch on channel 4
  result += apollo_i2c_ctl_w(4, 0x70, 1, 0x0);

  // 3b) U15 default output values (I2C address 0x20 on I2C channel #4)
  // All signals are inputs so nothing needs to be done.

  // 4a) U18 inputs vs. outputs (I2C address 0x21 on I2C channel #4)
  // The "/F1_FF_RESET" signal on P07 is an output
  // The "EN_...3V8" signals on P11, P12, and P13 are outputs.
  // All other signals are inputs

  // # set second I2C switch on channel 4 (U17, address 0x71) to port 6
  result += apollo_i2c_ctl_w(4, 0x71, 1, 0x40);
  result += apollo_i2c_ctl_reg_w(4, 0x21, 1, 0x06, 1, 0x7f); //  01111111 [P07..P00]
  result += apollo_i2c_ctl_reg_w(4, 0x21, 1, 0x07, 1, 0xf0); //  11110000 [P17..P10]

  // 4b) U17 default output values (I2C address 0x21 on I2C channel #4)
  // The output on P07 should default to "1".
  // This negates the active-lo "RESET" input on the FPGA#1 FireFlys
  // The outputs on P10, P11, P12, and P13 should default to "0"
  // This disables the 3.8 volt power supplies on the three FireFly
  // 12-lane transmitter sites for FPGA#1.

  // # set second I2C switch on channel 4 (U16, address 0x71) to port 6
  result += apollo_i2c_ctl_w(4, 0x71, 1, 0x40);
  result += apollo_i2c_ctl_reg_w(4, 0x21, 1, 0x02, 1, 0x80); //  10000000 [P07..P00]
  result += apollo_i2c_ctl_reg_w(4, 0x21, 1, 0x03, 1, 0x00); //  00000001 [P17..P10]

  // clear 2nd I2C switch on channel 4
  result += apollo_i2c_ctl_w(4, 0x70, 1, 0x0);
  if (result) {
    log_error(LOG_SERVICE, "\tFailed to initialize FPGA#1 optics\r\n");
  }

  // if we have a semaphore, give it
  if (xSemaphoreGetMutexHolder(i2c4_sem) == xTaskGetCurrentTaskHandle()) {
    xSemaphoreGive(i2c4_sem);
  }

  // grab the semaphore to ensure unique access to I2C controller
  // otherwise, block its operations indefinitely until it's available
  acquireI2CSemaphoreBlock(i2c3_sem);
  int r1 = result;
  result = 0;
  // =====================================================
  // CMv3 Schematic 4.06 I2C FPGA#2 OPTICS

  // 5a) U2 inputs vs. outputs (I2C address 0x20 on I2C channel #3)
  // All signals are inputs.

  // # set first I2C switch on channel 3 (U9, address 0x70) to port 7
  result += apollo_i2c_ctl_w(3, 0x70, 1, 0x80);
  result += apollo_i2c_ctl_reg_w(3, 0x20, 1, 0x06, 1, 0xff); //  11111111 [P07..P00]
  result += apollo_i2c_ctl_reg_w(3, 0x20, 1, 0x07, 1, 0xff); //  11111111 [P17..P10]

  // clear first I2C switch on channel 3
  result += apollo_i2c_ctl_w(3, 0x70, 1, 0x0);

  // 5b) U2 default output values (I2C address 0x20 on I2C channel #3)
  // All signals are inputs so nothing needs to be done.

  // 6a) U12 inputs vs. outputs (I2C address 0x21 on I2C channel #3)
  // The "/F2_FF_RESET" signal on P07 is an output
  // The "EN_...3V8" signals on P10, P11, P12, and P13 are outputs.
  // All other signals are inputs

  // # set second I2C switch on channel 3 (U11, address 0x71) to port 6
  result += apollo_i2c_ctl_w(3, 0x71, 1, 0x40);
  result += apollo_i2c_ctl_reg_w(3, 0x21, 1, 0x06, 1, 0x7f); //  11111111 [P07..P00]
  result += apollo_i2c_ctl_reg_w(3, 0x21, 1, 0x07, 1, 0xf0); //  11110000 [P17..P10]

  // 6b) U12 default output values (I2C address 0x21 on I2C channel #3)
  // The output on P07 should default to "1".
  // This negates the active-lo "RESET" input on the FPGA#2 FireFlys
  // The outputs on P10, P11, P12, and P13 should default to "0"
  // This disables the 3.8 volt power supplies on the three FireFly
  // 12-lane transmitter sites for FPGA#2.

  // # set second I2C switch on channel 3 (U11, address 0x71) to port 6
  result += apollo_i2c_ctl_w(3, 0x71, 1, 0x40);
  result += apollo_i2c_ctl_reg_w(3, 0x21, 1, 0x02, 1, 0x80); //  00000000 [P07..P00]
  result += apollo_i2c_ctl_reg_w(3, 0x21, 1, 0x03, 1, 0x00); //  00000001 [P17..P10]

  // clear 2nd I2C switch on channel 3
  result += apollo_i2c_ctl_w(3, 0x71, 1, 0x0);

  if (result) {
    log_error(LOG_SERVICE, "\tFailed to initialize FPGA#2 optics\r\n");
  }

  // if we have a semaphore, give it
  if (xSemaphoreGetMutexHolder(i2c3_sem) == xTaskGetCurrentTaskHandle()) {
    xSemaphoreGive(i2c3_sem);
  }
  return r1 + result;
}

#endif // REV2

#define EEPROM_MAX_PER_PAGE 126

// You must claim the semaphore at a higher level than this
static int load_clk_registers(uint32_t reg_count, uint16_t reg_page, uint16_t i2c_addrs)
{
  int8_t HighByte = -1; // keep track when reg0 is changed
  int status_w = -1;

  for (int i = 0; i < reg_count * 3; ++i) {

    if ((i + 1) % EEPROM_MAX_PER_PAGE == 1 && HighByte != -1) {
      reg_page += 1;
    }

    if ((i + 1) % 3 == 0) { // this is when we retrieve two-byte address and data stored in three sequential lines from eeprom
      uint32_t triplet;     // two-byte address and data, both read from EEPROM
      uint16_t packed_reg0_address = (reg_page << 8) + (i - 2) % EEPROM_MAX_PER_PAGE;
      int status_r = apollo_i2c_ctl_reg_r(CLOCK_I2C_DEV, CLOCK_I2C_EEPROM_ADDR, 2,
                                          packed_reg0_address, 3, &triplet); // read triplet from eeprom
      if (status_r != 0) {
        log_error(LOG_SERVICE, "read failed: %s\r\n", SMBUS_get_error(status_r));
        return status_r;
      }
      // organize the three bytes
      uint8_t data = (triplet >> 16) & 0xFFU; // high byte of two-byte address (a page of clock config to keep track when writing data to a clock chip)
      uint8_t reg1 = (triplet >> 8) & 0xFFU;  // low byte of two-byte address
      uint8_t reg0 = triplet & 0xFFU;         // data for each address

      if (reg0 != HighByte) { // new page
        log_debug(LOG_SERVICE, "Change page to %x\r\n", reg0);
        status_w = apollo_i2c_ctl_reg_w(CLOCK_I2C_DEV, i2c_addrs, 1, 0x01, 1, reg0); // write a page change to a clock chip
        if (status_w != 0) {
          log_error(LOG_SERVICE, "write failed: %s\r\n", SMBUS_get_error(status_w));
          return status_w; // fail writing and exit
        }
        HighByte = reg0; // update the current high byte or page
      }

      status_w = apollo_i2c_ctl_reg_w(CLOCK_I2C_DEV, i2c_addrs, 1, reg1, 1, data); // write data to a clock chip
      if (status_w != 0) {
        log_error(LOG_SERVICE, "write status is %d \r\n", status_w);
        return status_w; // fail writing and exit
      }
    }
  }
  return status_w;
}

int init_load_clk(int clk_n)
{
  // this function requires semaphore give/take at a larger scope to handle its task.
  while ((getPowerControlState() != POWER_ON) &&
         (getPowerControlState() != POWER_L6ON)) {
    vTaskDelay(pdMS_TO_TICKS(10)); // delay 10 ms
  }

  char *clk_ids[5] = {"r0a", "r0b", "r1a", "r1b", "r1c"};
  uint8_t i2c_addrs = CLOCK_CHIP_COMMON_I2C_ADDR; // i2c address of a clock chip
#ifdef REV2                                       // only Rev2 has a different i2c address for R0A
  if (clk_n == 0) {
    i2c_addrs = CLOCK_CHIP_R0A_I2C_ADDR;
  }
#endif // REV2
  int status_r = apollo_i2c_ctl_w(CLOCK_I2C_DEV, CLOCK_I2C_MUX_ADDR, 1, 1 << clk_n);
  if (status_r != 0) {
    log_error(LOG_SERVICE, "Mux error: %s\r\n", SMBUS_get_error(status_r));
    return status_r; // fail reading and exit
  }
  uint16_t init_preamble_page = 32 * (clk_n);
  uint16_t init_register_page = 32 * (clk_n) + 1;
  uint16_t init_postamble_page = 32 * (clk_n + 1) - 1;

  uint32_t PreambleList_row; // the size of preamble list in a clock config file store at the end of the last eeprom page of a clock
  status_r = apollo_i2c_ctl_reg_r(CLOCK_I2C_DEV, CLOCK_I2C_EEPROM_ADDR, 2, (init_postamble_page << 8) + 0x007C, 1, &PreambleList_row);
  if (status_r != 0) {
    log_error(LOG_SERVICE, "PreL read error: %s\r\n", SMBUS_get_error(status_r));
    return status_r; // fail reading and exit
  }

  if (PreambleList_row == 0xff) {
    log_warn(LOG_SERVICE, "Quit.. garbage EEPROM of %s PreL\r\n", clk_ids[clk_n]);
    return 0; // don't return error if EEPROM is unprogrammed and exit
  }

  uint32_t RegisterList_row; // the size of register list in a clock config file store at the end of the last eeprom page of a clock
  status_r = apollo_i2c_ctl_reg_r(CLOCK_I2C_DEV, CLOCK_I2C_EEPROM_ADDR, 2, (init_postamble_page << 8) + 0x007D, 2, &RegisterList_row);
  if (status_r != 0) {
    log_error(LOG_SERVICE, "RL read error: %s\r\n", SMBUS_get_error(status_r));
    return status_r; // fail reading and exit
  }

  if (RegisterList_row == 0xffff) {
    log_warn(LOG_SERVICE, "Quit.. garbage EEPROM of %s RegL\r\n", clk_ids[clk_n]);
    return 1; // fail reading and exit
  }

  uint32_t PostambleList_row; // the size of postamble list in a clock config file store at the end of the last eeprom page of a clock
  status_r = apollo_i2c_ctl_reg_r(CLOCK_I2C_DEV, CLOCK_I2C_EEPROM_ADDR, 2, (init_postamble_page << 8) + 0x007F, 1, &PostambleList_row);
  if (status_r != 0) {
    log_error(LOG_SERVICE, "PosL read error: %s\r\n", SMBUS_get_error(status_r));
    return status_r; // fail reading and exit
  }

  if (PostambleList_row == 0xff) {
    log_warn(LOG_SERVICE, "Quit.. garbage EEPROM of %s PostL\r\n", clk_ids[clk_n]);
    return 1; // fail reading and exit
  }

  log_debug(LOG_SERVICE, "Start programming clock %s\r\n", clk_ids[clk_n]);
  log_debug(LOG_SERVICE, "Loading clock %s PreambleList from EEPROM\r\n", clk_ids[clk_n]);
  int status_w = load_clk_registers(PreambleList_row, init_preamble_page, i2c_addrs);
  if (status_w != 0) {
    log_error(LOG_SERVICE, "PreL write error %d\r\n", status_w);
    return status_w;
  }
  vTaskDelay(pdMS_TO_TICKS(330)); // 300 ms minimum delay
  log_debug(LOG_SERVICE, "Loading clock %s RegisterList from EEPROM\r\n", clk_ids[clk_n]);
  status_w = load_clk_registers(RegisterList_row, init_register_page, i2c_addrs);
  if (status_w != 0) {
    log_error(LOG_SERVICE, "RegL write error %d\r\n", status_w);
    return status_w;
  }
  vTaskDelay(pdMS_TO_TICKS(330)); // 300 ms minimum delay
  log_debug(LOG_SERVICE, "Loading clock %s PostambleList from EEPROM\r\n", clk_ids[clk_n]);
  status_w = load_clk_registers(PostambleList_row, init_postamble_page, i2c_addrs);
  if (status_w != 0) {
    log_error(LOG_SERVICE, "PosL write error %d\r\n", status_w);
    return status_w;
  }

  return status_w;
}

// Load all clocks from EEPROM. Should be run on every transition to the POWER_ON
// state in the power control state machine.
// This function will load all clocks from EEPROM, clear sticky bits, and print out
// the clock program names. Use semaphores to ensure unique access to the I2C controller.
int load_all_clocks(void)
{
  log_info(LOG_SERVICE, "Start CLK config\r\n");
  // grab the semaphore to ensure unique access to I2C controller
  // otherwise, block its operations indefinitely until it's available
  acquireI2CSemaphoreBlock(i2c2_sem);
  int status = 0;
  for (int i = 0; i < CLOCK_NUM_CLOCKS; ++i) {
    status += init_load_clk(i); // load each clock config from EEPROM
    // get and print out the file name
    vTaskDelay(pdMS_TO_TICKS(50));
    getClockProgram(i, clkprog_args[i].progname_clkdesgid, clkprog_args[i].progname_eeprom);
    log_info(LOG_SERVICE, "CLK%d: %s\r\n", i, clkprog_args[i].progname_clkdesgid);
  }
  status += clear_clk_stickybits();
  if (status != 0) {
    log_info(LOG_SERVICE, "Clear clock sticky bits failed\r\n");
  }
  log_info(LOG_SERVICE, "Clocks configured\r\n");
  // check if we have the semaphore
  if (xSemaphoreGetMutexHolder(i2c2_sem) == xTaskGetCurrentTaskHandle()) {
    xSemaphoreGive(i2c2_sem);
  }

  return status;
}

// Enable or disable the 3.8V power supplies for the SamTec Fireflies
// In Rev2 we write to the I/O expander(s) (one on each I2C bus for each
// FPGA) to set these bits. In Rev2 we don't need to do a read/modify/write
// cycle because the other relevant bits are either inputs and the write does not
// affect them, or active high resets (bit0). See schematic pages 4.05 and 4.06.
// Rev3 moves the reset bit elsewhere.
#define EN3V8_MUXBIT         (0x1U << 6)
#define EN3V8_MUXADDR        0x71 // mux addresses on I2C Bus
#define EN3V8_IOEXP_ADDR     0x21 // device address on I2C Bus
#define EN3V8_IOEXP_REG_ADDR 0x3  // register address in TCA9555 I/O expander
#ifdef REV2
#define EN3V8_IOEXP_REG_MASK 0xEU // which bits in the i/o expander register
#elif defined(REV3)
#define EN3V8_IOEXP_REG_MASK 0xFU // which bits in the i/o expander register
#endif

int enable_3v8(UBaseType_t ffmask[2], bool turnOff)
{
  // i2cw 4 0x71 1 0x40
  // i2cwr 4 0x21 1 0x03 1 0x0f
  SemaphoreHandle_t semaphores[2] = {i2c4_sem, i2c3_sem};
  uint32_t i2c_device[2] = {4, 3};
  int result = 0;
  // dump input ffmask
  log_debug(LOG_SERVICE, "ffmask[0] 0x%x, ffmask[1] 0x%x\r\n", ffmask[0], ffmask[1]);
  // loop over 2 i2c modules
  for (int i = 0; i < 2; ++i) {
    if (ffmask[i] == 0) { // this device is not selected
      continue;
    }
    // grab the relevant semaphore
    // grab the semaphore to ensure unique access to I2C controller
    if (acquireI2CSemaphore(semaphores[i]) == pdFAIL) {
      log_warn(LOG_SERVICE, "could not get semaphore in time\r\n");
      return SEM_ACCESS_ERROR;
    }
    // mux setting
    result += apollo_i2c_ctl_w(i2c_device[i], EN3V8_MUXADDR, 1, EN3V8_MUXBIT);
    if (result) {
      log_warn(LOG_SERVICE, "mux err %d\r\n", result);
    }
    else {
      UBaseType_t val = ffmask[i];
      if (turnOff) {
        val = ~val; // invert bits when turning off
      }
#ifdef REV2
      val = (val << 1) & EN3V8_IOEXP_REG_MASK; // set bits 1-3, and mask out extra bits extraneously set
      val |= 0x01;                             // make sure active low reset bit stays deasserted (i.e., LSB is high)
#elif defined(REV3)
      val &= EN3V8_IOEXP_REG_MASK; // bottom 4 bits only, no reset here anymore
#endif // REV2
      result += apollo_i2c_ctl_reg_w(i2c_device[i], EN3V8_IOEXP_ADDR, 1, EN3V8_IOEXP_REG_ADDR, 1, val);
      if (result) {
        log_warn(LOG_SERVICE, "expand wr %d\r\n", result);
      }
    }

    // clear the mux
    result += apollo_i2c_ctl_w(i2c_device[i], EN3V8_MUXADDR, 1, 0);

    // if we have a semaphore, give it
    if (xSemaphoreGetMutexHolder(semaphores[i]) == xTaskGetCurrentTaskHandle()) {
      xSemaphoreGive(semaphores[i]);
    }
  }
  return result;
}

// return board information stored in on-board EEPROM
void get_board_info(uint32_t *rev, uint32_t *id)
{
  // read the board info from the EEPROM
  uint32_t sn = read_eeprom_single(EEPROM_ID_SN_ADDR);
  *id = sn >> 16;
  *rev = sn & 0xff;
}
