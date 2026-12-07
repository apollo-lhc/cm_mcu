/*
 * Tasks.h
 *
 *  Created on: Aug 26, 2019
 *      Author: pw94
 *
 *      Header file for tasks and associated functions, for those tasks
 *      where a dedicated header file would be overkill.
 */

#ifndef PROJECTS_CM_MCU_TASKS_H_
#define PROJECTS_CM_MCU_TASKS_H_

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"
#include "queue.h"
#include "common/log.h"

#include <sys/_types.h>

#include "clocksynth.h"

#ifdef __INTELLISENSE__
#define __fp16 float
#endif // __INTELLISENSE

struct dev_moni2c_addr_t {
  char *name;
  uint8_t mux_addr;             // I2C address of the Mux
  uint8_t mux_bit;              // port of the mux; write value 0x1U<<mux_bit to the mux register
  uint8_t dev_addr;             // I2C address of device.
  uint16_t eeprom_progname_reg; // register on eeprom for reading program version
};

// Local task
typedef union {
  uint8_t us;
  int8_t s;
} convert_8_t;

// INIT task
void InitTask(void *parameters);

// ADC task
#define ADC_CHANNEL_COUNT         21
#define ADC_INFO_TEMP_ENTRY       20 // this needs to be manually kept correct.
#define ADC_INFO_GEN_VCC_INIT_CH  0
#define ADC_INFO_GEN_VCC_4V0_CH   3
#define ADC_INFO_GEN_VCC_FIN_CH   4
#define ADC_INFO_FPGA_VCC_INIT_CH 5
#define ADC_INFO_FPGA_VCC_FIN_CH  12
#define ADC_INFO_CUR_INIT_CH      13
#define ADC_INFO_CUR_FIN_CH       17
#define ADC_INFO_F1_TEMP_ENTRY    18 // F1 diode temperature
#define ADC_INFO_F2_TEMP_ENTRY    19 // F2 diode temperature

const char *const getADCname(int i);
float getADCvalue(int i);
float getADCtargetValue(int i);

// Holds the handle of the created queue for the LED task.
extern QueueHandle_t xLedQueue;

// control the LED
void LedTask(void *parameters);

// LED channel pattern — value is the toggle period in ticks (250 ms/tick)
enum LEDpattern {
  LED_PAT_OFF = 0,
  LED_PAT_ON = 1,
  LED_PAT_TOGGLE = 2,  // toggle every 2 ticks (~500 ms half-period)
  LED_PAT_TOGGLE3 = 3, // toggle every 3 ticks (~750 ms half-period)
  LED_PAT_TOGGLE4 = 4, // toggle every 4 ticks (~1 s half-period, slow)
};

// LED message: sets all three channels atomically in a single queue send
typedef struct {
  enum LEDpattern red;
  enum LEDpattern green;
  enum LEDpattern blue;
} LedMsg_t;

// Predefined LED status states (defined in LedTask.c)
//
// The RGB LED communicates system state at a glance. Tick period is 250 ms.
//
//   State           Color        Pattern         Condition
//   --------------- ------------ --------------- ----------------------------------
//   INIT            Blue         Solid           MCU startup, peripherals initializing
//   PS_OFF          Blue         Slow blink      MCU running, waiting for blade power enable
//   PS_LOADING      Cyan (G+B)   Slow blink      Power supplies ramping up (L1–L6)
//   NORMAL          Green        Solid           Fully operational
//   WARN            Red          Medium blink    Temperature above warning threshold
//   ALARM           Red          Solid           Temperature alarm, power shut off
//   PS_FAULT        Red          Fast blink      Power supply hardware failure
//   FW_FAULT        Magenta(R+B) Fast blink      Firmware / watchdog fault
//   BOOTLOADER      White (R+G+B)Solid           Bootloader mode
//
// To send a state from any task:
//   xQueueSendToBack(xLedQueue, &LED_STATUS_NORMAL, pdMS_TO_TICKS(10));
//
extern const LedMsg_t LED_STATUS_INIT;       // blue solid (startup / initializing)
extern const LedMsg_t LED_STATUS_PS_OFF;     // blue slow blink (waiting for blade power enable)
extern const LedMsg_t LED_STATUS_NORMAL;     // green solid (normal operation)
extern const LedMsg_t LED_STATUS_PS_LOADING; // cyan (G+B) slow blink (power supplies ramping up)
extern const LedMsg_t LED_STATUS_WARN;       // red medium blink (temperature warning)
extern const LedMsg_t LED_STATUS_ALARM;      // red solid (temperature alarm / shutdown)
extern const LedMsg_t LED_STATUS_PS_FAULT;   // red fast blink (power supply fault)
extern const LedMsg_t LED_STATUS_FW_FAULT;   // magenta (R+B) fast blink (firmware / watchdog fault)
extern const LedMsg_t LED_STATUS_BOOTLOADER; // white (R+G+B) solid (bootloader mode)

// Holds the handle of the created queue for the power supply task.

// --- Power Supply management task
void PowerSupplyTask(void *parameters);
extern QueueHandle_t xPwrQueue;

// power system state x-macros
// order is also the PWR_STATE_NAME / PWR_FAIL_STEP_NAME lists in PL_MEM_CM_rev{2,3}.yml
#define X_MACRO_PS_SYSTEM_STATES \
  X(POWER_FAILURE)               \
  X(POWER_INIT)                  \
  X(POWER_DOWN)                  \
  X(POWER_OFF)                   \
  X(POWER_L1ON)                  \
  X(POWER_L2ON)                  \
  X(POWER_L3ON)                  \
  X(POWER_L4ON)                  \
  X(POWER_L5ON)                  \
  X(POWER_L6ON)                  \
  X(POWER_ON)                    \
  X(POWER_CONFIG)

enum power_system_state {
#define X(state) state,
  X_MACRO_PS_SYSTEM_STATES
#undef X
};

enum power_system_state getPowerControlState(void);
const char *getPowerControlStateName(enum power_system_state);
const bool getPowerControlExternalAlarmState(void);
const uint16_t getPowerControlIgnoreMask(void);

// Task-owned snapshot of PowerSupplyTask's diagnostic state. It is published
// only when its contents change. generation is odd while being written, even
// and stable otherwise -- a remote client should read it before and after a
// multi-transaction read of page 0x01 and retry if it changed, per the
// "Coherent publication" rule.
#define POWER_SNAPSHOT_MAX_SUPPLIES 14
struct power_snapshot_t {
  uint32_t generation;
  uint8_t fsm_state;
  bool blade_power_en;
  bool cli_inhibit;
  bool progcom_inhibit;
  bool fault_latch; // power_supply_alarm
  bool alarm_shutdown_latch;
  bool f1_enable;
  bool f2_enable;
  uint16_t live_mask;     // supply_bitset, freshest reading each cycle
  uint16_t expected_mask; // supply_ok_mask: full/final target, not a
                          // per-sequencing-level submask
  uint16_t software_ignore_mask;
  uint16_t failed_mask;
  uint8_t supply_states[POWER_SNAPSHOT_MAX_SUPPLIES];
};
const struct power_snapshot_t *getPowerSnapshot(void);
void getPowerSnapshotCopy(struct power_snapshot_t *out);

// PowerSupplyTask failure counters (saturating) for the ZynqMon diagnostics block. Only that
// task writes them; each is a 16-bit value, read whole.
struct power_diag_t {
  uint16_t fail_step;   // state from which POWER_FAILURE was last entered; 0 (POWER_FAILURE) = never
  uint16_t supply_fail; // supply failures, while sequencing or at POWER_ON
  uint16_t alarm_off;   // power-downs from an external (temperature/voltage) alarm
  uint16_t config_fail; // LGA80D_init failures in POWER_CONFIG
};
const struct power_diag_t *getPowerDiag(void);

bool LGA80D_init(void);

// --- Semi-generic PMBUS based I2C task
void MonitorTask(void *parameters);
void MonitorI2CTask(void *parameters);
void MonitorTaskI2C(void *parameters);
#define N_PM_ADDRS_DCDC 7
#define N_EXTRA_CMDS    8

// The LGA80D (ZL8802) glitches (READ_TEMPERATURE_1 returns 0xFFFF, STATUS_CML bit 1 sets) when a
// command follows the PAGE write too closely. Wait this long after a PAGE write before the next
// command. Callers hold i2c1_sem.
#define LGA80D_PAGE_SETTLE_MS 10
// vTaskDelay called mid-tick returns up to one tick early, so ceil(ms * rate / 1000) + 1 ticks
// guarantees at least LGA80D_PAGE_SETTLE_MS of real time at any tick rate.
#define LGA80D_SETTLE_TICKS ((((LGA80D_PAGE_SETTLE_MS * configTICK_RATE_HZ) + 999) / 1000) + 1)
static inline void lga80d_settle(void)
{
  vTaskDelay(LGA80D_SETTLE_TICKS);
}

// MonitorI2C task
// --- Firefly and Clock monitoring via I2C
// I2C information -- which device on the MCU is for the FF for each FPGA and clock chips SI5341 and SI5395
// this is what corresponds to I2C_BASE variables in the MCU
#define I2C_DEVICE_F1 4
#define I2C_DEVICE_F2 3

// pilfered and adapted from http://billauer.co.il/blog/2018/01/c-pmbus-xilinx-fpga-kc705/
enum pm_type { PM_VOLTAGE,
               PM_NONVOLTAGE,
               PM_STATUS,
               PM_LINEAR11,
               PM_LINEAR16U,
               PM_LINEAR16S };

struct clk_program_t {
  char progname_clkdesgid[CLOCK_PROGNAME_REG_NAME];     // program name from DESIGN_ID register of clock chip
  char progname_eeprom[CLOCK_EEPROM_PROGNAME_REG_NAME]; // program name from eeprom
};

extern struct clk_program_t clkprog_args[5]; // NSUPPLIES_CLK + NSUPPLIES_CLKR0A = 5

#define ADDR_ID 0x40 // internal eeprom block for board number & rev
#define ADDR_FF 0x44 // internal eeprom block for ff mask
#define ADDR_PS 0x48 // internal eeprom block for ps ignore fail
#define PASS    0x12345678

// Temperature alarm thresholds in EEPROM Block 6 (0x180-0x18F)
// Each entry is stored in a 32-bit word. The lower 16 bits contain a zero-extended
// int16_t temperature threshold; the upper 16 bits are currently unused/reserved.
// Erased/uninitialized EEPROM reads as 0xFFFFFFFF (i.e. threshold field 0xFFFF).
#define ADDR_TEMP_ALARM_BASE 0x180U
#define ADDR_TEMP_FF         (ADDR_TEMP_ALARM_BASE + 0x00U) // 0x180: Firefly alarm temp
#define ADDR_TEMP_DCDC       (ADDR_TEMP_ALARM_BASE + 0x04U) // 0x184: DCDC alarm temp
#define ADDR_TEMP_TM4C       (ADDR_TEMP_ALARM_BASE + 0x08U) // 0x188: TM4C alarm temp
#define ADDR_TEMP_FPGA       (ADDR_TEMP_ALARM_BASE + 0x0CU) // 0x18C: FPGA alarm temp
// Voltage alarm threshold, same block. Stored as centi-percent (percent * 100)
// zero-extended to 32 bits, so 0xFFFFFFFF stays the uninitialized sentinel.
#define ADDR_ALARM_VOLT (ADDR_TEMP_ALARM_BASE + 0x10U) // 0x190: voltage alarm threshold

// Enable or disable the 3.8V power supplies for the SamTec Fireflies
int enable_3v8(UBaseType_t ffmask[2], bool turnOff);

// ff_ctl end

// ---- version info
const char *buildTime(void);
const char *gitVersion(void);

// ---- ALARMS

extern QueueHandle_t xAlmQueue;

// status register bits
#define ALM_STAT_TM4C_OVERTEMP    0x1
#define ALM_STAT_FIREFLY_OVERTEMP 0x2
#define ALM_STAT_FPGA_OVERTEMP    0x4
#define ALM_STAT_DCDC_OVERTEMP    0x8
// status register bits
#define ALM_STAT_GEN_OVERVOLT   0x5
#define ALM_STAT_FPGA1_OVERVOLT 0x6
#define ALM_STAT_FPGA2_OVERVOLT 0x7
// messages
#define ALM_CLEAR_ALL     1
#define ALM_CLEAR_TEMP    2
#define ALM_CLEAR_CURRENT 3
#define ALM_CLEAR_VOLTAGE 4

enum device { FF,
              DCDC,
              TM4C,
              FPGA };

enum powdevice { GEN,
                 FPGA1,
                 FPGA2 };

// Generic alarm task FSM states. Shared here (rather than private to
// GenericAlarmTask.c) so each instance's published state -- see
// getTempAlarmTaskState()/getVoltAlarmTaskState() below -- can be declared
// with this type outside that file.
#define X_MACRO_ALM_STATES \
  X(ALM_INIT)              \
  X(ALM_NORMAL)            \
  X(ALM_WARN)              \
  X(ALM_FAULT_ERRORING)    \
  X(ALM_FAULT_ERROR_CLEARED)

enum alarm_task_state {
#define X(name) name,
  X_MACRO_ALM_STATES
#undef X
};

void GenericAlarmTask(void *parameters);

int16_t getAlarmTemperature(enum device device_name);
void setAlarmTemperature(enum device device_name, int16_t newtemp);
uint32_t getTempAlarmStatus(void);
uint32_t getWarnLatch(void);
enum alarm_task_state getTempAlarmTaskState(void);
uint16_t getAlarmVoltageThresCpct(void);
void setAlarmVoltageThresCpct(uint16_t cpct);
uint32_t getVoltAlarmStatus(void);
uint8_t getVoltStatusGroup(enum powdevice which);
enum alarm_task_state getVoltAlarmTaskState(void);

// Monitoring using the ADC inputs
void ADCMonitorTask(void *parameters);

// I2C Slave
void I2CSlaveTask(void *parameters);

// EEPROM

// get board information from on-MCU eeprom
void get_board_info(uint32_t *rev, uint32_t *id);

extern QueueHandle_t xEPRMQueue_in;
extern QueueHandle_t xEPRMQueue_out;

#define EPRM_WRITE_SINGLE 1
#define EPRM_READ_SINGLE  2
#define EPRM_READ_DOUBLE  3
#define EPRM_LOCK_BLOCK   4
#define EPRM_UNLOCK_BLOCK 5
#define EPRM_PASS_SET     6
// program the word only if the EEPROM does not already hold it
#define EPRM_WRITE_IF_DIFF 7

uint64_t EPRMMessage(uint64_t action, uint64_t addr, uint64_t data);
void EEPROMTask(void *parameters);

// utility functions
const uint32_t *getSystemStack(void);
int SystemStackWaterHighWaterMark(void);

// clock IO expander initalization
int init_registers_clk(void);

#define CLOCK_CHIP_COMMON_I2C_ADDR 0x6b
#define CLOCK_CHIP_R0A_I2C_ADDR    0x77
#define CLOCK_I2C_DEV              2
#define CLOCK_I2C_MUX_ADDR         0x70
#define CLOCK_I2C_EEPROM_ADDR      0x50

#define CLOCK_NUM_CLOCKS 5

// configuring clock initalization
int init_load_clk(int clk_n);
// Load all clocks from EEPROM
int load_all_clocks(void);

// hibernate/RTC
void InitRTC(void);
// seconds since 1970-01-01 of the local wall clock, >= 2000-01-01 (hardware limit)
void RTCSetLocalSeconds(uint32_t seconds);
bool RTCGetLocalSeconds(uint32_t *seconds); // false while the RTC is invalid
bool RTCChangeIsSmall(uint32_t seconds);    // RTC valid and within 60 s of seconds
struct tm;                                  // forward reference
void RTCSecondsToTm(uint32_t seconds, struct tm *t);
uint32_t RTCTmToSeconds(const struct tm *t);
uint32_t UptimeSeconds(void);         // from the RTC once anchored, else the tick
void RTCAnchorUptime(uint32_t rtc_s); // at boot, and just before every RTC set

struct dev_i2c_addr_t; // forward reference
bool snapdump(const struct dev_i2c_addr_t *add, uint8_t page, uint8_t snapshot[32]);
bool snapreset(const struct dev_i2c_addr_t *add, uint8_t page);

// Xilinx MonitorTask
int get_f1_index(void);
int get_f2_index(void);
void initFPGAMon(void);

// Watchdog Task
void WatchdogTask(void *parameters);
enum WatchdogTaskLabel {
  kWatchdogTaskID_FireFly,
  kWatchdogTaskID_MonitorI2CTask,
  kWatchdogTaskID_XiMon,
  kWatchdogTaskID_PSMon,
};
void task_watchdog_register_task(uint16_t task_id);
void task_watchdog_unregister_task(uint16_t task_id);
void task_watchdog_feed_task(uint16_t task_id);
uint16_t task_watchdog_get_status(void);

// Programmatic UART interface for Zynq to send commands to the CM. Not a CLI
// interface -- see ProgComTask.h.

// general
// monitor stack usage for this task
#define CHECK_TASK_STACK_USAGE(vv)                                                    \
  {                                                                                   \
    UBaseType_t val = uxTaskGetStackHighWaterMark(NULL);                              \
    if (val < (vv)) {                                                                 \
      log_debug(LOG_SERVICE, "stack (%s) = %d(was %d)\r\n", pcTaskGetName(NULL), val, \
                (vv));                                                                \
    }                                                                                 \
    (vv) = val;                                                                       \
  }

#endif /* PROJECTS_CM_MCU_TASKS_H_ */
