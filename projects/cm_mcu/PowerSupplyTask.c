/*
 * PowerSupplyTask.c
 *
 *  Created on: May 13, 2019
 *      Author: wittich
 */

// includes for types
#include <stdbool.h>
#include <stdint.h>
#include <assert.h>

// local includes
#include "FireflyUtils.h"
#include "Tasks.h"
#include "common/pinsel.h"
#include "common/power_ctl.h"
#include "common/utils.h"
#include "common/log.h"

// FreeRTOS includes
#include "FreeRTOS.h" // IWYU pragma: keep
#include "FreeRTOSConfig.h"
#include "queue.h"

const char *msgqueue_message_text[] = {
#define X(name, text) text,
    X_MACRO_QUEUE_MESSAGES
#undef X
};

void Print(const char *);

// Holds the handle of the created queue for the power supply task.
QueueHandle_t xPwrQueue = NULL;

static enum power_system_state currentState = POWER_INIT; // start in POWER_INIT state

enum power_system_state getPowerControlState(void)
{
  return currentState;
}

extern const struct gpio_pin_t oks[];
static uint16_t check_ps_oks(void)
{
  uint16_t status = 0U;
  for (int i = 0; i < N_PS_OKS; ++i) {
    int val = read_gpio_pin(oks[i].pin_number);
    if (val)
      status |= 1U << i;
  }
  return status;
}

static uint16_t getPSFailMask(void)
{
  // PS ignore mask stored in on-board EEPROM
  static bool configured = false;

  static uint32_t ps_ignore_mask;
  if (!configured) {
    ps_ignore_mask = read_eeprom_single(EEPROM_ID_PS_IGNORE_MASK);
    if (ps_ignore_mask & ~(PS_OKS_F1_MASK_L4 | PS_OKS_F1_MASK_L5 | PS_OKS_F2_MASK_L4 | PS_OKS_F2_MASK_L5)) {
      log_warn(LOG_PWRCTL, "Warning: mask 0x%x included masks at below L4; ignoring\r\n", ps_ignore_mask);
      // mask out supplies at startup L1, L2 or L3. We do not allow those to fail.
      ps_ignore_mask &= (PS_OKS_F1_MASK_L4 | PS_OKS_F1_MASK_L5 | PS_OKS_F2_MASK_L4 | PS_OKS_F2_MASK_L5);
    }
    configured = true;
  }
  return (uint16_t)(0xFFFFU & ps_ignore_mask); // 16 bit
}

void printfail(uint16_t failed_mask, uint16_t supply_ok_mask, uint16_t supply_bitset)
{
  const char *state = getPowerControlStateName(currentState);
  log_error(LOG_PWRCTL, "%s: psfail: fail, supply_mask, bitset =  %x,%x,%x\r\n",
            state, failed_mask, supply_ok_mask, supply_bitset);
}

static const char *const power_system_state_names[] = {
#define X(state) #state,
    X_MACRO_PS_SYSTEM_STATES
#undef X
};

const char *getPowerControlStateName(enum power_system_state s)
{
  return power_system_state_names[s];
}

// alarm from outside this task
static bool external_alarm = false;
const bool getPowerControlExternalAlarmState(void)
{
  return external_alarm;
}
// which power supply OKs to ignore
static uint16_t ignore_mask;
const uint16_t getPowerControlIgnoreMask(void)
{
  return ignore_mask;
}

// Published when its contents change; see struct power_snapshot_t (Tasks.h).
static struct power_snapshot_t power_snapshot;
const struct power_snapshot_t *getPowerSnapshot(void)
{
  return &power_snapshot;
}

// Coherent copy: the snapshot is updated inside a critical section, so
// copying inside one never sees a half-written update.
void getPowerSnapshotCopy(struct power_snapshot_t *out)
{
  taskENTER_CRITICAL();
  *out = power_snapshot;
  taskEXIT_CRITICAL();
}

static struct power_diag_t power_diag;
const struct power_diag_t *getPowerDiag(void)
{
  return &power_diag;
}

// a supply failed: log it and count it
static void supply_failure(uint16_t failed_mask)
{
  errbuffer_power_fail(failed_mask);
  sat_inc16(&power_diag.supply_fail);
}

// monitor and control the power supplies
void PowerSupplyTask(void *parameters)
{

  // compile-time sanity check
  static_assert(PS_ENS_MASK == (PS_ENS_GEN_MASK | PS_ENS_F2_MASK | PS_ENS_F1_MASK), "mask");
  static_assert(PS_OKS_MASK == (PS_OKS_GEN_MASK | PS_OKS_F2_MASK | PS_OKS_F1_MASK), "mask");

  // powerdown request from the CLI
  bool cli_powerdown_request = false;
  // independent powerdown request from ProgCom (MC page 0x7f); the CLI and
  // ProgCom interfaces may each alter only their own bit
  bool progcom_inhibit_request = false;
  // set when a powerdown request (CLI or ProgCom) arrives while the supplies are
  // on or ramping up; held until POWER_ON acts on it, so a request released
  // before then still gives one full ramp-down and ramp-up, never a partial one
  bool powerdown_pending = false;

  // masks to enable/check appropriate supplies
  uint16_t supply_ok_mask = PS_OKS_GEN_MASK;
  uint16_t supply_ok_mask_L1 = 0U, supply_ok_mask_L2 = 0U, supply_ok_mask_L4 = 0U,
           supply_ok_mask_L5 = 0U;
  uint16_t supply_ok_mask_L6 = 0U;

  bool f1_enable = isFPGAF1_PRESENT();
  bool f2_enable = isFPGAF2_PRESENT();
  // HACK
  // setting the enables both to true for debugging blank bo
  if (!f1_enable && !f2_enable) {
    f1_enable = true;
    f2_enable = true;
  }
  // end HACK
  if (f1_enable) {
    supply_ok_mask |= PS_OKS_F1_MASK;
    supply_ok_mask_L1 = PS_OKS_F1_MASK_L1;
    supply_ok_mask_L2 = supply_ok_mask_L1 | PS_OKS_F1_MASK_L2;
    supply_ok_mask_L4 = supply_ok_mask_L2 | PS_OKS_F1_MASK_L4;
    supply_ok_mask_L5 = supply_ok_mask_L4 | PS_OKS_F1_MASK_L5;
    supply_ok_mask_L6 = supply_ok_mask_L5;
  }
  if (f2_enable) {
    supply_ok_mask |= PS_OKS_F2_MASK;
    supply_ok_mask_L1 |= PS_OKS_F2_MASK_L1;
    supply_ok_mask_L2 |= supply_ok_mask_L1 | PS_OKS_F2_MASK_L2;
    supply_ok_mask_L4 |= supply_ok_mask_L2 | PS_OKS_F2_MASK_L4;
    supply_ok_mask_L5 |= supply_ok_mask_L4 | PS_OKS_F2_MASK_L5;
    supply_ok_mask_L6 |= supply_ok_mask_L5;
  }
  // exceptions are stored in the internal EEPROM -- the IGNORE mask.
  ignore_mask = getPSFailMask();
  setPSWaitIgnoreMask(ignore_mask); // so disable_ps_failsafe() doesn't wait on a masked power-good
  if (ignore_mask) {
#define SZ 128
    char tmp[SZ];
    // debug the ignore mask
    for (int i = 0; i < N_PS_OKS; ++i) {
      BaseType_t ignored = (ignore_mask & (0x1U << i)) != 0;
      snprintf(tmp, SZ, "%-16s: %d\r\n", oks[i].name, ignored);
      Print(tmp);
    }
    log_warn(LOG_PWRCTL, "PS ignore mask is set: 0x%04x\r\n", ignore_mask);
    supply_ok_mask &= ~ignore_mask;    // mask out the ignored bits.
    supply_ok_mask_L1 &= ~ignore_mask; // mask out the ignored bits.
    supply_ok_mask_L2 &= ~ignore_mask; // mask out the ignored bits.
    supply_ok_mask_L4 &= ~ignore_mask; // mask out the ignored bits.
    supply_ok_mask_L5 &= ~ignore_mask; // mask out the ignored bits.
    supply_ok_mask_L6 &= ~ignore_mask; // mask out the ignored bits.
  }

  bool power_supply_alarm = false;
  uint16_t failed_mask = 0x0U;

  // initialize to the current tick time *after the initialization*
  TickType_t xLastWakeTime = xTaskGetTickCount();
  // this loop never exits
  for (;;) {
    // Drain all messages on the queue (non-blocking). A backlog can build up
    // while this task is stalled elsewhere (e.g. the 1 s delay in POWER_L6ON);
    // taking one message per cycle would take up to 10 cycles to clear it.
    // The handlers below only set or clear flags; queue order is preserved and
    // the last message for each flag wins. A powerdown request made while the
    // supplies are up is also latched in powerdown_pending, so an off/on pair
    // in one backlog still cycles the power instead of cancelling out.
    uint32_t message;
    // supplies on or on their way up: a powerdown request must reach POWER_ON
    const bool supplies_up = (currentState != POWER_INIT && currentState != POWER_OFF &&
                              currentState != POWER_DOWN && currentState != POWER_FAILURE);
    while (xQueueReceive(xPwrQueue, &message, 0) == pdPASS) {
      log_debug(LOG_PWRCTL, "received message 0x%x (%s)\r\n", message, msgqueue_message_text[message]);
      switch (message) {
        case PS_OFF:
          cli_powerdown_request = true;
          if (supplies_up)
            powerdown_pending = true;
          break;
        case TEMP_ALARM:
          external_alarm = true;
          break;
        case TEMP_ALARM_CLEAR:
          external_alarm = false;
          break;
        case PS_ON:
          cli_powerdown_request = false;
          break;
        case PS_ANYFAIL_ALARM_CLEAR:
          power_supply_alarm = false;
          failed_mask = 0x0U;
          break;
        case PS_PROGCOM_OFF:
          progcom_inhibit_request = true;
          if (supplies_up)
            powerdown_pending = true;
          break;
        case PS_PROGCOM_ON:
          progcom_inhibit_request = false;
          break;
        default:
          break;
      }
    }
    bool ignorefail = false; // HACK THIS NEEDS TO BE FIXED TODO FIXME
    // Check the state of BLADE_POWER_EN.
    bool blade_power_enable = (read_gpio_pin(BLADE_POWER_EN) == 1);

    // now check the actual state of the power supplies
    uint16_t supply_bitset = check_ps_oks();
    bool supply_off = false; // are supplies off (besides the ones that are disabled)
    if ((supply_bitset & supply_ok_mask) != supply_ok_mask) {
      supply_off = true;
    }

    // MAIN POWER SUPPLY TASK STATE MACHINE
    // ON1 .. ON6 are the six states of the turn-on sequence
    // OFF1 .. OFF6 are the six states of the turn-off sequence
    // in the transition to FAIL we turn off all the supplies in sequence,
    // even if they were not yet turned on (i.e., transition from ON3 -> FAIL)
    // CONFIG runs LGA80D_init() with the supplies off and turns on ON1 if it succeeds
    //                      +-------------------------------------+
    //               +------+                FAIL                 +<-----+
    // +-------+     |      +--+---------+-------------+----------+      |
    // | INIT  |     |         ^         ^             ^                 |
    // +---+---+     v         |         |             |                 |
    //     |      +--+--+   +--+-----+ +-+--+        +-+--+          +---+--+
    //     +----->+ OFF +-->+ CONFIG +-> ON1+-> .... | ON6+--------->+  ON  |
    //            +--+--+   +--------+ +----+        +----+          +---+--+
    //               |                 +------+                          |
    //               +-----<-----------| DOWN <--------------------------+
    //                                 +------+

    // Nota Bene:
    // ON3 does not have a FAIL transition because those supplies
    // do not have a PWR_GOOD in Rev 1 of the CM

    // the state you are in is the current state, so for instance
    // there is no power_off transition in the power_off state;
    // instead it's in the POWER_ON state (e.g.)
    enum power_system_state nextState;
    switch (currentState) {
      case POWER_INIT: {
        // only run on first boot
        nextState = POWER_OFF;
        break;
      }
      case POWER_CONFIG: {
        // run after power off, when powering back on
        bool config_ok = LGA80D_init();
        if (!config_ok) {
          log_error(LOG_PWRCTL, "LGA80D_init failed\r\n");
          power_supply_alarm = true;
          errbuffer_put(EBUF_POWER_CONFIG_FAIL, 0);
          sat_inc16(&power_diag.config_fail);
          // we don't need to turn off the supplies here since they are already off.
          // failure is logged in LGA80D_init, so we just go to the failure state.
          nextState = POWER_FAILURE;
        }
        else {
          // config succeeded, so turn on the first priority level of supplies
          turn_on_ps_at_prio(f2_enable, f1_enable, 1);
          errbuffer_put(EBUF_POWER_ON, 0);
          nextState = POWER_L1ON;
        }
        break;
      }
      case POWER_ON: {
        if (supply_off && !ignorefail) {
          // log erroring supplies
          failed_mask = (~supply_bitset) & supply_ok_mask;
          printfail(failed_mask, supply_ok_mask, supply_bitset);
          supply_failure(failed_mask);
          // turn off all supplies
          disable_ps();
          power_supply_alarm = true;
          nextState = POWER_FAILURE;
        }
        else if (external_alarm) {
          log_info(LOG_PWRCTL, "external alarm power down\r\n");
          errbuffer_put(EBUF_POWER_OFF_TEMP, 0);
          sat_inc16(&power_diag.alarm_off);
          // turn off all supplies
          disable_ps();
          nextState = POWER_FAILURE;
        }
        else if (!blade_power_enable || cli_powerdown_request || progcom_inhibit_request ||
                 powerdown_pending) {
          log_info(LOG_PWRCTL, "power-down requested\r\n");
          nextState = POWER_DOWN;
        }
        else {
          nextState = POWER_ON;
        }
        break;
      }
      case POWER_DOWN: {
        disable_ps();
        errbuffer_put(EBUF_POWER_OFF, 0);
        log_info(LOG_PWRCTL, "power-down completed\r\n");
        nextState = POWER_OFF;
        break;
      }
      case POWER_OFF: {
        // start power-on sequence
        if (blade_power_enable && !cli_powerdown_request && !progcom_inhibit_request &&
            !external_alarm && !power_supply_alarm) {
          log_info(LOG_PWRCTL, "power-up requested\r\n");
          nextState = POWER_CONFIG;
        }
        else {
          nextState = POWER_OFF;
        }
        break;
      }
      case POWER_L1ON: {
        if (((supply_bitset & supply_ok_mask_L1) != supply_ok_mask_L1) && !ignorefail) {
          failed_mask = (~supply_bitset) & supply_ok_mask_L1;
          printfail(failed_mask, supply_ok_mask_L1, supply_bitset);
          supply_failure(failed_mask);
          disable_ps();
          power_supply_alarm = true;
          nextState = POWER_FAILURE;
        }
        else {
          turn_on_ps_at_prio(f2_enable, f1_enable, 2);
          nextState = POWER_L2ON;
        }

        break;
      }
      case POWER_L2ON: {
        if (((supply_bitset & supply_ok_mask_L2) != supply_ok_mask_L2) && !ignorefail) {
          failed_mask = (~supply_bitset) & supply_ok_mask_L2;
          printfail(failed_mask, supply_ok_mask_L2, supply_bitset);
          supply_failure(failed_mask);
          disable_ps();
          power_supply_alarm = true;
          nextState = POWER_FAILURE;
        }
        else {
          turn_on_ps_at_prio(f2_enable, f1_enable, 3);
          nextState = POWER_L3ON;
        }

        break;
      }
      case POWER_L3ON: { // FIXME allow this transition to fail on Rev2
        // NO ENABLES AT L3. We always go to L4.
        turn_on_ps_at_prio(f2_enable, f1_enable, 4);
        nextState = POWER_L4ON;

        break;
      }
      case POWER_L4ON: {
        if (((supply_bitset & supply_ok_mask_L4) != supply_ok_mask_L4) && !ignorefail) {
          failed_mask = (~supply_bitset) & supply_ok_mask_L4;
          printfail(failed_mask, supply_ok_mask_L4, supply_bitset);
          supply_failure(failed_mask);

          disable_ps();
          power_supply_alarm = true;
          nextState = POWER_FAILURE;
        }
        else {
          turn_on_ps_at_prio(f2_enable, f1_enable, 5);
          nextState = POWER_L5ON;
        }

        break;
      }
#if defined(REV2) || defined(REV3)
      case POWER_L5ON: {
        if (((supply_bitset & supply_ok_mask_L5) != supply_ok_mask_L5) && !ignorefail) {
          failed_mask = (~supply_bitset) & supply_ok_mask_L5;
          printfail(failed_mask, supply_ok_mask_L5, supply_bitset);
          supply_failure(failed_mask);

          disable_ps();
          power_supply_alarm = true;
          nextState = POWER_FAILURE;
        }
        else {
          nextState = POWER_L6ON;
        }

        break;
      }
      case POWER_L6ON: {
        if (((supply_bitset & supply_ok_mask_L6) != supply_ok_mask_L6) && !ignorefail) {
          failed_mask = (~supply_bitset) & supply_ok_mask_L6;
          printfail(failed_mask, supply_ok_mask_L6, supply_bitset);
          supply_failure(failed_mask);

          disable_ps();
          power_supply_alarm = true;
          nextState = POWER_FAILURE;
        }
        else {
          // check 12-ch FF parts from vendors on FPGA1/2
          vTaskDelay(pdMS_TO_TICKS(1000));
          // read the present bits for the firefiles, as well as the 3.8V sel switches.
          // the 3.3V is needed for the 3.8V sel switches.
          readFFpresent();

          (void)ff_map_25gb_parts();
          uint32_t pair_mask_f1 = getFF12Ch25GTxMask(0);        // 25G TX parts, F1
          uint32_t pair_mask_f2 = getFF12Ch25GTxMask(1);        // 25G TX parts, F2
          uint32_t present_mask_f1 = getFF12ChPresentTxMask(0); // any part present, F1
          uint32_t present_mask_f2 = getFF12ChPresentTxMask(1); // any part present, F2

          // Only enable 3.8V for slots that are both present (25G) and wired to 4V0.
          // Fail if: (a) a 25G part has no 4V0 switch (would be underpowered), or
          //          (b) a non-25G part (e.g. 14G) occupies a 4V0-switched slot (would be overpowered).
          // Empty slots with 4V0 switch set are harmless and do not block power-on.
          UBaseType_t ffmask[2] = {f1_ff12xmit_4v0_sel & pair_mask_f1,
                                   f2_ff12xmit_4v0_sel & pair_mask_f2};
          bool mismatch = ((pair_mask_f1 & ~f1_ff12xmit_4v0_sel) != 0) ||
                          ((pair_mask_f2 & ~f2_ff12xmit_4v0_sel) != 0) ||
                          ((present_mask_f1 & f1_ff12xmit_4v0_sel & ~pair_mask_f1) != 0) ||
                          ((present_mask_f2 & f2_ff12xmit_4v0_sel & ~pair_mask_f2) != 0);
          if (!mismatch) {
            int ret = enable_3v8(ffmask, false); // enable v38 (no-op if ffmask is {0,0})
            if (ret != 0) {
              log_error(LOG_PWRCTL, "enable 3v8 failed with %d\r\n", ret);
              disable_ps(); // turn off power
              power_supply_alarm = true;
              nextState = POWER_FAILURE;
            }
            else {
              log_info(LOG_PWRCTL, "enable 3v8\r\n");
              blade_power_ok(true);
              nextState = POWER_ON;
              // load all clocks from EEPROM
              int ret = load_all_clocks();
              if (ret != 0) {
                log_error(LOG_PWRCTL, "load_all_clocks failed with %d\r\n", ret);
                disable_ps(); // turn off power
                power_supply_alarm = true;
                nextState = POWER_FAILURE;
              }
            }
          }
          else {
            log_error(LOG_PWRCTL, "FF 4V0 part check failed: part present without 4V0 switch"
                                  " (f1: sel=%x parts=%x, f2: sel=%x parts=%x), power off\r\n",
                      f1_ff12xmit_4v0_sel, pair_mask_f1, f2_ff12xmit_4v0_sel, pair_mask_f2);
            int ret = enable_3v8(ffmask, true); // disable v38
            if (ret == 0)
              log_info(LOG_PWRCTL, "disable 3v8\r\n");
            else
              log_warn(LOG_PWRCTL, "disable 3v8 failed with %d\r\n", ret);
            disable_ps();
            power_supply_alarm = true;
            nextState = POWER_FAILURE;
          }
        }

        break;
      }
#else
#error "missing states, this will not work"
#endif                                                // REV2
      case POWER_FAILURE: {                           // we go through POWER_OFF state before turning on.
        if (!power_supply_alarm && !external_alarm) { // errors cleared
          nextState = POWER_OFF;
          errbuffer_power_fail_clear();
        }
        else { // still in failed state
          nextState = POWER_FAILURE;
        }
        break;
      }
      default: {
        // configASSERT(1 == 0);
        nextState = POWER_INIT; // shut up debugger
        break;
      }
    }

    // update the ps_state variables, for external display
    // as well as for usage in ensuring the I2C pullups are on.
    supply_bitset = check_ps_oks();
    for (int i = 0; i < N_PS_OKS; i++) {
      if ((1U << i) & supply_bitset) {
        // OK bit is on -- PS is on
        setPSStatus(i, PWR_ON);
      }
      // OK bit is not on and ...
      else if (!((1U << i) & supply_ok_mask)) {
        // ... it should _not_ be on. Disabled intentionally
        setPSStatus(i, PWR_DISABLED);
      }
      else {
        // ... it _should_ be on based on the mask
        switch (currentState) {
          case POWER_OFF:
          case POWER_INIT:
          case POWER_CONFIG:
            // ... but the power state is "off" or
            // we are just initializing / turning on
            setPSStatus(i, PWR_OFF);
            break;
          case POWER_ON:
          case POWER_FAILURE:
            // ... but the power state is is "on," so ...
            if ((1U << i) & failed_mask) {
              // ... either the supply failed
              setPSStatus(i, PWR_FAILED);
            }
            else {
              // ... or it's just off because there was a power failure,
              // but this supply is not the root cause.
              setPSStatus(i, PWR_OFF);
            }
            break;
          default:
            break;
        }
      }
    }
    if (currentState != nextState) {
      log_debug(LOG_PWRCTL, "%s: change from state %s to %s\r\n", pcTaskGetName(NULL),
                power_system_state_names[currentState], power_system_state_names[nextState]);
      if (nextState == POWER_FAILURE) {
        log_info(LOG_PWRCTL, "entering POWER_FAILURE from %s\r\n",
                 power_system_state_names[currentState]);
        power_diag.fail_step = (uint16_t)currentState;
      }
      else if (currentState == POWER_FAILURE)
        log_info(LOG_PWRCTL, "leaving POWER_FAILURE, alarms cleared\r\n");
      const LedMsg_t *led_msg = NULL;
      if (nextState == POWER_OFF)
        led_msg = &LED_STATUS_PS_OFF;
      else if (nextState == POWER_L1ON)
        led_msg = &LED_STATUS_PS_LOADING;
      else if (nextState == POWER_ON)
        led_msg = &LED_STATUS_NORMAL;
      else if (nextState == POWER_FAILURE && !external_alarm)
        led_msg = &LED_STATUS_PS_FAULT;
      if (led_msg != NULL)
        xQueueSendToBack(xLedQueue, led_msg, pdMS_TO_TICKS(10));
    }
    if (nextState == POWER_OFF || nextState == POWER_FAILURE)
      powerdown_pending = false; // supplies are off: any requested cycle has happened
    currentState = nextState;

    // Publish a new MC page 0x01 snapshot only when its contents change. A
    // remote read takes longer than this task's period, so incrementing
    // generation unconditionally would prevent any coherent read completing.
    uint8_t supply_states[N_PS_OKS];
    bool snapshot_changed =
        power_snapshot.fsm_state != (uint8_t)currentState ||
        power_snapshot.blade_power_en != blade_power_enable ||
        power_snapshot.cli_inhibit != cli_powerdown_request ||
        power_snapshot.progcom_inhibit != progcom_inhibit_request ||
        power_snapshot.fault_latch != power_supply_alarm ||
        power_snapshot.alarm_shutdown_latch != external_alarm ||
        power_snapshot.f1_enable != f1_enable || power_snapshot.f2_enable != f2_enable ||
        power_snapshot.live_mask != supply_bitset ||
        power_snapshot.expected_mask != supply_ok_mask ||
        power_snapshot.software_ignore_mask != ignore_mask ||
        power_snapshot.failed_mask != failed_mask;
    for (int i = 0; i < N_PS_OKS; ++i) {
      supply_states[i] = (uint8_t)getPSStatus(i);
      if (power_snapshot.supply_states[i] != supply_states[i])
        snapshot_changed = true;
    }

    if (snapshot_changed) {
      taskENTER_CRITICAL();
      power_snapshot.generation++; // odd
      power_snapshot.fsm_state = (uint8_t)currentState;
      power_snapshot.blade_power_en = blade_power_enable;
      power_snapshot.cli_inhibit = cli_powerdown_request;
      power_snapshot.progcom_inhibit = progcom_inhibit_request;
      power_snapshot.fault_latch = power_supply_alarm;
      power_snapshot.alarm_shutdown_latch = external_alarm;
      power_snapshot.f1_enable = f1_enable;
      power_snapshot.f2_enable = f2_enable;
      power_snapshot.live_mask = supply_bitset;
      power_snapshot.expected_mask = supply_ok_mask;
      power_snapshot.software_ignore_mask = ignore_mask;
      power_snapshot.failed_mask = failed_mask;
      for (int i = 0; i < N_PS_OKS; ++i)
        power_snapshot.supply_states[i] = supply_states[i];
      power_snapshot.generation++; // even
      taskEXIT_CRITICAL();
    }

    // monitor stack usage for this task
    static UBaseType_t vv = 4096;
    CHECK_TASK_STACK_USAGE(vv);

    // disable_ps() can take longer than one period; resync instead of running catch-up passes
    // back-to-back, which would re-enable and check PG with no time in between
    // wait here for the x msec, where x is 2nd argument below.
    // Beware of integer truncation and a 100 Hz tick rate when setting the delay time
    if (xTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(30)) == pdFALSE) {
      vTaskDelay(pdMS_TO_TICKS(30));
      xLastWakeTime = xTaskGetTickCount();
    }
  }
}
