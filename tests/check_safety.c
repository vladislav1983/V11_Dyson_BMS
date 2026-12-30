/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#define ASF_H
#include "bq7693.h"

#define BMS_PRINT(...) ((void)0)
#define system_interrupt_enter_critical_section() ((void)0)
#define system_interrupt_leave_critical_section() ((void)0)
#define port_pin_set_output_level(pin, level) ((void)0)

typedef uint32_t sw_timer;
static uint32_t now_ms = 1;
static sw_timer sys_stat_timer;
static bool bms_fault_pending, process_bms_interrupt, cc_resync_pending;
static int32_t current_mA, current_filt_mA, current_filt_sum_mA, cc_uah_remainder_q15;
static int16_t pack_temperature;
static uint8_t sys_stat_faults, status;
static unsigned samples;
static bool fail_ack, charge_on, discharge_on;
static uint16_t cells[7] = {3500,3500,3500,3500,3500,3500,3500};

static void sw_timer_start(sw_timer *timer) { *timer = now_ms; }
static bool sw_timer_is_elapsed(sw_timer *timer, uint32_t ms) { return !*timer || now_ms - *timer >= ms; }
static bool bms_read_temperature(int16_t *value) { *value = 250; return true; }
uint16_t *bq7693_get_cell_voltages(void) { return cells; }
bool bq7693_enable_charge(void) { charge_on = true; return true; }
bool bq7693_enable_discharge(void) { discharge_on = true; return true; }
bool bq7693_disable_charge(void) { charge_on = false; return true; }
bool bq7693_disable_discharge(void) { discharge_on = false; return true; }

bool bq7693_read_register(uint8_t addr, size_t len, uint8_t *buf)
{
  assert(addr == SYS_STAT && len == 1);
  *buf = status;
  return true;
}

bool bq7693_write_register(uint8_t addr, uint8_t value)
{
  assert(addr == SYS_STAT);

  if (fail_ack)
    return false;

  status &= ~value;
  return true;
}

bool bq7693_read_cc(int16_t *value)
{
  ++samples;
  *value = 100;
  return true;
}

#include "safety.inc"

static void check_status(void)
{
  eeprom_data.total_pack_capacity = 3600000;
  status = STAT_SCD;
  bms_interrupt_callback();
  bms_interrupt_process();
  assert(!status && samples == 0);

  // simulate a lost edge while a previous alert is being serviced
  status = STAT_CC_READY;
  now_ms += 200;
  bms_interrupt_process();
  assert(samples == 1 && !status && eeprom_data.current_charge_level == 58);
  assert(!bms_is_safe_to_charge(0, NULL) && bms_error == BMS_ERR_SHORTCIRCUIT);
  assert(bms_is_safe_to_discharge());

  // an alert between the safety check and the enable must block the FET
  status = STAT_OCD;
  assert(!bms_set_discharge_enabled(true) && !discharge_on);
  assert(bms_is_safe_to_charge(0, NULL));
  status = STAT_OV;
  assert(!bms_set_charge_enabled(true) && !charge_on);

  status = STAT_CC_READY | STAT_UV;
  fail_ack = true;
  bms_interrupt_callback();
  bms_interrupt_process();
  assert(cc_resync_pending && bms_fault_pending && samples == 2);
  assert(!bms_resync_cc());
  fail_ack = false;
  bms_interrupt_process();
  assert(bms_resync_cc() && status == STAT_UV);
  bms_interrupt_process();
  assert(samples == 2 && !status);
  bms_fault_pending = false;
  assert(!bms_is_safe_to_discharge() && bms_error == BMS_ERR_UNDERVOLTAGE);

  status = STAT_OVRD_ALERT;
  assert(!bms_is_safe_to_discharge() && bms_error == BMS_ERR_I2C_FAIL);
  status = STAT_OVRD_ALERT | STAT_CC_READY;
  bms_interrupt_callback();
  bms_interrupt_process();
  assert(!status && samples == 3);
  assert(!bms_is_safe_to_charge(0, NULL) && bms_error == BMS_ERR_I2C_FAIL);
  assert(bms_is_safe_to_charge(0, NULL));
  status = STAT_OVRD_ALERT;
  assert(!bms_set_charge_enabled(true) && !charge_on);
  assert(bms_is_safe_to_discharge());
  status = STAT_OVRD_ALERT;
  assert(!bms_set_discharge_enabled(true) && !discharge_on);
}

int main(void)
{
  check_status();
  puts("BMS safety: PASS");
  return 0;
}
