/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#define ASF_H
#include "bq7693.h"
#include "trigger.h"

#define BMS_PRINT(...) ((void)0)
#define system_interrupt_enter_critical_section() ((void)0)
#define system_interrupt_leave_critical_section() ((void)0)
#define port_pin_set_output_level(pin, level) ((void)0)
#define leds_on() ((void)0)
#define leds_off() ((void)0)
#define leds_blink_leds_num(...) ((void)0)
#define wdt_reset_count() ((void)0)
#define eeprom_write() 0
#define eeprom_write_defaults() 0
#define leds_sequence() ((void)0)
#define serial_debug_send_message(message) ((void)0)
#define SYSTEM_RESET_CAUSE_SOFTWARE 0x40

typedef uint32_t sw_timer;
static uint32_t now_ms = 1;
static sw_timer sys_stat_timer;
static bool bms_fault_pending, process_bms_interrupt, cc_resync_pending;
static int32_t current_mA, current_filt_mA, current_filt_sum_mA, cc_uah_remainder_q15;
static int16_t pack_temperature;
static uint8_t sys_stat_faults, status;
static unsigned samples;
static bool fail_ack, charge_on, discharge_on;
enum input { DIO_TRIGGER_PRESSED, DIO_CHARGER_CONNECTED };
static bool pressed, docked, motor_request, press_during_fault;
static bool fail_shutdown;
static bool eeprom_valid = true;
static bool wdt_active, pins_active, ship_accepted;
static unsigned reset_cause, resets, wait_after_ship;
static void pins_init(void) { pins_active = true; }
static void pins_deinit(void) { pins_active = false; }
static void bms_wdt_init(void) { wdt_active = true; }
static void bms_wdt_deinit(void) { wdt_active = false; }
static void delay_ms(unsigned ms) { wait_after_ship += ms; }
static unsigned system_get_reset_cause(void) { return reset_cause; }
static void NVIC_SystemReset(void) { ++resets; }
bool bq7693_enter_sleep_mode(void)
{
  assert(!charge_on && !discharge_on && !wdt_active && !pins_active);
  wait_after_ship = 0;
  return ship_accepted;
}

static bool eeprom_is_ready(void) { return eeprom_valid; }
static uint16_t cells[7] = {3500,3500,3500,3500,3500,3500,3500};

static void sw_timer_start(sw_timer *timer) { *timer = now_ms; }
static bool sw_timer_is_started(sw_timer *timer) { return *timer != 0; }
static uint32_t sw_timer_now_ms(void) { return now_ms; }
static void sw_timer_delay_ms(uint32_t ms)
{
  now_ms += ms;
  assert(now_ms <= FAULT_SLEEP_TIMEOUT_MS + 100);

  if (press_during_fault)
    pressed = true;

  if (now_ms > 6000)
    docked = false;
}

static bool dio_read(enum input pin) { return pin == DIO_TRIGGER_PRESSED ? pressed : docked; }
static bool dsn_prot_get_vacuum_connected(void) { return true; }
static void dsn_prot_set_trigger(bool value) { motor_request = value; }
static bool sw_timer_is_elapsed(sw_timer *timer, uint32_t ms) { return !*timer || now_ms - *timer >= ms; }
static bool bms_read_temperature(int16_t *value) { *value = 250; return true; }
uint16_t *bq7693_get_cell_voltages(void) { return cells; }
bool bq7693_enable_charge(void) { charge_on = true; return true; }
bool bq7693_enable_discharge(void) { discharge_on = true; return true; }
bool bq7693_disable_charge(void) { charge_on = false; return true; }
bool bq7693_disable_discharge(void) { discharge_on = fail_shutdown; return !fail_shutdown; }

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

static void check_hybrid_recovery(bool hold)
{
  now_ms = 1;
  bms_state = BMS_IDLE;
  pressed = false;
  trigger_reset(false);
  assert(!bms_trigger_active());
  pressed = true;
  assert(bms_trigger_active());
  now_ms += 50;
  pressed = false;
  motor_request = bms_trigger_active();
  assert(motor_request);
  press_during_fault = hold;
  bms_force_fault(BMS_ERR_OVERCURRENT);
  bms_handle_fault();
  assert(bms_state == BMS_IDLE && !motor_request && !bms_trigger_active());
  pressed = false;
  assert(!bms_trigger_active());
  pressed = true;
  assert(bms_trigger_active());
  docked = true;
  assert(!bms_trigger_active());
  docked = false;
  assert(!bms_trigger_active());
  pressed = press_during_fault = false;
}

static void check_fault_escalation(void)
{
  bms_force_fault(BMS_ERR_CELL_IMBALANCE);
  bms_fault_pending = false;
  bms_force_fault(BMS_ERR_I2C_FAIL);
  assert(bms_error == BMS_ERR_CELL_IMBALANCE && bms_fault_pending);
  bms_fault_pending = false;
  assert(bms_leave_fault(BMS_IDLE));

  now_ms = 1;
  docked = fail_shutdown = true;
  bms_force_fault(BMS_ERR_OVERCURRENT);
  bms_handle_fault();
  assert(bms_state == BMS_SLEEP && bms_error == BMS_ERR_I2C_FAIL && !motor_request);
  assert(now_ms >= FAULT_SLEEP_TIMEOUT_MS);
  fail_shutdown = false;

  now_ms = 1;
  status = STAT_DEVICE_XREADY;
  bms_force_fault(BMS_ERR_OVERCURRENT);
  bms_handle_fault();
  assert(bms_fault_pending && bms_error == BMS_ERR_I2C_FAIL);
  bms_force_fault(BMS_ERR_UNDERVOLTAGE);
  assert(!bms_leave_fault(BMS_IDLE));
  assert(bms_state == BMS_FAULT && bms_error == BMS_ERR_I2C_FAIL);
}

static void check_ship(void)
{
  bms_fault_pending = false;
  bms_state = BMS_SLEEP;
  ship_accepted = true;
  bms_handle_sleep();
  assert(wait_after_ship == 1000 && resets == 1);
  reset_cause = SYSTEM_RESET_CAUSE_SOFTWARE;
  bms_handle_sleep();
  assert(resets == 1 && pins_active && wdt_active);
  assert(bms_fault_pending && bms_error == BMS_ERR_I2C_FAIL);
  bms_fault_pending = false;
  reset_cause = 0;
  ship_accepted = false;
  bms_handle_sleep();
  assert(resets == 1 && pins_active && wdt_active && bms_fault_pending);
  bms_fault_pending = false;
  wait_after_ship = 42;
  fail_shutdown = true;
  bms_handle_sleep();
  assert(wait_after_ship == 42 && wdt_active && bms_fault_pending);
}

int main(void)
{
  check_status();
  check_hybrid_recovery(false);
  check_hybrid_recovery(true);
  check_fault_escalation();
  bms_fault_pending = false;
  eeprom_valid = false;
  assert(!bms_is_safe_to_charge(0, NULL) && bms_error == BMS_ERR_EEPROM_FAIL);
  assert(!bms_is_safe_to_discharge() && bms_error == BMS_ERR_EEPROM_FAIL);
  check_ship();
  puts("BMS safety: PASS");
  return 0;
}
