/*
 * Host fixture for the actual BMS trigger and motor-request handlers.
 * No ADC, protocol transport, interrupts, FETs or motor are driven.
 */
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "trigger.h"

#define SERIAL_DEBUG 0
#define BMS_PRINT(...) ((void)0)
#define IDLE_TIME 120
#define CELL_IMBALANCE_FAULT_MV 100
#define CELL_IMBALANCE_DEBOUNCE 3

typedef uint32_t sw_timer;
enum BMS_STATE { BMS_IDLE, BMS_CHARGER_CONNECTED, BMS_CHARGING,
                 BMS_CHARGER_UNPLUGGED, BMS_VACUUM_RUNNING, BMS_FAULT, BMS_SLEEP };
enum BMS_ERROR_CODE { BMS_ERR_NONE, BMS_ERR_I2C_FAIL, BMS_ERR_CELL_IMBALANCE };
enum input { DIO_TRIGGER_PRESSED, DIO_CHARGER_CONNECTED };

static volatile enum BMS_STATE bms_state;
static volatile enum BMS_ERROR_CODE bms_error;
static volatile bool bms_fault_pending;
static bool force_sleep;
static sw_timer bms_timer;

/* One event per blocking handler call; simulated delays advance the clock. */
static uint32_t now_ms, event_ms, sleep_ms;
static bool pressed, docked, connected, safe, motor_request, fault_before_start;
static unsigned motor_on_count, motor_off_count;
static void (*event)(void);
static void bms_force_fault(enum BMS_ERROR_CODE code);

static bool dio_read(enum input pin)
{
  return pin == DIO_TRIGGER_PRESSED ? pressed : docked;
}
static bool dsn_prot_get_vacuum_connected(void) { return connected; }
static bool dsn_prot_get_sleep_flag(void) { return now_ms >= sleep_ms; }
static void dsn_prot_set_trigger(bool value)
{
  motor_request = value;
  if (value)
    ++motor_on_count;
  else
    ++motor_off_count;
}
static void system_interrupt_enter_critical_section(void)
{
  if (fault_before_start)
  {
    fault_before_start = false;
    bms_force_fault(BMS_ERR_I2C_FAIL);
  }
}
static void system_interrupt_leave_critical_section(void) {}
static uint32_t sw_timer_now_ms(void) { return now_ms; }
static void sw_timer_start(sw_timer *timer) { *timer = now_ms; }
static void sw_timer_stop(sw_timer *timer) { *timer = 0; }
static bool sw_timer_is_elapsed(sw_timer *timer, uint32_t ms)
{
  return *timer == 0 || now_ms - *timer >= ms;
}
static void sw_timer_delay_ms(uint32_t ms)
{
  now_ms += ms;
  assert(now_ms < 5000); /* Bound an unexpected loop. */
  if (event != NULL && now_ms >= event_ms)
  {
    void (*dispatch)(void) = event;
    event = NULL;
    dispatch();
  }
}
static void leds_blink_leds(uint32_t ms) { (void)ms; }
static void leds_off(void) {}
static void wdt_reset_count(void) {}
static bool bms_is_safe_to_discharge(void) { return safe; }
static bool bms_is_safe_to_charge(uint16_t threshold, bool *full)
{
  (void)threshold;
  assert(full == NULL);
  return true;
}
static bool bms_set_discharge_enabled(bool enabled) { assert(enabled); return true; }
static bool bms_get_cell_spread_mv(uint16_t *spread) { *spread = 0; return true; }

/* Filled by test_trigger.py from bms.c, without reimplementing its decisions. */
#include "bms_trigger_handlers.inc"

static void press(void) { pressed = true; }
static void release(void) { pressed = false; }
static void disconnect(void) { connected = false; }
static void dock(void) { docked = true; }

static void reset(void)
{
  now_ms = 1;
  sleep_ms = UINT32_MAX;
  event = NULL;
  bms_state = BMS_IDLE;
  bms_error = BMS_ERR_NONE;
  bms_fault_pending = false;
  pressed = docked = motor_request = fault_before_start = false;
  connected = safe = true;
  motor_on_count = motor_off_count = 0;
  sw_timer_stop(&bms_timer);
  trigger_reset(false);
}

static void arrange_event(uint32_t delay, void (*callback)(void))
{
  event_ms = now_ms + delay;
  event = callback;
}

static void start_from_idle(void)
{
  bms_state = BMS_IDLE;
  arrange_event(350, press);
  bms_handle_idle();
  assert(bms_state == BMS_VACUUM_RUNNING);
  assert(!motor_request);
}

static void check_dock(bool held_on_undock)
{
  reset();
  /* First get a healthy motor request, then plug in while the button is down. */
  start_from_idle();
  arrange_event(60, dock);
  bms_handle_vacuum_running();
  assert(!motor_request && motor_on_count == 1 && motor_off_count == 1);
  assert(bms_state == BMS_IDLE);
  release();
  bms_handle_idle();
  assert(bms_state == BMS_CHARGER_CONNECTED);
  bms_handle_charger_connected();
  assert(bms_state == BMS_CHARGING && !motor_request);

  /* Physical gesture while docked; charging loop itself is not in this fixture. */
  press();
  if (!held_on_undock)
    release();
  docked = false;
  bms_state = BMS_CHARGER_UNPLUGGED;
  bms_handle_charger_unplugged();
  sleep_ms = now_ms + 400;
  bms_handle_idle();
  assert(bms_state == BMS_SLEEP && !motor_request && motor_on_count == 1);

  release();
  sleep_ms = UINT32_MAX;
  start_from_idle();
  arrange_event(420, release);
  bms_handle_vacuum_running();
  assert(!motor_request && motor_on_count == 2 && bms_state == BMS_IDLE);
}

static void check_held_reconnect(void)
{
  reset();
  start_from_idle();
  arrange_event(60, disconnect);
  bms_handle_vacuum_running();
  assert(!motor_request && motor_on_count == 1 && bms_state == BMS_IDLE);
  assert(pressed);

  connected = true;
  sleep_ms = now_ms + 400;
  bms_handle_idle();
  assert(bms_state == BMS_SLEEP && !motor_request && motor_on_count == 1);
}

static void press_to_stop(void)
{
  assert(motor_request && motor_off_count == 0);
  press();
  arrange_event(60, release);
}

static void release_short_then_press_again(void)
{
  assert(motor_request);
  release();
  arrange_event(180, press_to_stop);
}

static void check_short_tap(void)
{
  reset();
  start_from_idle();
  arrange_event(60, release_short_then_press_again);
  bms_handle_vacuum_running();
  assert(!motor_request && motor_on_count == 1 && motor_off_count == 1);
  assert(bms_state == BMS_IDLE && !pressed);
}

static void check_fault_at_start(void)
{
  reset();
  start_from_idle();
  fault_before_start = true;
  bms_handle_vacuum_running();
  assert(bms_fault_pending && bms_state == BMS_FAULT && bms_error == BMS_ERR_I2C_FAIL);
  assert(!motor_request && motor_on_count == 0 && motor_off_count == 1);
}

int main(void)
{
  check_dock(false);
  check_dock(true);
  check_held_reconnect();
  check_short_tap();
  check_fault_at_start();
  return 0;
}
