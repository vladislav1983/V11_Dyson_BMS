/*
 * trigger.c
 *
 * Created: 11-Dec-26
 * Author : Vladislav Gyurov
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

/*-----------------------------------------------------------------------------
    INCLUDE FILES
-----------------------------------------------------------------------------*/
#include "trigger.h"
#include "config.h"

/*-----------------------------------------------------------------------------
    DEFINITION OF GLOBAL VARIABLES
-----------------------------------------------------------------------------*/

/*-----------------------------------------------------------------------------
    DEFINITION OF GLOBAL CONSTANTS
-----------------------------------------------------------------------------*/

/*-----------------------------------------------------------------------------
    DECLARATION OF LOCAL MACROS/#DEFINES
-----------------------------------------------------------------------------*/
#if TRIGGER_TOGGLE_MODE != 0 && TRIGGER_TOGGLE_MODE != 2
#error "TRIGGER_TOGGLE_MODE must be 0 (momentary) or 2 (hybrid)"
#endif

/*-----------------------------------------------------------------------------
    DEFINITION OF LOCAL TYPES
-----------------------------------------------------------------------------*/
#if TRIGGER_TOGGLE_MODE == 2
typedef struct
{
  bool     latched;
  bool     previous_pressed;
  uint32_t pressed_at;
  bool     armed;
} trigger_state_t;
#endif

/*-----------------------------------------------------------------------------
    DEFINITION OF LOCAL VARIABLES
-----------------------------------------------------------------------------*/
#if TRIGGER_TOGGLE_MODE == 2
static trigger_state_t trigger;
#endif

/*-----------------------------------------------------------------------------
    DEFINITION OF LOCAL CONSTANTS
-----------------------------------------------------------------------------*/

/*-----------------------------------------------------------------------------
    DEFINITION OF LOCAL FUNCTIONS PROTOTYPES
-----------------------------------------------------------------------------*/
#if TRIGGER_TOGGLE_MODE == 2
static uint32_t elapsed_ms(uint32_t now, uint32_t then);
#endif

/*-----------------------------------------------------------------------------
    DEFINITION OF GLOBAL FUNCTIONS
-----------------------------------------------------------------------------*/

/**
 * @brief clear the latched motor request and synchronise with the trigger input
 *
 * hybrid mode requires a release while enabled before accepting a new press
 *
 * @param pressed  current debounced trigger level
 */
void trigger_reset(bool pressed)
{
#if TRIGGER_TOGGLE_MODE == 2
  trigger.latched          = false;
  trigger.previous_pressed = pressed;
  trigger.armed            = false;
#else
  (void)pressed;
#endif
}

/**
 * @brief update the motor request from one debounced trigger sample
 *
 * momentary mode follows the input, hybrid mode toggles on a short tap
 * and stops on release after a long press
 *
 * @param pressed  current debounced trigger level
 * @param enabled  allow hybrid operation, ignored in momentary mode
 * @param now_ms   current tick from sw_timer_now_ms()
 * @return true if the trigger requests motor operation
 */
bool trigger_update(bool pressed, bool enabled, uint32_t now_ms)
{
#if TRIGGER_TOGGLE_MODE == 2
  if (!enabled)
  {
    trigger_reset(pressed);
    return false;
  }

  // a release on the dock must never count as a short tap
  if (!trigger.armed)
  {
    if (!pressed)
    {
      trigger.armed            = true;
      trigger.previous_pressed = false;
    }
    return false;
  }

  if (pressed && !trigger.previous_pressed)
    trigger.pressed_at = now_ms;
  else if (!pressed && trigger.previous_pressed)
  {
    if (elapsed_ms(now_ms, trigger.pressed_at) < TRIGGER_HYBRID_HOLD_MS)
      trigger.latched = !trigger.latched;
    else
      trigger.latched = false;
  }

  trigger.previous_pressed = pressed;
  return pressed || trigger.latched;
#else
  (void)enabled;
  (void)now_ms;
  return pressed;
#endif
}

/*-----------------------------------------------------------------------------
    DEFINITION OF LOCAL FUNCTIONS
-----------------------------------------------------------------------------*/
#if TRIGGER_TOGGLE_MODE == 2
/**
 * @brief calculate the hold time, accounting for the clock skipping zero on wrap
 * @param now   current tick in ms
 * @param then  tick at the start of the press in ms
 * @return elapsed time in ms
 */
static uint32_t elapsed_ms(uint32_t now, uint32_t then)
{
  return (now - then) - (now < then);
}
#endif

/*-----------------------------------------------------------------------------
    END OF MODULE
-----------------------------------------------------------------------------*/
