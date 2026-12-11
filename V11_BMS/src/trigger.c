/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "trigger.h"
#include "config.h"

#if TRIGGER_TOGGLE_MODE == 1 || TRIGGER_TOGGLE_MODE == 2
static struct
{
  bool latched;
  bool previous_pressed;
  uint32_t pressed_at;
#if TRIGGER_TOGGLE_MODE == 2
  bool armed;
#endif
} trigger;

static uint32_t elapsed_ms(uint32_t now, uint32_t then)
{
  return (now - then) - (now < then);  /* the firmware clock skips zero */
}
#elif TRIGGER_TOGGLE_MODE != 0
#error "Unsupported TRIGGER_TOGGLE_MODE"
#endif

void trigger_reset(bool pressed)
{
#if TRIGGER_TOGGLE_MODE == 1 || TRIGGER_TOGGLE_MODE == 2
  trigger.latched = false;
  trigger.previous_pressed = pressed;
#if TRIGGER_TOGGLE_MODE == 2
  trigger.armed = false;
#endif
#else
  (void)pressed;
#endif
}

bool trigger_update(bool pressed, bool enabled, uint32_t now_ms)
{
#if TRIGGER_TOGGLE_MODE == 1
  if (!enabled)
    trigger_reset(pressed);
  else if (pressed && !trigger.previous_pressed)
  {
    trigger.latched = !trigger.latched;
    trigger.pressed_at = now_ms;
  }
  else if (pressed && trigger.latched &&
           (trigger.pressed_at == 0 || elapsed_ms(now_ms, trigger.pressed_at) >= 1000u))
  {
    trigger.latched = false;
  }

  trigger.previous_pressed = pressed;
  return trigger.latched;
#elif TRIGGER_TOGGLE_MODE == 2
  if (!enabled)
  {
    trigger_reset(pressed);
    return false;
  }

  /* Require a release sampled while enabled before accepting a new edge.
   * In particular, a release on the dock must never look like a short tap. */
  if (!trigger.armed)
  {
    if (!pressed)
    {
      trigger.armed = true;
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
  (void)enabled;   /* legacy momentary mode returns the raw input */
  (void)now_ms;
  return pressed;
#endif
}
