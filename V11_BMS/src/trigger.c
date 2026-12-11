/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "trigger.h"
#include "config.h"

#if TRIGGER_TOGGLE_MODE == 1
static struct
{
  bool latched;
  bool previous_pressed;
  uint32_t pressed_at;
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
#if TRIGGER_TOGGLE_MODE == 1
  trigger.latched = false;
  trigger.previous_pressed = pressed;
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
#else
  (void)enabled;   /* legacy momentary mode returns the raw input */
  (void)now_ms;
  return pressed;
#endif
}
