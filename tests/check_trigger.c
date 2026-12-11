/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include "trigger.h"

int main(void)
{
#if TRIGGER_TOGGLE_MODE == 0
  assert(!trigger_update(false, false, 1));
  assert(trigger_update(true, false, 2)); /* legacy raw level, gated by BMS */
  assert(trigger_update(true, true, 3));
  assert(!trigger_update(false, true, 4));
#elif TRIGGER_TOGGLE_MODE == 1
  trigger_reset(false);
  assert(trigger_update(true, true, 100)); /* press-to-toggle */
  assert(trigger_update(false, true, 150));
  assert(!trigger_update(true, true, 200));
  assert(!trigger_update(false, true, 250));
  assert(trigger_update(true, true, 300));
  assert(trigger_update(true, true, 1299));
  assert(!trigger_update(true, true, 1300)); /* legacy 1 s hold */
  assert(!trigger_update(true, false, 1310));
  assert(!trigger_update(true, true, 1320));
  assert(!trigger_update(false, true, 1330));
  assert(trigger_update(true, true, 1340));
  trigger_reset(true);
  assert(!trigger_update(true, true, 1350));

  trigger_reset(false);
  assert(trigger_update(true, true, UINT32_MAX - 100u));
  assert(trigger_update(true, true, 899));
  assert(!trigger_update(true, true, 900)); /* clock skips 0 */
#endif
  return 0;
}
