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
#elif TRIGGER_TOGGLE_MODE == 2
  assert(!trigger_update(true, true, 1)); /* held at startup */
  assert(!trigger_update(false, true, 10));
  assert(trigger_update(true, true, 100));
  assert(trigger_update(false, true, 499)); /* short tap latches */
  assert(trigger_update(false, true, 500));
  assert(trigger_update(true, true, 510));
  assert(!trigger_update(false, true, 520)); /* second tap unlatches */
  assert(trigger_update(true, true, 600));
  assert(trigger_update(true, true, 999));
  assert(!trigger_update(false, true, 1000)); /* exact long-press boundary */

  assert(trigger_update(true, true, 1100));
  assert(trigger_update(false, true, 1150)); /* latch before docking */
  assert(!trigger_update(false, false, 1200)); /* docking drops request */
  assert(!trigger_update(true, false, 1250)); /* press while docked */
  assert(!trigger_update(false, false, 1300)); /* release while docked */
  assert(!trigger_update(false, true, 1350)); /* undock: still off */
  assert(trigger_update(true, true, 1400)); /* fresh press */

  assert(!trigger_update(true, false, 1450)); /* disconnect while held */
  assert(!trigger_update(true, true, 1500)); /* reconnect while held */
  assert(!trigger_update(false, true, 1550)); /* not a short tap */
  assert(trigger_update(true, true, 1600));
  trigger_reset(true);                       /* explicit fault/sleep reset */
  assert(!trigger_update(true, true, 1650));
  assert(!trigger_update(false, true, 1700));
  assert(trigger_update(true, true, 1750));

  trigger_reset(false);
  assert(!trigger_update(false, true, UINT32_MAX - 100u));
  assert(trigger_update(true, true, UINT32_MAX - 50u));
  assert(!trigger_update(false, true, 350)); /* 400 ticks, skips 0 */
#endif
  return 0;
}
