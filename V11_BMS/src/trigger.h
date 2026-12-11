/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef TRIGGER_H_
#define TRIGGER_H_

#include <stdbool.h>
#include <stdint.h>

/* Update the request from one debounced sample. The firmware clock skips 0
 * on wrap. Only the BMS main loop calls these functions. */
bool trigger_update(bool pressed, bool enabled, uint32_t now_ms);

/* Discard any latched request and synchronize with the current pin level. */
void trigger_reset(bool pressed);

#endif
