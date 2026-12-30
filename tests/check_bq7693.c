/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#define ASF_H
#include "bq7693.h"

#define STATUS_OK 0
#define I2C_MASTER_INACTIVE_TIMEOUT_DISABLED 0
#define PINMUX_PA16C_SERCOM1_PAD0 0
#define PINMUX_PA17C_SERCOM1_PAD1 1
#define i2c_master_get_config_defaults(config) ((void)0)
#define i2c_master_enable(module) ((void)0)
#define i2c_master_init(module, port, config) ((config)->inactive_timeout != I2C_MASTER_INACTIVE_TIMEOUT_DISABLED)
#define system_interrupt_is_enabled(irq) eic_enabled
#define system_interrupt_enable(irq) (eic_enabled = true)
#define system_interrupt_disable(irq) (eic_enabled = false)

struct i2c_master_module { int unused; };
struct i2c_master_config
{
  int buffer_timeout, unknown_bus_state_timeout, inactive_timeout;
  int pinmux_pad0, pinmux_pad1, scl_low_timeout;
};
struct i2c_master_packet
{
  unsigned address, data_length;
  uint8_t *data;
};

static bool eic_enabled;
static unsigned writes, reads, failures, bad_crc;

static int i2c_master_write_packet_wait(struct i2c_master_module *module, struct i2c_master_packet *packet)
{
  assert(module && !eic_enabled && packet->address == BQ7693_ADDR);
  return ++writes <= failures;
}

static int i2c_master_read_packet_wait(struct i2c_master_module *module, struct i2c_master_packet *packet)
{
  assert(module && !eic_enabled && packet->address == BQ7693_ADDR);
  ++reads;
  packet->data[0] = 0x77;  // CRC of the read address, followed by a zero CRC
  packet->data[1] = 0;

  if (packet->data_length == 4)
  {
    packet->data[2] = 0;
    packet->data[3] = reads <= bad_crc;
  }

  return STATUS_OK;
}

#include "bq7693.c"

int main(void)
{
  uint8_t data[2] = { 1, 2 };
  failures = 10;
  assert(!bq7693_init() && writes == 3);
  assert(!bq7693_enable_charge() && !bq7693_enable_discharge());
  assert(!eic_enabled);
  failures = 0;
  assert(bq7693_init());
  // the simulated register still reports both FETs on despite a write ACK
  assert(!bq7693_disable_charge() && !bq7693_disable_discharge());

  eic_enabled = true;
  writes = reads = 0;
  bad_crc = 3;
  assert(!bq7693_read_register(CC_HI_BYTE, 2, data));
  assert(data[0] == 1 && data[1] == 2);
  assert(writes == 3 && reads == 3 && eic_enabled);

  writes = reads = 0;
  bad_crc = 1;
  failures = 1;
  assert(bq7693_read_register(CC_HI_BYTE, 2, data));
  assert(writes == 3 && reads == 2 && eic_enabled);
  assert(data[0] == 0x77 && data[1] == 0);

  writes = 0;
  failures = 10;
  assert(!bq7693_write_register(SYS_STAT, STAT_CC_READY) && writes == 1);
  assert(!bq7693_write_register(SYS_CTRL1, 0x01) && writes == 2);
  assert(!bq7693_write_register(SYS_CTRL2, 0) && writes == 5 && eic_enabled);
  failures = 0;
  assert(bq7693_enter_sleep_mode());
  assert(!bq7693_enable_charge() && !bq7693_enable_discharge());
  puts("BQ7693 transfers: PASS");
  return 0;
}
