/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define ASF_H
#include "config.h"
#include "crc.c"

#define NVMCTRL_PAGE_SIZE 64u
#define EEPROM_PAGE_SIZE 60u
#define FLASH_SIZE 32768u
#define leds_blink_leds(ms) ((void)0)
#define eeprom_fuses_set() ((void)0)
enum status_code { STATUS_OK, STATUS_ERR_NO_MEMORY, STATUS_ERR_BAD_FORMAT, STATUS_ERR_IO };
struct nvm_parameters { uint32_t eeprom_number_of_pages; };
static enum status_code init_result;
static uint8_t flash[1024], page_zero[EEPROM_PAGE_SIZE];
static bool fail_read, drop_write;
static unsigned erases, writes;
int eeprom_read(void);
int eeprom_write(void);

static void nvm_get_parameters(struct nvm_parameters *p) { p->eeprom_number_of_pages = 16; }
static int nvm_read_buffer(uint32_t addr, uint8_t *page, size_t size)
{
  assert(addr >= FLASH_SIZE - sizeof(flash) && addr + size <= FLASH_SIZE);
  memcpy(page, flash + (addr - (FLASH_SIZE - sizeof(flash))), size);
  return fail_read ? STATUS_ERR_IO : STATUS_OK;
}

static enum status_code eeprom_emulator_init(void) { return init_result; }
static void eeprom_emulator_erase_memory(void)
{
  ++erases;
  init_result = STATUS_OK;
  memset(page_zero, 0xff, sizeof(page_zero));
}

static int eeprom_emulator_read_page(unsigned index, uint8_t *data)
{
  assert(index == 0);
  memcpy(data, page_zero, sizeof(page_zero));
  return fail_read ? STATUS_ERR_IO : STATUS_OK;
}

static int eeprom_emulator_write_page(unsigned index, const uint8_t *data)
{
  assert(index == 0);
  ++writes;

  if (!drop_write)
    memcpy(page_zero, data, sizeof(page_zero));

  return STATUS_OK;
}

static int eeprom_emulator_commit_page_buffer(void) { return STATUS_OK; }

#include "eeprom.inc"

int main(void)
{
  assert(sizeof(eeprom_data) == 20);
  init_result = STATUS_ERR_BAD_FORMAT;
  memset(flash, 0xff, sizeof(flash));
  flash[1023] = 0;
  assert(eeprom_init() != 0 && !erases && !writes);
  flash[1023] = 0xff;
  fail_read = true;
  assert(eeprom_init() != 0 && !erases);
  fail_read = false;
  assert(eeprom_init() == 0 && erases == 1 && writes == 1);
  assert(eeprom_data.current_charge_level == 1800000);
  eeprom_data.imbalance_locked = 1;
  assert(eeprom_write() == 0 && writes == 2);
  assert(eeprom_init() == 0 && eeprom_data.imbalance_locked);
  assert(eeprom_write() == 0 && writes == 2);

  fail_read = true;
  assert(eeprom_init() == STATUS_ERR_IO && !eeprom_is_ready());
  assert(eeprom_write_defaults() != 0 && eeprom_write() != 0 && writes == 2);
  fail_read = false;
  page_zero[16] ^= 1;
  assert(eeprom_init() == STATUS_ERR_BAD_FORMAT && !eeprom_is_ready());
  assert(eeprom_write() != 0 && writes == 2 && page_zero[9] == 1);
  page_zero[16] ^= 1;
  assert(eeprom_init() == 0 && eeprom_data.imbalance_locked);

  // a valid CRC cannot make an invalid lock byte trustworthy
  page_zero[9] = 2;
  uint32_t crc = calc_crc32(page_zero, 16);
  memcpy(page_zero + 16, &crc, sizeof(crc));
  assert(eeprom_init() == STATUS_ERR_BAD_FORMAT && !eeprom_is_ready());
  assert(eeprom_data.imbalance_locked == 1 && writes == 2);
  memcpy(page_zero, (const void *)&eeprom_data, sizeof(eeprom_data));
  assert(eeprom_init() == 0);

  drop_write = true;
  eeprom_data.current_charge_level++;
  assert(eeprom_write() != 0 && !eeprom_is_ready());
  assert(eeprom_write_defaults() != 0 && writes == 3 && erases == 1);
  puts("EEPROM: PASS");
  return 0;
}
