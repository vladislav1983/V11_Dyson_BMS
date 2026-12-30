/*
 *  eeprom_handler.c
 *
 * Author :  David Pye
 *  Contact: davidmpye@gmail.com
 *  License: GNU GPL v3 or later
 */

#include "eeprom_handler.h"
volatile struct eeprom_data eeprom_data;

static bool eeprom_ready = false;
static struct eeprom_data saved_data;

/** @brief true only while the stored BMS state has been verified */
bool eeprom_is_ready(void)
{
  return eeprom_ready;
}

/** @brief only a completely erased EEPROM region may be formatted automatically */
static bool eeprom_is_blank(void)
{
  struct nvm_parameters parameters;
  uint8_t page[NVMCTRL_PAGE_SIZE];
  nvm_get_parameters(&parameters);

  if (!parameters.eeprom_number_of_pages || parameters.eeprom_number_of_pages > FLASH_SIZE / NVMCTRL_PAGE_SIZE)
    return false;

  uint32_t start = FLASH_SIZE - parameters.eeprom_number_of_pages * NVMCTRL_PAGE_SIZE;

  for (uint32_t addr = start; addr < FLASH_SIZE; addr += NVMCTRL_PAGE_SIZE)
  {
    if (nvm_read_buffer(addr, page, sizeof(page)) != STATUS_OK)
      return false;

    for (size_t i = 0; i < sizeof(page); ++i)
    {
      if (page[i] != 0xff)
        return false;
    }
  }

  return true;
}

/**
 * @brief reset EEPROM contents to factory defaults and commit,
 *        zeros the whole struct then sets the non-zero fields
 */
int eeprom_write_defaults(void)
{
  if (!eeprom_ready)
    return -1;

  memset((void *)&eeprom_data, 0, sizeof(eeprom_data));
  eeprom_data.total_pack_capacity  = (PACK_MAX_CAPACITY_MAH     * 1000ul);
  eeprom_data.current_charge_level = ((PACK_MAX_CAPACITY_MAH / 2) * 1000ul);

  return eeprom_write();
}

/**
 * @brief initialise a new EEPROM or load an existing validated page
 * @return zero on success, otherwise an EEPROM error status
 */
int eeprom_init(void)
{
  eeprom_ready = false;
  enum status_code error_code = eeprom_emulator_init();

  if (error_code == STATUS_ERR_NO_MEMORY)
  {
    // fuses are still 0x07, EEPROM is disabled, flash a few slow blinks so
    // the user knows we're doing something, then program the fuses (which
    // resets the MCU)
    for (int i = 0; i < 4; ++i)
    {
      leds_blink_leds(2000);
    }
    eeprom_fuses_set();                    // does not return
    return error_code;
  }

  if (error_code == STATUS_ERR_BAD_FORMAT && eeprom_is_blank())
  {
    eeprom_emulator_erase_memory();
    error_code = eeprom_emulator_init();

    if (error_code != STATUS_OK)
      return error_code;

    memset(&saved_data, 0xff, sizeof(saved_data));
    eeprom_ready = true;
    return eeprom_write_defaults();
  }

  if (error_code != STATUS_OK)
    return error_code;

  return eeprom_read();
}

/**
 * @brief validate page zero before publishing any fields to the BMS
 * @return zero on success, otherwise a read or format error
 */
int eeprom_read(void)
{
  uint8_t buffer[EEPROM_PAGE_SIZE];
  struct eeprom_data page;
  eeprom_ready = false;

  if (eeprom_emulator_read_page(0, buffer) != STATUS_OK)
    return STATUS_ERR_IO;

  memcpy(&page, buffer, sizeof(page));

  if (calc_crc32(buffer, sizeof(page) - sizeof(page.crc32)) != page.crc32)
    return STATUS_ERR_BAD_FORMAT;

  if (page.total_pack_capacity <= 0 || page.total_pack_capacity > (int32_t)PACK_CAPACITY_UPPER_BOUND_UAH)
    return STATUS_ERR_BAD_FORMAT;

  if (page.current_charge_level < 0 || page.current_charge_level > (int32_t)PACK_CAPACITY_UPPER_BOUND_UAH)
    return STATUS_ERR_BAD_FORMAT;

  if (!page.full_discharge_seen && page.current_charge_level > page.total_pack_capacity)
    return STATUS_ERR_BAD_FORMAT;

  if (page.full_discharge_seen > 1 || page.imbalance_locked > 1)
    return STATUS_ERR_BAD_FORMAT;

  saved_data = page;
  eeprom_data = page;
  eeprom_ready = true;
  return STATUS_OK;
}

/**
 * @brief skip unchanged data and verify the committed EEPROM page
 * @return zero on success, -1 if storage cannot be trusted
 */
int eeprom_write(void)
{
  uint8_t buffer[EEPROM_PAGE_SIZE] = { 0 };
  uint8_t verify[EEPROM_PAGE_SIZE];

  if (!eeprom_ready)
    return -1;

  eeprom_data.crc32 = calc_crc32((const uint8_t *)&eeprom_data, sizeof(eeprom_data) - sizeof(eeprom_data.crc32));
  memcpy(buffer, (const void *)&eeprom_data, sizeof(eeprom_data));

  if (memcmp(buffer, &saved_data, sizeof(saved_data)) == 0)
    return 0;

  // ASF does not propagate all physical write errors through the commit status
  eeprom_ready = false;

  if (eeprom_emulator_write_page(0, buffer) != STATUS_OK || eeprom_emulator_commit_page_buffer() != STATUS_OK)
    return -1;

  if (eeprom_emulator_read_page(0, verify) != STATUS_OK || memcmp(buffer, verify, sizeof(buffer)) != 0)
    return -1;

  memcpy(&saved_data, buffer, sizeof(saved_data));
  eeprom_ready = true;
  return 0;
}

/**
 * @brief program the NVM fuses to enable a 1024-byte EEPROM region, then reset
 * @return does not return — triggers NVIC_SystemReset()
 */
int eeprom_fuses_set(void)
{
  struct nvm_config config_nvm;
  nvm_get_config_defaults(&config_nvm);
  nvm_set_config(&config_nvm);

  uint32_t temp;
  uint32_t data[2];

  while (!(NVMCTRL->INTFLAG.reg & NVMCTRL_INTFLAG_READY));

  // read existing 64-bit user-row fuse word
  data[0] = *((uint32_t *)NVMCTRL_AUX0_ADDRESS);
  data[1] = *(((uint32_t *)NVMCTRL_AUX0_ADDRESS) + 1);

  // EEPROM size lives in bits 4-6, clear then set 0b100 = 1024 bytes / 4 rows
  data[0] &= ~0x00000070;
  data[0] |=  0x00000040;

  // writeback sequence per Microchip KB:
  // https://microchip.my.site.com/s/article/SAMD20-SAMD21-Programming-the-fuses-from-application-code

  // disable cache during the operation
  temp = NVMCTRL->CTRLB.reg;
  NVMCTRL->CTRLB.reg = temp | NVMCTRL_CTRLB_CACHEDIS;

  NVMCTRL->STATUS.reg |= NVMCTRL_STATUS_MASK;
  NVMCTRL->ADDR.reg = NVMCTRL_AUX0_ADDRESS / 2;

  // erase the user page
  NVMCTRL->CTRLA.reg = NVM_COMMAND_ERASE_AUX_ROW | NVMCTRL_CTRLA_CMDEX_KEY;

  while (!(NVMCTRL->INTFLAG.reg & NVMCTRL_INTFLAG_READY));

  NVMCTRL->STATUS.reg |= NVMCTRL_STATUS_MASK;
  NVMCTRL->ADDR.reg = NVMCTRL_AUX0_ADDRESS / 2;

  // clear the page buffer before staging new data
  NVMCTRL->CTRLA.reg = NVM_COMMAND_PAGE_BUFFER_CLEAR | NVMCTRL_CTRLA_CMDEX_KEY;

  while (!(NVMCTRL->INTFLAG.reg & NVMCTRL_INTFLAG_READY));

  NVMCTRL->STATUS.reg |= NVMCTRL_STATUS_MASK;
  NVMCTRL->ADDR.reg = NVMCTRL_AUX0_ADDRESS / 2;

  // stage updated fuse bits
  *((uint32_t *)NVMCTRL_AUX0_ADDRESS) = data[0];
  *(((uint32_t *)NVMCTRL_AUX0_ADDRESS) + 1) = data[1];

  // commit the user-row write
  NVMCTRL->CTRLA.reg = NVM_COMMAND_WRITE_AUX_ROW | NVMCTRL_CTRLA_CMDEX_KEY;

  // restore cache config
  NVMCTRL->CTRLB.reg = temp;

  NVIC_SystemReset();
  return -1;
}
