/*
 * This file is part of the Black Magic Debug project.
 *
 * Copyright (C) 2026 1BitSquared <info@1bitsquared.com>
 * Written by Aki Van Ness <aki@lethalbit.net>
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this
 *    list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 *    this list of conditions and the following disclaimer in the documentation
 *    and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLEs
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include "general.h"
#include "buffer_utils.h"
#include "jtag_scan.h"
#include "jtagtap.h"
#include "spi.h"
#include "sfdp.h"
#include "lattice_common.h"
#include "lattice_ecp5.h"

#define REGISTER_FIELD(REG, MASK, SHIFT) (((REG) & ((MASK) << (SHIFT))) >> (SHIFT))

#define ECP5_STATUS_TRANSPARENT_MASK         1U
#define ECP5_STATUS_TRANSPARENT_SHIFT        0U
#define ECP5_STATUS_TRANSPARENT(REG)         REGISTER_FIELD(REG, ECP5_STATUS_TRANSPARENT_MASK, ECP5_STATUS_TRANSPARENT_SHIFT)
#define ECP5_STATUS_TARGET_MASK              0x7U
#define ECP5_STATUS_TARGET_SHIFT             1U
#define ECP5_STATUS_TARGET(REG)              REGISTER_FIELD(REG, ECP5_STATUS_TARGET_MASK, ECP5_STATUS_TARGET_SHIFT)
#define ECP5_STATUS_JTAG_ACTIVE_MASK         1U
#define ECP5_STATUS_JTAG_ACTIVE_SHIFT        4U
#define ECP5_STATUS_JTAG_ACTIVE(REG)         REGISTER_FIELD(REG, ECP5_STATUS_JTAG_ACTIVE_MASK, ECP5_STATUS_JTAG_ACTIVE_SHIFT)
#define ECP5_STATUS_PASSWORD_PROTECTED_MASK  1U
#define ECP5_STATUS_PASSWORD_PROTECTED_SHIFT 5U
#define ECP5_STATUS_PASSWORD_PROTECTED(REG) \
	REGISTER_FIELD(REG, ECP5_STATUS_PASSWORD_PROTECTED_MASK, ECP5_STATUS_PASSWORD_PROTECTED_SHIFT)
#define ECP5_STATUS_INTERNAL0_MASK        1U
#define ECP5_STATUS_INTERNAL0_SHIFT       6U
#define ECP5_STATUS_INTERNAL0(REG)        REGISTER_FIELD(REG, ECP5_STATUS_INTERNAL0_MASK, ECP5_STATUS_INTERNAL0_SHIFT)
#define ECP5_STATUS_DECRYPT_ENABLED_MASK  1U
#define ECP5_STATUS_DECRYPT_ENABLED_SHIFT 7U
#define ECP5_STATUS_DECRYPT_ENABLED(REG) \
	REGISTER_FIELD(REG, ECP5_STATUS_DECRYPT_ENABLED_MASK, ECP5_STATUS_DECRYPT_ENABLED_SHIFT)
#define ECP5_STATUS_DONE_MASK           1U
#define ECP5_STATUS_DONE_SHIFT          8U
#define ECP5_STATUS_DONE(REG)           REGISTER_FIELD(REG, ECP5_STATUS_DONE_MASK, ECP5_STATUS_DONE_SHIFT)
#define ECP5_STATUS_ISC_ENABLED_MASK    1U
#define ECP5_STATUS_ISC_ENABLED_SHIFT   9U
#define ECP5_STATUS_ISC_ENABLED(REG)    REGISTER_FIELD(REG, ECP5_STATUS_ISC_ENABLED_MASK, ECP5_STATUS_ISC_ENABLED_SHIFT)
#define ECP5_STATUS_WRITE_ENABLED_MASK  1U
#define ECP5_STATUS_WRITE_ENABLED_SHIFT 10U
#define ECP5_STATUS_WRITE_ENABLED(REG) \
	REGISTER_FIELD(REG, ECP5_STATUS_WRITE_ENABLED_MASK, ECP5_STATUS_WRITE_ENABLED_SHIFT)
#define ECP5_STATUS_READ_ENABLED_MASK    1U
#define ECP5_STATUS_READ_ENABLED_SHIFT   11U
#define ECP5_STATUS_READ_ENABLED(REG)    REGISTER_FIELD(REG, ECP5_STATUS_READ_ENABLED_MASK, ECP5_STATUS_READ_ENABLED_SHIFT)
#define ECP5_STATUS_BUSY_MASK            1U
#define ECP5_STATUS_BUSY_SHIFT           12U
#define ECP5_STATUS_BUSY(REG)            REGISTER_FIELD(REG, ECP5_STATUS_BUSY_MASK, ECP5_STATUS_BUSY_SHIFT)
#define ECP5_STATUS_FAILURE_MASK         1U
#define ECP5_STATUS_FAILURE_SHIFT        13U
#define ECP5_STATUS_FAILURE(REG)         REGISTER_FIELD(REG, ECP5_STATUS_FAILURE_MASK, ECP5_STATUS_FAILURE_SHIFT)
#define ECP5_STATUS_FEATURES_OTP_MASK    1U
#define ECP5_STATUS_FEATURES_OTP_SHIFT   14U
#define ECP5_STATUS_FEATURES_OTP(REG)    REGISTER_FIELD(REG, ECP5_STATUS_FEATURES_OTP_MASK, ECP5_STATUS_FEATURES_OTP_SHIFT)
#define ECP5_STATUS_ENCRYPTED_ONLY_MASK  1U
#define ECP5_STATUS_ENCRYPTED_ONLY_SHIFT 15U
#define ECP5_STATUS_ENCRYPTED_ONLY(REG) \
	REGISTER_FIELD(REG, ECP5_STATUS_ENCRYPTED_ONLY_MASK, ECP5_STATUS_ENCRYPTED_ONLY_SHIFT)
#define ECP5_STATUS_PASSWORD_ENABLED_MASK  1U
#define ECP5_STATUS_PASSWORD_ENABLED_SHIFT 16U
#define ECP5_STATUS_PASSWORD_ENABLED(REG) \
	REGISTER_FIELD(REG, ECP5_STATUS_PASSWORD_ENABLED_MASK, ECP5_STATUS_PASSWORD_ENABLED_SHIFT)
#define ECP5_STATUS_INTERNAL1_MASK         0x7U
#define ECP5_STATUS_INTERNAL1_SHIFT        17U
#define ECP5_STATUS_INTERNAL1(REG)         REGISTER_FIELD(REG, ECP5_STATUS_INTERNAL1_MASK, ECP5_STATUS_INTERNAL1_SHIFT)
#define ECP5_STATUS_ENCRYPT_PREAMBLE_MASK  1U
#define ECP5_STATUS_ENCRYPT_PREAMBLE_SHIFT 20U
#define ECP5_STATUS_ENCRYPT_PREAMBLE(REG) \
	REGISTER_FIELD(REG, ECP5_STATUS_ENCRYPT_PREAMBLE_MASK, ECP5_STATUS_ENCRYPT_PREAMBLE_SHIFT)
#define ECP5_STATUS_STANDARD_PREAMBLE_MASK  1U
#define ECP5_STATUS_STANDARD_PREAMBLE_SHIFT 21U
#define ECP5_STATUS_STANDARD_PREAMBLE(REG) \
	REGISTER_FIELD(REG, ECP5_STATUS_STANDARD_PREAMBLE_MASK, ECP5_STATUS_STANDARD_PREAMBLE_SHIFT)
#define ECP5_STATUS_PRIMARY_CFG_FAIL_MASK  1U
#define ECP5_STATUS_PRIMARY_CFG_FAIL_SHIFT 22U
#define ECP5_STATUS_PRIMARY_CFG_FAIL(REG) \
	REGISTER_FIELD(REG, ECP5_STATUS_PRIMARY_CFG_FAIL_MASK, ECP5_STATUS_PRIMARY_CFG_FAIL_SHIFT)
#define ECP5_STATUS_BSE_ERROR_MASK        0x7U
#define ECP5_STATUS_BSE_ERROR_SHIFT       23U
#define ECP5_STATUS_BSE_ERROR(REG)        REGISTER_FIELD(REG, ECP5_STATUS_BSE_ERROR_MASK, ECP5_STATUS_BSE_ERROR_SHIFT)
#define ECP5_STATUS_EXEC_ERROR_MASK       1U
#define ECP5_STATUS_EXEC_ERROR_SHIFT      26U
#define ECP5_STATUS_EXEC_ERROR(REG)       REGISTER_FIELD(REG, ECP5_STATUS_EXEC_ERROR_MASK, ECP5_STATUS_EXEC_ERROR_SHIFT)
#define ECP5_STATUS_ID_ERROR_MASK         1U
#define ECP5_STATUS_ID_ERROR_SHIFT        27U
#define ECP5_STATUS_ID_ERROR(REG)         REGISTER_FIELD(REG, ECP5_STATUS_ID_ERROR_MASK, ECP5_STATUS_ID_ERROR_SHIFT)
#define ECP5_STATUS_INVALID_COMMAND_MASK  1U
#define ECP5_STATUS_INVALID_COMMAND_SHIFT 28U
#define ECP5_STATUS_INVALID_COMMAND(REG) \
	REGISTER_FIELD(REG, ECP5_STATUS_INVALID_COMMAND_MASK, ECP5_STATUS_INVALID_COMMAND_SHIFT)
#define ECP5_STATUS_SED_ERROR_MASK    1U
#define ECP5_STATUS_SED_ERROR_SHIFT   29U
#define ECP5_STATUS_SED_ERROR(REG)    REGISTER_FIELD(REG, ECP5_STATUS_SED_ERROR_MASK, ECP5_STATUS_SED_ERROR_SHIFT)
#define ECP5_STATUS_BYPASS_MODE_MASK  1U
#define ECP5_STATUS_BYPASS_MODE_SHIFT 30U
#define ECP5_STATUS_BYPASS_MODE(REG)  REGISTER_FIELD(REG, ECP5_STATUS_BYPASS_MODE_MASK, ECP5_STATUS_BYPASS_MODE_SHIFT)
#define ECP5_STATUS_FLOW_MODE_MASK    1U
#define ECP5_STATUS_FLOW_MODE_SHIFT   31U
#define ECP5_STATUS_FLOW_MODE(REG)    REGISTER_FIELD(REG, ECP5_STATUS_FLOW_MODE_MASK, ECP5_STATUS_FLOW_MODE_SHIFT)

#define ECP5_CTRL0_MSPI_CLK_MASK      0x1FU
#define ECP5_CTRL0_MSPI_CLK_SHIFT     0U
#define ECP5_CTRL0_MSPI_CLK(REG)      REGISTER_FIELD(REG, ECP5_CTRL0_MSPI_CLK_MASK, ECP5_CTRL0_MSPI_CLK_SHIFT)
#define ECP5_CTRL0_SLEW_MASK          0x3U
#define ECP5_CTRL0_SLEW_SHIFT         6U
#define ECP5_CTRL0_SLEW(REG)          REGISTER_FIELD(REG, ECP5_CTRL0_SLEW_MASK, ECP5_CTRL0_SLEW_SHIFT)
#define ECP5_CTRL0_RSVD0_MASK         0x1FFU
#define ECP5_CTRL0_RSVD0_SHIFT        8U
#define ECP5_CTRL0_RSVD0(REG)         REGISTER_FIELD(REG, ECP5_CTRL0_RSVD0_MASK, ECP5_CTRL0_RSVD0_SHIFT)
#define ECP5_CTRL0_PDONE_MASK         0x3U
#define ECP5_CTRL0_PDONE_SHIFT        18U
#define ECP5_CTRL0_PDONE(REG)         REGISTER_FIELD(REG, ECP5_CTRL0_PDONE_MASK, ECP5_CTRL0_PDONE_SHIFT)
#define ECP5_CTRL0_RSVD1_MASK         0x80U
#define ECP5_CTRL0_RSVD1_SHIFT        20U
#define ECP5_CTRL0_RSVD1(REG)         REGISTER_FIELD(REG, ECP5_CTRL0_RSVD1_MASK, ECP5_CTRL0_RSVD1_SHIFT)
#define ECP5_CTRL0_NDR_MASK           1U
#define ECP5_CTRL0_NDR_SHIFT          28U
#define ECP5_CTRL0_NDR(REG)           REGISTER_FIELD(REG, ECP5_CTRL0_NDR_MASK, ECP5_CTRL0_NDR_SHIFT)
#define ECP5_CTRL0_WAKEUP_TRANS_MASK  1U
#define ECP5_CTRL0_WAKEUP_TRANS_SHIFT 29U
#define ECP5_CTRL0_WAKEUP_TRANS(REG)  REGISTER_FIELD(REG, ECP5_CTRL0_WAKEUP_TRANS_MASK, ECP5_CTRL0_WAKEUP_TRANS_SHIFT)
#define ECP5_CTRL0_RSVD2_MASK         0x3U
#define ECP5_CTRL0_RSVD2_SHIFT        30U
#define ECP5_CTRL0_RSVD2(REG)         REGISTER_FIELD(REG, ECP5_CTRL0_RSVD2_MASK, ECP5_CTRL0_RSVD2_SHIFT)

#define ECP5_SRAM_BASE  0x00000000U
#define ECP5_FLASH_BASE 0x04000000U

static const uint8_t ecp5_spi_unlock[2] = {0xFEU, 0x68U};

typedef struct ecp5_ctx {
	uint8_t device_index;
} ecp5_ctx_s;

typedef struct ecp5_device {
	uint32_t idcode;
	uint32_t bitstream_len;
	uint16_t frame_len;
} ecp5_device_s;

const ecp5_device_s devices[] = {
	// LEF5-12
	{.idcode = 0x21111043U, .bitstream_len = 677500U, .frame_len = 74U},
	// LEF5-25
	{.idcode = 0x41111043U, .bitstream_len = 677500U, .frame_len = 74U},
	// LEF5UM-25
	{.idcode = 0x01111043U, .bitstream_len = 677500U, .frame_len = 74U},
	// LEF5UM5G-25
	{.idcode = 0x81111043U, .bitstream_len = 677500U, .frame_len = 74U},
	// LEF5-45
	{.idcode = 0x41112043U, .bitstream_len = 1217500U, .frame_len = 106U},
	// LEF5UM-45
	{.idcode = 0x01112043U, .bitstream_len = 1217500U, .frame_len = 106U},
	// LEF5UM5G-45
	{.idcode = 0x81112043U, .bitstream_len = 1217500U, .frame_len = 106U},
	// LEF5-85
	{.idcode = 0x41113043U, .bitstream_len = 2293750U, .frame_len = 142U},
	// LEF5UM-85
	{.idcode = 0x01113043U, .bitstream_len = 2293750U, .frame_len = 142U},
	// LEF5UM5G-85
	{.idcode = 0x81113043U, .bitstream_len = 2293750U, .frame_len = 142U},
};

static bool ecp5_read_reg_status(target_s *target, int argc, const char **argv);
static bool ecp5_read_reg_control(target_s *target, int argc, const char **argv);
static bool ecp5_read_reg_usercode(target_s *target, int argc, const char **argv);

const command_s ecp5_cmd_list[] = {
	{"status", ecp5_read_reg_status, "Read FPGA status register"},
	{"control", ecp5_read_reg_control, "Read FPGA control register"},
	{"usercode", ecp5_read_reg_usercode, "Read FPGA USERCODE register"},
	{NULL, NULL, NULL},
};

static uint8_t reverse_bits(uint8_t data);

static uint16_t ecp5_read16(uint8_t dev_index, uint8_t cmd);
static uint32_t ecp5_read32(uint8_t dev_index, uint8_t cmd);
static uint64_t ecp5_read64(uint8_t dev_index, uint8_t cmd);

static bool ecp5_attach(target_s *target);
static void ecp5_detach(target_s *target);
static bool ecp5_check_error(target_s *target);
static void ecp5_reset(target_s *target);
static bool ecp5_enter_flash(target_s *target);
static bool ecp5_exit_flash(target_s *target);

static void ecp5_spi_read(target_s *target, uint16_t command, target_addr_t address, void *buffer, size_t length);
static void ecp5_spi_write(
	target_s *target, uint16_t command, target_addr_t address, const void *buffer, size_t length);
static void ecp5_spi_run_command(target_s *target, uint16_t command, target_addr_t address);
static void ecp5_spi_xfr_jtag(target_s *target, uint8_t *data_out, const uint8_t *data_in, size_t length);

static bool ecp5_sram_ops_prep(target_flash_s *flash);
static bool ecp5_sram_ops_done(target_flash_s *flash);
static bool ecp5_sram_erase(target_flash_s *flash, target_addr_t addr, size_t length);
static bool ecp5_sram_write(target_flash_s *flash, target_addr_t dest, const void *buffer, size_t length);

void lattice_ecp5_handler(const uint8_t dev_index)
{
	target_s *target = target_new();
	target->driver = "Lattice";
	target->core = "ECP5";
	target->priv = calloc(1, sizeof(ecp5_ctx_s));
	target->priv_free = free;
	target->attach = ecp5_attach;
	target->detach = ecp5_detach;
	target->check_error = ecp5_check_error;
	target->reset = ecp5_reset;
	target->enter_flash_mode = ecp5_enter_flash;
	target->exit_flash_mode = ecp5_exit_flash;
	target_add_commands(target, ecp5_cmd_list, target->driver);

	for (size_t dev = 0; dev < ARRAY_LENGTH(devices); ++dev) {
		if (devices[dev].idcode == jtag_devs[dev_index].jd_idcode) {
			target_flash_s *flash = calloc(1, sizeof(*flash));
			flash->length = devices[dev].bitstream_len;
			flash->start = ECP5_SRAM_BASE;
			flash->blocksize = flash->length;
			flash->writesize = flash->length; // devices[dev].frame_len;
			flash->prepare = ecp5_sram_ops_prep;
			flash->done = ecp5_sram_ops_done;
			flash->erase = ecp5_sram_erase;
			flash->write = ecp5_sram_write;

			target_add_flash(target, flash);
		}
	}

	ecp5_ctx_s *ctx = target->priv;
	ctx->device_index = dev_index;
}

static uint16_t ecp5_read16(const uint8_t dev_index, const uint8_t cmd)
{
	uint8_t data[2];
	jtag_dev_write_ir(dev_index, cmd);
	jtag_dev_shift_dr(dev_index, data, NULL, 16);
	return read_le2(data, 0);
}

static uint32_t ecp5_read32(const uint8_t dev_index, const uint8_t cmd)
{
	uint8_t data[4];
	jtag_dev_write_ir(dev_index, cmd);
	jtag_dev_shift_dr(dev_index, data, NULL, 32);
	return read_le4(data, 0);
}

static uint64_t ecp5_read64(const uint8_t dev_index, const uint8_t cmd)
{
	uint8_t data[8];
	jtag_dev_write_ir(dev_index, cmd);
	jtag_dev_shift_dr(dev_index, data, NULL, 64);
	return read_le8(data, 0);
}

static bool ecp5_attach(target_s *const target)
{
	const ecp5_ctx_s *ctx = (ecp5_ctx_s *)target->priv;
	const uint32_t status = ecp5_read32(ctx->device_index, CMD_LSC_READ_STATUS);

	if (ECP5_STATUS_ENCRYPTED_ONLY(status)) {
		tc_printf(target, "WARN: FPGA Only accepts encrypted bitstreams!\n");
	}

	if (ECP5_STATUS_DONE(status)) {
		tc_printf(target, "FPGA Configured\n");
	}

	ecp5_enter_flash(target);

	spi_flash_id_s flash_id;
	ecp5_spi_read(target, SPI_FLASH_CMD_READ_JEDEC_ID, 0, &flash_id, sizeof(flash_id));

	/* If we read out valid Flash information, set up a region for it */
	if (flash_id.manufacturer != 0xffU && flash_id.type != 0xffU && flash_id.capacity != 0xffU) {
		const uint32_t capacity = 1U << flash_id.capacity;
		DEBUG_INFO("SPI Flash: mfr = %02x, type = %02x, capacity = %08" PRIx32 "\n", flash_id.manufacturer,
			flash_id.type, capacity);
		bmp_spi_add_flash(target, ECP5_FLASH_BASE, capacity, ecp5_spi_read, ecp5_spi_write, ecp5_spi_run_command);
	} else
		DEBUG_INFO("Flash identification failed\n");

	ecp5_reset(target);

	return true;
}

static void ecp5_detach(target_s *const target)
{
	const ecp5_ctx_s *ctx = (ecp5_ctx_s *)target->priv;
	const uint8_t dev_index = ctx->device_index;
}

static bool ecp5_check_error(target_s *const target)
{
	const ecp5_ctx_s *ctx = (ecp5_ctx_s *)target->priv;
	const uint32_t status = ecp5_read32(ctx->device_index, CMD_LSC_READ_STATUS);

	return !(ECP5_STATUS_BSE_ERROR(status) || ECP5_STATUS_ID_ERROR(status) || ECP5_STATUS_EXEC_ERROR(status) ||
		ECP5_STATUS_PRIMARY_CFG_FAIL(status) || ECP5_STATUS_FAILURE(status) || ECP5_STATUS_INVALID_COMMAND(status));
}

static void ecp5_reset(target_s *const target)
{
	const ecp5_ctx_s *ctx = (ecp5_ctx_s *)target->priv;
	const uint8_t dev_index = ctx->device_index;

	jtag_dev_write_ir(dev_index, CMD_LSC_REFRESH);
	jtag_proc.jtagtap_cycle(false, false, 50);
}

static bool ecp5_sram_ops_prep(target_flash_s *const flash)
{
	const target_s *target = flash->t;
	const ecp5_ctx_s *ctx = (ecp5_ctx_s *)target->priv;
	const uint8_t dev_index = ctx->device_index;

	// Enter Offline configuration mode
	jtag_dev_write_ir(dev_index, CMD_ISC_ENABLE);
	jtag_proc.jtagtap_cycle(false, false, 50);

	return true;
}

static bool ecp5_sram_ops_done(target_flash_s *const flash)
{
	const target_s *target = flash->t;
	const ecp5_ctx_s *ctx = (ecp5_ctx_s *)target->priv;
	const uint8_t dev_index = ctx->device_index;

	// Exit Offline configuration mode
	jtag_dev_write_ir(dev_index, CMD_ISC_DISABLE);
	jtag_proc.jtagtap_cycle(false, false, 50);

	const uint32_t status = ecp5_read32(dev_index, CMD_LSC_READ_STATUS);
	return !(ECP5_STATUS_BSE_ERROR(status) || ECP5_STATUS_ID_ERROR(status) || ECP5_STATUS_EXEC_ERROR(status) ||
		ECP5_STATUS_PRIMARY_CFG_FAIL(status) || ECP5_STATUS_FAILURE(status) || ECP5_STATUS_INVALID_COMMAND(status));
}

static bool ecp5_sram_erase(target_flash_s *const flash, const target_addr_t addr, const size_t length)
{
	(void)addr;
	(void)length;

	const target_s *target = flash->t;
	const ecp5_ctx_s *ctx = (ecp5_ctx_s *)target->priv;
	const uint8_t dev_index = ctx->device_index;

	// Erase configuration SRAM
	jtag_dev_write_ir(dev_index, CMD_ISC_ERASE);
	jtag_proc.jtagtap_cycle(false, false, 50);

	// Wait for the configuration to be erased
	while (ECP5_STATUS_BUSY(ecp5_read32(dev_index, CMD_LSC_READ_STATUS)))
		platform_delay(100);

	// Reset the configuration CRC SRAM
	jtag_dev_write_ir(dev_index, CMD_LSC_RESET_CRC);
	jtag_proc.jtagtap_cycle(false, false, 50);

	return true;
}

static bool ecp5_sram_write(
	target_flash_s *const flash, const target_addr_t dest, const void *const buffer, const size_t length)
{
	(void)dest;

	const target_s *target = flash->t;
	const ecp5_ctx_s *ctx = (ecp5_ctx_s *)target->priv;
	const uint8_t dev_index = ctx->device_index;
	const jtag_dev_s *const device = &jtag_devs[dev_index];

	// Write bitstream to SRAM
	jtag_dev_write_ir(dev_index, CMD_LSC_BITSTREAM_BURST);
	jtag_proc.jtagtap_cycle(false, false, 50);

	/* Switch into Shift-DR */
	jtagtap_shift_dr();
	/* Now we're in Shift-DR, clock out 1's till we hit the right device in the chain */
	jtag_proc.jtagtap_tdi_seq(false, ones, device->dr_prescan);

	uint8_t tap_out;
	const uint8_t *const data_in = buffer;
	for (size_t idx = 0; idx < length; ++idx) {
		const uint8_t tap_in = reverse_bits(data_in[idx]);
		jtag_proc.jtagtap_tdi_tdo_seq(&tap_out, (idx + 1) == length && !device->dr_postscan, &tap_in, 8);
		if (idx % 8192) {
			DEBUG_PROTO("%s: %zu/%zu bytes written\n", __func__, idx, length);
		}
	}

	/* Make sure we're in Exit1-DR having clocked out 1's for any more devices on the chain */
	jtag_proc.jtagtap_tdi_seq(true, ones, device->dr_postscan);
	/* Now go through Update-DR and back to Idle */
	jtagtap_return_idle(1);

	return true;
}

static bool ecp5_enter_flash(target_s *const target)
{
	const ecp5_ctx_s *ctx = (ecp5_ctx_s *)target->priv;
	const uint8_t dev_index = ctx->device_index;

	// Enter Offline configuration mode
	jtag_dev_write_ir(dev_index, CMD_ISC_ENABLE);
	jtag_proc.jtagtap_cycle(false, false, 50);
	// Erase configuration SRAM
	jtag_dev_write_ir(dev_index, CMD_ISC_ERASE);
	jtag_proc.jtagtap_cycle(false, false, 50);

	// Wait for the configuration to be erased
	while (ECP5_STATUS_BUSY(ecp5_read32(dev_index, CMD_LSC_READ_STATUS)))
		platform_delay(100);

	// Exit Offline configuration mode
	jtag_dev_write_ir(dev_index, CMD_ISC_DISABLE);
	jtag_proc.jtagtap_cycle(false, false, 50);

	// Enter background SPI programming mode
	jtag_dev_write_ir(dev_index, CMD_LSC_BACKGROUND_SPI);
	jtag_dev_shift_dr(dev_index, NULL, ecp5_spi_unlock, 16);
	jtag_proc.jtagtap_cycle(false, false, 50);

	return true;
}

static bool ecp5_exit_flash(target_s *const target)
{
	ecp5_detach(target);

	return true;
}

static void ecp5_spi_read(target_s *const target, const uint16_t command, const target_addr_t address,
	void *const buffer, const size_t length)
{
	size_t off = 0;
	uint8_t cmd_buf[4100];
	uint8_t data_buf[4100];
	cmd_buf[off++] = SPI_FLASH_OPCODE(command);
	if ((command & SPI_FLASH_OPCODE_MODE_MASK) == SPI_FLASH_OPCODE_3B_ADDR) {
		cmd_buf[off++] = (address & 0xFF0000U) >> 16U;
		cmd_buf[off++] = (address & 0x00FF00U) >> 8U;
		cmd_buf[off++] = address & 0x0000FFU;
	}

	const size_t dummy_len = (command & SPI_FLASH_DUMMY_MASK) >> SPI_FLASH_DUMMY_SHIFT;
	for (size_t dummy = 0; dummy < dummy_len; ++dummy) {
		cmd_buf[off++] = 0;
	}

	memset(cmd_buf + off, 0, length);

	ecp5_spi_xfr_jtag(target, data_buf, cmd_buf, length + off);
	memcpy(buffer, data_buf + off, length);
}

static void ecp5_spi_write(target_s *const target, const uint16_t command, const target_addr_t address,
	const void *const buffer, const size_t length)
{
	size_t off = 0;
	uint8_t cmd_buf[4100];
	cmd_buf[off++] = SPI_FLASH_OPCODE(command);
	if ((command & SPI_FLASH_OPCODE_MODE_MASK) == SPI_FLASH_OPCODE_3B_ADDR) {
		cmd_buf[off++] = (address & 0xFF0000U) >> 16U;
		cmd_buf[off++] = (address & 0x00FF00U) >> 8U;
		cmd_buf[off++] = address & 0x0000FFU;
	}

	const size_t dummy_len = (command & SPI_FLASH_DUMMY_MASK) >> SPI_FLASH_DUMMY_SHIFT;
	for (size_t dummy = 0; dummy < dummy_len; ++dummy) {
		cmd_buf[off++] = 0;
	}

	// Guard in the case buffer is `NULL`
	if (buffer)
		memcpy(cmd_buf + off, buffer, length);

	ecp5_spi_xfr_jtag(target, NULL, cmd_buf, length + off);
}

static void ecp5_spi_run_command(target_s *const target, const uint16_t command, const target_addr_t address)
{
	ecp5_spi_write(target, command, address, NULL, 0UL);
}

static void ecp5_spi_xfr_jtag(
	target_s *const target, uint8_t *const data_out, const uint8_t *const data_in, const size_t length)
{
	const ecp5_ctx_s *ctx = (ecp5_ctx_s *)target->priv;
	const uint8_t dev_index = ctx->device_index;
	const jtag_dev_s *const device = &jtag_devs[dev_index];

	/* Switch into Shift-DR */
	jtagtap_shift_dr();
	/* Now we're in Shift-DR, clock out 1's till we hit the right device in the chain */
	jtag_proc.jtagtap_tdi_seq(false, ones, device->dr_prescan);

	uint8_t tap_out;
	for (size_t idx = 0; idx < length; ++idx) {
		const uint8_t tap_in = reverse_bits(data_in[idx]);
		jtag_proc.jtagtap_tdi_tdo_seq(&tap_out, (idx + 1) == length && !device->dr_postscan, &tap_in, 8);
		if (data_out)
			data_out[idx] = reverse_bits(tap_out);
	}

	DEBUG_PROTO("%s: %zu cycles\n", __func__, length);

	/* Make sure we're in Exit1-DR having clocked out 1's for any more devices on the chain */
	jtag_proc.jtagtap_tdi_seq(true, ones, device->dr_postscan);
	/* Now go through Update-DR and back to Idle */
	jtagtap_return_idle(1);
}

static bool ecp5_read_reg_status(target_s *target, int argc, const char **argv)
{
	(void)argc;
	(void)argv;

	const uint32_t status_register = ecp5_read32(((ecp5_ctx_s *)target->priv)->device_index, CMD_LSC_READ_STATUS);

	tc_printf(target, "Transparent: %d\n", ECP5_STATUS_TRANSPARENT(status_register));
	tc_printf(target, "Configuration Target: %s\n", ECP5_STATUS_TARGET(status_register) ? "eFUSE" : "SRAM");
	tc_printf(target, "JTAG Active: %d\n", ECP5_STATUS_JTAG_ACTIVE(status_register));
	tc_printf(target, "Password Protected: %d\n", ECP5_STATUS_PASSWORD_PROTECTED(status_register));
	tc_printf(target, "Internal: %d\n", ECP5_STATUS_INTERNAL0(status_register));
	tc_printf(target, "Encryption Enabled: %d\n", ECP5_STATUS_DECRYPT_ENABLED(status_register));
	tc_printf(target, "Configuration Success: %d\n", ECP5_STATUS_DONE(status_register));
	tc_printf(target, "ISC Enabled: %d\n", ECP5_STATUS_ISC_ENABLED(status_register));
	tc_printf(target, "Configuration Writable: %d\n", ECP5_STATUS_WRITE_ENABLED(status_register));
	tc_printf(target, "Configuration Readable: %d\n", ECP5_STATUS_READ_ENABLED(status_register));
	tc_printf(target, "Configuration Busy: %d\n", ECP5_STATUS_BUSY(status_register));
	tc_printf(target, "Last Command Failed: %d\n", ECP5_STATUS_FAILURE(status_register));
	tc_printf(target, "Features are OTP: %d\n", ECP5_STATUS_FEATURES_OTP(status_register));
	tc_printf(target, "Encrypted Bitstream Only: %d\n", ECP5_STATUS_ENCRYPTED_ONLY(status_register));
	tc_printf(target, "Password Protection Enabled: %d\n", ECP5_STATUS_PASSWORD_ENABLED(status_register));
	tc_printf(target, "Internal: %d\n", ECP5_STATUS_INTERNAL1(status_register));
	tc_printf(target, "Encrypted Preamble: %d\n", ECP5_STATUS_ENCRYPT_PREAMBLE(status_register));
	tc_printf(target, "Standard Preamble: %d\n", ECP5_STATUS_STANDARD_PREAMBLE(status_register));
	tc_printf(target, "Primary Bitstream Failure: %d\n", ECP5_STATUS_PRIMARY_CFG_FAIL(status_register));
	tc_printf(target, "BSE Status:\n");
	switch (ECP5_STATUS_BSE_ERROR(status_register)) {
	case 0x0U:
		tc_printf(target, "    No Errors\n");
		break;
	case 0x1U:
		tc_printf(target, "    ID Error\n");
		break;
	case 0x2U:
		tc_printf(target, "    Illegal Command\n");
		break;
	case 0x3U:
		tc_printf(target, "    CRC Error\n");
		break;
	case 0x4U:
		tc_printf(target, "    Preamble Error\n");
		break;
	case 0x5U:
		tc_printf(target, "    Configuration Aborted By User\n");
		break;
	case 0x6U:
		tc_printf(target, "    Data Overflow\n");
		break;
	case 0x7U:
		tc_printf(target, "    Configuration too big for device SRAM\n");
		break;
	}
	tc_printf(target, "Execution Error: %d\n", ECP5_STATUS_EXEC_ERROR(status_register));
	tc_printf(target, "ID Error: %d\n", ECP5_STATUS_ID_ERROR(status_register));
	tc_printf(target, "Invalid Command: %d\n", ECP5_STATUS_INVALID_COMMAND(status_register));
	tc_printf(target, "SED Error: %d\n", ECP5_STATUS_SED_ERROR(status_register));
	tc_printf(target, "Bypass Mode: %d\n", ECP5_STATUS_BYPASS_MODE(status_register));
	tc_printf(target, "Flow Through Mode: %d\n", ECP5_STATUS_FLOW_MODE(status_register));

	return true;
}

static bool ecp5_read_reg_control(target_s *target, int argc, const char **argv)
{
	(void)argc;
	(void)argv;

	const uint32_t control_register = ecp5_read32(((ecp5_ctx_s *)target->priv)->device_index, CMD_LSC_READ_CTRL0);

	tc_printf(target, "MSPI Clock Divider: %d\n", ECP5_CTRL0_MSPI_CLK(control_register));
	tc_printf(target, "         Slew Rate: ");
	switch (ECP5_CTRL0_SLEW(control_register)) {
	case 0x0U:
		tc_printf(target, "Slow\n");
		break;
	case 0x1U:
		tc_printf(target, "Medium\n");
		break;
	default:
		tc_printf(target, "Fast\n");
		break;
	}
	tc_printf(target, "      PROGRAM_DONE: ");
	switch (ECP5_CTRL0_PDONE(control_register)) {
	case 0x2U:
		tc_printf(target, "Overload with BYPASS\n");
		break;
	case 0x3U:
		tc_printf(target, "Overload with FLOW_THROUGH\n");
		break;
	default:
		tc_printf(target, "No Overload\n");
		break;
	}
	tc_printf(target, "       NDR/TransFR: %d\n", ECP5_CTRL0_NDR(control_register));
	tc_printf(target, "Wakeup Transparent: %d\n", ECP5_CTRL0_WAKEUP_TRANS(control_register));
	return true;
}

static bool ecp5_read_reg_usercode(target_s *target, int argc, const char **argv)
{
	(void)argc;
	(void)argv;
	const uint32_t usercode = ecp5_read32(((ecp5_ctx_s *)target->priv)->device_index, CMD_USERCODE);
	tc_printf(target, "USERCODE: %08" PRIx32 "\n", usercode);
	return true;
}

static uint8_t reverse_bits(uint8_t data)
{
	return (((data & 0x01U) >> 0U) << 7U) | (((data & 0x02U) >> 1U) << 6U) | (((data & 0x04U) >> 2U) << 5U) |
		(((data & 0x08U) >> 3U) << 4U) | (((data & 0x10U) >> 4U) << 3U) | (((data & 0x20U) >> 5U) << 2U) |
		(((data & 0x40U) >> 6U) << 1U) | (((data & 0x80U) >> 7U) << 0U);
}
