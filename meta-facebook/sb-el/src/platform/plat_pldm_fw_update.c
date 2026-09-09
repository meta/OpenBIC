/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * 
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <logging/log.h>
#include <sys/crc.h>

#include "pldm_firmware_update.h"
#include "plat_pldm_fw_update.h"
#include "plat_pldm_sensor.h"
#include "plat_class.h"
#include "plat_hook.h"
#include "mp2971.h"
#include "mp29816a.h"
#include "mp29526.h"
#include "raa228249.h"
#include "raa229140a.h"
#include "drivers/i2c_npcm4xx.h"
#include "util_spi.h"
#include "plat_gpio.h"
#include "plat_cpld.h"
#include "plat_util.h"
#include "plat_i2c.h"
#include "plat_arke_smbus.h"
#include "plat_clock.h"
#include "shell_arke_power.h"

#define ARKE_BOOT0_IMG_SIZE 0x1FFFFB
#define PLAT_WAIT_SENSOR_POLLING_END_DELAY_MS 1000

LOG_MODULE_REGISTER(plat_fwupdate);

static uint8_t pldm_pre_vr_update(void *fw_update_param);
static uint8_t pldm_post_vr_update(void *fw_update_param);
static uint8_t pldm_pre_bic_update(void *fw_update_param);
static bool get_vr_fw_version(void *info_p, uint8_t *buf, uint8_t *len);
static bool get_boot0_hamsa_fw_version(void *info_p, uint8_t *buf, uint8_t *len);
static bool get_boot0_nuwa0_fw_version(void *info_p, uint8_t *buf, uint8_t *len);
static bool get_boot0_nuwa1_fw_version(void *info_p, uint8_t *buf, uint8_t *len);

static uint32_t crc_boot0[3] = { 0 };
static uint32_t version_boot0[3] = { 0 };
const struct device *i2c_dev;

typedef struct {
	uint8_t firmware_comp_id;
	uint8_t plat_pldm_sensor_id;
	char sensor_name[MAX_AUX_SENSOR_NAME_LEN];
} compnt_mapping_sensor;

compnt_mapping_sensor vr_compnt_mapping_sensor_table[] = {
	{ COMPNT_VR_1, SENSOR_NUM_ASIC_P0V75_NUWA0_VDD_TEMP_C, "ASIC_P0V75_NUWA0_VDD" },
	{ COMPNT_VR_2, SENSOR_NUM_ASIC_P0V75_NUWA1_VDD_TEMP_C, "ASIC_P0V75_NUWA1_VDD" },
	{ COMPNT_VR_3, SENSOR_NUM_ASIC_P0V9_OWL_E_TRVDD_TEMP_C, "ASIC_P0V9_OWL_E_TRVDD" },
	{ COMPNT_VR_4, SENSOR_NUM_ASIC_P0V75_MAX_M_VDD_TEMP_C, "ASIC_P0V75_MAX_M_VDD" },
	{ COMPNT_VR_5, SENSOR_NUM_ASIC_P0V75_OWL_E_VDD_TEMP_C, "ASIC_P0V75_OWL_E_VDD" },
	{ COMPNT_VR_6, SENSOR_NUM_ASIC_P1V05_VDDC_HBM1357_TEMP_C, "ASIC_P1V05_VDDC_HBM1357" },
	{ COMPNT_VR_7, SENSOR_NUM_ASIC_P0V9_VDDQ_HBM1357_TEMP_C, "P0V9_VDDQ_HBM1357" },
	{ COMPNT_VR_8, SENSOR_NUM_ASIC_P0V75_MAX_N_VDD_TEMP_C, "ASIC_P0V75_MAX_N_VDD" },
	{ COMPNT_VR_9, SENSOR_NUM_ASIC_P0V9_VDDQ_HBM0246_TEMP_C, "P0V9_VDDQ_HBM0246" },
	{ COMPNT_VR_10, SENSOR_NUM_ASIC_P1V05_VDDC_HBM0246_TEMP_C, "ASIC_P1V05_VDDC_HBM0246" },
	{ COMPNT_VR_11, SENSOR_NUM_ASIC_P0V4_VDDQL_HBM0246_TEMP_C, "ASIC_P0V4_VDDQL_HBM0246" },
	{ COMPNT_VR_12, SENSOR_NUM_ASIC_P0V75_OWL_W_VDD_TEMP_C, "ASIC_P0V75_OWL_W_VDD" },
	{ COMPNT_VR_13, SENSOR_NUM_ASIC_P0V9_OWL_W_TRVDD_TEMP_C, "ASIC_P0V9_OWL_W_TRVDD" },
	{ COMPNT_VR_3V3, SENSOR_NUM_P3V3_OSFP_TEMP_C, "P3V3_OSFP" },
};

static uint8_t pldm_pre_bic_update(void *fw_update_param)
{
	ARG_UNUSED(fw_update_param);

	/* Stop sensor polling */
	set_plat_sensor_polling_enable_flag(false);
	LOG_INF("Stop pldm sensor polling");
	return 0;
}

void spi_node_disable()
{
	gpio_set(SPI_HAMSA_MUX_IN1, 0);
	gpio_set(SPI_NUWA0_MUX_IN1, 0);
	gpio_set(SPI_NUWA1_MUX_IN1, 0);
	gpio_set(QSPI_CPLD_SEL_0, 0);
	gpio_set(QSPI_CPLD_SEL_1, 0);
}

void change_spi_node_to_hamsa()
{
	gpio_set(SPI_HAMSA_MUX_IN1, 1);
	gpio_set(QSPI_CPLD_SEL_0, 0);
	gpio_set(QSPI_CPLD_SEL_1, 0);
}

void change_spi_node_to_nuwa0()
{
	gpio_set(SPI_NUWA0_MUX_IN1, 1);
	gpio_set(QSPI_CPLD_SEL_0, 1);
	gpio_set(QSPI_CPLD_SEL_1, 0);
}

void change_spi_node_to_nuwa1()
{
	gpio_set(SPI_NUWA1_MUX_IN1, 1);
	gpio_set(QSPI_CPLD_SEL_0, 0);
	gpio_set(QSPI_CPLD_SEL_1, 1);
}

void plat_set_cpld_reset_reg(uint8_t value)
{
	plat_write_cpld(CPLD_OFFSET_ASIC_RESET, &value);
}

static uint8_t pldm_pre_mtia_flash_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);

	pldm_fw_update_param_t *p = (pldm_fw_update_param_t *)fw_update_param;
	plat_set_cpld_reset_reg(RESET_CPLD_OFF);
	uint16_t spi_node = p->comp_id;
	// LOG_DBG("MTIA flash comp id: 0x%x", p->comp_id);
	switch (spi_node) {
	case COMPNT_HAMSA:
		change_spi_node_to_hamsa();
		LOG_INF("change spi node to hamsa");
		break;
	case COMPNT_NUWA0:
		change_spi_node_to_nuwa0();
		LOG_INF("change spi node to nuwa0");
		break;
	case COMPNT_NUWA1:
		change_spi_node_to_nuwa1();
		LOG_INF("change spi node to nuwa1");
		break;
	default:
		LOG_ERR("Unsupported MTIA flash comp id: 0x%x", p->comp_id);
		plat_set_cpld_reset_reg(RESET_CPLD_ON);
		return 1;
	}

	// re-init flash
	const struct device *flash_dev;
	flash_dev = device_get_binding("spi_fiu0_cs1");
	int rc = 0;
	rc = spi_nor_re_init(flash_dev);
	if (rc != 0) {
		LOG_ERR("spi_nor_re_init fail");
		plat_set_cpld_reset_reg(RESET_CPLD_ON);
		return 1;
	}

	return 0;
}

uint8_t pldm_mtia_flash_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);

	return pldm_fw_update(fw_update_param, DEVSPI_SPI1_CS1);
}

uint32_t plat_get_image_crc_checksum(uint8_t index)
{
	if (index >= BOOT0_MAX) {
		return 0;
	} else {
		return crc_boot0[index];
	}
}

uint32_t plat_get_image_version(uint8_t index)
{
	if (index >= BOOT0_MAX) {
		return 0;
	} else {
		return version_boot0[index];
	}
}

static uint8_t pldm_post_mtia_flash_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);
	const pldm_fw_update_param_t *p = (pldm_fw_update_param_t *)fw_update_param;

	//read data back to calculate CRC32
	uint8_t *rxbuf = NULL;
	uint8_t *version_rxbuf = NULL;
	// image data is from 0x0 to 0x1FFFFB, 0x1FFFFC to 0x1FFFFF is CRC32
	int remain = ARKE_BOOT0_IMG_SIZE + 1;
	uint32_t offset = 0;
	uint32_t crc32 = 0;

	rxbuf = malloc(PLAT_CRC32_READ_SIZE);
	version_rxbuf = malloc(PLAT_CRC32_READ_SIZE);
	if (rxbuf == NULL) {
		LOG_ERR("Fail to allocate size %d", PLAT_CRC32_READ_SIZE);
	} else {
		while (remain > 0) {
			if (remain > PLAT_CRC32_READ_SIZE) {
				if (read_fw_image(offset, PLAT_CRC32_READ_SIZE, rxbuf,
						  DEVSPI_SPI1_CS1)) {
					LOG_ERR("Fail to read offset %x", offset);
					break;
				}
				crc32 = crc32_ieee_update(crc32, rxbuf, PLAT_CRC32_READ_SIZE);
				remain = remain - PLAT_CRC32_READ_SIZE;
				offset += PLAT_CRC32_READ_SIZE;
			} else {
				if (read_fw_image(offset, remain, rxbuf, DEVSPI_SPI1_CS1)) {
					LOG_ERR("Fail to read offset %x", offset);
					break;
				}
				crc32 = crc32_ieee_update(crc32, rxbuf, remain);
				remain = 0;
				break;
			}
		}
	}
	SAFE_FREE(rxbuf);
	if (read_fw_image(0x1FFFF8, 3, version_rxbuf, DEVSPI_SPI1_CS1)) {
		LOG_ERR("read flash : read_fw_image fail");
		plat_set_cpld_reset_reg(RESET_CPLD_ON);
		SAFE_FREE(version_rxbuf);
		return 1;
	}
	uint32_t ver_value = version_rxbuf[0] << 16 | version_rxbuf[1] << 8 | version_rxbuf[2];

	// LOG_DBG("version: 0x%x, crc32: 0x%x", ver_value, crc32);
	switch (p->comp_id) {
	case COMPNT_HAMSA:
		crc_boot0[BOOT0_HAMSA] = crc32;
		version_boot0[BOOT0_HAMSA] = ver_value;
		// LOG_DBG("version: 0x%x, crc32: 0x%x", version_boot0[BOOT0_HAMSA],
		// crc_boot0[BOOT0_HAMSA]);
		SAFE_FREE(version_rxbuf);
		break;
	case COMPNT_NUWA0:
		crc_boot0[BOOT0_NUWA0] = crc32;
		version_boot0[BOOT0_NUWA0] = ver_value;
		// LOG_DBG("version: 0x%x, crc32: 0x%x", version_boot0[BOOT0_NUWA0],
		// 	crc_boot0[BOOT0_NUWA0]);
		SAFE_FREE(version_rxbuf);
		break;
	case COMPNT_NUWA1:
		crc_boot0[BOOT0_NUWA1] = crc32;
		version_boot0[BOOT0_NUWA1] = ver_value;
		// LOG_DBG("version: 0x%x, crc32: 0x%x", version_boot0[BOOT0_NUWA1],
		// 	crc_boot0[BOOT0_NUWA1]);
		SAFE_FREE(version_rxbuf);
		break;
	default:
		break;
	}

	// disable spi node
	spi_node_disable();
	LOG_INF("Disable spi node");
	plat_set_cpld_reset_reg(RESET_CPLD_ON);
	return 0;
}

bool plat_get_image_crc_checksum_from_flash(uint8_t index, uint32_t *data_ver, uint32_t *data_crc)
{
	CHECK_NULL_ARG_WITH_RETURN(data_ver, false);
	CHECK_NULL_ARG_WITH_RETURN(data_crc, false);

	if (index != COMPNT_HAMSA && index != COMPNT_NUWA0 && index != COMPNT_NUWA1) {
		return false;
	}
	uint8_t flash_index = 0;

	switch (index) {
	case COMPNT_HAMSA:
		change_spi_node_to_hamsa();
		flash_index = BOOT0_HAMSA;
		break;
	case COMPNT_NUWA0:
		change_spi_node_to_nuwa0();
		flash_index = BOOT0_NUWA0;
		break;
	case COMPNT_NUWA1:
		change_spi_node_to_nuwa1();
		flash_index = BOOT0_NUWA1;
		break;
	default:
		LOG_ERR("wrong id: 0x%x", index);
		return false;
	}
	// re-init flash
	const struct device *flash_dev;
	flash_dev = device_get_binding("spi_fiu0_cs1");
	if (spi_nor_re_init(flash_dev) != 0) {
		LOG_ERR("spi_nor_re_init fail");
		spi_node_disable();
		return false;
	}

	/*
	read data back to combine in Ver and CRC32
	0x1FFFF8 (Byte 0): VERSION_PATCH = 0x00
	0x1FFFF9 (Byte 1): VERSION_MINOR  = 0x06
	0x1FFFFA (Byte 2): VERSION_MAJOR  = 0x01

	0x1FFFFC: CRC32 byte 0 (LSB)
	0x1FFFFD: CRC32 byte 1
	0x1FFFFE: CRC32 byte 2
	0x1FFFFF: CRC32 byte 3 (MSB)

	VER : 01.06.00 | CRC32 : e9e2b0ba
	*/

	uint8_t rxbuf[8] = { 0 };
	if (read_fw_image(PLAT_FLASH_BOOT0_VER_OFFSET, 8, rxbuf, DEVSPI_SPI1_CS1)) {
		LOG_ERR("read_fw_image fail");
		spi_node_disable();
		return false;
	}

	*data_ver = rxbuf[0] << 16 | rxbuf[1] << 8 | rxbuf[2];
	*data_crc = rxbuf[4] << 24 | rxbuf[5] << 16 | rxbuf[6] << 8 | rxbuf[7];
	version_boot0[flash_index] = *data_ver;
	crc_boot0[flash_index] = *data_crc;

	spi_node_disable();
	return true;
}

#define ASIC_VERSION_BYTE 0x68
#define I2C_MAX_RETRY 3
void get_fw_version_boot0_from_asic(void)
{
	I2C_MSG i2c_msg = { .bus = I2C_BUS12, .target_addr = 0x32 };
	i2c_msg.tx_len = 1;
	i2c_msg.rx_len = 10;
	i2c_msg.data[0] = ASIC_VERSION_BYTE;
	if (i2c_master_read_without_error_log(&i2c_msg, I2C_MAX_RETRY) != 0) {
		version_boot0[BOOT0_HAMSA] = 0;
		version_boot0[BOOT0_NUWA0] = 0;
		version_boot0[BOOT0_NUWA1] = 0;
		return;
	}

	uint32_t data_p = i2c_msg.data[8] << 16 | i2c_msg.data[7] << 8 | i2c_msg.data[6];
	if (data_p)
		version_boot0[BOOT0_HAMSA] = data_p;

	i2c_msg.tx_len = 1;
	i2c_msg.rx_len = 5;
	i2c_msg.data[0] = CIP_VERSION_BYTE;
	if (i2c_master_read_without_error_log(&i2c_msg, I2C_MAX_RETRY) != 0) {
		version_boot0[BOOT0_HAMSA] = 0;
		version_boot0[BOOT0_NUWA0] = 0;
		version_boot0[BOOT0_NUWA1] = 0;
		return;
	}

	uint32_t data_cip = i2c_msg.data[1] << 16 | i2c_msg.data[2] << 8 | i2c_msg.data[3];
	if (data_cip) {
		version_boot0[BOOT0_NUWA0] = data_cip;
		version_boot0[BOOT0_NUWA1] = data_cip;
	}
}

static bool get_boot0_hamsa_fw_version(void *info_p, uint8_t *buf, uint8_t *len)
{
	CHECK_NULL_ARG_WITH_RETURN(info_p, false);
	CHECK_NULL_ARG_WITH_RETURN(buf, false);
	CHECK_NULL_ARG_WITH_RETURN(len, false);
	get_fw_version_boot0_from_asic();
	bool ret = false;
	const char *remain_str_p = "flash hamsa BOOT0: ";
	uint8_t *buf_p = buf;
	*len = 0;

	memcpy(buf_p, remain_str_p, strlen(remain_str_p));
	buf_p += strlen(remain_str_p);
	*len += strlen(remain_str_p);
	uint8_t *version = (uint8_t *)&version_boot0[BOOT0_HAMSA];
	LOG_INF("version_boot0[BOOT0_HAMSA]: %x", version_boot0[BOOT0_HAMSA]);
	// bin2hex: 3 bytes → 6 charsgit s
	int hex_len = bin2hex(version, 3, buf_p, 6);

	buf_p += hex_len;
	*len += hex_len;

	const char *space = " ";
	memcpy(buf_p, space, strlen(space));
	buf_p += strlen(space);
	*len += strlen(space);

	uint8_t *crc_checksum = (uint8_t *)&crc_boot0[BOOT0_HAMSA];
	int crc_hex_len = bin2hex(crc_checksum, 4, buf_p, 8);
	buf_p += crc_hex_len;
	*len += crc_hex_len;

	ret = true;
	return ret;
}

static bool get_boot0_nuwa0_fw_version(void *info_p, uint8_t *buf, uint8_t *len)
{
	CHECK_NULL_ARG_WITH_RETURN(info_p, false);
	CHECK_NULL_ARG_WITH_RETURN(buf, false);
	CHECK_NULL_ARG_WITH_RETURN(len, false);
	// read version from asic first
	get_fw_version_boot0_from_asic();
	bool ret = false;
	const char *remain_str_p = "flash nuwa0 BOOT0: ";
	uint8_t *buf_p = buf;
	*len = 0;

	memcpy(buf_p, remain_str_p, strlen(remain_str_p));
	buf_p += strlen(remain_str_p);
	*len += strlen(remain_str_p);
	uint8_t *version = (uint8_t *)&version_boot0[BOOT0_NUWA0];
	LOG_INF("version_boot0[BOOT0_NUWA0]: %x", version_boot0[BOOT0_NUWA0]);
	// bin2hex: 3 bytes → 6 chars
	int hex_len = bin2hex(version, 3, buf_p, 6);
	buf_p += hex_len;
	*len += hex_len;

	const char *space = " ";
	memcpy(buf_p, space, strlen(space));
	buf_p += strlen(space);
	*len += strlen(space);

	uint8_t *crc_checksum = (uint8_t *)&crc_boot0[BOOT0_NUWA0];
	int crc_hex_len = bin2hex(crc_checksum, 4, buf_p, 8);
	buf_p += crc_hex_len;
	*len += crc_hex_len;

	ret = true;
	return ret;
}

static bool get_boot0_nuwa1_fw_version(void *info_p, uint8_t *buf, uint8_t *len)
{
	CHECK_NULL_ARG_WITH_RETURN(info_p, false);
	CHECK_NULL_ARG_WITH_RETURN(buf, false);
	CHECK_NULL_ARG_WITH_RETURN(len, false);
	get_fw_version_boot0_from_asic();
	bool ret = false;
	const char *remain_str_p = "flash nuwa1 BOOT0: ";
	uint8_t *buf_p = buf;
	*len = 0;
	memcpy(buf_p, remain_str_p, strlen(remain_str_p));
	buf_p += strlen(remain_str_p);
	*len += strlen(remain_str_p);
	uint8_t *version = (uint8_t *)&version_boot0[BOOT0_NUWA1];
	LOG_INF("version_boot0[BOOT0_NUWA1]: %x", version_boot0[BOOT0_NUWA1]);
	// bin2hex: 3 bytes → 6 chars
	int hex_len = bin2hex(version, 3, buf_p, 6);
	buf_p += hex_len;
	*len += hex_len;

	const char *space = " ";
	memcpy(buf_p, space, strlen(space));
	buf_p += strlen(space);
	*len += strlen(space);

	uint8_t *crc_checksum = (uint8_t *)&crc_boot0[BOOT0_NUWA1];
	int crc_hex_len = bin2hex(crc_checksum, 4, buf_p, 8);
	buf_p += crc_hex_len;
	*len += crc_hex_len;

	ret = true;
	return ret;
}

#define CLK_U618_EEPROM_MAX_WRITE_SIZE                                                             \
	MIN(M24256_EEPROM_PAGE_SIZE, (I2C_BUFF_SIZE - M24256_EEPROM_ADDR_SIZE))

static void clk_u618_restore_polling(void)
{
	set_plat_sensor_polling_enable_flag(true);
	set_cpld_polling_enable_flag(true);
}

BUILD_ASSERT(I2C_BUFF_SIZE > M24256_EEPROM_ADDR_SIZE, "I2C buffer is too small for EEPROM address");

BUILD_ASSERT(CLK_U618_EEPROM_MAX_WRITE_SIZE > 0,
	     "EEPROM maximum write size must be greater than zero");

struct clk_eeprom_geometry {
	uint32_t size;
	uint32_t page_size;
	uint8_t addr_size;
};

static const struct clk_eeprom_geometry m24256_geometry = {
	.size = M24256_EEPROM_SIZE,
	.page_size = M24256_EEPROM_PAGE_SIZE,
	.addr_size = M24256_EEPROM_ADDR_SIZE,
};

static const struct clk_eeprom_geometry m24c16_geometry = {
	.size = M24C16_EEPROM_SIZE,
	.page_size = M24C16_EEPROM_PAGE_SIZE,
	.addr_size = M24C16_EEPROM_ADDR_SIZE,
};

static int clk_eeprom_read(uint8_t bus, uint8_t addr, uint32_t offset, uint8_t *data,
			   uint32_t data_size, const struct clk_eeprom_geometry *geometry);

static int rc38108_reg_read(uint16_t reg_addr, uint8_t *buf, uint8_t len)
{
	CHECK_NULL_ARG_WITH_RETURN(buf, -EINVAL);

	if ((len == 0) || (len > I2C_BUFF_SIZE)) {
		LOG_ERR("Invalid RC38108 read length: %u", len);
		return -EINVAL;
	}

	I2C_MSG msg = { 0 };

	msg.bus = I2C_BUS_RC38108;
	msg.target_addr = RC38108_I2C_ADDR;
	msg.tx_len = 2;
	msg.rx_len = len;

	msg.data[0] = (uint8_t)(reg_addr >> 8);
	msg.data[1] = (uint8_t)(reg_addr & 0xFF);

	int ret = i2c_master_read(&msg, 3);
	if (ret) {
		LOG_ERR("RC38108 register read 0x%04X failed (%d)", reg_addr, ret);
		return ret;
	}

	memcpy(buf, msg.data, len);

	return 0;
}

static int rc38108_reg_write(uint16_t reg_addr, const uint8_t *buf, uint8_t len)
{
	CHECK_NULL_ARG_WITH_RETURN(buf, -EINVAL);

	if ((len == 0) || (((uint32_t)len + 2U) > I2C_BUFF_SIZE)) {
		LOG_ERR("Invalid RC38108 write length: %u", len);
		return -EINVAL;
	}

	I2C_MSG msg = { 0 };

	msg.bus = I2C_BUS_RC38108;
	msg.target_addr = RC38108_I2C_ADDR;
	msg.tx_len = 2 + len;
	msg.rx_len = 0;

	msg.data[0] = (uint8_t)(reg_addr >> 8);
	msg.data[1] = (uint8_t)(reg_addr & 0xFF);

	memcpy(&msg.data[2], buf, len);

	int ret = i2c_master_write(&msg, 3);
	if (ret) {
		LOG_ERR("RC38108 register write 0x%04X failed (%d)", reg_addr, ret);
		return ret;
	}

	return 0;
}

static int rc38108_set_gpio1_input(void)
{
	uint8_t cnfg[2] = { 0 };
	uint8_t pad = 0;
	int ret;

	ret = rc38108_reg_read(RC38108_REG_GPIO1_PAD_CNFG, &pad, sizeof(pad));
	if (ret) {
		LOG_ERR("Failed to read RC38108 GPIO1 pad configuration (%d)", ret);
		return ret;
	}

	pad |= BIT(RC38108_PAD_OE_B_BIT);

	ret = rc38108_reg_write(RC38108_REG_GPIO1_PAD_CNFG, &pad, sizeof(pad));
	if (ret) {
		LOG_ERR("Failed to disable RC38108 GPIO1 output buffer (%d)", ret);
		return ret;
	}

	ret = rc38108_reg_read(RC38108_REG_GPIO1_CNFG, cnfg, sizeof(cnfg));
	if (ret) {
		LOG_ERR("Failed to read RC38108 GPIO1 configuration (%d)", ret);
		return ret;
	}

	cnfg[0] = RC38108_GPIO_FUNC_INPUT;

	ret = rc38108_reg_write(RC38108_REG_GPIO1_CNFG, cnfg, sizeof(cnfg));
	if (ret) {
		LOG_ERR("Failed to configure RC38108 GPIO1 as input (%d)", ret);
		return ret;
	}

	LOG_INF("RC38108 GPIO1 configured as input");

	return 0;
}

static int rc38108_restore_gpio1_apll_lock(void)
{
	uint8_t cnfg[2] = { 0 };
	uint8_t pad = 0;
	int ret;

	ret = rc38108_reg_read(RC38108_REG_GPIO1_CNFG, cnfg, sizeof(cnfg));
	if (ret) {
		LOG_ERR("Failed to read RC38108 GPIO1 configuration (%d)", ret);
		return ret;
	}

	cnfg[0] = RC38108_GPIO_FUNC_APLL_LOCK;

	ret = rc38108_reg_write(RC38108_REG_GPIO1_CNFG, cnfg, sizeof(cnfg));
	if (ret) {
		LOG_ERR("Failed to restore RC38108 GPIO1 APLL lock function (%d)", ret);
		return ret;
	}

	ret = rc38108_reg_read(RC38108_REG_GPIO1_PAD_CNFG, &pad, sizeof(pad));
	if (ret) {
		LOG_ERR("Failed to read RC38108 GPIO1 pad configuration (%d)", ret);
		return ret;
	}

	pad &= ~BIT(RC38108_PAD_OE_B_BIT);

	ret = rc38108_reg_write(RC38108_REG_GPIO1_PAD_CNFG, &pad, sizeof(pad));
	if (ret) {
		LOG_ERR("Failed to enable RC38108 GPIO1 output buffer (%d)", ret);
		return ret;
	}

	LOG_INF("RC38108 GPIO1 restored as APLL lock output");

	return 0;
}

static int rc38108_get_apll_lock(void)
{
	uint8_t sts = 0;
	int ret = rc38108_reg_read(RC38108_REG_APLL_STS, &sts, sizeof(sts));
	if (ret)
		return ret;

	return !!(sts & BIT(RC38108_APLL_STS_LOCK_BIT));
}

static int rc38108_wait_apll_lock(void)
{
	for (int retry = 0; retry < RC38108_APLL_LOCK_POLL_COUNT; retry++) {
		int status = rc38108_get_apll_lock();
		if (status < 0)
			return status;

		if (status == 1) {
			LOG_INF("RC38108 APLL lock detected");
			return 0;
		}

		k_msleep(RC38108_APLL_LOCK_POLL_INTERVAL_MS);
	}

	LOG_ERR("RC38108 APLL lock timeout");

	return -ETIMEDOUT;
}

static int rc38108_wait_device_ready(void)
{
	for (int retry = 0; retry < RC38108_APLL_LOCK_POLL_COUNT; retry++) {
		uint8_t sts = 0;
		int ret = rc38108_reg_read(RC38108_REG_DEVICE_STS, &sts, sizeof(sts));

		if (ret)
			return ret;

		if (sts & BIT(RC38108_DEVICE_STS_READY_BIT))
			return 0;

		k_msleep(RC38108_APLL_LOCK_POLL_INTERVAL_MS);
	}

	LOG_ERR("RC38108 device-ready timeout");
	return -ETIMEDOUT;
}

static int clk_u618_restore_access(void)
{
	int result = 0;

	int ret = gpio_set(U694_EN_R, GPIO_LOW);
	if (ret) {
		LOG_ERR("Failed to return CLK U618 EEPROM path to RC38108 (%d)", ret);
		result = ret;
	}

	ret = rc38108_restore_gpio1_apll_lock();
	if (ret) {
		LOG_ERR("Failed to restore RC38108 GPIO1 (%d)", ret);
		if (!result)
			result = ret;
	}

	return result;
}

uint8_t pldm_pre_clk_u618_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);
	pldm_fw_update_param_t *p = (pldm_fw_update_param_t *)fw_update_param;

	p->bus = CLK_U618_I2C_BUS;
	p->addr = CLK_U618_EEPROM_ADDR;

	// if (!is_mb_dc_on()) {
	// 	LOG_ERR("CLK U618 update requires DC on");
	// 	return 1;
	// }

	int ret = gpio_get(U695_EN_R);
	if (ret < 0) {
		LOG_ERR("Failed to read U695_EN_R state (%d)", ret);
		return 1;
	}
	if (ret != GPIO_LOW) {
		LOG_ERR("U695_EN_R is enabled; cannot update CLK U618 EEPROM");
		return 1;
	}

	ret = rc38108_set_gpio1_input();
	if (ret) {
		rc38108_restore_gpio1_apll_lock();
		return 1;
	}

	set_plat_sensor_polling_enable_flag(false);
	set_cpld_polling_enable_flag(false);
	k_msleep(PLAT_WAIT_SENSOR_POLLING_END_DELAY_MS);

	uint8_t value = CLK_312MHZ_ENABLE;
	if (!plat_write_cpld(CPLD_OFFSET_CLK_312MHZ_EN, &value)) {
		return false;
	}

	ret = gpio_set(U694_EN_R, GPIO_HIGH);
	if (ret) {
		LOG_ERR("Failed to enable CLK U618 EEPROM path (%d)", ret);
		goto fail;
	}

	uint8_t probe_data = 0;
	ret = clk_eeprom_read(CLK_U618_I2C_BUS, p->addr, 0, &probe_data, sizeof(probe_data),
			      &m24256_geometry);
	if (ret) {
		LOG_ERR("CLK U618 EEPROM did not respond at 7-bit address 0x%02X", p->addr);
		goto fail;
	}

	LOG_INF("CLK U618 EEPROM update path is ready");

	return 0;

fail:
	gpio_set(U694_EN_R, GPIO_LOW);
	rc38108_restore_gpio1_apll_lock();
	clk_u618_restore_polling();
	return 1;
}

static int clk_eeprom_read(uint8_t bus, uint8_t addr, uint32_t offset, uint8_t *data,
			   uint32_t data_size, const struct clk_eeprom_geometry *geometry)
{
	CHECK_NULL_ARG_WITH_RETURN(data, 1);
	CHECK_NULL_ARG_WITH_RETURN(geometry, 1);

	if ((data_size == 0) || (data_size > I2C_BUFF_SIZE)) {
		LOG_ERR("Invalid EEPROM read size: %u, maximum: %u", data_size, I2C_BUFF_SIZE);
		return 1;
	}

	if ((offset >= geometry->size) || (data_size > (geometry->size - offset))) {
		LOG_ERR("EEPROM read exceeds memory range, offset: 0x%x, "
			"length: %u",
			offset, data_size);
		return 1;
	}

	I2C_MSG msg = { 0 };

	msg.bus = bus;
	msg.target_addr = addr;
	msg.tx_len = geometry->addr_size;
	msg.rx_len = data_size;

	if (geometry->addr_size == 1) {
		msg.target_addr |= (uint8_t)((offset >> 8) & 0x07);
		msg.data[0] = (uint8_t)(offset & 0xFF);
	} else {
		msg.data[0] = (uint8_t)((offset >> 8) & 0xFF);
		msg.data[1] = (uint8_t)(offset & 0xFF);
	}

	int ret = i2c_master_read(&msg, CLK_EEPROM_READ_RETRY);
	if (ret) {
		LOG_ERR("CLK U618 EEPROM read failed, offset: 0x%x, "
			"length: %u, ret: %d",
			offset, data_size, ret);
		return 1;
	}

	memcpy(data, msg.data, data_size);

	return 0;
}

static int clk_eeprom_verify_page(uint8_t bus, uint8_t addr, uint32_t offset,
				  const uint8_t *expected_data, uint32_t data_size,
				  const struct clk_eeprom_geometry *geometry)
{
	CHECK_NULL_ARG_WITH_RETURN(expected_data, 1);
	CHECK_NULL_ARG_WITH_RETURN(geometry, 1);

	if ((data_size == 0) || (data_size > geometry->page_size)) {
		LOG_ERR("Invalid EEPROM verify size: %u", data_size);
		return 1;
	}

	uint8_t read_buf[M24256_EEPROM_PAGE_SIZE] = { 0 };

	int ret = clk_eeprom_read(bus, addr, offset, read_buf, data_size, geometry);
	if (ret)
		return 1;

	if (memcmp(read_buf, expected_data, data_size) != 0) {
		LOG_ERR("CLK U618 EEPROM verify failed, offset: 0x%x, length: %u", offset,
			data_size);

		LOG_HEXDUMP_ERR(expected_data, data_size, "expected");
		LOG_HEXDUMP_ERR(read_buf, data_size, "read back");

		for (uint32_t i = 0; i < data_size; i++) {
			if (read_buf[i] != expected_data[i]) {
				LOG_ERR("First mismatch at EEPROM offset 0x%x: expected=0x%02x, read=0x%02x",
					offset + i, expected_data[i], read_buf[i]);
				break;
			}
		}

		return 1;
	}

	LOG_DBG("CLK U618 EEPROM verify passed, offset: 0x%x, length: %u", offset, data_size);

	return 0;
}

static int clk_eeprom_write_page(uint8_t bus, uint8_t addr, uint32_t offset, const uint8_t *data,
				 uint32_t data_size, const struct clk_eeprom_geometry *geometry)
{
	CHECK_NULL_ARG_WITH_RETURN(data, 1);
	CHECK_NULL_ARG_WITH_RETURN(geometry, 1);

	uint32_t max_write_size =
		MIN(geometry->page_size, (uint32_t)CLK_U618_EEPROM_MAX_WRITE_SIZE);

	if ((data_size == 0) || (data_size > max_write_size)) {
		LOG_ERR("Invalid EEPROM transaction size: %u, maximum: %u", data_size,
			max_write_size);
		return 1;
	}

	if ((offset >= geometry->size) || (data_size > (geometry->size - offset))) {
		LOG_ERR("EEPROM write exceeds memory range, offset: 0x%x, length: %u", offset,
			data_size);
		return 1;
	}

	uint32_t page_offset = offset % geometry->page_size;

	uint32_t page_remaining = geometry->page_size - page_offset;

	if (data_size > page_remaining) {
		LOG_ERR("EEPROM write crosses page boundary, offset: 0x%x, "
			"length: %u, page remaining: %u",
			offset, data_size, page_remaining);
		return 1;
	}

	I2C_MSG msg = { 0 };

	msg.bus = bus;
	msg.target_addr = addr;
	msg.tx_len = geometry->addr_size + data_size;
	msg.rx_len = 0;

	if (geometry->addr_size == 1) {
		msg.target_addr |= (uint8_t)((offset >> 8) & 0x07);
		msg.data[0] = (uint8_t)(offset & 0xFF);
	} else {
		msg.data[0] = (uint8_t)((offset >> 8) & 0xFF);
		msg.data[1] = (uint8_t)(offset & 0xFF);
	}

	memcpy(&msg.data[geometry->addr_size], data, data_size);

	int ret = i2c_master_write(&msg, CLK_EEPROM_WRITE_RETRY);
	if (ret) {
		LOG_ERR("CLK U618 EEPROM write failed, offset: 0x%x, length: %u, ret: %d", offset,
			data_size, ret);
		return 1;
	}

	k_msleep(CLK_EEPROM_WRITE_DELAY_MS);

	return 0;
}

static int clk_eeprom_write(uint8_t bus, uint8_t addr, uint32_t offset, const uint8_t *data,
			    uint32_t data_size, const struct clk_eeprom_geometry *geometry)
{
	CHECK_NULL_ARG_WITH_RETURN(data, 1);
	CHECK_NULL_ARG_WITH_RETURN(geometry, 1);

	if (data_size == 0) {
		LOG_ERR("CLK U618 EEPROM write size is zero");
		return 1;
	}

	if ((offset >= geometry->size) || (data_size > (geometry->size - offset))) {
		LOG_ERR("Invalid EEPROM write range, offset: 0x%x, length: %u", offset, data_size);
		return 1;
	}

	uint32_t written_size = 0;

	while (written_size < data_size) {
		uint32_t current_offset = offset + written_size;
		uint32_t remaining_size = data_size - written_size;
		uint32_t page_offset = current_offset % geometry->page_size;
		uint32_t page_remaining = geometry->page_size - page_offset;

		uint32_t write_size = MIN(remaining_size, page_remaining);

		write_size = MIN(write_size, (uint32_t)CLK_U618_EEPROM_MAX_WRITE_SIZE);

		const uint8_t *current_data = data + written_size;

		if (clk_eeprom_write_page(bus, addr, current_offset, current_data, write_size,
					  geometry)) {
			LOG_ERR("CLK U618 EEPROM block write failed, offset: 0x%x, length: %u",
				current_offset, write_size);
			return 1;
		}

		if (clk_eeprom_verify_page(bus, addr, current_offset, current_data, write_size,
					   geometry)) {
			LOG_ERR("CLK U618 EEPROM block verify failed, offset: 0x%x, length: %u",
				current_offset, write_size);
			return 1;
		}

		written_size += write_size;

		LOG_DBG("CLK U618 EEPROM write/verify completed, "
			"offset: 0x%x, length: %u, progress: %u/%u",
			current_offset, write_size, written_size, data_size);
	}

	return 0;
}

uint8_t pldm_clk_eeprom_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);

	pldm_fw_update_param_t *p = (pldm_fw_update_param_t *)fw_update_param;

	CHECK_NULL_ARG_WITH_RETURN(p->data, 1);

	const struct clk_eeprom_geometry *geometry;

	switch (p->comp_id) {
	case COMPNT_CLK_U618:
		geometry = &m24256_geometry;
		break;
	case COMPNT_CLK_U86:
	case COMPNT_CLK_U200045:
		geometry = &m24c16_geometry;
		break;
	default:
		LOG_ERR("Unsupported CLK EEPROM component: %u", p->comp_id);
		return 1;
	}

	LOG_INF("CLK EEPROM PLDM block: offset=0x%x, length=%u", p->data_ofs, p->data_len);

	LOG_DBG("CLK U618 image size: %u", fw_update_cfg.image_size);

	LOG_DBG("CLK U618 maximum PLDM buffer size: %u", fw_update_cfg.max_buff_size);

	if ((fw_update_cfg.image_size == 0) || (fw_update_cfg.image_size > geometry->size)) {
		LOG_ERR("Invalid CLK EEPROM firmware image size: %u, "
			"EEPROM size: %u",
			fw_update_cfg.image_size, geometry->size);
		return 1;
	}

	if (p->data_len == 0) {
		LOG_ERR("CLK U618 firmware block length is zero");
		return 1;
	}

	if ((p->data_ofs >= fw_update_cfg.image_size) ||
	    (p->data_len > (fw_update_cfg.image_size - p->data_ofs))) {
		LOG_ERR("Invalid CLK U618 firmware block, offset: 0x%x, "
			"length: %u, image size: %u",
			p->data_ofs, p->data_len, fw_update_cfg.image_size);
		return 1;
	}

	if (clk_eeprom_write(p->bus, p->addr, p->data_ofs, p->data, p->data_len, geometry)) {
		LOG_ERR("CLK EEPROM firmware write/verify failed offset: 0x%x, length: %u",
			p->data_ofs, p->data_len);
		return 1;
	}

	p->next_ofs = p->data_ofs + p->data_len;

	if (p->next_ofs < fw_update_cfg.image_size) {
		uint32_t remaining_size = fw_update_cfg.image_size - p->next_ofs;
		p->next_len = MIN(remaining_size, fw_update_cfg.max_buff_size);
	} else {
		p->next_len = 0;
	}

	LOG_DBG("CLK U618 block completed: next offset=0x%x next length=%u", p->next_ofs,
		p->next_len);

	return 0;
}

uint8_t pldm_post_clk_u618_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);
	const pldm_fw_update_param_t *p = (const pldm_fw_update_param_t *)fw_update_param;

	int ret;
	int result = 0;

	ret = gpio_get(U694_EN_R);
	if (ret < 0) {
		LOG_ERR("Failed to read CLK U618 EEPROM path state (%d)", ret);
		return 1;
	}
	if (ret != GPIO_HIGH) {
		LOG_ERR("CLK U618 EEPROM path is not enabled");
		return 1;
	}

	uint8_t value = CLK_312MHZ_DISABLE;
	if (!plat_write_cpld(CPLD_OFFSET_CLK_312MHZ_EN, &value)) {
		return false;
	}

	ret = clk_u618_restore_access();
	if (ret)
		result = ret;

	if (!p->data || !p->data_len || (p->data_ofs + p->data_len != fw_update_cfg.image_size) ||
	    (p->next_len != 0)) {
		LOG_ERR("CLK U618 update did not complete; skip DC cycle");
		clk_u618_restore_polling();
		return 1;
	}

	if (result) {
		clk_u618_restore_polling();
		return 1;
	}

	if (!arke_power_control(0)) {
		LOG_ERR("Arke power off failed");
		clk_u618_restore_polling();
		return 1;
	}

	k_msleep(2000);

	if (!arke_power_control(1)) {
		LOG_ERR("Arke power on failed");
		clk_u618_restore_polling();
		return 1;
	}

	ret = rc38108_wait_device_ready();
	if (ret) {
		LOG_ERR("RC38108 failed to become ready after DC cycle (%d)", ret);
		clk_u618_restore_polling();
		return 1;
	}

	ret = rc38108_wait_apll_lock();
	if (ret) {
		LOG_ERR("RC38108 failed to assert APLL lock (%d)", ret);
		clk_u618_restore_polling();
		return 1;
	}

	clk_u618_restore_polling();
	LOG_INF("CLK U618 EEPROM update and verification completed successfully");

	return 0;
}

static int clk_rc210xx_get_device_ready(uint8_t bus, uint8_t addr, const char *name)
{
	I2C_MSG msg = { 0 };

	msg.bus = bus;
	msg.target_addr = addr;
	msg.tx_len = 1;
	msg.rx_len = 2;
	msg.data[0] = RC210XX_REG_DEVICE_STS;

	int ret = i2c_master_read(&msg, CLK_EEPROM_READ_RETRY);
	if (ret) {
		LOG_ERR("CLK %s device status read failed (%d)", name, ret);
		return -EIO;
	}

	return !!(msg.data[1] & BIT(RC210XX_DEVICE_READY_BIT));
}

static int clk_rc210xx_wait_device_ready(uint8_t bus, uint8_t addr, const char *name)
{
	for (int retry = 0; retry < RC38108_APLL_LOCK_POLL_COUNT; retry++) {
		int ready = clk_rc210xx_get_device_ready(bus, addr, name);

		if (ready > 0)
			return 0;

		k_msleep(RC38108_APLL_LOCK_POLL_INTERVAL_MS);
	}

	LOG_ERR("CLK %s device-ready timeout", name);
	return -ETIMEDOUT;
}

static uint8_t pldm_pre_clk_rc210xx_update(void *fw_update_param, uint8_t bus, uint8_t clk_addr,
					   uint8_t eeprom_addr, const char *name,
					   bool check_device_ready)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);
	pldm_fw_update_param_t *p = (pldm_fw_update_param_t *)fw_update_param;

	int ret;
	if (check_device_ready) {
		ret = clk_rc210xx_get_device_ready(bus, clk_addr, name);
		if (ret != 1) {
			LOG_ERR("CLK %s is not ready, status: %d", name, ret);
			return 1;
		}
	}

	ret = gpio_get(U694_EN_R);
	if (ret < 0) {
		LOG_ERR("Failed to read U694_EN_R state (%d)", ret);
		return 1;
	}
	if (ret != GPIO_LOW) {
		LOG_ERR("U694_EN_R is enabled; cannot update CLK %s EEPROM", name);
		return 1;
	}

	p->bus = bus;
	p->addr = eeprom_addr;

	set_plat_sensor_polling_enable_flag(false);
	set_cpld_polling_enable_flag(false);
	k_msleep(PLAT_WAIT_SENSOR_POLLING_END_DELAY_MS);

	ret = gpio_set(U695_EN_R, GPIO_HIGH);
	if (ret) {
		LOG_ERR("Failed to enable CLK %s EEPROM path (%d)", name, ret);
		clk_u618_restore_polling();
		return 1;
	}

	uint8_t probe_data = 0;
	ret = clk_eeprom_read(p->bus, p->addr, 0, &probe_data, sizeof(probe_data),
			      &m24c16_geometry);
	if (ret) {
		LOG_ERR("CLK %s EEPROM did not respond at 7-bit address 0x%02X", name, p->addr);
		gpio_set(U695_EN_R, GPIO_LOW);
		clk_u618_restore_polling();
		return 1;
	}

	LOG_INF("CLK %s EEPROM update path is ready", name);
	return 0;
}

static uint8_t pldm_post_clk_rc210xx_update(void *fw_update_param, uint8_t bus, uint8_t clk_addr,
					    const char *name)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);
	const pldm_fw_update_param_t *p = (const pldm_fw_update_param_t *)fw_update_param;

	int ret = gpio_get(U695_EN_R);
	if (ret < 0) {
		LOG_ERR("Failed to read CLK %s EEPROM path state (%d)", name, ret);
		return 1;
	}
	if (ret != GPIO_HIGH) {
		LOG_ERR("CLK %s EEPROM path is not enabled", name);
		return 1;
	}

	ret = gpio_set(U695_EN_R, GPIO_LOW);
	if (ret) {
		LOG_ERR("Failed to restore CLK %s EEPROM path (%d)", name, ret);
		clk_u618_restore_polling();
		return 1;
	}

	if (!p->data || !p->data_len || (p->data_ofs + p->data_len != fw_update_cfg.image_size) ||
	    (p->next_len != 0)) {
		LOG_ERR("CLK %s update did not complete; skip DC cycle", name);
		clk_u618_restore_polling();
		return 1;
	}

	if (!arke_power_control(0)) {
		LOG_ERR("Arke power off failed");
		clk_u618_restore_polling();
		return 1;
	}

	k_msleep(2000);

	if (!arke_power_control(1)) {
		LOG_ERR("Arke power on failed");
		clk_u618_restore_polling();
		return 1;
	}

	ret = clk_rc210xx_wait_device_ready(bus, clk_addr, name);
	if (ret) {
		clk_u618_restore_polling();
		return 1;
	}

	clk_u618_restore_polling();
	LOG_INF("CLK %s EEPROM update and verification completed successfully", name);
	return 0;
}

uint8_t pldm_pre_clk_u86_update(void *fw_update_param)
{
	return pldm_pre_clk_rc210xx_update(fw_update_param, CLK_U86_I2C_BUS, CLK_GEN_100M_U86_ADDR,
					   CLK_U86_EEPROM_ADDR, "U86", false);
}

uint8_t pldm_post_clk_u86_update(void *fw_update_param)
{
	return pldm_post_clk_rc210xx_update(fw_update_param, CLK_U86_I2C_BUS, CLK_GEN_100M_U86_ADDR,
					    "U86");
}

uint8_t pldm_pre_clk_u200045_update(void *fw_update_param)
{
	if (get_asic_board_id() != ASIC_BOARD_ID_EVB) {
		LOG_ERR("CLK U200045 update is only supported on EVB");
		return 1;
	}

	return pldm_pre_clk_rc210xx_update(fw_update_param, CLK_U200045_I2C_BUS,
					   CLK_U200045_I2C_ADDR, CLK_U200045_EEPROM_ADDR, "U200045",
					   true);
}

uint8_t pldm_post_clk_u200045_update(void *fw_update_param)
{
	return pldm_post_clk_rc210xx_update(fw_update_param, CLK_U200045_I2C_BUS,
					    CLK_U200045_I2C_ADDR, "U200045");
}

// clang-format off
#define VR_COMPONENT_DEF(comp_id)                                                                  \
	{                                                                                          \
		.enable = true, .comp_classification = COMP_CLASS_TYPE_DOWNSTREAM,                 \
		.comp_identifier = comp_id, .comp_classification_index = 0x00,                     \
		.pre_update_func = pldm_pre_vr_update, .update_func = pldm_vr_update,              \
		.pos_update_func = pldm_post_vr_update, .inf = COMP_UPDATE_VIA_I2C,                \
		.activate_method = COMP_ACT_AC_PWR_CYCLE, .self_act_func = NULL,                   \
		.get_fw_version_fn = get_vr_fw_version, .self_apply_work_func = NULL,              \
		.comp_version_str = NULL,                                                          \
	}
// clang-format on

/* PLDM FW update table */
pldm_fw_update_info_t PLDMUPDATE_FW_CONFIG_TABLE[] = {
	{
		.enable = true,
		.comp_classification = COMP_CLASS_TYPE_DOWNSTREAM,
		.comp_identifier = COMPNT_BIC,
		.comp_classification_index = 0x00,
		.pre_update_func = pldm_pre_bic_update,
		.update_func = pldm_bic_update,
		.pos_update_func = NULL,
		.inf = COMP_UPDATE_VIA_SPI,
		.activate_method = COMP_ACT_SELF,
		.self_act_func = pldm_bic_activate,
		.get_fw_version_fn = NULL,
		.self_apply_work_func = NULL,
		.comp_version_str = NULL,
	},
	VR_COMPONENT_DEF(COMPNT_VR_1),
	VR_COMPONENT_DEF(COMPNT_VR_2),
	VR_COMPONENT_DEF(COMPNT_VR_3),
	VR_COMPONENT_DEF(COMPNT_VR_4),
	VR_COMPONENT_DEF(COMPNT_VR_5),
	VR_COMPONENT_DEF(COMPNT_VR_6),
	VR_COMPONENT_DEF(COMPNT_VR_7),
	VR_COMPONENT_DEF(COMPNT_VR_8),
	VR_COMPONENT_DEF(COMPNT_VR_9),
	VR_COMPONENT_DEF(COMPNT_VR_10),
	VR_COMPONENT_DEF(COMPNT_VR_11),
	VR_COMPONENT_DEF(COMPNT_VR_12),
	VR_COMPONENT_DEF(COMPNT_VR_13),
	VR_COMPONENT_DEF(COMPNT_VR_3V3),
	{
		.enable = true,
		.comp_classification = COMP_CLASS_TYPE_DOWNSTREAM,
		.comp_identifier = COMPNT_HAMSA,
		.comp_classification_index = 0x00,
		.pre_update_func = pldm_pre_mtia_flash_update,
		.update_func = pldm_mtia_flash_update,
		.pos_update_func = pldm_post_mtia_flash_update,
		.inf = COMP_UPDATE_VIA_SPI,
		.activate_method = COMP_ACT_SELF,
		.self_act_func = NULL,
		.get_fw_version_fn = get_boot0_hamsa_fw_version,
		.self_apply_work_func = NULL,
		.comp_version_str = NULL,
	},
	{
		.enable = true,
		.comp_classification = COMP_CLASS_TYPE_DOWNSTREAM,
		.comp_identifier = COMPNT_NUWA0,
		.comp_classification_index = 0x00,
		.pre_update_func = pldm_pre_mtia_flash_update,
		.update_func = pldm_mtia_flash_update,
		.pos_update_func = pldm_post_mtia_flash_update,
		.inf = COMP_UPDATE_VIA_SPI,
		.activate_method = COMP_ACT_SELF,
		.self_act_func = NULL,
		.get_fw_version_fn = get_boot0_nuwa0_fw_version,
		.self_apply_work_func = NULL,
		.comp_version_str = NULL,
	},
	{
		.enable = true,
		.comp_classification = COMP_CLASS_TYPE_DOWNSTREAM,
		.comp_identifier = COMPNT_NUWA1,
		.comp_classification_index = 0x00,
		.pre_update_func = pldm_pre_mtia_flash_update,
		.update_func = pldm_mtia_flash_update,
		.pos_update_func = pldm_post_mtia_flash_update,
		.inf = COMP_UPDATE_VIA_SPI,
		.activate_method = COMP_ACT_SELF,
		.self_act_func = NULL,
		.get_fw_version_fn = get_boot0_nuwa1_fw_version,
		.self_apply_work_func = NULL,
		.comp_version_str = NULL,
	},
	{
		.enable = true,
		.comp_classification = COMP_CLASS_TYPE_DOWNSTREAM,
		.comp_identifier = COMPNT_CLK_U618,
		.comp_classification_index = 0x00,
		.pre_update_func = pldm_pre_clk_u618_update,
		.update_func = pldm_clk_eeprom_update,
		.pos_update_func = pldm_post_clk_u618_update,
		.inf = COMP_UPDATE_VIA_I2C,
		.activate_method = COMP_ACT_SELF,
		.self_act_func = NULL,
		.get_fw_version_fn = NULL,
		.self_apply_work_func = NULL,
		.comp_version_str = NULL,
	},
	{
		.enable = true,
		.comp_classification = COMP_CLASS_TYPE_DOWNSTREAM,
		.comp_identifier = COMPNT_CLK_U86,
		.comp_classification_index = 0x00,
		.pre_update_func = pldm_pre_clk_u86_update,
		.update_func = pldm_clk_eeprom_update,
		.pos_update_func = pldm_post_clk_u86_update,
		.inf = COMP_UPDATE_VIA_I2C,
		.activate_method = COMP_ACT_SELF,
		.self_act_func = NULL,
		.get_fw_version_fn = NULL,
		.self_apply_work_func = NULL,
		.comp_version_str = NULL,
	},
	{
		.enable = true,
		.comp_classification = COMP_CLASS_TYPE_DOWNSTREAM,
		.comp_identifier = COMPNT_CLK_U200045,
		.comp_classification_index = 0x00,
		.pre_update_func = pldm_pre_clk_u200045_update,
		.update_func = pldm_clk_eeprom_update,
		.pos_update_func = pldm_post_clk_u200045_update,
		.inf = COMP_UPDATE_VIA_I2C,
		.activate_method = COMP_ACT_SELF,
		.self_act_func = NULL,
		.get_fw_version_fn = NULL,
		.self_apply_work_func = NULL,
		.comp_version_str = NULL,
	},
};

uint8_t plat_pldm_query_device_identifiers(const uint8_t *buf, uint16_t len, uint8_t *resp,
					   uint16_t *resp_len)
{
	CHECK_NULL_ARG_WITH_RETURN(buf, false);
	CHECK_NULL_ARG_WITH_RETURN(resp, PLDM_ERROR);
	CHECK_NULL_ARG_WITH_RETURN(resp_len, PLDM_ERROR);

	LOG_INF("pldm_query_device_identifiers");

	struct pldm_query_device_identifiers_resp *resp_p =
		(struct pldm_query_device_identifiers_resp *)resp;

	resp_p->completion_code = PLDM_SUCCESS;
	resp_p->descriptor_count = 0x03;

	uint8_t iana[PLDM_FWUP_IANA_ENTERPRISE_ID_LENGTH] = { 0x00, 0x00, 0xA0, 0x15 };

	// Set the device id for sd bic
	uint8_t deviceId[PLDM_PCI_DEVICE_ID_LENGTH] = { 0x00, 0x00 };

	uint8_t slotNumber = plat_get_eid() / 10;
	uint8_t slot[PLDM_ASCII_MODEL_NUMBER_SHORT_STRING_LENGTH] = { (char)(slotNumber + '0') };

	uint8_t total_size_of_iana_descriptor =
		sizeof(struct pldm_descriptor_tlv) + sizeof(iana) - 1;

	uint8_t total_size_of_device_id_descriptor =
		sizeof(struct pldm_descriptor_tlv) + sizeof(deviceId) - 1;

	uint8_t total_size_of_slot_descriptor =
		sizeof(struct pldm_descriptor_tlv) + sizeof(slot) - 1;

	if (sizeof(struct pldm_query_device_identifiers_resp) + total_size_of_iana_descriptor +
		    total_size_of_device_id_descriptor + total_size_of_slot_descriptor >
	    PLDM_MAX_DATA_SIZE) {
		LOG_ERR("QueryDeviceIdentifiers data length is over PLDM_MAX_DATA_SIZE define size %d",
			PLDM_MAX_DATA_SIZE);
		resp_p->completion_code = PLDM_ERROR;
		return PLDM_ERROR;
	}

	// Allocate data for tlv which including descriptors data
	struct pldm_descriptor_tlv *tlv_ptr = malloc(total_size_of_iana_descriptor);
	if (tlv_ptr == NULL) {
		LOG_ERR("Memory allocation failed!");
		return PLDM_ERROR;
	}

	tlv_ptr->descriptor_type = PLDM_FWUP_IANA_ENTERPRISE_ID;
	tlv_ptr->descriptor_length = PLDM_FWUP_IANA_ENTERPRISE_ID_LENGTH;
	memcpy(tlv_ptr->descriptor_data, iana, sizeof(iana));

	uint8_t *end_of_id_ptr =
		(uint8_t *)resp + sizeof(struct pldm_query_device_identifiers_resp);

	memcpy(end_of_id_ptr, tlv_ptr, total_size_of_iana_descriptor);
	free(tlv_ptr);

	tlv_ptr = malloc(total_size_of_device_id_descriptor);
	if (tlv_ptr == NULL) {
		LOG_ERR("Memory allocation failed!");
		return PLDM_ERROR;
	}

	tlv_ptr->descriptor_type = PLDM_PCI_DEVICE_ID;
	tlv_ptr->descriptor_length = PLDM_PCI_DEVICE_ID_LENGTH;
	memcpy(tlv_ptr->descriptor_data, deviceId, sizeof(deviceId));

	end_of_id_ptr += total_size_of_iana_descriptor;
	memcpy(end_of_id_ptr, tlv_ptr, total_size_of_device_id_descriptor);
	free(tlv_ptr);

	tlv_ptr = malloc(total_size_of_slot_descriptor);
	if (tlv_ptr == NULL) {
		LOG_ERR("Memory allocation failed!");
		return PLDM_ERROR;
	}

	tlv_ptr->descriptor_type = PLDM_ASCII_MODEL_NUMBER_SHORT_STRING;
	tlv_ptr->descriptor_length = PLDM_ASCII_MODEL_NUMBER_SHORT_STRING_LENGTH;
	memcpy(tlv_ptr->descriptor_data, slot, sizeof(slot));

	end_of_id_ptr += total_size_of_device_id_descriptor;
	memcpy(end_of_id_ptr, tlv_ptr, total_size_of_slot_descriptor);
	free(tlv_ptr);

	resp_p->device_identifiers_len = total_size_of_iana_descriptor +
					 total_size_of_device_id_descriptor +
					 total_size_of_slot_descriptor;

	*resp_len = sizeof(struct pldm_query_device_identifiers_resp) +
		    total_size_of_iana_descriptor + total_size_of_device_id_descriptor +
		    total_size_of_slot_descriptor;

	LOG_INF("pldm_query_device_identifiers done");
	return PLDM_SUCCESS;
}

void load_pldmupdate_comp_config(void)
{
	if (comp_config) {
		LOG_WRN("PLDM update component table has already been load");
		return;
	}

	comp_config_count = ARRAY_SIZE(PLDMUPDATE_FW_CONFIG_TABLE);
	comp_config = malloc(sizeof(pldm_fw_update_info_t) * comp_config_count);
	if (!comp_config) {
		LOG_ERR("comp_config malloc failed");
		return;
	}

	memcpy(comp_config, PLDMUPDATE_FW_CONFIG_TABLE, sizeof(PLDMUPDATE_FW_CONFIG_TABLE));

	if (get_asic_board_id() != ASIC_BOARD_ID_EVB) {
		for (uint8_t i = 0; i < comp_config_count; i++) {
			if (comp_config[i].comp_identifier == COMPNT_CLK_U200045) {
				comp_config[i].enable = false;
				break;
			}
		}
	}
}

// vr update
static uint8_t pldm_pre_vr_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);

	pldm_fw_update_param_t *p = (pldm_fw_update_param_t *)fw_update_param;

	if (get_asic_board_id() != ASIC_BOARD_ID_EVB && p->comp_id == COMPNT_VR_3V3) {
		LOG_ERR("only evb support 3V3 vr update");
		return 1;
	}

	/* Stop sensor polling */
	set_plat_sensor_polling_enable_flag(false);
	k_msleep(2000);

	uint8_t sensor_id = 0;
	char sensor_name[MAX_AUX_SENSOR_NAME_LEN] = { 0 };

	if (!find_sensor_id_and_name_by_firmware_comp_id(p->comp_id, &sensor_id, sensor_name)) {
		LOG_ERR("Can't find sensor id and name by comp id: 0x%x", p->comp_id);
		return 1;
	}

	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	CHECK_NULL_ARG_WITH_RETURN(cfg, 1);

	/* Get bus and target address by sensor number in sensor configuration */
	p->bus = cfg->port;
	p->addr = cfg->target_addr;

	return 0;
}

static uint8_t pldm_post_vr_update(void *fw_update_param)
{
	ARG_UNUSED(fw_update_param);

	/* Start sensor polling */
	k_msleep(2000);
	set_plat_sensor_polling_enable_flag(true);

	return 0;
}

static bool get_vr_fw_version(void *info_p, uint8_t *buf, uint8_t *len)
{
	CHECK_NULL_ARG_WITH_RETURN(info_p, false);
	CHECK_NULL_ARG_WITH_RETURN(buf, false);
	CHECK_NULL_ARG_WITH_RETURN(len, false);

	pldm_fw_update_info_t *p = (pldm_fw_update_info_t *)info_p;

	bool ret = false;
	uint8_t sensor_id = 0;
	char sensor_name[MAX_AUX_SENSOR_NAME_LEN] = { 0 };

	if (is_mb_dc_on() == false)
		return ret;

	/* block getting vr fw version during update */
	if (is_update_state_idle_or_learn_comp() == false) {
		LOG_INF("Comp id %d FW version request failed due to FW update in progress",
			p->comp_identifier);
		return ret;
	}

	if (get_asic_board_id() == ASIC_BOARD_ID_ELECTRA && p->comp_identifier == COMPNT_VR_3V3) {
		LOG_INF("only evb support 3V3 vr version get");
		return ret;
	}

	if (!find_sensor_id_and_name_by_firmware_comp_id(p->comp_identifier, &sensor_id,
							 sensor_name)) {
		LOG_ERR("Can't find sensor id and name by comp id: 0x%x", p->comp_identifier);
		return ret;
	}

	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	CHECK_NULL_ARG_WITH_RETURN(cfg, ret);

	if ((cfg->pre_sensor_read_hook)) {
		if ((cfg->pre_sensor_read_hook)(cfg, cfg->pre_sensor_read_args) == false) {
			LOG_ERR("%d read vr fw pre hook fail!", sensor_id);
			return false;
		}
	};

	uint8_t vr_module = get_vr_module();
	uint32_t version = 0;
	uint16_t remain = 0xFFFF;
	switch (cfg->type) {
	case sensor_dev_mp2971:
		if (!mp2971_get_checksum(cfg->port, cfg->target_addr, &version)) {
			LOG_ERR("The VR MPS2971 version reading failed");
			goto err;
		}
		break;
	case sensor_dev_mp29816a:
		if (!mp29816a_get_fw_version(cfg->port, cfg->target_addr, &version)) {
			LOG_ERR("The VR MPS29816a version reading failed");
			goto err;
		}
		break;
	case sensor_dev_mp29526:
		if (!mp29526_get_fw_version(cfg->port, cfg->target_addr, &version)) {
			LOG_ERR("The VR MPS29526 version reading failed");
			goto err;
		}
		break;
	case sensor_dev_raa228249:
		if (!raa228249_get_crc(cfg->port, cfg->target_addr, &version)) {
			LOG_ERR("The VR RAA228249 version reading failed");
			goto err;
		}
		if (raa228249_get_remaining_wr(cfg->port, cfg->target_addr, (uint8_t *)&remain) <
		    0) {
			LOG_ERR("The VR RAA228249 remaining reading failed");
			goto err;
		}
		break;
	case sensor_dev_raa229140a:
		if (!raa229140a_get_crc(cfg->port, cfg->target_addr, &version)) {
			LOG_ERR("The VR RAA229140A version reading failed");
			goto err;
		}
		if (raa229140a_get_remaining_wr(cfg->port, cfg->target_addr, (uint8_t *)&remain) <
		    0) {
			LOG_ERR("The VR RAA229140A remaining write count reading failed");
			goto err;
		}
		break;
	default:
		LOG_ERR("Unsupport VR type(%d)", cfg->type);
		goto err;
	}

	if (cfg->type == sensor_dev_mp2891 || cfg->type == sensor_dev_mp29816a)
		version = sys_cpu_to_be16(version);
	else if (cfg->type == sensor_dev_raa228249 || cfg->type == sensor_dev_raa229140a ||
		 cfg->type == sensor_dev_mp2971 || cfg->type == sensor_dev_mp29526)
		version = sys_cpu_to_be32(version);
	else
		LOG_ERR("Unsupport VR type(%d)", cfg->type);

	const char *vr_name[] = {
		[VR_MODULE_MPS] = "MPS ",
		[VR_MODULE_RNS] = "RNS ",
		[VR_MODULE_UNKNOWN] = NULL,
	};

	const char *remain_str_p = ", Remain: ";
	uint8_t *buf_p = buf;
	const uint8_t *vr_name_p = vr_name[vr_module];
	*len = 0;

	if (!vr_name_p) {
		LOG_ERR("The pointer of VR string name is NULL");
		goto err;
	}

	memcpy(buf_p, vr_name_p, strlen(vr_name_p));
	buf_p += strlen(vr_name_p);
	*len += strlen(vr_name_p);

	if (cfg->type == sensor_dev_mp2891 || cfg->type == sensor_dev_mp29816a) {
		*len += bin2hex((uint8_t *)&version, 2, buf_p, 4);
		buf_p += 4;
	} else if (cfg->type == sensor_dev_raa228249 || cfg->type == sensor_dev_raa229140a ||
		   cfg->type == sensor_dev_mp2971 || cfg->type == sensor_dev_mp29526) {
		*len += bin2hex((uint8_t *)&version, 4, buf_p, 8);
		buf_p += 8;
	} else {
		LOG_ERR("Unsupport VR type(%d)", cfg->type);
	}

	memcpy(buf_p, remain_str_p, strlen(remain_str_p));
	buf_p += strlen(remain_str_p);
	*len += strlen(remain_str_p);

	if (remain != 0xFFFF) {
		uint8_t packed_remain = (uint8_t)((remain % 10) | (remain / 10 << 4));
		*len += bin2hex(&packed_remain, 1, buf_p, 2);
		buf_p += 2;
	} else {
		*len += bin2hex((uint8_t *)&remain, 2, buf_p, 4);
		buf_p += 4;
	}

	// // add vr rail name
	// add VR rail name with a space
	const uint8_t *vr_rail_name_p = sensor_name;
	// print VR rail name
	const char *space_str_p = ", ";

	// add ", " separator
	memcpy(buf_p, space_str_p, strlen(space_str_p));
	buf_p += strlen(space_str_p);
	*len += strlen(space_str_p);

	// copy rail name
	size_t rail_name_len = strlen((const char *)vr_rail_name_p);
	memcpy(buf_p, vr_rail_name_p, rail_name_len);
	buf_p += rail_name_len;
	*len += rail_name_len;
	ret = true;

err:
	if ((cfg->post_sensor_read_hook)) {
		if ((cfg->post_sensor_read_hook)(cfg, cfg->post_sensor_read_args, 0) == false) {
			LOG_ERR("%d read vr fw post hook fail!", sensor_id);
			ret = false;
		}
	}
	return ret;
}

bool find_sensor_id_and_name_by_firmware_comp_id(uint8_t comp_identifier, uint8_t *sensor_id,
						 char *sensor_name)
{
	CHECK_NULL_ARG_WITH_RETURN(sensor_id, false);
	CHECK_NULL_ARG_WITH_RETURN(sensor_name, false);

	for (uint8_t i = 0; i < ARRAY_SIZE(vr_compnt_mapping_sensor_table); i++) {
		if (vr_compnt_mapping_sensor_table[i].firmware_comp_id == comp_identifier) {
			*sensor_id = vr_compnt_mapping_sensor_table[i].plat_pldm_sensor_id;
			strncpy(sensor_name, vr_compnt_mapping_sensor_table[i].sensor_name,
				MAX_AUX_SENSOR_NAME_LEN);
			return true;
		}
	}

	return false;
}

void plat_reset_prepare()
{
	set_plat_sensor_polling_enable_flag(false);
	set_cpld_polling_enable_flag(false);
	k_msleep(PLAT_WAIT_SENSOR_POLLING_END_DELAY_MS);

	const char *i2c_labels[] = { "I2C_0", "I2C_1", "I2C_2", "I2C_3", "I2C_4",  "I2C_5",
				     "I2C_6", "I2C_7", "I2C_8", "I2C_9", "I2C_10", "I2C_11" };

	for (int i = 0; i < ARRAY_SIZE(i2c_labels); i++) {
		const struct device *check_i2c_dev_by_bus = device_get_binding(i2c_labels[i]);
		if (!check_i2c_dev_by_bus) {
			LOG_ERR("Failed to get binding for %s", i2c_labels[i]);
			continue;
		}

		int ret = i2c_npcm_device_disable(check_i2c_dev_by_bus);
		if (ret) {
			LOG_ERR("Failed to disable %s (ret=%d)", i2c_labels[i], ret);
		} else {
			LOG_INF("%s disabled", i2c_labels[i]);
		}
	}
}

void pal_warm_reset_prepare()
{
	LOG_INF("cmd platform warm reset prepare");
	plat_reset_prepare();
}

void update_temp_boot0_version(uint32_t version, uint8_t index)
{
	version_boot0[index] = version;
}
