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
#include "mp29526.h"
#include "xdpe1e3g6a.h"
#include "drivers/i2c_npcm4xx.h"
#include "util_spi.h"
#include "plat_gpio.h"
#include "plat_cpld.h"
#include "plat_util.h"
#include "plat_work.h"
#include "plat_i2c.h"

#define PLAT_WAIT_SENSOR_POLLING_END_DELAY_MS 1000
#define ARKE_BOOT0_IMG_SIZE 0x1FFFFB

#define CPLD_OFFSET_ASIC_RST_0 0x41
#define ASIC_RST_0_MASK GENMASK(5, 1)
#define CPLD_OFFSET_ASIC_RST_1 0x42
#define ASIC_RST_1_MASK GENMASK(7, 3)

LOG_MODULE_REGISTER(plat_fwupdate);

static uint8_t pldm_pre_vr_update(void *fw_update_param);
static uint8_t pldm_post_vr_update(void *fw_update_param);
static uint8_t pldm_pre_bic_update(void *fw_update_param);
static bool get_vr_fw_version(void *info_p, uint8_t *buf, uint8_t *len);
static bool get_boot0_hamsa_fw_version(void *info_p, uint8_t *buf, uint8_t *len);

/* BIC FW update function */
static uint8_t pldm_pre_bic_update(void *fw_update_param)
{
	ARG_UNUSED(fw_update_param);

	/* Stop sensor polling */
	set_plat_sensor_polling_enable_flag(false);
	LOG_INF("Stop pldm sensor polling");
	return 0;
}

/* VR FW update function */
//clang-format off
#define VR_COMPONENT_DEF(comp_id)                                                                  \
	{                                                                                          \
		.enable = true,                                                                    \
		.comp_classification = COMP_CLASS_TYPE_DOWNSTREAM,                                 \
		.comp_identifier = comp_id,                                                        \
		.comp_classification_index = 0x00,                                                 \
		.pre_update_func = pldm_pre_vr_update,                                             \
		.update_func = pldm_vr_update,                                                     \
		.pos_update_func = pldm_post_vr_update,                                            \
		.inf = COMP_UPDATE_VIA_I2C,                                                        \
		.activate_method = COMP_ACT_AC_PWR_CYCLE,                                          \
		.self_act_func = NULL,                                                             \
		.get_fw_version_fn = get_vr_fw_version,                                            \
		.self_apply_work_func = NULL,                                                      \
		.comp_version_str = NULL,                                                          \
	}
// clang-format on

typedef struct {
	uint8_t firmware_comp_id;
	uint8_t plat_pldm_sensor_id;
	char sensor_name[MAX_AUX_SENSOR_NAME_LEN];
} compnt_mapping_sensor;

compnt_mapping_sensor vr_compnt_mapping_sensor_table[] = {
	{ COMPNT_VR_1, SENSOR_NUM_ASIC_P1V05_VDDC_HBM0145_TEMP_C, "ASIC_P1V05_VDDC_HBM0145" },
	{ COMPNT_VR_2, SENSOR_NUM_ASIC_P0V75_OWL_W_VDD_TEMP_C, "ASIC_P0V75_OWL_W_VDD" },
	{ COMPNT_VR_3, SENSOR_NUM_ASIC_P0V75_VDDPHY_HBM0145_TEMP_C, "ASIC_P0V75_VDDPHY_HBM0145" },
	{ COMPNT_VR_4, SENSOR_NUM_ASIC_P1V05_VDDC_HBM2367_TEMP_C, "ASIC_P1V05_VDDC_HBM2367" },
	{ COMPNT_VR_5, SENSOR_NUM_ASIC_P0V75_OWL_E_VDD_TEMP_C, "ASIC_P0V75_OWL_E_VDD" },
	{ COMPNT_VR_6, SENSOR_NUM_ASIC_P0V75_VDDPHY_HBM2367_TEMP_C, "ASIC_P0V75_VDDPHY_HBM2367" },
	{ COMPNT_VR_7, SENSOR_NUM_ASIC_P0V75_ZORA11_VDDL_TEMP_C, "ASIC_P0V75_ZORA11_VDDL" },
	{ COMPNT_VR_8, SENSOR_NUM_ASIC_P0V75_ZORA10_VDDL_TEMP_C, "ASIC_P0V75_ZORA10_VDDL" },
	{ COMPNT_VR_9, SENSOR_NUM_ASIC_P0V75_ZORA01_VDDL_TEMP_C, "ASIC_P0V75_ZORA01_VDDL" },
	{ COMPNT_VR_10, SENSOR_NUM_ASIC_P0V75_ZORA00_VDDL_TEMP_C, "ASIC_P0V75_ZORA00_VDDL" },
	{ COMPNT_VR_11, SENSOR_NUM_ASIC_P1V8_VPP_HBM0145_TEMP_C, "ASIC_P1V8_VPP_HBM0145" },
	{ COMPNT_VR_12, SENSOR_NUM_ASIC_P0V75_MAX_EW2_VDD_TEMP_C, "ASIC_P0V75_MAX_EW2_VDD" },
	{ COMPNT_VR_13, SENSOR_NUM_ASIC_P0V75_MAX_EW1_VDD_TEMP_C, "ASIC_P0V75_MAX_EW1_VDD" },
	{ COMPNT_VR_3V3, SENSOR_NUM_P3V3_OSFP_TEMP_C, "P3V3_OSFP" },
};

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

	/* Hold VR mutex (and switch mux) during update, released in pldm_post_vr_update */
	if (!pre_vr_read(cfg, cfg->pre_sensor_read_args)) {
		LOG_ERR("comp id: 0x%x, pre_vr_read fail", p->comp_id);
		return 1;
	}

	/* Get bus and target address by sensor number in sensor configuration */
	p->bus = cfg->port;
	p->addr = cfg->target_addr;

	return 0;
}

static uint8_t pldm_post_vr_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);

	const pldm_fw_update_param_t *p = (const pldm_fw_update_param_t *)fw_update_param;
	uint8_t sensor_id = 0;
	char sensor_name[MAX_AUX_SENSOR_NAME_LEN] = { 0 };

	/* Release VR mutex taken in pldm_pre_vr_update */
	if (find_sensor_id_and_name_by_firmware_comp_id(p->comp_id, &sensor_id, sensor_name)) {
		sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
		if (cfg) {
			post_vr_read(cfg, cfg->pre_sensor_read_args, NULL);
		}
	}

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

	const pldm_fw_update_info_t *p = (const pldm_fw_update_info_t *)info_p;

	bool ret = false;
	uint8_t sensor_id = 0;
	char sensor_name[MAX_AUX_SENSOR_NAME_LEN] = { 0 };

	/* VR PMBus is accessible once P3V3 is up, no need to wait for DC on */
	if (sgpio_get(PWRGD_P3V3_R) != GPIO_HIGH)
		return ret;

	/* block getting vr fw version during update */
	if (is_update_state_idle_or_learn_comp() == false) {
		LOG_INF("Comp id %d FW version request failed due to FW update in progress",
			p->comp_identifier);
		return ret;
	}

	if (get_asic_board_id() != ASIC_BOARD_ID_EVB && p->comp_identifier == COMPNT_VR_3V3) {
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
			LOG_DBG("%d read vr fw pre hook fail!", sensor_id);
			return false;
		}
	};

	uint8_t vr_module = get_vr_module();
	uint32_t version = 0;
	uint32_t remain = 0;
	bool has_remain = false;
	switch (cfg->type) {
	case sensor_dev_mp29526:
		if (!mp29526_get_fw_version(cfg->port, cfg->target_addr, &version)) {
			LOG_ERR("The VR MP29526 version reading failed");
			goto err;
		}
		break;
	case sensor_dev_xdpe1e3g6a:
		if (!xdpe1e3g6a_get_config_checksum(cfg->port, cfg->target_addr, &version)) {
			LOG_ERR("The VR XDPE1E3G6A version reading failed");
			goto err;
		}
		/* partition 0 = configuration, unit: bytes */
		if (!xdpe1e_get_otp_remaining(cfg->port, cfg->target_addr, 0, &remain)) {
			LOG_ERR("The VR XDPE1E3G6A remaining reading failed");
			goto err;
		}
		has_remain = true;
		break;
	case sensor_dev_mp2971:
		if (!mp2971_get_checksum(cfg->port, cfg->target_addr, &version)) {
			LOG_ERR("The VR MPS2971 version reading failed");
			goto err;
		}
		break;
	default:
		LOG_ERR("Unsupport VR type(%d)", cfg->type);
		goto err;
	}

	/* all supported VR versions are 32-bit, print MSB first */
	version = sys_cpu_to_be32(version);

	const char *vr_name[] = {
		[VR_MODULE_MPS] = "MPS ",
		[VR_MODULE_SNI] = "SNI ",
		[VR_MODULE_RNS] = "RNS ",
		[VR_MODULE_UNKNOWN] = NULL,
	};

	const char *remain_str_p = ", Remaining Write: ";
	uint8_t *buf_p = buf;
	const char *vr_name_p = (vr_module < ARRAY_SIZE(vr_name)) ? vr_name[vr_module] : NULL;
	*len = 0;

	if (!vr_name_p) {
		LOG_ERR("The pointer of VR string name is NULL");
		goto err;
	}

	memcpy(buf_p, vr_name_p, strlen(vr_name_p));
	buf_p += strlen(vr_name_p);
	*len += strlen(vr_name_p);

	*len += bin2hex((uint8_t *)&version, 4, buf_p, 8);
	buf_p += 8;

	memcpy(buf_p, remain_str_p, strlen(remain_str_p));
	buf_p += strlen(remain_str_p);
	*len += strlen(remain_str_p);

	if (has_remain) {
		/* XDPE OTP remaining, decimal bytes (max 32768) */
		char remain_str[8] = { 0 };
		int n = snprintf(remain_str, sizeof(remain_str), "%u", remain);
		memcpy(buf_p, remain_str, n);
		buf_p += n;
		*len += n;
	} else {
		uint16_t no_remain = 0xFFFF;
		*len += bin2hex((uint8_t *)&no_remain, 2, buf_p, 4);
		buf_p += 4;
	}

	ret = true;

err:
	if ((cfg->post_sensor_read_hook)) {
		if ((cfg->post_sensor_read_hook)(cfg, cfg->post_sensor_read_args, 0) == false) {
			LOG_DBG("%d read vr fw post hook fail!", sensor_id);
			ret = false;
		}
	}
	return ret;
}

static bool set_cpld_bits(uint8_t offset, uint8_t mask, bool high)
{
	uint8_t data = 0;
	if (!plat_read_cpld(offset, &data, 1)) {
		LOG_ERR("read cpld 0x%02x fail", offset);
		return false;
	}

	data = high ? (data | mask) : (data & ~mask);
	if (!plat_write_cpld(offset, &data)) {
		LOG_ERR("write cpld 0x%02x fail", offset);
		return false;
	}

	return true;
}

/* true: hold asic in reset (pull low), false: release reset (pull high) */
bool plat_set_asic_reset(bool hold)
{
	return set_cpld_bits(CPLD_OFFSET_ASIC_RST_0, ASIC_RST_0_MASK, !hold) &&
	       set_cpld_bits(CPLD_OFFSET_ASIC_RST_1, ASIC_RST_1_MASK, !hold);
}

/* ASIC FW update function */
static uint8_t plat_pldm_pre_mtia_flash_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);

	if (!plat_set_asic_reset(true)) {
		LOG_ERR("hold asic reset fail");
		return 1;
	}

	gpio_set(SPI_HAMSA_MUX_IN1, 1);
	LOG_INF("switch hamsa spi to MMC");

	// re-init flash
	const struct device *flash_dev;
	flash_dev = device_get_binding("spi_fiu0_cs1");
	int rc = 0;
	rc = spi_nor_re_init(flash_dev);
	if (rc != 0) {
		LOG_ERR("spi_nor_re_init fail");
		return 1;
	}

	return 0;
}

uint8_t plat_pldm_mtia_flash_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);

	return pldm_fw_update(fw_update_param, DEVSPI_SPI1_CS1);
}

static uint32_t hamsa_boot0_crc32;
static uint32_t hamsa_boot0_version;

static uint8_t plat_pldm_post_mtia_flash_update(void *fw_update_param)
{
	CHECK_NULL_ARG_WITH_RETURN(fw_update_param, 1);

	//read data back to calculate CRC32
	uint8_t *rxbuf = NULL;
	// image data is from 0x0 to 0x1FFFFB, 0x1FFFFC to 0x1FFFFF is CRC32
	int remain = ARKE_BOOT0_IMG_SIZE + 1;
	uint32_t offset = 0;
	uint32_t crc32 = 0;

	rxbuf = malloc(PLAT_CRC32_READ_SIZE);
	if (rxbuf == NULL) {
		LOG_ERR("Fail to allocate size %d", PLAT_CRC32_READ_SIZE);
		gpio_set(SPI_HAMSA_MUX_IN1, 0);
		plat_set_asic_reset(false);
		return 1;
	}

	while (remain > 0) {
		if (remain > PLAT_CRC32_READ_SIZE) {
			if (read_fw_image(offset, PLAT_CRC32_READ_SIZE, rxbuf, DEVSPI_SPI1_CS1)) {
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

	// CRC32 read is done with rxbuf; reuse the same buffer to read the 3-byte version field
	if (read_fw_image(PLAT_FLASH_BOOT0_VER_OFFSET, PLAT_FLASH_BOOT0_VER_SIZE, rxbuf,
			  DEVSPI_SPI1_CS1)) {
		LOG_ERR("read flash : read_fw_image fail");
		SAFE_FREE(rxbuf);
		gpio_set(SPI_HAMSA_MUX_IN1, 0);
		plat_set_asic_reset(false);
		return 1;
	}
	uint32_t ver_value = rxbuf[0] << 16 | rxbuf[1] << 8 | rxbuf[2];
	SAFE_FREE(rxbuf);

	hamsa_boot0_crc32 = crc32;
	hamsa_boot0_version = ver_value;

	// disable spi node
	gpio_set(SPI_HAMSA_MUX_IN1, 0);
	LOG_INF("Disable spi node");
	if (!plat_set_asic_reset(false)) {
		LOG_ERR("release asic reset fail");
		return 1;
	}
	return 0;
}

uint32_t plat_get_image_crc_checksum(void)
{
	return hamsa_boot0_crc32;
}

uint32_t plat_get_image_version(void)
{
	return hamsa_boot0_version;
}

void update_temp_boot0_version(uint32_t version)
{
	hamsa_boot0_version = version;
}

bool plat_get_image_crc_checksum_from_flash(uint32_t *data_ver, uint32_t *data_crc)
{
	CHECK_NULL_ARG_WITH_RETURN(data_ver, false);
	CHECK_NULL_ARG_WITH_RETURN(data_crc, false);

	if (!plat_set_asic_reset(true)) {
		LOG_ERR("hold asic reset fail");
		plat_set_asic_reset(false);
		return false;
	}

	gpio_set(SPI_HAMSA_MUX_IN1, 1);

	// re-init flash
	const struct device *flash_dev = device_get_binding("spi_fiu0_cs1");
	if (spi_nor_re_init(flash_dev) != 0) {
		LOG_ERR("spi_nor_re_init fail");
		gpio_set(SPI_HAMSA_MUX_IN1, 0);
		plat_set_asic_reset(false);
		return false;
	}

	/*
	read data back to combine Ver and CRC32
	0x1FFFF8 (Byte 0): VERSION_PATCH
	0x1FFFF9 (Byte 1): VERSION_MINOR
	0x1FFFFA (Byte 2): VERSION_MAJOR

	0x1FFFFC: CRC32 byte 0
	0x1FFFFD: CRC32 byte 1
	0x1FFFFE: CRC32 byte 2
	0x1FFFFF: CRC32 byte 3
	*/
	uint8_t rxbuf[PLAT_FLASH_BOOT0_VER_CRC_SIZE] = { 0 };
	if (read_fw_image(PLAT_FLASH_BOOT0_VER_OFFSET, PLAT_FLASH_BOOT0_VER_CRC_SIZE, rxbuf,
			  DEVSPI_SPI1_CS1)) {
		LOG_ERR("read_fw_image fail");
		gpio_set(SPI_HAMSA_MUX_IN1, 0);
		plat_set_asic_reset(false);
		return false;
	}

	*data_ver = rxbuf[0] << 16 | rxbuf[1] << 8 | rxbuf[2];
	*data_crc = rxbuf[4] << 24 | rxbuf[5] << 16 | rxbuf[6] << 8 | rxbuf[7];
	hamsa_boot0_version = *data_ver;
	hamsa_boot0_crc32 = *data_crc;

	gpio_set(SPI_HAMSA_MUX_IN1, 0);
	if (!plat_set_asic_reset(false)) {
		LOG_ERR("release asic reset fail");
		return false;
	}
	return true;
}

#define ASIC_VERSION_BYTE 0x68
#define I2C_MAX_RETRY 3

void get_fw_version_boot0_from_asic(void)
{
	I2C_MSG i2c_msg = { .bus = I2C_BUS12, .target_addr = 0x32 };
	i2c_msg.tx_len = 1;
	// Only HAMSA
	// waiting for asic team to confirm.
	i2c_msg.rx_len = 11;
	i2c_msg.data[0] = ASIC_VERSION_BYTE;
	i2c_master_read(&i2c_msg, I2C_MAX_RETRY);

	LOG_INF("boot1 VER : %02d.%02d.%02d", i2c_msg.data[3], i2c_msg.data[2], i2c_msg.data[1]);
	LOG_INF("boot0 VER : %02d.%02d.%02d", i2c_msg.data[8], i2c_msg.data[7], i2c_msg.data[6]);
	uint32_t data_p = i2c_msg.data[8] << 16 | i2c_msg.data[7] << 8 | i2c_msg.data[6];
	if (data_p) {
		LOG_INF("update boot0 version read from asic");
		hamsa_boot0_version = data_p;
	}
}

static bool get_boot0_hamsa_fw_version(void *info_p, uint8_t *buf, uint8_t *len)
{
	CHECK_NULL_ARG_WITH_RETURN(info_p, false);
	CHECK_NULL_ARG_WITH_RETURN(buf, false);
	CHECK_NULL_ARG_WITH_RETURN(len, false);

	get_fw_version_boot0_from_asic();

	const char *remain_str_p = "flash hamsa BOOT0: ";
	uint8_t *buf_p = buf;
	*len = 0;

	memcpy(buf_p, remain_str_p, strlen(remain_str_p));
	buf_p += strlen(remain_str_p);
	*len += strlen(remain_str_p);

	// bin2hex: 3 bytes -> 6 chars
	int hex_len = bin2hex((uint8_t *)&hamsa_boot0_version, 3, buf_p, 6);
	buf_p += hex_len;
	*len += hex_len;

	const char *space = " ";
	memcpy(buf_p, space, strlen(space));
	buf_p += strlen(space);
	*len += strlen(space);

	int crc_hex_len = bin2hex((uint8_t *)&hamsa_boot0_crc32, 4, buf_p, 8);
	buf_p += crc_hex_len;
	*len += crc_hex_len;

	return true;
}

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
		.get_fw_version_fn = pldm_get_bic_comp_fw_version,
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
		.pre_update_func = plat_pldm_pre_mtia_flash_update,
		.update_func = plat_pldm_mtia_flash_update,
		.pos_update_func = plat_pldm_post_mtia_flash_update,
		.inf = COMP_UPDATE_VIA_SPI,
		.activate_method = COMP_ACT_SELF,
		.self_act_func = NULL,
		.get_fw_version_fn = get_boot0_hamsa_fw_version,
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

	size_t filtered_count = 0;
	for (size_t i = 0; i < comp_config_count; i++) {
		// P3V3_OSFP VR only exists on EVB
		if ((get_asic_board_id() != ASIC_BOARD_ID_EVB) &&
		    PLDMUPDATE_FW_CONFIG_TABLE[i].comp_identifier == COMPNT_VR_3V3)
			continue;

		comp_config[filtered_count++] = PLDMUPDATE_FW_CONFIG_TABLE[i];
	}

	comp_config_count = filtered_count;
}

void plat_reset_prepare()
{
	set_plat_sensor_polling_enable_flag(false);
	set_sgpio_fault_scan_enable_flag(false);
	k_msleep(PLAT_WAIT_SENSOR_POLLING_END_DELAY_MS);

	const char *i2c_labels[] = { "I2C_0", "I2C_1", "I2C_2", "I2C_3", "I2C_4",  "I2C_5",
				     "I2C_6", "I2C_7", "I2C_8", "I2C_9", "I2C_10", "I2C_11" };

	for (int i = 0; i < ARRAY_SIZE(i2c_labels); i++) {
		const struct device *i2c_dev = device_get_binding(i2c_labels[i]);
		if (!i2c_dev) {
			LOG_ERR("Failed to get binding for %s", i2c_labels[i]);
			continue;
		}

		int ret = i2c_npcm_device_disable(i2c_dev);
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
