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

#include <kernel.h>
#include <stdlib.h>
#include <logging/log.h>
#include <libutil.h>
#include "plat_sensor_table.h"
#include "fru.h"
#include "plat_fru.h"
#include "plat_event.h"
#include "plat_i2c.h"
#include "plat_log.h"
#include "plat_cpld.h"
#include "plat_hook.h"
#include "plat_class.h"
#include "plat_pldm_sensor.h"
#include "tmp431.h"
#include "emc1413.h"
#include "plat_gpio.h"
#include "plat_thermal.h"
#include "shell_plat_power_sequence.h"
#include "pmbus.h"
#include "plat_util.h"

LOG_MODULE_REGISTER(plat_log);

#define LOG_MAX_INDEX 0x0FFF // recount when log index > 0x0FFF
#define LOG_MAX_NUM 50 // total log amount: 50-1
#define FRU_LOG_START 0x0000 // log offset: 0KB
#define EEPROM_MAX_WRITE_TIME 5 // the BR24G512 eeprom max write time is 3.5 ms
#define CPLD_VR_VENDOR_TYPE_REG 0x1C
#define ERROR_CODE_TYPE_SHIFT 13
#define SENSOR_NUMBER_DONT_CARE 0xFF

static plat_err_log_mapping err_log_data[LOG_MAX_NUM];
static uint16_t err_code_caches[200]; //extend if error code types > 200
static uint16_t next_log_position = 0; // Next position to write in the eeprom, 1-based, defaut 0
static uint16_t next_index = 0; // Next global index to use for logs, 1-based, defaut 0
static uint8_t log_num; // Number of logs in EEPROM
static uint8_t clk_312_5_reinit_event_data[7] = { 0 };

void error_log_event(uint16_t error_code, bool log_status);

typedef struct _vr_device_match_sensor_num {
	uint8_t index;
	uint8_t sensor_num_1;
} vr_device_match_sensor_num;

vr_device_match_sensor_num vr_error_fault_table[] = {
	// follow VR_PWR_LOG_DEVICE_INDEX_E
	// //pwr fault reg 1
	{ PWRGD_OWL_E_TRVDD0P9_R_FAULT, SENSOR_NUM_ASIC_P0V9_OWL_E_TRVDD_TEMP_C },
	{ PWRGD_OWL_W_TRVDD0P9_R_FAULT, SENSOR_NUM_ASIC_P0V9_OWL_W_TRVDD_TEMP_C },
	{ PWRGD_OWL_E_TRVDD0P75_R_FAULT, SENSOR_NUM_ASIC_P0V75_OWL_E_TRVDD_TEMP_C },
	{ PWRGD_OWL_W_TRVDD0P75_R_FAULT, SENSOR_NUM_ASIC_P0V75_OWL_W_TRVDD_TEMP_C },
	{ PWRGD_HAMSA_AVDD_PCIE_R_FAULT, SENSOR_NUM_ASIC_P0V8_HAMSA_AVDD_PCIE_TEMP_C },
	{ PWRGD_HAMSA_VDDHRXTX_PCIE_R_FAULT, SENSOR_NUM_ASIC_P1V2_HAMSA_VDDHRXTX_PCIE_TEMP_C },
	{ PWRGD_P4V2_R_FAULT, 0 }, // TODO
	{ PWRGD_P0V75_AVDD_HCSL_R_FAULT, 0 }, // TODO
	//pwr fault reg 2
	{ PWRGD_MEDHA1_VDD_FAULT, SENSOR_NUM_ASIC_P0V85_MEDHA1_VDD_TEMP_C },
	{ PWRGD_MEDHA0_VDD_FAULT, SENSOR_NUM_ASIC_P0V85_MEDHA0_VDD_TEMP_C },
	{ PWRGD_OWL_E_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V75_OWL_E_VDD_TEMP_C },
	{ PWRGD_OWL_W_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V75_OWL_W_VDD_TEMP_C },
	{ PWRGD_HAMSA_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V85_HAMSA_VDD_TEMP_C },
	{ PWRGD_MAX_S_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V75_MAX_S_VDD_TEMP_C },
	{ PWRGD_MAX_M_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V75_MAX_M_VDD_TEMP_C },
	{ PWRGD_MAX_N_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V75_MAX_N_VDD_TEMP_C },
	//pwr fault reg 3
	{ PWRGD_VDDQL_HBM0_HBM2_HBM4_HBM6_R_FAULT, SENSOR_NUM_ASIC_P0V4_VDDQL_HBM0246_TEMP_C },
	{ PWRGD_VDDQC_HBM0_HBM2_HBM4_HBM6_R_FAULT, SENSOR_NUM_ASIC_P1V1_VDDQC_HBM0246_TEMP_C },
	{ PWRGD_VPP_HBM0_HBM2_HBM4_HBM6_R_FAULT, SENSOR_NUM_ASIC_P1V8_VPP_HBM0246_TEMP_C },
	{ PWRGD_VDDPHY_HBM0_HBM2_HBM4_HBM6_R_FAULT, SENSOR_NUM_ASIC_P0V75_VDDPHY_HBM0246_TEMP_C },
	{ PWRGD_VDDQL_HBM1_HBM3_HBM5_HBM7_R_FAULT, SENSOR_NUM_ASIC_P0V4_VDDQL_HBM1357_TEMP_C },
	{ PWRGD_VDDQC_HBM1_HBM3_HBM5_HBM7_R_FAULT, SENSOR_NUM_ASIC_P1V1_VDDQC_HBM1357_TEMP_C },
	{ PWRGD_VPP_HBM1_HBM3_HBM5_HBM7_R_FAULT, SENSOR_NUM_ASIC_P1V8_VPP_HBM1357_TEMP_C },
	{ PWRGD_VDDPHY_HBM1_HBM3_HBM5_HBM7_R_FAULT, SENSOR_NUM_ASIC_P0V75_VDDPHY_HBM1357_TEMP_C },
	//pwr fault reg 4
	{ PWRGD_PLL_VDDA15_HBM0_HBM2_FAULT, 0 }, // TODO
	{ PWRGD_PLL_VDDA15_HBM1_HBM3_FAULT, 0 }, // TODO
	{ PWRGD_PLL_VDDA15_HBM4_HBM6_FAULT, 0 }, // TODO
	{ PWRGD_PLL_VDDA15_HBM5_HBM7_FAULT, 0 }, // TODO
	{ PWRGD_P0V9_OWL_E_PVDD_FAULT, 0 }, // TODO
	{ PWRGD_P0V9_OWL_W_PVDD_FAULT, 0 }, // TODO
	{ PWRGD_P1V5_E_RVDD_FAULT, 0 }, // TODO
	{ PWRGD_P1V5_W_RVDD_FAULT, 0 }, // TODO
	//pwr fault reg 5
	{ P12V_UBC_PWRGD_FAULT, 0 }, // TODO
	{ PWRGD_P5V_R_FAULT, 0 }, // TODO
	{ PWRGD_P3V3_R_FAULT, 0 }, // TODO
	{ PWRGD_P1V8_R_FAULT, 0 }, // TODO
	{ PWRGD_LDO_IN_1V2_R_FAULT, 0 }, // TODO
	{ PWRGD_P1V5_PLL_VDDA_OWL_FAULT, 0 }, // TODO
	{ PWRGD_P1V5_PLL_VDDA_SOC_FAULT, 0 }, // TODO
	{ PWRGD_PVDD1P5_FAULT, 0 }, // TODO
	// don't care of sensor num
	{ VR_ERR_DEVICE_DONT_CARE, SENSOR_NUMBER_DONT_CARE },
};

typedef struct _vr_error_callback_info_ {
	uint8_t cpld_offset;
	uint8_t bit_mapping_vr_sensor_num[8];
} vr_error_callback_info;

vr_error_callback_info vr_error_callback_info_table[] = {
	// cpld_offset, reading mask, bit_mapping_vr_sensor_num
	{ VR_POWER_FAULT_1_REG,
	  {
		  PWRGD_P0V75_AVDD_HCSL_R_FAULT, // bit0
		  PWRGD_P4V2_R_FAULT, // bit1
		  PWRGD_HAMSA_VDDHRXTX_PCIE_R_FAULT, // bit2
		  PWRGD_HAMSA_AVDD_PCIE_R_FAULT, // bit3
		  PWRGD_OWL_W_TRVDD0P75_R_FAULT, // bit4
		  PWRGD_OWL_E_TRVDD0P75_R_FAULT, // bit5
		  PWRGD_OWL_W_TRVDD0P9_R_FAULT, // bit6
		  PWRGD_OWL_E_TRVDD0P9_R_FAULT // bit7
	  } },
	{ VR_POWER_FAULT_2_REG,
	  {
		  PWRGD_MAX_N_VDD_R_FAULT, // bit0
		  PWRGD_MAX_M_VDD_R_FAULT, // bit1
		  PWRGD_MAX_S_VDD_R_FAULT, // bit2
		  PWRGD_HAMSA_VDD_R_FAULT, // bit3
		  PWRGD_OWL_W_VDD_R_FAULT, // bit4
		  PWRGD_OWL_E_VDD_R_FAULT, // bit5
		  PWRGD_MEDHA0_VDD_FAULT, // bit6
		  PWRGD_MEDHA1_VDD_FAULT // bit7
	  } },
	{ VR_POWER_FAULT_3_REG,
	  {
		  PWRGD_VDDPHY_HBM1_HBM3_HBM5_HBM7_R_FAULT, // bit0
		  PWRGD_VPP_HBM1_HBM3_HBM5_HBM7_R_FAULT, // bit1
		  PWRGD_VDDQC_HBM1_HBM3_HBM5_HBM7_R_FAULT, // bit2
		  PWRGD_VDDQL_HBM1_HBM3_HBM5_HBM7_R_FAULT, // bit3
		  PWRGD_VDDPHY_HBM0_HBM2_HBM4_HBM6_R_FAULT, // bit4
		  PWRGD_VPP_HBM0_HBM2_HBM4_HBM6_R_FAULT, // bit5
		  PWRGD_VDDQC_HBM0_HBM2_HBM4_HBM6_R_FAULT, // bit6
		  PWRGD_VDDQL_HBM0_HBM2_HBM4_HBM6_R_FAULT // bit7
	  } },
	{ VR_POWER_FAULT_4_REG,
	  {
		  PWRGD_P1V5_W_RVDD_FAULT, // bit0
		  PWRGD_P1V5_E_RVDD_FAULT, // bit1
		  PWRGD_P0V9_OWL_W_PVDD_FAULT, // bit2
		  PWRGD_P0V9_OWL_E_PVDD_FAULT, // bit3
		  PWRGD_PLL_VDDA15_HBM5_HBM7_FAULT, // bit4
		  PWRGD_PLL_VDDA15_HBM1_HBM3_FAULT, // bit5
		  PWRGD_PLL_VDDA15_HBM4_HBM6_FAULT, // bit6
		  PWRGD_PLL_VDDA15_HBM0_HBM2_FAULT // bit7
	  } }, // to_do not sure
	{ VR_POWER_FAULT_5_REG,
	  {
		  PWRGD_PVDD1P5_FAULT, // bit0
		  PWRGD_P1V5_PLL_VDDA_SOC_FAULT, // bit1
		  PWRGD_P1V5_PLL_VDDA_OWL_FAULT, // bit2
		  PWRGD_LDO_IN_1V2_R_FAULT, // bit3
		  PWRGD_P1V8_R_FAULT, // bit4
		  PWRGD_P3V3_R_FAULT, // bit5
		  PWRGD_P5V_R_FAULT, // bit6
		  P12V_UBC_PWRGD_FAULT // bit7
	  } }, // to_do not sure
	{ VR_SMBUS_ALERT_EVENT_LOG_REG,
	  { 0x00, VR_ERR_DEVICE_DONT_CARE, VR_ERR_DEVICE_DONT_CARE, VR_ERR_DEVICE_DONT_CARE,
	    VR_ERR_DEVICE_DONT_CARE, VR_ERR_DEVICE_DONT_CARE, VR_ERR_DEVICE_DONT_CARE,
	    VR_ERR_DEVICE_DONT_CARE } },

};
typedef struct vr_smbus_alrt_sensor_map {
	uint8_t bit_number;
	uint8_t vr_cnt;
	uint8_t vr_rail_1_page_0;
	uint8_t vr_rail_1_page_1;
	uint8_t vr_rail_2_page_0;
	uint8_t vr_rail_2_page_1;
} vr_smbus_alrt_sensor_map;

vr_smbus_alrt_sensor_map vr_smbus_alrt_sensor_map_table[] = {
	{ 0, 0 },
	{ 1, 4, VR_RAIL_E_ASIC_P0V75_MAX_N_VDD, VR_RAIL_E_ASIC_P0V8_HAMSA_AVDD_PCIE,
	  VR_RAIL_E_ASIC_P1V2_HAMSA_VDDHRXTX_PCIE, VR_RAIL_E_ASIC_P0V85_HAMSA_VDD },
	{ 2, 4, VR_RAIL_E_ASIC_P1V1_VDDQC_HBM0246, VR_RAIL_E_ASIC_P1V8_VPP_HBM0246,
	  VR_RAIL_E_ASIC_P0V4_VDDQL_HBM0246, VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM0246 },
	{ 3, 4, VR_RAIL_E_ASIC_P0V75_MAX_M_VDD, VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM1357,
	  VR_RAIL_E_ASIC_P1V1_VDDQC_HBM1357, VR_RAIL_E_ASIC_P1V8_VPP_HBM1357 },
	{
		4,
		4,
		VR_RAIL_E_ASIC_P0V9_OWL_W_TRVDD,
		VR_RAIL_E_ASIC_P0V75_OWL_W_TRVDD,
		VR_RAIL_E_ASIC_P0V75_OWL_W_VDD,
		VR_RAIL_E_ASIC_P0V75_MAX_S_VDD,
	},
	{ 5, 4, VR_RAIL_E_ASIC_P0V9_OWL_E_TRVDD, VR_RAIL_E_ASIC_P0V75_OWL_E_TRVDD,
	  VR_RAIL_E_ASIC_P0V75_OWL_E_VDD, VR_RAIL_E_ASIC_P0V4_VDDQL_HBM1357 },
	{ 6, 1, VR_RAIL_E_ASIC_P0V85_MEDHA1_VDD },
	{ 7, 1, VR_RAIL_E_ASIC_P0V85_MEDHA0_VDD },
};

void plat_log_read(uint8_t *log_data, uint8_t cmd_size, uint16_t order)
{
	CHECK_NULL_ARG(log_data);

	// Calculate the target log position based on next_log_position
	uint16_t zero_base_log_position =
		((next_log_position - 1) + LOG_MAX_NUM - order) % LOG_MAX_NUM;

	uint16_t eeprom_address =
		FRU_LOG_START + zero_base_log_position * sizeof(plat_err_log_mapping);

	// LOG_DBG("order: %d, log_position: %d, eeprom_address: 0x%X", order,
	// (zero_base_log_position + 1),
	// eeprom_address); //remove after all log function is ready

	plat_err_log_mapping log_entry;

	if (!plat_eeprom_read(eeprom_address, (uint8_t *)&log_entry,
			      sizeof(plat_err_log_mapping))) {
		LOG_ERR("Failed to read log from EEPROM at position %d (address: 0x%X)", order,
			eeprom_address);
		memset(log_data, 0x00, cmd_size);
		return;
	}

	memcpy(log_data, &log_entry, cmd_size);

	const plat_err_log_mapping *p = (plat_err_log_mapping *)log_data;

	LOG_HEXDUMP_DBG(log_data, cmd_size, "plat_log_read_before");

	if (p->index == 0xFFFF) {
		memset(log_data, 0x00, cmd_size);
	}

	LOG_HEXDUMP_DBG(log_data, cmd_size, "plat_log_read_after");
}

// Clear logs from memory and EEPROM with error handling
void plat_clear_log()
{
	memset(err_log_data, 0xFF, sizeof(err_log_data));
	memset(err_code_caches, 0, sizeof(err_code_caches));

	for (uint8_t i = 0; i < LOG_MAX_NUM; i++) {
		if (!plat_eeprom_write(FRU_LOG_START + sizeof(plat_err_log_mapping) * i,
				       (uint8_t *)err_log_data, sizeof(plat_err_log_mapping))) {
			LOG_ERR("Clear EEPROM Log failed at index %d", i);
		}
		k_msleep(EEPROM_MAX_WRITE_TIME);
	}
	log_num = 0;
	next_index = 1;
	next_log_position = 1;
}

bool vr_fault_get_error_data(uint8_t sensor_id, uint8_t *data)
{
	CHECK_NULL_ARG_WITH_RETURN(data, false);

	bool ret = true;
	uint8_t vr_status_buf[7] = { 0 };

	if (!get_raw_data_from_sensor_id(sensor_id, PMBUS_STATUS_WORD, &vr_status_buf[0], 2)) {
		LOG_ERR("Failed to read VR status word, sensor_id %d", sensor_id);
		ret = false;
	}

	if (!get_raw_data_from_sensor_id(sensor_id, PMBUS_STATUS_VOUT, &vr_status_buf[2], 1)) {
		LOG_ERR("Failed to read VR status vout, sensor_id %d", sensor_id);
		ret = false;
	}

	if (!get_raw_data_from_sensor_id(sensor_id, PMBUS_STATUS_IOUT, &vr_status_buf[3], 1)) {
		LOG_ERR("Failed to read VR status iout, sensor_id %d", sensor_id);
		ret = false;
	}

	if (!get_raw_data_from_sensor_id(sensor_id, PMBUS_STATUS_INPUT, &vr_status_buf[4], 1)) {
		LOG_ERR("Failed to read VR status input, sensor_id %d", sensor_id);
		ret = false;
	}

	if (!get_raw_data_from_sensor_id(sensor_id, PMBUS_STATUS_TEMPERATURE, &vr_status_buf[5],
					 1)) {
		LOG_ERR("Failed to read VR status temperature, sensor_id %d", sensor_id);
		ret = false;
	}

	if (!get_raw_data_from_sensor_id(sensor_id, PMBUS_STATUS_CML, &vr_status_buf[6], 1)) {
		LOG_ERR("Failed to read VR status CML, sensor_id %d", sensor_id);
		ret = false;
	}

	memcpy(data, vr_status_buf, sizeof(vr_status_buf));

	return ret;
}

bool get_multi_vr_status(uint8_t alrt_index, uint8_t *data)
{
	const vr_smbus_alrt_sensor_map *entry;
	uint16_t vr_data;
	uint8_t vr_list[SMBUS_ALRT_MAX_VR_NUM];

	CHECK_NULL_ARG_WITH_RETURN(data, false);

	if (alrt_index >= ARRAY_SIZE(vr_smbus_alrt_sensor_map_table)) {
		LOG_ERR("Invalid SMBus alert index %u", alrt_index);
		return false;
	}

	// Unused bytes are filled with 0xFF.
	memset(data, 0xFF, SMBUS_ALRT_STATUS_DATA_LEN);

	entry = &vr_smbus_alrt_sensor_map_table[alrt_index];

	if (entry->vr_cnt > SMBUS_ALRT_MAX_VR_NUM) {
		LOG_ERR("Invalid vr_cnt %u at SMBus alert index %u", entry->vr_cnt, alrt_index);
		return false;
	}

	vr_list[0] = entry->vr_rail_1_page_0;
	vr_list[1] = entry->vr_rail_1_page_1;
	vr_list[2] = entry->vr_rail_2_page_0;
	vr_list[3] = entry->vr_rail_2_page_1;

	for (int i = 0; i < entry->vr_cnt; i++) {
		if (!plat_get_vr_status(vr_list[i], VR_STAUS_E_STATUS_WORD, &vr_data)) {
			LOG_ERR("SMBus alert: Failed to get VR[%d] status word", vr_list[i]);
			return false;
		}
		LOG_INF("VR[%d] status word: 0x%04x", vr_list[i], vr_data);
		// Write each uint16_t value into the output buffer (little-endian)

		data[(i * SMBUS_ALRT_ENTRY_SIZE)] = vr_list[i];
		data[(i * SMBUS_ALRT_ENTRY_SIZE) + 1] = (uint8_t)(vr_data & 0xFF);
		data[(i * SMBUS_ALRT_ENTRY_SIZE) + 2] = (uint8_t)((vr_data >> 8) & 0xFF);
	}

	return true;
}
uint8_t clk_100mhz_get_lock_status()
{
	I2C_MSG i2c_msg = { 0 };
	uint8_t retry = 5;
	i2c_msg.bus = I2C_BUS3;
	i2c_msg.target_addr = 0x9; //7-bit
	i2c_msg.tx_len = 2;
	i2c_msg.rx_len = 1;
	i2c_msg.data[0] = 0x01; //offset HSB
	i2c_msg.data[1] = 0x3F; //offset LSB

	if (i2c_master_read_without_error_log(&i2c_msg, retry)) {
		return 0xFF; // return invalid status
	}
	return i2c_msg.data[0] & 0x01; //bit0 is the APLL lock status
}
uint8_t clk_312_5mhz_get_lock_status()
{
	I2C_MSG i2c_msg = { 0 };
	uint8_t retry = 5;
	i2c_msg.bus = I2C_BUS3;
	i2c_msg.target_addr = 0x8; // 7-bit
	i2c_msg.tx_len = 2;
	i2c_msg.rx_len = 1;
	i2c_msg.data[0] = 0x00; //offset HSB
	i2c_msg.data[1] = 0xbd; //offset LSB
	if (i2c_master_read_without_error_log(&i2c_msg, retry)) {
		return 0xFF; // return invalid status
	}
	return i2c_msg.data[0] & 0x01; //bit 0 is the APLL lock status
}

bool clk_312_5mhz_read_or_write_reg_value(uint8_t tx_len, uint8_t rx_len, uint8_t hsb_value,
					  uint8_t lsb_value, uint8_t *write_read_value)
{
	k_msleep(10);
	I2C_MSG i2c_msg = { 0 };
	uint8_t retry = 5;
	i2c_msg.bus = I2C_BUS3;
	i2c_msg.target_addr = 0x8; // 7-bit
	i2c_msg.tx_len = tx_len;
	i2c_msg.rx_len = rx_len;
	i2c_msg.data[0] = hsb_value; //offset HSB
	i2c_msg.data[1] = lsb_value; //offset LSB
	if (rx_len > 0) {
		if (i2c_master_read(&i2c_msg, retry)) {
			LOG_ERR("Failed to read clk 312.5MHz reg, offset: 0x%02x%02x", hsb_value,
				lsb_value);
			return false; // return invalid value
		}
	} else {
		for (int i = 2; i < tx_len; i++) {
			i2c_msg.data[i] = write_read_value[i - 2];
		}
		if (i2c_master_write(&i2c_msg, retry)) {
			LOG_ERR("Failed to write clk 312.5MHz reg, offset: 0x%02x%02x", hsb_value,
				lsb_value);
			return false; // return invalid value
		}
		return true;
	}
	// save read back value in *write_read_value
	memcpy(write_read_value, i2c_msg.data, rx_len);
	return true;
}

void check_312_5MHz_init_status()
{
	uint8_t board_id = get_asic_board_id();
	uint8_t rev_id = get_board_rev_id();
	uint8_t read_pwr_en_value = 0;
	if (!plat_read_cpld(VR_EN_PIN_READING_5, &read_pwr_en_value, 1)) {
		LOG_ERR("Failed to read VR_EN_PIN_READING_5 for checking bootstrap flag");
		return;
	}
	read_pwr_en_value = read_pwr_en_value & 0x01; //bit0 is PWR_EN
	LOG_INF("Board ID: %d, Rev ID: %d, PWR_EN: 0x%02x", board_id, rev_id, read_pwr_en_value);
	if (board_id == ASIC_BOARD_ID_RAINBOW && rev_id >= REV_ID_DVT_FAB4) {
		// check 0x00A8
		uint8_t read_value[4] = { 0 };
		if (!clk_312_5mhz_read_or_write_reg_value(2, 4, 0x00, 0xA8, read_value)) {
			LOG_ERR("Failed to read clk 312.5MHz 0x00A8");
			return;
		}
		LOG_INF("Read clk 312.5MHz init reg 0x00A8 value: %02x%02x%02x%02x", read_value[0],
			read_value[1], read_value[2], read_value[3]);
		if (read_value[0] != 0x4D || read_value[1] != 0xC8 || read_value[2] != 0x04 ||
		    read_value[3] != 0x0B) {
			LOG_WRN("CLK 312.5MHz init reg 0x00A8 value is not expected, value: %02x%02x%02x%02x",
				read_value[0], read_value[1], read_value[2], read_value[3]);
			goto CHECK_POWER_ENABLE_AND_REINIT;
		}
		// check 0x0080
		if (!clk_312_5mhz_read_or_write_reg_value(2, 1, 0x00, 0x80, read_value)) {
			LOG_ERR("Failed to read clk 312.5MHz 0x0080");
			return;
		}
		LOG_INF("Read clk 312.5MHz init reg 0x0080 value: %02x", read_value[0]);
		if (read_value[0] != 0x6D) {
			LOG_WRN("CLK 312.5MHz init reg 0x0080 value is not expected, value: %02x",
				read_value[0]);
			goto CHECK_POWER_ENABLE_AND_REINIT;
		}
		// check 0x0088
		if (!clk_312_5mhz_read_or_write_reg_value(2, 2, 0x00, 0x88, read_value)) {
			LOG_ERR("Failed to read clk 312.5MHz 0x0088");
			return;
		}
		LOG_INF("Read clk 312.5MHz init reg 0x0088 value: %02x%02x", read_value[0],
			read_value[1]);
		if (read_value[0] != 0x00 || read_value[1] != 0x20) {
			LOG_WRN("CLK 312.5MHz init reg 0x0088 value is not expected, value: %02x%02x",
				read_value[0], read_value[1]);
			goto CHECK_POWER_ENABLE_AND_REINIT;
		}
		// all good return
		LOG_INF("CLK 312.5MHz init status is good");
		return;
	} else {
		LOG_INF("Board is not >= FAB4, no need to check CLK 312.5MHz init status");
		return;
	}
CHECK_POWER_ENABLE_AND_REINIT:
	// read back all data and put in clk_312_5_reinit_event_data, 4byte + 1byte + 2byte
	if (!clk_312_5mhz_read_or_write_reg_value(2, 4, 0x00, 0xA8, clk_312_5_reinit_event_data)) {
		LOG_ERR("Failed to read clk 312.5MHz init reg 0x00A8");
		return;
	}
	if (!clk_312_5mhz_read_or_write_reg_value(2, 1, 0x00, 0x80,
						  clk_312_5_reinit_event_data + 4)) {
		LOG_ERR("Failed to read clk 312.5MHz init reg 0x0080");
		return;
	}
	if (!clk_312_5mhz_read_or_write_reg_value(2, 2, 0x00, 0x88,
						  clk_312_5_reinit_event_data + 5)) {
		LOG_ERR("Failed to read clk 312.5MHz init reg 0x0088");
		return;
	}
	// check pwr enable
	if (read_pwr_en_value == 1) {
		LOG_ERR("Power is on with unexpected CLK 312.5MHz init status");
		error_log_event(CLK_312_5MHZ_REINIT_ERR_CODE, LOG_ASSERT);
	} else {
		uint8_t error_flag = 0;
		//write 0x00a8, value = 0x4D 0xC8 0x04 0x0B to re-init
		LOG_INF("Power is off with unexpected CLK 312.5MHz init status, try to re-init clk");
		uint8_t write_value[4] = { 0x4D, 0xC8, 0x04, 0x0B };
		if (!clk_312_5mhz_read_or_write_reg_value(6, 0, 0x00, 0xA8, write_value)) {
			LOG_ERR("Failed to write 0x00A8");
		}
		if (!clk_312_5mhz_read_or_write_reg_value(2, 4, 0x00, 0xA8,
							  clk_312_5_reinit_event_data)) {
			LOG_ERR("Failed to read 0x00A8 after re-init");
		}
		if (clk_312_5_reinit_event_data[0] != 0x4D ||
		    clk_312_5_reinit_event_data[1] != 0xC8 ||
		    clk_312_5_reinit_event_data[2] != 0x04 ||
		    clk_312_5_reinit_event_data[3] != 0x0B) {
			LOG_ERR("Re-init clk 312.5MHz 0x00A8 failed");
			error_flag = 1;
		}
		k_msleep(15);
		// write 0x0080, value = 0x6D to re-init
		uint8_t write_value_0080 = 0x6D;
		if (!clk_312_5mhz_read_or_write_reg_value(3, 0, 0x00, 0x80, &write_value_0080)) {
			LOG_ERR("Failed to write 0x0080");
			error_flag = 1;
		}
		if (!clk_312_5mhz_read_or_write_reg_value(2, 1, 0x00, 0x80,
							  clk_312_5_reinit_event_data + 4)) {
			LOG_ERR("Failed to read 0x0080 after re-init");
		}
		if (clk_312_5_reinit_event_data[4] != 0x6D) {
			LOG_ERR("Re-init clk 312.5MHz 0x0080 failed");
			error_flag = 1;
		}
		k_msleep(15);
		// write 0x0088, value = 0x00 0x20 to re-init
		uint8_t write_value_0088[2] = { 0x00, 0x20 };
		if (!clk_312_5mhz_read_or_write_reg_value(4, 0, 0x00, 0x88, write_value_0088)) {
			LOG_ERR("Failed to write 0x0088");
		}
		if (!clk_312_5mhz_read_or_write_reg_value(2, 2, 0x00, 0x88,
							  clk_312_5_reinit_event_data + 5)) {
			LOG_ERR("Failed to read 0x0088 after re-init");
		}
		if (clk_312_5_reinit_event_data[5] != 0x00 ||
		    clk_312_5_reinit_event_data[6] != 0x20) {
			LOG_ERR("Re-init clk 312.5MHz 0x0088 failed");
			error_flag = 1;
		}
		// do APLL re-init
		uint8_t write_value_0D00 = 0x00;
		if (!clk_312_5mhz_read_or_write_reg_value(2, 0, 0x0D, 0x00, &write_value_0D00)) {
			LOG_ERR("Failed to write 0x0D00 0x00");
		}
		write_value_0D00 = 0x02;
		if (!clk_312_5mhz_read_or_write_reg_value(2, 0, 0x0D, 0x00, &write_value_0D00)) {
			LOG_ERR("Failed to write 0x0D00 0x02");
		}
		write_value_0D00 = 0x00;
		if (!clk_312_5mhz_read_or_write_reg_value(2, 0, 0x0D, 0x00, &write_value_0D00)) {
			LOG_ERR("Failed to write 0x0D00 0x00");
		}
		// read pwr en again
		if (!plat_read_cpld(VR_EN_PIN_READING_5, &read_pwr_en_value, 1)) {
			LOG_ERR("Failed to read VR_EN_PIN_READING_5 for checking bootstrap flag");
		}
		read_pwr_en_value = read_pwr_en_value & 0x01; //bit0 is PWR_EN
		if (read_pwr_en_value == 1) {
			LOG_ERR("CLK 312.5MHz init status re-init has error: 0x%02x, pwr en: 0x%02x",
				error_flag, read_pwr_en_value);
			error_log_event(CLK_312_5MHZ_REINIT_ERR_CODE, LOG_ASSERT);
		}
	}
}

bool get_error_data(uint16_t error_code, uint8_t *data)
{
	CHECK_NULL_ARG_WITH_RETURN(data, false);
	//  temperature error code
	uint8_t trigger_case = (error_code >> 13) & 0x07;
	uint8_t clk_idx = error_code & 0xF;
	uint8_t lock_status = 0x00;
	uint8_t clk_data_tmp = 0;
	switch (trigger_case) {
	case TEMPERATURE_TRIGGER_CAUSE: {
		uint8_t temperature_sensoor_num = error_code & 0xFF;
		LOG_WRN("trigger_case: 0x%x, temperature_sensoor_num: 0x%x", trigger_case,
			temperature_sensoor_num);
		sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(temperature_sensoor_num);
		data[0] = get_thermal_status_val_for_log(temperature_sensoor_num);
		if (data[0] & TEMP_STATUS_OPEN) {
			if (cfg->type == sensor_dev_tmp431) {
				if (!tmp432_get_temp_open_status(cfg, &data[1])) {
					LOG_ERR("Failed to get tmp432 0x%02x temperature open status",
						temperature_sensoor_num);
					return false;
				}
			} else if (cfg->type == sensor_dev_emc1413) {
				if (!emc1413_get_temp_open_status(cfg, &data[1])) {
					LOG_ERR("Failed to get emc14130x%02x temperature open status",
						temperature_sensoor_num);
					return false;
				}
			} else {
				LOG_ERR("Unsupported sensor type 0x%x for sensor num 0x%02x",
					cfg->type, temperature_sensoor_num);
				return false;
			}
		} else {
			data[1] = get_thermal_limit_status_val_for_log(temperature_sensoor_num);
		}
		// save sensor num to data and keep raw data
		data[2] = temperature_sensoor_num;
		LOG_INF("Temperature status: 0x%x, sensor num: 0x%x", data[0], data[1]);
		return true;
	}
	case ASIC_THERMTRIP_TRIGGER_CAUSE: {
		uint8_t cpld_data[3];
		if (!plat_read_cpld(HBM_CATTRIP_LOG_REG, cpld_data, 3)) {
			LOG_ERR("Failed to get cpld data");
			return false;
		}
		data[0] = cpld_data[0];
		data[1] = cpld_data[2];
		return true;
	}
	case POWER_ON_SEQUENCE_TRIGGER_CAUSE: {
		data[0] = plat_get_power_seq_fail_id();
		uint8_t data_tmp[PWR_SEQ_REG_LEN]; // 0xBE-0xC4
		if (!plat_read_cpld(PWRGD_EVENT_LATCH_1_REG, data_tmp, PWR_SEQ_REG_LEN)) {
			LOG_ERR("Fail read cpld reg 0x%x", PWRGD_EVENT_LATCH_1_REG);
		}
		for (uint8_t i = 0; i < PWR_SEQ_REG_LEN; i++) {
			data[i + 1] = data_tmp[i];
		}
		// if have sensor num, read status word(0x79, 2 bytes) and save to data[7:8]
		uint8_t sensor_num = get_pwrgd_sequence_fail_sensor_num(data[0]);
		uint8_t status_word[2];
		if (sensor_num != NO_SENSOR_NUM) {
			if (!vr_fault_get_error_data(sensor_num, status_word)) {
				LOG_ERR("Failed to get VR status word for sensor_num: 0x%x",
					sensor_num);
			}
			data[7] = status_word[0];
			data[8] = status_word[1];
		}
		return true;
	}
	case ASIC_ERROR_TRIGGER_CAUSE: {
		plat_asic_error_event *asic_event = plat_get_asic_error_event();
		CHECK_NULL_ARG_WITH_RETURN(asic_event, false);
		data[0] = asic_event->event_id_0;
		data[1] = asic_event->event_id_1;
		data[2] = asic_event->chip_id;
		data[3] = asic_event->module_id;
		return true;
	}
	case AC_ON_TRIGGER_CAUSE:
	case DC_ON_TRIGGER_CAUSE: {
		data[0] = gpio_get(RST_IRIS_PWR_ON_PLD_R1_N);
		return true;
	}
	case CPLD_UNEXPECTED_VAL_TRIGGER_CAUSE: {
		uint16_t extend_case = error_code & 0xFF00;
		uint8_t write_data = 0;
		switch (extend_case) {
		case BOOTSTRAP_EVENT_CAUSE:
			for (int i = 0; i < 8; i++) {
				uint8_t bootstrap_err = get_error_bootstrap_index_list(i);
				if (bootstrap_err == STRAP_INDEX_MAX) {
					LOG_WRN("No more valid bootstrap error index, stop at index: %d",
						i);
					break;
				}
				data[i] = bootstrap_err;
			}
			return true;
			break;
		case CLOCK_APLL_UNLOCK_EVENT_CAUSE:
			switch (clk_idx) {
			case CLK_100MHZ_ERR_IDX:
				//write to two-byte mode
				write_data = 0x05;
				if (!plat_i2c_write(I2C_BUS3, 0x9, 0x26, &write_data, 1)) {
					LOG_ERR("Failed to write 100MHz clock SSI 2-Byte address register");
				}
				lock_status = clk_100mhz_get_lock_status();
				data[0] = lock_status;
				//write back to 1-byte mode
				write_data = 0x01;
				if (!plat_i2c_write(I2C_BUS3, 0x9, 0x26, &write_data, 1)) {
					LOG_ERR("Failed to write 100MHz clock SSI 1-Byte address register");
				}
				return true;
				break;
			case CLK_312_5MHZ_ERR_IDX:
				lock_status = clk_312_5mhz_get_lock_status();
				data[0] = lock_status;
				return true;
				break;
			case CLK_BUF0_100M_LOSB_PLD:
			case CLK_BUF1_100M_LOSB_PLD:
			case CLK_BUF2_100M_LOSB_PLD:
				if (!plat_read_cpld(CLK_100MHZ_BUF_LOSS_REG, &clk_data_tmp, 1)) {
					LOG_ERR("Fail read cpld reg 0x%x", CLK_100MHZ_BUF_LOSS_REG);
				}
				data[0] = clk_data_tmp;
				return true;
				break;
			case CLK_312_5MHZ_REINIT_ERR_IDX:
				// save re-init data to data[0-6], total 7 bytes
				memcpy(data, clk_312_5_reinit_event_data, 7);
				return true;
			default:
				break;
			}
			break;
		default:
			break;
		}
	}
	}

	// Extract CPLD offset and bit position from the error code
	uint8_t cpld_offset = error_code & 0xFF;
	uint8_t bit_position = (error_code >> 8) & 0x07;
	LOG_WRN("cpld_offset: 0x%x, bit_position: 0x%x", cpld_offset, bit_position);
	uint8_t asic_temp_data[ASIC_MONITOR_TEMP_REG_LEN] = { 0 };
	if (read_asic_reg(ASIC_MONITOR_TEMP_REG, (uint8_t *)asic_temp_data,
			  ASIC_MONITOR_TEMP_REG_LEN) != 0) {
		LOG_ERR("Can't get max asic temp data from ASIC, reg: 0x%02x",
			ASIC_MONITOR_TEMP_REG);
	}
	// check Asic temp error code
	if (cpld_offset == MFIO_FOR_RAINBOW) {
		uint8_t data_read_back = 0;
		if (!plat_read_cpld(MFIO_FOR_RAINBOW, &data_read_back, 1)) {
			LOG_ERR("Fail read cpld reg 0x%x", MFIO_FOR_RAINBOW);
		}
		switch (bit_position) {
		case HAMSA_MFIO22:
			data[0] = data_read_back;
			data[1] = asic_temp_data[1];
			break;
		case MEDHA0_MFIO24:
			data[0] = data_read_back;
			data[1] = asic_temp_data[2];
			break;
		case MEDHA1_MFIO24:
			data[0] = data_read_back;
			data[1] = asic_temp_data[3];
			break;
		case HAMSA_MFIO23:
		case MEDHA0_MFIO31:
		case MEDHA1_MFIO31:
			data[0] = data_read_back;
			break;
		default:
			LOG_ERR("unsupported Asic temp error code with cpld_offset: 0x%x, bit_position: 0x%x",
				cpld_offset, bit_position);
			return false;
		}
		return true;
	}

	// Initialize sensor number
	uint8_t sensor_num = 0x00;
	uint8_t device_id = 0x00;
	uint8_t smbus_alrt_index = bit_position;

	// Find the device_id associated with the error code
	for (size_t i = 0; i < ARRAY_SIZE(vr_error_callback_info_table); i++) {
		if (vr_error_callback_info_table[i].cpld_offset == cpld_offset) {
			device_id = vr_error_callback_info_table[i]
					    .bit_mapping_vr_sensor_num[bit_position];
			break;
		}
	}

	if (device_id == 0x00) {
		LOG_WRN("No valid device_id for error_code: 0x%x", error_code);
		return false;
	}

	// Find the sensor number associated with the device_id
	for (size_t i = 0; i < ARRAY_SIZE(vr_error_fault_table); i++) {
		if (vr_error_fault_table[i].index == device_id) {
			sensor_num = vr_error_fault_table[i].sensor_num_1;
			break;
		}
	}

	// If no valid sensor number is found, skip further data retrieval
	if (sensor_num == 0x00) {
		LOG_ERR("No valid sensor_num for error_code: 0x%x", error_code);
		return false;
	}

	if (sensor_num == SENSOR_NUMBER_DONT_CARE)
		LOG_WRN("error_code: 0x%x, no need to get sensor_num", error_code);

	if (cpld_offset == VR_SMBUS_ALERT_EVENT_LOG_REG) {
		// smbalrt status some bits will include 2 different VRs(each VR has 2 pages so total 8 Bytes)
		// Handle VR_FAULT_ASSERT errors and retrieve VR-specific data
		if (smbus_alrt_index < ARRAY_SIZE(vr_smbus_alrt_sensor_map_table)) {
			if (!get_multi_vr_status(smbus_alrt_index, data)) {
				LOG_ERR("Failed to retrieve VR error data for smbus alrt index: 0x%x",
					smbus_alrt_index);
				return false;
			}
		} else {
			LOG_ERR("smbus alrt index: 0x%x out of range", smbus_alrt_index);
			return false;
		}
	} else {
		// Handle VR_FAULT_ASSERT errors and retrieve VR-specific data
		if (!vr_fault_get_error_data(sensor_num, data)) {
			LOG_ERR("Failed to retrieve VR fault data for sensor_num: 0x%x",
				sensor_num);
			return false;
		}
	}

	return true;
}

// Handle error log events and record them if necessary
void error_log_event(uint16_t error_code, bool log_status)
{
	bool log_todo = false;
	static uint64_t hamsa_remote_err_last_time_stamp = 0;
	static uint64_t medha0_remote_err_last_time_stamp = 0;
	static uint64_t medha1_remote_err_last_time_stamp = 0;
	// Check if the error_code is already logged
	for (uint8_t i = 1; i < ARRAY_SIZE(err_code_caches); i++) {
		if (err_code_caches[i] == error_code) {
			if (log_status == LOG_ASSERT) {
				// check if is ASIC remote temp error
				if (error_code == HAMSA_MFIO22_ERROR_CODE) {
					hamsa_remote_err_last_time_stamp = k_uptime_get();
				} else if (error_code == MEDHA0_MFIO24_ERROR_CODE) {
					medha0_remote_err_last_time_stamp = k_uptime_get();
				} else if (error_code == MEDHA1_MFIO24_ERROR_CODE) {
					medha1_remote_err_last_time_stamp = k_uptime_get();
				} else {
					//other case
					log_todo = false; // Duplicate error, no need to log again
					return;
				}
			} else if (log_status == LOG_DEASSERT) {
				log_todo = true; // The error needs to be cleared
				err_code_caches[i] = 0; // Remove the error code from the cache
				LOG_INF("Duplicate error_code(log deassert): 0x%x, log_status: %d",
					error_code, log_status);
				return;
			}
		}
	}
	// check asic remote temp error time
	if (error_code == HAMSA_MFIO22_ERROR_CODE) {
		uint64_t current_time_get = k_uptime_get();
		//overflow case
		if (current_time_get < hamsa_remote_err_last_time_stamp) {
			// assert log
			log_todo = false;
			hamsa_remote_err_last_time_stamp = current_time_get;
		}
		// 2 same error need diff 10s
		if ((current_time_get - hamsa_remote_err_last_time_stamp) > 10000) {
			// deassert log
			log_todo = true;
			hamsa_remote_err_last_time_stamp = current_time_get;
		} else {
			LOG_INF("same asic remote temp error within 10s, current_time_get: %lld, hamsa_remote_err_last_time_stamp: %lld",
				current_time_get, hamsa_remote_err_last_time_stamp);
			return;
		}
	} else if (error_code == MEDHA0_MFIO24_ERROR_CODE) {
		uint64_t current_time_get = k_uptime_get();
		//overflow case
		if (current_time_get < medha0_remote_err_last_time_stamp) {
			// assert log
			log_todo = false;
			medha0_remote_err_last_time_stamp = current_time_get;
		}
		// 2 same error need diff 10s
		if ((current_time_get - medha0_remote_err_last_time_stamp) > 10000) {
			// deassert log
			log_todo = true;
			medha0_remote_err_last_time_stamp = current_time_get;
		} else {
			LOG_INF("same asic remote temp error within 10s, current_time_get: %lld, medha0_remote_err_last_time_stamp: %lld",
				current_time_get, medha0_remote_err_last_time_stamp);
			return;
		}
	} else if (error_code == MEDHA1_MFIO24_ERROR_CODE) {
		uint64_t current_time_get = k_uptime_get();
		//overflow case
		if (current_time_get < medha1_remote_err_last_time_stamp) {
			// assert log
			log_todo = false;
			medha1_remote_err_last_time_stamp = current_time_get;
		}
		// 2 same error need diff 10s
		if ((current_time_get - medha1_remote_err_last_time_stamp) > 10000) {
			// deassert log
			log_todo = true;
			medha1_remote_err_last_time_stamp = current_time_get;
		} else {
			LOG_INF("same asic remote temp error within 10s, current_time_get: %lld, medha1_remote_err_last_time_stamp: %lld",
				current_time_get, medha1_remote_err_last_time_stamp);
			return;
		}
	}

	// If the error_code is new and it's a LOG_ASSERT, add it to the cache
	if (!log_todo && (log_status == LOG_ASSERT)) {
		for (uint8_t i = 1; i < ARRAY_SIZE(err_code_caches); i++) {
			if (err_code_caches[i] == 0) {
				err_code_caches[i] =
					error_code; // Add the new error code to the cache
				log_todo = true;
				break;
			}
		}
	}

	// If no action is needed, exit the function
	if (!log_todo) {
		LOG_INF("Duplicate or no log needed for error_code: 0x%x", error_code);
		return;
	}

	uint16_t fru_count = next_log_position;

	// Update the log entry's index
	err_log_data[fru_count].index = next_index;
	next_index = (next_index % LOG_MAX_INDEX) + 1;

	// Update log error code and timestamp
	err_log_data[fru_count].err_code = error_code;
	err_log_data[fru_count].sys_time = k_uptime_get();

	if (!get_error_data(error_code, err_log_data[fru_count].error_data)) {
		// Clear error data if no valid data is found
		memset(err_log_data[fru_count].error_data, 0,
		       sizeof(err_log_data[fru_count].error_data));
	}
	// CLK bmc event will send if is the first time to assert
	uint8_t bmc_err_type = 0;
	const uint8_t *send_err_data = err_log_data[fru_count].error_data;
	switch (error_code) {
	case CLK_100MHZ_ERR_CODE:
		bmc_err_type = CLOCK_APLL_UNLOCK_EVENT;
		break;
	case CLK_312_5MHZ_ERR_CODE:
		bmc_err_type = CLK_312_5M_APLL_UNLOCK_EVENT;
		break;
	case CLK_BUF0_100M_LOSB_PLD_ERR_CODE:
		bmc_err_type = CLK_BUF0_100M_LOSB_PLD_EVENT;
		break;
	case CLK_BUF1_100M_LOSB_PLD_ERR_CODE:
		bmc_err_type = CLK_BUF1_100M_LOSB_PLD_EVENT;
		break;
	case CLK_BUF2_100M_LOSB_PLD_ERR_CODE:
		bmc_err_type = CLK_BUF2_100M_LOSB_PLD_EVENT;
		break;
	default:
		// other error code, no need to send bmc event
		bmc_err_type = 0;
	}
	if (bmc_err_type != 0) {
		// send bmc event for clock error
		packaged_bmc_log(ASIC_MODULE_ERROR, bmc_err_type, send_err_data[0], 0);
	}

	if (!plat_read_cpld(CPLD_REGISTER_1ST_PART_START_OFFSET, err_log_data[fru_count].cpld_dump,
			    CPLD_REGISTER_1ST_PART_NUM)) {
		LOG_ERR("Failed to dump 1st part CPLD data");
	}

	//dump err_log_data for debug
	LOG_HEXDUMP_DBG(&err_log_data[fru_count], sizeof(plat_err_log_mapping), "err_log_data");

	// 1 base fru_count, write_address is 0 base
	uint16_t write_address = FRU_LOG_START + (fru_count - 1) * sizeof(plat_err_log_mapping);

	// Write log to EEPROM with error handling
	if (!plat_eeprom_write(write_address, (uint8_t *)&err_log_data[fru_count],
			       sizeof(plat_err_log_mapping))) {
		LOG_ERR("Write Log failed with Error code: %02x", error_code);
	}

	// Update the next log position
	next_log_position = (fru_count % LOG_MAX_NUM) + 1;
	if (next_log_position == LOG_MAX_NUM)
		next_log_position = 1;
	log_num++;

	if (log_num > LOG_MAX_NUM) {
		log_num = LOG_MAX_NUM;
	}
}

void reset_error_log_event(uint8_t err_type)
{
	// Remove and DEASSERT error logs starting with the err_type
	for (uint8_t i = 1; i < ARRAY_SIZE(err_code_caches); i++) {
		uint16_t error_code = err_code_caches[i];
		uint8_t code_type = error_code >> ERROR_CODE_TYPE_SHIFT;
		if (code_type == err_type) {
			// LOG_DBG("DEASSERT");
			error_log_event(error_code, LOG_DEASSERT);
			err_code_caches[i] = 0;
		}
	}
}

uint8_t plat_log_get_num(void)
{
	return log_num;
}

void find_last_log_position()
{
	uint16_t max_index = 0; // Highest valid index found
	uint16_t last_position = 0; // Position of the highest valid index
	bool all_empty = true; // Flag to detect if all entries are empty
	plat_err_log_mapping log_entry;

	for (uint16_t i = 0; i < LOG_MAX_NUM; i++) {
		uint16_t eeprom_address = FRU_LOG_START + i * sizeof(plat_err_log_mapping);

		if (!plat_eeprom_read(eeprom_address, (uint8_t *)&log_entry,
				      sizeof(plat_err_log_mapping))) {
			LOG_ERR("Failed to read log at position %d (address: 0x%X)", i,
				eeprom_address);
			continue;
		}

		// Check if the entry is valid
		if (log_entry.index != 0xFFFF && log_entry.index <= LOG_MAX_INDEX) {
			all_empty = false; // At least one entry is valid
			log_num++;
			if (log_entry.index > max_index) {
				max_index = log_entry.index; // Update max index
				last_position = i + 1; // Update last position, 1 base
			}
		}
	}

	// All entries are empty
	if (all_empty) {
		LOG_INF("All entries are empty. Initializing next_log_position and next_index to 1.");
		next_log_position = 1;
		next_index = 1;
		return;
	}

	next_log_position = (last_position % LOG_MAX_NUM) + 1;
	if (next_log_position == LOG_MAX_NUM)
		next_log_position = 1;
	next_index = (max_index % LOG_MAX_INDEX) + 1;
	LOG_INF("Next log position: %d, next index: %d", next_log_position, next_index);
}

// Load logs from EEPROM into memory during initialization
void init_load_eeprom_log(void)
{
	memset(err_log_data, 0xFF, sizeof(err_log_data));
	uint16_t log_len = sizeof(plat_err_log_mapping);
	for (uint8_t i = 0; i < LOG_MAX_NUM; i++) {
		if (!plat_eeprom_read(FRU_LOG_START + i * log_len, (uint8_t *)&err_log_data[i],
				      log_len)) {
			LOG_ERR("READ Event %d failed from EEPROM", i + 1);
		}
	}

	// Determine the next log position
	find_last_log_position();
}

bool check_temp_status_bit(uint8_t bit_num)
{
	const vr_smbus_alrt_sensor_map *entry;
	uint16_t status_word;
	uint8_t vr_sensor_num_list[4];

	if (bit_num >= ARRAY_SIZE(vr_smbus_alrt_sensor_map_table)) {
		LOG_ERR("Invalid SMBus alert bit number %u", bit_num);
		return false;
	}

	entry = &vr_smbus_alrt_sensor_map_table[bit_num];

	vr_sensor_num_list[0] = entry->vr_rail_1_page_0;
	vr_sensor_num_list[1] = entry->vr_rail_1_page_1;
	vr_sensor_num_list[2] = entry->vr_rail_2_page_0;
	vr_sensor_num_list[3] = entry->vr_rail_2_page_1;

	for (int i = 0; i < 4; i++) {
		if (!plat_get_vr_status(vr_sensor_num_list[i], VR_STAUS_E_STATUS_WORD,
					&status_word)) {
			LOG_ERR("SMBus alert: Failed to get VR[%d] status word",
				vr_sensor_num_list[i]);
		}

		// check bit-2 is 1 or not
		if ((status_word >> 2) & 0x01)
			return false;
	}

	return true;
}

void packaged_bmc_log(uint8_t event_type, uint8_t event_data_1, uint8_t event_data_2,
		      uint8_t event_data_3)
{
	struct pldm_addsel_data to_bmc_sel_msg = { 0 };
	to_bmc_sel_msg.assert_type = LOG_ASSERT;
	to_bmc_sel_msg.event_type = event_type;
	to_bmc_sel_msg.event_data_1 = event_data_1;
	to_bmc_sel_msg.event_data_2 = event_data_2;
	to_bmc_sel_msg.event_data_3 = event_data_3;
	if (send_event_log_to_bmc(to_bmc_sel_msg) != PLDM_SUCCESS) {
		LOG_ERR("Failed to send msg to bmc, event_type: 0x%x, event data: 0x%x 0x%x 0x%x\n",
			to_bmc_sel_msg.event_type, to_bmc_sel_msg.event_data_1,
			to_bmc_sel_msg.event_data_2, to_bmc_sel_msg.event_data_3);
	}
}
