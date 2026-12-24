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
#include "plat_i2c.h"
#include "plat_log.h"
#include "plat_cpld.h"
#include "plat_hook.h"
#include "plat_class.h"
#include "plat_pldm_sensor.h"
#include "tmp431.h"
#include "emc1413.h"
#include "plat_event.h"
#include "plat_gpio.h"
#include "shell_plat_power_sequence.h"
#include "plat_thermal.h"
#include "pmbus.h"
#include "plat_led.h"
#include "plat_clock.h"
#include "pldm_oem.h"
#include "arke_smbus.h"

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

typedef struct _vr_ubc_device_table_ {
	uint8_t index;
	uint8_t sensor_num_1;
	uint8_t sensor_num_2;
} vr_ubc_device_table;

typedef struct vr_smbus_alrt_sensor_map {
	uint8_t bit_number;
	uint8_t vr_cnt;
	uint8_t vr_rail_1_page_0;
	uint8_t vr_rail_1_page_1;
	uint8_t vr_rail_2_page_0;
	uint8_t vr_rail_2_page_1;
} vr_smbus_alrt_sensor_map;

vr_smbus_alrt_sensor_map vr_smbus_alrt_sensor_map_table[] = {
	{ 0, 4, VR_RAIL_E_ASIC_P0V9_VDDQ_HBM0246, VR_RAIL_E_ASIC_P1V2_HAMSA_VDDHRXTX_PCIE,
	  VR_RAIL_E_ASIC_P0V9_VDDQ_HBM1357, VR_RAIL_E_ASIC_P0V85_HAMSA_VDD },
	{ 1, 2, VR_RAIL_E_ASIC_P0V75_MAX_N_VDD, VR_RAIL_E_ASIC_P0V8_HAMSA_AVDD_PCIE },
	{ 2, 4, VR_RAIL_E_ASIC_P1V05_VDDC_HBM0246, VR_RAIL_E_ASIC_P1V8_VPP_HBM0246,
	  VR_RAIL_E_ASIC_P0V4_VDDQL_HBM0246, VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM0246 },
	{ 3, 4, VR_RAIL_E_ASIC_P0V75_MAX_M_VDD, VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM1357,
	  VR_RAIL_E_ASIC_P1V05_VDDC_HBM1357, VR_RAIL_E_ASIC_P1V8_VPP_HBM1357 },
	{ 4, 4, VR_RAIL_E_ASIC_P0V9_OWL_W_TRVDD, VR_RAIL_E_ASIC_P0V75_OWL_W_TRVDD,
	  VR_RAIL_E_ASIC_P0V75_OWL_W_VDD, VR_RAIL_E_ASIC_P0V75_MAX_S_VDD },
	{ 5, 4, VR_RAIL_E_ASIC_P0V9_OWL_E_TRVDD, VR_RAIL_E_ASIC_P0V75_OWL_E_TRVDD,
	  VR_RAIL_E_ASIC_P0V75_OWL_E_VDD, VR_RAIL_E_ASIC_P0V4_VDDQL_HBM1357 },
	{ 6, 1, VR_RAIL_E_ASIC_P0V75_NUWA1_VDD },
	{ 7, 1, VR_RAIL_E_ASIC_P0V75_NUWA0_VDD },
};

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
	{ PWRGD_NUWA1_VDD_FAULT, SENSOR_NUM_ASIC_P0V75_NUWA1_VDD_TEMP_C },
	{ PWRGD_NUWA0_VDD_FAULT, SENSOR_NUM_ASIC_P0V75_NUWA0_VDD_TEMP_C },
	{ PWRGD_OWL_E_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V75_OWL_E_VDD_TEMP_C },
	{ PWRGD_OWL_W_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V75_OWL_W_VDD_TEMP_C },
	{ PWRGD_HAMSA_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V85_HAMSA_VDD_TEMP_C },
	{ PWRGD_MAX_S_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V75_MAX_S_VDD_TEMP_C },
	{ PWRGD_MAX_M_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V75_MAX_M_VDD_TEMP_C },
	{ PWRGD_MAX_N_VDD_R_FAULT, SENSOR_NUM_ASIC_P0V75_MAX_N_VDD_TEMP_C },
	//pwr fault reg 3
	{ PWRGD_VDDQL_HBM0_HBM2_HBM4_HBM6_R_FAULT, SENSOR_NUM_ASIC_P0V4_VDDQL_HBM0246_TEMP_C },
	{ PWRGD_VDDQC_HBM0_HBM2_HBM4_HBM6_R_FAULT, SENSOR_NUM_ASIC_P1V05_VDDC_HBM0246_TEMP_C },
	{ PWRGD_VPP_HBM0_HBM2_HBM4_HBM6_R_FAULT, SENSOR_NUM_ASIC_P1V8_VPP_HBM0246_TEMP_C },
	{ PWRGD_VDDPHY_HBM0_HBM2_HBM4_HBM6_R_FAULT, SENSOR_NUM_ASIC_P0V75_VDDPHY_HBM0246_TEMP_C },
	{ PWRGD_VDDQL_HBM1_HBM3_HBM5_HBM7_R_FAULT, SENSOR_NUM_ASIC_P0V4_VDDQL_HBM1357_TEMP_C },
	{ PWRGD_VDDQC_HBM1_HBM3_HBM5_HBM7_R_FAULT, SENSOR_NUM_ASIC_P1V05_VDDC_HBM1357_TEMP_C },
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
	// cpld_offset, bit_mapping_vr_sensor_num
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
		  PWRGD_NUWA0_VDD_FAULT, // bit6
		  PWRGD_NUWA1_VDD_FAULT // bit7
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
		  PWRGD_PLL_VDDA15_HBM4_HBM6_FAULT, // bit5
		  PWRGD_PLL_VDDA15_HBM1_HBM3_FAULT, // bit6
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
	  { VR_ERR_DEVICE_DONT_CARE, VR_ERR_DEVICE_DONT_CARE, VR_ERR_DEVICE_DONT_CARE,
	    VR_ERR_DEVICE_DONT_CARE, VR_ERR_DEVICE_DONT_CARE, VR_ERR_DEVICE_DONT_CARE,
	    VR_ERR_DEVICE_DONT_CARE, VR_ERR_DEVICE_DONT_CARE } },
};

void plat_log_read(uint8_t *log_data, uint8_t cmd_size, uint16_t order)
{
	CHECK_NULL_ARG(log_data);

	// Calculate the target log position based on next_log_position
	uint16_t zero_base_log_position =
		((next_log_position - 1) + LOG_MAX_NUM - order) % LOG_MAX_NUM;

	uint16_t eeprom_address =
		FRU_LOG_START + zero_base_log_position * sizeof(plat_err_log_mapping);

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

void set_vr_hot_alert(void)
{
	uint8_t vr_hot_switch = 0;

	if (!plat_read_cpld(ASIC_VR_HOT_SWITCH, &vr_hot_switch, 1)) {
		LOG_ERR("Failed to read ASIC_VR_HOT_SWITCH");
		return;
	}

	vr_hot_switch |= BIT(0);

	if (!plat_write_cpld(ASIC_VR_HOT_SWITCH, &vr_hot_switch)) {
		LOG_ERR("Failed to write ASIC_VR_HOT_SWITCH");
		return;
	}

	LOG_WRN("STATUS WORD bit-2(over-temperature) is 1, write CPLD ASIC_VR_HOT_SWITCH bit-0 to 1");
	set_led_flag(true);

	return;
}

bool get_multi_vr_status(uint8_t alrt_index, uint8_t *data)
{
	const vr_smbus_alrt_sensor_map *entry;
	uint16_t status_word;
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
		if (!plat_get_vr_status(vr_list[i], VR_STAUS_E_STATUS_WORD, &status_word)) {
			LOG_ERR("SMBus alert: Failed to get VR[%d] status word", vr_list[i]);
			return false;
		}
		LOG_INF("VR[%d] status word: 0x%04x", vr_list[i], status_word);
		// Write each uint16_t value into the output buffer (little-endian)

		/* Temperature bit from status word */
		if ((status_word >> 2) & 0x01) {
			set_vr_hot_alert();
		}

		data[(i * SMBUS_ALRT_ENTRY_SIZE)] = vr_list[i];
		data[(i * SMBUS_ALRT_ENTRY_SIZE) + 1] = (uint8_t)(status_word & 0xFF);
		data[(i * SMBUS_ALRT_ENTRY_SIZE) + 2] = (uint8_t)((status_word >> 8) & 0xFF);
	}

	return true;
}

static bool get_vr_ot_warning_sensor_num_by_index(uint8_t rail_index, uint8_t *sensor_num)
{
	CHECK_NULL_ARG_WITH_RETURN(sensor_num, false);

	if (rail_index >= vr_temp_monitor_sensors_count)
		return false;

	const sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(vr_temp_monitor_sensors[rail_index]);
	if (cfg == NULL)
		return false;

	*sensor_num = cfg->num;
	return true;
}

bool check_is_extend_error_code(uint16_t error_code)
{
	if (error_code >= ERROR_TRIGGER_CAUSE_EXTEND_START &&
	    error_code <= ERROR_TRIGGER_CAUSE_EXTEND_END) {
		return true;
	}
	return false;
}

bool plat_get_extend_error_data(uint16_t error_code, uint8_t *data)
{
	CHECK_NULL_ARG_WITH_RETURN(data, false);

	switch (error_code & 0xFF00) {
	case CLOCK_APLL_UNLOCK_EVENT_CAUSE: {
		if (!clock_get_error_data(error_code, data)) {
			LOG_ERR("Failed to get clock APLL unlock error data");
			return false;
		}
		return true;
	}
	case VR_OT_WARNING_EVENT_CAUSE: {
		uint8_t rail_index = error_code & 0xFF;
		uint8_t sensor_num = 0;
		uint8_t reg_val = 0;

		if (!get_vr_ot_warning_sensor_num_by_index(rail_index, &sensor_num)) {
			LOG_ERR("Failed to map VR OT warning rail index: 0x%02x", rail_index);
			return false;
		}

		if (!get_raw_data_from_sensor_id(sensor_num, OT_WARNING_REG, &reg_val, 1)) {
			LOG_ERR("Failed to read OT warning register for sensor: 0x%02x",
				sensor_num);
			return false;
		}

		data[0] = reg_val;
		data[1] = sensor_num;
		return true;
	}
	default:
		LOG_ERR("Unsupported extended error code: 0x%04x", error_code);
		return false;
	}
}

bool get_error_data(uint16_t error_code, uint8_t *data)
{
	CHECK_NULL_ARG_WITH_RETURN(data, false);

	/* check if error code is in extended range */
	if (check_is_extend_error_code(error_code)) {
		return plat_get_extend_error_data(error_code, data);
	}
	uint8_t trigger_case = (error_code >> 13) & 0x07;

	switch (trigger_case) {
	case TEMPERATURE_TRIGGER_CAUSE: {
		uint8_t temperature_sensor_num = error_code & 0xFF;
		LOG_WRN("trigger_case: 0x%x, temperature_sensor_num: 0x%x", trigger_case,
			temperature_sensor_num);
		sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(temperature_sensor_num);
		data[0] = get_thermal_status_val_for_log(temperature_sensor_num);
		if (data[0] & TEMP_STATUS_OPEN) {
			if (cfg->type == sensor_dev_tmp431) {
				if (!tmp432_get_temp_open_status(cfg, &data[1])) {
					LOG_ERR("Failed to get tmp432 0x%02x temperature open status",
						temperature_sensor_num);
					return false;
				}
			} else if (cfg->type == sensor_dev_emc1413) {
				if (!emc1413_get_temp_open_status(cfg, &data[1])) {
					LOG_ERR("Failed to get emc14130x%02x temperature open status",
						temperature_sensor_num);
					return false;
				}
			} else {
				LOG_ERR("Unsupported sensor type 0x%x for sensor num 0x%02x",
					cfg->type, temperature_sensor_num);
				return false;
			}
		} else {
			data[1] = get_thermal_limit_status_val_for_log(temperature_sensor_num);
		}
		// save sensor num to data and keep raw data
		data[2] = temperature_sensor_num;
		LOG_INF("Temperature status: 0x%x, sensor num: 0x%x", data[0], data[1]);
		return true;
	}
	case ASIC_THERMTRIP_TRIGGER_CAUSE: {
		uint8_t cpld_data[3];
		if (!plat_read_cpld(ASIC_CATTRIP_LOG_REG, cpld_data, 3)) {
			LOG_ERR("Failed to get cpld data");
			return false;
		}
		// cpld reg 0x27
		data[0] = cpld_data[0];
		// cpld reg 0x29
		data[1] = cpld_data[2];
		return true;
	}
	case POWER_ON_SEQUENCE_TRIGGER_CAUSE: {
		data[0] = plat_get_power_seq_fail_id();
		uint8_t data_num = 1;
		for (uint8_t i = PWRGD_EVENT_LATCH_1_REG; i <= PWRGD_EVENT_LATCH_6_REG; i++) {
			if (!plat_read_cpld(i, &data[data_num], 1)) {
				LOG_ERR("Fail read cpld reg 0x%x", i);
				return false;
			}
			data_num++;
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
		data[0] = gpio_get(RST_ARKE_PWR_ON_PLD_R1_N);
		return true;
	}
	}
	// Extract CPLD offset and bit position from the error code
	uint8_t cpld_offset = error_code & 0xFF;
	uint8_t bit_position = (error_code >> 8) & 0x07;
	// LOG_DBG("cpld_offset: 0x%x, bit_position: 0x%x", cpld_offset, bit_position);

	// check Asic temp error code
	if (cpld_offset == MFIO_FOR_ELECTRA) {
		uint8_t data_read_back = 0;
		if (!plat_read_cpld(MFIO_FOR_ELECTRA, &data_read_back, 1)) {
			LOG_ERR("Fail read cpld reg 0x%x", MFIO_FOR_ELECTRA);
		}
		uint8_t asic_temp_data[ASIC_MONITOR_TEMP_REG_LEN] = { 0 };
		if (read_asic_reg(ASIC_MONITOR_TEMP_REG, (uint8_t *)asic_temp_data,
				  ASIC_MONITOR_TEMP_REG_LEN) != 0) {
			LOG_ERR("Can't get max asic temp data from ASIC, reg: 0x%02x",
				ASIC_MONITOR_TEMP_REG);
		}
		switch (bit_position) {
		case HAMSA_MFIO22:
			data[0] = data_read_back;
			data[1] = asic_temp_data[1];
			break;
		case NUWA0_MFIO24:
			data[0] = data_read_back;
			data[1] = asic_temp_data[2];
			break;
		case NUWA1_MFIO28:
			data[0] = data_read_back;
			data[1] = asic_temp_data[3];
			break;
		case HAMSA_MFIO23:
		case NUWA0_MFIO31:
		case NUWA1_MFIO30:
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
		return false;
	}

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
	static uint64_t nuwa0_remote_err_last_time_stamp = 0;
	static uint64_t nuwa1_remote_err_last_time_stamp = 0;

	// Check if the error_code is already logged
	for (uint8_t i = 1; i < ARRAY_SIZE(err_code_caches); i++) {
		if (err_code_caches[i] == error_code) {
			if (log_status == LOG_ASSERT) {
				// check if is ASIC remote temp error
				if (error_code == HAMSA_MFIO22_ERROR_CODE) {
					hamsa_remote_err_last_time_stamp = k_uptime_get();
				} else if (error_code == NUWA0_MFIO24_ERROR_CODE) {
					nuwa0_remote_err_last_time_stamp = k_uptime_get();
				} else if (error_code == NUWA1_MFIO28_ERROR_CODE) {
					nuwa1_remote_err_last_time_stamp = k_uptime_get();
				} else {
					log_todo = false; // Duplicate error, no need to log again
					LOG_INF("Duplicate error_code: 0x%x, log_status: %d",
						error_code, log_status);
					return;
				}
			} else if (log_status == LOG_DEASSERT) {
				log_todo = true; // The error needs to be cleared
				err_code_caches[i] = 0; // Remove the error code from the cache
				LOG_INF("Deassert error_code: 0x%x, log_status: %d", error_code,
					log_status);
				return;
			}
		}
	}

	// check asic remote temp error time
	if (error_code == HAMSA_MFIO22_ERROR_CODE) {
		uint64_t current_time_get = k_uptime_get();
		//overflow case
		if (current_time_get < hamsa_remote_err_last_time_stamp) {
			log_todo = false;
			hamsa_remote_err_last_time_stamp = current_time_get;
		}
		// 2 same error need diff 10s
		if ((current_time_get - hamsa_remote_err_last_time_stamp) > 10000) {
			log_todo = true;
			hamsa_remote_err_last_time_stamp = current_time_get;
		} else {
			LOG_INF("same asic remote temp error within 10s, current_time_get: %lld, hamsa_remote_err_last_time_stamp: %lld",
				current_time_get, hamsa_remote_err_last_time_stamp);
			return;
		}
	} else if (error_code == NUWA0_MFIO24_ERROR_CODE) {
		uint64_t current_time_get = k_uptime_get();
		if (current_time_get < nuwa0_remote_err_last_time_stamp) {
			log_todo = false;
			nuwa0_remote_err_last_time_stamp = current_time_get;
		}
		if ((current_time_get - nuwa0_remote_err_last_time_stamp) > 10000) {
			log_todo = true;
			nuwa0_remote_err_last_time_stamp = current_time_get;
		} else {
			LOG_INF("same asic remote temp error within 10s, current_time_get: %lld, nuwa0_remote_err_last_time_stamp: %lld",
				current_time_get, nuwa0_remote_err_last_time_stamp);
			return;
		}
	} else if (error_code == NUWA1_MFIO28_ERROR_CODE) {
		uint64_t current_time_get = k_uptime_get();
		if (current_time_get < nuwa1_remote_err_last_time_stamp) {
			log_todo = false;
			nuwa1_remote_err_last_time_stamp = current_time_get;
		}
		if ((current_time_get - nuwa1_remote_err_last_time_stamp) > 10000) {
			log_todo = true;
			nuwa1_remote_err_last_time_stamp = current_time_get;
		} else {
			LOG_INF("same asic remote temp error within 10s, current_time_get: %lld, nuwa1_remote_err_last_time_stamp: %lld",
				current_time_get, nuwa1_remote_err_last_time_stamp);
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

	// Update the log entry's index(1-base)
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
	} else {
		k_msleep(EEPROM_MAX_WRITE_TIME); // wait 5ms to write EEPROM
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
void check_rns_vr_cml_status(void)
{
	if (get_vr_module() != VR_MODULE_RNS)
		return;

	k_msleep(2000);

	for (uint8_t rail = 0; rail < VR_RAIL_E_P3V3_OSFP_VOLT_V; rail++) {
		uint16_t cml_status = 0;
		uint16_t status_word = 0;

		if (!plat_get_vr_status(rail, VR_STAUS_E_STATUS_CML, &cml_status)) {
			LOG_ERR("Failed to get VR[%d] CML status(0x7E)", rail);
			continue;
		}

		/* STATUS_CML is clear, nothing to do. */
		if (cml_status == 0)
			continue;

		LOG_WRN("VR[%d] CML status(0x7E) asserted: 0x%02x", rail, cml_status);

		if (!plat_get_vr_status(rail, VR_STAUS_E_STATUS_WORD, &status_word)) {
			LOG_ERR("Failed to get VR[%d] status word(0x79)", rail);
			continue;
		}

		/* Ignore bits 6, 7, 9, 10, and 11. Clear only a standalone CML fault. */
		if ((status_word & 0xF13F) != 0x0002)
			continue;

		if (!plat_clear_vr_status(rail)) {
			LOG_ERR("Failed to clear VR[%d] status", rail);
			continue;
		}

		uint16_t cml_status_after_clear = 0;
		if (!plat_get_vr_status(rail, VR_STAUS_E_STATUS_CML, &cml_status_after_clear)) {
			LOG_ERR("Failed to read back VR[%d] CML status(0x7E) after clear", rail);
			continue;
		}

		if (cml_status_after_clear != 0) {
			LOG_WRN("VR[%d] CML status(0x7E) still asserted after clear: 0x%02x", rail,
				cml_status_after_clear);
		} else {
			LOG_INF("VR[%d] CML status(0x7E) cleared successfully", rail);
		}
	}
}
