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
#include <string.h>
#include "libutil.h"
#include <logging/log.h>
#include "plat_hook.h"
#include "pmbus.h"
#include "plat_gpio.h"
#include "plat_pldm_sensor.h"
#include "mp2971.h"
#include "plat_user_setting.h"
#include "plat_fru.h"
#include "plat_class.h"
#include "plat_i2c_target.h"
#include "shell_plat_average_power.h"
#include "plat_ioexp.h"
#include "tmp431.h"
#include "emc1413.h"
#include "plat_util.h"
#include "iris_smbus.h"

LOG_MODULE_REGISTER(plat_hook);

static struct k_mutex vr_mutex[VR_INDEX_MAX];

vr_pre_proc_arg vr_pre_read_args[] = {
	{ .mutex = vr_mutex + 0, .vr_page = 0x0 },  { .mutex = vr_mutex + 0, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 1, .vr_page = 0x0 },  { .mutex = vr_mutex + 1, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 2, .vr_page = 0x0 },  { .mutex = vr_mutex + 2, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 3, .vr_page = 0x0 },  { .mutex = vr_mutex + 3, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 4, .vr_page = 0x0 },  { .mutex = vr_mutex + 4, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 5, .vr_page = 0x0 },  { .mutex = vr_mutex + 5, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 6, .vr_page = 0x0 },  { .mutex = vr_mutex + 6, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 7, .vr_page = 0x0 },  { .mutex = vr_mutex + 7, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 8, .vr_page = 0x0 },  { .mutex = vr_mutex + 8, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 9, .vr_page = 0x0 },  { .mutex = vr_mutex + 9, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 10, .vr_page = 0x0 }, { .mutex = vr_mutex + 10, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 11, .vr_page = 0x0 }, { .mutex = vr_mutex + 11, .vr_page = 0x1 },
	{ .mutex = vr_mutex + 12, .vr_page = 0x0 }, { .mutex = vr_mutex + 12, .vr_page = 0x1 },
};

mp2971_init_arg mp2971_init_args[] = {
	[0] = { .vout_scale_enable = true },
};

mpc12109_init_arg mpc12109_init_args[] = {
	[0] = { .iout_lsb = 0.5, .pout_lsb = 2 },
};
bool post_sensor_reading_hook_func(uint8_t sensor_number)
{
	update_sensor_reading_by_sensor_number(sensor_number);
	return true;
}

void *vr_mutex_get(enum VR_INDEX_E vr_index)
{
	if (vr_index >= VR_INDEX_MAX) {
		LOG_ERR("vr_mutex_get, invalid vr_index %d", vr_index);
		return NULL;
	}

	return vr_mutex + vr_index;
}

bool pre_vr_read(sensor_cfg *cfg, void *args)
{
	CHECK_NULL_ARG_WITH_RETURN(cfg, false);
	CHECK_NULL_ARG_WITH_RETURN(args, false);

	vr_pre_proc_arg *pre_proc_args = (vr_pre_proc_arg *)args;
	uint8_t retry = 5;
	I2C_MSG msg;

	/* mutex lock */
	if (pre_proc_args->mutex) {
		if (k_mutex_lock(pre_proc_args->mutex, K_MSEC(VR_MUTEX_LOCK_TIMEOUT_MS))) {
			LOG_ERR("0x%02x pre_vr_read, mutex lock fail", cfg->num);
			return false;
		}
	}

	/* set page */
	msg.bus = cfg->port;
	msg.target_addr = cfg->target_addr;
	msg.tx_len = 2;
	msg.data[0] = 0x00;
	msg.data[1] = pre_proc_args->vr_page;
	if (i2c_master_write(&msg, retry)) {
		k_mutex_unlock(pre_proc_args->mutex);
		LOG_ERR("0x%02x pre_vr_read, set page fail", cfg->num);
		return false;
	}
	return true;
}

bool post_common_sensor_read(sensor_cfg *cfg, void *args, int *const reading)
{
	CHECK_NULL_ARG_WITH_RETURN(cfg, false);
	ARG_UNUSED(args);

	uint8_t sensor_number = cfg->num;
	return post_sensor_reading_hook_func(sensor_number);
}

uint8_t emc1413_cache_status_0 = 0;
uint8_t emc1413_cache_status_1 = 0;
uint8_t emc1413_cache_status_2 = 0;
uint8_t emc1413_cache_status_3 = 0;

bool emc1413_check_open_status(sensor_cfg *cfg, uint8_t status)
{
	uint8_t bit = (cfg->offset == EMC1413_REMOTE_TEMPERATRUE_1) ? BIT(1) :
		      (cfg->offset == EMC1413_REMOTE_TEMPERATRUE_2) ? BIT(2) :
								      0;
	// only check BIT(1), BIT(2)
	if (status & bit) {
		cfg->cache_status = SENSOR_OPEN_CIRCUIT;
		return false;
	}
	return true;
}

bool post_tmp432_read(sensor_cfg *cfg, void *args, int *reading)
{
	CHECK_NULL_ARG_WITH_RETURN(cfg, false);
	ARG_UNUSED(args);
	ARG_UNUSED(reading);
	uint8_t bit = 0;

	if (cfg->type == sensor_dev_tmp431) {
		uint8_t status = 0;
		if (tmp432_get_temp_open_status(cfg, &status)) {
			bit = (cfg->offset == TMP432_REMOTE_TEMPERATRUE_1) ? BIT(1) :
			      (cfg->offset == TMP432_REMOTE_TEMPERATRUE_2) ? BIT(2) :
									     0;
			// only check BIT(1), BIT(2)
			if (status & bit) {
				cfg->cache_status = SENSOR_OPEN_CIRCUIT;
				return false;
			}
		}
	}

	if (cfg->type == sensor_dev_emc1413) {
		switch (cfg->num) {
		/*
		SENSOR_NUM_ASIC_MEDHA0_SENSOR0_TEMP_C
		SENSOR_NUM_ASIC_MEDHA0_SENSOR1_TEMP_C
		SENSOR_NUM_ASIC_OWL_W_TEMP_C
		SENSOR_NUM_ASIC_OWL_E_TEMP_C
		SENSOR_NUM_ASIC_MEDHA1_SENSOR0_TEMP_C
		SENSOR_NUM_ASIC_MEDHA1_SENSOR1_TEMP_C
		SENSOR_NUM_ASIC_HAMSA_CRM_TEMP_C
		SENSOR_NUM_ASIC_HAMSA_LS_TEMP_C
		*/
		case SENSOR_NUM_ASIC_MEDHA0_SENSOR0_TEMP_C:
			if (emc1413_get_temp_open_status(cfg, &emc1413_cache_status_0)) {
				// update the open status to cache
				if (!emc1413_check_open_status(cfg, emc1413_cache_status_0))
					return false;
			}
			break;
		case SENSOR_NUM_ASIC_MEDHA0_SENSOR1_TEMP_C:
			if (!emc1413_check_open_status(cfg, emc1413_cache_status_0))
				return false;
			break;
		case SENSOR_NUM_ASIC_OWL_W_TEMP_C:
			if (emc1413_get_temp_open_status(cfg, &emc1413_cache_status_1)) {
				// update the open status to cache
				if (!emc1413_check_open_status(cfg, emc1413_cache_status_1))
					return false;
			}
			break;
		case SENSOR_NUM_ASIC_OWL_E_TEMP_C:
			if (!emc1413_check_open_status(cfg, emc1413_cache_status_1))
				return false;
			break;
		case SENSOR_NUM_ASIC_MEDHA1_SENSOR0_TEMP_C:
			if (emc1413_get_temp_open_status(cfg, &emc1413_cache_status_2)) {
				// update the open status to cache
				if (!emc1413_check_open_status(cfg, emc1413_cache_status_2))
					return false;
			}
			break;
		case SENSOR_NUM_ASIC_MEDHA1_SENSOR1_TEMP_C:
			if (!emc1413_check_open_status(cfg, emc1413_cache_status_2))
				return false;
			break;
		case SENSOR_NUM_ASIC_HAMSA_CRM_TEMP_C:
			if (emc1413_get_temp_open_status(cfg, &emc1413_cache_status_3)) {
				// update the open status to cache
				if (!emc1413_check_open_status(cfg, emc1413_cache_status_3))
					return false;
			}
			break;
		case SENSOR_NUM_ASIC_HAMSA_LS_TEMP_C:
			if (!emc1413_check_open_status(cfg, emc1413_cache_status_3))
				return false;
			break;
		default:
			break;
		}
	}

	return post_common_sensor_read(cfg, args, reading);
}

uint8_t iris_temp_data[ASIC_MONITOR_TEMP_REG_LEN] = { 0 };
uint8_t iris_hbm_temp_data[ASIC_MONITOR_HBM_TEMP_REG_LEN] = { 0 };

bool post_iris_sensor_read(sensor_cfg *cfg, void *args, int *reading)
{
	CHECK_NULL_ARG_WITH_RETURN(cfg, false);
	ARG_UNUSED(args);

	const iris_priv_data_t *priv = (iris_priv_data_t *)cfg->priv_data;

	if (!priv) {
		return false;
	}

	switch (cfg->num) {
	case SENSOR_NUM_IRIS_HAMSA_REMOTE_TEMP_C:
		memcpy(iris_temp_data, priv->temp, ASIC_MONITOR_TEMP_REG_LEN);
		*reading = iris_temp_data[1];
		break;
	case SENSOR_NUM_IRIS_MEDHA0_REMOTE_TEMP_C:
		*reading = iris_temp_data[2];
		break;
	case SENSOR_NUM_IRIS_MEDHA1_REMOTE_TEMP_C:
		*reading = iris_temp_data[3];
		break;
	case SENSOR_NUM_IRIS_OWL_E_REMOTE_TEMP_C:
		*reading = iris_temp_data[4];
		break;
	case SENSOR_NUM_IRIS_OWL_W_REMOTE_TEMP_C:
		*reading = iris_temp_data[5];
		break;
	case SENSOR_NUM_IRIS_MEDHA0_HBM0_REMOTE_TEMP_C:
		memcpy(iris_hbm_temp_data, priv->hbm_temp, ASIC_MONITOR_HBM_TEMP_REG_LEN);
		*reading = iris_hbm_temp_data[1];
		break;
	case SENSOR_NUM_IRIS_MEDHA0_HBM1_REMOTE_TEMP_C:
		*reading = iris_hbm_temp_data[2];
		break;
	case SENSOR_NUM_IRIS_MEDHA0_HBM2_REMOTE_TEMP_C:
		*reading = iris_hbm_temp_data[3];
		break;
	case SENSOR_NUM_IRIS_MEDHA0_HBM3_REMOTE_TEMP_C:
		*reading = iris_hbm_temp_data[4];
		break;
	case SENSOR_NUM_IRIS_MEDHA1_HBM0_REMOTE_TEMP_C:
		*reading = iris_hbm_temp_data[5];
		break;
	case SENSOR_NUM_IRIS_MEDHA1_HBM1_REMOTE_TEMP_C:
		*reading = iris_hbm_temp_data[6];
		break;
	case SENSOR_NUM_IRIS_MEDHA1_HBM2_REMOTE_TEMP_C:
		*reading = iris_hbm_temp_data[7];
		break;
	case SENSOR_NUM_IRIS_MEDHA1_HBM3_REMOTE_TEMP_C:
		*reading = iris_hbm_temp_data[8];
		break;
	default:
		*reading = 0;
		return false;
	}

	if (*reading < 0 || *reading > 150) {
		cfg->cache_status = PLDM_SENSOR_UNAVAILABLE;
		return false;
	}
	return true;
}

bool is_mb_dc_on()
{
	/* RST_IRIS_PWR_ON_PLD_R1_N is low active,
   * 1 -> power on
   * 0 -> power off
   */
	return gpio_get(RST_IRIS_PWR_ON_PLD_R1_N);
}

void vr_mutex_init(void)
{
	for (uint8_t i = 0; i < ARRAY_SIZE(vr_mutex); i++) {
		k_mutex_init(vr_mutex + i);
	}
}

/* the order is following enum VR_RAIL_E */
vr_mapping_sensor vr_rail_table[] = {
	/*
	VR_RAIL_E_ASIC_P0V85_MEDHA0_VDD = 0,
	VR_RAIL_E_ASIC_P0V85_MEDHA1_VDD,
	VR_RAIL_E_ASIC_P0V9_OWL_E_TRVDD,
	VR_RAIL_E_ASIC_P0V75_OWL_E_TRVDD,
	VR_RAIL_E_ASIC_P0V75_MAX_M_VDD,
	VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM1357,
	VR_RAIL_E_ASIC_P0V75_OWL_E_VDD,
	VR_RAIL_E_ASIC_P0V4_VDDQL_HBM1357,
	VR_RAIL_E_ASIC_P1V1_VDDQC_HBM1357,
	VR_RAIL_E_ASIC_P1V8_VPP_HBM1357,
	VR_RAIL_E_ASIC_P0V75_MAX_N_VDD,
	VR_RAIL_E_ASIC_P0V8_HAMSA_AVDD_PCIE,
	VR_RAIL_E_ASIC_P1V2_HAMSA_VDDHRXTX_PCIE,
	VR_RAIL_E_ASIC_P0V85_HAMSA_VDD,
	VR_RAIL_E_ASIC_P1V1_VDDQC_HBM0246,
	VR_RAIL_E_ASIC_P1V8_VPP_HBM0246,
	VR_RAIL_E_ASIC_P0V4_VDDQL_HBM0246,
	VR_RAIL_EASIC_P0V75_VDDPHY_HBM0246,
	VR_RAIL_E_ASIC_P0V75_OWL_W_VDD,
	VR_RAIL_E_ASIC_P0V75_MAX_S_VDD,
	VR_RAIL_E_ASIC_P0V9_OWL_W_TRVDD,
	VR_RAIL_E_ASIC_P0V75_OWL_W_TRVDD,
	VR_RAIL_E_P3V3_OSFP_VOLT_V,
	*/
	{ VR_RAIL_E_ASIC_P0V85_MEDHA0_VDD, SENSOR_NUM_ASIC_P0V85_MEDHA0_VDD_VOLT_V,
	  "ASIC_P0V85_MEDHA0_VDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V85_MEDHA1_VDD, SENSOR_NUM_ASIC_P0V85_MEDHA1_VDD_VOLT_V,
	  "ASIC_P0V85_MEDHA1_VDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V9_OWL_E_TRVDD, SENSOR_NUM_ASIC_P0V9_OWL_E_TRVDD_VOLT_V,
	  "ASIC_P0V9_OWL_E_TRVDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V75_OWL_E_TRVDD, SENSOR_NUM_ASIC_P0V75_OWL_E_TRVDD_VOLT_V,
	  "ASIC_P0V75_OWL_E_TRVDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V75_MAX_M_VDD, SENSOR_NUM_ASIC_P0V75_MAX_M_VDD_VOLT_V,
	  "ASIC_P0V75_MAX_M_VDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM1357, SENSOR_NUM_ASIC_P0V75_VDDPHY_HBM1357_VOLT_V,
	  "ASIC_P0V75_VDDPHY_HBM1357", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V75_OWL_E_VDD, SENSOR_NUM_ASIC_P0V75_OWL_E_VDD_VOLT_V,
	  "ASIC_P0V75_OWL_E_VDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V4_VDDQL_HBM1357, SENSOR_NUM_ASIC_P0V4_VDDQL_HBM1357_VOLT_V,
	  "ASIC_P0V4_VDDQL_HBM1357", 0xffffffff },
	{ VR_RAIL_E_ASIC_P1V1_VDDQC_HBM1357, SENSOR_NUM_ASIC_P1V1_VDDQC_HBM1357_VOLT_V,
	  "ASIC_P1V1_VDDQC_HBM1357", 0xffffffff },
	{ VR_RAIL_E_ASIC_P1V8_VPP_HBM1357, SENSOR_NUM_ASIC_P1V8_VPP_HBM1357_VOLT_V,
	  "ASIC_P1V8_VPP_HBM1357", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V75_MAX_N_VDD, SENSOR_NUM_ASIC_P0V75_MAX_N_VDD_VOLT_V,
	  "ASIC_P0V75_MAX_N_VDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V8_HAMSA_AVDD_PCIE, SENSOR_NUM_ASIC_P0V8_HAMSA_AVDD_PCIE_VOLT_V,
	  "ASIC_P0V8_HAMSA_AVDD_PCIE", 0xffffffff },
	{ VR_RAIL_E_ASIC_P1V2_HAMSA_VDDHRXTX_PCIE, SENSOR_NUM_ASIC_P1V2_HAMSA_VDDHRXTX_PCIE_VOLT_V,
	  "ASIC_P1V2_HAMSA_VDDHRXTX_PCIE", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V85_HAMSA_VDD, SENSOR_NUM_ASIC_P0V85_HAMSA_VDD_VOLT_V,
	  "ASIC_P0V85_HAMSA_VDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P1V1_VDDQC_HBM0246, SENSOR_NUM_ASIC_P1V1_VDDQC_HBM0246_VOLT_V,
	  "ASIC_P1V1_VDDQC_HBM0246", 0xffffffff },
	{ VR_RAIL_E_ASIC_P1V8_VPP_HBM0246, SENSOR_NUM_ASIC_P1V8_VPP_HBM0246_VOLT_V,
	  "ASIC_P1V8_VPP_HBM0246", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V4_VDDQL_HBM0246, SENSOR_NUM_ASIC_P0V4_VDDQL_HBM0246_VOLT_V,
	  "ASIC_P0V4_VDDQL_HBM0246", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM0246, SENSOR_NUM_ASIC_P0V75_VDDPHY_HBM0246_VOLT_V,
	  "ASIC_P0V75_VDDPHY_HBM0246", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V75_OWL_W_VDD, SENSOR_NUM_ASIC_P0V75_OWL_W_VDD_VOLT_V,
	  "ASIC_P0V75_OWL_W_VDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V75_MAX_S_VDD, SENSOR_NUM_ASIC_P0V75_MAX_S_VDD_VOLT_V,
	  "ASIC_P0V75_MAX_S_VDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V9_OWL_W_TRVDD, SENSOR_NUM_ASIC_P0V9_OWL_W_TRVDD_VOLT_V,
	  "ASIC_P0V9_OWL_W_TRVDD", 0xffffffff },
	{ VR_RAIL_E_ASIC_P0V75_OWL_W_TRVDD, SENSOR_NUM_ASIC_P0V75_OWL_W_TRVDD_VOLT_V,
	  "ASIC_P0V75_OWL_W_TRVDD", 0xffffffff },
	{ VR_RAIL_E_P3V3_OSFP_VOLT_V, SENSOR_NUM_P3V3_OSFP_VOLT_V, "P3V3_OSFP_VOLT_V", 0xffffffff },
};

vr_mapping_status vr_status_table[] = {
	{ VR_STAUS_E_STATUS_BYTE, PMBUS_STATUS_BYTE, "STATUS_BYTE" },
	{ VR_STAUS_E_STATUS_WORD, PMBUS_STATUS_WORD, "STATUS_WORD" },
	{ VR_STAUS_E_STATUS_VOUT, PMBUS_STATUS_VOUT, "STATUS_VOUT" },
	{ VR_STAUS_E_STATUS_IOUT, PMBUS_STATUS_IOUT, "STATUS_IOUT" },
	{ VR_STAUS_E_STATUS_INPUT, PMBUS_STATUS_INPUT, "STATUS_INPUT" },
	{ VR_STAUS_E_STATUS_TEMPERATURE, PMBUS_STATUS_TEMPERATURE, "STATUS_TEMPERATURE" },
	{ VR_STAUS_E_STATUS_CML, PMBUS_STATUS_CML, "STATUS_CML_PMBUS" },
};
bootstrap_mapping_register bootstrap_table[] = {
	{ STRAP_INDEX_HAMSA_TEST_STRAP_R, STRAP_TYPE_CPLD, 0x16, "HAMSA_TEST_STRAP_R", 4, 1, 0x0,
	  0x0, false },
	{ STRAP_INDEX_HAMSA_LS_STRAP_0, STRAP_TYPE_CPLD, 0x16, "HAMSA_LS_STRAP_0", 3, 1, 0x01, 0x01,
	  true },
	{ STRAP_INDEX_HAMSA_LS_STRAP_1, STRAP_TYPE_CPLD, 0x16, "HAMSA_LS_STRAP_1", 2, 1, 0x0, 0x0,
	  true },
	{ STRAP_INDEX_HAMSA_CRM_STRAP_0, STRAP_TYPE_CPLD, 0x16, "HAMSA_CRM_STRAP_0", 1, 1, 0x0, 0x0,
	  true },
	{ STRAP_INDEX_HAMSA_CRM_STRAP_1, STRAP_TYPE_CPLD, 0x16, "HAMSA_CRM_STRAP_1", 0, 1, 0x0, 0x0,
	  true },
	{ STRAP_INDEX_HAMSA_MFIO7, STRAP_TYPE_CPLD, 0x17, "HAMSA_MFIO7", 4, 1, 0x00, 0x01, false },
	{ STRAP_INDEX_HAMSA_MFIO9, STRAP_TYPE_CPLD, 0x17, "HAMSA_MFIO9", 3, 1, 0x1, 0x0, false },
	{ STRAP_INDEX_HAMSA_MFIO11, STRAP_TYPE_CPLD, 0x17, "HAMSA_MFIO11", 2, 1, 0x0, 0x0, false },
	{ STRAP_INDEX_HAMSA_MFIO17, STRAP_TYPE_CPLD, 0x17, "HAMSA_MFIO17", 1, 1, 0x0, 0x0, false },
	{ STRAP_INDEX_HAMSA_MFIO18, STRAP_TYPE_CPLD, 0x17, "HAMSA_MFIO18", 0, 1, 0x01, 0x01,
	  false },
	{ STRAP_INDEX_HAMSA_CORE_TAP_CTRL_L, STRAP_TYPE_CPLD, 0x18, "HAMSA_CORE_TAP_CTRL_L", 3, 1,
	  0x01, 0x01, false },
	{ STRAP_INDEX_HAMSA_TRI_L, STRAP_TYPE_CPLD, 0x18, "HAMSA_TRI_L", 2, 1, 0x01, 0x1, false },
	{ STRAP_INDEX_HAMSA_ATPG_MODE_L, STRAP_TYPE_CPLD, 0x18, "HAMSA_ATPG_MODE_L", 1, 1, 0x01,
	  0x01, false },
	{ STRAP_INDEX_HAMSA_DFT_TAP_EN_L, STRAP_TYPE_CPLD, 0x18, "HAMSA_DFT_TAP_EN_L", 0, 1, 0x01,
	  0x01, false },
	{ STRAP_INDEX_FM_JTAG_HAMSA_JTCE_0_3, STRAP_TYPE_CPLD, 0x19, "HAMSA_JTCE_0_3", 0, 4, 0x01,
	  0x01, false },
	{ STRAP_INDEX_MEDHA0_TEST_STRAP, STRAP_TYPE_CPLD, 0x1a, "MEDHA0_TEST_STRAP", 4, 1, 0x0, 0x0,
	  false },
	{ STRAP_INDEX_MEDHA0_CRM_STRAP_0, STRAP_TYPE_CPLD, 0x1a, "MEDHA0_CRM_STRAP_0", 3, 1, 0x0,
	  0x0, true },
	{ STRAP_INDEX_MEDHA0_CRM_STRAP_1, STRAP_TYPE_CPLD, 0x1a, "MEDHA0_CRM_STRAP_1", 2, 1, 0x0,
	  0x0, true },
	{ STRAP_INDEX_MEDHA0_CHIP_STRAP_0, STRAP_TYPE_CPLD, 0x1a, "MEDHA0_CHIP_STRAP_0", 1, 1, 0x01,
	  0x01, true },
	{ STRAP_INDEX_MEDHA0_CHIP_STRAP_1, STRAP_TYPE_CPLD, 0x1a, "MEDHA0_CHIP_STRAP_1", 0, 1, 0x00,
	  0x01, true },
	{ STRAP_INDEX_MEDHA0_CORE_TAP_CTRL_PLD_L, STRAP_TYPE_CPLD, 0x1b,
	  "MEDHA0_CORE_TAP_CTRL_PLD_L", 3, 1, 0x01, 0x01, false },
	{ STRAP_INDEX_MEDHA0_TRI_L, STRAP_TYPE_CPLD, 0x1b, "MEDHA0_TRI_L", 2, 1, 0x01, 0x01,
	  false },
	{ STRAP_INDEX_MEDHA0_ATPG_MODE_L, STRAP_TYPE_CPLD, 0x1b, "MEDHA0_ATPG_MODE_L", 1, 1, 0x01,
	  0x01, false },
	{ STRAP_INDEX_MEDHA0_DFT_TAP_EN_PLD_L, STRAP_TYPE_CPLD, 0x1b, "MEDHA0_DFT_TAP_EN_PLD_L", 0,
	  1, 0x01, 0x01, false },
	{ STRAP_INDEX_MEDHA1_TEST_STRAP, STRAP_TYPE_CPLD, 0x1c, "MEDHA1_TEST_STRAP", 4, 1, 0x0, 0x0,
	  false },
	{ STRAP_INDEX_MEDHA1_CRM_STRAP_0, STRAP_TYPE_CPLD, 0x1c, "MEDHA1_CRM_STRAP_0", 3, 1, 0x0,
	  0x0, true },
	{ STRAP_INDEX_MEDHA1_CRM_STRAP_1, STRAP_TYPE_CPLD, 0x1c, "MEDHA1_CRM_STRAP_1", 2, 1, 0x0,
	  0x0, true },
	{ STRAP_INDEX_MEDHA1_CHIP_STRAP_0, STRAP_TYPE_CPLD, 0x1c, "MEDHA1_CHIP_STRAP_0", 1, 1, 0x01,
	  0x01, true },
	{ STRAP_INDEX_MEDHA1_CHIP_STRAP_1, STRAP_TYPE_CPLD, 0x1c, "MEDHA1_CHIP_STRAP_1", 0, 1, 0x00,
	  0x01, true },
	{ STRAP_INDEX_MEDHA1_CORE_TAP_CTRL_PLD_L, STRAP_TYPE_CPLD, 0x1d,
	  "MEDHA1_CORE_TAP_CTRL_PLD_L", 3, 1, 0x01, 0x01, false },
	{ STRAP_INDEX_MEDHA1_TRI_L, STRAP_TYPE_CPLD, 0x1d, "MEDHA1_TRI_L", 2, 1, 0x01, 0x01,
	  false },
	{ STRAP_INDEX_MEDHA1_ATPG_MODE_L, STRAP_TYPE_CPLD, 0x1d, "MEDHA1_ATPG_MODE_L", 1, 1, 0x01,
	  0x01, false },
	{ STRAP_INDEX_MEDHA1_DFT_TAP_EN_PLD_L, STRAP_TYPE_CPLD, 0x1d, "MEDHA1_DFT_TAP_EN_PLD_L", 0,
	  1, 0x01, 0x01, false },
	{ STRAP_INDEX_FM_JTAG_MEDHA0_JTCE_0_2, STRAP_TYPE_CPLD, 0x1f, "MEDHA0_JTCE_0_2", 3, 3, 0x01,
	  0x01, true },
	{ STRAP_INDEX_FM_JTAG_MEDHA1_JTCE_0_2, STRAP_TYPE_CPLD, 0x1f, "MEDHA1_JTCE_0_2", 0, 3, 0x01,
	  0x01, true },
	{ STRAP_INDEX_PLD_OWL_E_DFT_TAP_EN_L, STRAP_TYPE_CPLD, 0x20, "PLD_OWL_E_DFT_TAP_EN_L", 7, 1,
	  0x01, 0x01, false },
	{ STRAP_INDEX_PLD_OWL_E_CORE_TAP_CTRL_L, STRAP_TYPE_CPLD, 0x20, "PLD_OWL_E_CORE_TAP_CTRL_L",
	  6, 1, 0x01, 0x01, false },
	{ STRAP_INDEX_PLD_OWL_E_PAD_TRI_L, STRAP_TYPE_CPLD, 0x20, "PLD_OWL_E_PAD_TRI_L", 5, 1, 0x01,
	  0x01, false },
	{ STRAP_INDEX_PLD_OWL_E_ATPG_MODE_L, STRAP_TYPE_CPLD, 0x20, "PLD_OWL_E_ATPG_MODE_L", 4, 1,
	  0x01, 0x01, false },
	{ STRAP_INDEX_PLD_OWL_W_DFT_TAP_EN_L, STRAP_TYPE_CPLD, 0x20, "PLD_OWL_W_DFT_TAP_EN_L", 3, 1,
	  0x01, 0x01, false },
	{ STRAP_INDEX_PLD_OWL_W_CORE_TAP_CTRL_L, STRAP_TYPE_CPLD, 0x20, "PLD_OWL_W_CORE_TAP_CTRL_L",
	  2, 1, 0x01, 0x01, false },
	{ STRAP_INDEX_PLD_OWL_W_PAD_TRI_L, STRAP_TYPE_CPLD, 0x20, "PLD_OWL_W_PAD_TRI_L", 1, 1, 0x01,
	  0x01, false },
	{ STRAP_INDEX_PLD_OWL_W_ATPG_MODE_L, STRAP_TYPE_CPLD, 0x20, "PLD_OWL_W_ATPG_MODE_L", 0, 1,
	  0x01, 0x01, false },
	{ STRAP_INDEX_OWL_E_JTAG_MUX_PLD_SEL_0_3, STRAP_TYPE_CPLD, 0x21,
	  "OWL_E_JTAG_MUX_PLD_SEL_0_3", 4, 4, 0x0, 0x0, true },
	{ STRAP_INDEX_OWL_W_JTAG_MUX_PLD_SEL_0_3, STRAP_TYPE_CPLD, 0x21,
	  "OWL_W_JTAG_MUX_PLD_SEL_0_3", 0, 4, 0x0, 0x0, true },
	{ STRAP_INDEX_OWL_E_UART_MUX_PLD_SEL_0_2, STRAP_TYPE_CPLD, 0x22,
	  "OWL_E_UART_MUX_PLD_SEL_0_2", 3, 3, 0x0, 0x0, true },
	{ STRAP_INDEX_OWL_W_UART_MUX_PLD_SEL_0_2, STRAP_TYPE_CPLD, 0x22,
	  "OWL_W_UART_MUX_PLD_SEL_0_2", 0, 3, 0x0, 0x0, true },

	{ STRAP_INDEX_OWL_E_DVT_ENABLE, STRAP_TYPE_CPLD, 0x9E, "OWL_E_DVT_ENABLE", 1, 1, 0x0, 0x0,
	  false },
	{ STRAP_INDEX_OWL_W_DVT_ENABLE, STRAP_TYPE_CPLD, 0x9E, "OWL_W_DVT_ENABLE", 0, 1, 0x0, 0x0,
	  false },
	{ STRAP_INDEX_OWL_E_BOOT_SOURCE_0_7, STRAP_TYPE_IOEXP_PCA6416A, PCA6414A_OUTPUT_PORT_0,
	  "OWL_E_BOOT_SOURCE_0_7", 0, 8, 0x0, 0x0, false },
	{ STRAP_INDEX_OWL_W_BOOT_SOURCE_0_7, STRAP_TYPE_IOEXP_PCA6416A, PCA6414A_OUTPUT_PORT_1,
	  "OWL_W_BOOT_SOURCE_0_7", 0, 8, 0x0, 0x0, false },

	{ STRAP_INDEX_HAMSA_MFIO6, STRAP_TYPE_IOEXP_TCA6424A, TCA6424A_OUTPUT_PORT_1, "HAMSA_MFIO6",
	  6, 1, 0x0, 0x0, false },
	{ STRAP_INDEX_HAMSA_MFIO8, STRAP_TYPE_IOEXP_TCA6424A, TCA6424A_OUTPUT_PORT_1, "HAMSA_MFIO8",
	  7, 1, 0x0, 0x0, false },
	{ STRAP_INDEX_HAMSA_MFIO10, STRAP_TYPE_IOEXP_TCA6424A, TCA6424A_OUTPUT_PORT_2,
	  "HAMSA_MFIO10", 0, 1, 0x0, 0x0, false },
	{ STRAP_INDEX_MEDHA0_MFIO6, STRAP_TYPE_IOEXP_TCA6424A, TCA6424A_OUTPUT_PORT_2,
	  "MEDHA0_MFIO6", 7, 1, 0x0, 0x0, false },
	{ STRAP_INDEX_MEDHA0_MFIO8, STRAP_TYPE_IOEXP_TCA6424A, TCA6424A_OUTPUT_PORT_2,
	  "MEDHA0_MFIO8", 6, 1, 0x0, 0x0, false },
	{ STRAP_INDEX_MEDHA0_MFIO10, STRAP_TYPE_IOEXP_TCA6424A, TCA6424A_OUTPUT_PORT_2,
	  "MEDHA0_MFIO10", 5, 1, 0x0, 0x0, false },
	{ STRAP_INDEX_MEDHA1_MFIO6, STRAP_TYPE_IOEXP_TCA6424A, TCA6424A_OUTPUT_PORT_2,
	  "MEDHA1_MFIO6", 4, 1, 0x0, 0x0, false },
	{ STRAP_INDEX_MEDHA1_MFIO8, STRAP_TYPE_IOEXP_TCA6424A, TCA6424A_OUTPUT_PORT_2,
	  "MEDHA1_MFIO8", 3, 1, 0x0, 0x0, false },
	{ STRAP_INDEX_MEDHA1_MFIO10, STRAP_TYPE_IOEXP_TCA6424A, TCA6424A_OUTPUT_PORT_2,
	  "MEDHA1_MFIO10", 2, 1, 0x0, 0x0, false },

};

void set_bootstrap_table_change_setting_value(uint8_t index, uint8_t value)
{
	if (index >= STRAP_INDEX_MAX) {
		LOG_ERR("invalid index:%d", index);
		return;
	}
	bootstrap_table[index].change_setting_value = value;
}

bool vr_rail_name_get(uint8_t rail, uint8_t **name)
{
	CHECK_NULL_ARG_WITH_RETURN(name, false);

	if (rail >= VR_RAIL_E_MAX) {
		*name = NULL;
		return false;
	}

	*name = (uint8_t *)vr_rail_table[rail].sensor_name;
	return true;
}

bool vr_status_name_get(uint8_t rail, uint8_t **name)
{
	CHECK_NULL_ARG_WITH_RETURN(name, false);

	if (rail >= VR_STAUS_E_MAX) {
		*name = NULL;
		return false;
	}

	*name = (uint8_t *)vr_status_table[rail].vr_status_name;
	return true;
}

bool vr_rail_enum_get(uint8_t *name, uint8_t *num)
{
	CHECK_NULL_ARG_WITH_RETURN(name, false);
	CHECK_NULL_ARG_WITH_RETURN(num, false);

	for (int i = 0; i < VR_RAIL_E_MAX; i++) {
		if (strcmp(name, vr_rail_table[i].sensor_name) == 0) {
			*num = i;
			return true;
		}
	}

	LOG_ERR("invalid rail name %s", name);
	return false;
}

bool vr_status_enum_get(uint8_t *name, uint8_t *num)
{
	CHECK_NULL_ARG_WITH_RETURN(name, false);
	CHECK_NULL_ARG_WITH_RETURN(num, false);

	for (int i = 0; i < VR_STAUS_E_MAX; i++) {
		if (strcmp(name, vr_status_table[i].vr_status_name) == 0) {
			*num = i;
			return true;
		}
	}

	LOG_ERR("invalid vr status name %s", name);
	return false;
}

bool plat_get_vr_status(uint8_t rail, uint8_t vr_status_rail, uint16_t *vr_status)
{
	CHECK_NULL_ARG_WITH_RETURN(vr_status, false);

	bool ret = false;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	CHECK_NULL_ARG_WITH_RETURN(cfg, ret);

	if ((cfg->pre_sensor_read_hook)) {
		if ((cfg->pre_sensor_read_hook)(cfg, cfg->pre_sensor_read_args) == false) {
			return false;
		}
	};

	vr_pre_proc_arg *pre_proc_args = (vr_pre_proc_arg *)cfg->pre_sensor_read_args;

	uint16_t pmbus_reg_id = vr_status_table[vr_status_rail].pmbus_reg;

	switch (cfg->type) {
	case sensor_dev_mp2971:
		if (!mp2971_get_vr_status(cfg, pre_proc_args->vr_page, pmbus_reg_id, vr_status)) {
			LOG_ERR("The VR MPS2971 vr status reading failed");
			goto err;
		}
		break;
	case sensor_dev_mp29816a:
		if (!mp29816a_get_vr_status(cfg, pre_proc_args->vr_page, pmbus_reg_id, vr_status)) {
			LOG_ERR("The VR MPS29816a vr status reading failed");
			goto err;
		}
		break;
	case sensor_dev_raa228249:
		if (!raa228249_get_vr_status(cfg, pre_proc_args->vr_page, pmbus_reg_id,
					     vr_status)) {
			LOG_ERR("The VR RAA228249 vr status reading failed");
			goto err;
		}
		break;
	default:
		LOG_ERR("Unsupport VR type(%x)", cfg->type);
		goto err;
	}

	ret = true;
err:
	if (cfg->post_sensor_read_hook) {
		if (cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL) == false) {
			LOG_ERR("%d read vr status post hook fail!", sensor_id);
		}
	}
	return ret;
}

bool plat_clear_vr_status(uint8_t rail)
{
	bool ret = false;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);

	if (cfg == NULL) {
		LOG_ERR("Failed to get sensor config for sensor 0x%x", sensor_id);
		return false;
	}

	vr_pre_proc_arg *pre_proc_args = (vr_pre_proc_arg *)cfg->pre_sensor_read_args;

	if (cfg->pre_sensor_read_hook) {
		if (!cfg->pre_sensor_read_hook(cfg, cfg->pre_sensor_read_args)) {
			LOG_ERR("%d clear vr status pre hook fail!", sensor_id);
			goto err;
		}
	}

	switch (cfg->type) {
	case sensor_dev_mp2971:
		if (!mp2971_clear_vr_status(cfg, pre_proc_args->vr_page)) {
			LOG_ERR("The VR MPS2971 vr status clear failed");
			goto err;
		}
		break;
	case sensor_dev_mp29816a:
		if (!mp29816a_clear_vr_status(cfg, pre_proc_args->vr_page)) {
			LOG_ERR("The VR MPS29816a vr status clear failed");
			goto err;
		}
		break;
	case sensor_dev_raa228249:
		if (!raa228249_clear_vr_status(cfg, pre_proc_args->vr_page)) {
			LOG_ERR("The VR RAA228249 vr status clear failed");
			goto err;
		}
		break;
	default:
		LOG_ERR("Unsupport VR type(%x)", cfg->type);
		goto err;
	}

	ret = true;
err:
	if (cfg->post_sensor_read_hook) {
		if (cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL) == false) {
			LOG_ERR("%d clear vr status post hook fail!", sensor_id);
		}
	}
	return ret;
}

#define EEPROM_MAX_WRITE_TIME 5
bool plat_get_vout_command(uint8_t rail, uint16_t *millivolt)
{
	CHECK_NULL_ARG_WITH_RETURN(millivolt, false);

	bool ret = false;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);

	if (cfg == NULL) {
		LOG_ERR("Failed to get sensor config for sensor 0x%x", sensor_id);
		return false;
	}

	vr_pre_proc_arg *pre_proc_args = vr_pre_read_args + rail;

	if (cfg->pre_sensor_read_hook) {
		if (!cfg->pre_sensor_read_hook(cfg, cfg->pre_sensor_read_args)) {
			LOG_ERR("sensor id: 0x%x pre-read fail", sensor_id);
			goto err;
		}
	}

	switch (cfg->type) {
	case sensor_dev_mp2971:
		if (!mp2971_get_vout_command(cfg, pre_proc_args->vr_page, millivolt)) {
			LOG_ERR("The VR MPS2971 vout reading failed");
			goto err;
		}
		break;
	case sensor_dev_mp29816a:
		if (!mp29816a_get_vout_command(cfg, pre_proc_args->vr_page, millivolt)) {
			LOG_ERR("The VR MPS29816a vout reading failed");
			goto err;
		}
		break;
	case sensor_dev_raa228249:
		if (!raa228249_get_vout_command(cfg, pre_proc_args->vr_page, millivolt)) {
			LOG_ERR("The VR RAA228249 vout reading failed");
			goto err;
		}
		break;
	default:
		LOG_ERR("Unsupport VR type(%x)", cfg->type);
		goto err;
	}

	ret = true;
err:
	if (cfg->post_sensor_read_hook) {
		if (cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL) == false) {
			LOG_ERR("sensor id: 0x%x post-read fail", sensor_id);
		}
	}
	return ret;
}

vr_vout_user_settings_struct voltage_command_get = { 0 };
struct vr_vout_offset vr_offset_init = { 0 };
vr_vout_user_settings_struct vr_vout_user_settings = { 0 };
vr_vout_range_user_settings_struct vout_range_user_settings = { 0 };
vr_voffset_mmc_command_get_struct vr_voffset_mmc_command_get = { 0 };
vr_voffset_mmc_user_settings_struct vr_voffset_mmc_user_settings = { 0 };
bool plat_set_vout_command(uint8_t rail, uint16_t *millivolt, bool is_perm)
{
	CHECK_NULL_ARG_WITH_RETURN(millivolt, false);

	bool ret = false;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	if (cfg == NULL) {
		LOG_ERR("Failed to get sensor config for sensor 0x%x", sensor_id);
		return false;
	}

	const vr_pre_proc_arg *pre_sensor_read_args = cfg->pre_sensor_read_args;
	int32_t temp =
		(int32_t)(*millivolt) + (int32_t)vr_voffset_mmc_command_get.voffset_mmc[rail];

	if (temp < 0)
		temp = 0;
	else if (temp > UINT16_MAX)
		temp = UINT16_MAX;

	uint16_t setting_millivolt = (uint16_t)temp;
	*millivolt = setting_millivolt;

	// get page from sensor_cfg
	uint8_t page = pre_sensor_read_args->vr_page;

	if (cfg->pre_sensor_read_hook) {
		if (!cfg->pre_sensor_read_hook(cfg, cfg->pre_sensor_read_args)) {
			LOG_ERR("sensor id: 0x%x pre-read fail", sensor_id);
			goto err;
		}
	}

	switch (cfg->type) {
	case sensor_dev_mp2971:
		if (!mp2971_set_vout_command(cfg, page, millivolt)) {
			LOG_ERR("The VR MPS2971 vout setting failed");
			goto err;
		}
		break;
	case sensor_dev_mp29816a:
		if (!mp29816a_set_vout_command(cfg, page, millivolt)) {
			LOG_ERR("The VR MPS29816a vout setting failed");
			goto err;
		}
		break;
	case sensor_dev_raa228249:
		if (!raa228249_set_vout_command(cfg, page, millivolt)) {
			LOG_ERR("The VR RAA228249 vout setting failed");
			goto err;
		}
		break;
	default:
		LOG_ERR("Unsupport VR type(%x)", cfg->type);
		goto err;
	}

	if (is_perm) {
		vr_vout_user_settings.vout[rail] = setting_millivolt;
		if (!set_user_settings_vr_vout_to_eeprom(&vr_vout_user_settings,
							 sizeof(vr_vout_user_settings))) {
			LOG_ERR("set user settings vr vout to eeprom failed");
			goto err;
		}
	}

	voltage_command_get.vout[rail] = setting_millivolt;

	ret = true;
err:
	if (cfg->post_sensor_read_hook) {
		if (cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL) == false) {
			LOG_ERR("sensor id: 0x%x post-read fail", sensor_id);
		}
	}
	return ret;
}

bool plat_set_voffset_mmc_command(uint8_t rail, int16_t *millivolt, bool is_perm)
{
	CHECK_NULL_ARG_WITH_RETURN(millivolt, false);

	bool ret = false;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	const sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	if (cfg == NULL) {
		LOG_ERR("Failed to get sensor config for sensor 0x%x", sensor_id);
		return false;
	}

	int16_t setting_millivolt = *millivolt;

	if (is_perm) {
		vr_voffset_mmc_user_settings.voffset_mmc[rail].value = setting_millivolt;
		vr_voffset_mmc_user_settings.voffset_mmc[rail].valid = 1;
		if (!set_user_settings_vr_voffset_mmc_to_eeprom(
			    &vr_voffset_mmc_user_settings, sizeof(vr_voffset_mmc_user_settings))) {
			LOG_ERR("set user settings vr Voffset_mmc to eeprom failed");
			goto err;
		}
	}

	vr_voffset_mmc_command_get.voffset_mmc[rail] = setting_millivolt;

	ret = true;
err:

	return ret;
}

bool vr_rail_voltage_peak_get(uint8_t *name, int *peak_value)
{
	CHECK_NULL_ARG_WITH_RETURN(name, false);
	CHECK_NULL_ARG_WITH_RETURN(peak_value, false);

	for (int i = 0; i < VR_RAIL_E_MAX; i++) {
		if (strcmp(name, vr_rail_table[i].sensor_name) == 0) {
			*peak_value = vr_rail_table[i].peak_value;
			return true;
		}
	}

	return false;
}

bool vr_rail_voltage_peak_clear(uint8_t rail_index)
{
	if (rail_index >= VR_RAIL_E_MAX) {
		return false;
	}

	vr_rail_table[rail_index].peak_value = 0xffffffff;

	return true;
}

bool plat_set_vout_range_min(uint8_t rail, uint16_t *millivolt)
{
	CHECK_NULL_ARG_WITH_RETURN(millivolt, false);

	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	const sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);

	if (cfg == NULL) {
		LOG_ERR("Failed to get sensor config for sensor 0x%x", sensor_id);
		return false;
	}

	vout_range_user_settings.change_vout_min[rail] = *millivolt;
	return true;
}

bool plat_set_vout_range_max(uint8_t rail, uint16_t *millivolt)
{
	CHECK_NULL_ARG_WITH_RETURN(millivolt, false);

	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	const sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);

	if (cfg == NULL) {
		LOG_ERR("Failed to get sensor config for sensor 0x%x", sensor_id);
		return false;
	}

	vout_range_user_settings.change_vout_max[rail] = *millivolt;
	return true;
}

bool plat_get_vout_range(uint8_t rail, uint16_t *vout_max_millivolt, uint16_t *vout_min_millivolt)
{
	CHECK_NULL_ARG_WITH_RETURN(vout_max_millivolt, false);
	CHECK_NULL_ARG_WITH_RETURN(vout_min_millivolt, false);

	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	PDR_numeric_sensor const *pdr_sensor = get_pdr_numeric_sensor_by_sensor_id(sensor_id);
	if (pdr_sensor == NULL) {
		LOG_ERR("Parameter pdr_sensor passed in as NULL");
		return false;
	}

	*vout_max_millivolt = (uint16_t)pdr_sensor->critical_high;
	*vout_min_millivolt = (uint16_t)pdr_sensor->critical_low;

	return true;
}

bool vr_vout_range_user_settings_init(void)
{
	for (int i = 0; i < VR_RAIL_E_MAX; i++) {
		if ((get_asic_board_id() != ASIC_BOARD_ID_EVB) &&
		    (i == VR_RAIL_E_P3V3_OSFP_VOLT_V)) {
			vout_range_user_settings.default_vout_max[i] = 0xffff;
			vout_range_user_settings.default_vout_min[i] = 0xffff;
			vout_range_user_settings.change_vout_max[i] = 0xffff;
			vout_range_user_settings.change_vout_min[i] = 0xffff;
			continue; // skip osfp p3v3 on AEGIS BD
		}
		uint16_t vout_max = 0;
		uint16_t vout_min = 0;
		// The PDR lookup can fail when sensor data is missing; keep this failure path.
		// cppcheck-suppress knownConditionTrueFalse
		if (!plat_get_vout_range(i, &vout_max, &vout_min)) {
			LOG_ERR("Can't find vout range default by rail index: %d", i);
			return false;
		}
		vout_range_user_settings.default_vout_max[i] = vout_max;
		vout_range_user_settings.default_vout_min[i] = vout_min;
		vout_range_user_settings.change_vout_max[i] = vout_max;
		vout_range_user_settings.change_vout_min[i] = vout_min;
	}

	return true;
}
bool temp_threshold_user_settings_get(void *temp_threshold_user_settings)
{
	CHECK_NULL_ARG_WITH_RETURN(temp_threshold_user_settings, false);

	/* TODO: read the temp_threshold_user_settings from eeprom */
	if (!plat_eeprom_read(TEMP_THRESHOLD_USER_SETTINGS_OFFSET, temp_threshold_user_settings,
			      sizeof(struct temp_threshold_user_settings_struct))) {
		LOG_ERR("Failed to read eeprom when get temp_threshold_user_settings");
		return false;
	}

	return true;
}
static uint8_t reverse_bits(uint8_t byte, uint8_t bit_cnt)
{
	uint8_t reversed_byte = 0;
	for (int i = 0; i < bit_cnt; i++) {
		if (byte & 1)
			reversed_byte = (reversed_byte << 1) + 1;
		else
			reversed_byte = reversed_byte << 1;

		byte = byte >> 1;
	}
	return reversed_byte;
}

static inline uint8_t get_val_from_strap_index(uint8_t strap_index)
{
	return ((bootstrap_table[strap_index].change_setting_value & 0x01)
		<< bootstrap_table[strap_index].bit_offset);
}

bool set_bootstrap_table_val_to_ioexp(void)
{
	uint8_t data[2] = { 0 };
	data[0] = bootstrap_table[STRAP_INDEX_OWL_E_BOOT_SOURCE_0_7].change_setting_value;
	data[1] = bootstrap_table[STRAP_INDEX_OWL_W_BOOT_SOURCE_0_7].change_setting_value;
	if (!pca6416a_i2c_write(PCA6414A_OUTPUT_PORT_0, data, 2)) {
		LOG_ERR("Can't set pca6416a from bootstrap_table");
		return false;
	}

	// tca6424a only in EVB
	if (is_tca6424a_accessible()) {
		uint8_t port1_data = 0;
		uint8_t port2_data = 0;
		for (uint8_t i = STRAP_INDEX_HAMSA_MFIO6; i <= STRAP_INDEX_MEDHA1_MFIO10; i++) {
			if (bootstrap_table[i].cpld_offsets == TCA6424A_OUTPUT_PORT_1)
				port1_data |= get_val_from_strap_index(i);
			else
				port2_data |= get_val_from_strap_index(i);
		}
		data[0] = port1_data;
		data[1] = port2_data;
		if (!tca6424a_i2c_write(TCA6424A_OUTPUT_PORT_1, data, 2)) {
			LOG_ERR("Can't set tca6424a from bootstrap_table");
			return false;
		}
	}

	return true;
}

bool set_ioexp_val_to_bootstrap_table(void)
{
	uint8_t data[2] = { 0x00, 0x00 };
	uint8_t direction[2] = { 0x00, 0x00 };
	if (is_mb_dc_on()) {
		if (!pca6416a_i2c_read(PCA6414A_OUTPUT_PORT_0, data, 2)) {
			LOG_ERR("Can't find bootstrap value from pca6416a");
			return false;
		}
		if (!pca6416a_i2c_read(PCA6414A_CONFIG_0, direction, 2)) {
			LOG_ERR("Can't find bootstrap direction from pca6416a");
			return false;
		}
		uint8_t old_e =
			bootstrap_table[STRAP_INDEX_OWL_E_BOOT_SOURCE_0_7].change_setting_value;
		uint8_t old_w =
			bootstrap_table[STRAP_INDEX_OWL_W_BOOT_SOURCE_0_7].change_setting_value;
		bootstrap_table[STRAP_INDEX_OWL_E_BOOT_SOURCE_0_7].change_setting_value =
			(old_e & direction[0]) | (data[0] & (~direction[0]));
		bootstrap_table[STRAP_INDEX_OWL_W_BOOT_SOURCE_0_7].change_setting_value =
			(old_w & direction[1]) | (data[1] & (~direction[1]));
	}

	// tca6424a only in EVB
	if (is_tca6424a_accessible()) {
		if (!tca6424a_i2c_read(TCA6424A_OUTPUT_PORT_1, data, 2)) {
			LOG_ERR("Can't find bootstrap value from tca6424a");
			return false;
		}
		if (!tca6424a_i2c_read(TCA6424A_CONFIG_1, direction, 2)) {
			LOG_ERR("Can't find bootstrap direction from tca6424a");
			return false;
		}
		for (uint8_t i = STRAP_INDEX_HAMSA_MFIO6; i <= STRAP_INDEX_MEDHA1_MFIO10; i++) {
			// check data from port1 or port2
			uint8_t dir = (bootstrap_table[i].cpld_offsets == TCA6424A_OUTPUT_PORT_1) ?
					      direction[0] :
					      direction[1];
			uint8_t tmp = (bootstrap_table[i].cpld_offsets == TCA6424A_OUTPUT_PORT_1) ?
					      data[0] :
					      data[1];
			// set when output only
			if ((dir >> bootstrap_table[i].bit_offset) & 0x01) {
				continue;
			}
			bootstrap_table[i].change_setting_value =
				(tmp >> bootstrap_table[i].bit_offset) & 0x01;
		}
	}

	return true;
}

bool pre_read_bootstrap_setting_value = 0;
uint8_t error_bootstrap_setting_value_index[8] = { STRAP_INDEX_MAX, STRAP_INDEX_MAX,
						   STRAP_INDEX_MAX, STRAP_INDEX_MAX,
						   STRAP_INDEX_MAX, STRAP_INDEX_MAX,
						   STRAP_INDEX_MAX, STRAP_INDEX_MAX };
void add_error_bootstrap_index_to_list(uint8_t index)
{
	for (int i = 0; i < 8; i++) {
		if (error_bootstrap_setting_value_index[i] == STRAP_INDEX_MAX) {
			error_bootstrap_setting_value_index[i] = index;
			break;
		}
	}
}
bool bootstrap_default_settings_init(void)
{
	// read cpld value and write to bootstrap_table
	for (int i = 0; i <= STRAP_INDEX_OWL_W_DVT_ENABLE; i++) {
		// set default value first then read back from cpld
		/*
		For all boards
			HAMSA_MFIO7 = 0
			HAMSA_MFIO9 = 1
			MEDHA0_CHIP_STRAP_1 = 0
			MEDHA1_CHIP_STRAP_1 = 0

		For Rainbow <=fab 2
			HAMSA_LS_STRAP_0 = 0x1
			MEDHA0_CHIP_STRAP_0 = 0x1
			MEDHA1_CHIP_STRAP_0 = 0x1

		For Rainbow >=fab 3
			HAMSA_LS_STRAP_0 = 0x0
			MEDHA0_CHIP_STRAP_0 = 0x0
			MEDHA1_CHIP_STRAP_0 = 0x0

		ASIC_TYPE_QCP1:
			HAMSA_MFIO9 = 1
			HAMSA_MFIO18 = 1
		ASIC_TYPE_QCP2:
			HAMSA_MFIO9 = 0
			HAMSA_MFIO18 = 0
		*/
		uint8_t asic_board_id = get_asic_board_id();
		uint8_t rev_id = get_board_rev_id();
		uint8_t asic_type = get_asic_type();
		uint8_t hamsa_ls_strap_defauilt_setting = 0;
		uint8_t medha0_chip_strap_defauilt_setting = 0;
		uint8_t medha1_chip_strap_defauilt_setting = 0;
		uint8_t hamsa_mfio9_strap_defauilt_setting = 0;
		uint8_t hamsa_mfio18_strap_defauilt_setting = 0;
		uint8_t temp_read_value = 0;
		if (asic_board_id == ASIC_BOARD_ID_RAINBOW) {
			if (rev_id <= REV_ID_EVT2) {
				hamsa_ls_strap_defauilt_setting = 0x1;
				medha0_chip_strap_defauilt_setting = 0x1;
				medha1_chip_strap_defauilt_setting = 0x1;
			} else {
				hamsa_ls_strap_defauilt_setting = 0x0;
				medha0_chip_strap_defauilt_setting = 0x0;
				medha1_chip_strap_defauilt_setting = 0x0;
			}
		}

		if (asic_type == ASIC_TYPE_QCP2) {
			hamsa_mfio9_strap_defauilt_setting = 0x0;
			hamsa_mfio18_strap_defauilt_setting = 0x0;
		} else {
			hamsa_mfio9_strap_defauilt_setting = 0x1;
			hamsa_mfio18_strap_defauilt_setting = 0x1;
		}

		if (bootstrap_table[i].index == STRAP_INDEX_HAMSA_LS_STRAP_0) {
			bootstrap_table[i].default_setting_value = hamsa_ls_strap_defauilt_setting;
			//check cpld value first
			if (!plat_read_cpld(bootstrap_table[i].cpld_offsets, &temp_read_value, 1)) {
				LOG_ERR("Can't find bootstrap default by rail index from cpld: %d",
					i);
				return false;
			}
			// if read back value is different from default value, set flag to True
			temp_read_value = (temp_read_value >> bootstrap_table[i].bit_offset) & 0x01;
			if (temp_read_value != hamsa_ls_strap_defauilt_setting) {
				LOG_WRN("Read back value from cpld is different from default value for HAMSA_LS_STRAP_0, read back: %d, default: %d",
					temp_read_value, hamsa_ls_strap_defauilt_setting);
				pre_read_bootstrap_setting_value = 1;
				add_error_bootstrap_index_to_list(bootstrap_table[i].index);
			}
			if (!set_cpld_bit(bootstrap_table[i].cpld_offsets,
					  bootstrap_table[i].bit_offset,
					  bootstrap_table[i].default_setting_value)) {
				LOG_ERR("Failed to set cpld bit for HAMSA_LS_STRAP_0");
				return false;
			}
		}

		if (bootstrap_table[i].index == STRAP_INDEX_MEDHA0_CHIP_STRAP_0) {
			bootstrap_table[i].default_setting_value =
				medha0_chip_strap_defauilt_setting;
			//check cpld value first
			if (!plat_read_cpld(bootstrap_table[i].cpld_offsets, &temp_read_value, 1)) {
				LOG_ERR("Can't find bootstrap default by rail index from cpld: %d",
					i);
				return false;
			}
			// if read back value is different from default value, set flag to True
			temp_read_value = (temp_read_value >> bootstrap_table[i].bit_offset) & 0x01;
			if (temp_read_value != medha0_chip_strap_defauilt_setting) {
				LOG_WRN("Read back value from cpld is different from default value for MEDHA0_CHIP_STRAP_0, read back: %d, default: %d",
					temp_read_value, medha0_chip_strap_defauilt_setting);
				pre_read_bootstrap_setting_value = 1;
				add_error_bootstrap_index_to_list(bootstrap_table[i].index);
			}
			if (!set_cpld_bit(bootstrap_table[i].cpld_offsets,
					  bootstrap_table[i].bit_offset,
					  bootstrap_table[i].default_setting_value)) {
				LOG_ERR("Failed to set cpld bit for MEDHA0_CHIP_STRAP_0");
				return false;
			}
		}
		if (bootstrap_table[i].index == STRAP_INDEX_MEDHA1_CHIP_STRAP_0) {
			bootstrap_table[i].default_setting_value =
				medha1_chip_strap_defauilt_setting;
			//check cpld value first
			if (!plat_read_cpld(bootstrap_table[i].cpld_offsets, &temp_read_value, 1)) {
				LOG_ERR("Can't find bootstrap default by rail index from cpld: %d",
					i);
				return false;
			}
			// if read back value is different from default value, set flag to True
			temp_read_value = (temp_read_value >> bootstrap_table[i].bit_offset) & 0x01;
			if (temp_read_value != medha1_chip_strap_defauilt_setting) {
				LOG_WRN("Read back value from cpld is different from default value for MEDHA1_CHIP_STRAP_0, read back: %d, default: %d",
					temp_read_value, medha1_chip_strap_defauilt_setting);
				pre_read_bootstrap_setting_value = 1;
				add_error_bootstrap_index_to_list(bootstrap_table[i].index);
			}
			if (!set_cpld_bit(bootstrap_table[i].cpld_offsets,
					  bootstrap_table[i].bit_offset,
					  bootstrap_table[i].default_setting_value)) {
				LOG_ERR("Failed to set cpld bit for MEDHA1_CHIP_STRAP_0");
				return false;
			}
		}

		if (bootstrap_table[i].index == STRAP_INDEX_HAMSA_MFIO9) {
			bootstrap_table[i].default_setting_value =
				hamsa_mfio9_strap_defauilt_setting;
			//check cpld value first
			if (!plat_read_cpld(bootstrap_table[i].cpld_offsets, &temp_read_value, 1)) {
				LOG_ERR("Can't find bootstrap default by rail index from cpld: %d",
					i);
				return false;
			}
			// if read back value is different from default value, set flag to True
			temp_read_value = (temp_read_value >> bootstrap_table[i].bit_offset) & 0x01;
			if (temp_read_value != hamsa_mfio9_strap_defauilt_setting) {
				LOG_WRN("Read back value from cpld is different from default value for HAMSA_MFIO9, read back: %d, default: %d",
					temp_read_value, hamsa_mfio9_strap_defauilt_setting);
				pre_read_bootstrap_setting_value = 1;
				add_error_bootstrap_index_to_list(bootstrap_table[i].index);
			}
			if (!set_cpld_bit(bootstrap_table[i].cpld_offsets,
					  bootstrap_table[i].bit_offset,
					  bootstrap_table[i].default_setting_value)) {
				LOG_ERR("Failed to set cpld bit for HAMSA_MFIO9");
				return false;
			}
		}

		if (bootstrap_table[i].index == STRAP_INDEX_HAMSA_MFIO18) {
			bootstrap_table[i].default_setting_value =
				hamsa_mfio18_strap_defauilt_setting;
			//check cpld value first
			if (!plat_read_cpld(bootstrap_table[i].cpld_offsets, &temp_read_value, 1)) {
				LOG_ERR("Can't find bootstrap default by rail index from cpld: %d",
					i);
				return false;
			}
			// if read back value is different from default value, set flag to True
			temp_read_value = (temp_read_value >> bootstrap_table[i].bit_offset) & 0x01;
			if (temp_read_value != hamsa_mfio18_strap_defauilt_setting) {
				LOG_WRN("Read back value from cpld is different from default value for HAMSA_MFIO18, read back: %d, default: %d",
					temp_read_value, hamsa_mfio18_strap_defauilt_setting);
				pre_read_bootstrap_setting_value = 1;
				add_error_bootstrap_index_to_list(bootstrap_table[i].index);
			}
			if (!set_cpld_bit(bootstrap_table[i].cpld_offsets,
					  bootstrap_table[i].bit_offset,
					  bootstrap_table[i].default_setting_value)) {
				LOG_ERR("Failed to set cpld bit for HAMSA_MFIO18");
				return false;
			}
		}

		uint8_t data = 0;
		if (!plat_read_cpld(bootstrap_table[i].cpld_offsets, &data, 1)) {
			LOG_ERR("Can't find bootstrap default by rail index from cpld: %d", i);
			return false;
		}
		uint8_t mask =
			GENMASK(bootstrap_table[i].bit_offset + bootstrap_table[i].bit_count - 1,
				bootstrap_table[i].bit_offset);
		bootstrap_table[i].change_setting_value =
			(data & mask) >> bootstrap_table[i].bit_offset;
		if (bootstrap_table[i].reverse)
			bootstrap_table[i].change_setting_value =
				reverse_bits(bootstrap_table[i].change_setting_value,
					     bootstrap_table[i].bit_count);
	}
	// read io-exp value and write to bootstrap_table
	return set_ioexp_val_to_bootstrap_table();
}

bootstrap_user_settings_struct bootstrap_user_settings = { 0 };
bool bootstrap_user_settings_get(void *bootstrap_user_settings)
{
	CHECK_NULL_ARG_WITH_RETURN(bootstrap_user_settings, false);

	/* read the bootstrap_user_settings from eeprom */
	if (!plat_eeprom_read(BOOTSTRAP_USER_SETTINGS_OFFSET, bootstrap_user_settings,
			      sizeof(struct bootstrap_user_settings_struct))) {
		LOG_ERR("Failed to read eeprom when get bootstrap_user_settings");
		return false;
	}

	return true;
}
bool bootstrap_user_settings_set(void *bootstrap_user_settings)
{
	CHECK_NULL_ARG_WITH_RETURN(bootstrap_user_settings, false);

	/* write the bootstrap_user_settings to eeprom */
	if (!plat_eeprom_write(BOOTSTRAP_USER_SETTINGS_OFFSET, bootstrap_user_settings,
			       sizeof(struct bootstrap_user_settings_struct))) {
		LOG_ERR("bootstrap Failed to write eeprom");
		return false;
	}
	k_msleep(EEPROM_MAX_WRITE_TIME);

	return true;
}
bool check_is_bootstrap_setting_value_valid(uint8_t rail, uint8_t value)
{
	int critical_value = 1 << bootstrap_table[rail].bit_count;

	return value < critical_value;
}
bool find_bootstrap_by_rail(uint8_t rail, bootstrap_mapping_register *result)
{
	CHECK_NULL_ARG_WITH_RETURN(result, false);

	if (rail >= get_strap_index_max()) {
		return false;
	}

	*result = bootstrap_table[rail];
	return true;
}
bool get_bootstrap_change_drive_level(int rail, int *drive_level)
{
	CHECK_NULL_ARG_WITH_RETURN(drive_level, false);

	bootstrap_mapping_register bootstrap_item;
	if (!find_bootstrap_by_rail((uint8_t)rail, &bootstrap_item)) {
		LOG_ERR("Can't find strap_item by rail index: %d", rail);
		return false;
	}

	*drive_level = bootstrap_item.change_setting_value;
	// LOG_DBG("rail %d, drive_level = %x", rail, *drive_level);
	return true;
}
bool strap_enum_get(uint8_t *name, uint8_t *num)
{
	CHECK_NULL_ARG_WITH_RETURN(name, false);
	CHECK_NULL_ARG_WITH_RETURN(num, false);

	for (int i = 0; i < get_strap_index_max(); i++) {
		if (strcmp(name, bootstrap_table[i].strap_name) == 0) {
			*num = i;
			return true;
		}
	}

	LOG_ERR("invalid rail name %s", name);
	return false;
}
bool set_bootstrap_table_and_user_settings(uint8_t rail, uint8_t *change_setting_value,
					   uint8_t drive_index_level, bool is_perm, bool is_default)
{
	if (rail >= get_strap_index_max())
		return false;

	*change_setting_value = 0;
	for (int i = 0; i < get_strap_index_max(); i++) {
		if (bootstrap_table[i].index == rail) {
			drive_index_level = (is_default) ?
						    bootstrap_table[i].default_setting_value :
						    drive_index_level;
			if (!check_is_bootstrap_setting_value_valid(rail, drive_index_level)) {
				LOG_ERR("hex-value :0x%x is out of range", drive_index_level);
				return false;
			}
			bootstrap_table[i].change_setting_value = drive_index_level;

			// get whole cpld register value to set
			for (int j = 0; j < get_strap_index_max(); j++) {
				if ((bootstrap_table[j].cpld_offsets ==
				     bootstrap_table[i].cpld_offsets) &&
				    (bootstrap_table[j].type == bootstrap_table[i].type)) {
					uint8_t tmp_reverse = 0;
					if (bootstrap_table[j].reverse)
						tmp_reverse = reverse_bits(
							bootstrap_table[j].change_setting_value,
							bootstrap_table[j].bit_count);

					for (int k = 0; k < bootstrap_table[j].bit_count; k++) {
						if (bootstrap_table[j].reverse) {
							if (tmp_reverse & BIT(k))
								*change_setting_value |= BIT(
									k + bootstrap_table[j]
										    .bit_offset);
						} else {
							if (bootstrap_table[j].change_setting_value &
							    BIT(k))
								*change_setting_value |= BIT(
									k + bootstrap_table[j]
										    .bit_offset);
						}
					}
				}
			}

			/*
				save perm parameter to bootstrap_user_settings
				bit 8: not perm(ff); perm(1)
				bit 0: get_bootstrap_change_drive_level -> low(0); high(1)
				ex: 0x0101 -> set high perm; ex: 0x0100 -> set low perm
			*/
			if (is_perm) {
				int drive_level = -1;
				if (!get_bootstrap_change_drive_level(i, &drive_level)) {
					LOG_ERR("Can't get_bootstrap_change_drive_level by rail index: %x",
						i);
					return false;
				}
				bootstrap_user_settings.user_setting_value[i] =
					((drive_level & 0x00FF) | 0x0100);
				bootstrap_user_settings_set(&bootstrap_user_settings);
			}
			return true;
		}
	}

	return false;
}

bool set_bootstrap_val_to_device(uint8_t strap, uint8_t val)
{
	uint8_t type = bootstrap_table[strap].type;

	switch (type) {
	case STRAP_TYPE_CPLD:
		if (!plat_write_cpld(bootstrap_table[strap].cpld_offsets, &val)) {
			return false;
		}
		/* when TEST_STRAP to 0, change MFIO 6 8 10 to INPUT  */
		/* when TEST_STRAP to 1, change MFIO 6 8 10 to OUTPUT */
		if (is_tca6424a_accessible()) {
			if (bootstrap_table[strap].index == STRAP_INDEX_HAMSA_TEST_STRAP_R) {
				if ((val & BIT(bootstrap_table[strap].bit_offset)) == 0) {
					set_hamsa_mfio_6_8_10_input();
				} else {
					set_hamsa_mfio_6_8_10_output();
					set_bootstrap_table_val_to_ioexp();
				}
			} else if (bootstrap_table[strap].index == STRAP_INDEX_MEDHA0_TEST_STRAP) {
				if ((val & BIT(bootstrap_table[strap].bit_offset)) == 0) {
					set_medha0_mfio_6_8_10_input();
				} else {
					set_medha0_mfio_6_8_10_output();
					set_bootstrap_table_val_to_ioexp();
				}
			} else if (bootstrap_table[strap].index == STRAP_INDEX_MEDHA1_TEST_STRAP) {
				if ((val & BIT(bootstrap_table[strap].bit_offset)) == 0) {
					set_medha1_mfio_6_8_10_input();
				} else {
					set_medha1_mfio_6_8_10_output();
					set_bootstrap_table_val_to_ioexp();
				}
			}
		}
		break;
	case STRAP_TYPE_IOEXP_PCA6416A:
		if (is_mb_dc_on()) {
			if (!pca6416a_i2c_write(bootstrap_table[strap].cpld_offsets, &val, 1))
				return false;
		}
		break;
	case STRAP_TYPE_IOEXP_TCA6424A:
		// tca6424a only in EVB
		if (is_tca6424a_accessible()) {
			if (!tca6424a_i2c_write(bootstrap_table[strap].cpld_offsets, &val, 1))
				return false;
		}
		break;
	default:
		LOG_ERR("Invalid bootstrap_table[%d] type: %d", strap, type);
		return false;
	}

	return true;
}

bool bootstrap_user_settings_init(void)
{
	if (bootstrap_user_settings_get(&bootstrap_user_settings) == false) {
		LOG_ERR("get bootstrap user settings fail");
		return false;
	}

	for (int i = 0; i < get_strap_index_max(); i++) {
		uint8_t is_perm = ((bootstrap_user_settings.user_setting_value[i] >> 8) != 0xff) ?
					  true :
					  false;
		if (is_perm) {
			// write bootstrap_table
			uint8_t change_setting_value;
			uint8_t drive_index_level =
				bootstrap_user_settings.user_setting_value[i] & 0xFF;
			if (!set_bootstrap_table_and_user_settings(
				    i, &change_setting_value, drive_index_level, false, false)) {
				LOG_ERR("set bootstrap_table[%2d]:%d failed", i, drive_index_level);
				return false;
			}

			// Read back origin value before write,
			// if different, set flag to True and save index to list
			uint8_t read_back_value = 0;
			uint8_t data = 0;
			if (!plat_read_cpld(bootstrap_table[i].cpld_offsets, &data, 1)) {
				LOG_ERR("Can't read back bootstrap value from cpld for index: %d",
					i);
				continue;
			}
			uint8_t mask = GENMASK(bootstrap_table[i].bit_offset +
						       bootstrap_table[i].bit_count - 1,
					       bootstrap_table[i].bit_offset);
			read_back_value = (data & mask) >> bootstrap_table[i].bit_offset;
			uint8_t tmp_change_setting_value =
				(change_setting_value >> bootstrap_table[i].bit_offset) & 0x01;
			// Check if read-back value is different from written value
			if (read_back_value != tmp_change_setting_value) {
				LOG_WRN("Read back value from cpld is different from change_setting_value for index %d, read back: %d, change_setting_value(bit): %d",
					i, read_back_value, tmp_change_setting_value);
				pre_read_bootstrap_setting_value = 1;
				add_error_bootstrap_index_to_list(bootstrap_table[i].index);
			}
			// write cpld or io-exp
			if (!set_bootstrap_val_to_device(i, change_setting_value))
				LOG_ERR("Can't set bootstrap[%2d]=%02x by user settings", i,
					change_setting_value);

			LOG_INF("set [%2d]%s: %02x", i, bootstrap_table[i].strap_name,
				change_setting_value);
		}
	}

	return true;
}
bool strap_name_get(uint8_t rail, uint8_t **name)
{
	CHECK_NULL_ARG_WITH_RETURN(name, false);

	if (rail >= get_strap_index_max()) {
		*name = NULL;
		return false;
	}

	*name = (uint8_t *)bootstrap_table[rail].strap_name;
	return true;
}
void plat_pldm_sensor_post_load_init(int thread_id)
{
	if (thread_id == TEMP_SENSOR_THREAD_ID) {
		temp_threshold_default_settings_init();
		temp_threshold_user_settings_init();
	}
	LOG_INF("plat_pldm_sensor_post_load init done");
}

bool voltage_command_setting_get(uint8_t rail, uint16_t *vout)
{
	CHECK_NULL_ARG_WITH_RETURN(vout, false);

	if (rail >= VR_RAIL_E_MAX) {
		LOG_ERR("invalid rail %d", rail);
		return false;
	}

	*vout = voltage_command_get.vout[rail];
	return true;
}

uint8_t get_strap_index_max()
{
	return (get_asic_board_id() == ASIC_BOARD_ID_EVB) ? STRAP_INDEX_MAX :
							    STRAP_INDEX_EXCEPT_EVB_MAX;
}

bool plat_set_vr_reg(uint8_t rail, uint8_t reg, uint8_t *data, uint8_t len)
{
	CHECK_NULL_ARG_WITH_RETURN(data, false);

	bool ret = false;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	CHECK_NULL_ARG_WITH_RETURN(cfg, false);

	if ((cfg->pre_sensor_read_hook)) {
		if ((cfg->pre_sensor_read_hook)(cfg, cfg->pre_sensor_read_args) == false) {
			return false;
		}
	};

	if (!plat_i2c_write(cfg->port, cfg->target_addr, reg, data, len)) {
		LOG_ERR("0x%02x write vr reg 0x%02x fail!", sensor_id, reg);
		goto err;
	}

	ret = true;
err:
	if (cfg->post_sensor_read_hook) {
		if (cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL) == false) {
			LOG_ERR("0x%02x read vr reg 0x%02x post hook fail!", sensor_id, reg);
		}
	}
	return ret;
}

int get_vr_page(uint8_t rail)
{
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	CHECK_NULL_ARG_WITH_RETURN(cfg, -1);

	const vr_pre_proc_arg *pre_sensor_read_args = cfg->pre_sensor_read_args;
	CHECK_NULL_ARG_WITH_RETURN(pre_sensor_read_args, -1);
	return pre_sensor_read_args->vr_page;
}

int set_vr_mp29816a_reg(uint8_t rail, uint16_t *set_value, uint8_t set_reg)
{
	CHECK_NULL_ARG_WITH_RETURN(set_value, false);

	int ret = -1;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	if (cfg == NULL) {
		LOG_ERR("Failed to get sensor config for sensor 0x%x", sensor_id);
		return -1;
	}

	if (cfg->pre_sensor_read_hook) {
		if (!cfg->pre_sensor_read_hook(cfg, cfg->pre_sensor_read_args)) {
			LOG_ERR("sensor id: 0x%x pre-read fail", sensor_id);
			goto err;
		}
	}

	switch (set_reg) {
	case UVP_THRESHOLD:
		if (!mp29816a_set_uvp_threshold(cfg, set_value)) {
			LOG_ERR("The VR mp29816a uvp threshold setting failed");
			goto err;
		}
		break;
	case TOTAL_OCP:
		if (!mp29816a_set_total_ocp(cfg, set_value)) {
			LOG_ERR("The VR mp29816a total ocp setting failed");
			goto err;
		}
		break;
	case OVP_2_ACTION:
		if (!mp29816a_set_ovp_2_action(cfg, set_value)) {
			LOG_ERR("The VR mp29816a ovp 2 action setting failed");
			goto err;
		}
		break;
	case OVP_1:
		if (!mp29816a_set_ovp_1(cfg, set_value)) {
			LOG_ERR("The VR mp29816a ovp 1 setting failed");
			goto err;
		}
		break;
	case VOUT_MAX:
		if (!mp29816a_set_vout_max(cfg, rail, set_value)) {
			LOG_ERR("The VR mp29816a vout max setting failed");
			goto err;
		}
		break;
	default:
		LOG_ERR("Unsupport VR mp29816a setting reg (0x%x)", set_reg);
		goto err;
	}
	ret = 0;
err:
	if (cfg->post_sensor_read_hook) {
		if (cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL) == false) {
			LOG_ERR("sensor id: 0x%x post-read fail", sensor_id);
		}
	}
	return ret;
}

int get_vr_mp29816a_reg(uint8_t rail, uint16_t *get_data, uint8_t get_reg)
{
	CHECK_NULL_ARG_WITH_RETURN(get_data, false);

	int ret = -1;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	if (cfg == NULL) {
		LOG_ERR("Failed to get sensor config for sensor 0x%x", sensor_id);
		return false;
	}
	if (cfg->pre_sensor_read_hook) {
		if (!cfg->pre_sensor_read_hook(cfg, cfg->pre_sensor_read_args)) {
			LOG_ERR("sensor id: 0x%x pre-read fail", sensor_id);
			goto err;
		}
	}

	switch (get_reg) {
	case UVP:
		if (!mp29816a_get_uvp(cfg, get_data)) {
			LOG_ERR("The VR mp29816a uvp threshold setting failed");
			goto err;
		}
		break;
	case VOUT_MAX:
		if (!mp29816a_get_vout_max(cfg, rail, get_data)) {
			LOG_ERR("The VR mp29816a vout max setting failed");
			goto err;
		}
		break;
	case VOUT_COMMAND:
		if (!mp29816a_get_vout_command(cfg, rail, get_data)) {
			LOG_ERR("The VR mp29816a vout max setting failed");
			goto err;
		}
		break;
	case VOUT_OFFSET:
		if (!mp29816a_get_vout_offset(cfg, get_data)) {
			LOG_ERR("The VR mp29816a vout offset setting failed");
			goto err;
		}
		break;
	case TOTAL_OCP:
		if (!mp29816a_get_total_ocp(cfg, get_data)) {
			LOG_ERR("The VR mp29816a total ocp setting failed");
			goto err;
		}
		break;
	case OVP_1:
		if (!mp29816a_get_ovp_1(cfg, get_data)) {
			LOG_ERR("The VR mp29816a ovp 1 setting failed");
			goto err;
		}
		break;
	case OVP_2:
		if (!mp29816a_get_ovp_2(cfg, get_data)) {
			LOG_ERR("The VR mp29816a ovp 2 setting failed");
			goto err;
		}
		break;
	default:
		LOG_ERR("Unsupport VR mp29816a getting reg (0x%x)", get_reg);
		goto err;
	}

	ret = 0;
err:
	if (cfg->post_sensor_read_hook) {
		if (cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL) == false) {
			LOG_ERR("sensor id: 0x%x post-read fail", sensor_id);
		}
	}
	return ret;
}

int get_vr_mp2971_reg(uint8_t rail, uint16_t *get_data, uint8_t get_reg)
{
	CHECK_NULL_ARG_WITH_RETURN(get_data, false);

	int ret = -1;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	if (cfg == NULL) {
		LOG_ERR("Failed to get sensor config for sensor 0x%x", sensor_id);
		return false;
	}
	if (cfg->pre_sensor_read_hook) {
		if (!cfg->pre_sensor_read_hook(cfg, cfg->pre_sensor_read_args)) {
			LOG_ERR("sensor id: 0x%x pre-read fail", sensor_id);
			goto err;
		}
	}

	vr_pre_proc_arg *pre_proc_args = (vr_pre_proc_arg *)cfg->pre_sensor_read_args;

	switch (get_reg) {
	case UVP:
		if (!mp2971_get_uvp(cfg, pre_proc_args->vr_page, get_data)) {
			LOG_ERR("The VR mp2971 uvp threshold setting failed");
			goto err;
		}
		break;
	case VOUT_MAX:
		if (!mp2971_get_vout_max(cfg, pre_proc_args->vr_page, get_data)) {
			LOG_ERR("The VR mp2971 vout max setting failed");
			goto err;
		}
		break;
	case VOUT_COMMAND:
		if (!mp2971_get_vout_command(cfg, pre_proc_args->vr_page, get_data)) {
			LOG_ERR("The VR mp2971 vout max setting failed");
			goto err;
		}
		break;
	case VOUT_OFFSET:
		if (!mp2971_get_vout_offset(cfg, pre_proc_args->vr_page, get_data)) {
			LOG_ERR("The VR mp2971 vout offset setting failed");
			goto err;
		}
		break;
	case TOTAL_OCP:
		if (!mp2971_get_total_ocp(cfg, pre_proc_args->vr_page, get_data)) {
			LOG_ERR("The VR mp2971 total ocp setting failed");
			goto err;
		}
		break;
	case OVP_1:
		if (!mp2971_get_ovp_1(cfg, pre_proc_args->vr_page, get_data)) {
			LOG_ERR("The VR mp2971 ovp 1 setting failed");
			goto err;
		}
		break;
	case OVP_2:
		if (!mp2971_get_ovp_2(cfg, pre_proc_args->vr_page, get_data)) {
			LOG_ERR("The VR mp2971 ovp 1 setting failed");
			goto err;
		}
		break;

	case OVP_2_ACTION: {
		uint8_t mode = OVP2_ACTION_UNKNOWN;

		if (!mp2971_get_ovp2_action_mode(cfg, pre_proc_args->vr_page, &mode)) {
			LOG_ERR("The VR mp2971 ovp2 action mode read failed");
			goto err;
		}

		/* Return mode via get_data for shell/UI:
		* 0: NO_ACTION, 1: LATCH_OFF, 0xFF: UNKNOWN
		*/
		*get_data = (uint16_t)mode;
		break;
	}
	default:
		LOG_ERR("Unsupport VR mp2971 setting reg (%x)", cfg->type);
		goto err;
	}

	ret = 0;
err:
	if (cfg->post_sensor_read_hook) {
		if (cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL) == false) {
			LOG_ERR("sensor id: 0x%x post-read fail", sensor_id);
		}
	}
	return ret;
}

int set_vr_mp2971_reg(uint8_t rail, uint16_t *set_data, uint8_t set_reg)
{
	CHECK_NULL_ARG_WITH_RETURN(set_data, false);

	int ret = -1;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	if (cfg == NULL) {
		LOG_ERR("Failed to set sensor config for sensor 0x%x", sensor_id);
		return false;
	}
	if (cfg->pre_sensor_read_hook) {
		if (!cfg->pre_sensor_read_hook(cfg, cfg->pre_sensor_read_args)) {
			LOG_ERR("sensor id: 0x%x pre-read fail", sensor_id);
			goto err;
		}
	}

	vr_pre_proc_arg *pre_proc_args = (vr_pre_proc_arg *)cfg->pre_sensor_read_args;

	switch (set_reg) {
	case UVP_THRESHOLD:
		if (!mp2971_set_uvp_threshold(cfg, pre_proc_args->vr_page, set_data)) {
			LOG_ERR("The VR mp2971 uvp threshold setting failed");
			goto err;
		}
		break;
	case VOUT_MAX:
		if (!mp2971_set_vout_max(cfg, pre_proc_args->vr_page, set_data)) {
			LOG_ERR("The VR mp2971 vout max setting failed");
			goto err;
		}
		break;
	case VOUT_COMMAND:
		if (!mp2971_set_vout_command(cfg, pre_proc_args->vr_page, set_data)) {
			LOG_ERR("The VR mp2971 vout max setting failed");
			goto err;
		}
		break;
	case TOTAL_OCP:
		if (!mp2971_set_total_ocp(cfg, pre_proc_args->vr_page, *set_data)) {
			LOG_ERR("The VR mp2971 total ocp setting failed");
			goto err;
		}
		break;
	case OVP_2_ACTION: {
		uint8_t mode;

		/* interpret user input:
		* 0 -> NO_ACTION
		* 1 -> LATCH_OFF
		*/
		if (*set_data == 0) {
			mode = OVP2_ACTION_NO_ACTION;
		} else if (*set_data == 1) {
			mode = OVP2_ACTION_LATCH_OFF;
		} else {
			LOG_ERR("Invalid OVP2 action mode=%u (expect 0 or 1)", *set_data);
			goto err;
		}

		if (!mp2971_set_ovp2_action_mode(cfg, pre_proc_args->vr_page, &mode)) {
			LOG_ERR("The VR mp2971 ovp2 action mode set failed");
			goto err;
		}
		break;
	}
	case OVP_1:
		if (!mp2971_set_ovp_1(cfg, pre_proc_args->vr_page, set_data)) {
			LOG_ERR("The VR mp2971 ovp 1 setting failed");
			goto err;
		}
		break;
	case DIV_EN:
		if (!mp2971_set_thres_div_en(cfg, pre_proc_args->vr_page, set_data)) {
			LOG_ERR("The VR mp2971 gain setting failed");
			goto err;
		}
		break;
	default:
		LOG_ERR("Unsupport VR mp2971 setting reg (%x)", set_reg);
		goto err;
	}

	ret = 0;
err:
	if (cfg->post_sensor_read_hook) {
		if (cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL) == false) {
			LOG_ERR("sensor id: 0x%x post-read fail", sensor_id);
		}
	}
	return ret;
}

void set_delta_ubc_time_of_vout_rise()
{
	uint8_t ubc_module = get_ubc_module();
	const uint8_t sensor_ids[2] = {
		SENSOR_NUM_UBC1_P12V_VOLT_V,
		SENSOR_NUM_UBC2_P12V_VOLT_V,
	};

	if (ubc_module == UBC_MODULE_DELTA) {
		for (int i = 0; i < ARRAY_SIZE(sensor_ids); i++) {
			uint8_t id = sensor_ids[i];
			const sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(id);
			if (!cfg) {
				LOG_ERR("DELTA UBC vout rising init: sensor cfg not found (sensor_id=0x%02X)",
					id);
				return;
			}

			uint8_t bus = cfg->port;
			uint8_t addr = cfg->target_addr;

			uint8_t write_data[2] = { 0 };
			/* read  vout rising time first, if it's 0x0078, just skip*/
			if (!plat_i2c_read(bus, addr, 0x61, write_data, 2)) {
				LOG_ERR("UBC(id=0x%02X bus=%u addr=0x%02X): read 0x61 failed", id,
					bus, addr);
				return;
			}
			if (write_data[0] == 0x78 && write_data[1] == 0x00) {
				LOG_INF("UBC vout rising time already set, skip setting. vout_rise: 0x%02X%02X, bus: %d, address: 0x%x",
					write_data[0], write_data[1], bus, addr);
				continue;
			}

			/* remove protection: reg 0x10 = 0x00 */
			write_data[0] = 0x00;

			if (!plat_i2c_write(bus, addr, 0x10, &write_data[0], 1)) {
				LOG_ERR("UBC(id=0x%02X bus=%u addr=0x%02X): write 0x10 failed", id,
					bus, addr);
				return;
			}
			LOG_INF("remove UBC protection bus: %d, address: 0x%x", bus, addr);
			/* set vout rising time: reg 0x61 = 0x78 0x00 */
			write_data[0] = 0x78;
			write_data[1] = 0x00;

			if (!plat_i2c_write(bus, addr, 0x61, write_data, 2)) {
				LOG_ERR("UBC(id=0x%02X bus=%u addr=0x%02X): write 0x51 failed", id,
					bus, addr);
				return;
			}
			LOG_INF("set UBC vout rising time bus: %d, address: 0x%x", bus, addr);
			/* Save command's (Reg 0x61) data to OTP */
			write_data[0] = 0x61;

			if (!plat_i2c_write(bus, addr, 0x17, write_data, 1)) {
				LOG_ERR("UBC(id=0x%02X bus=%u addr=0x%02X): write 0x4F failed", id,
					bus, addr);
				return;
			}
			LOG_INF("save UBC command bus: %d, address: 0x%x", bus, addr);
		}
	}
}
uint8_t get_emc1413_cache_status(uint8_t idx)
{
	uint8_t const cache_status[4] = { emc1413_cache_status_0, emc1413_cache_status_1,
					  emc1413_cache_status_2, emc1413_cache_status_3 };
	if (idx > 3) {
		LOG_ERR("Invalid emc1413 cache status index %u", idx);
		return 0;
	}
	return cache_status[idx];
}

bool get_pre_read_bootstrap_setting_value()
{
	return pre_read_bootstrap_setting_value;
}

uint8_t get_error_bootstrap_index_list(uint8_t index)
{
	return error_bootstrap_setting_value_index[index];
}

static uint8_t svs_flag = 1; // 1: enable, 0: disable
uint8_t get_svs_flag()
{
	return svs_flag;
}

bool set_svs_flag(uint8_t flag, bool is_perm)
{
	svs_flag = flag;

	if (is_perm) {
		svs_flag_user_settings.svs_flag_user_setting_value = (svs_flag ? 0x01 : 0x00);

		if (!set_user_settings_svs_flag_to_eeprom(&svs_flag_user_settings,
							  sizeof(svs_flag_user_settings))) {
			LOG_ERR("Failed to write svs_flag to eeprom error");
			return false;
		}
	}
	return true;
}
static uint8_t svs_asic_voltage_flag = 1; // 1: enable, 0: block
uint8_t get_svs_asic_voltage_flag()
{
	return svs_asic_voltage_flag;
}

void set_svs_asic_voltage_flag(uint8_t flag)
{
	svs_asic_voltage_flag = flag;
}
bool vr_vout_default_settings_init(void)
{
	for (int i = 0; i < VR_RAIL_E_MAX; i++) {
		if ((get_asic_board_id() == ASIC_BOARD_ID_EVB) &&
		    (i == VR_RAIL_E_P3V3_OSFP_VOLT_V)) {
			voltage_command_get.vout[i] = 0xffff;
			continue; // skip osfp p3v3 on AEGIS BD
		}
		uint16_t vout = 0;
		if (!plat_get_vout_command(i, &vout)) {
			LOG_ERR("Can't find vout default by rail index: %d", i);
			return false;
		}
		voltage_command_get.vout[i] = vout;
	}
	return true;
}

bool plat_get_get_vout_offset(uint8_t rail, uint16_t *vout_offset)
{
	CHECK_NULL_ARG_WITH_RETURN(vout_offset, false);

	bool ret = false;
	uint8_t sensor_id = vr_rail_table[rail].sensor_id;
	sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(sensor_id);
	if (cfg == NULL) {
		LOG_ERR("Failed to get sensor config for sensor 0x%x", sensor_id);
		return false;
	}
	vr_pre_proc_arg *pre_proc_args = (vr_pre_proc_arg *)cfg->pre_sensor_read_args;

	if (cfg->pre_sensor_read_hook) {
		if (!cfg->pre_sensor_read_hook(cfg, cfg->pre_sensor_read_args)) {
			LOG_ERR("sensor id: 0x%x pre-read fail", sensor_id);
			goto err;
		}
	}

	switch (cfg->type) {
	case sensor_dev_mp29816a:
		if (!mp29816a_get_vout_offset(cfg, vout_offset)) {
			LOG_ERR("The VR MPS29816a vout setting failed");
			goto err;
		}
		break;
	case sensor_dev_mp2971:
		if (!mp2971_get_vout_offset(cfg, pre_proc_args->vr_page, vout_offset)) {
			LOG_ERR("The VR MPS2971 vout setting failed");
			goto err;
		}
		break;
	case sensor_dev_raa228249:
		if (!raa228249_get_vout_offset(cfg, vout_offset)) {
			LOG_ERR("The VR RAA228249 vout setting failed");
			goto err;
		}
		break;
	default:
		LOG_ERR("Unsupport VR type(%x)", cfg->type);
		goto err;
	}

	ret = true;
err:
	if (cfg->post_sensor_read_hook) {
		if (cfg->post_sensor_read_hook(cfg, cfg->post_sensor_read_args, NULL) == false) {
			LOG_ERR("sensor id: 0x%x post-read fail", sensor_id);
		}
	}
	return ret;
}
bool vr_vout_offset_get_init(void)
{
	for (int i = 0; i < VR_RAIL_E_P3V3_OSFP_VOLT_V; i++) {
		uint16_t vout_offset = 0;
		if (!plat_get_get_vout_offset(i, &vout_offset)) {
			LOG_ERR("Can't find vout default by rail index: %d", i);
			vr_offset_init.vout_offset[i] = 0;
			continue;
		}
		vr_offset_init.vout_offset[i] = vout_offset;
		LOG_INF("init rail %d, vout_offset = 0x%04x", i, vout_offset);
	}
	return true;
}
bool voltage_offset_get(uint8_t rail, uint16_t *vout_offset)
{
	CHECK_NULL_ARG_WITH_RETURN(vout_offset, false);

	if (rail >= VR_RAIL_E_P3V3_OSFP_VOLT_V) {
		LOG_ERR("invalid rail %d", rail);
		return false;
	}

	*vout_offset = vr_offset_init.vout_offset[rail];
	return true;
}
bool plat_ubc_otw_otp_init(void)
{
	uint8_t ubc_module = get_ubc_module();

	switch (ubc_module) {
	case UBC_MODULE_DELTA:
	case UBC_MODULE_LUXSHARE: {
		const uint8_t sensor_ids[2] = {
			SENSOR_NUM_UBC1_P12V_TEMP_C,
			SENSOR_NUM_UBC2_P12V_TEMP_C,
		};

		for (int i = 0; i < ARRAY_SIZE(sensor_ids); i++) {
			uint8_t id = sensor_ids[i];
			const sensor_cfg *cfg = get_sensor_cfg_by_sensor_id(id);
			if (!cfg) {
				LOG_ERR("UBC otp init: sensor cfg not found (sensor_id=0x%02X)",
					id);
				continue;
			}

			uint8_t bus = cfg->port;
			uint8_t addr = cfg->target_addr;

			uint8_t read_data[2] = { 0 };
			const uint8_t otw_expect[2] = { 0x76, 0x00 };
			const uint8_t otp_expect[2] = { 0x7D, 0x00 };
			bool need_set_otw = false;
			bool need_set_otp = false;
			bool otw_write_ok = true;
			bool otp_write_ok = true;

			if (!plat_i2c_read(bus, addr, 0x51, read_data, 2)) {
				LOG_ERR("UBC(id=0x%02X bus=%u addr=0x%02X): read 0x51 failed", id,
					bus, addr);
				continue;
			}
			need_set_otw =
				(read_data[0] != otw_expect[0]) || (read_data[1] != otw_expect[1]);

			if (!plat_i2c_read(bus, addr, 0x4F, read_data, 2)) {
				LOG_ERR("UBC(id=0x%02X bus=%u addr=0x%02X): read 0x4F failed", id,
					bus, addr);
				continue;
			}
			need_set_otp =
				(read_data[0] != otp_expect[0]) || (read_data[1] != otp_expect[1]);

			if (!need_set_otw && !need_set_otp) {
				LOG_INF("UBC(id=0x%02X bus=%u addr=0x%02X): OTW/OTP already matched, skip",
					id, bus, addr);
				continue;
			}

			/* remove protection before programming OTP/OTW registers */
			uint8_t unlock = 0x00;
			if (!plat_i2c_write(bus, addr, 0x10, &unlock, 1)) {
				LOG_ERR("UBC(id=0x%02X bus=%u addr=0x%02X): write 0x10 failed", id,
					bus, addr);
				continue;
			}

			if (need_set_otw) {
				uint8_t write_data[2] = { otw_expect[0], otw_expect[1] };
				if (!plat_i2c_write(bus, addr, 0x51, write_data, 2)) {
					LOG_ERR("UBC(id=0x%02X bus=%u addr=0x%02X): write 0x51 failed",
						id, bus, addr);
					otw_write_ok = false;
				}
			}

			if (need_set_otp) {
				uint8_t write_data[2] = { otp_expect[0], otp_expect[1] };
				if (!plat_i2c_write(bus, addr, 0x4F, write_data, 2)) {
					LOG_ERR("UBC(id=0x%02X bus=%u addr=0x%02X): write 0x4F failed",
						id, bus, addr);
					otp_write_ok = false;
				}
			}

			if (!otw_write_ok || !otp_write_ok) {
				LOG_WRN("UBC(id=0x%02X bus=%u addr=0x%02X): OTW%s OTP%s", id, bus,
					addr,
					need_set_otw ?
						(otw_write_ok ? " updated" : " update failed") :
						" kept",
					need_set_otp ?
						(otp_write_ok ? " updated" : " update failed") :
						" kept");
				continue;
			}

			LOG_INF("UBC(id=0x%02X bus=%u addr=0x%02X): OTW%s OTP%s", id, bus, addr,
				need_set_otw ? " updated" : " kept",
				need_set_otp ? " updated" : " kept");
		}
		break;
	}
	default:
		LOG_INF("ubc otw/otp init: skip (unsupported ubc_module=%u)", ubc_module);
		return true;
	}
	return true;
}
