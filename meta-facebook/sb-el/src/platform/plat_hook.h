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

#ifndef PLAT_HOOK_H
#define PLAT_HOOK_H

#include "sensor.h"

#define VR_MAX_NUM 14
#define VR_MUTEX_LOCK_TIMEOUT_MS 1000

#include "plat_pldm_sensor.h"

enum VR_INDEX_E {
	VR_INDEX_E_1 = 0,
	VR_INDEX_E_2,
	VR_INDEX_E_3,
	VR_INDEX_E_4,
	VR_INDEX_E_5,
	VR_INDEX_E_6,
	VR_INDEX_E_7,
	VR_INDEX_E_8,
	VR_INDEX_E_9,
	VR_INDEX_E_10,
	VR_INDEX_E_11,
	VR_INDEX_E_12,
	VR_INDEX_E_13,
	VR_INDEX_E_14, // P3V3 OSFP
	VR_INDEX_MAX,
};

enum VR_RAIL_E {
	VR_RAIL_E_ASIC_P0V75_NUWA0_VDD = 0,
	VR_RAIL_E_ASIC_P0V75_NUWA1_VDD,
	VR_RAIL_E_ASIC_P0V9_OWL_E_TRVDD,
	VR_RAIL_E_ASIC_P0V75_OWL_E_TRVDD,
	VR_RAIL_E_ASIC_P0V75_MAX_M_VDD,
	VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM1357,
	VR_RAIL_E_ASIC_P0V75_OWL_E_VDD,
	VR_RAIL_E_ASIC_P0V4_VDDQL_HBM1357,
	VR_RAIL_E_ASIC_P1V05_VDDC_HBM1357,
	VR_RAIL_E_ASIC_P1V8_VPP_HBM1357,
	VR_RAIL_E_ASIC_P0V9_VDDQ_HBM1357,
	VR_RAIL_E_ASIC_P0V85_HAMSA_VDD,
	VR_RAIL_E_ASIC_P0V75_MAX_N_VDD,
	VR_RAIL_E_ASIC_P0V8_HAMSA_AVDD_PCIE,
	VR_RAIL_E_ASIC_P0V9_VDDQ_HBM0246,
	VR_RAIL_E_ASIC_P1V2_HAMSA_VDDHRXTX_PCIE,
	VR_RAIL_E_ASIC_P1V05_VDDC_HBM0246,
	VR_RAIL_E_ASIC_P1V8_VPP_HBM0246,
	VR_RAIL_E_ASIC_P0V4_VDDQL_HBM0246,
	VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM0246,
	VR_RAIL_E_ASIC_P0V75_OWL_W_VDD,
	VR_RAIL_E_ASIC_P0V75_MAX_S_VDD,
	VR_RAIL_E_ASIC_P0V9_OWL_W_TRVDD,
	VR_RAIL_E_ASIC_P0V75_OWL_W_TRVDD,
	VR_RAIL_E_P3V3_OSFP_VOLT_V,
	VR_RAIL_E_MAX,
};

enum UBC_VR_RAIL_E {
	UBC_VR_RAIL_E_UBC1,
	UBC_VR_RAIL_E_UBC2,
	UBC_VR_RAIL_E_ASIC_P0V75_NUWA0_VDD,
	UBC_VR_RAIL_E_ASIC_P0V75_NUWA1_VDD,
	UBC_VR_RAIL_E_ASIC_P0V9_OWL_E_TRVDD,
	UBC_VR_RAIL_E_ASIC_P0V75_OWL_E_TRVDD,
	UBC_VR_RAIL_E_ASIC_P0V75_MAX_M_VDD,
	UBC_VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM1357,
	UBC_VR_RAIL_E_ASIC_P0V75_OWL_E_VDD,
	UBC_VR_RAIL_E_ASIC_P0V4_VDDQL_HBM1357,
	UBC_VR_RAIL_E_ASIC_P1V05_VDDC_HBM1357,
	UBC_VR_RAIL_E_ASIC_P1V8_VPP_HBM1357,
	UBC_VR_RAIL_E_ASIC_P0V9_VDDQ_HBM1357,
	UBC_VR_RAIL_E_ASIC_P0V85_HAMSA_VDD,
	UBC_VR_RAIL_E_ASIC_P0V75_MAX_N_VDD,
	UBC_VR_RAIL_E_ASIC_P0V8_HAMSA_AVDD_PCIE,
	UBC_VR_RAIL_E_ASIC_P0V9_VDDQ_HBM0246,
	UBC_VR_RAIL_E_ASIC_P1V2_HAMSA_VDDHRXTX_PCIE,
	UBC_VR_RAIL_E_ASIC_P1V05_VDDC_HBM0246,
	UBC_VR_RAIL_E_ASIC_P1V8_VPP_HBM0246,
	UBC_VR_RAIL_E_ASIC_P0V4_VDDQL_HBM0246,
	UBC_VR_RAIL_E_ASIC_P0V75_VDDPHY_HBM0246,
	UBC_VR_RAIL_E_ASIC_P0V75_OWL_W_VDD,
	UBC_VR_RAIL_E_ASIC_P0V75_MAX_S_VDD,
	UBC_VR_RAIL_E_ASIC_P0V9_OWL_W_TRVDD,
	UBC_VR_RAIL_E_ASIC_P0V75_OWL_W_TRVDD,
	UBC_VR_RAIL_E_P3V3_OSFP,
	UBC_VR_RAIL_E_MAX,
};

enum VR_STAUS_E {
	VR_STAUS_E_STATUS_BYTE = 0,
	VR_STAUS_E_STATUS_WORD,
	VR_STAUS_E_STATUS_VOUT,
	VR_STAUS_E_STATUS_IOUT,
	VR_STAUS_E_STATUS_INPUT,
	VR_STAUS_E_STATUS_TEMPERATURE,
	VR_STAUS_E_STATUS_CML,
	VR_STAUS_E_MAX,
};

enum STRAP_TYPE_E {
	STRAP_TYPE_CPLD = 0,
	STRAP_TYPE_GPIO,
	STRAP_TYPE_IOEXP_PCA6416A,
	STRAP_TYPE_IOEXP_TCA6424A,
	STRAP_TYPE_IOEXP_TCAL6408R,
	STRAP_TYPE_MAX,
};

enum PLAT_STRAP_INDEX_E {
	STRAP_INDEX_HAMSA_TEST_STRAP_R = 0,
	STRAP_INDEX_HAMSA_LS_STRAP_0,
	STRAP_INDEX_HAMSA_LS_STRAP_1,
	STRAP_INDEX_HAMSA_CRM_STRAP_0,
	STRAP_INDEX_HAMSA_CRM_STRAP_1,
	STRAP_INDEX_HAMSA_MFIO7,
	STRAP_INDEX_HAMSA_MFIO9,
	STRAP_INDEX_HAMSA_MFIO11,
	STRAP_INDEX_HAMSA_MFIO17,
	STRAP_INDEX_HAMSA_MFIO18,
	STRAP_INDEX_HAMSA_CORE_TAP_CTRL_L,
	STRAP_INDEX_HAMSA_TRI_L,
	STRAP_INDEX_HAMSA_ATPG_MODE_L,
	STRAP_INDEX_HAMSA_DFT_TAP_EN_L,
	STRAP_INDEX_FM_JTAG_HAMSA_JTCE_0_3,
	STRAP_INDEX_NUWA0_TEST_STRAP,
	STRAP_INDEX_NUWA0_CRM_STRAP_0,
	STRAP_INDEX_NUWA0_CRM_STRAP_1,
	STRAP_INDEX_NUWA0_CHIP_STRAP_0,
	STRAP_INDEX_NUWA0_CHIP_STRAP_1,
	STRAP_INDEX_NUWA0_CORE_TAP_CTRL_PLD_L,
	STRAP_INDEX_NUWA0_TRI_L,
	STRAP_INDEX_NUWA0_ATPG_MODE_L,
	STRAP_INDEX_NUWA0_DFT_TAP_EN_PLD_L,
	STRAP_INDEX_NUWA1_TEST_STRAP,
	STRAP_INDEX_NUWA1_CRM_STRAP_0,
	STRAP_INDEX_NUWA1_CRM_STRAP_1,
	STRAP_INDEX_NUWA1_CHIP_STRAP_0,
	STRAP_INDEX_NUWA1_CHIP_STRAP_1,
	STRAP_INDEX_NUWA1_CORE_TAP_CTRL_PLD_L,
	STRAP_INDEX_NUWA1_TRI_L,
	STRAP_INDEX_NUWA1_ATPG_MODE_L,
	STRAP_INDEX_NUWA1_DFT_TAP_EN_PLD_L,
	STRAP_INDEX_FM_JTAG_NUWA0_JTCE_0_2,
	STRAP_INDEX_FM_JTAG_NUWA1_JTCE_0_2,
	STRAP_INDEX_PLD_OWL_E_DFT_TAP_EN_L,
	STRAP_INDEX_PLD_OWL_E_CORE_TAP_CTRL_L,
	STRAP_INDEX_PLD_OWL_E_PAD_TRI_L,
	STRAP_INDEX_PLD_OWL_E_ATPG_MODE_L,
	STRAP_INDEX_PLD_OWL_W_DFT_TAP_EN_L,
	STRAP_INDEX_PLD_OWL_W_CORE_TAP_CTRL_L,
	STRAP_INDEX_PLD_OWL_W_PAD_TRI_L,
	STRAP_INDEX_PLD_OWL_W_ATPG_MODE_L,
	STRAP_INDEX_OWL_E_JTAG_MUX_PLD_SEL_00,
	STRAP_INDEX_OWL_E_JTAG_MUX_PLD_SEL_01,
	STRAP_INDEX_OWL_E_JTAG_MUX_PLD_SEL_02,
	STRAP_INDEX_OWL_E_JTAG_MUX_PLD_SEL_03,
	STRAP_INDEX_OWL_W_JTAG_MUX_PLD_SEL_0_3,
	STRAP_INDEX_OWL_E_UART_MUX_PLD_SEL_0_2,
	STRAP_INDEX_OWL_W_UART_MUX_PLD_SEL_0_2,
	STRAP_INDEX_OWL_E_DVT_ENABLE,
	STRAP_INDEX_OWL_W_DVT_ENABLE,
	STRAP_INDEX_NUWA1_STANDALONE_MODE_R,
	STRAP_INDEX_NUWA0_STANDALONE_MODE_R,
	STRAP_INDEX_OWL_E_BOOT_SOURCE_0_7,
	STRAP_INDEX_OWL_W_BOOT_SOURCE_0_7,
	STRAP_INDEX_EXCEPT_EVB_MAX,
	STRAP_INDEX_HAMSA_MFIO6 = STRAP_INDEX_EXCEPT_EVB_MAX,
	STRAP_INDEX_HAMSA_MFIO8,
	STRAP_INDEX_HAMSA_MFIO10,
	STRAP_INDEX_NUWA0_MFIO6,
	STRAP_INDEX_NUWA0_MFIO8,
	STRAP_INDEX_NUWA0_MFIO10,
	STRAP_INDEX_NUWA1_MFIO6,
	STRAP_INDEX_NUWA1_MFIO8,
	STRAP_INDEX_NUWA1_MFIO10,
	STRAP_INDEX_MAX,
};

typedef struct vr_vout_range_user_settings_struct {
	uint16_t default_vout_max[VR_RAIL_E_MAX];
	uint16_t default_vout_min[VR_RAIL_E_MAX];
	uint16_t change_vout_max[VR_RAIL_E_MAX];
	uint16_t change_vout_min[VR_RAIL_E_MAX];
} vr_vout_range_user_settings_struct;
typedef struct vr_vout_user_settings_struct {
	uint16_t vout[VR_RAIL_E_MAX];
} vr_vout_user_settings_struct;
extern vr_vout_user_settings_struct vr_vout_user_settings;

typedef struct vr_vout_offset {
	uint16_t vout_offset[VR_RAIL_E_MAX]; // Support all VR rails
} vr_vout_offset;

typedef struct {
	int16_t value;
	uint8_t valid;
} voffset_entry_t;

typedef struct {
	voffset_entry_t voffset_mmc[VR_RAIL_E_MAX];
} vr_voffset_mmc_user_settings_struct;

typedef struct vr_voffset_mmc_command_get_struct {
	int16_t voffset_mmc[VR_RAIL_E_MAX];
} vr_voffset_mmc_command_get_struct;

extern vr_voffset_mmc_command_get_struct vr_voffset_mmc_command_get;
extern vr_voffset_mmc_user_settings_struct vr_voffset_mmc_user_settings;

typedef struct vr_mapping_status {
	uint8_t index;
	uint16_t pmbus_reg;
	uint8_t *vr_status_name;
} vr_mapping_status;

typedef struct _vr_pre_proc_arg {
	void *mutex;
	uint8_t vr_page;
} vr_pre_proc_arg;

typedef struct vr_mapping_sensor {
	uint8_t index;
	uint8_t sensor_id;
	uint8_t *sensor_name;
	int peak_value;
} vr_mapping_sensor;

extern vr_mapping_sensor vr_rail_table[];

typedef struct bootstrap_mapping_register {
	uint8_t index;
	uint8_t type;
	uint8_t cpld_offsets;
	uint8_t *strap_name;
	uint8_t bit_offset;
	uint8_t bit_count;
	uint8_t default_setting_value;
	uint8_t change_setting_value;
	bool reverse;
} bootstrap_mapping_register;

typedef struct bootstrap_user_settings_struct {
	uint16_t user_setting_value[STRAP_INDEX_MAX];
} bootstrap_user_settings_struct;
extern bootstrap_user_settings_struct bootstrap_user_settings;
extern const uint8_t dbb_bootstrap_settings[STRAP_INDEX_EXCEPT_EVB_MAX];

typedef struct svs_voltage_range_user_settings_struct {
	uint16_t vout_max[2];
	uint16_t vout_min[2];
} svs_voltage_range_user_settings_struct;

extern svs_voltage_range_user_settings_struct svs_voltage_range_command_get;
extern svs_voltage_range_user_settings_struct svs_voltage_range_user_settings;

extern vr_vout_range_user_settings_struct vout_range_user_settings;
extern mp2971_init_arg mp2971_init_args[];

// vr test mode
enum VR_MP29816_REG_E {
	UVP_THRESHOLD = 0,
	UVP,
	VOUT_MAX,
	VOUT_COMMAND,
	VOUT_OFFSET,
	TOTAL_OCP,
	OVP_1,
	OVP_2,
	OVP_2_ACTION,
	DIV_EN,
	VR_MP29816_SET_REG_MAX,
};

#define OVP2_ACTION_NO_ACTION 0x00 /* 2'b00 */
#define OVP2_ACTION_LATCH_OFF 0x01 /* 2'b01 */
#define OVP2_ACTION_UNKNOWN 0xFF

#define VOFFSET_MMC_INVALID_VALUE 0

//  vr & ubc sensor
bool pre_vr_read(sensor_cfg *cfg, void *args);
bool post_vr_read(sensor_cfg *cfg, void *args, int *const reading);
bool post_tmp_read(sensor_cfg *cfg, void *args, int *reading);
bool get_average_power(uint8_t rail, uint32_t *milliwatt);
bool is_mb_dc_on();
void *vr_mutex_get(enum VR_INDEX_E vr_index);
void vr_mutex_init(void);
bool vr_rail_name_get(uint8_t rail, uint8_t **name);
bool vr_status_name_get(uint8_t rail, uint8_t **name);
bool vr_rail_enum_get(uint8_t *name, uint8_t *num);
bool vr_status_enum_get(uint8_t *name, uint8_t *num);
bool plat_get_vr_status(uint8_t rail, uint8_t vr_status_rail, uint16_t *vr_status);
bool plat_clear_vr_status(uint8_t rail);
bool plat_set_vout_command(uint8_t rail, uint16_t *millivolt, bool is_perm);
bool plat_get_vout_command(uint8_t rail, uint16_t *millivolt);
bool post_common_sensor_read(sensor_cfg *cfg, void *args, int *const reading);
bool post_arke_sensor_read(sensor_cfg *cfg, void *args, int *reading);
bool vr_vout_range_user_settings_init(void);
bool plat_set_voffset_mmc_command(uint8_t rail, int16_t *millivolt, bool is_perm);
bool plat_get_get_vout_offset(uint8_t rail, uint16_t *vout_offset);
bool voltage_offset_get(uint8_t rail, uint16_t *vout_offset);
bool vr_vout_offset_get_init(void);
bool vr_rail_voltage_peak_get(uint8_t *name, int *peak_value);
bool vr_rail_voltage_peak_clear(uint8_t rail_index);
bool ubc_vr_rail_name_get(uint8_t rail, uint8_t **name);
bool ubc_vr_rail_enum_get(uint8_t *name, uint8_t *num);
bool plat_set_vr_reg(uint8_t rail, uint8_t reg, uint8_t *data, uint8_t len);
int get_vr_page(uint8_t rail);
int get_vr_mp29816a_reg(uint8_t rail, uint16_t *get_data, uint8_t get_reg);
int set_vr_mp29816a_reg(uint8_t rail, uint16_t *set_value, uint8_t set_reg);
int get_vr_mp2971_reg(uint8_t rail, uint16_t *get_data, uint8_t get_reg);
int set_vr_mp2971_reg(uint8_t rail, uint16_t *set_data, uint8_t set_reg);
int get_vr_mp29526_reg(uint8_t rail, uint16_t *get_data, uint8_t get_reg);
int set_vr_mp29526_reg(uint8_t rail, uint16_t *set_value, uint8_t set_reg);
uint8_t get_svs_flag();
bool set_svs_flag(uint8_t flag, bool is_perm);
uint8_t get_svs_asic_voltage_flag();
void set_svs_asic_voltage_flag(uint8_t flag);
bool vr_vout_default_settings_init(void);

// pwrlevel
bool post_ubc_read(sensor_cfg *cfg, void *args, int *reading);
bool post_adc_sensor_read(sensor_cfg *cfg, void *args, int *reading);
bool plat_get_alert_level_is_assert(void);

// Bootstrape
bool bootstrap_default_settings_init(void);
bool bootstrap_set_dbb(bool is_perm);
bool bootstrap_user_settings_init(void);
bool temp_threshold_user_settings_get(void *user_settings);
bool set_bootstrap_table_and_user_settings(uint8_t rail, uint8_t *change_setting_value,
					   uint8_t drive_index_level, bool is_perm,
					   bool is_default);
bool strap_name_get(uint8_t rail, uint8_t **name);
bool strap_enum_get(uint8_t *name, uint8_t *num);
bool get_bootstrap_change_drive_level(int rail, int *drive_level);
bool find_bootstrap_by_rail(uint8_t rail, bootstrap_mapping_register *result);
bool bootstrap_user_settings_set(void *user_settings);
bool set_bootstrap_table_val_to_ioexp(void);
bool set_ioexp_val_to_bootstrap_table(void);
bool set_bootstrap_val_to_device(uint8_t strap, uint8_t val);
uint8_t get_strap_index_max();
uint8_t get_emc1413_cache_status(uint8_t idx);
bool voltage_command_setting_get(uint8_t rail, uint16_t *vout);
#endif
