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

#ifndef _PLDM_OEM_H
#define _PLDM_OEM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "pldm.h"
#include <stdint.h>

#define IANA_LEN 0x03
/* define for pldm oem event */
#define OEM_EVENT_LEN 0x05
#define EVENT_ASSERTED 0x01
#define EVENT_DEASSERTED 0x00

/* commands of pldm type 0x3F : PLDM_TYPE_OEM */
#define PLDM_OEM_CMD_ECHO 0x00
#define PLDM_OEM_IPMI_BRIDGE 0x01
#define PLDM_OEM_WRITE_FILE_IO 0x02
#define PLDM_OEM_READ_FILE_IO 0x03
#define PLDM_OEM_SENSOR_POLLING_CMD 0x04
#define PLDM_OEM_WF_READ_SPD_CHUNK 0x05
#define PLDM_OEM_FORCE_UPDATE_SETTING_CMD 0x06
#define PLDM_OEM_FORCE_UPDATE_GETTING_CMD 0x07
#define PLDM_OEM_READ_FLASH_DATA_CMD 0x08

#define POWER_CONTROL_LEN 0x01

enum cmd_type {
	POST_CODE = 0x00,
	BIOS_VERSION = 0x01,
	POWER_CONTROL = 0x02,
	HTTP_BOOT = 0X03,
	APML_ALERT = 0x04,
	EVENT_LOG = 0x05,
	CRASH_DUMP = 0x06,
	BOOT_ORDER = 0x07,
};

enum POWER_CONTROL_OPTION {
	SLED_CYCLE = 0x00,
	SLOT_12V_CYCLE = 0x01,
	SLOT_DC_CYCLE = 0x02,
	NIC0_POWER_CYCLE = 0x03,
	NIC1_POWER_CYCLE = 0x04,
	NIC2_POWER_CYCLE = 0x05,
	NIC3_POWER_CYCLE = 0x06,
	MAX_POWER_OPTION,
};

enum oem_event_type {
	CPU_THERMAL_TRIP = 0x00,
	HSC_OCP,
	P12V_STBY_UV,
	PMALERT_ASSERT,
	FAST_PROCHOT_ASSERT,
	FRB3_TIMER_EXPIRE,
	POWER_ON_SEQUENCE_FAIL,
	DIMM_PMIC_ERROR,
	ADDC_DUMP,
	BMC_COMES_OUT_COLD_RESET,
	BIOS_FRB2_WDT_EXPIRE,
	BIC_POWER_FAIL,
	CPU_POWER_FAIL,
	BMC_VBOOT_FAIL,
	BMC_REBOOT_REQUESTED,
	CHASSIS_POWER_ON_BY_NIC_INSERT,
	BLADE_POWER_CYCLE_BY_BLADE_BTN,
	CHASSIS_POWER_CYCLE_BY_SLED_BTN,
	HSC_FAULT,
	SYS_THROTTLE,
	VR_FAULT,
	SYS_MANAGEMENT_ERROR,
	POST_COMPLETED,
	FAN_ERROR,
	HDT_PRSNT_ASSERT,
	PLTRST_ASSERT,
	APML_ALERT_ASSERT,
	CXL1_HB,
	CXL2_HB,
	POST_STARTED,
	POST_ENDED,
	PROCHOT_TRIGGERED_BY_SENSOR_UCR,
	FRB2_WDT_HARD_RST,
	FRB2_WDT_PWR_DOWN,
	FRB2_WDT_PWR_CYCLE,
	OS_LOAD_WDT_EXPIRED,
	OS_LOAD_WDT_HARD_RST,
	OS_LOAD_WDT_PWR_DOWN,
	OS_LOAD_WDT_PWR_CYCLE,
	MTIA_FAULT,
	POST_TIMEOUTED,
	IRIS_FAULT,
	ARKE_FAULT,
	ASTRID_FAULT,
};

enum vr_event_source {
	PVDDCR_CPU0 = 0x00,
	PVDDCR_SOC,
	PVDDCR_CPU1,
	PVDDIO,
	PVDD11_S3,
	PVDDQ_AB_ASIC1,
	P0V85_ASIC1,
	PVDDQ_CD_ASIC1,
	P0V8_ASIC1,
	PVDDQ_AB_ASIC2,
	P0V85_ASIC2,
	PVDDQ_CD_ASIC2,
	P0V8_ASIC2,
	P1V5_RETIMER_1,
	P0V9_STBY_1,
	P3V3_E1S_0,
	P3V3_E1S_1,
	P12V_E1S_0,
	P12V_E1S_1,
	PVTT_AB_ASIC1,
	PVTT_AB_ASIC2,
	PVTT_CD_ASIC1,
	PVTT_CD_ASIC2,
	PVPP_AB_ASIC1,
	PVPP_AB_ASIC2,
	PVPP_CD_ASIC1,
	PVPP_CD_ASIC2,
};

enum mtia_event_source {
	// VR Power Fault
	MTIA_P3V3 = 0,
	MTIA_P0V85_PVDD,
	MTIA_P0V75_PVDD_CH_N,
	MTIA_P0V75_MAX_PHY_N,
	MTIA_P0V75_PVDD_CH_S,
	MTIA_P0V75_MAX_PHY_S,
	MTIA_P0V75_TRVDD_ZONEA,
	MTIA_P1V8_VPP_HBM0_HBM2_HBM4,
	MTIA_P0V75_TRVDD_ZONEB,
	MTIA_P0V4_VDDQL_HBM0_HBM2_HBM4,
	MTIA_P1V1_VDDC_HBM0_HBM2_HBM4,
	MTIA_P0V75_VDDPHY_HBM0_HBM2_HBM4,
	MTIA_P0V9_TRVDD_ZONEA,
	MTIA_P1V8_VPP_HBM1_HBM3_HBM5,
	MTIA_P0V9_TRVDD_ZONEB,
	MTIA_P0V4_VDDQL_HBM1_HBM3_HBM5,
	MTIA_P1V1_VDDC_HBM1_HBM3_HBM5,
	MTIA_P0V75_VDDPHY_HBM1_HBM3_HBM5,
	MTIA_P0V8_VDDA_PCIE,
	MTIA_P1V2_VDDHTX_PCIE,
	MTIA_P12V_UBC1,
	MTIA_P12V_UBC2,
	MTIA_VR_MAX,

	// Other Power Fault
	MTIA_PLL_VDDA15_PCIE_MAX_CORE = 0x30,
	MTIA_P0V75_AVDD_HSCL,
	MTIA_P0V75_VDDC_CLKOBS,
	MTIA_PLL_VDDA15_MAX_CORE_N,
	MTIA_PVDD1P5_S,
	MTIA_PVDD1P5_N,
	MTIA_PVDD0P9_S,
	MTIA_PVDD0P9_N,
	MTIA_PLL_VDDA15_HBM0_HBM2_HBM4,
	MTIA_PLL_VDDA15_HBM1_HBM3_HBM5,
	MTIA_P3V3_OSC,
	MTIA_P5V,
	MTIA_LDO_IN_1V8,
	MTIA_LDO_IN_1V2,
	MTIA_PLL_VDDA15_MAX_CORE_S,

	MTIA_POWER_ON_SEQUENCE_FAIL = 0x50,
	MTIA_FM_ASIC_0_THERMTRIP_N,
	MTIA_FM_ATH_PLD_HBM3_CATTRIP_ALARM,
	MTIA_VR_FAULT_CAUSE_POWER_DOWN,
	MTIA_ATH_GPIO_3,
	MTIA_ATH_GPIO_4
};
enum iris_event_source {
	// Send to BMC event data_1
	// VR Power Fault 1
	IRIS_HAMSA_VDDHRXTX_PCIE = 0,
	IRIS_HAMSA_AVDD_PCIE,
	IRIS_OWL_W_TRVDD0P75,
	IRIS_OWL_E_TRVDD0P75,
	IRIS_OWL_W_TRVDD0P9,
	IRIS_OWL_E_TRVDD0P9,
	// VR Power Fault 2
	IRIS_MAX_N_VDD,
	IRIS_MAX_M_VDD,
	IRIS_MAX_S_VDD,
	IRIS_HAMSA_VDD,
	IRIS_OWL_W_VDD,
	IRIS_OWL_E_VDD,
	IRIS_MEDHA0_VDD,
	IRIS_MEDHA1_VDD,
	// VR Power Fault 3
	IRIS_VDDPHY_HBM1_HBM3_HBM5_HBM7,
	IRIS_VPP_HBM1_HBM3_HBM5_HBM7,
	IRIS_VDDQC_HBM1_HBM3_HBM5_HBM7,
	IRIS_VDDQL_HBM1_HBM3_HBM5_HBM7,
	IRIS_VDDPHY_HBM0_HBM2_HBM4_HBM6,
	IRIS_VPP_HBM0_HBM2_HBM4_HBM6,
	IRIS_VDDQC_HBM0_HBM2_HBM4_HBM6,
	IRIS_VDDQL_HBM0_HBM2_HBM4_HBM6,
	// VR Power Fault 4
	IRIS_P1V5_W_RVDD,
	IRIS_P1V5_E_RVDD,
	IRIS_P0V9_OWL_W_PVDD,
	IRIS_P0V9_OWL_E_PVDD,
	IRIS_PLL_VDDA15_HBM5_HBM7,
	IRIS_PLL_VDDA15_HBM1_HBM3,
	IRIS_PLL_VDDA15_HBM4_HBM6,
	IRIS_PLL_VDDA15_HBM0_HBM2,
	// VR Power Fault 5
	IRIS_PVDD1P5,
	IRIS_P1V5_PLL_VDDA_SOC,
	IRIS_P1V5_PLL_VDDA_OWL,
	IRIS_LDO_IN_1V2,
	IRIS_P1V8,
	IRIS_P3V3,
	IRIS_P5V,
	IRIS_P12V_UBC_PWRGD,
	// VR Power Fault 1
	IRIS_P0V75_AVDD_HCSL,
	IRIS_4V2,
	// VR SMbus alert
	IRIS_MAX_N_VDDRXTX_SMBALRT_N = 0x31,
	IRIS_VDDQC_VDDQL_0246_SMBALRT_N,
	IRIS_MAX_M_VDDQC_1357_SMBALRT_N,
	IRIS_OWL_W_SMBALRT_N,
	IRIS_OWL_E_SMBALRT_N,
	IRIS_MEDHA1_VDD_ALERT_R_N,
	IRIS_MEDHA0_VDD_ALERT_R_N,
	// Others
	IRIS_POWER_ON_SEQUENCE_FAIL = 0x50,
	IRIS_ASIC_THERMTRIP,
	IRIS_MEDHA1_HBM_CATTRIP,
	IRIS_MEDHA0_HBM_CATTRIP
};

enum arke_event_source {
	// Send to BMC event data_1
	// VR Power Fault 1
	ARKE_HAMSA_VDDHRXTX_PCIE = 0,
	ARKE_HAMSA_AVDD_PCIE,
	ARKE_OWL_W_TRVDD0P75,
	ARKE_OWL_E_TRVDD0P75,
	ARKE_OWL_W_TRVDD0P9,
	ARKE_OWL_E_TRVDD0P9,
	// VR Power Fault 2
	ARKE_MAX_N_VDD,
	ARKE_MAX_M_VDD,
	ARKE_MAX_S_VDD,
	ARKE_HAMSA_VDD,
	ARKE_OWL_W_VDD,
	ARKE_OWL_E_VDD,
	ARKE_NUWA0_VDD,
	ARKE_NUWA1_VDD,
	// VR Power Fault 3
	ARKE_VDDPHY_HBM1_HBM3_HBM5_HBM7,
	ARKE_VPP_HBM1_HBM3_HBM5_HBM7,
	ARKE_VDDC_HBM1_HBM3_HBM5_HBM7,
	ARKE_VDDQL_HBM1_HBM3_HBM5_HBM7,
	ARKE_VDDPHY_HBM0_HBM2_HBM4_HBM6,
	ARKE_VPP_HBM0_HBM2_HBM4_HBM6,
	ARKE_VDDC_HBM0_HBM2_HBM4_HBM6,
	ARKE_VDDQL_HBM0_HBM2_HBM4_HBM6,
	// VR Power Fault 4
	ARKE_P1V5_W_RVDD,
	ARKE_P1V5_E_RVDD,
	ARKE_P0V9_OWL_W_PVDD,
	ARKE_P0V9_OWL_E_PVDD,
	ARKE_P1V2_PLL_VDDA_SOC,
	ARKE_P1V2_PLL_VDDA_OWL,
	ARKE_VDDQ_HBM1_HBM3_HBM5_HBM7,
	ARKE_VDDQ_HBM0_HBM2_HBM4_HBM6,
	// VR Power Fault 5
	ARKE_PVDD1P5,
	ARKE_P1V5_PLL_VDDA_SOC,
	ARKE_P1V5_PLL_VDDA_OWL,
	ARKE_LDO_IN_1V2,
	ARKE_P1V8,
	ARKE_P3V3,
	ARKE_P5V,
	ARKE_P12V_UBC_PWRGD,
	// VR Power Fault 1
	ARKE_P0V75_AVDD_HCSL,
	ARKE_4V2,
	// VR SMbus alert
	ARKE_VDDQ_01234567_SMBALRT_N = 0x30,
	ARKE_MAX_N_SMBALRT_N,
	ARKE_VDDC_VDDQL_0246_SMBALRT_N,
	ARKE_MAX_M_VDDC_1357_SMBALRT_N,
	ARKE_OWL_W_SMBALRT_N,
	ARKE_OWL_E_SMBALRT_N,
	ARKE_NUWA1_VDD_ALERT_R_N,
	ARKE_NUWA0_VDD_ALERT_R_N,
	// Others
	ARKE_POWER_ON_SEQUENCE_FAIL = 0x50,
	ARKE_ASIC_THERMTRIP,
	ARKE_NUWA1_HBM_CATTRIP,
	ARKE_NUWA0_HBM_CATTRIP,
	ARKE_HAMSA_CATTRIP,
	ARKE_OWL_E_CATTRIP,
	ARKE_OWL_W_CATTRIP,
	// TEMP IC OVER FAULT
	ARKE_TEMP_MON2_OVERT_N = 0x80,
	ARKE_TEMP_MON3_OVERT_N,
	ARKE_TEMP_MON4_OVERT_N,
	ARKE_TEMP_MON5_OVERT_N,
	ARKE_IRQ_TMP75_3_ALERT_R_N,
	ARKE_IRQ_TMP75_2_ALERT_R_N,
	ARKE_IRQ_TMP75_1_ALERT_R_N,
};

enum astrid_event_source {
	// Send to BMC event data_1
	// 0 is reserved: platform tables use it for "no BMC event"
	ASTRID_EVENT_SOURCE_NONE = 0,
	// VR Power Fault 1 (bit0 ~ bit7)
	ASTRID_P5V,
	ASTRID_LDO_IN_1V2,
	ASTRID_P3V3_CLK_1,
	ASTRID_P3V3_CLK,
	ASTRID_P4V2,
	ASTRID_P1V8_RC38108,
	ASTRID_P3V3,
	ASTRID_P12V_UBC_PWRGD,
	// VR Power Fault 2 (bit0 ~ bit7)
	ASTRID_ZORA01_VDDL,
	ASTRID_ZORA00_VDDL,
	ASTRID_ZORA11_VDDH,
	ASTRID_ZORA10_VDDH,
	ASTRID_ZORA01_VDDH,
	ASTRID_ZORA00_VDDH,
	ASTRID_P0V75_AVDD_HCSL,
	ASTRID_P1V8,
	// VR Power Fault 3 (bit0 ~ bit7)
	ASTRID_MAX_M_VDD,
	ASTRID_MAX_EW2_VDD,
	ASTRID_MAX_N_VDD,
	ASTRID_OWL_W_VDD,
	ASTRID_OWL_E_VDD,
	ASTRID_HAMSA_VDD,
	ASTRID_ZORA11_VDDL,
	ASTRID_ZORA10_VDDL,
	// VR Power Fault 4 (bit0 ~ bit7)
	ASTRID_P1V5_PLL_VDDA_SOC,
	ASTRID_P1V5_PLL_VDDA_OWL,
	ASTRID_VDDPHY_HBM2367,
	ASTRID_VDDPHY_HBM0145,
	ASTRID_OWL_W_TRVDD0P75,
	ASTRID_OWL_E_TRVDD0P75,
	ASTRID_MAX_S_VDD,
	ASTRID_MAX_EW1_VDD,
	// VR Power Fault 5 (bit0 ~ bit7)
	ASTRID_VDDQ_HBM0145,
	ASTRID_VDDQ_HBM2367,
	ASTRID_VDDC_HBM0145,
	ASTRID_VDDC_HBM2367,
	ASTRID_VPP_HBM2367,
	ASTRID_VPP_HBM0145,
	ASTRID_P1V2_PLL_VDDA_OWL_W,
	ASTRID_P1V2_PLL_VDDA_SOC,
	// VR Power Fault 6 (bit0 ~ bit7)
	ASTRID_PVDD1P5,
	ASTRID_P0V9_OWL_W_PVDD,
	ASTRID_P0V9_OWL_E_PVDD,
	ASTRID_OWL_W_TRVDD0P9,
	ASTRID_OWL_E_TRVDD0P9,
	ASTRID_HAMSA_AVDD_PCIE,
	ASTRID_VDDQL_HBM0145,
	ASTRID_VDDQL_HBM2367,
	// VR Power Fault 7 (bit0 ~ bit7), bit0/bit1 are tied to 1'b1/1'b0 by the CPLD
	ASTRID_POWER_FAULT_7_RSVD_BIT0,
	ASTRID_POWER_FAULT_7_RSVD_BIT1,
	ASTRID_HAMSA_VDDHRXTX_PCIE3,
	ASTRID_HAMSA_VDDHRXTX_PCIE2,
	ASTRID_HAMSA_VDDHRXTX_PCIE1,
	ASTRID_HAMSA_VDDHRXTX_PCIE0,
	ASTRID_P1V5_W_RVDD,
	ASTRID_P1V5_E_RVDD,
	// VR SMbus alert (VR_INDEX_E order)
	ASTRID_VDDC_HBM0145_SMBALERT_N = 0x40,
	ASTRID_OWL_W_SMBALRT_N,
	ASTRID_VDDPHY_HBM0145_SMBALERT_N,
	ASTRID_VDDC_HBM2367_SMBALERT_N,
	ASTRID_OWL_E_SMBALRT_N,
	ASTRID_VDDPHY_HBM2367_SMBALERT_N,
	ASTRID_ZORA11_VDD_SMBALERT_N,
	ASTRID_ZORA10_VDD_SMBALERT_N,
	ASTRID_ZORA01_VDD_SMBALERT_N,
	ASTRID_ZORA00_VDD_SMBALERT_N,
	ASTRID_VPP_HBM_P1V8_SMBALERT_N,
	ASTRID_MAX_EW2_VDD_SMBALERT_N,
	ASTRID_MAX_EW1_VDD_SMBALERT_N,
	// Others
	ASTRID_POWER_ON_SEQUENCE_FAIL = 0x50,
	ASTRID_ASIC_THERMTRIP,
	ASTRID_ZORA00_HBM_CATTRIP,
	ASTRID_ZORA01_HBM_CATTRIP,
	ASTRID_ZORA10_HBM_CATTRIP,
	ASTRID_ZORA11_HBM_CATTRIP,
	ASTRID_OWL_E_SOC_CATTRIP,
	ASTRID_OWL_W_SOC_CATTRIP,
	ASTRID_HAMSA_CATTRIP,
	// ASIC temperature monitor over temperature
	ASTRID_TEMP_MON2_OVERT_N = 0x80,
	ASTRID_TEMP_MON3_OVERT_N,
	ASTRID_TEMP_MON4_OVERT_N,
	ASTRID_TEMP_MON5_OVERT_N,
};

enum READ_FILE_OPTION { READ_FILE_ATTR, READ_FILE_DATA };

struct _cmd_echo_req {
	uint8_t iana[IANA_LEN];
	uint8_t first_data;
} __attribute__((packed));

struct _cmd_echo_resp {
	uint8_t completion_code;
	uint8_t iana[IANA_LEN];
	uint8_t first_data;
} __attribute__((packed));

struct _ipmi_cmd_req {
	uint8_t iana[IANA_LEN];
	uint8_t netfn_lun;
	uint8_t cmd;
	uint8_t first_data;
} __attribute__((packed));

struct _ipmi_cmd_resp {
	uint8_t completion_code;
	uint8_t iana[IANA_LEN];
	uint8_t netfn_lun;
	uint8_t cmd;
	uint8_t ipmi_comp_code;
	uint8_t first_data;
} __attribute__((packed));

struct pldm_oem_write_file_io_req {
	uint8_t cmd_code;
	uint32_t data_length;
	uint8_t messages[];
} __attribute__((packed));

struct pldm_oem_write_file_io_resp {
	uint8_t completion_code;
} __attribute__((packed));

struct pldm_oem_read_file_data_info {
	uint8_t transfer_flag;
	uint16_t offset;
} __attribute__((packed));

struct pldm_oem_read_file_attr_info {
	uint16_t size;
	uint32_t crc32;
} __attribute__((packed));

struct pldm_oem_read_file_io_attr_req {
	uint8_t cmd_code;
	uint8_t read_option;
	uint8_t read_info_length;
} __attribute__((packed));

struct pldm_oem_read_file_io_data_req {
	uint8_t cmd_code;
	uint8_t read_option;
	uint8_t read_info_length;
	struct pldm_oem_read_file_data_info data;
} __attribute__((packed));

struct pldm_oem_read_file_io_attr_resp {
	uint8_t completion_code;
	uint8_t cmd_code;
	uint8_t read_option;
	uint8_t read_info_length;
	struct pldm_oem_read_file_attr_info attr;
	uint8_t read_info[];
} __attribute__((packed));

struct pldm_oem_read_file_io_data_resp {
	uint8_t completion_code;
	uint8_t cmd_code;
	uint8_t read_option;
	uint8_t read_info_length;
	struct pldm_oem_read_file_data_info data;
	uint8_t read_info[];
} __attribute__((packed));

struct pldm_addsel_data {
	uint8_t event_type;
	uint8_t assert_type;
	uint8_t event_data_1;
	uint8_t event_data_2;
	uint8_t event_data_3;
} __attribute__((packed));

struct _sensor_polling_cmd_req {
	uint8_t iana[IANA_LEN];
	uint8_t set_value;
} __attribute__((packed));

struct _sensor_polling_cmd_resp {
	uint8_t completion_code;
	uint8_t iana[IANA_LEN];
	uint8_t set_value;
} __attribute__((packed));

struct _force_update_flag_set_cmd_req {
	uint8_t iana[IANA_LEN];
	uint8_t set_value;
} __attribute__((packed));

struct _force_update_flag_set_cmd_resp {
	uint8_t completion_code;
	uint8_t iana[IANA_LEN];
	uint8_t set_value;
} __attribute__((packed));

struct _force_update_flag_get_cmd_req {
	uint8_t iana[IANA_LEN];
} __attribute__((packed));

struct _force_update_flag_get_cmd_resp {
	uint8_t completion_code;
	uint8_t iana[IANA_LEN];
	uint8_t get_value;
} __attribute__((packed));

uint8_t check_iana(const uint8_t *iana);
uint8_t set_iana(uint8_t *buf, uint8_t buf_len);
uint8_t send_event_log_to_bmc(struct pldm_addsel_data sel_msg);

uint8_t pldm_oem_handler_query(uint8_t code, void **ret_fn);

#ifdef __cplusplus
}
#endif

#endif /* _PLDM_OEM_H */
