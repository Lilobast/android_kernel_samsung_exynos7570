/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Build options of the Galaxy J3 2017 (Exynos 7570) fimc-is2 port, force-included for every file of this
 * folder. The values are the ones of the stock 3.18 kernel; only CONFIG_VIDEO_J3_FIMC_IS2 is a real Kconfig option.
 */
#ifndef J3_CAM_CONFIG_H
#define J3_CAM_CONFIG_H

#define CONFIG_PM_RUNTIME			1
#define CONFIG_VIDEO_EXYNOS_FIMC_IS2		1
#define CONFIG_EXYNOS_FIMC_IS			1
#define CONFIG_FIMC_IS_V3_20_0			1
#define CONFIG_EXYNOS_DEVICE_MIPI_CSIS_VER2	1
#define CONFIG_CSIS_V4_1			1
#define CONFIG_USE_CSI_DMAOUT_FEATURE		1
#define CONFIG_FIMC_BSC_V1_20_0			1
#define CONFIG_USE_DIRECT_IS_CONTROL		1
#define CONFIG_CAMERA_MC_SCALER_VER2_USE	1
#define CONFIG_MC_SCALER_V1_22_V1_23		1
#define CONFIG_USE_HW_API_COMMON		1
#define CONFIG_CAMERA_CIS_SELECT		1
#define CONFIG_CAMERA_CIS_5E3_OBJ		1
#define CONFIG_CAMERA_CIS_3L2_OBJ		1
#define CONFIG_CAMERA_ACT_SELECT		1
#define CONFIG_CAMERA_ACT_DW9807_OBJ		1
#define CONFIG_CAMERA_FLASH_SELECT		1
#define CONFIG_CAMERA_FLASH_I2C_OBJ		1
#define CONFIG_VENDER_MCD			1
#define CONFIG_CAMERA_EEPROM_SUPPORT_REAR	1
#define CONFIG_CAMERA_OTPROM_SUPPORT_FRONT	1
#define CONFIG_CAMERA_J3Y17			1

/* the DDK library uses at most 4 CPUs */
#include "j3-cam-compat.h"

#endif
