/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _LINUX_J3_TMU_H
#define _LINUX_J3_TMU_H
#define J3_TMU_DEFAULT_ON true
#ifdef CONFIG_J3_TMU
extern unsigned int j3_tmu_gpu_max_khz;	/* highest GPU clock allowed by the SoC temperature, 0 = no limit */
#else
#define j3_tmu_gpu_max_khz 0
#endif
#endif
