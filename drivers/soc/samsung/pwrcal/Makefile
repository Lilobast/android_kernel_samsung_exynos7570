# SPDX-License-Identifier: GPL-2.0
# Samsung pwrcal (power/clock CAL) for the Exynos 7570, from the 3.18 j3y17lte kernel.
# Replaces cal-if (Exynos 850) on SOC_EXYNOS7570 builds; same cal_* API.
obj-y				+= power-cal.o pwrcal-cmu.o pwrcal-pll.o pwrcal-dfs.o \
				   pwrcal-pmu.o pwrcal-rae.o pwrcal-vclk.o pwrcal-dbg.o \
				   pwrcal-calif-compat.o
obj-$(CONFIG_PMUCAL_MOD)	+= pmucal_mod/pmucal_system.o pmucal_mod/pmucal_local.o \
				   pmucal_mod/pmucal_cpu.o pmucal_mod/pmucal_rae.o
obj-$(CONFIG_SOC_EXYNOS7570)	+= S5E7570/S5E7570-cmu.o S5E7570/S5E7570-dfs.o \
				   S5E7570/S5E7570-asv.o S5E7570/S5E7570-vclk.o \
				   S5E7570/S5E7570-drampara.o S5E7570/S5E7570-pll.o \
				   S5E7570/S5E7570-rae.o


obj-$(CONFIG_SOC_EXYNOS7570) += S5E7570/j3-memfast.o
