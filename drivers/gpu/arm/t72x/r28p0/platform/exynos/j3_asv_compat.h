/* j3y17lte 4.19: stand-ins for the 3.18 asv-exynos.h / apm-exynos.h used by the Mali platform code.
 * The 7570 DVFS tables come from pwrcal (cal_dfs_get_rate_asv_table, CONFIG_PWRCAL branch); dynamic ABB
 * is not used on the 7570, so the ABB helpers are no-ops. */
#ifndef _J3_ASV_COMPAT_H_
#define _J3_ASV_COMPAT_H_
enum { ID_G3D = 2 };
static inline unsigned int get_match_abb(int id, unsigned int freq) { return 0; }
static inline int get_match_volt(int id, unsigned int freq) { return 0; }
static inline void set_match_abb(int id, unsigned int abb) { }
#endif
