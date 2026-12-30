/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Exynos 7570 MFC ("7J_2"): no on-chip RISC. The codec firmware is arm64 code that the kernel runs itself ("HRVC").
 */
#ifndef S5P_MFC_HRVC_H
#define S5P_MFC_HRVC_H

struct s5p_mfc_dev;
struct s5p_mfc_ctx;
struct vb2_buffer;

extern bool s5p_mfc_hrvc_param;

/* first instance / last instance */
int s5p_mfc_hrvc_prepare(struct s5p_mfc_dev *dev);		/* before power on: memory, thread, firmware */
void s5p_mfc_hrvc_powered(struct s5p_mfc_dev *dev, bool on);	/* gate for every hardware register access */
int s5p_mfc_hrvc_quiesce(struct s5p_mfc_dev *dev);		/* before power off; != 0: must stay powered */

int s5p_mfc_hrvc_init_hw(struct s5p_mfc_dev *dev);
void s5p_mfc_hrvc_deinit_hw(struct s5p_mfc_dev *dev);
int s5p_mfc_hrvc_sleep(struct s5p_mfc_dev *dev);
int s5p_mfc_hrvc_wakeup(struct s5p_mfc_dev *dev);

void s5p_mfc_hrvc_run_cmd(struct s5p_mfc_dev *dev);
void s5p_mfc_hrvc_watchdog(struct s5p_mfc_dev *dev, int cnt);
irqreturn_t s5p_mfc_hrvc_irq(struct s5p_mfc_dev *dev);
void __iomem *s5p_mfc_hrvc_reg(struct s5p_mfc_dev *dev, unsigned int reg);
void s5p_mfc_hrvc_set_ctx_addr(struct s5p_mfc_dev *dev, void *virt);
void s5p_mfc_hrvc_set_stream(struct s5p_mfc_dev *dev, struct vb2_buffer *vb, bool enc);
unsigned int s5p_mfc_hrvc_dec_options(void);

/* the normal interrupt handling, called from the firmware thread */
irqreturn_t s5p_mfc_handle_irq(struct s5p_mfc_dev *dev);

#endif
