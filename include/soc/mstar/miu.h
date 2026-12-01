/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MSTAR_MIU_H
#define __SOC_MSTAR_MIU_H

#ifdef CONFIG_MSTAR_MSO9385_SOCINFO
void mstar_flush_miu_pipe(void);
#else
static inline void mstar_flush_miu_pipe(void) {}
#endif

#endif /* __SOC_MSTAR_MIU_H */
