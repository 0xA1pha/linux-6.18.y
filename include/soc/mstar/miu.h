/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MSTAR_MIU_H
#define __SOC_MSTAR_MIU_H

#include <linux/types.h>

#ifdef CONFIG_MSTAR_MSO9385_SOCINFO
void mstar_flush_miu_pipe(void);
int mstar_miu_unprotect_range(phys_addr_t start_pa, phys_addr_t end_pa);
#else
static inline void mstar_flush_miu_pipe(void) {}
static inline int mstar_miu_unprotect_range(phys_addr_t start_pa,
					    phys_addr_t end_pa)
{
	return 0;
}
#endif

#endif /* __SOC_MSTAR_MIU_H */
