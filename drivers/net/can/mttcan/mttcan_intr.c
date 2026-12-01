/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022, NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 */

#include "mttcan.h"

void ttcan_clear_intr(struct mttcan_priv *priv)
{
	ttcan_write32(priv, ADR_MTTCAN_IR, 0xFFFFFFFF);
}

void ttcan_clear_tt_intr(struct mttcan_priv *priv)
{
	ttcan_write32(priv, ADR_MTTCAN_TTIR, 0xFFFFFFFF);
}

u32 ttcan_read_ir(struct mttcan_priv *priv)
{
	return ttcan_read32(priv, ADR_MTTCAN_IR);
}

void ttcan_ir_write(struct mttcan_priv *priv, u32 value)
{
	return ttcan_write32(priv, ADR_MTTCAN_IR, value);
}

void ttcan_ttir_write(struct mttcan_priv *priv, u32 value)
{
	return ttcan_write32(priv, ADR_MTTCAN_TTIR, value);
}

u32 ttcan_read_ttir(struct mttcan_priv *priv)
{
	return ttcan_read32(priv, ADR_MTTCAN_TTIR);
}

void ttcan_ier_write(struct mttcan_priv *priv, u32 val)
{
	ttcan_write32(priv, ADR_MTTCAN_IE, val);
}

void ttcan_ttier_write(struct mttcan_priv *priv, u32 val)
{
	ttcan_write32(priv, ADR_MTTCAN_TTIE, val);
}

void ttcan_set_intrpts(struct mttcan_priv *priv, int enable)
{
	if (enable) {
		ttcan_write32(priv, ADR_MTTCAN_IE, priv->intr_enable_reg);
		ttcan_write32(priv, ADR_MTTCAN_TTIE,
			priv->intr_tt_enable_reg);
		/* TT interrupts on interrupt line 1 if available */
		ttcan_write32(priv, ADR_MTTCAN_TTILS,
			      priv->tt_irq_line1 ? priv->intr_tt_enable_reg : 0);
		ttcan_write32(priv, ADR_MTTCAN_ILE,
			      priv->tt_irq_line1 ? 0x3 : 0x1);
	} else {
		ttcan_write32(priv, ADR_MTTCAN_IE, 0);
		ttcan_write32(priv, ADR_MTTCAN_TTIE, 0);
		ttcan_write32(priv, ADR_MTTCAN_ILE, 0x0);
	}
	pr_debug("%s:%s intr %x\n", __func__, enable ? "enabled" : "disabled",
			priv->intr_enable_reg);
}
