/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022, NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 */


#include <linux/iopoll.h>

#include "mttcan.h"

/* Calculate TURCF for NTU = nominal CAN bit time (Level 1 requirement,
 * also a sensible start for Level 0/2): NTU = CAN clock period * NC / DC
 * with NC = 0x10000 + NCL (manual 2.3.52). DC is chosen as large as
 * possible for the best accuracy of the drift compensation.
 */
static u32 mttcan_turcf_auto(struct mttcan_priv *priv)
{
	const struct can_bittiming *bt = &priv->can.bittiming;
	u32 ratio, dc, nc;

	/* CAN clock periods per bit */
	ratio = bt->brp * (1 + bt->prop_seg + bt->phase_seg1 + bt->phase_seg2);
	if (!ratio)
		return 0;

	dc = min_t(u32, 0x1ffff / ratio, 0x3fff);
	nc = ratio * dc;
	if (!dc || nc < 0x10000) {
		netdev_warn(priv->dev, "no TURCF for %u clocks per bit\n",
			    ratio);
		return 0;
	}

	return ((dc << MTT_TURCF_DC_SHIFT) & MTT_TURCF_DC_MASK) |
	       ((nc - 0x10000) << MTT_TURCF_NCL_SHIFT & MTT_TURCF_NCL_MASK);
}

/* TURCF.DC is locked while TURCF.ELT is set: stop the local time, write
 * the new configuration and enable the local time again
 */
static int mttcan_set_turcf(struct mttcan_priv *priv, u32 turcf)
{
	void __iomem *reg = priv->base + ADR_MTTCAN_TURCF;
	u32 val;
	int err;

	writel(0, reg);
	err = readl_poll_timeout_atomic(reg, val, !(val & MTT_TURCF_ELT_MASK),
					1, 1000);
	if (err) {
		netdev_err(priv->dev, "TURCF locked\n");
		return err;
	}

	turcf &= ~MTT_TURCF_ELT_MASK;
	writel(turcf, reg);
	writel(turcf | MTT_TURCF_ELT_MASK, reg);

	return 0;
}

/* Write the TT configuration (trigger memory, TT configuration registers,
 * Tx buffers) to the controller. CCCR.CCE has to be set.
 */
void mttcan_tt_config(struct mttcan_priv *priv)
{
	u32 tttmc, ttocf, turcf;
	unsigned int tme, i;

	tme = mttcan_write_trigger_mem(priv);
	tttmc = ((priv->mram_cfg[MRAM_TMC].off >> 2) << MTT_TTTMC_TMSA_SHIFT) &
		MTT_TTTMC_TMSA_MASK;
	tttmc |= (tme << MTT_TTTMC_TME_SHIFT) & MTT_TTTMC_TME_MASK;
	ttcan_write32(priv, ADR_MTTCAN_TTTMC, tttmc);

	/* the operation mode (TTOCF.OM) is defined by priv->mode */
	ttocf = priv->cfg[MTTCAN_CFG_TTOCF] & ~MTT_TTOCF_OM_MASK;
	ttocf |= (priv->mode << MTT_TTOCF_OM_SHIFT) & MTT_TTOCF_OM_MASK;

	ttcan_write32(priv, ADR_MTTCAN_TTRMC, priv->cfg[MTTCAN_CFG_TTRMC]);
	ttcan_write32(priv, ADR_MTTCAN_TTOCF, ttocf);
	ttcan_write32(priv, ADR_MTTCAN_TTMLM, priv->cfg[MTTCAN_CFG_TTMLM]);
	ttcan_write32(priv, ADR_MTTCAN_TTTS, priv->cfg[MTTCAN_CFG_TTTS]);

	turcf = priv->cfg[MTTCAN_CFG_TURCF];
	if (!(turcf & MTT_TURCF_DC_MASK))
		turcf = mttcan_turcf_auto(priv);
	if (turcf)
		mttcan_set_turcf(priv, turcf);

	/* Tx buffer contents prepared while the interface was down */
	for (i = 0; i < MTTCAN_NUM_TXBUF; i++)
		if (priv->txbuf_valid & BIT(i))
			ttcan_tx_ded_msg_write(priv, &priv->txbuf[i], i);
}

/* configuration for event-driven operation */
void mttcan_event_config(struct mttcan_priv *priv)
{
	ttcan_write32(priv, ADR_MTTCAN_TTTMC, 0);
	ttcan_write32(priv, ADR_MTTCAN_TTOCF, 0);
}
