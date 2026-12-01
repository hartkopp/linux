// SPDX-License-Identifier: GPL-2.0-only
// SPDX-FileCopyrightText: Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

#include <linux/math64.h>
#include <linux/platform_device.h>

#include "mttcan.h"

#define CAN_MSG_FLUSH_TIMEOUT	100
static void mttcan_start(struct net_device *dev);

static int mttcan_hw_init(struct mttcan_priv *priv)
{
	int err = 0;
	u32 ie = 0, ttie = 0;
	struct ttcan_controller *ttcan = priv->ttcan;

	/* High priority messages are read from the Rx FIFOs like all other
	 * messages, the Tx completion is handled via the Tx event FIFO
	 * (or Tx complete if no Tx event FIFO is configured).
	 */
	ie = 0x3BBEF7FF & ~MTT_IR_HPM_MASK;
	/* TT interrupts only in time-triggered operation */
	ttie = priv->tt_param[0] ? MTTCAN_TTIE_DEFAULT : 0;
	err = ttcan_controller_init(ttcan, ie, ttie);
	if (err)
		return err;

	err = ttcan_mesg_ram_config(ttcan, (u32 *)priv->mram_param,
		(u32 *)priv->tx_conf, (u32 *)priv->rx_conf);
	if (err)
		return err;

	/* initialize mttcan message RAM with 0s */
	ttcan_mesg_ram_init(ttcan);

	err = ttcan_set_config_change_enable(ttcan);
	if (err)
		return err;

	/* Reset XIDAM to default */
	priv->xidam_reg = DEF_MTTCAN_XIDAM;
	ttcan_set_xidam(ttcan, DEF_MTTCAN_XIDAM);

	/* Rx buffers set */
	ttcan_set_rx_buffers_elements(ttcan);

	ttcan_set_std_id_filter_addr(ttcan);
	ttcan_set_xtd_id_filter_addr(ttcan);

	ttcan_set_time_stamp_conf(ttcan, 9, TS_INTERNAL);

	ttcan_set_txevt_fifo_conf(ttcan);
	ttcan_set_tx_buffer_addr(ttcan);

	if (priv->tt_param[0]) {
		dev_info(priv->device, "TTCAN Enabled\n");
		ttcan_disable_auto_retransmission(ttcan, true);
		ttcan_set_trigger_mem_conf(ttcan);
		ttcan_set_tur_config(ttcan, 0x0800, 0x0000, 1);
	}

	if (ttcan->mram_cfg[MRAM_SIDF].num) {
		priv->std_shadow = devm_kzalloc(priv->device,
			(ttcan->mram_cfg[MRAM_SIDF].num * SIDF_ELEM_SIZE),
			GFP_KERNEL);
		if (!priv->std_shadow)
			return -ENOMEM;
		ttcan_prog_std_id_fltrs(ttcan, priv->std_shadow);
	}
	if (ttcan->mram_cfg[MRAM_XIDF].num) {
		priv->xtd_shadow = devm_kzalloc(priv->device,
			(ttcan->mram_cfg[MRAM_XIDF].num * XIDF_ELEM_SIZE),
			GFP_KERNEL);
		if (!priv->xtd_shadow)
			return -ENOMEM;
		ttcan_prog_xtd_id_fltrs(ttcan, priv->xtd_shadow);
	}
	if (ttcan->mram_cfg[MRAM_TMC].num) {
		priv->tmc_shadow = devm_kzalloc(priv->device,
			(ttcan->mram_cfg[MRAM_TMC].num * TRIG_ELEM_SIZE),
			GFP_KERNEL);
		if (!priv->tmc_shadow)
			return -ENOMEM;
		ttcan_prog_trigger_mem(ttcan, priv->tmc_shadow);
	}

	ttcan_print_version(ttcan);

	raw_spin_lock_init(&priv->tc_lock);
	spin_lock_init(&priv->tslock);
	spin_lock_init(&priv->tx_lock);

	return err;
}

static inline void mttcan_hw_deinit(const struct mttcan_priv *priv)
{
	struct ttcan_controller *ttcan = priv->ttcan;
	ttcan_set_init(ttcan);
}

static int mttcan_hw_reinit(const struct mttcan_priv *priv)
{
	int err = 0;

	struct ttcan_controller *ttcan = priv->ttcan;

	/* initialize mttcan message RAM with 0s */
	ttcan_mesg_ram_init(ttcan);

	err = ttcan_set_config_change_enable(ttcan);
	if (err)
		return err;

	/* Reset XIDAM to default */
	ttcan_set_xidam(ttcan, priv->xidam_reg);

	/* Rx buffers set */
	ttcan_set_rx_buffers_elements(ttcan);

	ttcan_set_std_id_filter_addr(ttcan);
	ttcan_set_xtd_id_filter_addr(ttcan);
	ttcan_set_time_stamp_conf(ttcan, 9, TS_INTERNAL);
	ttcan_set_txevt_fifo_conf(ttcan);

	ttcan_set_tx_buffer_addr(ttcan);

	if (priv->tt_param[0]) {
		dev_info(priv->device, "TTCAN Enabled\n");
		ttcan_disable_auto_retransmission(ttcan, true);
		ttcan_set_trigger_mem_conf(ttcan);
		ttcan_set_tur_config(ttcan, 0x0800, 0x0000, 1);
	}

	if (ttcan->mram_cfg[MRAM_SIDF].num)
		ttcan_prog_std_id_fltrs(ttcan, priv->std_shadow);
	if (ttcan->mram_cfg[MRAM_XIDF].num)
		ttcan_prog_xtd_id_fltrs(ttcan, priv->xtd_shadow);
	if (ttcan->mram_cfg[MRAM_TMC].num)
		ttcan_prog_trigger_mem(ttcan, priv->tmc_shadow);

	return err;
}

/* same limits as the M_CAN driver (register field + 1) */
static const struct can_bittiming_const mttcan_normal_bittiming_const = {
	.name = KBUILD_MODNAME,
	.tseg1_min = 2,		/* Time segment 1 = prop_seg + phase_seg1 */
	.tseg1_max = 256,
	.tseg2_min = 2,		/* Time segment 2 = phase_seg2 */
	.tseg2_max = 128,
	.sjw_max = 128,
	.brp_min = 1,
	.brp_max = 512,
	.brp_inc = 1,
};

static const struct can_bittiming_const mttcan_data_bittiming_const = {
	.name = KBUILD_MODNAME,
	.tseg1_min = 1,		/* Time segment 1 = prop_seg + phase_seg1 */
	.tseg1_max = 32,
	.tseg2_min = 1,		/* Time segment 2 = phase_seg2 */
	.tseg2_max = 16,
	.sjw_max = 16,
	.brp_min = 1,
	.brp_max = 32,
	.brp_inc = 1,
};

static const struct of_device_id mttcan_of_table[] = {
	{ .compatible = "st,stm32mp15-mttcan" },
	{},
};

MODULE_DEVICE_TABLE(of, mttcan_of_table);

static inline void mttcan_pm_runtime_enable(const struct mttcan_priv *priv)
{
	if (priv->device)
		pm_runtime_enable(priv->device);
}

static inline void mttcan_pm_runtime_disable(const struct mttcan_priv *priv)
{
	if (priv->device)
		pm_runtime_disable(priv->device);
}

static inline void mttcan_pm_runtime_get_sync(const struct mttcan_priv *priv)
{
	if (priv->device)
		pm_runtime_get_sync(priv->device);
}

static inline void mttcan_pm_runtime_put_sync(const struct mttcan_priv *priv)
{
	if (priv->device)
		pm_runtime_put_sync(priv->device);
}

static u32 mttcan_get_timestamp(struct mttcan_priv *priv)
{
	return ttcan_read32(priv->ttcan, ADR_MTTCAN_TSCV) & GENMASK(15, 0);
}

/* Queue a received skb (frame or error frame) into the rx-offload queue,
 * sorted by the 16 bit hardware timestamp. The timestamp is shifted to the
 * upper 16 bits to keep the u32 comparison of rx-offload steady around the
 * overflow of the 16 bit timestamp counter.
 */
static void mttcan_queue_skb(struct mttcan_priv *priv, struct sk_buff *skb,
			     u32 timestamp)
{
	if (can_rx_offload_queue_timestamp(&priv->offload, skb,
					   timestamp << 16))
		priv->dev->stats.rx_fifo_errors++;
}

static void mttcan_handle_lost_frame(struct net_device *dev)
{
	struct mttcan_priv *priv = netdev_priv(dev);
	struct net_device_stats *stats = &dev->stats;
	struct sk_buff *skb;
	struct can_frame *frame;

	stats->rx_errors++;
	stats->rx_over_errors++;

	skb = alloc_can_err_skb(dev, &frame);
	if (unlikely(!skb))
		return;

	frame->can_id |= CAN_ERR_CRTL;
	frame->data[1] = CAN_ERR_CRTL_RX_OVERFLOW;
	mttcan_queue_skb(priv, skb, mttcan_get_timestamp(priv));
}

static void mttcan_rx_hwtstamp(struct mttcan_priv *priv,
			       struct sk_buff *skb, struct ttcanfd_frame *msg)
{
	u64 ns;
	unsigned long flags;
	struct skb_shared_hwtstamps *hwtstamps = skb_hwtstamps(skb);

	raw_spin_lock_irqsave(&priv->tc_lock, flags);
	ns = timecounter_cyc2time(&priv->tc, msg->tstamp);
	raw_spin_unlock_irqrestore(&priv->tc_lock, flags);

	memset(hwtstamps, 0, sizeof(struct skb_shared_hwtstamps));
	hwtstamps->hwtstamp = ns_to_ktime(ns);
}

/* read one message from the message RAM and queue it into rx-offload */
static void mttcan_read_frame(struct mttcan_priv *priv, u32 read_addr)
{
	struct net_device *dev = priv->dev;
	struct net_device_stats *stats = &dev->stats;
	struct ttcanfd_frame msg = {};
	struct canfd_frame *cf;
	struct sk_buff *skb;

	ttcan_read_rx_msg_ram(priv->ttcan, read_addr, &msg);

	if (msg.flags & CAN_FD_FLAG)
		skb = alloc_canfd_skb(dev, &cf);
	else
		skb = alloc_can_skb(dev, (struct can_frame **)&cf);
	if (!skb) {
		stats->rx_dropped++;
		return;
	}

	cf->can_id = msg.can_id;
	if (msg.flags & CAN_FD_FLAG) {
		cf->len = msg.d_len;
		cf->flags |= msg.flags & (CANFD_BRS | CANFD_ESI);
	} else {
		cf->len = min_t(u8, msg.d_len, CAN_MAX_DLEN);
	}

	if (!(cf->can_id & CAN_RTR_FLAG)) {
		memcpy(cf->data, msg.data, cf->len);
		stats->rx_bytes += cf->len;
	}
	stats->rx_packets++;

	if (priv->hwts_rx_en)
		mttcan_rx_hwtstamp(priv, skb, &msg);

	mttcan_queue_skb(priv, skb, msg.tstamp);
}

static void mttcan_rx_fifo(struct mttcan_priv *priv, unsigned int fifo)
{
	struct ttcan_controller *ttcan = priv->ttcan;
	u32 status_reg = fifo ? ADR_MTTCAN_RXF1S : ADR_MTTCAN_RXF0S;
	u32 ack_reg = fifo ? ADR_MTTCAN_RXF1A : ADR_MTTCAN_RXF0A;
	u32 fill_mask = fifo ? MTT_RXF1S_F1FL_MASK : MTT_RXF0S_F0FL_MASK;
	u32 gi_mask = fifo ? MTT_RXF1S_F1GI_MASK : MTT_RXF0S_F0GI_MASK;
	u32 gi_shift = fifo ? MTT_RXF1S_F1GI_SHIFT : MTT_RXF0S_F0GI_SHIFT;
	u32 off = ttcan->mram_cfg[fifo ? MRAM_RXF1 : MRAM_RXF0].off;
	u32 esize = fifo ? ttcan->e_size.rx_fifo1 : ttcan->e_size.rx_fifo0;
	unsigned int budget = ttcan->mram_cfg[fifo ? MRAM_RXF1 : MRAM_RXF0].num;
	u32 rxfs, get_idx;

	rxfs = ttcan_read32(ttcan, status_reg);
	while ((rxfs & fill_mask) && budget--) {
		get_idx = (rxfs & gi_mask) >> gi_shift;
		mttcan_read_frame(priv, off + get_idx * esize);
		ttcan_write32(ttcan, ack_reg, get_idx);
		rxfs = ttcan_read32(ttcan, status_reg);
	}
}

static void mttcan_rx_buffers(struct mttcan_priv *priv)
{
	struct ttcan_controller *ttcan = priv->ttcan;
	u32 off = ttcan->mram_cfg[MRAM_RXB].off;
	u32 esize = ttcan->e_size.rx_buffer;
	u32 ndat, idx;
	int i;

	for (i = 0; i < 2; i++) {
		u32 reg = i ? ADR_MTTCAN_NDAT2 : ADR_MTTCAN_NDAT1;

		ndat = ttcan_read32(ttcan, reg);
		while (ndat) {
			idx = __ffs(ndat);
			mttcan_read_frame(priv, off + (i * 32 + idx) * esize);
			ttcan_write32(ttcan, reg, BIT(idx));
			ndat &= ~BIT(idx);
		}
	}
}

static enum can_state mttcan_psr_to_state(u32 psr)
{
	if (psr & MTT_PSR_BO_MASK)
		return CAN_STATE_BUS_OFF;
	if (psr & MTT_PSR_EP_MASK)
		return CAN_STATE_ERROR_PASSIVE;
	if (psr & MTT_PSR_EW_MASK)
		return CAN_STATE_ERROR_WARNING;
	return CAN_STATE_ERROR_ACTIVE;
}

/* report CAN state changes (in both directions) with the CAN core helpers */
static void mttcan_handle_state_change(struct net_device *dev, u32 psr)
{
	struct mttcan_priv *priv = netdev_priv(dev);
	enum can_state new_state = mttcan_psr_to_state(psr);
	enum can_state tx_state, rx_state;
	unsigned int txerr, rxerr;
	struct can_frame *cf;
	struct sk_buff *skb;
	u32 ecr;

	if (new_state == priv->can.state)
		return;

	ecr = ttcan_read_ecr(priv->ttcan);
	rxerr = (ecr & MTT_ECR_REC_MASK) >> MTT_ECR_REC_SHIFT;
	txerr = (ecr & MTT_ECR_TEC_MASK) >> MTT_ECR_TEC_SHIFT;
	/* REC is a 7 bit field, RP indicates the receive error passive level */
	if (ecr & MTT_ECR_RP_MASK)
		rxerr = max(rxerr, 128U);

	tx_state = txerr >= rxerr ? new_state : CAN_STATE_ERROR_ACTIVE;
	rx_state = txerr <= rxerr ? new_state : CAN_STATE_ERROR_ACTIVE;

	skb = alloc_can_err_skb(dev, &cf);
	can_change_state(dev, skb ? cf : NULL, tx_state, rx_state);

	if (new_state == CAN_STATE_BUS_OFF) {
		/* The controller sets CCCR.INIT on its own when going bus-off.
		 * Disable all interrupts until the restart (by the CAN core
		 * after restart-ms or manually) to not hog the CPU.
		 */
		ttcan_set_intrpts(priv->ttcan, 0);
		can_bus_off(dev);
	} else if (skb) {
		cf->can_id |= CAN_ERR_CNT;
		cf->data[6] = min(txerr, 255U);
		cf->data[7] = min(rxerr, 255U);
	}

	if (skb)
		mttcan_queue_skb(priv, skb, mttcan_get_timestamp(priv));
}

static int mttcan_handle_bus_err(struct net_device *dev,
				 enum ttcan_lec_type lec_type)
{
	struct mttcan_priv *priv = netdev_priv(dev);
	struct net_device_stats *stats = &dev->stats;
	struct can_frame *cf;
	struct sk_buff *skb;

	if (lec_type == LEC_NO_ERROR)
		return 0;
	/* propagate the error condition to the CAN stack */
	skb = alloc_can_err_skb(dev, &cf);
	if (unlikely(!skb))
		return 0;

	/* common for all type of bus errors */
	priv->can.can_stats.bus_error++;
	stats->rx_errors++;
	cf->can_id |= CAN_ERR_PROT | CAN_ERR_BUSERROR;
	cf->data[2] |= CAN_ERR_PROT_UNSPEC;

	switch (lec_type) {
	case LEC_STUFF_ERROR:
		netdev_err(dev, "Stuff Error Detected\n");
		cf->data[2] |= CAN_ERR_PROT_STUFF;
		break;
	case LEC_FORM_ERROR:
		netdev_err(dev, "Format Error Detected\n");
		cf->data[2] |= CAN_ERR_PROT_FORM;
		break;
	case LEC_ACK_ERROR:
		if (printk_ratelimit())
			netdev_err(dev, "Acknowledgement Error Detected\n");
		cf->data[3] |= (CAN_ERR_PROT_LOC_ACK |
				CAN_ERR_PROT_LOC_ACK_DEL);
		break;
	case LEC_BIT1_ERROR:
		netdev_err(dev, "Bit1 Error Detected\n");
		cf->data[2] |= CAN_ERR_PROT_BIT1;
		break;
	case LEC_BIT0_ERROR:
		netdev_err(dev, "Bit0 Error Detected\n");
		cf->data[2] |= CAN_ERR_PROT_BIT0;
		break;
	case LEC_CRC_ERROR:
		netdev_err(dev, "CRC Error Detected\n");
		cf->data[3] |= (CAN_ERR_PROT_LOC_CRC_SEQ |
				CAN_ERR_PROT_LOC_CRC_DEL);
		break;
	default:
		break;
	}

	mttcan_queue_skb(priv, skb, mttcan_get_timestamp(priv));
	return 1;
}

/* Tx completion via the Tx event FIFO: the message marker (MM) of the event
 * is the Tx buffer/FIFO index, the Tx timestamp is used to sort the echo skb
 * into the rx-offload queue in the right order with the received frames.
 */
static void mttcan_tx_event(struct net_device *dev)
{
	struct mttcan_priv *priv = netdev_priv(dev);
	struct ttcan_controller *ttcan = priv->ttcan;
	struct net_device_stats *stats = &dev->stats;
	struct mttcan_tx_evt_element txevt;
	unsigned int budget = ttcan->tx_config.evt_q_num;
	u32 txefs, get_idx, msg_no, timestamp;

	spin_lock(&priv->tx_lock);

	txefs = ttcan_read32(ttcan, ADR_MTTCAN_TXEFS);
	while ((txefs & MTT_TXEFS_EFFL_MASK) && budget--) {
		get_idx = (txefs & MTT_TXEFS_EFGI_MASK) >> MTT_TXEFS_EFGI_SHIFT;
		ttcan_read_txevt_ram(ttcan, ttcan->mram_cfg[MRAM_TXE].off +
				     get_idx * TX_EVENT_FIFO_ELEM_SIZE, &txevt);
		ttcan_write32(ttcan, ADR_MTTCAN_TXEFA, get_idx);

		msg_no = (txevt.f1 & MTT_TXEVT_ELE_F1_MM_MASK) >>
			MTT_TXEVT_ELE_F1_MM_SHIFT;
		timestamp = (txevt.f1 & MTT_TXEVT_ELE_F1_TXTS_MASK) >>
			MTT_TXEVT_ELE_F1_TXTS_SHIFT;

		if (msg_no < MTT_CAN_TX_OBJ_NUM &&
		    test_and_clear_bit(msg_no, &ttcan->tx_object)) {
			stats->tx_bytes +=
				can_rx_offload_get_echo_skb_queue_timestamp(&priv->offload,
									    msg_no,
									    timestamp << 16,
									    NULL);
			stats->tx_packets++;
		}

		txefs = ttcan_read32(ttcan, ADR_MTTCAN_TXEFS);
	}

	if (netif_queue_stopped(dev))
		netif_wake_queue(dev);

	spin_unlock(&priv->tx_lock);
}

/* Tx completion via TXBTO, used when no Tx event FIFO is configured */
static void mttcan_tx_complete(struct net_device *dev)
{
	struct mttcan_priv *priv = netdev_priv(dev);
	struct ttcan_controller *ttcan = priv->ttcan;
	struct net_device_stats *stats = &dev->stats;
	u32 msg_no;
	u32 completed_tx;

	spin_lock(&priv->tx_lock);
	completed_tx = ttcan_read_tx_complete_reg(ttcan);

	/* apply mask to consider only active CAN Tx transactions */
	completed_tx &= ttcan->tx_object;

	while (completed_tx) {
		msg_no = __ffs(completed_tx);
		clear_bit(msg_no, &ttcan->tx_object);
		stats->tx_packets++;
		stats->tx_bytes +=
			can_rx_offload_get_echo_skb_queue_timestamp(&priv->offload,
								    msg_no,
								    mttcan_get_timestamp(priv) << 16,
								    NULL);
		completed_tx &= ~BIT(msg_no);
	}

	if (netif_queue_stopped(dev))
		netif_wake_queue(dev);
	spin_unlock(&priv->tx_lock);
}

static void mttcan_tx_cancelled(struct net_device *dev)
{
	struct mttcan_priv *priv = netdev_priv(dev);
	struct ttcan_controller *ttcan = priv->ttcan;
	struct net_device_stats *stats = &dev->stats;
	u32 buff_bit, cancelled_reg, cancelled_msg, msg_no;

	spin_lock(&priv->tx_lock);
	cancelled_reg = ttcan_read_tx_cancelled_reg(ttcan);

	/* cancelled_msg are newly cancelled message for current interrupt */
	cancelled_msg = (ttcan->tx_obj_cancelled ^ cancelled_reg) &
		~(ttcan->tx_obj_cancelled);
	ttcan->tx_obj_cancelled = cancelled_reg;

	if (cancelled_msg && netif_queue_stopped(dev))
		netif_wake_queue(dev);

	while (cancelled_msg) {
		msg_no = ffs(cancelled_msg) - 1;
		buff_bit = 1U << msg_no;
		if (ttcan->tx_object & buff_bit) {
			can_free_echo_skb(dev, msg_no, NULL);
			clear_bit(msg_no, &ttcan->tx_object);
			cancelled_msg &= ~(buff_bit);
			stats->tx_aborted_errors++;
		} else {
			pr_debug("%s TCF %x ttcan->tx_object %lx\n", __func__,
					cancelled_msg, ttcan->tx_object);
			break;
		}
	}
	spin_unlock(&priv->tx_lock);
}

static int mttcan_get_berr_counter(const struct net_device *dev,
				   struct can_berr_counter *bec)
{
	struct mttcan_priv *priv = netdev_priv(dev);
	u32 ecr;

	mttcan_pm_runtime_get_sync(priv);

	ecr = ttcan_read_ecr(priv->ttcan);
	bec->rxerr = (ecr & MTT_ECR_REC_MASK) >> MTT_ECR_REC_SHIFT;
	bec->txerr = (ecr & MTT_ECR_TEC_MASK) >> MTT_ECR_TEC_SHIFT;

	mttcan_pm_runtime_put_sync(priv);

	return 0;
}

static int mttcan_do_set_bittiming(struct net_device *dev)
{
	int err = 0;
	struct mttcan_priv *priv = netdev_priv(dev);
	const struct can_bittiming *bt = &priv->can.bittiming;
	const struct can_bittiming *dbt = &priv->can.fd.data_bittiming;

	memcpy(&priv->ttcan->bt_config.nominal, bt,
		sizeof(struct can_bittiming));
	memcpy(&priv->ttcan->bt_config.data, dbt,
		sizeof(struct can_bittiming));

	if (priv->can.ctrlmode & CAN_CTRLMODE_FD)
		priv->ttcan->bt_config.fd_flags = CAN_FD_FLAG  | CAN_BRS_FLAG;
	else
		priv->ttcan->bt_config.fd_flags = 0;

	if (priv->can.ctrlmode & CAN_CTRLMODE_FD_NON_ISO)
		priv->ttcan->bt_config.fd_flags |= CAN_FD_NON_ISO_FLAG;

	err = ttcan_set_bitrate(priv);
	if (err) {
		netdev_err(priv->dev, "Unable to set bitrate\n");
		return err;
	}

	netdev_dbg(priv->dev, "bitrate set\n");
	return 0;
}

static void mttcan_controller_config(struct net_device *dev)
{
	struct mttcan_priv *priv = netdev_priv(dev);

	/* set CCCR.INIT and then CCCR.CCE */
	ttcan_set_config_change_enable(priv->ttcan);

	netdev_dbg(dev, "ctrlmode 0x%x\n", priv->can.ctrlmode);
	/* enable automatic retransmission */
	if ((priv->can.ctrlmode & CAN_CTRLMODE_ONE_SHOT) ||
		priv->tt_param[0])
		ttcan_disable_auto_retransmission(priv->ttcan, true);
	else
		ttcan_disable_auto_retransmission(priv->ttcan, false);

	if ((priv->can.ctrlmode & CAN_CTRLMODE_LOOPBACK) &&
	    (priv->can.ctrlmode & CAN_CTRLMODE_LISTENONLY)) {
		/* internal loopback mode : useful for self-test function */
		ttcan_set_bus_monitoring_mode(priv->ttcan, true);
		ttcan_set_loopback(priv->ttcan);

	} else if (priv->can.ctrlmode & CAN_CTRLMODE_LOOPBACK) {
		/* external loopback mode : useful for self-test function */
		ttcan_set_bus_monitoring_mode(priv->ttcan, false);
		ttcan_set_loopback(priv->ttcan);

	} else if (priv->can.ctrlmode & CAN_CTRLMODE_LISTENONLY) {
		/* silent mode : bus-monitoring mode */
		ttcan_set_bus_monitoring_mode(priv->ttcan, true);
	} else
		/* clear bus montor or external loopback mode */
		ttcan_set_normal_mode(priv->ttcan);

	/* set bit timing and start controller */
	mttcan_do_set_bittiming(dev);
}

/* Adjust the timer by resetting the timecounter structure periodically */
static void mttcan_timer_cb(struct timer_list *timer)
{
	unsigned long flags;
	u64 tref;
	struct mttcan_priv *priv = container_of(timer, struct mttcan_priv, timer);

	raw_spin_lock_irqsave(&priv->tc_lock, flags);
	tref = ktime_to_ns(ktime_get());
	timecounter_init(&priv->tc, &priv->cc, tref);
	raw_spin_unlock_irqrestore(&priv->tc_lock, flags);
	mod_timer(&priv->timer,
			jiffies + (msecs_to_jiffies(MTTCAN_HWTS_ROLLOVER)));
}

static void mttcan_start(struct net_device *dev)
{
	struct mttcan_priv *priv = netdev_priv(dev);
	struct ttcan_controller *ttcan = priv->ttcan;
	u32 psr;

	/* Setting CCCR.CCE in mttcan_controller_config() resets the Tx
	 * FIFO/buffer state of the controller (TXBRP, TXFQS, TXBTO, TXBCF).
	 * The echo skbs of pending frames are freed by the CAN core before a
	 * restart (can_restart()) and in close_candev().
	 */
	ttcan->tx_object = 0;
	ttcan->tx_obj_cancelled = 0;

	psr = ttcan_read_psr(ttcan);
	if (psr & MTT_PSR_BO_MASK)
		/* the bus-off recovery is done by the controller */
		priv->can.state = CAN_STATE_ERROR_ACTIVE;
	else
		priv->can.state = mttcan_psr_to_state(psr);

	mttcan_controller_config(dev);

	ttcan_clear_intr(ttcan);
	ttcan_clear_tt_intr(ttcan);

	/* start Tx/Rx and enable protected mode. After a bus-off the
	 * controller waits for 129 occurrences of bus idle before it takes
	 * part in the bus activities again.
	 */
	if (!priv->tt_param[0])
		ttcan_reset_init(ttcan);

	ttcan_set_intrpts(priv->ttcan, 1);
}

static void mttcan_stop(struct mttcan_priv *priv)
{
	ttcan_set_intrpts(priv->ttcan, 0);

	priv->can.state = CAN_STATE_STOPPED;

	ttcan_set_config_change_enable(priv->ttcan);
}

static int mttcan_set_mode(struct net_device *dev, enum can_mode mode)
{
	switch (mode) {
	case CAN_MODE_START:
		mttcan_start(dev);
		netif_wake_queue(dev);
		break;
	default:
		return -EOPNOTSUPP;
	}
	return 0;
}

static struct net_device *alloc_mttcan_dev(void)
{
	struct net_device *dev;
	struct mttcan_priv *priv;
	int err;

	dev = alloc_candev(sizeof(struct mttcan_priv), MTT_CAN_TX_OBJ_NUM);
	if (!dev)
		return NULL;

	/* TODO:- check if we need to disable local loopback */
	dev->flags = (IFF_NOARP | IFF_ECHO);

	priv = netdev_priv(dev);

	priv->dev = dev;
	priv->can.bittiming_const = &mttcan_normal_bittiming_const;
	priv->can.fd.data_bittiming_const = &mttcan_data_bittiming_const;
	priv->can.do_set_bittiming = mttcan_do_set_bittiming;
	priv->can.do_set_mode = mttcan_set_mode;
	priv->can.do_get_berr_counter = mttcan_get_berr_counter;
	priv->can.ctrlmode_supported = CAN_CTRLMODE_LOOPBACK |
	    CAN_CTRLMODE_LISTENONLY | CAN_CTRLMODE_FD | CAN_CTRLMODE_FD_NON_ISO
	    | CAN_CTRLMODE_BERR_REPORTING | CAN_CTRLMODE_ONE_SHOT;

	err = can_rx_offload_add_manual(dev, &priv->offload,
					MTT_CAN_NAPI_WEIGHT);
	if (err) {
		free_candev(dev);
		return NULL;
	}

	return dev;
}

static void mttcan_handle_errors(struct net_device *dev, u32 ir, u32 psr)
{
	struct mttcan_priv *priv = netdev_priv(dev);

	if (ir & (MTT_IR_EW_MASK | MTT_IR_EP_MASK | MTT_IR_BO_MASK))
		mttcan_handle_state_change(dev, psr);

	/* Handle Bus error change */
	if ((priv->can.ctrlmode & CAN_CTRLMODE_BERR_REPORTING) &&
	    (ir & (MTT_IR_PED_MASK | MTT_IR_PEA_MASK))) {
		enum ttcan_lec_type lec;

		if (ir & MTT_IR_PEA_MASK)
			lec = (psr & MTT_PSR_LEC_MASK) >> MTT_PSR_LEC_SHIFT;
		else
			lec = (psr & MTT_PSR_DLEC_MASK) >> MTT_PSR_DLEC_SHIFT;
		mttcan_handle_bus_err(dev, lec);
	}

	if (ir & MTT_IR_WDI_MASK)
		netdev_warn(dev, "Message RAM watchdog not handled\n");
	if (ir & MTT_IR_BEC_MASK)
		netdev_warn(dev, "mram Bit error detected and corrected\n");
	if (ir & MTT_IR_BEU_MASK)
		netdev_warn(dev, "mram Bit error detected and uncorrected\n");
}

static const char * const mttcan_ttir_names[MTTCAN_TTIR_NUM] = {
	"SBC", "SMC", "CSM", "SOG", "RTMI", "TTMI", "SWE", "GTW", "GTD",
	"GTE", "TXU", "TXO", "SE1", "SE2", "ELC", "IWT", "WT", "AW", "CER",
};

static void mttcan_handle_tt_irq(struct net_device *dev, u32 ttir)
{
	struct mttcan_priv *priv = netdev_priv(dev);
	u32 err = ttir & MTTCAN_TTIR_ERRORS;
	unsigned long bits = ttir;
	unsigned int bit;

	/* count the TT interrupts instead of logging the regular events
	 * (start of basic/matrix cycle, start of gap, ...)
	 */
	for_each_set_bit(bit, &bits, MTTCAN_TTIR_NUM)
		priv->tt_irq_count[bit]++;

	/* If tt_stop > 0, then stop when TT interrupt count > tt_stop */
	if (priv->tt_param[1] && priv->tt_intrs++ > priv->tt_param[1])
		ttcan_set_config_change_enable(priv->ttcan);

	if (err && net_ratelimit()) {
		bits = err;
		for_each_set_bit(bit, &bits, MTTCAN_TTIR_NUM)
			netdev_warn(dev, "TT error %s, TTOST 0x%08x\n",
				    mttcan_ttir_names[bit],
				    ttcan_get_ttost(priv->ttcan));
	}
}

/* TT interrupts on interrupt line 1 */
static irqreturn_t mttcan_tt_isr(int irq, void *dev_id)
{
	struct net_device *dev = (struct net_device *)dev_id;
	struct mttcan_priv *priv = netdev_priv(dev);
	u32 ttir;

	ttir = ttcan_read_ttir(priv->ttcan);
	if (!ttir)
		return IRQ_NONE;

	/* acknowledge exactly the interrupts handled in this run */
	ttcan_ttir_write(priv->ttcan, ttir);
	mttcan_handle_tt_irq(dev, ttir);

	return IRQ_HANDLED;
}

static irqreturn_t mttcan_isr(int irq, void *dev_id)
{
	struct net_device *dev = (struct net_device *)dev_id;
	struct mttcan_priv *priv = netdev_priv(dev);
	struct ttcan_controller *ttcan = priv->ttcan;
	u32 ir, ttir, psr;

	ir = ttcan_read_ir(ttcan);
	/* TT interrupts are handled here only without interrupt line 1 */
	ttir = ttcan->tt_irq_line1 ? 0 : ttcan_read_ttir(ttcan);

	if (!ir && !ttir)
		return IRQ_NONE;

	/* acknowledge exactly the interrupts handled in this run */
	if (ir)
		ttcan_ir_write(ttcan, ir);
	if (ttir)
		ttcan_ttir_write(ttcan, ttir);

	if (ir & MTTCAN_ERR_INTR) {
		psr = ttcan_read_psr(ttcan);
		mttcan_handle_errors(dev, ir, psr);
	}

	if (ir & MTT_IR_TOO_MASK)
		netdev_warn(dev, "Rx timeout not handled\n");

	/* Rx FIFOs, Rx buffers */
	if (ir & MTT_IR_RF0L_MASK) {
		netdev_warn(dev, "some msgs lost in Rx FIFO 0\n");
		mttcan_handle_lost_frame(dev);
	}
	if (ir & MTT_IR_RF1L_MASK) {
		netdev_warn(dev, "some msgs lost in Rx FIFO 1\n");
		mttcan_handle_lost_frame(dev);
	}
	if (ir & (MTT_IR_RF0N_MASK | MTT_IR_RF0W_MASK | MTT_IR_RF0F_MASK))
		mttcan_rx_fifo(priv, 0);
	if (ir & (MTT_IR_RF1N_MASK | MTT_IR_RF1W_MASK | MTT_IR_RF1F_MASK))
		mttcan_rx_fifo(priv, 1);
	if (ir & MTT_IR_DRX_MASK)
		mttcan_rx_buffers(priv);

	/* Tx completion / cancellation
	 *
	 * TCF interrupt is set when transmission cancellation is requested
	 * by TXBCR register but in case where DAR (one-shot) is set the Tx
	 * buffers which transmission is not complete due to some reason are
	 * not retransmitted and for those buffers the corresponding bit in
	 * TXBCF is set. Handle them to release Tx queue lockup in software.
	 */
	if ((ir & MTT_IR_TCF_MASK) ||
	    (priv->can.ctrlmode & CAN_CTRLMODE_ONE_SHOT))
		mttcan_tx_cancelled(dev);

	if (ttcan->tx_config.evt_q_num) {
		if (ir & (MTT_IR_TEFN_MASK | MTT_IR_TEFW_MASK |
			  MTT_IR_TEFF_MASK))
			mttcan_tx_event(dev);
		if (ir & MTT_IR_TEFL_MASK)
			netdev_warn_once(dev, "Tx event lost\n");
	} else if (ir & MTT_IR_TC_MASK) {
		mttcan_tx_complete(dev);
	}

	if (ttir)
		mttcan_handle_tt_irq(dev, ttir);

	can_rx_offload_irq_finish(&priv->offload);

	return IRQ_HANDLED;
}

static int mttcan_power_up(struct mttcan_priv *priv)
{
	mttcan_pm_runtime_get_sync(priv);

	return ttcan_set_power(priv->ttcan, 1);
}

static int mttcan_power_down(struct net_device *dev)
{
	struct mttcan_priv *priv = netdev_priv(dev);

	if (ttcan_set_power(priv->ttcan, 0))
		return -ETIMEDOUT;

	mttcan_pm_runtime_put_sync(priv);

	return 0;
}

static int mttcan_open(struct net_device *dev)
{
	int err;
	struct mttcan_priv *priv = netdev_priv(dev);

	mttcan_pm_runtime_get_sync(priv);

	err = mttcan_power_up(priv);
	if (err) {
		netdev_err(dev, "unable to power on\n");
		goto exit_open_fail;
	}
	err = open_candev(dev);
	if (err) {
		netdev_err(dev, "failed to open can device\n");
		goto exit_open_fail;
	}

	err = request_irq(dev->irq, mttcan_isr, 0, dev->name, dev);
	if (err < 0) {
		netdev_err(dev, "failed to request interrupt\n");
		goto fail;
	}

	if (priv->ttcan->tt_irq_line1) {
		err = request_irq(priv->tt_irq, mttcan_tt_isr, 0, dev->name,
				  dev);
		if (err < 0) {
			netdev_err(dev, "failed to request TT interrupt\n");
			free_irq(dev->irq, dev);
			goto fail;
		}
	}

	can_rx_offload_enable(&priv->offload);
	mttcan_start(dev);
	netif_start_queue(dev);

	return 0;

fail:
	close_candev(dev);
exit_open_fail:
	mttcan_pm_runtime_put_sync(priv);
	return err;
}

static int mttcan_close(struct net_device *dev)
{
	struct mttcan_priv *priv = netdev_priv(dev);

	netif_stop_queue(dev);
	mttcan_stop(priv);
	can_rx_offload_disable(&priv->offload);
	if (priv->ttcan->tt_irq_line1)
		free_irq(priv->tt_irq, dev);
	free_irq(dev->irq, dev);

	/* When we do power_down, it resets the mttcan HW by setting
	 * INIT bit. This clears the internal state of mttcan HW.
	 * We also then need to clear the internal states of driver.
	 */
	priv->ttcan->tx_object = 0;
	priv->hwts_rx_en = false;

	close_candev(dev);
	mttcan_power_down(dev);
	mttcan_pm_runtime_put_sync(priv);

	return 0;
}

static netdev_tx_t mttcan_start_xmit(struct sk_buff *skb,
				     struct net_device *dev)
{
	int msg_no = -1;
	struct mttcan_priv *priv = netdev_priv(dev);
	struct canfd_frame *frame = (struct canfd_frame *)skb->data;
	unsigned long flags;

	if (can_dropped_invalid_skb(dev, skb))
		return NETDEV_TX_OK;

	if (can_is_canfd_skb(skb))
		frame->flags |= CAN_FD_FLAG;

	spin_lock_irqsave(&priv->tx_lock, flags);

	/* Write Tx message to controller */
	msg_no = ttcan_tx_msg_buffer_write(priv->ttcan,
			(struct ttcanfd_frame *)frame);
	if (msg_no < 0)
		msg_no = ttcan_tx_fifo_queue_msg(priv->ttcan,
				(struct ttcanfd_frame *)frame);

	if (msg_no < 0) {
		netif_stop_queue(dev);
		spin_unlock_irqrestore(&priv->tx_lock, flags);
		return NETDEV_TX_BUSY;
	}
	can_put_echo_skb(skb, dev, msg_no, 0);

	/* Set go bit for non-TTCAN messages */
	if (!priv->tt_param[0])
		ttcan_tx_trigger_msg_transmit(priv->ttcan, msg_no);

	/* State management for Tx complete/cancel processing */
	if (test_and_set_bit(msg_no, &priv->ttcan->tx_object) &&
		printk_ratelimit())
		netdev_err(dev, "Writing to occupied echo_skb buffer\n");
	clear_bit(msg_no, &priv->ttcan->tx_obj_cancelled);

	spin_unlock_irqrestore(&priv->tx_lock, flags);

	return NETDEV_TX_OK;
}

static int mttcan_change_mtu(struct net_device *dev, int new_mtu)
{
	if (dev->flags & IFF_UP)
		return -EBUSY;

	if (new_mtu != CANFD_MTU)
		dev->mtu = new_mtu;
	return 0;
}

static void mttcan_init_cyclecounter(struct mttcan_priv *priv)
{
	priv->cc.read = ttcan_read_ts_cntr;
	priv->cc.mask = CLOCKSOURCE_MASK(16);
	priv->cc.shift = 0;

	priv->cc.mult = div_u64((u64)NSEC_PER_SEC * priv->ttcan->ts_prescalar,
				priv->ttcan->bt_config.nominal.bitrate);
}

static int mttcan_handle_hwtstamp_set(struct mttcan_priv *priv,
				      struct ifreq *ifr)
{
	struct hwtstamp_config config;
	unsigned long flags;
	u64 tref;
	bool rx_config_chg = false;

	if (copy_from_user(&config, ifr->ifr_data,
			   sizeof(struct hwtstamp_config)))
		return -EFAULT;

	/* reserved for future extensions */
	if (config.flags)
		return -EINVAL;
	switch (config.tx_type) {
	case HWTSTAMP_TX_OFF:
		break;
	default:
		return -ERANGE;
	}

	switch (config.rx_filter) {
		/* time stamp no incoming packet at all */
	case HWTSTAMP_FILTER_NONE:
		config.rx_filter = HWTSTAMP_FILTER_NONE;
		if (priv->hwts_rx_en == true)
			rx_config_chg = true;
		priv->hwts_rx_en = false;
		break;
		/* time stamp any incoming packet */
	case HWTSTAMP_FILTER_ALL:
		/* the internal timestamp counter counts nominal bit times */
		if (priv->can.ctrlmode & CAN_CTRLMODE_FD) {
			netdev_err(priv->dev,
				   "HW Timestamp not supported in FD mode\n");
			return -ERANGE;
		}

		config.rx_filter = HWTSTAMP_FILTER_ALL;
		if (priv->hwts_rx_en == false)
			rx_config_chg = true;
		break;
	default:
		return -ERANGE;
	}

	priv->hwtstamp_config = config;
	/* Setup hardware time stamping cyclecounter */
	if (rx_config_chg && (config.rx_filter == HWTSTAMP_FILTER_ALL)) {
		mttcan_init_cyclecounter(priv);

		/* the kernel monotonic clock is the time base */
		raw_spin_lock_irqsave(&priv->tc_lock, flags);
		tref = ktime_to_ns(ktime_get());
		timecounter_init(&priv->tc, &priv->cc, tref);
		priv->hwts_rx_en = true;
		raw_spin_unlock_irqrestore(&priv->tc_lock, flags);

		mod_timer(&priv->timer, jiffies +
			  (msecs_to_jiffies(MTTCAN_HWTS_ROLLOVER)));
	}

	return (copy_to_user(ifr->ifr_data, &config,
			sizeof(struct hwtstamp_config))) ? -EFAULT : 0;
}

static int mttcan_handle_hwtstamp_get(struct mttcan_priv *priv,
		struct ifreq *ifr)
{
	return copy_to_user(ifr->ifr_data, &priv->hwtstamp_config,
			sizeof(struct hwtstamp_config)) ? -EFAULT : 0;
}

static int mttcan_ioctl(struct net_device *dev, struct ifreq *ifr, int cmd)
{
	struct mttcan_priv *priv = netdev_priv(dev);
	int ret = 0;

	spin_lock(&priv->tslock);
	switch (cmd) {
	case SIOCSHWTSTAMP:
		ret = mttcan_handle_hwtstamp_set(priv, ifr);
		break;
	case SIOCGHWTSTAMP:
		ret = mttcan_handle_hwtstamp_get(priv, ifr);
		break;
	default:
		ret = -EOPNOTSUPP;
	}
	spin_unlock(&priv->tslock);

	return ret;
}

static const struct net_device_ops mttcan_netdev_ops = {
	.ndo_open = mttcan_open,
	.ndo_stop = mttcan_close,
	.ndo_start_xmit = mttcan_start_xmit,
	.ndo_change_mtu = mttcan_change_mtu,
	.ndo_eth_ioctl = mttcan_ioctl,
};

static int register_mttcan_dev(struct net_device *dev)
{
	int err;

	dev->netdev_ops = &mttcan_netdev_ops;
	err = register_candev(dev);

	return err;
}

static int mttcan_prepare_clock(struct mttcan_priv *priv)
{
	int err;

	mttcan_pm_runtime_enable(priv);

	err = clk_prepare_enable(priv->host_clk);
	if (err) {
		dev_err(priv->device, "hclk enable failed\n");
		return err;
	}

	err = clk_prepare_enable(priv->can_clk);
	if (err) {
		dev_err(priv->device, "cclk enable failed\n");
		clk_disable_unprepare(priv->host_clk);
	}

	return err;
}

static void mttcan_unprepare_clock(struct mttcan_priv *priv)
{
	clk_disable_unprepare(priv->can_clk);
	clk_disable_unprepare(priv->host_clk);
}

static void unregister_mttcan_dev(struct net_device *dev)
{
	struct mttcan_priv *priv = netdev_priv(dev);

	unregister_candev(dev);
	mttcan_pm_runtime_disable(priv);
}

static void free_mttcan_dev(struct net_device *dev)
{
	struct mttcan_priv *priv = netdev_priv(dev);

	can_rx_offload_del(&priv->offload);
	free_candev(dev);
}

static int mttcan_get_clocks(struct mttcan_priv *priv)
{
	priv->host_clk = devm_clk_get(priv->device, "hclk");
	if (IS_ERR(priv->host_clk))
		return dev_err_probe(priv->device, PTR_ERR(priv->host_clk),
				     "no hclk clock defined\n");

	priv->can_clk = devm_clk_get(priv->device, "cclk");
	if (IS_ERR(priv->can_clk))
		return dev_err_probe(priv->device, PTR_ERR(priv->can_clk),
				     "no cclk clock defined\n");

	/* clock parents and rates are set up by the device tree
	 * (e.g. assigned-clocks) - use the clocks as they are
	 */
	priv->can.clock.freq = clk_get_rate(priv->can_clk);
	if (!priv->can.clock.freq) {
		dev_err(priv->device, "cclk clock rate is 0\n");
		return -EINVAL;
	}

	return 0;
}

static int mttcan_controller_reset(struct mttcan_priv *priv)
{
	struct reset_control *rstc;

	/* The reset line is shared with other CAN controllers (e.g. the
	 * M_CAN FDCAN2 of the STM32MP15): do not trigger a reset, just keep
	 * the reset deasserted while the driver is bound.
	 */
	rstc = devm_reset_control_get_optional_shared_deasserted(priv->device,
								 NULL);
	if (IS_ERR(rstc))
		return dev_err_probe(priv->device, PTR_ERR(rstc),
				     "failed to get shared reset\n");

	return 0;
}

static int mttcan_probe(struct platform_device *pdev)
{
	int ret = 0;
	int irq = 0;
	void __iomem *regs = NULL;
	void __iomem *mram_addr = NULL;
	struct net_device *dev;
	struct mttcan_priv *priv;
	struct resource *mesg_ram, *ctrl_res;
	struct device_node *np;

	np = pdev->dev.of_node;
	if (!np) {
		dev_err(&pdev->dev, "No valid device node, probe failed\n");
		return -EINVAL;
	}

	/* get the platform data */
	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		ret = irq;
		goto exit;
	}

	/* allocate the mttcan device */

	dev = alloc_mttcan_dev();
	if (!dev) {
		ret = -ENOMEM;
		dev_err(&pdev->dev, "CAN device allocation failed\n");
		goto exit;
	}

	dev->irq = irq;
	priv = netdev_priv(dev);
	priv->device = &pdev->dev;

	/* same resource names as the M_CAN driver */
	ctrl_res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "m_can");
	mesg_ram = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						"message_ram");
	if (!ctrl_res || !mesg_ram) {
		ret = -ENODEV;
		dev_err(&pdev->dev, "Resource allocation failed\n");
		goto exit_free_can;
	}

	ret = mttcan_controller_reset(priv);
	if (ret) {
		dev_err(&pdev->dev, "Controller reset failed\n");
		goto exit_free_can;
	}

	regs = devm_ioremap_resource(&pdev->dev, ctrl_res);

	/* The message RAM may be shared with other CAN controllers (e.g.
	 * on the STM32MP15): map it without requesting the region.
	 */
	mram_addr = devm_ioremap(&pdev->dev, mesg_ram->start,
				 resource_size(mesg_ram));
	if (!mram_addr)
		mram_addr = IOMEM_ERR_PTR(-ENOMEM);

	if (IS_ERR(mram_addr) || IS_ERR(regs)) {
		dev_err(&pdev->dev, "failed to map can port\n");
		ret = -ENOMEM;
		goto exit_free_can;
	}

	ret = mttcan_get_clocks(priv);
	if (ret)
		goto exit_free_can;

	/* set device-tree properties */

	/* optional: time-triggered operation (tt-param = <tt_enable tt_stop>) */
	of_property_read_u32_array(np, "tt-param", priv->tt_param, 2);

	ret = -EINVAL;
	if (of_property_read_u32_array(np, "tx-config",
		priv->tx_conf, TX_CONF_MAX)) {
		dev_err(priv->device, "tx-config missing\n");
		goto exit_free_can;
	}
	if (of_property_read_u32_array(np, "rx-config",
		priv->rx_conf, RX_CONF_MAX)) {
		dev_err(priv->device, "rx-config missing\n");
		goto exit_free_can;
	}
	if (of_property_read_u32_array(np, "mram-params",
			priv->mram_param, MTT_CAN_MAX_MRAM_ELEMS)) {
		dev_err(priv->device, "mram-param missing\n");
		goto exit_free_can;
	}

	/* allocate controller struct memory and set fields */
	priv->ttcan =
	    devm_kzalloc(priv->device, sizeof(struct ttcan_controller),
			 GFP_KERNEL);
	if (!priv->ttcan) {
		dev_err(priv->device,
			"cannot allocate memory for ttcan_controller\n");
		ret = -ENOMEM;
		goto exit_free_can;
	}
	memset(priv->ttcan, 0, sizeof(struct ttcan_controller));
	priv->ttcan->base = regs;
	priv->ttcan->mram_base = mesg_ram->start;
	priv->ttcan->mram_size = mesg_ram->end - mesg_ram->start + 1;
	priv->ttcan->mram_vbase = mram_addr;

	/* TT interrupts on the second interrupt line (if available) */
	priv->tt_irq = platform_get_irq_byname_optional(pdev, "int1");
	if (priv->tt_param[0] && priv->tt_irq > 0)
		priv->ttcan->tt_irq_line1 = true;

	platform_set_drvdata(pdev, dev);
	SET_NETDEV_DEV(dev, &pdev->dev);


	ret = mttcan_prepare_clock(priv);
	if (ret)
		goto exit_free_device;

	ret = mttcan_hw_init(priv);
	if (ret)
		goto exit_unprepare_clock;

	ret = register_mttcan_dev(dev);
	if (ret) {
		dev_err(&pdev->dev, "registering %s failed (err=%d)\n",
			KBUILD_MODNAME, ret);
		goto exit_hw_deinit;
	}

	ret = mttcan_create_sys_files(&dev->dev);
	if (ret)
		goto exit_unreg_candev;

	timer_setup(&priv->timer, mttcan_timer_cb, 0);

	netdev_info(dev, "%s device registered (irq=%d, %s mode)\n",
		    KBUILD_MODNAME, dev->irq,
		    priv->tt_param[0] ? "time-triggered" : "event-driven");

	return 0;

exit_unreg_candev:
	unregister_mttcan_dev(dev);
exit_hw_deinit:
	mttcan_hw_deinit(priv);
exit_unprepare_clock:
	mttcan_unprepare_clock(priv);
exit_free_device:
	platform_set_drvdata(pdev, NULL);
exit_free_can:
	free_mttcan_dev(dev);
exit:
	dev_err(&pdev->dev, "probe failed\n");
	return ret;
}

static int mttcan_remove(struct platform_device *pdev)
{
	struct net_device *dev = platform_get_drvdata(pdev);
	struct mttcan_priv *priv = netdev_priv(dev);

	timer_delete_sync(&priv->timer);
	mttcan_delete_sys_files(&dev->dev);
	unregister_mttcan_dev(dev);
	mttcan_unprepare_clock(priv);
	platform_set_drvdata(pdev, NULL);
	free_mttcan_dev(dev);

	return 0;
}

#ifdef CONFIG_PM
static int mttcan_suspend(struct platform_device *pdev, pm_message_t state)
{
	int ret;
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct mttcan_priv *priv = netdev_priv(ndev);
	int timeout = CAN_MSG_FLUSH_TIMEOUT;

	if (netif_running(ndev)) {
		netif_stop_queue(ndev);
		netif_device_detach(ndev);
	}

	/* keep waiting until all requests are not sent on CAN bus. */
	while (ttcan_tx_req_pending(priv->ttcan) && timeout--)
		udelay(10);

	if (timeout <= 0)
		dev_err(&pdev->dev, "%s: CAN flush timeout happened.\n", __func__);

	if (ndev->flags & IFF_UP) {
		mttcan_stop(priv);
		ret = mttcan_power_down(ndev);
		if (ret) {
			netdev_err(ndev, "failed to enter power down mode\n");
			return ret;
		}
	}

	priv->can.state = CAN_STATE_SLEEPING;
	return 0;
}

static int mttcan_resume(struct platform_device *pdev)
{
	int ret;
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct mttcan_priv *priv = netdev_priv(ndev);

	if (ndev->flags & IFF_UP) {
		ret = mttcan_power_up(priv);
		if (ret)
			return ret;
	}

	if (priv->hwts_rx_en)
		mod_timer(&priv->timer,
			jiffies + (msecs_to_jiffies(MTTCAN_HWTS_ROLLOVER)));

	ret = mttcan_hw_reinit(priv);
	if (ret)
		return ret;

	if (ndev->flags & IFF_UP)
		mttcan_start(ndev);

	if (netif_running(ndev)) {
		netif_device_attach(ndev);
		netif_start_queue(ndev);
	}
	return 0;
}
#endif

static void mttcan_remove_wrapper(struct platform_device *pdev)
{
	mttcan_remove(pdev);
}

static struct platform_driver mttcan_plat_driver = {
	.driver = {
		   .name = KBUILD_MODNAME,
		   .owner = THIS_MODULE,
		   .of_match_table = of_match_ptr(mttcan_of_table),
		   },
	.probe = mttcan_probe,
	.remove = mttcan_remove_wrapper,
#ifdef CONFIG_PM
	.suspend = mttcan_suspend,
	.resume = mttcan_resume,
#endif
};

module_platform_driver(mttcan_plat_driver);
MODULE_AUTHOR("Manoj Chourasia <mchourasia@nvidia.com>");
MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Platform CAN bus driver for Bosch M_TTCAN controller");
