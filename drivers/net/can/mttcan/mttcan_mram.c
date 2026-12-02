/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022-2023, NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 */

#include "mttcan.h"

int ttcan_read_txevt_ram(struct mttcan_priv *priv, u32 read_addr,
				struct mttcan_tx_evt_element *txevt)
{
	void __iomem *msg_addr = read_addr + priv->mram_vbase;
	if (!txevt)
		return -1;

	txevt->f0 = readl(msg_addr);
	txevt->f1 = readl(msg_addr + CAN_WORD_IN_BYTES);

	return 0;
}

int ttcan_read_rx_msg_ram(struct mttcan_priv *priv, u64 read_addrs,
			  struct ttcanfd_frame *ttcanfd)
{
	u32 i = 0, byte_index;
	u32 msg_data;
	void __iomem *addr_in_msg_ram = read_addrs + priv->mram_vbase;
	int bytes_to_read = CANFD_MAX_DLEN;

	if (!ttcanfd)
		return -1;

	ttcanfd->flags |= CAN_DIR_RX;

	while (bytes_to_read) {
		msg_data =
		    readl(addr_in_msg_ram + (i * CAN_WORD_IN_BYTES));

		switch (i) {
		case 0:
			ttcanfd->can_id = 0;
			ttcanfd->flags = 0;

			if (msg_data & RX_BUF_XTD) {
				/* Extended Frame */
				ttcanfd->can_id =  CAN_FMT |
				    ((msg_data & RX_BUF_EXTID_MASK) &
				   CAN_EXT_ID_MASK);
			} else {
				ttcanfd->can_id =
					((msg_data & RX_BUF_STDID_MASK) >>
					RX_BUF_STDID_SHIFT) & CAN_STD_ID_MASK;
			}

			if (msg_data & RX_BUF_RTR)
				ttcanfd->can_id |= CAN_RTR;

			if (msg_data & RX_BUF_ESI)
				ttcanfd->flags |= CAN_ESI_FLAG;
			break;
		case 1:
			ttcanfd->d_len =
			    ttcan_dlc2len((msg_data & RX_BUF_DLC_MASK)
					  >> RX_BUF_DLC_SHIFT);
			bytes_to_read = ttcanfd->d_len;

			if (msg_data & RX_BUF_FDF)
				ttcanfd->flags |= CAN_FD_FLAG;

			if (msg_data & RX_BUF_BRS)
				ttcanfd->flags |= CAN_BRS_FLAG;
			ttcanfd->tstamp = msg_data & RX_BUF_RXTS_MASK;
			break;
		default:
			byte_index = (i - 2) * CAN_WORD_IN_BYTES;
			switch	(bytes_to_read) {
			default:
			case 4:
				ttcanfd->data[byte_index + 3] =
					(msg_data >> 24) & 0xFF;
				fallthrough;
			case 3:
				ttcanfd->data[byte_index + 2] =
					(msg_data >> 16) & 0xFF;
				fallthrough;
			case 2:
				ttcanfd->data[byte_index + 1] =
					(msg_data >> 8) & 0xFF;
				fallthrough;
			case 1:
				ttcanfd->data[byte_index + 0] =
					 msg_data & 0xFF;
			}

			if (bytes_to_read >= 4)
				bytes_to_read -= 4;
			else
				bytes_to_read = 0;
			pr_debug("%s addr %p received 0x%x\n", __func__,
				addr_in_msg_ram +
				(i * CAN_WORD_IN_BYTES), msg_data);
			break;
		}
		i++;
	}
	pr_debug("%s:received ID(0x%x) %s %s(%s)\n", __func__,
		(ttcanfd->can_id & CAN_FMT) ?
			(ttcanfd->can_id & CAN_EXT_ID_MASK) :
			(ttcanfd->can_id & CAN_STD_ID_MASK),
		(ttcanfd->can_id & CAN_FMT) ? "XTD" : "STD",
		(ttcanfd->flags & CAN_FD_FLAG) ? "FD" : "NON-FD",
		(ttcanfd->flags & CAN_BRS_FLAG) ? "BRS" : "NOBRS");

	return i;
}

int ttcan_write_tx_msg_ram(struct mttcan_priv *priv, u32 write_addrs,
			   struct ttcanfd_frame *ttcanfd, u8 index)
{
	u32 msg_data, idx;
	int bytes_to_write;
	void __iomem *addr_in_msg_ram = write_addrs + priv->mram_vbase;

	/* T0 */
	if (ttcanfd->can_id & CAN_FMT)
		msg_data = (ttcanfd->can_id & CAN_EXT_ID_MASK) | TX_BUF_XTD;
	else
		msg_data =
		    (ttcanfd->can_id & CAN_STD_ID_MASK) << TX_BUF_STDID_SHIFT;

	if (ttcanfd->can_id & CAN_RTR)
		msg_data |= TX_BUF_RTR;

	/*  This flag is ORed with error passive flag while sending */
	if (ttcanfd->flags & CAN_ESI_FLAG)
		msg_data |= TX_BUF_ESI;

	pr_debug("T0: addr %p msg %x\n", addr_in_msg_ram, msg_data);
	writel(msg_data, addr_in_msg_ram);

	/* T1 */
	msg_data =
	    (ttcan_len2dlc(ttcanfd->d_len) << TX_BUF_DLC_SHIFT) &
	    TX_BUF_DLC_MASK;

	if (priv->tx_config.evt_q_num)
		msg_data |= TX_BUF_EFC;

	if (ttcanfd->flags & CAN_FD_FLAG)
		msg_data |= TX_BUF_FDF;

	if (ttcanfd->flags & CAN_BRS_FLAG)
		msg_data |= TX_BUF_BRS;

	msg_data |= index <<  TX_BUF_MM_SHIFT;

	pr_debug("%s:buf_id(%d):- %s(%s)\n", __func__, index,
		(ttcanfd->flags & CAN_FD_FLAG) ? "FD" : "NON-FD",
		(ttcanfd->flags & CAN_BRS_FLAG) ? "BRS" : "NOBRS");

	pr_debug("T1: addr %p msg %x\n", (addr_in_msg_ram+CAN_WORD_IN_BYTES),
		msg_data);
	writel(msg_data, (addr_in_msg_ram + CAN_WORD_IN_BYTES));

	bytes_to_write = ttcanfd->d_len;

	idx = 0;

	while (bytes_to_write > 0) {
		msg_data = 0;
		switch (bytes_to_write) {
		default:
		case 4:
			msg_data = ttcanfd->data[idx + 3] << 24;
			fallthrough;
		case 3:
			msg_data += ttcanfd->data[idx + 2] << 16;
			fallthrough;
		case 2:
			msg_data += ttcanfd->data[idx + 1] << 8;
			fallthrough;
		case 1:
			msg_data += ttcanfd->data[idx + 0] << 0;
		}

		pr_debug("T2: addr %p msg %x\n", (addr_in_msg_ram +
				(((idx >> 2) + 2) * CAN_WORD_IN_BYTES)),
				msg_data);
		writel(msg_data, (addr_in_msg_ram +
		       (((idx >> 2) + 2) * CAN_WORD_IN_BYTES)));
		idx += 4;
		bytes_to_write -= 4;
	}

	return idx;
}

void ttcan_mesg_ram_init(struct mttcan_priv *priv)
{
	u32 offset;

	for (offset = 0; offset < priv->mram_size;
	     offset += CAN_WORD_IN_BYTES) {
		writel(0, priv->mram_vbase + offset);
	}
}

/* Message RAM layouts. The data fields of all Rx/Tx elements have 64 bytes
 * (CAN FD). In time-triggered operation there is no Tx FIFO/queue, the
 * Tx_Triggers refer to dedicated Tx buffers (manual 4.7.3).
 */
static const u16 mttcan_layout_event[MRAM_ELEMS] = {
	[MRAM_SIDF] = MTTCAN_NUM_SIDF,
	[MRAM_XIDF] = MTTCAN_NUM_XIDF,
	[MRAM_RXF0] = 32,
	[MRAM_TXE] = 16,
	[MRAM_TXB] = 16,	/* Tx FIFO */
};

static const u16 mttcan_layout_tt[MRAM_ELEMS] = {
	[MRAM_SIDF] = MTTCAN_NUM_SIDF,
	[MRAM_XIDF] = MTTCAN_NUM_XIDF,
	[MRAM_RXF0] = 24,
	[MRAM_TXE] = 32,
	[MRAM_TXB] = MTTCAN_NUM_TXBUF,	/* dedicated Tx buffers */
	[MRAM_TMC] = MTTCAN_NUM_TRIG,
};

static const u16 mttcan_elem_size[MRAM_ELEMS] = {
	[MRAM_SIDF] = SIDF_ELEM_SIZE,
	[MRAM_XIDF] = XIDF_ELEM_SIZE,
	[MRAM_RXF0] = MAX_RXB_ELEM_SIZE,
	[MRAM_RXF1] = MAX_RXB_ELEM_SIZE,
	[MRAM_RXB] = MAX_RXB_ELEM_SIZE,
	[MRAM_TXE] = TX_EVENT_FIFO_ELEM_SIZE,
	[MRAM_TXB] = MAX_TXB_ELEM_SIZE,
	[MRAM_TMC] = TRIG_ELEM_SIZE,
};

/* calculate the message RAM layout for the current operating mode */
int mttcan_mram_layout(struct mttcan_priv *priv)
{
	const u16 *num = mttcan_tt_mode(priv) ? mttcan_layout_tt :
						mttcan_layout_event;
	u32 off = 0;
	int i;

	for (i = 0; i < MRAM_ELEMS; i++) {
		priv->mram_cfg[i].off = off;
		priv->mram_cfg[i].num = num[i];
		off += num[i] * mttcan_elem_size[i];
	}

	if (off > priv->mram_size) {
		dev_err(priv->device, "message RAM layout exceeds %u bytes\n",
			priv->mram_size);
		return -EINVAL;
	}

	if (mttcan_tt_mode(priv)) {
		priv->tx_config.ded_buff_num = num[MRAM_TXB];
		priv->tx_config.fifo_q_num = 0;
	} else {
		priv->tx_config.ded_buff_num = 0;
		priv->tx_config.fifo_q_num = num[MRAM_TXB];
	}
	priv->tx_config.flags = 0;	/* Tx FIFO mode */
	priv->tx_config.dfs = BYTE64;
	priv->e_size.tx_buffer = MAX_TXB_ELEM_SIZE;
	priv->rx_config.rxb_dsize = CANFD_MAX_DLEN;
	priv->rx_config.rxq0_dsize = CANFD_MAX_DLEN;
	priv->rx_config.rxq1_dsize = CANFD_MAX_DLEN;

	return 0;
}

/* number of used elements: index of the last element != 0 plus one */
static unsigned int mttcan_used_elems(const u32 *elem, unsigned int words,
				      unsigned int num)
{
	unsigned int i, w;

	for (i = num; i > 0; i--)
		for (w = 0; w < words; w++)
			if (elem[(i - 1) * words + w])
				return i;
	return 0;
}

unsigned int mttcan_used_sidf(struct mttcan_priv *priv)
{
	return mttcan_used_elems(priv->sidf, 1, MTTCAN_NUM_SIDF);
}

unsigned int mttcan_used_xidf(struct mttcan_priv *priv)
{
	return mttcan_used_elems(&priv->xidf[0][0], 2, MTTCAN_NUM_XIDF);
}

unsigned int mttcan_used_trig(struct mttcan_priv *priv)
{
	return mttcan_used_elems(&priv->trig[0][0], 2, MTTCAN_NUM_TRIG);
}

/* write the filter elements from the driver configuration */
void mttcan_write_filters(struct mttcan_priv *priv)
{
	void __iomem *addr;
	unsigned int i, n;

	n = min_t(unsigned int, mttcan_used_sidf(priv),
		  priv->mram_cfg[MRAM_SIDF].num);
	ttcan_set_std_id_filter_addr(priv, n);
	addr = priv->mram_vbase + priv->mram_cfg[MRAM_SIDF].off;
	for (i = 0; i < n; i++)
		writel(priv->sidf[i], addr + i * SIDF_ELEM_SIZE);

	n = min_t(unsigned int, mttcan_used_xidf(priv),
		  priv->mram_cfg[MRAM_XIDF].num);
	ttcan_set_xtd_id_filter_addr(priv, n);
	addr = priv->mram_vbase + priv->mram_cfg[MRAM_XIDF].off;
	for (i = 0; i < n; i++) {
		writel(priv->xidf[i][0], addr + i * XIDF_ELEM_SIZE);
		writel(priv->xidf[i][1], addr + i * XIDF_ELEM_SIZE +
		       CAN_WORD_IN_BYTES);
	}
}

/* write the trigger memory from the driver configuration, returns the
 * number of trigger elements
 */
unsigned int mttcan_write_trigger_mem(struct mttcan_priv *priv)
{
	void __iomem *addr = priv->mram_vbase + priv->mram_cfg[MRAM_TMC].off;
	unsigned int i, n;

	n = min_t(unsigned int, mttcan_used_trig(priv),
		  priv->mram_cfg[MRAM_TMC].num);
	for (i = 0; i < n; i++) {
		writel(priv->trig[i][0], addr + i * TRIG_ELEM_SIZE);
		writel(priv->trig[i][1], addr + i * TRIG_ELEM_SIZE +
		       CAN_WORD_IN_BYTES);
	}

	return n;
}

/* read back a frame from a Tx buffer (for diagnosis) */
void mttcan_read_tx_buffer(struct mttcan_priv *priv, unsigned int idx,
			   struct ttcanfd_frame *frame)
{
	u32 addr = priv->mram_cfg[MRAM_TXB].off + idx * priv->e_size.tx_buffer;

	/* Tx and Rx elements have the same layout in the header words
	 * except for the Rx timestamp/filter index fields
	 */
	ttcan_read_rx_msg_ram(priv, addr, frame);
	frame->tstamp = 0;
}
