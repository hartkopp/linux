/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * SPDX-FileCopyrightText: Copyright (c) 2022-2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 */

#ifndef _MTTCAN_H
#define _MTTCAN_H

#include "mttcan_regs.h"

#include <linux/list.h>
#include <linux/vmalloc.h>
#include <linux/slab.h>
#include <linux/kernel.h>
#include <linux/netdevice.h>
#include <linux/can/dev.h>
#include <linux/can/rx-offload.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/interrupt.h>
#include <linux/delay.h>
#include <linux/if_arp.h>
#include <linux/if_ether.h>
#include <linux/io.h>
#include <linux/platform_device.h>
#include <linux/clk.h>
#include <linux/reset.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/net_tstamp.h>
#include <linux/spinlock.h>
#include <linux/clocksource.h>
#include <linux/timecounter.h>

#include <asm/io.h>

#define MTTCAN_ERR_INTR       (0x1FF9 << 17)
#define MTTCAN_BUS_OFF        (1 << 25)
#define MTTCAN_ERR_WARN       (1 << 24)
#define MTTCAN_ERR_PASS       (1 << 23)

#define MTT_CAN_NAPI_WEIGHT	64
#define MTT_CAN_TX_OBJ_NUM	32

#define MTTCAN_HWTS_ROLLOVER	250

/* TT interrupts (TTIR/TTIE bits 0..18) */
#define MTTCAN_TTIR_NUM		19
/* GTD, GTE, TXU, TXO, SE1, SE2, ELC, IWT, WT, AW, CER */
#define MTTCAN_TTIR_ERRORS	0x7FF00
/* errors + start of basic/matrix cycle, start of gap, global time wrap */
#define MTTCAN_TTIE_DEFAULT	(MTTCAN_TTIR_ERRORS | 0x8B)
/* block period in ms */
#define TX_BLOCK_PERIOD		200

/*      Message RAM config  */
/*	+-------------------+
 *	|   11 bit filter   |
 *	+-------------------+
 *	|   29 bit filter   |
 *	+-------------------+
 *	|   RX FIFO 0       |
 *	+-------------------+
 *	|   RX FIFO 1       |
 *	+-------------------+
 *	|   RX BUFFERS      |
 *	+-------------------+
 *	|   TX EVENT FIFO   |
 *	+-------------------+
 *	|   TX BUFFERS      |
 *	+-------------------+
 *	|   MEM TRIGG ELMTS |
 *	+-------------------+
 */

#define MAX_RXB_ELEM_SIZE	72
#define MAX_TXB_ELEM_SIZE	72
#define TX_EVENT_FIFO_ELEM_SIZE	8
#define SIDF_ELEM_SIZE		4
#define XIDF_ELEM_SIZE		8
#define TXB_ELEM_HEADER_SIZE	8
#define RXB_ELEM_HEADER_SIZE	8
#define TRIG_ELEM_SIZE		8

#define CAN_STD_ID 11
#define CAN_EXT_ID 29

#define CAN_STD_ID_MASK 0x000007FFU
#define CAN_EXT_ID_MASK 0x1FFFFFFFU
#define CAN_ERR_MASK 0x1FFFFFFFU

#define CAN_FMT 0x80000000U	/*1= EXT/ 0 = STD */
#define CAN_RTR 0x40000000U	/* RTR */
#define CAN_ERR 0x20000000U	/* ERR/Data  message frame */

#define CAN_BRS_MASK 0xFE
#define CAN_ESI_MASK 0xFD
#define CAN_FD_MASK  0xFB
#define CAN_DIR_MASK 0xF7

#define CAN_BRS_FLAG		0x01
#define CAN_ESI_FLAG		0x02
#define CAN_FD_FLAG		0x04
#define CAN_DIR_RX		0x08
#define CAN_FD_NON_ISO_FLAG	0x10

#define MTTCAN_RAM_SIZE	4096
#define CAN_WORD_IN_BYTES 4

/* ISO 11898-1 */
#define CAN_MAX_DLC 8
#define CAN_MAX_DLEN 8

/* ISO 11898-7 */
#define CANFD_MAX_DLC 15
#define CANFD_MAX_DLEN 64

#define MAX_DATA_LEN 64
#define MAX_RX_ENTRIES 64
#define MAX_LEC 8

#define NUM_CAN_CONTROLLERS 2

/* Global Filter Confugration */
#define GFC_ANFS_RXFIFO_0	0U
#define GFC_ANFS_RXFIFO_1	1U
#define GFC_ANFS_REJECT		3U

#define GFC_ANFE_RXFIFO_0	0U
#define GFC_ANFE_RXFIFO_1	1U
#define GFC_ANFE_REJECT		3U

#define GFC_RRFS_REJECT		1U
#define GFC_RRFE_REJECT		1U

/* Filter Element Configuration */
#define FEC_RXFIFO_0            1U
#define FEC_RXFIFO_1            2U
#define FEC_RXFIFO_0_PRIO       5U
#define FEC_RXFIFO_1_PRIO       6U
#define FEC_RXBUF               7U

/* Last Error Code */
enum ttcan_lec_type {
	LEC_NO_ERROR = 0,
	LEC_STUFF_ERROR = 1,
	LEC_FORM_ERROR = 2,
	LEC_ACK_ERROR = 3,
	LEC_BIT1_ERROR = 4,
	LEC_BIT0_ERROR = 5,
	LEC_CRC_ERROR = 6,
	LEC_NO_CHANGE = 7,
};

/*Size of data in an element */
enum ttcan_data_field_size {
	BYTE8 = 0,
	BYTE12 = 1,
	BYTE16 = 2,
	BYTE20 = 3,
	BYTE24 = 4,
	BYTE32 = 5,
	BYTE48 = 6,
	BYTE64 = 7
};

enum ttcan_timestamp_source {
	TS_DISABLE = 0,
	TS_INTERNAL = 1,
	TS_EXTERNAL = 2,
	TS_DISABLE2 = 3
};

enum ttcan_mram_item {
	MRAM_SIDF = 0,
	MRAM_XIDF,
	MRAM_RXF0,
	MRAM_RXF1,
	MRAM_RXB,
	MRAM_TXE,
	MRAM_TXB,
	MRAM_TMC,
	MRAM_ELEMS
};

/* operating modes, the values are the TTOCF.OM values */
enum mttcan_mode {
	MTTCAN_MODE_EVENT = 0,	/* event-driven CAN communication */
	MTTCAN_MODE_LEVEL1 = 1,	/* TTCAN level 1 */
	MTTCAN_MODE_LEVEL2 = 2,	/* TTCAN level 2 */
	MTTCAN_MODE_LEVEL0 = 3,	/* TTCAN level 0 */
};

/* configuration registers, written to the controller at start */
enum mttcan_cfg_reg {
	MTTCAN_CFG_GFC,
	MTTCAN_CFG_XIDAM,
	MTTCAN_CFG_TTRMC,
	MTTCAN_CFG_TTOCF,
	MTTCAN_CFG_TTMLM,
	MTTCAN_CFG_TURCF,
	MTTCAN_CFG_TTIE,
	MTTCAN_CFG_TTTS,
	MTTCAN_CFG_NUM
};

/* STM32MP15: FDCAN TT trigger select register (EVTSEL, SWTDEL) */
#define ADR_MTTCAN_TTTS		0x300

/* number of filter/trigger/Tx buffer elements in the message RAM layout */
#define MTTCAN_NUM_SIDF		16
#define MTTCAN_NUM_XIDF		16
#define MTTCAN_NUM_TRIG		64
#define MTTCAN_NUM_TXBUF	32

struct ttcan_mram_elem {
	u16 off;
	u16 num;
};
/* bit 0 - 28 : CAN identifier
 * bit 29 : type of frame (0 = data, 1 = error)
 * bit 30 : RTR
 * bit 31 : frame format type (0 = std, 1 = ext)
 */

/* bit 0 : 1 = BRS; 0 = Normal
 * bit 1 : 1 = Error Passive; 0 = Error Active
 * bit 2 : 1 = CAN FD; 0 = Normal
 * bit 4 : 1 = RX; 0 = Tx Direction
 */

struct ttcanfd_frame {
	u32 can_id;		/* FMT/RTR/ERR/ID */
	u8 d_len;		/* data length */
	u8 flags;		/* FD flags */
	u8 resv0;
	u8 resv1;
	u8 data[MAX_RX_ENTRIES] __aligned(8);
	/* Any new structure entries should be placed below the comment */
	u32 tstamp;
};

struct ttcan_element_size {
	u16 rx_fifo0;
	u16 rx_fifo1;
	u16 rx_buffer;
	u16 tx_buffer;
	u16 tx_fifo;
};

struct ttcan_bittiming {
	u32 bitrate;		/* Bit-rate in bits/second */
	u32 sampling_point;	/* Sampling point in one-tenth of a percent */
	u32 tq;		/* Time quanta in nenoseconds */
	u32 prop_seg;		/* Propogation segment in TQs */
	u32 phase_seg1;	/* Phase buffer segment 1 in TQ */
	u32 phase_seg2;	/* Phase buffer segment 2 in TQs */
	u32 sjw;		/* (re) synchronization jump width in TQs */
	u32 brp;		/* bit rate prescalar */
	u32 tdc;		/* transceiver delay comp. (1 is enable) */
	u32 tdc_offset;	/* transceiver delay comp. offset */
	u32 tdc_filter_window; /* transceiver delay comp. filter window */
};

struct can_bittiming_const_fd {
	u8 name[16];		/* Name of the CAN controller hardware */
	u32 tseg1_min;	/* Time segement 1 = prop_seg + phase_seg1 */
	u32 tseg1_max;
	u32 tseg2_min;	/* Time segement 2 = phase_seg2 */
	u32 tseg2_max;
	u32 sjw_max;		/* Synchronisation jump width */
	u32 brp_min;		/* Bit-rate prescaler */
	u32 brp_max;
	u32 brp_inc;
};

struct ttcan_bittiming_fd {
	struct ttcan_bittiming nominal;	/* Arb phase bit timing */
	struct ttcan_bittiming data;	/* Data phase bit timing */
	u32 fd_flags;		/* bit 0: FD; bit 1: BRS */
};

struct ttcan_txbuff_config {
	u32 fifo_q_num;
	u32 ded_buff_num;
	u32 evt_q_num;
	enum ttcan_data_field_size dfs;
	u32 flags;		/* bit 0: 0=Fifo, 1=Queue */
};

struct ttcan_rxbuff_config {
	u32 rxq0_dsize;
	u32 rxq1_dsize;
	u32 rxb_dsize;
};

struct mttcan_priv {
	struct can_priv can;
	struct can_rx_offload offload;
	struct net_device *dev;
	struct device *device;
	struct clk *can_clk, *host_clk;
	struct timer_list timer;
	struct cyclecounter cc;
	struct timecounter tc;
	struct hwtstamp_config hwtstamp_config;
	raw_spinlock_t tc_lock; /* lock to protect timecounter infra */
	spinlock_t tslock; /* lock to protect ioctl */
	spinlock_t tx_lock; /* lock to protect transmit path */
	int tt_irq;
	u32 tt_irq_count[MTTCAN_TTIR_NUM];
	u32 tt_intrs;
	u32 tt_stop;	/* debug: stop after tt_stop TT interrupts (0: off) */
	bool hwts_rx_en;

	/* configuration (set while the interface is down, written to the
	 * controller when the interface is started)
	 */
	enum mttcan_mode mode;
	u32 cfg[MTTCAN_CFG_NUM];
	u32 sidf[MTTCAN_NUM_SIDF];
	u32 xidf[MTTCAN_NUM_XIDF][2];
	u32 trig[MTTCAN_NUM_TRIG][2];

	/* dedicated Tx buffers in time-triggered operation */
	struct ttcanfd_frame txbuf[MTTCAN_NUM_TXBUF];
	u32 txbuf_valid;	/* content of txbuf[] is valid */
	u32 txbuf_add;		/* set the add request at start */
	u32 txbuf_count[MTTCAN_NUM_TXBUF];	/* Tx events per Tx buffer */
	u16 txbuf_ts[MTTCAN_NUM_TXBUF];		/* last Tx timestamp */

	struct dentry *debugfs;

	/* controller state (former NVIDIA HAL ttcan_controller) */
	struct ttcan_element_size e_size;
	struct ttcan_bittiming_fd bt_config;
	struct ttcan_txbuff_config tx_config;
	struct ttcan_rxbuff_config rx_config;
	struct ttcan_mram_elem mram_cfg[MRAM_ELEMS];
	void __iomem *base;	/* controller regs space should be remapped. */
	void __iomem *mram_vbase;
	size_t mram_base;
	u32    mram_size;
	u32 intr_enable_reg;
	u32 intr_tt_enable_reg;
	u32 ts_prescalar;
	bool tt_irq_line1;	/* TT interrupts routed to interrupt line 1 */
	unsigned long tx_object;
	unsigned long tx_obj_cancelled;
};

static inline u8 ttcan_dlc2len(u8 dlc)
{
	return can_fd_dlc2len(dlc);
}

static inline u8 ttcan_len2dlc(u8 len)
{
	if (len > 64)
		return 0xF;
	return can_fd_len2dlc(len);
}

static inline enum ttcan_data_field_size
get_dfs(u32 bytes)
{
	switch (bytes) {
	case 8:
		return BYTE8;
	case 12:
		return BYTE12;
	case 16:
		return BYTE16;
	case 20:
		return BYTE20;
	case 24:
		return BYTE24;
	case 32:
		return BYTE32;
	case 48:
		return BYTE48;
	case 64:
		return BYTE64;
	default:
		return 0;
	}
}
static inline int data_in_element(
	enum ttcan_data_field_size dfs)
{
	switch (dfs) {
	case BYTE8:
		return 8;
	case BYTE12:
		return 12;
	case BYTE16:
		return 16;
	case BYTE20:
		return 20;
	case BYTE24:
		return 24;
	case BYTE32:
		return 32;
	case BYTE48:
		return 48;
	case BYTE64:
		return 64;
	default:
		return 0;
	}
}

static inline u32 ttcan_read32(struct mttcan_priv *priv, int reg)
{
	return (u32) readl(priv->base + reg);
}

static inline void ttcan_write32(struct mttcan_priv *priv,
	int reg, u32 val)
{
	writel(val, priv->base + reg);
}

static inline int ttcan_protected(u32 cccr_reg)
{
	if ((cccr_reg & 0x3) != 0x3) {
		pr_err("%s: protected\n", __func__);
		return -EPERM;
	}
	return 0;
}

void ttcan_print_version(struct mttcan_priv *priv);
int ttcan_write32_check(struct mttcan_priv *priv,
			int offset, u32 val, u32 mask);
int ttcan_set_init(struct mttcan_priv *priv);
int ttcan_reset_init(struct mttcan_priv *priv);
int ttcan_set_power(struct mttcan_priv *priv, int value);
int ttcan_set_config_change_enable(struct mttcan_priv *priv);
void ttcan_reset_config_change_enable(struct mttcan_priv *priv);

int ttcan_read_txevt_ram(struct mttcan_priv *priv,
	u32 read_addr, struct mttcan_tx_evt_element *txevt);
int ttcan_read_rx_msg_ram(struct mttcan_priv *priv,
			  u64 addr_in_msg_ram,
			  struct ttcanfd_frame *ttcanfd);
int ttcan_write_tx_msg_ram(struct mttcan_priv *priv,
			   u32 addr_in_msg_ram,
			   struct ttcanfd_frame *ttcanfd,
			   u8 index);

void ttcan_set_rx_buffers_elements(struct mttcan_priv *priv);

int ttcan_set_tx_buffer_addr(struct mttcan_priv *priv);

int ttcan_tx_fifo_queue_msg(struct mttcan_priv *priv,
			    struct ttcanfd_frame *ttcanfd);

void ttcan_tx_ded_msg_write(struct mttcan_priv *priv,
			    struct ttcanfd_frame *ttcanfd,
			    u8 index);
void ttcan_tx_trigger_msg_transmit(struct mttcan_priv *priv, u8 index);

void ttcan_set_time_stamp_conf(struct mttcan_priv *priv,
				u16 timer_prescalar,
				enum ttcan_timestamp_source time_type);
void ttcan_set_txevt_fifo_conf(struct mttcan_priv *priv);
void ttcan_set_std_id_filter_addr(struct mttcan_priv *priv, u32 list_size);
void ttcan_set_xtd_id_filter_addr(struct mttcan_priv *priv, u32 list_size);

/* Mesg RAM partition */
void ttcan_mesg_ram_init(struct mttcan_priv *priv);

u32 ttcan_read_ecr(struct mttcan_priv *priv);
u32 ttcan_read_tx_complete_reg(struct mttcan_priv *priv);
void ttcan_set_tx_cancel_request(struct mttcan_priv *priv, u32 txbcr);
u32 ttcan_read_tx_cancelled_reg(struct mttcan_priv *priv);
u32 ttcan_read_psr(struct mttcan_priv *priv);
int ttcan_set_bitrate(struct mttcan_priv *priv);
int ttcan_tx_req_pending(struct mttcan_priv *priv);

void ttcan_disable_auto_retransmission(
		struct mttcan_priv *priv,
		bool enable);
int ttcan_set_bus_monitoring_mode(struct mttcan_priv *priv, bool enable);
int ttcan_set_loopback(struct mttcan_priv *priv);
int ttcan_set_normal_mode(struct mttcan_priv *priv);

/* Interrupt APIs */
void ttcan_clear_intr(struct mttcan_priv *priv);
void ttcan_clear_tt_intr(struct mttcan_priv *priv);
void ttcan_ir_write(struct mttcan_priv *priv, u32 value);
void ttcan_ttir_write(struct mttcan_priv *priv, u32 value);
u32 ttcan_read_ir(struct mttcan_priv *priv);
u32 ttcan_read_ttir(struct mttcan_priv *priv);
void ttcan_ier_write(struct mttcan_priv *priv, u32 val);
void ttcan_ttier_write(struct mttcan_priv *priv, u32 val);
void ttcan_set_intrpts(struct mttcan_priv *priv, int enable);

u64 ttcan_read_ts_cntr(struct cyclecounter *ccnt);

static inline bool mttcan_tt_mode(const struct mttcan_priv *priv)
{
	return priv->mode != MTTCAN_MODE_EVENT;
}

int mttcan_mram_layout(struct mttcan_priv *priv);
unsigned int mttcan_used_sidf(struct mttcan_priv *priv);
unsigned int mttcan_used_xidf(struct mttcan_priv *priv);
unsigned int mttcan_used_trig(struct mttcan_priv *priv);
void mttcan_write_filters(struct mttcan_priv *priv);
unsigned int mttcan_write_trigger_mem(struct mttcan_priv *priv);
void mttcan_read_tx_buffer(struct mttcan_priv *priv, unsigned int idx,
			   struct ttcanfd_frame *frame);
void mttcan_tt_config(struct mttcan_priv *priv);
void mttcan_event_config(struct mttcan_priv *priv);

extern const char * const mttcan_ttir_names[MTTCAN_TTIR_NUM];

void mttcan_debugfs_init(struct mttcan_priv *priv);
void mttcan_debugfs_exit(struct mttcan_priv *priv);
void mttcan_debugfs_root_init(void);
void mttcan_debugfs_root_exit(void);

#endif
