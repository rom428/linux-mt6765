// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for the modem inside the MediaTek MT6765
 *
 * The modem is a processor of the SoC with its own firmware. The bootloader
 * loads and protects the firmware, and this driver starts it. Both sides then
 * exchange CCCI messages through ring buffers in shared memory, with the CCIF
 * as the doorbell. The packets of the data connections go through the CLDMA, a
 * DMA controller with rings of descriptors, and a network interface for each
 * connection.
 *
 * The firmware needs its calibration files a few hundred milliseconds after it
 * starts, so the modem is started when a file server opens
 * /dev/mt6765-modem-fs. The AT commands go through a WWAN port, which appears
 * when the modem is ready.
 *
 * There is no known way to stop the modem safely, so it runs until the next
 * reboot.
 *
 * Based on the eccci driver of the MediaTek 4.19 kernel,
 * Copyright (C) 2019 MediaTek Inc.
 */

#include <linux/atomic.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/if_arp.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/pm.h>
#include <linux/random.h>
#include <linux/rcupdate.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/rtnetlink.h>
#include <linux/sizes.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/wwan.h>
#include <net/pkt_sched.h>

/* INFRACFG */
#define INFRA_RST2_SET			0x140
#define INFRA_RST2_CLR			0x144
#define  INFRA_RST2_CLDMA_AO		BIT(6)
#define INFRA_RST3_SET			0x150
#define INFRA_RST3_CLR			0x154
#define  INFRA_RST3_CLDMA_PDN		BIT(2)
#define  INFRA_RST3_CCIF		BIT(8)
#define INFRA_PCCIF4_PWR		0x22c
#define INFRA_PROT0_STA			0x228
#define INFRA_PROT0_SET			0x2a0
#define INFRA_PROT0_CLR			0x2a4
#define  INFRA_PROT0_AP_TO_MD		BIT(7)
#define  INFRA_PROT0_MD1_STEP2		(BIT(3) | BIT(4))
#define INFRA_PROT1_STA			0x258
#define INFRA_PROT1_SET			0x2a8
#define INFRA_PROT1_CLR			0x2ac
#define  INFRA_PROT1_MD_TO_AP		BIT(6)
#define INFRA_AP2MD_DUMMY		0x370
#define  INFRA_AP2MD_BUS_READY		BIT(0)
#define INFRA_MD_SRCCLKENA		0xf0c
#define  INFRA_MD_SRCCLKENA_MASK	GENMASK(7, 0)
#define  INFRA_MD_SRCCLKENA_MD1		0x21
#define INFRA_CLDMA_CTRL		0xc00
#define  INFRA_CLDMA_NO_WAKEUP		BIT(1)

/* SCPSYS */
#define SPM_PWR_STATUS			0x180
#define SPM_PWR_STATUS_2ND		0x184
#define  SPM_PWR_STATUS_MD1		BIT(0)
#define SPM_MD1_PWR_CON			0x320
#define  PWR_RST_B			BIT(0)
#define  PWR_ISO			BIT(1)
#define  PWR_ON				BIT(2)
#define  PWR_ON_2ND			BIT(3)
#define  PWR_CLK_DIS			BIT(4)
#define  PWR_SRAM_PDN			BIT(8)
#define SPM_MD_SRAM_ISO			0x394
#define SPM_MD_EXT_BUCK_ISO		0x398

/* TOPCKGEN and APMIXEDSYS */
#define TOP_MD_CLK_GATE			0x000
#define  TOP_MD_CLK_GATE_MASK		(BIT(8) | BIT(9))
#define APMIXED_AP_PLL_CON0		0x000
#define  APMIXED_MD_26M_EN		BIT(1)

/* CCIF */
#define CCIF_BUSY			0x04
#define CCIF_TCHNUM			0x0c
#define CCIF_RCHNUM			0x10
#define CCIF_ACK			0x14
#define CCIF_CHDATA			0x100
#define CCIF_CHDATA_SIZE		512

/* Channels of the CCIF; those below 15 are the numbers of the queues */
#define CCIF_CH_SRAM			15
/* The modem stopped with an error */
#define CCIF_CH_EXCEPTION		(GENMASK(19, 16) | BIT(21))

/* The CCIF also carries the first messages, before there are queues */
#define CCIF_RX_HEADER			CCIF_CHDATA
#define CCIF_RX_QUERY			(CCIF_CHDATA + 0x10)
#define CCIF_TX_HEADER			(CCIF_CHDATA + 0xf0)
#define CCIF_TX_RUNTIME			(CCIF_CHDATA + 0x100)
#define CCIF_TX_RUNTIME_SIZE		220
#define CCIF_TRACE			(CCIF_CHDATA + CCIF_CHDATA_SIZE - 12)
#define CCIF_TRACE_MAGIC		0x7274626e

/* Registers of the modem, only valid until it starts */
#define MD_RGU_WDT			0x100
#define  MD_RGU_WDT_STOP		0x55000030
#define MD_BOOT_VECTOR_EN		0x024

/* CLDMA, always on part */
#define CLDMA_AO_TX_START(q)		(0x004 + 4 * (q))
#define CLDMA_AO_TX_START_HIGH		0x014
#define CLDMA_AO_RX_CFG			0x400
#define  CLDMA_AO_RX_ENABLE		BIT(0)
#define CLDMA_AO_RX_START		0x404
#define CLDMA_AO_RX_START_HIGH		0x40c
#define CLDMA_AO_RX_STATUS		0x414
#define CLDMA_AO_RX_MTU			0x418
/* One bit for each kind here, one byte for each kind in CLDMA_RX_INT */
#define CLDMA_AO_RX_MASK_CLR		0x804
#define CLDMA_AO_RX_MASK_SET		0x808
#define  CLDMA_AO_RX_MASK_USED		GENMASK(1, 0)

/* CLDMA, the other part */
#define CLDMA_TX_START(q)		(0x000 + 4 * (q))
#define CLDMA_TX_START_HIGH		0x010
#define CLDMA_TX_STATUS			0x028
#define CLDMA_TX_START_CMD		0x030
#define CLDMA_TX_RESUME_CMD		0x034
#define CLDMA_TX_STOP_CMD		0x038
#define CLDMA_RX_START_CMD		0x404
#define CLDMA_RX_RESUME_CMD		0x408
#define CLDMA_RX_STOP_CMD		0x40c
#define CLDMA_TX_INT			0x800
#define CLDMA_TX_INT_MASK_CLR		0x808
#define CLDMA_TX_INT_MASK_SET		0x80c
#define  CLDMA_TX_INT_USED		GENMASK(7, 0)	/* done and empty */
#define  CLDMA_TX_INT_ERROR		GENMASK(11, 8)
#define CLDMA_TX_INT3_MASK_SET(i)	(0x828 + 4 * (i))
#define CLDMA_RX_INT			0x830
#define  CLDMA_RX_INT_USED		(BIT(0) | BIT(8))	/* the same */
#define  CLDMA_RX_INT_ERROR		BIT(16)
#define CLDMA_RX_INT3_MASK_SET(i)	(0x850 + 4 * (i))
#define CLDMA_BUSY			0x860

#define CLDMA_ALL_QUEUES		GENMASK(3, 0)
#define CLDMA_TX_QUEUES			4
#define CLDMA_TX_RING			64	/* powers of 2 */
#define CLDMA_RX_RING			128
#define CLDMA_RX_SIZE			3584
#define CLDMA_MAX_MTU			(CLDMA_RX_SIZE - 16)
#define CLDMA_RX_HEADER			4	/* in front of the packet */
#define  CLDMA_RX_HEADER_LINK		GENMASK(4, 0)	/* in the last byte */

#define MODEM_LINKS			21
#define MODEM_MTU			1500

/* Layout of the shared memory, and the addresses of it seen by the modem */
#define SMEM_SIZE			0x170000
#define SMEM_MD_ADDR			0x40000000
#define SMEM_TRACE			0x800
#define SMEM_TRACE_SIZE			0x2800
#define SMEM_ASSERT_FILE		0xd80
#define SMEM_ASSERT_LINE		0xdc0
#define SMEM_RUNTIME			(58 * SZ_1K)
#define SMEM_RUNTIME_SIZE		SZ_2K
#define SMEM_TX_POWER			(64 * SZ_1K - 176)
#define SMEM_EXP_SIZE			(64 * SZ_1K)
#define SMEM_CCISM			(64 * SZ_1K)
#define SMEM_CCB_CTRL			(96 * SZ_1K)
#define SMEM_NETD			(100 * SZ_1K)
#define SMEM_USB			(104 * SZ_1K)
#define SMEM_AUDIO			(108 * SZ_1K)
#define SMEM_AUDIO_SIZE			(52 * SZ_1K)
#define SMEM_QUEUES			(160 * SZ_1K)
#define SMEM_EXP_QUEUES			(881 * SZ_1K)
#define SMEM_EXP_QUEUES_SIZE		(121 * SZ_1K)
#define SMEM_DFD			SZ_1M
#define SMEM_DFD_SIZE			(448 * SZ_1K)

/* Blocks shared with the modem (CCB), only used for its logs */
#define CCB_SIZE			0x400000
#define CCB_MD_ADDR			0x4e000000
#define CCB_USED			0x178000
#define CCB_RAW_DHL			0x200000
#define CCB_MAGIC			0xeeff0011

/* As in the table of the bootloader */
#define MD_IMAGE_ADDR			0x8e000000
#define MD_IMAGE_SIZE			0x01964000

#define VMODEM_UV			800000

/* Header of every message */
struct ccci_header {
	u32 data[2];		/* for a stream: 0 and the whole length */
	u32 status;
	u32 reserved;
};

#define CCCI_STATUS_CHANNEL		GENMASK(15, 0)
#define CCCI_STATUS_SEQ			GENMASK(30, 16)
#define CCCI_STATUS_ASSERT		BIT(31)
#define CCCI_MAGIC			0xffffffff
#define CCCI_BOOT_ID			0x5555ffff
#define CCCI_MTU			3456

enum ccci_channel {
	CCCI_CONTROL_RX = 0,
	CCCI_CONTROL_TX = 1,
	CCCI_SYSTEM_RX = 2,
	CCCI_SYSTEM_TX = 3,
	CCCI_AT_RX = 10,
	CCCI_AT_TX = 12,
	CCCI_FS_RX = 14,
	CCCI_FS_TX = 15,
	CCCI_RPC_RX = 32,
	CCCI_RPC_TX = 33,
	CCCI_TX_CHANNELS
};

enum ccci_queue {
	CCCI_QUEUE_CONTROL = 0,
	CCCI_QUEUE_RPC = 1,
	CCCI_QUEUE_FS = 4,
	CCCI_QUEUE_AT = 5,
	CCCI_QUEUES = 16
};

/* Messages of the control channel */
#define MD_INIT_START_BOOT		0
#define MD_EX				4
#define MD_EX_LAST			8

/* Messages of the system channel */
#define MD_SW_MD1_TX_POWER		0x10e
#define MD_SW_MD1_TX_POWER_REQ		0x110
#define  SWTP_NO_TX_POWER		1

/* Ring buffer of a queue; the data of both directions follows */
#define CCCI_RING_GUARD_HEAD		0xee0000ee
#define CCCI_RING_GUARD_TAIL		0xff0000ff
#define CCCI_PKT_HEAD			0xaabbaabb
#define CCCI_PKT_TAIL			0xccddeeff
#define CCCI_PKT_OVERHEAD		16

struct ccci_ring {
	u32 guard[2];
	u32 rx_read;
	u32 rx_write;
	u32 rx_len;
	u32 tx_read;
	u32 tx_write;
	u32 tx_len;
	u32 data[];
};

static const u16 ccci_rx_kb[CCCI_QUEUES] = { 80, 80, 40, 80, 20, 20, 64 };
static const u16 ccci_tx_kb[CCCI_QUEUES] = { 128, 40, 8, 40, 20, 20, 64 };
static const u16 ccci_exp_kb[CCCI_QUEUES] = { 12, 32, 8, 0, 0, 0, 8 };

/* The biggest message fits in the biggest queue used here */
#define CCCI_RX_MAX			(20 * SZ_1K)
#define MODEM_FS_RX_QUEUE		8
#define MODEM_BOOT_TIMEOUT		(30 * HZ)

enum modem_state {
	MODEM_OFF,
	MODEM_BOOTING,
	MODEM_RUNNING,
	MODEM_FAILED,
};

static const char * const modem_state_names[] = {
	[MODEM_OFF] = "off",
	[MODEM_BOOTING] = "booting",
	[MODEM_RUNNING] = "running",
	[MODEM_FAILED] = "failed",
};

/* Descriptor of a packet, read and written by the CLDMA */
struct cldma_gpd {
	u8 flags;
#define CLDMA_GPD_OWN		BIT(0)	/* it belongs to the hardware */
#define CLDMA_GPD_IRQ		BIT(7)
	u8 valid;
	union {
		__le16 rx_size;
		struct {
			u8 tx_high;
			u8 tx_link;
		};
	};
	__le32 next;
	__le32 data;
	__le16 len;
	__le16 reserved;
};
static_assert(sizeof(struct cldma_gpd) == 16);

struct cldma_rings {
	struct cldma_gpd rx[CLDMA_RX_RING];
	struct cldma_gpd tx[CLDMA_TX_QUEUES][CLDMA_TX_RING];
};

struct cldma_buffer {
	struct sk_buff *skb;
	dma_addr_t dma;
};

struct cldma_tx {
	struct cldma_buffer buffer[CLDMA_TX_RING];
	u32 head;		/* next to fill */
	u32 tail;		/* next to complete */
};

struct cldma {
	void __iomem *ao;
	void __iomem *pdn;
	int irq;
	struct net_device *napi_dev;
	struct napi_struct napi;
	struct cldma_rings *rings;
	dma_addr_t rings_dma;
	struct cldma_buffer rx[CLDMA_RX_RING];
	u32 rx_next;
	spinlock_t tx_lock;	/* rings to the modem and their commands */
	struct cldma_tx tx[CLDMA_TX_QUEUES];
	bool tx_started;
	bool running;
};

struct mt6765_modem {
	struct device *dev;
	struct regmap *infracfg;
	struct regmap *scpsys;
	struct regmap *topckgen;
	struct regmap *apmixedsys;
	void __iomem *ccif_ap;
	void __iomem *ccif_md;
	void __iomem *status;
	void __iomem *pll;
	void __iomem *clksw;
	void __iomem *rgu;
	void __iomem *boot;
	u32 *smem;
	u32 *ccb;
	struct clk_bulk_data *clks;
	int num_clks;
	struct regulator *vmodem;
	int ccif_irq[2];
	int wdt_irq;
	u32 rf_set_index;
	const char *product;
	bool no_32k_crystal;

	enum modem_state state;
	struct workqueue_struct *wq;
	/* the work and the timeout run one at a time, in the same queue */
	struct work_struct work;
	struct delayed_work boot_timeout;
	atomic_t events;
	atomic_t irqs;
	atomic_t watchdog;
	u32 channels_seen;
	bool handshake;
	bool handshake_done;

	u32 queue[CCCI_QUEUES];
	u32 queues_size;
	struct mutex tx_lock;	/* queues to the modem and the doorbell */
	u16 tx_seq[CCCI_TX_CHANNELS];
	u32 *rx;
	u32 rpc_reply[128];

	struct wwan_port *at_port;
	bool at_open;

	struct cldma cldma;
	struct net_device __rcu *links[MODEM_LINKS];
	u8 link_queue[MODEM_LINKS];
	bool has_links;

	struct miscdevice fs;
	struct mutex fs_lock;	/* open and start */
	bool fs_open;
	struct sk_buff_head fs_rx;
	wait_queue_head_t fs_wait;
};

static enum modem_state modem_state(struct mt6765_modem *modem)
{
	return smp_load_acquire(&modem->state);	/* pairs with the one below */
}

static void modem_set_state(struct mt6765_modem *modem, enum modem_state state)
{
	smp_store_release(&modem->state, state);	/* what led to it first */
	wake_up_interruptible(&modem->fs_wait);
}

static bool modem_active(struct mt6765_modem *modem)
{
	enum modem_state state = modem_state(modem);

	return state == MODEM_BOOTING || state == MODEM_RUNNING;
}

/* Power and clocks */

static int modem_wait(struct mt6765_modem *modem, struct regmap *map, u32 reg,
		      u32 mask, u32 value, const char *what)
{
	u32 v;
	int ret;

	ret = regmap_read_poll_timeout(map, reg, v, (v & mask) == value, 20,
				       USEC_PER_SEC);
	if (ret)
		dev_err(modem->dev, "timeout: %s (%#x = %#x)\n", what, reg, v);
	return ret;
}

static int modem_power_off(struct mt6765_modem *modem)
{
	struct regmap *infra = modem->infracfg, *spm = modem->scpsys;
	int ret;

	regmap_write(infra, INFRA_PROT0_SET, INFRA_PROT0_AP_TO_MD);
	ret = modem_wait(modem, infra, INFRA_PROT0_STA, INFRA_PROT0_AP_TO_MD,
			 INFRA_PROT0_AP_TO_MD, "protect the AP to modem bus");
	if (ret)
		goto err_protect;
	regmap_write(infra, INFRA_PROT0_SET, INFRA_PROT0_MD1_STEP2);
	ret = modem_wait(modem, infra, INFRA_PROT0_STA, INFRA_PROT0_MD1_STEP2,
			 INFRA_PROT0_MD1_STEP2, "protect the modem bus");
	if (ret)
		goto err_protect;
	regmap_write(infra, INFRA_PROT1_SET, INFRA_PROT1_MD_TO_AP);
	ret = modem_wait(modem, infra, INFRA_PROT1_STA, INFRA_PROT1_MD_TO_AP,
			 INFRA_PROT1_MD_TO_AP, "protect the modem to AP bus");
	if (ret)
		goto err_protect;

	regmap_set_bits(spm, SPM_MD_EXT_BUCK_ISO, BIT(0));
	regmap_set_bits(spm, SPM_MD1_PWR_CON, PWR_CLK_DIS);
	regmap_set_bits(spm, SPM_MD1_PWR_CON, PWR_ISO);
	regmap_clear_bits(spm, SPM_MD_SRAM_ISO, BIT(0));
	regmap_set_bits(spm, SPM_MD1_PWR_CON, PWR_SRAM_PDN);
	regmap_clear_bits(spm, SPM_MD1_PWR_CON, PWR_ON);
	regmap_clear_bits(spm, SPM_MD1_PWR_CON, PWR_ON_2ND);
	ret = modem_wait(modem, spm, SPM_PWR_STATUS, SPM_PWR_STATUS_MD1, 0,
			 "power off");
	if (!ret)
		ret = modem_wait(modem, spm, SPM_PWR_STATUS_2ND,
				 SPM_PWR_STATUS_MD1, 0, "second power off");
	/* After a failure the bus stays protected */
	if (!ret)
		regmap_clear_bits(spm, SPM_MD1_PWR_CON, PWR_RST_B);
	return ret;

err_protect:
	regmap_write(infra, INFRA_PROT1_CLR, INFRA_PROT1_MD_TO_AP);
	regmap_write(infra, INFRA_PROT0_CLR, INFRA_PROT0_MD1_STEP2);
	regmap_write(infra, INFRA_PROT0_CLR, INFRA_PROT0_AP_TO_MD);
	return ret;
}

static int modem_power_on(struct mt6765_modem *modem)
{
	struct regmap *infra = modem->infracfg, *spm = modem->scpsys;
	int ret;

	regmap_clear_bits(spm, SPM_MD1_PWR_CON, PWR_RST_B);
	regmap_set_bits(spm, SPM_MD1_PWR_CON, PWR_ON);
	regmap_set_bits(spm, SPM_MD1_PWR_CON, PWR_ON_2ND);
	ret = modem_wait(modem, spm, SPM_PWR_STATUS, SPM_PWR_STATUS_MD1,
			 SPM_PWR_STATUS_MD1, "power on");
	if (!ret)
		ret = modem_wait(modem, spm, SPM_PWR_STATUS_2ND,
				 SPM_PWR_STATUS_MD1, SPM_PWR_STATUS_MD1,
				 "second power on");
	if (ret)
		return ret;
	regmap_clear_bits(spm, SPM_MD1_PWR_CON, PWR_SRAM_PDN);
	regmap_set_bits(spm, SPM_MD_SRAM_ISO, BIT(0));
	regmap_clear_bits(spm, SPM_MD1_PWR_CON, PWR_ISO);
	regmap_clear_bits(spm, SPM_MD1_PWR_CON, PWR_CLK_DIS);
	regmap_set_bits(spm, SPM_MD1_PWR_CON, PWR_RST_B);
	regmap_clear_bits(spm, SPM_MD_EXT_BUCK_ISO, BIT(0));

	regmap_write(infra, INFRA_PROT0_CLR, INFRA_PROT0_MD1_STEP2);
	regmap_write(infra, INFRA_PROT1_CLR, INFRA_PROT1_MD_TO_AP);
	regmap_write(infra, INFRA_PROT0_CLR, INFRA_PROT0_AP_TO_MD);
	/* A register of the modem would hang the CPU while this is closed */
	return modem_wait(modem, infra, INFRA_PROT0_STA,
			  INFRA_PROT0_AP_TO_MD | INFRA_PROT0_MD1_STEP2, 0,
			  "open the AP to modem bus");
}

static int modem_init_plls(struct mt6765_modem *modem)
{
	void __iomem *pll = modem->pll, *clksw = modem->clksw;
	u32 v;
	int i;

	if (readl_poll_timeout(pll, v, v, 20 * USEC_PER_MSEC,
			       2 * USEC_PER_SEC))
		goto timeout;
	regmap_set_bits(modem->apmixedsys, APMIXED_AP_PLL_CON0,
			APMIXED_MD_26M_EN);
	usleep_range(100, 200);

	/* Values of the vendor kernel, without public documentation */
	writel(0x02020e88, pll + 0x04);
	writel(0x801713b1, pll + 0x60);
	writel(0x80171400, pll + 0x58);
	writel(0x80229e00, pll + 0x50);
	writel(0x80204e00, pll + 0x48);
	writel(0x80213c00, pll + 0x40);
	if (readl_poll_timeout(pll + 0xc00, v, !(v & BIT(14)), 100,
			       USEC_PER_SEC))
		goto timeout;
	writel(readl(pll + 0x64) & ~BIT(7), pll + 0x64);
	writel(0x04c43100, pll + 0x104);

	writel(0x100010, pll + 0x10);
	for (i = 1; i <= 50; i++) {
		v = readl(pll + 0x10);
		if (i % 5 == 0)
			writel(0x100010, pll + 0x10);
		msleep(20);
		if (v == 0x100010)
			break;
	}
	if (v != 0x100010)
		goto timeout;
	if (readl_poll_timeout(clksw + 0x84, v, v & BIT(15),
			       20 * USEC_PER_MSEC, USEC_PER_SEC))
		goto timeout;
	writel(readl(clksw + 0x24) | 0x3, clksw + 0x24);
	writel(readl(clksw + 0x24) | 0x58103fc, clksw + 0x24);
	writel(readl(clksw + 0x28) | 0x10, clksw + 0x28);
	writel(0x1, clksw + 0x20);
	writel(0xffff, pll + 0x314);
	writel(0xffff, pll + 0x318);
	writel(0x62930000, pll + 0xf00);
	return 0;

timeout:
	dev_err(modem->dev, "timeout: clocks of the modem (%#x)\n", v);
	return -ETIMEDOUT;
}

/* Close the way to the modem, which now uses the bus by itself */
static int modem_hand_over_bus(struct mt6765_modem *modem)
{
	struct regmap *infra = modem->infracfg;
	int ret;

	regmap_write(infra, INFRA_PROT0_SET, INFRA_PROT0_AP_TO_MD);
	ret = modem_wait(modem, infra, INFRA_PROT0_STA, INFRA_PROT0_AP_TO_MD,
			 INFRA_PROT0_AP_TO_MD, "close the AP to modem bus");
	if (ret)
		return ret;
	regmap_write(infra, INFRA_PROT1_CLR, INFRA_PROT1_MD_TO_AP);
	ret = modem_wait(modem, infra, INFRA_PROT1_STA, INFRA_PROT1_MD_TO_AP,
			 0, "open the modem to AP bus");
	if (ret)
		return ret;
	return regmap_set_bits(infra, INFRA_AP2MD_DUMMY,
			       INFRA_AP2MD_BUS_READY);
}

/* Shared memory */

static void smem_clear(struct mt6765_modem *modem, u32 start, u32 size)
{
	memset32(modem->smem + start / 4, 0, size / 4);
}

static u32 ccci_create_queues(struct mt6765_modem *modem, u32 start,
			      const u16 *rx_kb, const u16 *tx_kb, u32 *queue)
{
	u32 pos = start;
	int i;

	for (i = 0; i < CCCI_QUEUES; i++) {
		struct ccci_ring *ring = (void *)modem->smem + pos;

		ring->guard[0] = CCCI_RING_GUARD_HEAD;
		ring->guard[1] = CCCI_RING_GUARD_HEAD;
		ring->rx_len = rx_kb[i] * SZ_1K;
		ring->tx_len = tx_kb[i] * SZ_1K;
		if (queue)
			queue[i] = pos;
		pos += sizeof(*ring) + (rx_kb[i] + tx_kb[i]) * SZ_1K;
		modem->smem[pos / 4] = CCCI_RING_GUARD_TAIL;
		modem->smem[pos / 4 + 1] = CCCI_RING_GUARD_TAIL;
		pos += 8;
	}
	return pos - start;
}

/* The modem stops if it does not find this table */
static int modem_write_ccb_table(struct mt6765_modem *modem)
{
	static const struct {
		u32 dl_page, ul_page;
		u16 dl_pages, ul_pages, count;
	} blocks[] = {
		{ SZ_1K, SZ_1K, 32, 32, 1 },
		{ 20 * SZ_1K, 128, 6, 1, 1 },
		{ 512, SZ_1K, 72, 32, 1 },
		{ 512, 128, 64, 1, 2 },
		{ 512, 128, 256, 1, 1 },
		{ 128, 128, 1, 1, 11 },
		{ 128, 128, 5, 1, 1 },
		{ 512, SZ_1K, 32, 16, 1 },
		{ 65 * SZ_1K, 63 * SZ_1K, 8, 8, 1 },
	};
	u32 *entry = modem->smem + SMEM_CCB_CTRL / 4;
	u32 total = 0;
	int i, j;

	smem_clear(modem, SMEM_CCB_CTRL, SZ_4K);
	for (i = 0; i < ARRAY_SIZE(blocks); i++) {
		for (j = 0; j < blocks[i].count; j++, entry += 16) {
			entry[5] = blocks[i].dl_page;
			entry[6] = blocks[i].dl_page * blocks[i].dl_pages;
			entry[7] = CCB_MAGIC;
			entry[13] = blocks[i].ul_page;
			entry[14] = blocks[i].ul_page * blocks[i].ul_pages;
			entry[15] = CCB_MAGIC;
			total += entry[6] + entry[14];
		}
	}
	return WARN_ON(total != CCB_USED) ? -EINVAL : 0;
}

static int modem_prepare_memory(struct mt6765_modem *modem)
{
	int i, ret;

	smem_clear(modem, 0, SMEM_NETD);
	smem_clear(modem, SMEM_NETD, SMEM_AUDIO - SMEM_NETD);
	smem_clear(modem, SMEM_DFD, SMEM_DFD_SIZE);
	smem_clear(modem, SMEM_QUEUES,
		   SMEM_EXP_QUEUES + SMEM_EXP_QUEUES_SIZE - SMEM_QUEUES);
	modem->queues_size = ccci_create_queues(modem, SMEM_QUEUES, ccci_rx_kb,
						ccci_tx_kb, modem->queue);
	ccci_create_queues(modem, SMEM_EXP_QUEUES, ccci_exp_kb, ccci_exp_kb,
			   NULL);
	memset32(modem->ccb, 0, CCB_SIZE / 4);
	ret = modem_write_ccb_table(modem);
	if (ret)
		return ret;

	regmap_write(modem->infracfg, INFRA_RST3_SET, INFRA_RST3_CCIF);
	regmap_write(modem->infracfg, INFRA_RST3_CLR, INFRA_RST3_CCIF);
	for (i = 0; i < CCIF_CHDATA_SIZE; i += 4) {
		writel(0, modem->ccif_ap + CCIF_CHDATA + i);
		writel(0, modem->ccif_md + CCIF_CHDATA + i);
	}
	/* Where the modem writes the trace of its boot */
	writel(CCIF_TRACE_MAGIC, modem->ccif_ap + CCIF_TRACE);
	writel(SMEM_MD_ADDR + SMEM_TRACE, modem->ccif_ap + CCIF_TRACE + 4);
	writel(SMEM_TRACE_SIZE, modem->ccif_ap + CCIF_TRACE + 8);
	return 0;
}

/* Messages to the modem */

/* Call with tx_lock held */
static void ccif_ring_doorbell(struct mt6765_modem *modem, int channel)
{
	/* While the channel is busy, the modem still has to look at the queue */
	if (readl(modem->ccif_ap + CCIF_BUSY) & BIT(channel))
		return;
	writel(BIT(channel), modem->ccif_ap + CCIF_BUSY);
	writel(channel, modem->ccif_ap + CCIF_TCHNUM);
}

static int ccci_try_send(struct mt6765_modem *modem, enum ccci_queue queue,
			 enum ccci_channel channel, u32 *msg, u32 len)
{
	struct ccci_ring *ring = (void *)modem->smem + modem->queue[queue];
	u32 size = ccci_tx_kb[queue] * SZ_1K;
	u32 *data = ring->data + ccci_rx_kb[queue] * SZ_1K / 4;
	struct ccci_header *header = (void *)msg;
	u32 read, write, pkt, i, v;

	if (!modem_active(modem))
		return -EIO;
	read = READ_ONCE(ring->tx_read);
	write = READ_ONCE(ring->tx_write);	/* only written here */
	if (write >= size || !IS_ALIGNED(write, 8))
		return -EIO;
	/*
	 * The modem updates its pointer in several steps: it adds the length,
	 * rounds it up to 8 and then wraps it. A value seen in the middle is
	 * safe when it is rounded down, but one past the end has to be read
	 * again.
	 */
	if (read >= size)
		return -EAGAIN;
	read = ALIGN_DOWN(read, 8);
	pkt = ALIGN(len, 8) + CCCI_PKT_OVERHEAD;
	if (pkt >= (read + size - write - 1) % size)
		return -EAGAIN;

	header->status = FIELD_PREP(CCCI_STATUS_CHANNEL, channel) |
			 FIELD_PREP(CCCI_STATUS_SEQ,
				    modem->tx_seq[channel] & 0x7fff);
	/* The modem checks the sequence from the start only during its boot */
	if (!READ_ONCE(modem->handshake_done))
		header->status |= CCCI_STATUS_ASSERT;

	for (i = 0; i < pkt; i += 4) {
		if (i == 0)
			v = CCCI_PKT_HEAD;
		else if (i == 4)
			v = len;
		else if (i >= pkt - 8)
			v = CCCI_PKT_TAIL;
		else
			v = i - 8 < len ? msg[(i - 8) / 4] : 0;
		WRITE_ONCE(data[((write + i) % size) / 4], v);
	}
	wmb();	/* the whole message before the pointer */
	WRITE_ONCE(ring->tx_write, (write + pkt) % size);
	mb();	/* the pointer before looking at the channel */
	ccif_ring_doorbell(modem, queue);
	modem->tx_seq[channel]++;
	return 0;
}

/*
 * Send a message, which starts with a struct ccci_header. The buffer has to be
 * readable up to the next multiple of 4. Wait up to @timeout_ms for space.
 */
static int ccci_send(struct mt6765_modem *modem, enum ccci_queue queue,
		     enum ccci_channel channel, u32 *msg, u32 len,
		     unsigned int timeout_ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(timeout_ms);
	int ret;

	for (;;) {
		bool last = time_after_eq(jiffies, end);

		mutex_lock(&modem->tx_lock);
		ret = ccci_try_send(modem, queue, channel, msg, len);
		mutex_unlock(&modem->tx_lock);
		if (ret != -EAGAIN || last)
			return ret;
		if (signal_pending(current))
			return -ERESTARTSYS;
		usleep_range(300, 600);
	}
}

/* First message: the modem asks for the features of this side */

#define RUNTIME_FEATURES		64
#define RUNTIME_QUERY_MAGIC		0x49434343
#define RUNTIME_DATA_MAGIC		0x43434349

#define FEATURE_SUPPORT			GENMASK(3, 0)
#define FEATURE_VERSION			GENMASK(7, 4)

enum feature_support {
	FEATURE_NOT_EXIST,
	FEATURE_NOT_SUPPORT,
	FEATURE_MUST_SUPPORT,
	FEATURE_OPTIONAL_SUPPORT,
	FEATURE_SUPPORT_BACKWARD_COMPAT,
};

enum runtime_feature {
	BOOT_INFO = 0,
	EXCEPTION_SHARE_MEMORY = 1,
	CCIF_SHARE_MEMORY = 2,
	SMART_LOGGING_SHARE_MEMORY = 3,
	MD1MD3_SHARE_MEMORY = 4,
	MISC_INFO_HIF_DMA_REMAP = 5,
	MISC_INFO_RTC_32K_LESS = 6,
	MISC_INFO_RANDOM_SEED_NUM = 7,
	MISC_INFO_GPS_COCLOCK = 8,
	MISC_INFO_SBP_ID = 9,
	MISC_INFO_CCCI = 10,
	MISC_INFO_CLIB_TIME = 11,
	MISC_INFO_C2K = 12,
	MD_IMAGE_START_MEMORY = 13,
	CCISM_SHARE_MEMORY = 14,
	CCB_SHARE_MEMORY = 15,
	DHL_RAW_SHARE_MEMORY = 16,
	DT_NETD_SHARE_MEMORY = 17,
	DT_USB_SHARE_MEMORY = 18,
	EE_AFTER_EPOF = 19,
	AP_CCMNI_MTU = 20,
	MISC_INFO_CUSTOMER_VAL = 21,
	MISC_INFO_C2K_MEID = 24,
	LWA_SHARE_MEMORY = 25,
	AUDIO_RAW_SHARE_MEMORY = 26,
	MULTI_MD_MPU = 27,
	CCISM_SHARE_MEMORY_EXP = 28,
	MD_PHY_CAPTURE = 29,
	MD_CONSYS_SHARE_MEMORY = 30,
	MD_USIP_SHARE_MEMORY = 31,
	MD_MTEE_SHARE_MEMORY_ENABLE = 32,
	MD_POS_SHARE_MEMORY = 33,
	UDC_RAW_SHARE_MEMORY = 34,
};

/* The same answers as the vendor kernel gives on this SoC */
static enum feature_support modem_feature_support(struct mt6765_modem *modem,
						  enum runtime_feature id)
{
	switch (id) {
	case MISC_INFO_RTC_32K_LESS:
		return modem->no_32k_crystal ? FEATURE_MUST_SUPPORT :
					       FEATURE_NOT_SUPPORT;
	case BOOT_INFO:
	case EXCEPTION_SHARE_MEMORY:
	case CCIF_SHARE_MEMORY:
	case MISC_INFO_HIF_DMA_REMAP:
	case MISC_INFO_RANDOM_SEED_NUM:
	case MISC_INFO_GPS_COCLOCK:
	case MISC_INFO_SBP_ID:
	case MISC_INFO_CCCI:
	case MISC_INFO_CLIB_TIME:
	case MISC_INFO_C2K:
	case CCISM_SHARE_MEMORY:
	case CCB_SHARE_MEMORY:
	case DHL_RAW_SHARE_MEMORY:
	case DT_NETD_SHARE_MEMORY:
	case DT_USB_SHARE_MEMORY:
	case EE_AFTER_EPOF:
	case AP_CCMNI_MTU:
	case LWA_SHARE_MEMORY:
	case AUDIO_RAW_SHARE_MEMORY:
	case MULTI_MD_MPU:
	case CCISM_SHARE_MEMORY_EXP:
	case MD_CONSYS_SHARE_MEMORY:
		return FEATURE_MUST_SUPPORT;
	case MD_IMAGE_START_MEMORY:
	case MD_MTEE_SHARE_MEMORY_ENABLE:
		return FEATURE_OPTIONAL_SUPPORT;
	case SMART_LOGGING_SHARE_MEMORY:
	case MD1MD3_SHARE_MEMORY:
	case MISC_INFO_CUSTOMER_VAL:
	case MISC_INFO_C2K_MEID:
	case MD_PHY_CAPTURE:
	case MD_USIP_SHARE_MEMORY:
	case MD_POS_SHARE_MEMORY:
	case UDC_RAW_SHARE_MEMORY:
		return FEATURE_NOT_SUPPORT;
	}
	return FEATURE_NOT_EXIST;
}

static int modem_region(u32 *data, u32 start, u32 size)
{
	data[0] = start;
	data[1] = size;
	return 2;
}

/* Fill the data of a feature and return its number of words, up to 4 */
static int modem_feature_data(struct mt6765_modem *modem,
			      enum runtime_feature id, u32 *data)
{
	time64_t now;

	memset(data, 0, 4 * sizeof(*data));
	switch (id) {
	case BOOT_INFO:		/* a normal boot, on the control channel */
	case MISC_INFO_HIF_DMA_REMAP:
	case MISC_INFO_RTC_32K_LESS:
	case MISC_INFO_GPS_COCLOCK:
	case MISC_INFO_SBP_ID:
	case MISC_INFO_C2K:
	case EE_AFTER_EPOF:
		return 4;
	case MISC_INFO_RANDOM_SEED_NUM:
		data[0] = get_random_u32();
		return 4;
	case MISC_INFO_CCCI:	/* sequence check and status poll */
		data[0] = BIT(0) | BIT(1);
		return 4;
	case MISC_INFO_CLIB_TIME:
		now = ktime_get_real_seconds();
		data[0] = lower_32_bits(now);
		data[1] = upper_32_bits(now);
		return 4;
	case EXCEPTION_SHARE_MEMORY:
		return modem_region(data, SMEM_MD_ADDR, SMEM_EXP_SIZE);
	case CCIF_SHARE_MEMORY:
		return modem_region(data, SMEM_MD_ADDR + SMEM_QUEUES,
				    modem->queues_size);
	case MD_IMAGE_START_MEMORY:
		return modem_region(data, MD_IMAGE_ADDR, MD_IMAGE_SIZE);
	case CCISM_SHARE_MEMORY:
		return modem_region(data, SMEM_MD_ADDR + SMEM_CCISM,
				    32 * SZ_1K);
	case CCB_SHARE_MEMORY:
		modem_region(data, SMEM_MD_ADDR + SMEM_CCB_CTRL, SZ_4K);
		return 2 + modem_region(data + 2, CCB_MD_ADDR, CCB_USED);
	case DHL_RAW_SHARE_MEMORY:
		return modem_region(data, CCB_MD_ADDR + CCB_RAW_DHL,
				    CCB_SIZE - CCB_RAW_DHL);
	case DT_NETD_SHARE_MEMORY:
		return modem_region(data, SMEM_MD_ADDR + SMEM_NETD, SZ_4K);
	case DT_USB_SHARE_MEMORY:
		return modem_region(data, SMEM_MD_ADDR + SMEM_USB, SZ_4K);
	case AP_CCMNI_MTU:
		data[0] = CLDMA_MAX_MTU;
		return 1;
	case LWA_SHARE_MEMORY:	/* there is none */
		return modem_region(data, SMEM_MD_ADDR + SMEM_SIZE, 0);
	case AUDIO_RAW_SHARE_MEMORY:
		return modem_region(data, SMEM_MD_ADDR + SMEM_AUDIO,
				    SMEM_AUDIO_SIZE);
	case CCISM_SHARE_MEMORY_EXP:
		return modem_region(data, SMEM_MD_ADDR + SMEM_EXP_QUEUES,
				    SMEM_EXP_QUEUES_SIZE);
	case MD_CONSYS_SHARE_MEMORY:
		return modem_region(data, CCB_MD_ADDR, CCB_SIZE - CCB_RAW_DHL);
	case MD_MTEE_SHARE_MEMORY_ENABLE:
		return 1;
	default:
		return 0;
	}
}

static int modem_write_features(struct mt6765_modem *modem)
{
	u32 *p = modem->smem + SMEM_RUNTIME / 4;
	u32 *end = p + SMEM_RUNTIME_SIZE / 4;
	u32 data[4];
	int i, j, n;

	for (i = 0; i < RUNTIME_FEATURES; i++) {
		u8 query = readl(modem->ccif_ap + CCIF_RX_QUERY + 4 +
				 ALIGN_DOWN(i, 4)) >> (8 * (i % 4));
		enum feature_support support = modem_feature_support(modem, i);
		u8 reply;

		switch (FIELD_GET(FEATURE_SUPPORT, query)) {
		case FEATURE_MUST_SUPPORT:
			if (support < FEATURE_MUST_SUPPORT) {
				dev_err(modem->dev,
					"the modem needs feature %d\n", i);
				return -EPROTO;
			}
			reply = query;
			break;
		case FEATURE_OPTIONAL_SUPPORT:
			reply = !FIELD_GET(FEATURE_VERSION, query) &&
				support >= FEATURE_MUST_SUPPORT ?
				FEATURE_MUST_SUPPORT : FEATURE_NOT_SUPPORT;
			break;
		case FEATURE_SUPPORT_BACKWARD_COMPAT:
			reply = FEATURE_MUST_SUPPORT;
			break;
		default:
			reply = FEATURE_NOT_EXIST;
		}

		n = 0;
		if (FIELD_GET(FEATURE_SUPPORT, reply) == FEATURE_MUST_SUPPORT)
			n = modem_feature_data(modem, i, data);
		if (p + 2 + n > end)
			return -ENOSPC;
		*p++ = i | reply << 8;
		*p++ = n * 4;
		for (j = 0; j < n; j++)
			*p++ = data[j];
	}
	return 0;
}

static int modem_answer_handshake(struct mt6765_modem *modem)
{
	void __iomem *query = modem->ccif_ap + CCIF_RX_QUERY;
	void __iomem *header = modem->ccif_ap + CCIF_TX_HEADER;
	void __iomem *runtime = modem->ccif_ap + CCIF_TX_RUNTIME;
	u32 *tx_power = modem->smem + SMEM_TX_POWER / 4;
	int i, ret;

	if (readl(modem->ccif_ap + CCIF_RX_HEADER + 12) != CCCI_BOOT_ID ||
	    FIELD_GET(CCCI_STATUS_CHANNEL,
		      readl(modem->ccif_ap + CCIF_RX_HEADER + 8)) !=
		      CCCI_CONTROL_RX ||
	    readl(query) != RUNTIME_QUERY_MAGIC ||
	    readl(query + 4 + RUNTIME_FEATURES) != RUNTIME_QUERY_MAGIC)
		return -EBADMSG;
	/* The layout below is the one for a modem which has this feature */
	if (!FIELD_GET(FEATURE_SUPPORT,
		       readl(query + 4 + ALIGN_DOWN(MULTI_MD_MPU, 4)) >>
		       (8 * (MULTI_MD_MPU % 4))))
		return -EOPNOTSUPP;
	ret = modem_write_features(modem);
	if (ret)
		return ret;

	for (i = 0; i < CCIF_TX_RUNTIME_SIZE; i += 4)
		writel(0, runtime + i);
	writel(0, header);
	writel(sizeof(struct ccci_header) + 156, header + 4);
	writel(CCCI_CONTROL_TX, header + 8);
	writel(CCCI_BOOT_ID, header + 12);

	writel(RUNTIME_DATA_MAGIC, runtime);
	writel(0x1000, runtime + 4);	/* the modem has the second feature */
	writel(2, runtime + 68);	/* areas of shared memory */
	writel(SMEM_MD_ADDR + SMEM_RUNTIME, runtime + 72);
	writel(SMEM_RUNTIME_SIZE, runtime + 76);
	writel(SMEM_MD_ADDR + SMEM_RUNTIME + SMEM_RUNTIME_SIZE, runtime + 80);
	writel(SMEM_RUNTIME_SIZE, runtime + 84);
	writel(SMEM_MD_ADDR, runtime + 88);
	writel(SMEM_SIZE, runtime + 92);
	writel(CCB_MD_ADDR, runtime + 96);
	writel(CCB_SIZE, runtime + 100);
	writel(RUNTIME_DATA_MAGIC, runtime + 152);

	/* Guards of the area with the transmission power */
	for (i = 0; i < 44; i++)
		tx_power[i] = i < 2 || i >= 42 ? 0x44444444 : 0;
	wmb();	/* everything before the doorbell */

	if (readl(modem->ccif_ap + CCIF_BUSY) & BIT(CCIF_CH_SRAM))
		return -EBUSY;
	mutex_lock(&modem->tx_lock);
	ccif_ring_doorbell(modem, CCIF_CH_SRAM);
	mutex_unlock(&modem->tx_lock);
	return 0;
}

/* Data path: the rings of the CLDMA */

static u32 cldma_rx_gpd_dma(struct cldma *cldma, u32 i)
{
	return lower_32_bits(cldma->rings_dma) +
	       offsetof(struct cldma_rings, rx) +
	       i % CLDMA_RX_RING * sizeof(struct cldma_gpd);
}

static u32 cldma_tx_gpd_dma(struct cldma *cldma, int q, u32 i)
{
	return lower_32_bits(cldma->rings_dma) +
	       offsetof(struct cldma_rings, tx) +
	       (q * CLDMA_TX_RING + i % CLDMA_TX_RING) *
	       sizeof(struct cldma_gpd);
}

static void cldma_mask_irqs(struct cldma *cldma)
{
	writel(CLDMA_TX_INT_USED, cldma->pdn + CLDMA_TX_INT_MASK_SET);
	/* Here a bit which is set in one register has to be clear in the other */
	writel(0, cldma->ao + CLDMA_AO_RX_MASK_CLR);
	writel(~0, cldma->ao + CLDMA_AO_RX_MASK_SET);
	readl(cldma->ao + CLDMA_AO_RX_MASK_SET);
}

static void cldma_unmask_irqs(struct cldma *cldma)
{
	writel(CLDMA_TX_INT_USED, cldma->pdn + CLDMA_TX_INT_MASK_CLR);
	writel(~(u32)CLDMA_AO_RX_MASK_USED, cldma->ao + CLDMA_AO_RX_MASK_SET);
	writel(CLDMA_AO_RX_MASK_USED, cldma->ao + CLDMA_AO_RX_MASK_CLR);
}

static irqreturn_t cldma_irq(int irq, void *data)
{
	struct mt6765_modem *modem = data;
	struct cldma *cldma = &modem->cldma;
	u32 tx = readl(cldma->pdn + CLDMA_TX_INT) & CLDMA_TX_INT_USED;
	u32 rx = readl(cldma->pdn + CLDMA_RX_INT) & CLDMA_RX_INT_USED;

	if (!tx && !rx)
		return IRQ_NONE;
	cldma_mask_irqs(cldma);
	writel(tx, cldma->pdn + CLDMA_TX_INT);
	writel(rx, cldma->pdn + CLDMA_RX_INT);
	readl(cldma->pdn + CLDMA_RX_INT);
	napi_schedule(&cldma->napi);
	return IRQ_HANDLED;
}

/* Put a new buffer in a place of the ring; the old one stays if this fails */
static int cldma_rx_fill(struct mt6765_modem *modem, u32 i)
{
	struct cldma *cldma = &modem->cldma;
	struct cldma_buffer *buffer = &cldma->rx[i];
	struct sk_buff *skb;
	dma_addr_t dma;

	skb = napi_alloc_skb(&cldma->napi, CLDMA_RX_SIZE);
	if (!skb)
		return -ENOMEM;
	dma = dma_map_single(modem->dev, skb->data, CLDMA_RX_SIZE,
			     DMA_FROM_DEVICE);
	if (dma_mapping_error(modem->dev, dma)) {
		dev_kfree_skb_any(skb);
		return -ENOMEM;
	}
	buffer->skb = skb;
	buffer->dma = dma;
	cldma->rings->rx[i].data = cpu_to_le32(lower_32_bits(dma));
	return 0;
}

static void cldma_rx_give(struct cldma *cldma, u32 i)
{
	struct cldma_gpd *gpd = &cldma->rings->rx[i];

	gpd->len = 0;
	dma_wmb();	/* the descriptor before its owner */
	WRITE_ONCE(gpd->flags, CLDMA_GPD_IRQ | CLDMA_GPD_OWN);
}

static void modem_link_rx(struct mt6765_modem *modem, struct sk_buff *skb)
{
	u8 id = FIELD_GET(CLDMA_RX_HEADER_LINK, skb->data[3]);
	struct net_device *ndev = NULL;

	skb_pull(skb, CLDMA_RX_HEADER);
	rcu_read_lock();
	if (id < MODEM_LINKS)
		ndev = rcu_dereference(modem->links[id]);
	if (!ndev || !(ndev->flags & IFF_UP)) {
		dev_kfree_skb_any(skb);
		goto unlock;
	}
	switch (skb->data[0] >> 4) {
	case 4:
		skb->protocol = htons(ETH_P_IP);
		break;
	case 6:
		skb->protocol = htons(ETH_P_IPV6);
		break;
	default:
		DEV_STATS_INC(ndev, rx_errors);
		dev_kfree_skb_any(skb);
		goto unlock;
	}
	skb->dev = ndev;
	skb_reset_mac_header(skb);
	dev_sw_netstats_rx_add(ndev, skb->len);
	napi_gro_receive(&modem->cldma.napi, skb);
unlock:
	rcu_read_unlock();
}

static int cldma_rx(struct mt6765_modem *modem, int budget)
{
	struct cldma *cldma = &modem->cldma;
	struct cldma_buffer old;
	struct cldma_gpd *gpd;
	int work;
	u32 i, len;

	for (work = 0; work < budget; work++) {
		i = cldma->rx_next;
		gpd = &cldma->rings->rx[i];
		if (READ_ONCE(gpd->flags) & CLDMA_GPD_OWN)
			break;
		dma_rmb();	/* the owner before the rest */
		len = le16_to_cpu(gpd->len);
		old = cldma->rx[i];
		/* Without memory the packet is lost, but not its buffer */
		if (len > CLDMA_RX_HEADER && len <= CLDMA_RX_SIZE &&
		    !cldma_rx_fill(modem, i)) {
			dma_unmap_single(modem->dev, old.dma, CLDMA_RX_SIZE,
					 DMA_FROM_DEVICE);
			skb_put(old.skb, len);
			modem_link_rx(modem, old.skb);
		}
		cldma_rx_give(cldma, i);
		cldma->rx_next = (i + 1) % CLDMA_RX_RING;
	}
	/* It stops when it finds no free buffer */
	wmb();	/* the descriptors before the command */
	if (!(readl(cldma->ao + CLDMA_AO_RX_STATUS) & BIT(0)))
		writel(BIT(0), cldma->pdn + CLDMA_RX_RESUME_CMD);
	return work;
}

/* Call with tx_lock held, after filling a descriptor */
static void cldma_tx_resume(struct cldma *cldma, int q)
{
	wmb();	/* the descriptor before the command */
	if (!cldma->tx_started) {
		cldma->tx_started = true;
		writel(CLDMA_ALL_QUEUES, cldma->pdn + CLDMA_TX_START_CMD);
	} else if (!(readl(cldma->pdn + CLDMA_TX_STATUS) & BIT(q))) {
		writel(BIT(q), cldma->pdn + CLDMA_TX_RESUME_CMD);
	}
}

static void cldma_tx_complete(struct mt6765_modem *modem, int budget)
{
	struct cldma *cldma = &modem->cldma;
	struct cldma_buffer *buffer;
	struct net_device *ndev;
	struct cldma_tx *tx;
	struct cldma_gpd *gpd;
	u32 i;
	int q;

	spin_lock_bh(&cldma->tx_lock);
	for (q = 0; q < CLDMA_TX_QUEUES; q++) {
		tx = &cldma->tx[q];
		while (tx->tail != tx->head) {
			i = tx->tail % CLDMA_TX_RING;
			gpd = &cldma->rings->tx[q][i];
			if (READ_ONCE(gpd->flags) & CLDMA_GPD_OWN)
				break;
			buffer = &tx->buffer[i];
			dma_unmap_single(modem->dev, buffer->dma,
					 buffer->skb->len, DMA_TO_DEVICE);
			napi_consume_skb(buffer->skb, budget);
			buffer->skb = NULL;
			tx->tail++;
		}
		/*
		 * The queue stops if the next descriptor was not ready when
		 * the hardware looked at it. At that moment the status may
		 * still have told modem_link_xmit() that it was running.
		 */
		if (tx->tail != tx->head)
			cldma_tx_resume(cldma, q);
	}

	rcu_read_lock();
	for (i = 0; i < MODEM_LINKS; i++) {
		ndev = rcu_dereference(modem->links[i]);
		if (!ndev || !netif_running(ndev) || !netif_queue_stopped(ndev))
			continue;
		tx = &cldma->tx[READ_ONCE(modem->link_queue[i])];
		if (tx->head - tx->tail <= CLDMA_TX_RING / 2)
			netif_wake_queue(ndev);
	}
	rcu_read_unlock();
	spin_unlock_bh(&cldma->tx_lock);
}

static int cldma_poll(struct napi_struct *napi, int budget)
{
	struct mt6765_modem *modem = container_of(napi, struct mt6765_modem,
						  cldma.napi);
	struct cldma *cldma = &modem->cldma;
	u32 tx, rx;
	int work;

	/* What comes after this is seen below, or causes an interrupt */
	tx = readl(cldma->pdn + CLDMA_TX_INT);
	rx = readl(cldma->pdn + CLDMA_RX_INT);
	writel(tx, cldma->pdn + CLDMA_TX_INT);
	writel(rx, cldma->pdn + CLDMA_RX_INT);
	/* This lets the modem sleep */
	writel(readl(cldma->pdn + CLDMA_BUSY), cldma->pdn + CLDMA_BUSY);
	if (tx & CLDMA_TX_INT_ERROR || rx & CLDMA_RX_INT_ERROR)
		dev_err_ratelimited(modem->dev, "data path error %#x %#x\n",
				    tx, rx);

	cldma_tx_complete(modem, budget);
	work = cldma_rx(modem, budget);
	if (work < budget && napi_complete_done(napi, work))
		cldma_unmask_irqs(cldma);
	return work;
}

static void cldma_free_buffers(struct mt6765_modem *modem)
{
	struct cldma *cldma = &modem->cldma;
	struct cldma_buffer *buffer;
	int i, q;

	for (i = 0; i < CLDMA_RX_RING; i++) {
		buffer = &cldma->rx[i];
		if (!buffer->skb)
			continue;
		dma_unmap_single(modem->dev, buffer->dma, CLDMA_RX_SIZE,
				 DMA_FROM_DEVICE);
		dev_kfree_skb_any(buffer->skb);
		buffer->skb = NULL;
	}
	for (q = 0; q < CLDMA_TX_QUEUES; q++) {
		for (i = 0; i < CLDMA_TX_RING; i++) {
			buffer = &cldma->tx[q].buffer[i];
			if (!buffer->skb)
				continue;
			dma_unmap_single(modem->dev, buffer->dma,
					 buffer->skb->len, DMA_TO_DEVICE);
			dev_kfree_skb_any(buffer->skb);
			buffer->skb = NULL;
		}
	}
}

/* Call with the clocks on and the modem stopped */
static int cldma_start(struct mt6765_modem *modem)
{
	struct cldma *cldma = &modem->cldma;
	struct cldma_gpd *gpd;
	int i, q, ret;

	for (i = 0; i < CLDMA_RX_RING; i++) {
		gpd = &cldma->rings->rx[i];
		gpd->rx_size = cpu_to_le16(CLDMA_RX_SIZE);
		gpd->next = cpu_to_le32(cldma_rx_gpd_dma(cldma, i + 1));
		local_bh_disable();	/* for napi_alloc_skb() */
		ret = cldma_rx_fill(modem, i);
		local_bh_enable();
		if (ret) {
			cldma_free_buffers(modem);
			return ret;
		}
		cldma_rx_give(cldma, i);
	}
	for (q = 0; q < CLDMA_TX_QUEUES; q++) {
		for (i = 0; i < CLDMA_TX_RING; i++) {
			gpd = &cldma->rings->tx[q][i];
			gpd->next = cpu_to_le32(cldma_tx_gpd_dma(cldma, q,
								 i + 1));
			gpd->flags = CLDMA_GPD_IRQ;
		}
	}

	regmap_write(modem->infracfg, INFRA_RST2_SET, INFRA_RST2_CLDMA_AO);
	regmap_write(modem->infracfg, INFRA_RST2_CLR, INFRA_RST2_CLDMA_AO);
	regmap_write(modem->infracfg, INFRA_RST3_SET, INFRA_RST3_CLDMA_PDN);
	regmap_write(modem->infracfg, INFRA_RST3_CLR, INFRA_RST3_CLDMA_PDN);
	regmap_set_bits(modem->infracfg, INFRA_CLDMA_CTRL,
			INFRA_CLDMA_NO_WAKEUP);

	writel(~0, cldma->pdn + CLDMA_TX_INT_MASK_SET);
	for (i = 0; i < 2; i++) {
		writel(~0, cldma->pdn + CLDMA_TX_INT3_MASK_SET(i));
		writel(~0, cldma->pdn + CLDMA_RX_INT3_MASK_SET(i));
	}
	cldma_mask_irqs(cldma);

	writel(CLDMA_RX_SIZE, cldma->ao + CLDMA_AO_RX_MTU);
	writel(readl(cldma->ao + CLDMA_AO_RX_CFG) | CLDMA_AO_RX_ENABLE,
	       cldma->ao + CLDMA_AO_RX_CFG);
	/* The DMA mask leaves the high part of all the addresses at 0 */
	writel(0, cldma->pdn + CLDMA_TX_START_HIGH);
	writel(0, cldma->ao + CLDMA_AO_TX_START_HIGH);
	writel(0, cldma->ao + CLDMA_AO_RX_START_HIGH);
	for (q = 0; q < CLDMA_TX_QUEUES; q++) {
		writel(cldma_tx_gpd_dma(cldma, q, 0),
		       cldma->pdn + CLDMA_TX_START(q));
		writel(cldma_tx_gpd_dma(cldma, q, 0),
		       cldma->ao + CLDMA_AO_TX_START(q));
	}
	writel(cldma_rx_gpd_dma(cldma, 0), cldma->ao + CLDMA_AO_RX_START);

	napi_enable(&cldma->napi);
	cldma->running = true;
	wmb();	/* the descriptors and the addresses before the command */
	/* The queues to the modem start with the first packet */
	writel(CLDMA_ALL_QUEUES, cldma->pdn + CLDMA_RX_START_CMD);
	readl(cldma->pdn + CLDMA_RX_START_CMD);
	cldma_unmask_irqs(cldma);
	enable_irq(cldma->irq);
	return 0;
}

/* Call when no network interface is left */
static void cldma_stop(struct mt6765_modem *modem)
{
	struct cldma *cldma = &modem->cldma;
	u32 v;
	int ret;

	if (!cldma->running)
		return;
	cldma->running = false;
	disable_irq(cldma->irq);
	napi_disable(&cldma->napi);
	writel(~0, cldma->pdn + CLDMA_TX_INT_MASK_SET);
	cldma_mask_irqs(cldma);
	writel(CLDMA_ALL_QUEUES, cldma->pdn + CLDMA_TX_STOP_CMD);
	writel(CLDMA_ALL_QUEUES, cldma->pdn + CLDMA_RX_STOP_CMD);
	ret = readl_poll_timeout(cldma->pdn + CLDMA_TX_STATUS, v,
				 !(v & CLDMA_ALL_QUEUES), 10, 10000);
	if (!ret)
		ret = readl_poll_timeout(cldma->ao + CLDMA_AO_RX_STATUS, v,
					 !(v & CLDMA_ALL_QUEUES), 10, 10000);
	if (ret)	/* then it may still write to the buffers: keep them */
		dev_warn(modem->dev, "the data path did not stop\n");
	else
		cldma_free_buffers(modem);
}

static void cldma_deinit(void *data)
{
	struct cldma *cldma = data;

	netif_napi_del(&cldma->napi);
	free_netdev(cldma->napi_dev);
}

static int cldma_init(struct mt6765_modem *modem)
{
	struct cldma *cldma = &modem->cldma;
	struct device *dev = modem->dev;
	int ret;

	spin_lock_init(&cldma->tx_lock);
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	cldma->rings = dmam_alloc_coherent(dev, sizeof(*cldma->rings),
					   &cldma->rings_dma, GFP_KERNEL);
	if (!cldma->rings)
		return -ENOMEM;
	cldma->napi_dev = alloc_netdev_dummy(0);
	if (!cldma->napi_dev)
		return -ENOMEM;
	netif_napi_add(cldma->napi_dev, &cldma->napi, cldma_poll);
	return devm_add_action_or_reset(dev, cldma_deinit, cldma);
}

/* Network interfaces, one for each data connection */

struct modem_link {
	struct mt6765_modem *modem;
	u32 id;
};

static void modem_set_link_queue(struct mt6765_modem *modem, u32 id, u32 type)
{
	/* 2 is for the common traffic and 3 for the voice */
	if (id < MODEM_LINKS && (type == 2 || type == 3))
		WRITE_ONCE(modem->link_queue[id], type == 3 ? 3 : 0);
}

static netdev_tx_t modem_link_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct modem_link *link = wwan_netdev_drvpriv(ndev);
	struct mt6765_modem *modem = link->modem;
	struct cldma *cldma = &modem->cldma;
	u32 i, len = skb->len;
	struct cldma_gpd *gpd;
	struct cldma_tx *tx;
	dma_addr_t dma;
	int q;

	if (skb_linearize(skb))
		goto drop;
	dma = dma_map_single(modem->dev, skb->data, len, DMA_TO_DEVICE);
	if (dma_mapping_error(modem->dev, dma))
		goto drop;

	spin_lock_bh(&cldma->tx_lock);
	q = READ_ONCE(modem->link_queue[link->id]);
	tx = &cldma->tx[q];
	if (tx->head - tx->tail >= CLDMA_TX_RING - 1) {
		/* another interface with the same queue has filled it */
		netif_stop_queue(ndev);
		spin_unlock_bh(&cldma->tx_lock);
		dma_unmap_single(modem->dev, dma, len, DMA_TO_DEVICE);
		return NETDEV_TX_BUSY;
	}
	i = tx->head % CLDMA_TX_RING;
	gpd = &cldma->rings->tx[q][i];
	tx->buffer[i].skb = skb;
	tx->buffer[i].dma = dma;
	gpd->data = cpu_to_le32(lower_32_bits(dma));
	gpd->len = cpu_to_le16(len);
	gpd->tx_link = link->id;
	gpd->valid = 1;
	dma_wmb();	/* the descriptor before its owner */
	WRITE_ONCE(gpd->flags, CLDMA_GPD_IRQ | CLDMA_GPD_OWN);
	tx->head++;
	/* One stays empty: the hardware must not find its way around */
	if (tx->head - tx->tail >= CLDMA_TX_RING - 1)
		netif_stop_queue(ndev);
	cldma_tx_resume(cldma, q);
	spin_unlock_bh(&cldma->tx_lock);
	dev_sw_netstats_tx_add(ndev, 1, len);
	return NETDEV_TX_OK;

drop:
	DEV_STATS_INC(ndev, tx_dropped);
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static int modem_link_open(struct net_device *ndev)
{
	netif_start_queue(ndev);
	return 0;
}

static int modem_link_stop(struct net_device *ndev)
{
	netif_stop_queue(ndev);
	return 0;
}

static const struct net_device_ops modem_link_netdev_ops = {
	.ndo_open = modem_link_open,
	.ndo_stop = modem_link_stop,
	.ndo_start_xmit = modem_link_xmit,
};

static void modem_link_setup(struct net_device *ndev)
{
	ndev->netdev_ops = &modem_link_netdev_ops;
	ndev->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
	ndev->needs_free_netdev = true;
	ndev->type = ARPHRD_NONE;
	ndev->flags = IFF_POINTOPOINT | IFF_NOARP;
	ndev->mtu = MODEM_MTU;
	ndev->min_mtu = ETH_MIN_MTU;
	ndev->max_mtu = CLDMA_MAX_MTU;
	ndev->tx_queue_len = DEFAULT_TX_QUEUE_LEN;
}

static int modem_link_new(void *ctxt, struct net_device *ndev, u32 id,
			  struct netlink_ext_ack *extack)
{
	struct modem_link *link = wwan_netdev_drvpriv(ndev);
	struct mt6765_modem *modem = ctxt;
	int ret;

	if (id >= MODEM_LINKS)
		return -EINVAL;
	if (rtnl_dereference(modem->links[id]))
		return -EBUSY;
	link->modem = modem;
	link->id = id;
	ret = register_netdevice(ndev);
	if (ret)
		return ret;
	rcu_assign_pointer(modem->links[id], ndev);
	return 0;
}

static void modem_link_del(void *ctxt, struct net_device *ndev,
			   struct list_head *head)
{
	struct modem_link *link = wwan_netdev_drvpriv(ndev);

	RCU_INIT_POINTER(link->modem->links[link->id], NULL);
	unregister_netdevice_queue(ndev, head);
}

static const struct wwan_ops modem_link_ops = {
	.priv_size = sizeof(struct modem_link),
	.setup = modem_link_setup,
	.newlink = modem_link_new,
	.dellink = modem_link_del,
};

/* Requests of the modem to the kernel (RPC) */

#define RPC_MAX_ARGS			6
#define RPC_MAX_REQUEST			2048
#define RPC_REPLY			0xffff0000

#define RPC_GET_EINT_ATTR		0x4005
#define RPC_CCMNI_QUEUE			0x400d
#define RPC_DTSI_QUERY			0x400e
#define RPC_QUERY_AP_PROPERTY		0x400f

#define RPC_ERR_UNKNOWN			-1
#define RPC_ERR_PARAM			-2
#define RPC_ERR_EINT_NAME		-11
#define RPC_ERR_EINT_TYPE		-12

struct ccci_rpc {
	struct ccci_header header;
	u32 op;
	u32 num;
	u32 args[];		/* for each one: length and data */
};

struct rpc_arg {
	const u8 *data;
	u32 len;
};

static void rpc_put(struct mt6765_modem *modem, u32 *words, const void *data,
		    u32 len)
{
	struct ccci_rpc *reply = (void *)modem->rpc_reply;
	u32 n = DIV_ROUND_UP(len, 4);

	if (WARN_ON(sizeof(*reply) / 4 + *words + 1 + n >
		    ARRAY_SIZE(modem->rpc_reply)))
		return;
	reply->args[(*words)++] = len;
	memcpy(&reply->args[*words], data, len);
	*words += n;
	reply->num++;
}

static void rpc_put_int(struct mt6765_modem *modem, u32 *words, s32 value)
{
	rpc_put(modem, words, &value, sizeof(value));
}

static bool rpc_arg_is(const struct rpc_arg *arg, const char *name)
{
	return strnlen(arg->data, arg->len) == strlen(name) &&
	       !memcmp(arg->data, name, strlen(name));
}

/*
 * Interrupt of the card tray: number, debounce in ms, polarity, sensitivity,
 * socket, dedicated and source pin. This is how the vendor device tree
 * describes it.
 */
static s32 rpc_eint_attribute(const struct rpc_arg *name, u32 type)
{
	static const u8 sim[2][7] = {
		{ 0, 10, 0, 0, 0, 0, 1 },
		{ 1, 10, 0, 0, 0, 0, 2 },
	};

	if (type >= ARRAY_SIZE(sim[0]))
		return RPC_ERR_EINT_TYPE;
	if (rpc_arg_is(name, "MD1_SIM1_HOT_PLUG_EINT"))
		return sim[0][type];
	if (rpc_arg_is(name, "MD1_SIM2_HOT_PLUG_EINT"))
		return sim[1][type];
	return RPC_ERR_EINT_NAME;
}

static void rpc_answer(struct mt6765_modem *modem, u32 op,
		       const struct rpc_arg *args, u32 num, u32 *words)
{
	struct rpc_arg name;
	u32 dt[17];
	const char *text;
	s32 v;

	switch (op) {
	case RPC_GET_EINT_ATTR:
		if (num < 3 || !args[0].len || args[2].len < 4)
			break;
		v = rpc_eint_attribute(&args[0],
				       get_unaligned_le32(args[2].data));
		rpc_put_int(modem, words, min(v, 0));
		rpc_put_int(modem, words, v);
		return;
	case RPC_CCMNI_QUEUE:	/* not a question: a link and its queue */
		if (num != 1 || args[0].len < 8)
			break;
		modem_set_link_queue(modem, get_unaligned_le32(args[0].data),
				     get_unaligned_le32(args[0].data + 4));
		rpc_put_int(modem, words, 0);
		rpc_put_int(modem, words, 0);
		return;
	case RPC_DTSI_QUERY:
		if (num != 1 || args[0].len <= 2)
			break;
		/* This is what a missing property looks like */
		memset(dt, 0x0f, sizeof(dt));
		name.data = args[0].data + 2;
		name.len = args[0].len - 2;
		if (args[0].data[0] == 1 &&
		    rpc_arg_is(&name, "mediatek,md_drdi_rf_set_idx"))
			dt[0] = modem->rf_set_index;
		rpc_put_int(modem, words, 0);
		rpc_put(modem, words, dt, sizeof(dt));
		return;
	case RPC_QUERY_AP_PROPERTY:
		if (num != 1 || !args[0].len)
			break;
		text = rpc_arg_is(&args[0], "ro.product.device") ?
		       modem->product : "";
		rpc_put_int(modem, words, strlen(text));
		rpc_put(modem, words, text, strlen(text) + 1);
		return;
	default:
		dev_warn(modem->dev, "unknown request %#x of the modem\n", op);
		rpc_put_int(modem, words, RPC_ERR_UNKNOWN);
		return;
	}
	dev_warn(modem->dev, "bad request %#x of the modem\n", op);
	rpc_put_int(modem, words, RPC_ERR_PARAM);
	rpc_put_int(modem, words, RPC_ERR_PARAM);
}

static void modem_handle_rpc(struct mt6765_modem *modem, u32 *msg, u32 len)
{
	struct ccci_rpc *request = (void *)msg;
	struct ccci_rpc *reply = (void *)modem->rpc_reply;
	struct rpc_arg args[RPC_MAX_ARGS];
	u32 pos = sizeof(*request), words = 0, i, n;
	int ret;

	if (len < pos || len > RPC_MAX_REQUEST || request->num > RPC_MAX_ARGS)
		goto bad;
	for (i = 0; i < request->num; i++) {
		if (pos + 4 > len)
			goto bad;
		n = msg[pos / 4];
		pos += 4;
		if (n > len - pos)
			goto bad;
		args[i].data = (u8 *)msg + pos;
		args[i].len = n;
		pos += ALIGN(n, 4);
	}

	memset(modem->rpc_reply, 0, sizeof(modem->rpc_reply));
	rpc_answer(modem, request->op, args, request->num, &words);
	reply->header.data[0] = request->header.data[0];
	reply->header.data[1] = sizeof(*reply) + words * 4;
	reply->header.reserved = request->header.reserved;
	reply->op = request->op | RPC_REPLY;
	ret = ccci_send(modem, CCCI_QUEUE_RPC, CCCI_RPC_TX, modem->rpc_reply,
			reply->header.data[1], 100);
	if (ret)
		dev_err(modem->dev, "no answer to the request %#x: %d\n",
			request->op, ret);
	return;
bad:
	dev_err(modem->dev, "bad request of the modem, %u bytes\n", len);
}

static void modem_handle_system(struct mt6765_modem *modem, u32 id)
{
	struct ccci_header msg = { .data = { CCCI_MAGIC } };
	int ret;

	switch (id) {
	case MD_SW_MD1_TX_POWER_REQ:
		/* There is no test cable in the antenna connector */
		msg.data[1] = MD_SW_MD1_TX_POWER;
		msg.reserved = SWTP_NO_TX_POWER;
		break;
	default:
		dev_dbg(modem->dev, "system message %#x\n", id);
		return;
	}
	ret = ccci_send(modem, CCCI_QUEUE_CONTROL, CCCI_SYSTEM_TX,
			(u32 *)&msg, sizeof(msg), 100);
	if (ret)
		dev_err(modem->dev, "no answer to the message %#x: %d\n", id,
			ret);
}

/* AT commands */

static int modem_at_start(struct wwan_port *port)
{
	struct mt6765_modem *modem = wwan_port_get_drvdata(port);

	WRITE_ONCE(modem->at_open, true);
	return 0;
}

static void modem_at_stop(struct wwan_port *port)
{
	struct mt6765_modem *modem = wwan_port_get_drvdata(port);

	WRITE_ONCE(modem->at_open, false);
}

static int modem_at_send(struct wwan_port *port, struct sk_buff *skb,
			 unsigned int timeout_ms)
{
	struct mt6765_modem *modem = wwan_port_get_drvdata(port);
	u32 len = sizeof(struct ccci_header) + skb->len;
	struct ccci_header *msg;
	int ret;

	if (len > CCCI_MTU)
		return -EMSGSIZE;
	msg = kzalloc(ALIGN(len, 4), GFP_KERNEL);
	if (!msg)
		return -ENOMEM;
	msg->data[1] = len;
	ret = skb_copy_bits(skb, 0, msg + 1, skb->len);
	if (!ret)
		ret = ccci_send(modem, CCCI_QUEUE_AT, CCCI_AT_TX, (u32 *)msg,
				len, timeout_ms);
	kfree_sensitive(msg);
	if (!ret)
		consume_skb(skb);
	return ret;
}

static int modem_at_tx(struct wwan_port *port, struct sk_buff *skb)
{
	return modem_at_send(port, skb, 0);
}

static int modem_at_tx_blocking(struct wwan_port *port, struct sk_buff *skb)
{
	return modem_at_send(port, skb, 1000);
}

static const struct wwan_port_ops modem_at_ops = {
	.start = modem_at_start,
	.stop = modem_at_stop,
	.tx = modem_at_tx,
	.tx_blocking = modem_at_tx_blocking,
};

static void modem_handle_at(struct mt6765_modem *modem, const u32 *msg,
			    u32 len)
{
	struct sk_buff *skb;

	len -= sizeof(struct ccci_header);
	if (!modem->at_port || !READ_ONCE(modem->at_open) || !len)
		return;
	skb = alloc_skb(len, GFP_KERNEL);
	if (!skb)
		return;
	skb_put_data(skb, (u8 *)msg + sizeof(struct ccci_header), len);
	wwan_port_rx(modem->at_port, skb);
}

/* State of the modem; everything here runs in the ordered queue */

static void modem_fail(struct mt6765_modem *modem)
{
	if (modem_state(modem) == MODEM_FAILED)
		return;
	modem_set_state(modem, MODEM_FAILED);
	cancel_delayed_work(&modem->boot_timeout);
	if (modem->at_port) {
		wwan_remove_port(modem->at_port);
		modem->at_port = NULL;
	}
	if (modem->has_links) {
		wwan_unregister_ops(modem->dev);
		modem->has_links = false;
	}
	cldma_stop(modem);
}

static void modem_crashed(struct mt6765_modem *modem)
{
	u32 file[17] = {};
	char *name = (char *)file;
	int i;

	if (modem_state(modem) == MODEM_FAILED)
		return;
	modem_fail(modem);
	msleep(500);	/* the modem is still writing its report */
	for (i = 0; i < 16; i++)
		file[i] = READ_ONCE(modem->smem[SMEM_ASSERT_FILE / 4 + i]);
	for (i = 0; name[i]; i++)
		if (name[i] < ' ' || name[i] > '~')
			name[i] = '?';
	dev_err(modem->dev, "the modem stopped%s: %s, line %u\n",
		atomic_read(&modem->watchdog) ? " (watchdog)" : "",
		name[0] ? name : "no report",
		READ_ONCE(modem->smem[SMEM_ASSERT_LINE / 4]));
}

static void modem_boot_timeout(struct work_struct *work)
{
	struct mt6765_modem *modem = container_of(to_delayed_work(work),
						  struct mt6765_modem,
						  boot_timeout);

	if (modem_state(modem) != MODEM_BOOTING)
		return;
	dev_err(modem->dev,
		"the modem did not boot: %s message, %d interrupts, channels %#x, pending %#x, status %#x %#x\n",
		modem->handshake ? "no second" : "no first",
		atomic_read(&modem->irqs), modem->channels_seen,
		readl(modem->ccif_ap + CCIF_RCHNUM), readl(modem->status),
		readl(modem->status + 4));
	modem_fail(modem);
}

static void modem_ready(struct mt6765_modem *modem)
{
	struct wwan_port_caps caps = {
		.frag_len = CCCI_MTU - sizeof(struct ccci_header),
	};
	struct wwan_port *port;
	int ret;

	if (modem_state(modem) != MODEM_BOOTING)
		return;
	WRITE_ONCE(modem->handshake_done, true);
	cancel_delayed_work(&modem->boot_timeout);
	ret = wwan_register_ops(modem->dev, &modem_link_ops, modem, 0);
	if (ret)
		dev_err(modem->dev, "no network interface: %d\n", ret);
	else
		modem->has_links = true;
	port = wwan_create_port(modem->dev, WWAN_PORT_AT, &modem_at_ops, &caps,
				modem);
	if (IS_ERR(port))
		dev_err(modem->dev, "no AT port: %pe\n", port);
	else
		modem->at_port = port;
	modem_set_state(modem, MODEM_RUNNING);
	dev_info(modem->dev, "the modem is running\n");
}

static void modem_handle_control(struct mt6765_modem *modem,
				 const struct ccci_header *header)
{
	if (header->data[1] == MD_INIT_START_BOOT &&
	    header->reserved != CCCI_BOOT_ID)
		modem_ready(modem);
	else if (header->data[1] >= MD_EX && header->data[1] <= MD_EX_LAST)
		modem_crashed(modem);
}

/* Take one message from a queue; return false if nothing was taken */
static bool ccci_receive(struct mt6765_modem *modem, int queue)
{
	struct ccci_ring *ring = (void *)modem->smem + modem->queue[queue];
	u32 size = ccci_rx_kb[queue] * SZ_1K;
	struct ccci_header *header = (void *)modem->rx;
	u32 read, write, len, pkt, i;
	struct sk_buff *skb;

	if (!size)
		return false;
	read = READ_ONCE(ring->rx_read);	/* only written here */
	write = READ_ONCE(ring->rx_write);
	if (read == write)
		return false;
	if (read >= size || write >= size || !IS_ALIGNED(read | write, 8))
		goto bad;
	rmb();	/* the data after the pointer */

#define RING_WORD(pos) READ_ONCE(ring->data[((read + (pos)) % size) / 4])
	len = RING_WORD(4);
	pkt = ALIGN(len, 8) + CCCI_PKT_OVERHEAD;
	if (RING_WORD(0) != CCCI_PKT_HEAD || len < sizeof(*header) ||
	    len > CCCI_RX_MAX || pkt > (write + size - read) % size ||
	    RING_WORD(pkt - 8) != CCCI_PKT_TAIL ||
	    RING_WORD(pkt - 4) != CCCI_PKT_TAIL)
		goto bad;
	/* The server reads at its own pace, the rest waits in the queue */
	if (FIELD_GET(CCCI_STATUS_CHANNEL, RING_WORD(16)) == CCCI_FS_RX &&
	    skb_queue_len(&modem->fs_rx) >= MODEM_FS_RX_QUEUE)
		return false;
	for (i = 0; i < len; i += 4)
		modem->rx[i / 4] = RING_WORD(8 + i);
#undef RING_WORD
	mb();	/* the modem can use the space after the pointer moves */
	WRITE_ONCE(ring->rx_read, (read + pkt) % size);

	switch (FIELD_GET(CCCI_STATUS_CHANNEL, header->status)) {
	case CCCI_CONTROL_RX:
		modem_handle_control(modem, header);
		break;
	case CCCI_SYSTEM_RX:
		modem_handle_system(modem, header->data[1]);
		break;
	case CCCI_AT_RX:
		modem_handle_at(modem, modem->rx, len);
		break;
	case CCCI_FS_RX:
		skb = alloc_skb(len, GFP_KERNEL);
		if (!skb) {
			dev_err(modem->dev, "a request for a file was lost\n");
			break;
		}
		skb_put_data(skb, modem->rx, len);
		skb_queue_tail(&modem->fs_rx, skb);
		wake_up_interruptible(&modem->fs_wait);
		break;
	case CCCI_RPC_RX:
		modem_handle_rpc(modem, modem->rx, len);
		break;
	default:
		dev_dbg(modem->dev, "message of channel %lu, %u bytes\n",
			FIELD_GET(CCCI_STATUS_CHANNEL, header->status), len);
	}
	return true;

bad:
	dev_err(modem->dev, "queue %d is corrupt: %#x %#x\n", queue, read,
		write);
	modem_fail(modem);
	return false;
}

static void modem_work(struct work_struct *work)
{
	struct mt6765_modem *modem = container_of(work, struct mt6765_modem,
						  work);
	u32 events = atomic_xchg(&modem->events, 0);
	bool again;
	int i, ret;

	modem->channels_seen |= events;
	if (!modem_active(modem))
		return;
	if (events & CCIF_CH_EXCEPTION || atomic_read(&modem->watchdog)) {
		modem_crashed(modem);
		return;
	}
	if (events & BIT(CCIF_CH_SRAM) && !modem->handshake) {
		ret = modem_answer_handshake(modem);
		if (ret) {
			dev_err(modem->dev, "bad first message: %d\n", ret);
			modem_fail(modem);
			return;
		}
		modem->handshake = true;
	}
	do {
		again = false;
		for (i = 0; i < CCCI_QUEUES && modem_active(modem); i++)
			again |= ccci_receive(modem, i);
		cond_resched();
	} while (again);
}

static irqreturn_t modem_ccif_irq(int irq, void *data)
{
	struct mt6765_modem *modem = data;
	u32 channels = readl(modem->ccif_ap + CCIF_RCHNUM);

	if (!channels)
		return IRQ_NONE;
	writel(channels, modem->ccif_ap + CCIF_ACK);
	atomic_inc(&modem->irqs);
	atomic_or(channels, &modem->events);
	queue_work(modem->wq, &modem->work);
	return IRQ_HANDLED;
}

static irqreturn_t modem_wdt_irq(int irq, void *data)
{
	struct mt6765_modem *modem = data;

	disable_irq_nosync(irq);
	atomic_set(&modem->watchdog, 1);
	queue_work(modem->wq, &modem->work);
	return IRQ_HANDLED;
}

static int modem_start(struct mt6765_modem *modem)
{
	struct device *dev = modem->dev;
	int ret, uv;

	/*
	 * The bootloader left the supply on. It stays on after a failure,
	 * as it would without this driver.
	 */
	ret = regulator_enable(modem->vmodem);
	if (ret)
		return ret;
	uv = regulator_get_voltage(modem->vmodem);
	if (uv != VMODEM_UV) {
		dev_err(dev, "unexpected voltage of the modem: %d\n", uv);
		return -EINVAL;
	}
	ret = clk_bulk_prepare_enable(modem->num_clks, modem->clks);
	if (ret)
		return ret;
	regmap_write(modem->infracfg, INFRA_PCCIF4_PWR, 1);

	ret = modem_prepare_memory(modem);
	if (ret)
		return ret;
	/* The modem looks at the CLDMA while it boots */
	ret = cldma_start(modem);
	if (ret)
		return ret;
	ret = modem_power_off(modem);
	if (ret)
		goto err_cldma;
	regmap_clear_bits(modem->topckgen, TOP_MD_CLK_GATE,
			  TOP_MD_CLK_GATE_MASK);
	ret = modem_power_on(modem);
	if (ret)
		goto err_power;
	regmap_clear_bits(modem->infracfg, INFRA_AP2MD_DUMMY,
			  INFRA_AP2MD_BUS_READY);
	regmap_write(modem->infracfg, INFRA_PROT1_SET, INFRA_PROT1_MD_TO_AP);
	ret = modem_wait(modem, modem->infracfg, INFRA_PROT1_STA,
			 INFRA_PROT1_MD_TO_AP, INFRA_PROT1_MD_TO_AP,
			 "close the modem to AP bus");
	if (ret)
		goto err_power;
	regmap_update_bits(modem->infracfg, INFRA_MD_SRCCLKENA,
			   INFRA_MD_SRCCLKENA_MASK, INFRA_MD_SRCCLKENA_MD1);
	ret = modem_init_plls(modem);
	if (ret)
		goto err_power;
	writel(MD_RGU_WDT_STOP, modem->rgu + MD_RGU_WDT);

	/* From here on the modem cannot be stopped, so the driver stays */
	__module_get(THIS_MODULE);
	modem_set_state(modem, MODEM_BOOTING);
	queue_delayed_work(modem->wq, &modem->boot_timeout,
			   MODEM_BOOT_TIMEOUT);
	enable_irq(modem->ccif_irq[0]);
	enable_irq(modem->ccif_irq[1]);
	writel(1, modem->boot + MD_BOOT_VECTOR_EN);
	ret = modem_hand_over_bus(modem);
	enable_irq(modem->wdt_irq);
	return ret;

err_power:
	modem_power_off(modem);
	regmap_clear_bits(modem->infracfg, INFRA_MD_SRCCLKENA,
			  INFRA_MD_SRCCLKENA_MASK);
err_cldma:
	cldma_stop(modem);
	return ret;
}

/* Port of the file server: one message for each read() and write() */

static int modem_fs_open(struct inode *inode, struct file *file)
{
	struct mt6765_modem *modem = container_of(file->private_data,
						  struct mt6765_modem, fs);
	int ret = 0;

	mutex_lock(&modem->fs_lock);
	if (modem->fs_open) {
		ret = -EBUSY;
		goto unlock;
	}
	if (modem_state(modem) == MODEM_OFF) {
		ret = modem_start(modem);
		if (ret) {
			dev_err(modem->dev, "cannot start the modem: %d\n",
				ret);
			modem_set_state(modem, MODEM_FAILED);
		}
	} else if (modem_state(modem) == MODEM_FAILED) {
		ret = -EIO;
	}
	if (!ret) {
		file->private_data = modem;
		modem->fs_open = true;
		ret = stream_open(inode, file);
	}
unlock:
	mutex_unlock(&modem->fs_lock);
	return ret;
}

static int modem_fs_release(struct inode *inode, struct file *file)
{
	struct mt6765_modem *modem = file->private_data;

	mutex_lock(&modem->fs_lock);
	modem->fs_open = false;
	mutex_unlock(&modem->fs_lock);
	return 0;
}

static ssize_t modem_fs_read(struct file *file, char __user *buf, size_t count,
			     loff_t *ppos)
{
	struct mt6765_modem *modem = file->private_data;
	struct sk_buff *skb;
	ssize_t ret;

	for (;;) {
		skb = skb_dequeue(&modem->fs_rx);
		if (skb)
			break;
		if (!modem_active(modem))
			return -EIO;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		if (wait_event_interruptible(modem->fs_wait,
					     !skb_queue_empty(&modem->fs_rx) ||
					     !modem_active(modem)))
			return -ERESTARTSYS;
	}
	if (count < skb->len) {
		skb_queue_head(&modem->fs_rx, skb);
		return -EMSGSIZE;
	}
	ret = skb->len;
	if (copy_to_user(buf, skb->data, skb->len))
		ret = -EFAULT;
	consume_skb(skb);
	/* there may be more, which did not fit in the list */
	queue_work(modem->wq, &modem->work);
	return ret;
}

static ssize_t modem_fs_write(struct file *file, const char __user *buf,
			      size_t count, loff_t *ppos)
{
	struct mt6765_modem *modem = file->private_data;
	u32 *msg;
	int ret;

	if (count < sizeof(struct ccci_header) + 4 || count > CCCI_MTU + 20)
		return -EMSGSIZE;
	msg = kzalloc(ALIGN(count, 4), GFP_KERNEL);
	if (!msg)
		return -ENOMEM;
	if (copy_from_user(msg, buf, count))
		ret = -EFAULT;
	else
		ret = ccci_send(modem, CCCI_QUEUE_FS, CCCI_FS_TX, msg, count,
				file->f_flags & O_NONBLOCK ? 0 : 5000);
	kfree(msg);
	return ret ?: count;
}

static __poll_t modem_fs_poll(struct file *file, poll_table *wait)
{
	struct mt6765_modem *modem = file->private_data;
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(file, &modem->fs_wait, wait);
	if (!skb_queue_empty(&modem->fs_rx))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (!modem_active(modem))
		mask |= EPOLLERR | EPOLLHUP;
	return mask;
}

static const struct file_operations modem_fs_ops = {
	.owner = THIS_MODULE,
	.open = modem_fs_open,
	.release = modem_fs_release,
	.read = modem_fs_read,
	.write = modem_fs_write,
	.poll = modem_fs_poll,
};

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct mt6765_modem *modem = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", modem_state_names[modem_state(modem)]);
}
static DEVICE_ATTR_RO(state);

static struct attribute *modem_attrs[] = {
	&dev_attr_state.attr,
	NULL
};
ATTRIBUTE_GROUPS(modem);

static int modem_map_memory(struct mt6765_modem *modem, int index, size_t size,
			    u32 **map)
{
	struct resource res;
	void *p;
	int ret;

	ret = of_reserved_mem_region_to_resource(modem->dev->of_node, index,
						 &res);
	if (ret)
		return dev_err_probe(modem->dev, ret, "no memory region %d\n",
				     index);
	if (resource_size(&res) != size)
		return dev_err_probe(modem->dev, -EINVAL,
				     "bad size of memory region %d\n", index);
	p = devm_memremap(modem->dev, res.start, size, MEMREMAP_WC);
	if (IS_ERR(p))
		return PTR_ERR(p);
	*map = p;
	return 0;
}

static void modem_fs_deregister(void *data)
{
	misc_deregister(data);
}

static int modem_map_registers(struct mt6765_modem *modem,
			       struct platform_device *pdev)
{
	const struct {
		const char *name;
		void __iomem **base;
	} regs[] = {
		{ "ccif-ap", &modem->ccif_ap },
		{ "ccif-md", &modem->ccif_md },
		{ "status", &modem->status },
		{ "boot", &modem->boot },
		{ "rgu", &modem->rgu },
		{ "pll", &modem->pll },
		{ "clksw", &modem->clksw },
		{ "cldma-ao", &modem->cldma.ao },
		{ "cldma-pdn", &modem->cldma.pdn },
	};
	const struct {
		const char *name;
		struct regmap **map;
	} syscons[] = {
		{ "mediatek,infracfg", &modem->infracfg },
		{ "mediatek,scpsys", &modem->scpsys },
		{ "mediatek,topckgen", &modem->topckgen },
		{ "mediatek,apmixedsys", &modem->apmixedsys },
	};
	struct device *dev = modem->dev;
	int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		*regs[i].base = devm_platform_ioremap_resource_byname(pdev,
							regs[i].name);
		if (IS_ERR(*regs[i].base))
			return dev_err_probe(dev, PTR_ERR(*regs[i].base),
					     "no registers %s\n",
					     regs[i].name);
	}
	for (i = 0; i < ARRAY_SIZE(syscons); i++) {
		*syscons[i].map = syscon_regmap_lookup_by_phandle(dev->of_node,
							syscons[i].name);
		if (IS_ERR(*syscons[i].map))
			return dev_err_probe(dev, PTR_ERR(*syscons[i].map),
					     "no %s\n", syscons[i].name);
	}
	return 0;
}

static int modem_request_irqs(struct mt6765_modem *modem,
			      struct platform_device *pdev)
{
	const struct {
		const char *name;
		irq_handler_t handler;
		int *irq;
	} irqs[] = {
		{ "cldma", cldma_irq, &modem->cldma.irq },
		{ "ccif0", modem_ccif_irq, &modem->ccif_irq[0] },
		{ "ccif1", modem_ccif_irq, &modem->ccif_irq[1] },
		{ "watchdog", modem_wdt_irq, &modem->wdt_irq },
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(irqs); i++) {
		*irqs[i].irq = platform_get_irq_byname(pdev, irqs[i].name);
		if (*irqs[i].irq < 0)
			return *irqs[i].irq;
		/* Their registers need the clocks, which start with the modem */
		ret = devm_request_irq(modem->dev, *irqs[i].irq,
				       irqs[i].handler, IRQF_NO_AUTOEN,
				       irqs[i].name, modem);
		if (ret)
			return dev_err_probe(modem->dev, ret,
					     "no interrupt %s\n",
					     irqs[i].name);
	}
	return 0;
}

static int mt6765_modem_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6765_modem *modem;
	const char *comma;
	int ret;

	modem = devm_kzalloc(dev, sizeof(*modem), GFP_KERNEL);
	if (!modem)
		return -ENOMEM;
	modem->rx = devm_kzalloc(dev, CCCI_RX_MAX, GFP_KERNEL);
	if (!modem->rx)
		return -ENOMEM;
	modem->dev = dev;
	platform_set_drvdata(pdev, modem);
	INIT_WORK(&modem->work, modem_work);
	INIT_DELAYED_WORK(&modem->boot_timeout, modem_boot_timeout);
	skb_queue_head_init(&modem->fs_rx);
	init_waitqueue_head(&modem->fs_wait);
	ret = devm_mutex_init(dev, &modem->tx_lock);
	if (ret)
		return ret;
	ret = devm_mutex_init(dev, &modem->fs_lock);
	if (ret)
		return ret;

	ret = modem_map_registers(modem, pdev);
	if (ret)
		return ret;
	ret = modem_map_memory(modem, 0, SMEM_SIZE, &modem->smem);
	if (ret)
		return ret;
	ret = modem_map_memory(modem, 1, CCB_SIZE, &modem->ccb);
	if (ret)
		return ret;
	modem->num_clks = devm_clk_bulk_get_all(dev, &modem->clks);
	if (modem->num_clks < 0)
		return dev_err_probe(dev, modem->num_clks, "no clocks\n");
	modem->vmodem = devm_regulator_get(dev, "vmodem");
	if (IS_ERR(modem->vmodem))
		return dev_err_probe(dev, PTR_ERR(modem->vmodem),
				     "no supply\n");

	/* The modem picks the settings of its radio with these */
	ret = of_property_read_u32(dev->of_node, "mediatek,rf-set-index",
				   &modem->rf_set_index);
	if (ret)
		return dev_err_probe(dev, ret, "no radio settings\n");
	modem->no_32k_crystal = of_property_read_bool(dev->of_node,
						"mediatek,no-32k-crystal");
	ret = of_property_read_string(of_root, "compatible", &modem->product);
	if (ret)
		return ret;
	comma = strchr(modem->product, ',');
	if (comma)
		modem->product = comma + 1;

	modem->wq = devm_alloc_ordered_workqueue(dev, "mt6765-modem",
						 WQ_HIGHPRI);
	if (!modem->wq)
		return -ENOMEM;
	ret = modem_request_irqs(modem, pdev);
	if (ret)
		return ret;

	ret = cldma_init(modem);
	if (ret)
		return ret;

	modem->fs.minor = MISC_DYNAMIC_MINOR;
	modem->fs.name = "mt6765-modem-fs";
	modem->fs.fops = &modem_fs_ops;
	modem->fs.mode = 0600;
	modem->fs.parent = dev;
	ret = misc_register(&modem->fs);
	if (ret)
		return dev_err_probe(dev, ret, "no port for the files\n");
	return devm_add_action_or_reset(dev, modem_fs_deregister, &modem->fs);
}

/* Nobody has tried yet what the modem does while the system sleeps */
static int mt6765_modem_suspend(struct device *dev)
{
	struct mt6765_modem *modem = dev_get_drvdata(dev);

	return modem_state(modem) == MODEM_OFF ? 0 : -EBUSY;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6765_modem_pm_ops, mt6765_modem_suspend,
				NULL);

static const struct of_device_id mt6765_modem_of_match[] = {
	{ .compatible = "mediatek,mt6765-modem" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6765_modem_of_match);

static struct platform_driver mt6765_modem_driver = {
	.probe = mt6765_modem_probe,
	.driver = {
		.name = "mt6765-modem",
		.of_match_table = mt6765_modem_of_match,
		.dev_groups = modem_groups,
		.pm = pm_sleep_ptr(&mt6765_modem_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mt6765_modem_driver);

MODULE_DESCRIPTION("Driver for the modem of the MediaTek MT6765");
MODULE_LICENSE("GPL");
