// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6765 connectivity subsystem (CONSYS)
 *
 * The CONSYS holds the Wi-Fi and Bluetooth functions of the SoC, which share
 * one processor and an external MT6631 radio. This driver powers the
 * subsystem, starts its processor, loads the ROM patch and calibrates the
 * radio. The drivers of the functions take over from there.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/soc/mediatek/mt6765-consys.h>
#include <linux/unaligned.h>

/* INFRACFG: position of the firmware memory, in units of 16 MiB */
#define INFRA_EMI_MAPPING	0x380
#define  EMI_MAPPING_MASK	GENMASK(11, 0)
#define INFRA_EMI_PERI_MAPPING	0x388
#define  EMI_PERI_MASK		GENMASK(27, 16)
#define  EMI_PERI_VAL		0x10
#define EMI_WINDOW		SZ_16M
#define EMI_SIZE		SZ_4M
/* Where the CONSYS processor sees the firmware memory */
#define EMI_MCU_BASE		0xf0000000

/* MT6357: 26 MHz clock output of the radio */
#define DCXO_XO_WCN_MASK	GENMASK(5, 3)
#define DCXO_XO_WCN_EN		BIT(5)

#define MCU_ROM_DELSEL		0x114
#define  MCU_ROM_DELSEL_MASK	GENMASK(15, 0)
#define  MCU_ROM_DELSEL_VAL	0x17
#define MCU_EMI_CTRL		0x150
#define  MCU_EMI_CTRL_EN	(BIT(0) | BIT(15) | BIT(21))
#define MCU_READY		0x600
#define  MCU_READY_VAL		0x1d1e
#define TOP_MISC_IP_VERSION	0x010
#define  IP_VERSION_MT6765	0x10020300
#define MISC_ON_COCLK_ACK	0x204
#define  COCLK_ACK_EN		BIT(0)

/* BTIF: serial port between the application processor and the CONSYS */
#define BTIF_DATA		0x00
#define BTIF_IER		0x04
#define  BTIF_IER_RX		BIT(0)
#define  BTIF_IER_TX		BIT(1)
#define BTIF_IIR		0x08	/* read */
#define  BTIF_IIR_RX		(BIT(2) | BIT(6))
#define BTIF_FIFOCTRL		0x08	/* write */
#define  BTIF_CLEAR_RX		BIT(1)
#define  BTIF_CLEAR_TX		BIT(2)
#define BTIF_FAKELCR		0x0c
#define BTIF_LSR		0x14
#define  BTIF_LSR_RX_READY	BIT(0)
#define  BTIF_LSR_TX_EMPTY	BIT(6)
#define BTIF_DMA_EN		0x4c
#define  BTIF_DMA_RXTX		GENMASK(1, 0)
#define  BTIF_DMA_AUTORST	BIT(2)
#define BTIF_TRI_LVL		0x60
#define  BTIF_TRI_LVL_VAL	0x18
#define BTIF_HANDSHAKE		0x6c
#define  BTIF_HANDSHAKE_EN	BIT(0)
#define BTIF_FIFO_SIZE		16

/* Packet: 4 byte header, payload, 2 byte CRC (unused in this mode) */
#define STP_HDR_LEN		4
#define STP_CRC_LEN		2
#define STP_START_MASK		GENMASK(7, 6)
#define STP_START		0x80
#define STP_TYPE		GENMASK(6, 4)
#define STP_TYPE_BT		0
#define STP_TYPE_WMT		4
#define STP_LEN_HIGH		GENMASK(3, 0)
#define STP_MAX_PAYLOAD		4095

#define WMT_TIMEOUT_MS		2000
#define WMT_CALIB_TIMEOUT_MS	10000
#define WMT_BT_TIMEOUT_MS	4000
#define WMT_MAX_CMD		21
#define WMT_MAX_ANSWER		512

#define PATCH_ADDR		0x0001c000
#define PATCH_SKIP		2	/* checksum after the header */
#define PATCH_PDA_CFG		0x0002022f
#define PATCH_PDA_HDR_LEN	12

#define FW_HW_VERSION		0x8a00
#define FW_PATCH		"mediatek/mt6765/soc1_0_patch_mcu_1_1_hdr.bin"
#define FW_RAM_BT		"mediatek/mt6765/soc1_0_ram_bt_1_1_hdr.bin"
#define FW_RAM_MCU		"mediatek/mt6765/soc1_0_ram_mcu_1_1_hdr.bin"
#define FW_RAM_WIFI		"mediatek/mt6765/soc1_0_ram_wifi_1_1_hdr.bin"

struct consys_ram_hdr {
	char date[16];
	char platform[4];
	__be16 hw_version;
	__be16 sw_version;
	__le32 addr;	/* bits 7:0: file number */
	__le32 type;
	u8 crc[16];
} __packed;

/* The patch has a shorter header than the other files */
struct consys_patch_hdr {
	char date[16];
	char platform[4];
	__be16 hw_version;
	__be16 sw_version;
	__le32 addr;	/* bits 7:0: file number */
} __packed;

static const char * const consys_ram_files[] = {
	FW_RAM_BT, FW_RAM_WIFI, FW_RAM_MCU,
};

/* In the order in which they are enabled */
static const char * const consys_supplies[] = {
	"vcn18", "vcn33-bt", "vcn33-wifi", "vcn28",
};

struct mt6765_consys {
	struct device *dev;
	struct platform_device *mcu_pdev;	/* holds the power domain */
	void __iomem *mcu;
	void __iomem *top_misc;
	void __iomem *misc_on;
	void __iomem *btif;
	struct clk *btif_clk;
	struct reset_control *mcu_rst;
	struct regmap *infracfg;
	struct regmap *pmic;
	struct regulator *supplies[ARRAY_SIZE(consys_supplies)];
	void *emi;
	phys_addr_t emi_phys;

	struct mutex lock;	/* protects users, the hardware and commands */
	unsigned int users;

	/* Packet being received, only for the interrupt handler */
	int irq;
	size_t rx_pos;
	size_t rx_len;
	u8 rx_hdr[STP_HDR_LEN];
	u8 rx_buf[STP_MAX_PAYLOAD];

	/* Answer to the last command */
	struct completion wmt_done;
	bool wmt_wait;
	size_t wmt_len;
	u8 wmt_buf[WMT_MAX_ANSWER];

	/* Only changed with the interrupt disabled */
	mt6765_consys_bt_recv_t bt_recv;
	void *bt_priv;
};

static void consys_rmw(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static void consys_btif_init(struct mt6765_consys *consys)
{
	void __iomem *btif = consys->btif;

	writel(0, btif + BTIF_FAKELCR);
	consys_rmw(btif + BTIF_HANDSHAKE, 0, BTIF_HANDSHAKE_EN);
	consys_rmw(btif + BTIF_FIFOCTRL, 0, BTIF_CLEAR_RX);
	consys_rmw(btif + BTIF_FIFOCTRL, BTIF_CLEAR_RX, 0);
	consys_rmw(btif + BTIF_FIFOCTRL, 0, BTIF_CLEAR_TX);
	consys_rmw(btif + BTIF_FIFOCTRL, BTIF_CLEAR_TX, 0);
	writel(BTIF_TRI_LVL_VAL, btif + BTIF_TRI_LVL);
	consys_rmw(btif + BTIF_DMA_EN, BTIF_DMA_RXTX, BTIF_DMA_AUTORST);
	consys->rx_pos = 0;
	/* IIR only reports received data while its interrupt is enabled */
	consys_rmw(btif + BTIF_IER, BTIF_IER_TX, BTIF_IER_RX);
}

static int consys_btif_wait_tx(struct mt6765_consys *consys)
{
	u32 val;

	return readl_poll_timeout(consys->btif + BTIF_LSR, val,
				  val & BTIF_LSR_TX_EMPTY, 10, 100000);
}

static int consys_btif_write(struct mt6765_consys *consys, const u8 *data,
			     size_t len)
{
	size_t i, n;
	int ret;

	for (; len; data += n, len -= n) {
		ret = consys_btif_wait_tx(consys);
		if (ret)
			return ret;

		n = min_t(size_t, len, BTIF_FIFO_SIZE);
		for (i = 0; i < n; i++)
			writeb(data[i], consys->btif + BTIF_DATA);
	}

	return 0;
}

static bool consys_btif_rx_ready(struct mt6765_consys *consys)
{
	return (readl(consys->btif + BTIF_LSR) & BTIF_LSR_RX_READY) ||
	       (readl(consys->btif + BTIF_IIR) & BTIF_IIR_RX);
}

/* A whole packet is in rx_buf */
static void consys_stp_packet(struct mt6765_consys *consys)
{
	switch (FIELD_GET(STP_TYPE, consys->rx_hdr[1])) {
	case STP_TYPE_BT:
		if (consys->bt_recv)
			consys->bt_recv(consys->bt_priv, consys->rx_buf,
					consys->rx_len);
		break;
	case STP_TYPE_WMT:
		if (!READ_ONCE(consys->wmt_wait))
			break;
		consys->wmt_len = min(consys->rx_len, sizeof(consys->wmt_buf));
		memcpy(consys->wmt_buf, consys->rx_buf, consys->wmt_len);
		WRITE_ONCE(consys->wmt_wait, false);
		complete(&consys->wmt_done);
		break;
	default:
		/* The firmware may send log packets */
		break;
	}
}

static void consys_stp_byte(struct mt6765_consys *consys, u8 val)
{
	size_t pos = consys->rx_pos;

	/* Skip what may be left between two packets */
	if (!pos && (val & STP_START_MASK) != STP_START)
		return;

	if (pos < STP_HDR_LEN) {
		consys->rx_hdr[pos] = val;
		consys->rx_pos++;
		if (consys->rx_pos < STP_HDR_LEN)
			return;

		consys->rx_len = FIELD_GET(STP_LEN_HIGH, consys->rx_hdr[1]) << 8 |
				 consys->rx_hdr[2];
		/* An empty packet has no CRC */
		if (!consys->rx_len)
			consys->rx_pos = 0;
		return;
	}

	pos -= STP_HDR_LEN;
	if (pos < consys->rx_len)
		consys->rx_buf[pos] = val;
	consys->rx_pos++;
	if (pos + 1 < consys->rx_len + STP_CRC_LEN)
		return;

	consys->rx_pos = 0;
	consys_stp_packet(consys);
}

static irqreturn_t consys_btif_irq(int irq, void *data)
{
	struct mt6765_consys *consys = data;
	irqreturn_t ret = IRQ_NONE;

	while (consys_btif_rx_ready(consys)) {
		consys_stp_byte(consys, readb(consys->btif + BTIF_DATA));
		ret = IRQ_HANDLED;
	}

	return ret;
}

static int consys_stp_send(struct mt6765_consys *consys, u8 type,
			   const u8 *data, size_t len)
{
	u8 hdr[STP_HDR_LEN] = {
		STP_START,
		FIELD_PREP(STP_TYPE, type) | FIELD_PREP(STP_LEN_HIGH, len >> 8),
		len,
	};
	static const u8 crc[STP_CRC_LEN];
	int ret;

	ret = consys_btif_write(consys, hdr, sizeof(hdr));
	if (!ret)
		ret = consys_btif_write(consys, data, len);
	if (!ret)
		ret = consys_btif_write(consys, crc, sizeof(crc));

	return ret;
}

/*
 * Send a command to the processor and compare the start of the answer, which
 * stays in wmt_buf. Return the length of the answer.
 */
static int consys_wmt_cmd(struct mt6765_consys *consys, const char *name,
			  const u8 *cmd, size_t cmd_len, const u8 *expected,
			  size_t expected_len, unsigned int timeout_ms)
{
	int ret;

	reinit_completion(&consys->wmt_done);
	WRITE_ONCE(consys->wmt_wait, true);

	ret = consys_stp_send(consys, STP_TYPE_WMT, cmd, cmd_len);
	if (!ret && !wait_for_completion_timeout(&consys->wmt_done,
						 msecs_to_jiffies(timeout_ms)))
		ret = -ETIMEDOUT;
	WRITE_ONCE(consys->wmt_wait, false);
	if (ret) {
		dev_err(consys->dev, "%s failed: %d\n", name, ret);
		return ret;
	}

	if (consys->wmt_len < expected_len ||
	    memcmp(consys->wmt_buf, expected, expected_len)) {
		dev_err(consys->dev, "%s: unexpected answer %*ph\n", name,
			(int)min_t(size_t, consys->wmt_len, 16),
			consys->wmt_buf);
		return -EPROTO;
	}

	return consys->wmt_len;
}

#define consys_wmt(consys, name, cmd, expected, timeout_ms)		\
	consys_wmt_cmd(consys, name, cmd, sizeof(cmd), expected,	\
		       sizeof(expected), timeout_ms)

static int consys_load_patch(struct mt6765_consys *consys)
{
	static const u8 config_ok[] = { 0x02, 0x01, 0x01, 0x00, 0x00 };
	static const u8 reset[] = { 0x01, 0x07, 0x01, 0x00, 0x04 };
	static const u8 reset_ok[] = { 0x02, 0x07, 0x01, 0x00, 0x00 };
	u8 config[WMT_MAX_CMD] = { 0x01, 0x01, 0x11, 0x00, 0x00 };
	u8 pda_hdr[PATCH_PDA_HDR_LEN] = { };
	const struct consys_patch_hdr *hdr;
	const struct firmware *fw;
	size_t len;
	int ret;

	ret = request_firmware(&fw, FW_PATCH, consys->dev);
	if (ret)
		return ret;

	hdr = (const void *)fw->data;
	if (fw->size <= sizeof(*hdr) + PATCH_SKIP ||
	    memcmp(hdr->platform, "ALPS", 4) ||
	    be16_to_cpu(hdr->hw_version) != FW_HW_VERSION ||
	    (le32_to_cpu(hdr->addr) & ~0xff) != PATCH_ADDR) {
		dev_err(consys->dev, "invalid firmware %s\n", FW_PATCH);
		ret = -EINVAL;
		goto out;
	}
	len = fw->size - sizeof(*hdr) - PATCH_SKIP;

	put_unaligned_le32(PATCH_ADDR, config + 5);
	put_unaligned_le32(len, config + 9);
	put_unaligned_le32(PATCH_PDA_CFG, config + 17);
	ret = consys_wmt(consys, "patch config", config, config_ok,
			 WMT_TIMEOUT_MS);
	if (ret < 0)
		goto out;

	/* The patch itself follows without packet headers and has no answer */
	put_unaligned_le32(len + sizeof(pda_hdr), pda_hdr);
	ret = consys_btif_write(consys, pda_hdr, sizeof(pda_hdr));
	if (!ret)
		ret = consys_btif_write(consys, fw->data + fw->size - len, len);
	if (!ret)
		ret = consys_btif_wait_tx(consys);
	if (ret) {
		dev_err(consys->dev, "failed to send the patch: %d\n", ret);
		goto out;
	}

	ret = consys_wmt(consys, "patch reset", reset, reset_ok,
			 WMT_TIMEOUT_MS);
	if (ret < 0)
		goto out;
	msleep(20);
	ret = 0;
out:
	release_firmware(fw);
	return ret;
}

static int consys_init_radio(struct mt6765_consys *consys)
{
	static const u8 stp[] = { 0x01, 0x04, 0x01, 0x00, 0x04 };
	static const u8 stp_ok[] = { 0x02, 0x04, 0x06, 0x00, 0x00, 0x04, 0x11 };
	static const u8 soc[] = { 0x01, 0x02, 0x05, 0x00, 0x11,
				  0x65, 0x67, 0x00, 0x00 };
	static const u8 soc_ok[] = { 0x02, 0x02, 0x01, 0x00, 0x00 };
	static const u8 radio[] = { 0x01, 0x02, 0x01, 0x00, 0x12 };
	static const u8 radio_ok[] = { 0x02, 0x02, 0x05, 0x00, 0x00 };
	static const u8 calib[] = { 0x01, 0x14, 0x01, 0x00, 0x01 };
	int ret;

	ret = consys_wmt(consys, "STP query", stp, stp_ok, WMT_TIMEOUT_MS);
	if (ret < 0)
		return ret;

	ret = consys_wmt(consys, "SoC id", soc, soc_ok, WMT_TIMEOUT_MS);
	if (ret < 0)
		return ret;

	ret = consys_wmt(consys, "radio id", radio, radio_ok, WMT_TIMEOUT_MS);
	if (ret < 0)
		return ret;
	if (ret >= 9)
		dev_info(consys->dev, "radio MT%04x, version 0x%04x\n",
			 get_unaligned_le16(consys->wmt_buf + 7),
			 get_unaligned_le16(consys->wmt_buf + 5));

	/* The answer has a variable length, the status is in its fifth byte */
	ret = consys_wmt(consys, "radio calibration", calib,
			 ((const u8[]){ 0x02, 0x14 }), WMT_CALIB_TIMEOUT_MS);
	if (ret < 0)
		return ret;
	if (ret < 6 || consys->wmt_buf[4]) {
		dev_err(consys->dev, "radio calibration failed\n");
		return -EIO;
	}

	return 0;
}

/* Copy data to the firmware memory, addr is how the processor sees it */
static int consys_copy_emi(struct mt6765_consys *consys, u32 addr,
			   const void *data, size_t len)
{
	u32 offset = addr - EMI_MCU_BASE;

	if (len > EMI_SIZE || offset > EMI_SIZE - len)
		return -EINVAL;

	memcpy(consys->emi + offset, data, len);
	return 0;
}

static int consys_load_ram(struct mt6765_consys *consys, const char *name)
{
	const struct consys_ram_hdr *hdr;
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, name, consys->dev);
	if (ret)
		return ret;

	hdr = (const void *)fw->data;
	if (fw->size <= sizeof(*hdr) || memcmp(hdr->platform, "ALPS", 4) ||
	    be16_to_cpu(hdr->hw_version) != FW_HW_VERSION)
		goto invalid;

	ret = consys_copy_emi(consys, le32_to_cpu(hdr->addr) & ~0xff,
			      fw->data + sizeof(*hdr),
			      fw->size - sizeof(*hdr));
	if (ret)
		goto invalid;

	release_firmware(fw);
	return 0;

invalid:
	dev_err(consys->dev, "invalid firmware %s\n", name);
	release_firmware(fw);
	return -EINVAL;
}

static int consys_map_emi(struct mt6765_consys *consys)
{
	u32 val;
	int ret;

	ret = regmap_update_bits(consys->infracfg, INFRA_EMI_MAPPING,
				 EMI_MAPPING_MASK,
				 consys->emi_phys / EMI_WINDOW);
	if (!ret)
		ret = regmap_update_bits(consys->infracfg,
					 INFRA_EMI_PERI_MAPPING, EMI_PERI_MASK,
					 FIELD_PREP(EMI_PERI_MASK, EMI_PERI_VAL));
	if (!ret)
		ret = regmap_read(consys->infracfg, INFRA_EMI_MAPPING, &val);
	if (ret)
		return ret;

	/* With a wrong window the processor would write to foreign memory */
	if ((val & EMI_MAPPING_MASK) != consys->emi_phys / EMI_WINDOW) {
		dev_err(consys->dev, "firmware memory window is locked\n");
		return -EIO;
	}

	return 0;
}

static int consys_start_mcu(struct mt6765_consys *consys)
{
	u32 val;
	int ret;

	ret = readl_poll_timeout(consys->top_misc + TOP_MISC_IP_VERSION, val,
				 val == IP_VERSION_MT6765, 20000, 200000);
	if (ret) {
		dev_err(consys->dev, "unknown version 0x%08x\n", val);
		return -ENODEV;
	}

	consys_rmw(consys->mcu + MCU_ROM_DELSEL, MCU_ROM_DELSEL_MASK,
		   MCU_ROM_DELSEL_VAL);
	consys_rmw(consys->misc_on + MISC_ON_COCLK_ACK, COCLK_ACK_EN, 0);
	consys_rmw(consys->mcu + MCU_EMI_CTRL, 0, MCU_EMI_CTRL_EN);

	ret = reset_control_deassert(consys->mcu_rst);
	if (ret)
		return ret;

	ret = readl_poll_timeout(consys->mcu + MCU_READY, val,
				 val == MCU_READY_VAL, 1000, 250000);
	if (ret) {
		dev_err(consys->dev, "processor did not start: 0x%08x\n", val);
		return ret;
	}
	msleep(20);

	return 0;
}

static int consys_enable_supplies(struct mt6765_consys *consys)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(consys_supplies); i++) {
		ret = regulator_enable(consys->supplies[i]);
		if (ret) {
			dev_err(consys->dev, "failed to enable %s: %d\n",
				consys_supplies[i], ret);
			while (i--)
				regulator_disable(consys->supplies[i]);
			return ret;
		}
	}

	return 0;
}

static void consys_disable_supplies(struct mt6765_consys *consys)
{
	int i = ARRAY_SIZE(consys_supplies);

	while (i--)
		regulator_disable(consys->supplies[i]);
}

static int consys_hw_on(struct mt6765_consys *consys)
{
	struct device *mcu_dev = &consys->mcu_pdev->dev;
	int i, ret;

	/* The processor must not run before its memory is ready */
	ret = reset_control_assert(consys->mcu_rst);
	if (ret)
		return ret;

	memset(consys->emi, 0, EMI_SIZE);
	for (i = 0; i < ARRAY_SIZE(consys_ram_files); i++) {
		ret = consys_load_ram(consys, consys_ram_files[i]);
		if (ret)
			return ret;
	}
	ret = consys_map_emi(consys);
	if (ret)
		return ret;

	ret = clk_prepare_enable(consys->btif_clk);
	if (ret)
		return ret;
	ret = consys_enable_supplies(consys);
	if (ret)
		goto err_clk;
	ret = regmap_update_bits(consys->pmic, MT6357_DCXO_CW00,
				 DCXO_XO_WCN_MASK, DCXO_XO_WCN_EN);
	if (ret)
		goto err_supplies;
	ret = pm_runtime_resume_and_get(mcu_dev);
	if (ret) {
		dev_err(consys->dev, "failed to power the domain: %d\n", ret);
		goto err_xo;
	}
	udelay(10);

	consys_btif_init(consys);
	enable_irq(consys->irq);
	ret = consys_start_mcu(consys);
	if (!ret)
		ret = consys_load_patch(consys);
	if (!ret)
		ret = consys_init_radio(consys);
	if (ret)
		goto err_domain;

	return 0;

err_domain:
	disable_irq(consys->irq);
	reset_control_assert(consys->mcu_rst);
	consys_rmw(consys->btif + BTIF_IER, BTIF_IER_RX | BTIF_IER_TX, 0);
	pm_runtime_put_sync(mcu_dev);
err_xo:
	regmap_update_bits(consys->pmic, MT6357_DCXO_CW00, DCXO_XO_WCN_MASK, 0);
err_supplies:
	consys_disable_supplies(consys);
err_clk:
	clk_disable_unprepare(consys->btif_clk);
	return ret;
}

static void consys_hw_off(struct mt6765_consys *consys)
{
	disable_irq(consys->irq);
	reset_control_assert(consys->mcu_rst);
	consys_rmw(consys->btif + BTIF_IER, BTIF_IER_RX | BTIF_IER_TX, 0);
	pm_runtime_put_sync(&consys->mcu_pdev->dev);
	regmap_update_bits(consys->pmic, MT6357_DCXO_CW00, DCXO_XO_WCN_MASK, 0);
	consys_disable_supplies(consys);
	clk_disable_unprepare(consys->btif_clk);
}

static int consys_get_power(struct mt6765_consys *consys)
{
	int ret;

	if (!consys->users) {
		ret = consys_hw_on(consys);
		if (ret)
			return ret;
	}
	consys->users++;

	return 0;
}

static void consys_put_power(struct mt6765_consys *consys)
{
	if (WARN_ON(!consys->users))
		return;
	if (!--consys->users)
		consys_hw_off(consys);
}

/**
 * mt6765_consys_power_on - start the CONSYS for one of its functions
 * @consys: handle from mt6765_consys_get()
 *
 * The first user powers the hardware, which takes about one second because
 * of the radio calibration.
 *
 * Return: 0 or a negative error code.
 */
int mt6765_consys_power_on(struct mt6765_consys *consys)
{
	guard(mutex)(&consys->lock);

	return consys_get_power(consys);
}
EXPORT_SYMBOL_GPL(mt6765_consys_power_on);

/**
 * mt6765_consys_power_off - undo one mt6765_consys_power_on()
 * @consys: handle from mt6765_consys_get()
 *
 * The caller must have stopped the DMA of its function before.
 */
void mt6765_consys_power_off(struct mt6765_consys *consys)
{
	guard(mutex)(&consys->lock);

	consys_put_power(consys);
}
EXPORT_SYMBOL_GPL(mt6765_consys_power_off);

static void consys_set_bt_recv(struct mt6765_consys *consys,
			       mt6765_consys_bt_recv_t recv, void *priv)
{
	disable_irq(consys->irq);
	consys->bt_recv = recv;
	consys->bt_priv = priv;
	enable_irq(consys->irq);
}

static int consys_bt_enable(struct mt6765_consys *consys, bool enable)
{
	static const u8 ok[] = { 0x02, 0x06, 0x01, 0x00, 0x00 };
	const u8 cmd[] = { 0x01, 0x06, 0x02, 0x00, STP_TYPE_BT, enable };
	int ret;

	ret = consys_wmt(consys, enable ? "Bluetooth on" : "Bluetooth off",
			 cmd, ok, WMT_BT_TIMEOUT_MS);

	return min(ret, 0);
}

/**
 * mt6765_consys_bt_open - power on and start the Bluetooth function
 * @consys: driver data of the CONSYS, the parent of the Bluetooth device
 * @recv: called with the received data, from a threaded interrupt handler
 * @priv: first argument of @recv
 *
 * Return: 0 or a negative error code.
 */
int mt6765_consys_bt_open(struct mt6765_consys *consys,
			  mt6765_consys_bt_recv_t recv, void *priv)
{
	int ret;

	guard(mutex)(&consys->lock);

	if (consys->bt_recv)
		return -EBUSY;

	ret = consys_get_power(consys);
	if (ret)
		return ret;

	consys_set_bt_recv(consys, recv, priv);
	ret = consys_bt_enable(consys, true);
	if (ret) {
		consys_set_bt_recv(consys, NULL, NULL);
		consys_put_power(consys);
	}

	return ret;
}
EXPORT_SYMBOL_GPL(mt6765_consys_bt_open);

/**
 * mt6765_consys_bt_close - undo mt6765_consys_bt_open()
 * @consys: driver data of the CONSYS
 *
 * There must be no mt6765_consys_bt_send() running. The receive function is
 * not called any more after this returns.
 */
void mt6765_consys_bt_close(struct mt6765_consys *consys)
{
	guard(mutex)(&consys->lock);

	if (WARN_ON(!consys->bt_recv))
		return;

	consys_bt_enable(consys, false);
	consys_set_bt_recv(consys, NULL, NULL);
	consys_put_power(consys);
}
EXPORT_SYMBOL_GPL(mt6765_consys_bt_close);

/**
 * mt6765_consys_bt_send - send data to the Bluetooth function
 * @consys: driver data of the CONSYS
 * @data: one HCI packet, with its type in the first byte
 * @len: number of bytes
 *
 * May sleep. Only one call at a time, between open and close: nothing else
 * uses the BTIF while the Bluetooth function is on.
 *
 * Return: 0 or a negative error code.
 */
int mt6765_consys_bt_send(struct mt6765_consys *consys, const u8 *data,
			  size_t len)
{
	if (!len || len > STP_MAX_PAYLOAD)
		return -EINVAL;

	return consys_stp_send(consys, STP_TYPE_BT, data, len);
}
EXPORT_SYMBOL_GPL(mt6765_consys_bt_send);

/**
 * mt6765_consys_load_emi - load a part of a firmware to the shared memory
 * @consys: handle from mt6765_consys_get(), powered on by the caller
 * @addr: destination, in the address space of the CONSYS processor
 * @data: data to copy
 * @len: number of bytes
 *
 * Return: 0 or -EINVAL if the destination is not in the firmware memory.
 */
int mt6765_consys_load_emi(struct mt6765_consys *consys, u32 addr,
			   const void *data, size_t len)
{
	int ret;

	guard(mutex)(&consys->lock);

	if (WARN_ON(!consys->users))
		return -EINVAL;

	ret = consys_copy_emi(consys, addr, data, len);
	/* The caller tells the processor next that the data is there */
	wmb();

	return ret;
}
EXPORT_SYMBOL_GPL(mt6765_consys_load_emi);

/**
 * mt6765_consys_get - look up the CONSYS for the driver of a function
 * @consumer: device of the function, unbound before the CONSYS goes away
 * @np: device tree node of the CONSYS
 *
 * Return: the handle or an error pointer, -EPROBE_DEFER if it is not ready.
 */
struct mt6765_consys *mt6765_consys_get(struct device *consumer,
					struct device_node *np)
{
	struct mt6765_consys *consys;
	struct platform_device *pdev;
	struct device_link *link;

	pdev = of_find_device_by_node(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	link = device_link_add(consumer, &pdev->dev,
			       DL_FLAG_AUTOREMOVE_CONSUMER);
	consys = platform_get_drvdata(pdev);
	put_device(&pdev->dev);
	if (!consys)
		return ERR_PTR(-EPROBE_DEFER);
	if (!link)
		return ERR_PTR(-EINVAL);

	return consys;
}
EXPORT_SYMBOL_GPL(mt6765_consys_get);

static void consys_put_pdev(void *data)
{
	put_device(data);
}

/* The registers of the PMIC belong to the regmap of its bus */
static int consys_get_pmic(struct mt6765_consys *consys)
{
	struct platform_device *pdev;
	struct device_node *np;
	int ret;

	np = of_parse_phandle(consys->dev->of_node, "mediatek,pwrap", 0);
	if (!np)
		return -EINVAL;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;

	ret = devm_add_action_or_reset(consys->dev, consys_put_pdev, &pdev->dev);
	if (ret)
		return ret;

	consys->pmic = dev_get_regmap(&pdev->dev, NULL);
	return consys->pmic ? 0 : -EPROBE_DEFER;
}

static void consys_remove_mcu(void *data)
{
	struct mt6765_consys *consys = data;
	struct device *mcu_dev = &consys->mcu_pdev->dev;

	pm_runtime_disable(mcu_dev);
	pm_genpd_remove_device(mcu_dev);
	platform_device_unregister(consys->mcu_pdev);
}

/*
 * The driver core powers the domain of a device on before its probe, but the
 * processor would start then without its firmware. That is why the domain
 * belongs to a child node, and is attached here without powering it on.
 */
static int consys_add_mcu(struct mt6765_consys *consys)
{
	struct platform_device_info info = {
		.parent = consys->dev,
		.name = "mt6765-consys-mcu",
		.id = PLATFORM_DEVID_NONE,
	};
	struct of_phandle_args args;
	struct device_node *np;
	int ret;

	np = of_get_child_by_name(consys->dev->of_node, "processor");
	if (!np)
		return -EINVAL;

	ret = of_parse_phandle_with_args(np, "power-domains",
					 "#power-domain-cells", 0, &args);
	if (ret)
		goto out;

	info.fwnode = of_fwnode_handle(np);
	consys->mcu_pdev = platform_device_register_full(&info);
	if (IS_ERR(consys->mcu_pdev)) {
		ret = PTR_ERR(consys->mcu_pdev);
		goto out_args;
	}

	ret = of_genpd_add_device(&args, &consys->mcu_pdev->dev);
	if (ret) {
		platform_device_unregister(consys->mcu_pdev);
		/* The provider of the domain is not there yet */
		if (ret == -ENOENT)
			ret = -EPROBE_DEFER;
		goto out_args;
	}
	pm_runtime_enable(&consys->mcu_pdev->dev);
	ret = devm_add_action_or_reset(consys->dev, consys_remove_mcu, consys);

out_args:
	of_node_put(args.np);
out:
	of_node_put(np);
	return ret;
}

static int consys_get_emi(struct mt6765_consys *consys)
{
	struct resource res;
	int ret;

	ret = of_reserved_mem_region_to_resource(consys->dev->of_node, 0, &res);
	if (ret)
		return ret;
	if (!IS_ALIGNED(res.start, EMI_WINDOW) ||
	    resource_size(&res) < EMI_SIZE)
		return -EINVAL;

	consys->emi_phys = res.start;
	consys->emi = devm_memremap(consys->dev, res.start, EMI_SIZE,
				    MEMREMAP_WC);
	return PTR_ERR_OR_ZERO(consys->emi);
}

static int mt6765_consys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6765_consys *consys;
	int i, ret;

	consys = devm_kzalloc(dev, sizeof(*consys), GFP_KERNEL);
	if (!consys)
		return -ENOMEM;
	consys->dev = dev;
	ret = devm_mutex_init(dev, &consys->lock);
	if (ret)
		return ret;

	init_completion(&consys->wmt_done);

	consys->mcu = devm_platform_ioremap_resource_byname(pdev, "mcu");
	if (IS_ERR(consys->mcu))
		return PTR_ERR(consys->mcu);
	consys->top_misc = devm_platform_ioremap_resource_byname(pdev,
								 "top-misc");
	if (IS_ERR(consys->top_misc))
		return PTR_ERR(consys->top_misc);
	consys->misc_on = devm_platform_ioremap_resource_byname(pdev, "misc-on");
	if (IS_ERR(consys->misc_on))
		return PTR_ERR(consys->misc_on);
	consys->btif = devm_platform_ioremap_resource_byname(pdev, "btif");
	if (IS_ERR(consys->btif))
		return PTR_ERR(consys->btif);

	consys->btif_clk = devm_clk_get(dev, "btif");
	if (IS_ERR(consys->btif_clk))
		return dev_err_probe(dev, PTR_ERR(consys->btif_clk),
				     "failed to get the clock\n");

	consys->mcu_rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(consys->mcu_rst))
		return dev_err_probe(dev, PTR_ERR(consys->mcu_rst),
				     "failed to get the reset\n");

	for (i = 0; i < ARRAY_SIZE(consys_supplies); i++) {
		consys->supplies[i] = devm_regulator_get(dev,
							 consys_supplies[i]);
		if (IS_ERR(consys->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(consys->supplies[i]),
					     "failed to get %s\n",
					     consys_supplies[i]);
	}

	consys->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
							   "mediatek,infracfg");
	if (IS_ERR(consys->infracfg))
		return dev_err_probe(dev, PTR_ERR(consys->infracfg),
				     "failed to get infracfg\n");

	ret = consys_get_pmic(consys);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the PMIC\n");

	ret = consys_get_emi(consys);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to map the firmware memory\n");

	ret = consys_add_mcu(consys);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to attach the power domain\n");

	consys->irq = platform_get_irq(pdev, 0);
	if (consys->irq < 0)
		return consys->irq;
	ret = devm_request_threaded_irq(dev, consys->irq, NULL, consys_btif_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), consys);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to request the interrupt\n");

	platform_set_drvdata(pdev, consys);

	/* The Bluetooth function only exists behind the BTIF */
	return devm_of_platform_populate(dev);
}

/* The state of the subsystem does not survive without its power domain */
static int mt6765_consys_suspend(struct device *dev)
{
	struct mt6765_consys *consys = dev_get_drvdata(dev);

	return consys->users ? -EBUSY : 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6765_consys_pm_ops,
				mt6765_consys_suspend, NULL);

static const struct of_device_id mt6765_consys_of_match[] = {
	{ .compatible = "mediatek,mt6765-consys" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6765_consys_of_match);

static struct platform_driver mt6765_consys_driver = {
	.probe = mt6765_consys_probe,
	.driver = {
		.name = "mt6765-consys",
		.of_match_table = mt6765_consys_of_match,
		.pm = pm_sleep_ptr(&mt6765_consys_pm_ops),
	},
};
module_platform_driver(mt6765_consys_driver);

MODULE_FIRMWARE(FW_PATCH);
MODULE_FIRMWARE(FW_RAM_BT);
MODULE_FIRMWARE(FW_RAM_MCU);
MODULE_FIRMWARE(FW_RAM_WIFI);
MODULE_DESCRIPTION("MediaTek MT6765 connectivity subsystem driver");
MODULE_LICENSE("GPL");
