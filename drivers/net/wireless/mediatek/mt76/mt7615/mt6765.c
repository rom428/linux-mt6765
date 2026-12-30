// SPDX-License-Identifier: BSD-3-Clause-Clear
/*
 * Wi-Fi of the MediaTek MT6765 SoC
 *
 * It is a function of the connectivity subsystem (CONSYS), whose driver powers
 * it and loads the ROM patch. The rest is close to the MT7663.
 */

#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mt6765-consys.h>
#include <linux/unaligned.h>
#include "mt7615.h"
#include "mcu.h"

#define MT6765_FIRMWARE_N9	"mediatek/mt6765/WIFI_RAM_CODE_soc1_0_1_1.bin"

/* The region belongs to the memory shared with the CONSYS */
#define FW_FEATURE_SHARED_MEM	BIT(7)

#define FW_STATE_DOWNLOAD	1

int mt6765_wmac_power_on(struct mt7615_dev *dev)
{
	struct device *pdev = dev->mt76.dev;
	struct device_node *np;

	np = of_parse_phandle(pdev->of_node, "mediatek,consys", 0);
	if (!np)
		return dev_err_probe(pdev, -EINVAL, "no mediatek,consys\n");

	dev->consys = mt6765_consys_get(pdev, np);
	of_node_put(np);
	if (IS_ERR(dev->consys))
		return dev_err_probe(pdev, PTR_ERR(dev->consys),
				     "failed to get the CONSYS\n");

	return mt6765_consys_power_on(dev->consys);
}

/* The interrupt must be gone, any register access hangs after this */
void mt6765_wmac_power_off(struct mt7615_dev *dev)
{
	tasklet_kill(&dev->mt76.irq_tasklet);
	mt6765_consys_power_off(dev->consys);
}

static int mt6765_load_region(struct mt7615_dev *dev,
			      const struct mt76_connac2_fw_region *region,
			      const void *data)
{
	u32 addr = le32_to_cpu(region->addr);
	u32 len = le32_to_cpu(region->len);
	u32 mode;
	int ret;

	if (region->feature_set & FW_FEATURE_NON_DL)
		return 0;

	if (region->feature_set & FW_FEATURE_SHARED_MEM)
		return mt6765_consys_load_emi(dev->consys, addr, data, len);

	mode = mt76_connac_mcu_gen_dl_mode(&dev->mt76, region->feature_set,
					   false);
	ret = mt76_connac_mcu_init_download(&dev->mt76, addr, len, mode);
	if (ret)
		return ret;

	return mt76_mcu_send_firmware(&dev->mt76, MCU_CMD(FW_SCATTER),
				      data, len);
}

static int mt6765_load_ram(struct mt7615_dev *dev)
{
	const struct mt76_connac2_fw_trailer *hdr;
	const struct mt76_connac2_fw_region *region;
	u32 override = 0, option = 0;
	const struct firmware *fw;
	size_t left, offset = 0;
	int i, ret;

	ret = request_firmware(&fw, MT6765_FIRMWARE_N9, dev->mt76.dev);
	if (ret)
		return ret;

	if (fw->size < sizeof(*hdr))
		goto invalid;
	left = fw->size - sizeof(*hdr);
	hdr = (const void *)(fw->data + left);
	if (left < hdr->n_region * sizeof(*region))
		goto invalid;
	left -= hdr->n_region * sizeof(*region);
	region = (const void *)(fw->data + left);

	dev_info(dev->mt76.dev, "Firmware Version: %.10s, Build Time: %.15s\n",
		 hdr->fw_ver, hdr->build_date);

	for (i = 0; i < hdr->n_region; i++) {
		u32 len = le32_to_cpu(region[i].len);

		if (len > left)
			goto invalid;

		ret = mt6765_load_region(dev, &region[i], fw->data + offset);
		if (ret) {
			dev_err(dev->mt76.dev,
				"Failed to load firmware region %d\n", i);
			goto out;
		}

		if (region[i].feature_set & FW_FEATURE_OVERRIDE_ADDR) {
			override = le32_to_cpu(region[i].addr);
			option = FW_START_OVERRIDE;
		}
		offset += len;
		left -= len;
	}

	ret = mt76_connac_mcu_start_firmware(&dev->mt76, override, option);
	if (ret) {
		dev_err(dev->mt76.dev, "Failed to start the firmware\n");
		goto out;
	}

	snprintf(dev->mt76.hw->wiphy->fw_version,
		 sizeof(dev->mt76.hw->wiphy->fw_version),
		 "%.10s-%.15s", hdr->fw_ver, hdr->build_date);
out:
	release_firmware(fw);
	return ret;

invalid:
	dev_err(dev->mt76.dev, "Invalid firmware\n");
	ret = -EINVAL;
	goto out;
}

static int mt6765_load_firmware(struct mt7615_dev *dev)
{
	u32 val;
	int ret;

	val = mt76_get_field(dev, MT_CONN_ON_MISC, MT6765_TOP_MISC2_FW_RDY);
	if (val != FW_STATE_DOWNLOAD) {
		dev_err(dev->mt76.dev,
			"Firmware is not ready for download (%u)\n", val);
		return -EIO;
	}

	mt76_set(dev, MT_WPDMA_GLO_CFG, MT_WPDMA_GLO_CFG_BYPASS_TX_SCH);
	ret = mt6765_load_ram(dev);
	if (!ret && !mt76_poll_msec(dev, MT_CONN_ON_MISC,
				    MT6765_TOP_MISC2_FW_RDY,
				    MT6765_TOP_MISC2_FW_RDY, 5000)) {
		dev_err(dev->mt76.dev, "Timeout for initializing firmware\n");
		ret = -EIO;
	}
	mt76_clear(dev, MT_WPDMA_GLO_CFG, MT_WPDMA_GLO_CFG_BYPASS_TX_SCH);

	return ret;
}

static void mt6765_parse_phy_cap(struct mt7615_dev *dev, const u8 *data)
{
	const struct {
		u8 ht;
		u8 vht;
		u8 has_5ghz;
		u8 max_bw;
		u8 nss;
	} *cap = (const void *)data;

	/* The path field, which newer chips use for the bands, is empty */
	dev->mphy.cap.has_2ghz = true;
	dev->mphy.cap.has_5ghz = cap->has_5ghz;
	dev->mphy.antenna_mask = BIT(cap->nss) - 1;
	dev->mphy.chainmask = dev->mphy.antenna_mask;
	dev->chainmask = dev->mphy.chainmask;

	dev_info(dev->mt76.dev, "HT %u, VHT %u, 5 GHz %u, %u stream(s)\n",
		 cap->ht, cap->vht, cap->has_5ghz, cap->nss);
}

static int mt6765_get_nic_capability(struct mt7615_dev *dev)
{
	struct sk_buff *skb;
	int i, n, ret;

	ret = mt76_mcu_send_and_get_msg(&dev->mt76, MCU_CE_QUERY(GET_NIC_CAPAB),
					NULL, 0, true, &skb);
	if (ret)
		return ret;

	/* number of elements and two reserved bytes */
	if (!skb_pull(skb, sizeof(struct mt7615_mcu_rxd)) || skb->len < 4) {
		ret = -EINVAL;
		goto out;
	}
	n = get_unaligned_le16(skb->data);
	skb_pull(skb, 4);

	for (i = 0; i < n; i++) {
		u32 type, len;

		if (skb->len < 8)
			break;
		type = get_unaligned_le32(skb->data);
		len = get_unaligned_le32(skb->data + 4);
		skb_pull(skb, 8);
		if (skb->len < len)
			break;

		switch (type) {
		case MT_NIC_CAP_MAC_ADDR:
			/* All zeros, unless the board has it in the efuse */
			if (len >= ETH_ALEN)
				ether_addr_copy(dev->mphy.macaddr, skb->data);
			break;
		case MT_NIC_CAP_PHY:
			if (len >= 5)
				mt6765_parse_phy_cap(dev, skb->data);
			break;
		}
		skb_pull(skb, len);
	}
	if (!n || i < n) {
		dev_err(dev->mt76.dev, "Truncated capabilities\n");
		ret = -EINVAL;
	}
out:
	dev_kfree_skb(skb);
	return ret;
}

/* Undo mt7615_dma_init() and what came after it */
static void mt6765_wmac_stop(struct mt7615_dev *dev)
{
	struct mt76_dev *mdev = &dev->mt76;
	int i;

	if (test_bit(MT76_STATE_MCU_RUNNING, &dev->mphy.state)) {
		static const u8 req[4] = { 1 };

		/* This firmware expects it as a set command */
		mt76_mcu_send_msg(mdev, MCU_CMD(NIC_POWER_CTRL) |
				  __MCU_CMD_FIELD_CE, req, sizeof(req), false);
		if (!mt76_poll_msec(dev, MT_CONN_ON_MISC,
				    MT6765_TOP_MISC2_FW_RDY,
				    FIELD_PREP(MT6765_TOP_MISC2_FW_RDY,
					       FW_STATE_DOWNLOAD), 1000))
			dev_warn(mdev->dev, "Firmware did not stop\n");
		clear_bit(MT76_STATE_MCU_RUNNING, &dev->mphy.state);
	}

	/* From here on nothing enables the interrupts again */
	clear_bit(MT76_STATE_INITIALIZED, &dev->mphy.state);
	mt76_for_each_q_rx(mdev, i)
		napi_disable(&mdev->napi[i]);
	mt76_set_irq_mask(mdev, MT_INT_MASK_CSR, ~0, 0);

	mt7615_dma_cleanup(dev);
	skb_queue_purge(&mdev->mcu.res_q);

	mt76_wr(dev, MT_CONN_HIF_ON_LPCTL, MT_CFG_LPCR_HOST_FW_OWN);
	if (!mt76_poll_msec(dev, MT_CONN_HIF_ON_LPCTL, MT_CFG_LPCR_HOST_FW_OWN,
			    MT_CFG_LPCR_HOST_FW_OWN, 500))
		dev_warn(mdev->dev, "Timeout for firmware own\n");
}

/*
 * TODO: register with mac80211. For now this only starts the firmware and
 * reads what it supports.
 */
int mt6765_wmac_register(struct mt7615_dev *dev)
{
	int ret;

	mt7615_init_device(dev);
	dev->load_firmware = mt6765_load_firmware;
	dev_set_drvdata(dev->mt76.dev, &dev->mt76);

	mt76_wr(dev, MT_INT_SOURCE_CSR, ~0);
	ret = mt7615_dma_init(dev);
	if (ret)
		return ret;
	set_bit(MT76_STATE_INITIALIZED, &dev->mphy.state);

	ret = mt7615_mcu_init(dev);
	if (!ret)
		ret = mt6765_get_nic_capability(dev);
	if (ret)
		mt6765_wmac_stop(dev);

	return ret;
}

static int mt6765_wmac_probe(struct platform_device *pdev)
{
	void __iomem *mem_base;
	struct resource *res;
	int irq, ret;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	/* Not exclusive, the CONSYS driver uses some registers in between */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	mem_base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!mem_base)
		return -ENOMEM;

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	return mt7615_mmio_probe(&pdev->dev, mem_base, irq, mt6765_reg_map);
}

static void mt6765_wmac_remove(struct platform_device *pdev)
{
	struct mt76_dev *mdev = platform_get_drvdata(pdev);
	struct mt7615_dev *dev = container_of(mdev, struct mt7615_dev, mt76);

	mt6765_wmac_stop(dev);
	devm_free_irq(&pdev->dev, platform_get_irq(pdev, 0), dev);
	mt6765_wmac_power_off(dev);
	mt76_free_device(mdev);
}

static const struct of_device_id mt6765_wmac_of_match[] = {
	{ .compatible = "mediatek,mt6765-wmac" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6765_wmac_of_match);

struct platform_driver mt6765_wmac_driver = {
	.driver = {
		.name = "mt6765-wmac",
		.of_match_table = mt6765_wmac_of_match,
	},
	.probe = mt6765_wmac_probe,
	.remove = mt6765_wmac_remove,
};

MODULE_FIRMWARE(MT6765_FIRMWARE_N9);
