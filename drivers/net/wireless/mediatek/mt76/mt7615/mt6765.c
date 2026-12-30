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

/* The firmware keeps the hardware entries 0 and 1 for the BIP keys */
#define MT6765_BMC_WLAN_IDX	2

/* Bits of the receive filter, which are the ones of NDIS */
#define MT6765_RX_FILTER_DIRECTED	BIT(0)
#define MT6765_RX_FILTER_MULTICAST	BIT(1)
#define MT6765_RX_FILTER_BROADCAST	BIT(3)

/* Subbands of the regulatory domain, whose numbers the firmware knows */
static const struct {
	u8 reg_class;
	enum nl80211_band band;
	u8 span; /* Between two channels */
	u8 first;
	u8 last;
} mt6765_subbands[] = {
	{ 81, NL80211_BAND_2GHZ, 1, 1, 13 },
	{ 82, NL80211_BAND_2GHZ, 1, 14, 14 },
	{ 115, NL80211_BAND_5GHZ, 4, 36, 48 },
	{ 118, NL80211_BAND_5GHZ, 4, 52, 64 },
	{ 121, NL80211_BAND_5GHZ, 4, 100, 144 },
	{ 125, NL80211_BAND_5GHZ, 4, 149, 177 },
};

/*
 * The firmware does not take the list of channels that
 * mt76_connac_mcu_set_channel_domain() sends: it asserts when the size of the
 * command is not the one of this structure.
 */
static int mt6765_mcu_send_channels(struct mt7615_dev *dev, bool passive)
{
	struct {
		__le16 country;
		__le16 passive;
		struct {
			u8 reg_class;
			u8 band; /* 0: none, 1: 2.4 GHz, 2: 5 GHz */
			u8 span;
			u8 first;
			u8 num;
			u8 rsv[3];
		} __packed subband[ARRAY_SIZE(mt6765_subbands)];
		u8 bw_2g; /* 0: 20 and 40 MHz */
		u8 bw_5g;
		u8 rsv[2];
	} __packed req = {
		.country = cpu_to_le16(dev->mt76.alpha2[0] << 8 |
				       dev->mt76.alpha2[1]),
		.passive = cpu_to_le16(passive),
	};
	struct ieee80211_supported_band *sband;
	int i, j;

	BUILD_BUG_ON(sizeof(req) != 56);

	for (i = 0; i < ARRAY_SIZE(mt6765_subbands); i++) {
		u8 first = 0, last = 0;

		req.subband[i].reg_class = mt6765_subbands[i].reg_class;

		sband = mt76_hw(dev)->wiphy->bands[mt6765_subbands[i].band];
		if (!sband)
			continue;

		for (j = 0; j < sband->n_channels; j++) {
			struct ieee80211_channel *chan = &sband->channels[j];

			if (chan->hw_value < mt6765_subbands[i].first ||
			    chan->hw_value > mt6765_subbands[i].last ||
			    (chan->flags & IEEE80211_CHAN_DISABLED))
				continue;

			if (passive && !(chan->flags & (IEEE80211_CHAN_NO_IR |
							IEEE80211_CHAN_RADAR)))
				continue;

			if (!first)
				first = chan->hw_value;
			last = chan->hw_value;
		}

		if (!first)
			continue;

		req.subband[i].band =
			mt6765_subbands[i].band == NL80211_BAND_2GHZ ? 1 : 2;
		req.subband[i].span = mt6765_subbands[i].span;
		req.subband[i].first = first;
		req.subband[i].num =
			(last - first) / mt6765_subbands[i].span + 1;
	}

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_CHAN_DOMAIN),
				 &req, sizeof(req), false);
}

static int mt6765_mcu_set_channel_domain(struct mt7615_dev *dev)
{
	int ret;

	/* Set where it must not send anything before what it can use */
	ret = mt6765_mcu_send_channels(dev, true);
	if (ret)
		return ret;

	return mt6765_mcu_send_channels(dev, false);
}

static int mt6765_mcu_set_rx_filter(struct mt7615_dev *dev, u32 filter)
{
	struct {
		__le32 filter;
		u8 rsv[64];
	} __packed req = {
		.filter = cpu_to_le32(filter),
	};

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_RX_FILTER),
				 &req, sizeof(req), false);
}

static int mt6765_mcu_bss_activate(struct mt7615_dev *dev,
				   struct ieee80211_vif *vif, bool enable)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct {
		u8 bss_idx;
		u8 active;
		u8 network_type; /* 0: station */
		u8 omac_idx;
		u8 omac_addr[ETH_ALEN];
		u8 bmc_wlan_idx;
		u8 rsv;
	} __packed req = {
		.bss_idx = mvif->mt76.idx,
		.active = enable,
		.omac_idx = mvif->mt76.omac_idx,
		.bmc_wlan_idx = MT6765_BMC_WLAN_IDX,
	};

	if (enable)
		ether_addr_copy(req.omac_addr, vif->addr);

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(BSS_ACTIVATE),
				 &req, sizeof(req), false);
}

static void mt6765_tx(struct ieee80211_hw *hw,
		      struct ieee80211_tx_control *control,
		      struct sk_buff *skb)
{
	/* The firmware sends the probe requests, nothing else is supported */
	ieee80211_free_txskb(hw, skb);
}

static int mt6765_start(struct ieee80211_hw *hw)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	int ret;

	ret = mt6765_mcu_set_channel_domain(dev);
	if (ret)
		return ret;

	ret = mt6765_mcu_set_rx_filter(dev, MT6765_RX_FILTER_DIRECTED |
					    MT6765_RX_FILTER_MULTICAST |
					    MT6765_RX_FILTER_BROADCAST);
	if (ret)
		return ret;

	set_bit(MT76_STATE_RUNNING, &dev->mphy.state);

	return 0;
}

static void mt6765_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	int i;

	/* No scan event is queued once the running handlers finish */
	clear_bit(MT76_STATE_RUNNING, &dev->mphy.state);
	mt76_for_each_q_rx(&dev->mt76, i)
		napi_synchronize(&dev->mt76.napi[i]);
	cancel_delayed_work_sync(&dev->phy.scan_work);

	spin_lock_bh(&dev->mt76.lock);
	__skb_queue_purge(&dev->phy.scan_event_list);
	spin_unlock_bh(&dev->mt76.lock);
}

static int mt6765_add_interface(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	int ret;

	if (vif->type != NL80211_IFTYPE_STATION)
		return -EOPNOTSUPP;

	if (dev->mt76.vif_mask)
		return -ENOSPC;

	mvif->mt76.idx = 0;
	mvif->mt76.omac_idx = HW_BSSID_1;
	mvif->mt76.band_idx = 0;

	ret = mt6765_mcu_bss_activate(dev, vif, true);
	if (ret)
		return ret;

	dev->mt76.vif_mask |= BIT_ULL(mvif->mt76.idx);

	return 0;
}

static void mt6765_remove_interface(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_dev *dev = mt7615_hw_dev(hw);

	mt6765_mcu_bss_activate(dev, vif, false);
	dev->mt76.vif_mask &= ~BIT_ULL(mvif->mt76.idx);
}

static int mt6765_config(struct ieee80211_hw *hw, int radio_idx, u32 changed)
{
	/* The firmware sets the channels of a scan by itself */
	return 0;
}

static void mt6765_configure_filter(struct ieee80211_hw *hw,
				    unsigned int changed_flags,
				    unsigned int *total_flags, u64 multicast)
{
	*total_flags = 0;
}

static int mt6765_sta_state(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			    struct ieee80211_sta *sta,
			    enum ieee80211_sta_state old_state,
			    enum ieee80211_sta_state new_state)
{
	/* TODO: this is what makes any attempt to connect fail */
	return new_state > old_state ? -EOPNOTSUPP : 0;
}

static int mt6765_hw_scan(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_scan_request *req)
{
	return mt76_connac_mcu_hw_scan(hw->priv, vif, req);
}

static void mt6765_cancel_hw_scan(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif)
{
	mt76_connac_mcu_cancel_hw_scan(hw->priv, vif);
}

/*
 * The operations of the MT7615 also set up the MAC through registers and
 * commands that were not checked on this SoC, so it does not use them.
 */
const struct ieee80211_ops mt6765_ops = {
	.add_chanctx = ieee80211_emulate_add_chanctx,
	.remove_chanctx = ieee80211_emulate_remove_chanctx,
	.change_chanctx = ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx = ieee80211_emulate_switch_vif_chanctx,
	.tx = mt6765_tx,
	.wake_tx_queue = ieee80211_handle_wake_tx_queue,
	.start = mt6765_start,
	.stop = mt6765_stop,
	.add_interface = mt6765_add_interface,
	.remove_interface = mt6765_remove_interface,
	.config = mt6765_config,
	.configure_filter = mt6765_configure_filter,
	.sta_state = mt6765_sta_state,
	.hw_scan = mt6765_hw_scan,
	.cancel_hw_scan = mt6765_cancel_hw_scan,
};

static void mt6765_regd_notifier(struct wiphy *wiphy,
				 struct regulatory_request *request)
{
	struct ieee80211_hw *hw = wiphy_to_ieee80211_hw(wiphy);
	struct mt7615_dev *dev = mt7615_hw_dev(hw);

	memcpy(dev->mt76.alpha2, request->alpha2, sizeof(dev->mt76.alpha2));
	dev->mt76.region = request->dfs_region;

	if (mt6765_mcu_set_channel_domain(dev))
		dev_err(dev->mt76.dev, "Failed to set the channels\n");
}

/* Undo what mt7615_init_device() offers and does not work here */
static void mt6765_init_wiphy(struct mt7615_dev *dev)
{
	struct ieee80211_hw *hw = mt76_hw(dev);
	struct wiphy *wiphy = hw->wiphy;

	wiphy->reg_notifier = mt6765_regd_notifier;
	wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	wiphy->iface_combinations = NULL;
	wiphy->n_iface_combinations = 0;

	wiphy->max_sched_scan_plan_interval = 0;
	wiphy->max_sched_scan_ie_len = 0;
	wiphy->max_sched_scan_ssids = 0;
	wiphy->max_match_sets = 0;
	wiphy->max_sched_scan_reqs = 0;

	/* 80 MHz at most and no LDPC */
	dev->mphy.sband_2g.sband.ht_cap.cap &= ~IEEE80211_HT_CAP_LDPC_CODING;
	dev->mphy.sband_5g.sband.ht_cap.cap &= ~IEEE80211_HT_CAP_LDPC_CODING;
	dev->mphy.sband_5g.sband.vht_cap.cap &=
		~(IEEE80211_VHT_CAP_SHORT_GI_160 |
		  IEEE80211_VHT_CAP_SUPP_CHAN_WIDTH_160_80PLUS80MHZ);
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

/* TODO: connections. For now this can only scan for networks. */
int mt6765_wmac_register(struct mt7615_dev *dev)
{
	int ret;

	mt7615_init_device(dev);
	mt6765_init_wiphy(dev);
	dev->load_firmware = mt6765_load_firmware;
	/* The firmware scans by itself, like this version of the others */
	dev->fw_ver = MT7615_FIRMWARE_V3;

	mt76_wr(dev, MT_INT_SOURCE_CSR, ~0);
	ret = mt7615_dma_init(dev);
	if (ret)
		return ret;
	set_bit(MT76_STATE_INITIALIZED, &dev->mphy.state);

	ret = mt7615_mcu_init(dev);
	if (!ret)
		ret = mt6765_get_nic_capability(dev);
	if (ret)
		goto err_stop;

	/* TODO: read the address and the calibration from the NVRAM */
	ret = mt76_eeprom_override(&dev->mphy);
	if (ret)
		goto err_stop;

	ret = mt76_register_device(&dev->mt76, true, mt76_rates,
				   ARRAY_SIZE(mt76_rates));
	if (ret)
		goto err_stop;

	return 0;

err_stop:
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

	mt76_unregister_device(mdev);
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
