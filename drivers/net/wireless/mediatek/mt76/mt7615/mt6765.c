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
#include "mac.h"
#include "mcu.h"

#define MT6765_FIRMWARE_N9	"mediatek/mt6765/WIFI_RAM_CODE_soc1_0_1_1.bin"

/* The region belongs to the memory shared with the CONSYS */
#define FW_FEATURE_SHARED_MEM	BIT(7)

#define FW_STATE_DOWNLOAD	1

/*
 * The calibration of each unit, optional. It is the file APCFG/APRDEB/WIFI of
 * the nvdata partition, which has to be copied from there.
 */
#define MT6765_NVRAM		"mediatek/mt6765/wifi_nvram.bin"
#define MT6765_NVRAM_SIZE	2048
#define MT6765_NVRAM_MAC	4
#define MT6765_NVRAM_HAS_5GHZ	197
#define MT6765_NVRAM_USE_5GHZ	240
/* Elements with a type, a length and the data. The first enables the rest. */
#define MT6765_NVRAM_ELEMENTS	256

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

/* It works without the NVRAM, but not with the right transmission power */
static int mt6765_load_nvram(struct mt7615_dev *dev)
{
	struct device *pdev = dev->mt76.dev;
	const struct firmware *fw;
	const u8 *data;
	int ret;

	ret = firmware_request_nowarn(&fw, MT6765_NVRAM, pdev);
	if (ret) {
		dev_warn(pdev, "No calibration, %s is missing (%d)\n",
			 MT6765_NVRAM, ret);
		return 0;
	}

	data = fw->data;
	if (fw->size < MT6765_NVRAM_SIZE || data[MT6765_NVRAM_ELEMENTS] ||
	    data[MT6765_NVRAM_ELEMENTS + 2] != 1) {
		dev_warn(pdev, "Ignoring the calibration, %s is not valid\n",
			 MT6765_NVRAM);
		goto out;
	}

	ret = mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_NVRAM_SETTINGS),
				data, MT6765_NVRAM_SIZE, false);
	if (ret)
		goto out;

	if (is_valid_ether_addr(data + MT6765_NVRAM_MAC))
		ether_addr_copy(dev->mphy.macaddr, data + MT6765_NVRAM_MAC);

	/* The chip always has it, but the board may not have the antenna */
	if (!data[MT6765_NVRAM_HAS_5GHZ] || !data[MT6765_NVRAM_USE_5GHZ])
		dev->mphy.cap.has_5ghz = false;

	dev_info(pdev, "Calibration loaded, 5 GHz %u\n",
		 dev->mphy.cap.has_5ghz);
out:
	release_firmware(fw);
	return ret;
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

/*
 * Entries of the hardware table. The firmware keeps the first two for the BIP
 * keys and the last one is reserved.
 */
#define MT6765_BMC_WLAN_IDX	2
#define MT6765_GROUP_WLAN_IDX	3
#define MT6765_NUM_GROUP_KEYS	4
#define MT6765_STA_WLAN_IDX	8
#define MT6765_WTBL_SIZE	32

#define MT6765_STA_IDX_NONE	0xfe

#define MT6765_TX_COUNT		30
#define MT6765_JOIN_TIME	4000 /* ms */
#define MT6765_MAC_WORK_INTERVAL	(HZ / 4)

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

/* Channel numbers and widths as the firmware wants them */
struct mt6765_channel {
	u8 band; /* 1: 2.4 GHz, 2: 5 GHz */
	u8 primary;
	u8 sco; /* 0: 20 MHz, 1: secondary above, 3: secondary below */
	u8 width; /* 0: 20 or 40 MHz, 1: 80 MHz */
	u8 center; /* Only for 80 MHz */
};

static void mt6765_fill_channel(struct mt6765_channel *ch,
				const struct cfg80211_chan_def *def)
{
	int offset = def->center_freq1 - def->chan->center_freq;

	memset(ch, 0, sizeof(*ch));
	ch->band = def->chan->band == NL80211_BAND_2GHZ ? 1 : 2;
	ch->primary = def->chan->hw_value;

	switch (def->width) {
	case NL80211_CHAN_WIDTH_80:
		ch->width = 1;
		ch->center = ieee80211_frequency_to_channel(def->center_freq1);
		ch->sco = offset == 30 || offset == -10 ? 1 : 3;
		break;
	case NL80211_CHAN_WIDTH_40:
		ch->sco = offset > 0 ? 1 : 3;
		break;
	default:
		break;
	}
}

/* Ask the firmware to stay in a channel, or let it go if there is none */
static int mt6765_mcu_request_channel(struct mt7615_dev *dev,
				      struct ieee80211_vif *vif,
				      const struct cfg80211_chan_def *def,
				      u32 duration)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_roc_tlv req = {
		.bss_idx = mvif->mt76.idx,
		.active = !def,
		.dbdc_band = 4, /* any */
		.max_interval = cpu_to_le32(duration),
	};
	struct mt6765_channel ch;

	BUILD_BUG_ON(sizeof(req) != 24);

	if (def) {
		mt6765_fill_channel(&ch, def);
		req.primary_chan = ch.primary;
		req.sco = ch.sco;
		req.band = ch.band;
		req.width = ch.width;
		req.freq_seg1 = ch.center;
		mvif->chan_token++;
	}
	req.token = mvif->chan_token;

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_ROC),
				 &req, sizeof(req), false);
}

/* The firmware skips two bits between the CCK and the OFDM rates */
static u16 mt6765_rate_set(enum nl80211_band band, u32 rates)
{
	if (band == NL80211_BAND_2GHZ)
		return (rates & GENMASK(3, 0)) | (rates & GENMASK(11, 4)) << 2;

	return (rates & GENMASK(7, 0)) << 6;
}

enum {
	MT6765_PHY_HR_DSSS,
	MT6765_PHY_ERP,
	MT6765_PHY_OFDM = 3,
	MT6765_PHY_HT,
	MT6765_PHY_VHT,
};

static u8 mt6765_basic_phy(struct ieee80211_sta *sta, enum nl80211_band band)
{
	if (band != NL80211_BAND_2GHZ)
		return MT6765_PHY_OFDM;

	return sta->deflink.supp_rates[band] & GENMASK(11, 4) ?
	       MT6765_PHY_ERP : MT6765_PHY_HR_DSSS;
}

static u8 mt6765_phy_types(struct ieee80211_sta *sta, enum nl80211_band band)
{
	u8 types = BIT(mt6765_basic_phy(sta, band));

	if (band == NL80211_BAND_2GHZ &&
	    (sta->deflink.supp_rates[band] & GENMASK(3, 0)))
		types |= BIT(MT6765_PHY_HR_DSSS);
	if (sta->deflink.ht_cap.ht_supported)
		types |= BIT(MT6765_PHY_HT);
	if (sta->deflink.vht_cap.vht_supported)
		types |= BIT(MT6765_PHY_VHT);

	return types;
}

/* Lowest rate, which is 1 Mbps with CCK or 6 Mbps with OFDM */
static u16 mt6765_low_rate(enum nl80211_band band)
{
	return band == NL80211_BAND_2GHZ ? 0 : 0x4b;
}

struct mt6765_bss_rlm {
	u8 bss_idx;
	u8 band;
	u8 primary_chan;
	u8 sco;
	u8 erp_protect;
	u8 ht_protect;
	u8 gf_mode;
	u8 rifs_mode;
	__le16 ht_op_info3;
	__le16 ht_op_info2;
	u8 ht_op_info1;
	u8 short_preamble;
	u8 short_slot;
	u8 vht_width;
	u8 vht_center1;
	u8 vht_center2;
	__le16 basic_rates;
	u8 tx_nss;
	u8 rx_nss;
} __packed;

static void mt6765_fill_bss_rlm(struct mt7615_dev *dev,
				struct ieee80211_vif *vif,
				struct mt6765_bss_rlm *rlm)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct ieee80211_bss_conf *conf = &vif->bss_conf;
	const struct cfg80211_chan_def *def = &conf->chanreq.oper;
	u16 ht_mode = conf->ht_operation_mode;
	u8 nss = hweight8(dev->mphy.antenna_mask);
	struct mt6765_channel ch;

	mt6765_fill_channel(&ch, def);

	rlm->bss_idx = mvif->mt76.idx;
	rlm->band = ch.band;
	rlm->primary_chan = ch.primary;
	rlm->sco = ch.sco;
	rlm->erp_protect = conf->use_cts_prot;
	rlm->ht_protect = ht_mode & IEEE80211_HT_OP_MODE_PROTECTION;
	rlm->gf_mode = !!(ht_mode & IEEE80211_HT_OP_MODE_NON_GF_STA_PRSNT);
	rlm->rifs_mode = 1; /* not allowed */
	rlm->ht_op_info2 = cpu_to_le16(ht_mode);
	if (ch.sco)
		rlm->ht_op_info1 = ch.sco | IEEE80211_HT_PARAM_CHAN_WIDTH_ANY;
	rlm->short_preamble = conf->use_short_preamble;
	rlm->short_slot = conf->use_short_slot;
	rlm->vht_width = ch.width;
	rlm->vht_center1 = ch.center;
	rlm->basic_rates = cpu_to_le16(mt6765_rate_set(def->chan->band,
						       conf->basic_rates));
	rlm->tx_nss = nss;
	rlm->rx_nss = nss;
}

static int mt6765_mcu_set_bss_rlm(struct mt7615_dev *dev,
				  struct ieee80211_vif *vif)
{
	struct mt6765_bss_rlm req = {};

	mt6765_fill_bss_rlm(dev, vif, &req);

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_BSS_RLM),
				 &req, sizeof(req), false);
}

/* Authentication and encryption that the access point announces */
static void mt6765_get_security(struct ieee80211_vif *vif, u8 *auth, u8 *enc)
{
	struct cfg80211_bss *bss = vif->bss_conf.bss;

	*auth = 0; /* open */
	*enc = 1; /* disabled */

	if (!bss || !(bss->capability & WLAN_CAPABILITY_PRIVACY))
		return;

	rcu_read_lock();
	if (ieee80211_bss_get_elem(bss, WLAN_EID_RSN)) {
		*auth = 7; /* WPA2 PSK */
		*enc = 6; /* CCMP */
	} else if (cfg80211_find_vendor_ie(WLAN_OUI_MICROSOFT,
					   WLAN_OUI_TYPE_MICROSOFT_WPA,
					   rcu_dereference(bss->ies)->data,
					   rcu_dereference(bss->ies)->len)) {
		*auth = 4; /* WPA PSK */
		*enc = 4; /* TKIP */
	} else {
		*enc = 0; /* WEP */
	}
	rcu_read_unlock();
}

/* The BSS is disconnected if there is no station */
static int mt6765_mcu_set_bss_info(struct mt7615_dev *dev,
				   struct ieee80211_vif *vif,
				   struct ieee80211_sta *sta)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct {
		u8 bss_idx;
		u8 disconnected;
		u8 op_mode; /* 0: infrastructure */
		u8 ssid_len;
		u8 ssid[IEEE80211_MAX_SSID_LEN];
		u8 bssid[ETH_ALEN];
		u8 qos;
		u8 version;
		__le16 oper_rates;
		__le16 basic_rates;
		u8 ap_sta_idx;
		u8 rsv0;
		__le16 low_rate;
		u8 basic_phy;
		u8 auth;
		u8 enc;
		u8 phy_types;
		u8 wapi;
		u8 is_ap;
		u8 bmc_wlan_idx;
		u8 hidden_ssid;
		u8 beacon_loss_threshold; /* 0: default */
		u8 iot_action;
		u8 rsv1[2];
		__le32 priv;
		struct mt6765_bss_rlm rlm;
		u8 dbdc_band;
		u8 wmm_idx;
		u8 dbdc_action;
		u8 nss;
		u8 rsv2[24];
	} __packed req = {
		.bss_idx = mvif->mt76.idx,
		.disconnected = !sta,
		.ap_sta_idx = MT6765_STA_IDX_NONE,
		.enc = 1, /* disabled */
		.bmc_wlan_idx = MT6765_BMC_WLAN_IDX,
		.dbdc_band = 4, /* any */
		.wmm_idx = mvif->mt76.wmm_idx,
		.nss = hweight8(dev->mphy.antenna_mask),
	};

	BUILD_BUG_ON(offsetof(typeof(req), bssid) != 0x24);
	BUILD_BUG_ON(offsetof(typeof(req), ap_sta_idx) != 0x30);
	BUILD_BUG_ON(offsetof(typeof(req), bmc_wlan_idx) != 0x3a);
	BUILD_BUG_ON(offsetof(typeof(req), priv) != 0x40);
	BUILD_BUG_ON(offsetof(typeof(req), dbdc_band) != 0x5a);

	if (sta) {
		struct ieee80211_bss_conf *conf = &vif->bss_conf;
		enum nl80211_band band = conf->chanreq.oper.chan->band;
		struct mt7615_sta *msta = (struct mt7615_sta *)sta->drv_priv;
		u16 rates;

		req.ssid_len = min_t(size_t, vif->cfg.ssid_len,
				     sizeof(req.ssid));
		memcpy(req.ssid, vif->cfg.ssid, req.ssid_len);
		ether_addr_copy(req.bssid, conf->bssid);
		req.qos = conf->qos;
		rates = mt6765_rate_set(band, sta->deflink.supp_rates[band]);
		req.oper_rates = cpu_to_le16(rates);
		rates = mt6765_rate_set(band, conf->basic_rates);
		req.basic_rates = cpu_to_le16(rates);
		req.ap_sta_idx = msta->wcid.idx - MT6765_STA_WLAN_IDX;
		req.low_rate = cpu_to_le16(mt6765_low_rate(band));
		req.basic_phy = mt6765_basic_phy(sta, band);
		req.phy_types = mt6765_phy_types(sta, band);
		mt6765_get_security(vif, &req.auth, &req.enc);
		mt6765_fill_bss_rlm(dev, vif, &req.rlm);
	}
	req.rlm.bss_idx = mvif->mt76.idx;

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_BSS_INFO),
				 &req, sizeof(req), false);
}

static int mt6765_mcu_update_sta(struct mt7615_dev *dev,
				 struct ieee80211_vif *vif,
				 struct ieee80211_sta *sta, bool connected)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_sta *msta = (struct mt7615_sta *)sta->drv_priv;
	enum nl80211_band band = vif->bss_conf.chanreq.oper.chan->band;
	struct ieee80211_sta_ht_cap *ht = &sta->deflink.ht_cap;
	struct ieee80211_sta_vht_cap *vht = &sta->deflink.vht_cap;
	int signal = -ewma_signal_read(&msta->wcid.rssi);
	struct {
		u8 sta_idx;
		u8 type;
		u8 addr[ETH_ALEN];
		__le16 aid;
		__le16 listen_interval;
		u8 bss_idx;
		u8 phy_types;
		__le16 rates;
		__le16 basic_rates;
		u8 qos;
		u8 uapsd;
		u8 state; /* 0: 1, 1: 2, 2: 3 */
		u8 mcs_set;
		u8 mcs32;
		u8 version;
		u8 rx_mcs[10];
		__le16 rx_highest;
		__le32 tx_rate_info;
		__le16 ht_cap;
		__le16 ht_ext_cap;
		__le32 txbf_cap;
		u8 ampdu_param;
		u8 asel_cap;
		u8 rcpi;
		u8 need_resp;
		u8 uapsd_ac;
		u8 uapsd_sp;
		u8 wlan_idx;
		u8 bmc_wlan_idx;
		__le32 vht_cap;
		__le16 vht_rx_mcs;
		__le16 vht_rx_highest;
		__le16 vht_tx_mcs;
		__le16 vht_tx_highest;
		u8 rts_policy;
		u8 vht_op_mode;
		u8 traffic_type;
		u8 tx_gf;
		u8 tx_sgi;
		u8 tx_stbc;
		__le16 low_rate;
		u8 tx_ampdu;
		u8 rx_ampdu;
		u8 rsv0[2];
		__le32 fixed_rate;
		__le16 max_speed;
		__le16 min_speed;
		__le32 flags;
		u8 tx_ba_size;
		u8 rx_ba_size;
		u8 rsv1[2];
		u8 txbf[32];
		u8 tx_amsdu;
		u8 rx_amsdu;
		u8 rsv2[2];
		__le32 tx_max_amsdu_len;
		u8 rsv3[32];
	} __packed req = {
		.sta_idx = msta->wcid.idx - MT6765_STA_WLAN_IDX,
		.type = BIT(0) | BIT(6), /* access point, not Wi-Fi Direct */
		.bss_idx = mvif->mt76.idx,
		.wlan_idx = msta->wcid.idx,
		.bmc_wlan_idx = 0xff, /* taken from the BSS */
		.phy_types = mt6765_phy_types(sta, band),
		.rates = cpu_to_le16(mt6765_rate_set(band,
						sta->deflink.supp_rates[band])),
		.basic_rates = cpu_to_le16(mt6765_rate_set(band,
						vif->bss_conf.basic_rates)),
		.low_rate = cpu_to_le16(mt6765_low_rate(band)),
		.rts_policy = 3, /* legacy */
		.tx_sgi = 1, /* if the other side supports it */
		.tx_ampdu = 1,
		.rx_ampdu = 1,
		.tx_ba_size = 64,
		.rx_ba_size = 64,
		.rx_amsdu = 1,
		.tx_max_amsdu_len = cpu_to_le32(8192),
	};

	BUILD_BUG_ON(offsetof(typeof(req), state) != 0x14);
	BUILD_BUG_ON(offsetof(typeof(req), need_resp) != 0x33);
	BUILD_BUG_ON(offsetof(typeof(req), wlan_idx) != 0x36);
	BUILD_BUG_ON(offsetof(typeof(req), low_rate) != 0x4a);
	BUILD_BUG_ON(offsetof(typeof(req), flags) != 0x58);
	BUILD_BUG_ON(offsetof(typeof(req), tx_amsdu) != 0x80);
	BUILD_BUG_ON(sizeof(req) != 0xa8);

	ether_addr_copy(req.addr, sta->addr);
	if (signal)
		req.rcpi = clamp(2 * (signal + 110), 0, 220);

	if (connected) {
		req.state = 2;
		req.aid = cpu_to_le16(vif->cfg.aid);
		req.listen_interval =
			cpu_to_le16(mt76_hw(dev)->conf.listen_interval);
		req.qos = sta->wme;
	}

	if (ht->ht_supported) {
		req.mcs_set = ht->mcs.rx_mask[0];
		req.mcs32 = ht->mcs.rx_mask[4] & BIT(0);
		memcpy(req.rx_mcs, ht->mcs.rx_mask, sizeof(req.rx_mcs));
		req.rx_highest = ht->mcs.rx_highest;
		req.ht_cap = cpu_to_le16(ht->cap);
		req.ampdu_param = ht->ampdu_factor | ht->ampdu_density << 2;
	}

	if (vht->vht_supported) {
		req.vht_cap = cpu_to_le32(vht->cap);
		req.vht_rx_mcs = vht->vht_mcs.rx_mcs_map;
		req.vht_rx_highest = vht->vht_mcs.rx_highest;
		req.vht_tx_mcs = vht->vht_mcs.tx_mcs_map;
		req.vht_tx_highest = vht->vht_mcs.tx_highest;
	}

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(UPDATE_STA_REC),
				 &req, sizeof(req), false);
}

/*
 * There is only one station for each BSS. Removing it by its number makes the
 * firmware assert if it is already gone, removing all of them does not.
 */
static int mt6765_mcu_remove_stas(struct mt7615_dev *dev,
				  struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct {
		u8 action; /* 1: all the ones of the BSS */
		u8 sta_idx;
		u8 bss_idx;
		u8 rsv;
	} __packed req = {
		.action = 1,
		.sta_idx = MT6765_STA_IDX_NONE,
		.bss_idx = mvif->mt76.idx,
	};

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(REMOVE_STA_REC),
				 &req, sizeof(req), false);
}

static int mt6765_mcu_set_key(struct mt7615_dev *dev,
			      struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta,
			      struct ieee80211_key_conf *key, bool add)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct {
		u8 add;
		u8 tx_key;
		u8 pairwise;
		u8 authenticator;
		u8 addr[ETH_ALEN];
		u8 bss_idx;
		u8 cipher;
		u8 key_idx;
		u8 key_len;
		u8 wlan_idx;
		u8 mgmt_protection;
		u8 key[32];
		u8 rsc[16];
	} __packed req = {
		.add = add,
		.bss_idx = mvif->mt76.idx,
		.key_idx = key->keyidx,
	};
	int ret;

	BUILD_BUG_ON(sizeof(req) != 64);

	if (sta) {
		struct mt7615_sta *msta = (struct mt7615_sta *)sta->drv_priv;

		req.pairwise = 1;
		req.wlan_idx = msta->wcid.idx;
		ether_addr_copy(req.addr, sta->addr);
	} else {
		req.wlan_idx = MT6765_GROUP_WLAN_IDX + key->keyidx;
		ether_addr_copy(req.addr, vif->bss_conf.bssid);
	}

	if (add) {
		if (key->keylen > sizeof(req.key))
			return -EINVAL;

		req.tx_key = !!sta;
		req.cipher = 4; /* CCMP */
		req.key_len = key->keylen;
		req.mgmt_protection = sta && sta->mfp;
		memcpy(req.key, key->key, key->keylen);
	}

	ret = mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_KEY),
				&req, sizeof(req), false);
	memzero_explicit(&req, sizeof(req));

	return ret;
}

static int mt6765_mcu_set_wmm(struct mt7615_dev *dev,
			      struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct {
		struct {
			__le16 cw_min;
			__le16 cw_max;
			__le16 txop;
			__le16 aifs;
			u8 guard_time;
			u8 acm;
		} __packed ac[IEEE80211_NUM_ACS];
		u8 bss_idx;
		u8 qos;
		u8 wmm_idx;
		u8 rsv;
	} __packed req = {
		.bss_idx = mvif->mt76.idx,
		.qos = vif->bss_conf.qos,
		.wmm_idx = mvif->mt76.wmm_idx,
	};
	/* The order of the firmware is the one of the WMM element */
	static const u8 to_aci[] = {
		[IEEE80211_AC_BE] = 0,
		[IEEE80211_AC_BK] = 1,
		[IEEE80211_AC_VI] = 2,
		[IEEE80211_AC_VO] = 3,
	};
	int i;

	BUILD_BUG_ON(sizeof(req) != 44);

	for (i = 0; i < IEEE80211_NUM_ACS; i++) {
		struct ieee80211_tx_queue_params *q = &mvif->queue_params[i];
		u8 aci = to_aci[i];

		req.ac[aci].cw_min = cpu_to_le16(q->cw_min);
		req.ac[aci].cw_max = cpu_to_le16(q->cw_max);
		req.ac[aci].txop = cpu_to_le16(q->txop);
		req.ac[aci].aifs = cpu_to_le16(q->aifs);
		req.ac[aci].acm = q->acm;
	}

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_EDCA_PARMS),
				 &req, sizeof(req), false);
}

/* Let the firmware follow the beacons and tell when they are lost */
static int mt6765_mcu_pm_connected(struct mt7615_dev *dev,
				   struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct {
		u8 bss_idx;
		u8 dtim_period;
		__le16 aid;
		__le16 beacon_int;
		__le16 atim_window;
		u8 uapsd;
		u8 delivery_ac;
		u8 trigger_ac;
		u8 rsv;
	} __packed req = {
		.bss_idx = mvif->mt76.idx,
		.dtim_period = vif->bss_conf.dtim_period,
		.aid = cpu_to_le16(vif->cfg.aid),
		.beacon_int = cpu_to_le16(vif->bss_conf.beacon_int),
	};

	BUILD_BUG_ON(sizeof(req) != 12);

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_BSS_CONNECTED),
				 &req, sizeof(req), false);
}

static int mt6765_mcu_pm_abort(struct mt7615_dev *dev,
			       struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	u8 req[4] = { mvif->mt76.idx };

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_BSS_ABORT),
				 req, sizeof(req), false);
}

/* The firmware tells the access point and wakes up for the beacons */
static int mt6765_mcu_set_ps(struct mt7615_dev *dev, struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	u8 req[4] = {
		mvif->mt76.idx,
		vif->cfg.ps ? 2 : 0, /* 2: stay awake while there is traffic */
	};

	return mt76_mcu_send_msg(&dev->mt76, MCU_CE_CMD(SET_PS_PROFILE),
				 req, sizeof(req), false);
}

/*
 * The firmware answers the block ack requests by itself and then tells, but
 * the frames still come out of order.
 */
static void mt6765_ba_event(struct mt7615_dev *dev, struct sk_buff *skb)
{
	struct mt7615_mcu_rxd *rxd = (struct mt7615_mcu_rxd *)skb->data;
	const struct {
		u8 sta_idx;
		u8 token;
		__le16 params;
		__le16 timeout;
		__le16 start_seq;
	} __packed *addba;
	const struct {
		u8 sta_idx;
		u8 tid;
		u8 rsv[2];
	} __packed *delba;
	u8 eid = rxd->eid, tid;
	struct mt76_wcid *wcid;
	u16 params, size;

	skb_pull(skb, sizeof(*rxd));
	if (skb->len < (eid == MCU_EVENT_RX_ADDBA ? sizeof(*addba) :
						    sizeof(*delba)))
		return;

	/* Both start with the station */
	if (skb->data[0] >= MT6765_WTBL_SIZE - MT6765_STA_WLAN_IDX)
		return;
	wcid = rcu_dereference_protected(dev->mt76.wcid[MT6765_STA_WLAN_IDX +
							skb->data[0]],
					 lockdep_is_held(&dev->mt76.mutex));
	if (!wcid)
		return;

	if (eid == MCU_EVENT_RX_DELBA) {
		delba = (const void *)skb->data;
		if (delba->tid < IEEE80211_NUM_TIDS)
			mt76_rx_aggr_stop(&dev->mt76, wcid, delba->tid);
		return;
	}

	addba = (const void *)skb->data;
	params = le16_to_cpu(addba->params);
	tid = u16_get_bits(params, IEEE80211_ADDBA_PARAM_TID_MASK);
	size = u16_get_bits(params, IEEE80211_ADDBA_PARAM_BUF_SIZE_MASK);
	if (!size || size > IEEE80211_MAX_AMPDU_BUF_HT)
		size = IEEE80211_MAX_AMPDU_BUF_HT;

	mt76_rx_aggr_start(&dev->mt76, wcid, tid,
			   IEEE80211_SEQ_TO_SN(le16_to_cpu(addba->start_seq)),
			   size);
}

static void mt6765_ba_work(struct work_struct *work)
{
	struct mt7615_dev *dev = container_of(work, struct mt7615_dev, ba_work);
	struct sk_buff *skb;

	mutex_lock(&dev->mt76.mutex);
	while ((skb = skb_dequeue(&dev->ba_event_list))) {
		mt6765_ba_event(dev, skb);
		dev_kfree_skb(skb);
	}
	mutex_unlock(&dev->mt76.mutex);
}

/* Without it, the frames that had no confirmation would never be freed */
static void mt6765_mac_work(struct work_struct *work)
{
	struct mt76_phy *mphy = container_of(work, struct mt76_phy,
					     mac_work.work);

	mt76_tx_status_check(mphy->dev, false);
	ieee80211_queue_delayed_work(mphy->hw, &mphy->mac_work,
				     MT6765_MAC_WORK_INTERVAL);
}

static int mt6765_mac_sta_add(struct mt76_dev *mdev, struct ieee80211_vif *vif,
			      struct ieee80211_sta *sta)
{
	struct mt7615_dev *dev = container_of(mdev, struct mt7615_dev, mt76);
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_sta *msta = (struct mt7615_sta *)sta->drv_priv;
	int i, idx, ret;

	if (sta->tdls)
		return -EOPNOTSUPP;

	idx = mt76_wcid_alloc(mdev->wcid_mask, MT6765_WTBL_SIZE - 1);
	if (idx < 0)
		return -ENOSPC;

	msta->vif = mvif;
	msta->wcid.sta = 1;
	msta->wcid.idx = idx;
	msta->rate_count = MT6765_TX_COUNT;
	/* The firmware controls the rates */
	for (i = 0; i < ARRAY_SIZE(msta->rateset); i++)
		msta->rateset[i].probe_rate.idx = -1;
	ewma_signal_init(&msta->wcid.rssi);

	ret = mt6765_mcu_update_sta(dev, vif, sta, false);
	if (ret)
		mt76_wcid_mask_clear(mdev->wcid_mask, idx);

	return ret;
}

static void mt6765_mac_sta_remove(struct mt76_dev *mdev,
				  struct ieee80211_vif *vif,
				  struct ieee80211_sta *sta)
{
	struct mt7615_dev *dev = container_of(mdev, struct mt7615_dev, mt76);

	mt6765_mcu_remove_stas(dev, vif);
}

static int mt6765_tx_prepare_skb(struct mt76_dev *mdev, void *txwi_ptr,
				 enum mt76_txq_id qid, struct mt76_wcid *wcid,
				 struct ieee80211_sta *sta,
				 struct mt76_tx_info *tx_info)
{
	struct sk_buff *skb = tx_info->skb;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *hdr = (struct ieee80211_hdr *)skb->data;
	__le32 *txwi = txwi_ptr;
	bool auto_rate, aggr;
	int ret;

	/* Everything else goes with the low rate that mac80211 chose */
	auto_rate = sta && ieee80211_is_data_present(hdr->frame_control) &&
		    !is_multicast_ether_addr(hdr->addr1) &&
		    skb->protocol != cpu_to_be16(ETH_P_PAE);
	aggr = auto_rate && ieee80211_is_data_qos(hdr->frame_control);
	if (auto_rate)
		info->control.rates[0].idx = -1;

	ret = mt7615_tx_prepare_skb(mdev, txwi_ptr, qid, wcid, sta, tx_info);
	if (ret)
		return ret;

	/* The firmware starts the aggregation by itself */
	if (aggr)
		txwi[2] &= cpu_to_le32(~MT_TXD2_BA_DISABLE);
	/* There is only one antenna */
	txwi[7] &= cpu_to_le32(~MT_TXD7_SPE_IDX);

	return 0;
}

static int mt6765_set_channel(struct mt76_phy *mphy)
{
	/* The firmware does it, see mt6765_mcu_request_channel() */
	return 0;
}

const struct mt76_driver_ops mt6765_drv_ops = {
	/* txwi_size = txd size + txp size */
	.txwi_size = MT_TXD_SIZE + sizeof(struct mt76_connac_txp_common),
	.drv_flags = MT_DRV_TXWI_NO_FREE | MT_DRV_HW_MGMT_TXQ,
	.token_size = MT7615_TOKEN_SIZE,
	.tx_prepare_skb = mt6765_tx_prepare_skb,
	.tx_complete_skb = mt76_connac_tx_complete_skb,
	.rx_check = mt7615_rx_check,
	.rx_skb = mt7615_queue_rx_skb,
	.rx_poll_complete = mt7615_rx_poll_complete,
	.sta_add = mt6765_mac_sta_add,
	.sta_remove = mt6765_mac_sta_remove,
	.set_channel = mt6765_set_channel,
};

static void mt6765_tx(struct ieee80211_hw *hw,
		      struct ieee80211_tx_control *control,
		      struct sk_buff *skb)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	struct ieee80211_vif *vif = IEEE80211_SKB_CB(skb)->control.vif;
	struct mt76_wcid *wcid = &dev->mt76.global_wcid;

	if (control->sta)
		wcid = (struct mt76_wcid *)control->sta->drv_priv;
	else if (vif)
		wcid = &((struct mt7615_vif *)vif->drv_priv)->sta.wcid;

	mt76_tx(&dev->mphy, control->sta, wcid, skb);
}

static bool mt6765_tx_empty(struct mt76_phy *mphy)
{
	bool empty;

	spin_lock_bh(&mphy->tx_lock);
	empty = list_empty(&mphy->tx_list);
	spin_unlock_bh(&mphy->tx_lock);

	return empty && !mt76_has_tx_pending(mphy);
}

static void mt6765_flush(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			 u32 queues, bool drop)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);

	wait_event_timeout(dev->mt76.tx_wait, mt6765_tx_empty(&dev->mphy),
			   HZ / 5);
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
	cancel_work_sync(&dev->ba_work);
	skb_queue_purge(&dev->ba_event_list);
	cancel_delayed_work_sync(&dev->pm.ps_work);
	cancel_work_sync(&dev->pm.wake_work);
	cancel_delayed_work_sync(&dev->mphy.mac_work);
	timer_delete_sync(&dev->phy.roc_timer);
	cancel_work_sync(&dev->phy.roc_work);

	spin_lock_bh(&dev->mt76.lock);
	__skb_queue_purge(&dev->phy.scan_event_list);
	spin_unlock_bh(&dev->mt76.lock);
}

static int mt6765_add_interface(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	struct mt76_wcid *wcid = &mvif->sta.wcid;
	int i, ret;

	if (vif->type != NL80211_IFTYPE_STATION)
		return -EOPNOTSUPP;

	mt7615_mutex_acquire(dev);

	if (dev->mt76.vif_mask) {
		ret = -ENOSPC;
		goto out;
	}

	mvif->mt76.idx = 0;
	mvif->mt76.omac_idx = HW_BSSID_1;
	mvif->mt76.band_idx = 0;
	mvif->mt76.wmm_idx = 0;
	mvif->mt76.wcid = wcid;
	mvif->connected = false;
	mvif->pm_connected = false;
	mvif->chan_requested = false;
	mvif->group_keys = 0;

	ret = mt6765_mcu_bss_activate(dev, vif, true);
	if (ret)
		goto out;

	dev->mt76.vif_mask |= BIT_ULL(mvif->mt76.idx);

	wcid->idx = MT6765_BMC_WLAN_IDX;
	mt76_wcid_init(wcid, mvif->mt76.band_idx);
	rcu_assign_pointer(dev->mt76.wcid[wcid->idx], wcid);
	for (i = 0; i < MT6765_NUM_GROUP_KEYS; i++)
		rcu_assign_pointer(dev->mt76.wcid[MT6765_GROUP_WLAN_IDX + i],
				   wcid);
	if (vif->txq)
		((struct mt76_txq *)vif->txq->drv_priv)->wcid = wcid->idx;

	/* The firmware forgets the station after the BSS */
	vif->driver_flags |= IEEE80211_VIF_REMOVE_AP_AFTER_DISASSOC;
out:
	mt7615_mutex_release(dev);

	return ret;
}

static void mt6765_remove_interface(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	int i;

	mt7615_mutex_acquire(dev);

	mt6765_mcu_bss_activate(dev, vif, false);
	for (i = 0; i < MT6765_NUM_GROUP_KEYS; i++)
		rcu_assign_pointer(dev->mt76.wcid[MT6765_GROUP_WLAN_IDX + i],
				   NULL);
	rcu_assign_pointer(dev->mt76.wcid[MT6765_BMC_WLAN_IDX], NULL);
	dev->mt76.vif_mask &= ~BIT_ULL(mvif->mt76.idx);

	mt7615_mutex_release(dev);

	synchronize_rcu();
	mt76_wcid_cleanup(&dev->mt76, &mvif->sta.wcid);
}

static int mt6765_config(struct ieee80211_hw *hw, int radio_idx, u32 changed)
{
	struct mt76_phy *mphy = hw->priv;
	int ret = 0;

	/* This stops the periodic work */
	if (changed & IEEE80211_CONF_CHANGE_CHANNEL) {
		ret = mt76_update_channel(mphy);
		ieee80211_queue_delayed_work(hw, &mphy->mac_work,
					     MT6765_MAC_WORK_INTERVAL);
	}

	return ret;
}

static void mt6765_configure_filter(struct ieee80211_hw *hw,
				    unsigned int changed_flags,
				    unsigned int *total_flags, u64 multicast)
{
	*total_flags = 0;
}

static int mt6765_conf_tx(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  unsigned int link_id, u16 queue,
			  const struct ieee80211_tx_queue_params *params)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;

	/* All of them are sent together, see BSS_CHANGED_QOS */
	mvif->queue_params[queue] = *params;

	return 0;
}

/* mac80211 requires it because the firmware controls the rates */
static int mt6765_set_rts_threshold(struct ieee80211_hw *hw, int radio_idx,
				    u32 value)
{
	/* TODO: find the command. For now it can only be off. */
	return value == (u32)-1 ? 0 : -EOPNOTSUPP;
}

/*
 * mac80211 drops the translated frames that come before the keys. The change
 * is lost if the radio is idle, probably because the firmware restores the
 * register, so wait until there is a channel or a connection.
 */
static void mt6765_disable_hdr_trans(struct mt7615_dev *dev)
{
	mt76_clear(dev, MT_DMA_DCR0, MT_DMA_DCR0_RX_HDR_TRANS_EN);
	if (mt76_rr(dev, MT_DMA_DCR0) & MT_DMA_DCR0_RX_HDR_TRANS_EN)
		dev_warn(dev->mt76.dev, "Failed to keep the 802.11 headers\n");
}

static int mt6765_connect(struct mt7615_dev *dev, struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct ieee80211_sta *sta;
	int ret = -ENOENT;

	/* The commands sleep, what protects the station is the wiphy mutex */
	rcu_read_lock();
	sta = ieee80211_find_sta(vif, vif->bss_conf.bssid);
	rcu_read_unlock();
	if (!sta)
		return ret;

	ret = mt6765_mcu_set_bss_info(dev, vif, sta);
	if (ret)
		return ret;
	mvif->connected = true;

	ret = mt6765_mcu_update_sta(dev, vif, sta, true);
	if (ret)
		return ret;

	ret = mt6765_mcu_set_ps(dev, vif);
	if (ret)
		return ret;

	mt6765_disable_hdr_trans(dev);

	return 0;
}

static void mt6765_disconnect(struct mt7615_dev *dev, struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;

	if (!mvif->connected)
		return;

	vif->driver_flags &= ~IEEE80211_VIF_BEACON_FILTER;
	mt6765_mcu_pm_abort(dev, vif);
	mt6765_mcu_set_bss_info(dev, vif, NULL);
	mvif->pm_connected = false;
	mvif->connected = false;
	/* Gone with the BSS */
	mvif->group_keys = 0;
}

/*
 * With the power saving the radio sleeps by itself, and it does not wake up to
 * transmit unless the driver takes the ownership back from the firmware.
 */
static void mt6765_update_pm(struct mt7615_dev *dev, struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	bool enable = mvif->pm_connected && vif->cfg.ps;

	if (dev->pm.enable == enable)
		return;

	dev->pm.enable = enable;
	if (enable)
		return;

	/* It may have slept again, and the periodic work may be stopped */
	mt76_connac_pm_wake(&dev->mphy, &dev->pm);
	ieee80211_queue_delayed_work(dev->mphy.hw, &dev->mphy.mac_work,
				     MT6765_MAC_WORK_INTERVAL);
}

static void mt6765_bss_info_changed(struct ieee80211_hw *hw,
				    struct ieee80211_vif *vif,
				    struct ieee80211_bss_conf *info,
				    u64 changed)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	int ret = 0;

	mt7615_mutex_acquire(dev);

	if (changed & BSS_CHANGED_ASSOC) {
		if (vif->cfg.assoc)
			ret = mt6765_connect(dev, vif);
		else
			mt6765_disconnect(dev, vif);
	} else if (mvif->connected &&
		   (changed & (BSS_CHANGED_ERP_CTS_PROT |
			       BSS_CHANGED_ERP_PREAMBLE |
			       BSS_CHANGED_ERP_SLOT | BSS_CHANGED_HT |
			       BSS_CHANGED_BANDWIDTH))) {
		ret = mt6765_mcu_set_bss_rlm(dev, vif);
	}

	if (!ret && mvif->connected &&
	    (changed & (BSS_CHANGED_QOS | BSS_CHANGED_ASSOC)))
		ret = mt6765_mcu_set_wmm(dev, vif);

	/* The DTIM period is only known after the first beacon */
	if (!ret && mvif->connected && !mvif->pm_connected &&
	    info->dtim_period) {
		ret = mt6765_mcu_pm_connected(dev, vif);
		if (!ret) {
			mvif->pm_connected = true;
			vif->driver_flags |= IEEE80211_VIF_BEACON_FILTER;
		}
	}

	/* Already sent when it connects */
	if (!ret && mvif->connected &&
	    (changed & BSS_CHANGED_PS) && !(changed & BSS_CHANGED_ASSOC))
		ret = mt6765_mcu_set_ps(dev, vif);

	mt6765_update_pm(dev, vif);

	mt7615_mutex_release(dev);

	if (ret)
		dev_err(dev->mt76.dev, "Failed to set the BSS: %d\n", ret);
}

static int mt6765_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
			  struct ieee80211_vif *vif, struct ieee80211_sta *sta,
			  struct ieee80211_key_conf *key)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	struct mt76_wcid *wcid = sta ? (struct mt76_wcid *)sta->drv_priv :
				       &mvif->sta.wcid;
	int ret = 0;

	/* mac80211 takes care of the others */
	if (key->cipher != WLAN_CIPHER_SUITE_CCMP ||
	    key->keyidx >= MT6765_NUM_GROUP_KEYS)
		return -EOPNOTSUPP;

	mt7615_mutex_acquire(dev);

	if (cmd == SET_KEY) {
		if (!sta && !mvif->connected) {
			ret = -EOPNOTSUPP;
			goto out;
		}

		ret = mt6765_mcu_set_key(dev, vif, sta, key, true);
		if (ret)
			goto out;

		mt76_wcid_key_setup(&dev->mt76, wcid, key);
		if (!sta)
			mvif->group_keys |= BIT(key->keyidx);
	} else if (sta ? mvif->connected :
			 !!(mvif->group_keys & BIT(key->keyidx))) {
		/*
		 * The firmware asserts if it does not have the key, and it
		 * forgets them when the BSS is disconnected.
		 */
		ret = mt6765_mcu_set_key(dev, vif, sta, key, false);
		if (!sta)
			mvif->group_keys &= ~BIT(key->keyidx);
	}
out:
	mt7615_mutex_release(dev);

	return ret;
}

static int mt6765_ampdu_action(struct ieee80211_hw *hw,
			       struct ieee80211_vif *vif,
			       struct ieee80211_ampdu_params *params)
{
	struct mt76_wcid *wcid = (struct mt76_wcid *)params->sta->drv_priv;
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	int ret = 0;

	mutex_lock(&dev->mt76.mutex);

	switch (params->action) {
	case IEEE80211_AMPDU_RX_START:
		ret = mt76_rx_aggr_start(&dev->mt76, wcid, params->tid,
					 params->ssn, params->buf_size);
		break;
	case IEEE80211_AMPDU_RX_STOP:
		mt76_rx_aggr_stop(&dev->mt76, wcid, params->tid);
		break;
	default:
		/* The firmware does it */
		ret = -EOPNOTSUPP;
		break;
	}

	mutex_unlock(&dev->mt76.mutex);

	return ret;
}

static void mt6765_release_channel(struct mt7615_dev *dev,
				   struct ieee80211_vif *vif)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;

	if (!mvif->chan_requested)
		return;

	mt6765_mcu_request_channel(dev, vif, NULL, 0);
	mvif->chan_requested = false;
}

/* Until the BSS is connected, the firmware has no reason to be there */
static void mt6765_mgd_prepare_tx(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif,
				  struct ieee80211_prep_tx_info *info)
{
	struct mt7615_vif *mvif = (struct mt7615_vif *)vif->drv_priv;
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	struct mt7615_phy *phy = &dev->phy;
	int ret;

	if (mvif->connected)
		return;

	mt7615_mutex_acquire(dev);

	mt6765_release_channel(dev, vif);
	phy->roc_grant = false;
	ret = mt6765_mcu_request_channel(dev, vif, &vif->bss_conf.chanreq.oper,
					 max_t(u32, info->duration,
					       MT6765_JOIN_TIME));
	if (!ret) {
		mvif->chan_requested = true;
		if (!wait_event_timeout(phy->roc_wait, phy->roc_grant, 2 * HZ))
			ret = -ETIMEDOUT;
	}
	if (!ret)
		mt6765_disable_hdr_trans(dev);
	else
		dev_err(dev->mt76.dev, "Failed to get the channel: %d\n", ret);

	mt7615_mutex_release(dev);

	/* The firmware may have left it stopped after the last connection */
	ieee80211_wake_queues(hw);
}

static void mt6765_mgd_complete_tx(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif,
				   struct ieee80211_prep_tx_info *info)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);

	/* It may be a frame that has no answer */
	if (!info->success)
		mt6765_flush(hw, vif, 0, false);

	mt7615_mutex_acquire(dev);
	mt6765_release_channel(dev, vif);
	mt7615_mutex_release(dev);
}

static int mt6765_hw_scan(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_scan_request *req)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);
	int ret;

	mt7615_mutex_acquire(dev);
	ret = mt76_connac_mcu_hw_scan(hw->priv, vif, req);
	mt7615_mutex_release(dev);

	return ret;
}

static void mt6765_cancel_hw_scan(struct ieee80211_hw *hw,
				  struct ieee80211_vif *vif)
{
	struct mt7615_dev *dev = mt7615_hw_dev(hw);

	mt7615_mutex_acquire(dev);
	mt76_connac_mcu_cancel_hw_scan(hw->priv, vif);
	mt7615_mutex_release(dev);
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
	.wake_tx_queue = mt76_wake_tx_queue,
	.start = mt6765_start,
	.stop = mt6765_stop,
	.add_interface = mt6765_add_interface,
	.remove_interface = mt6765_remove_interface,
	.config = mt6765_config,
	.configure_filter = mt6765_configure_filter,
	.conf_tx = mt6765_conf_tx,
	.set_rts_threshold = mt6765_set_rts_threshold,
	.bss_info_changed = mt6765_bss_info_changed,
	.sta_state = mt76_sta_state,
	.sta_pre_rcu_remove = mt76_sta_pre_rcu_remove,
	.set_key = mt6765_set_key,
	.ampdu_action = mt6765_ampdu_action,
	.mgd_prepare_tx = mt6765_mgd_prepare_tx,
	.mgd_complete_tx = mt6765_mgd_complete_tx,
	.flush = mt6765_flush,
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

	mt7615_mutex_acquire(dev);
	if (mt6765_mcu_set_channel_domain(dev))
		dev_err(dev->mt76.dev, "Failed to set the channels\n");
	mt7615_mutex_release(dev);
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

	/* The firmware controls the rates and the power saving */
	ieee80211_hw_set(hw, HAS_RATE_CONTROL);
	ieee80211_hw_set(hw, SUPPORTS_PS);
	ieee80211_hw_set(hw, SUPPORTS_DYNAMIC_PS);
	/* One buffer for each frame, so that mac80211 does not join them */
	hw->max_tx_fragments = 1;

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
	mt7615_tx_token_put(dev);
	skb_queue_purge(&mdev->mcu.res_q);

	mt76_wr(dev, MT_CONN_HIF_ON_LPCTL, MT_CFG_LPCR_HOST_FW_OWN);
	if (!mt76_poll_msec(dev, MT_CONN_HIF_ON_LPCTL, MT_CFG_LPCR_HOST_FW_OWN,
			    MT_CFG_LPCR_HOST_FW_OWN, 500))
		dev_warn(mdev->dev, "Timeout for firmware own\n");
}

static int mt6765_mcu_drv_pmctrl(struct mt7615_dev *dev)
{
	struct mt76_phy *mphy = &dev->mphy;
	struct mt76_connac_pm *pm = &dev->pm;
	int i, ret = 0;

	mutex_lock(&pm->mutex);

	if (!test_bit(MT76_STATE_PM, &mphy->state))
		goto out;

	for (i = 0; i < MT7615_DRV_OWN_RETRY_COUNT; i++) {
		mt76_wr(dev, MT_CONN_HIF_ON_LPCTL, MT_CFG_LPCR_HOST_DRV_OWN);
		/* It takes 1 to 3 ms */
		if (mt76_poll_msec_tick(dev, MT_CONN_HIF_ON_LPCTL,
					MT_CFG_LPCR_HOST_FW_OWN, 0, 50, 1))
			break;
	}
	if (i == MT7615_DRV_OWN_RETRY_COUNT) {
		dev_err(dev->mt76.dev, "driver own failed\n");
		ret = -EIO;
		goto out;
	}
	clear_bit(MT76_STATE_PM, &mphy->state);

	pm->stats.last_wake_event = jiffies;
	pm->stats.doze_time += pm->stats.last_wake_event -
			       pm->stats.last_doze_event;
out:
	mutex_unlock(&pm->mutex);

	return ret;
}

static int mt6765_mcu_fw_pmctrl(struct mt7615_dev *dev)
{
	struct mt76_connac_pm *pm = &dev->pm;

	/* The periodic work does not run while the chip can sleep */
	mt76_tx_status_check(&dev->mt76, false);

	mutex_lock(&pm->mutex);

	if (!mt76_connac_skip_fw_pmctrl(&dev->mphy, pm)) {
		mt76_wr(dev, MT_CONN_HIF_ON_LPCTL, MT_CFG_LPCR_HOST_FW_OWN);

		pm->stats.last_doze_event = jiffies;
		pm->stats.awake_time += pm->stats.last_doze_event -
					pm->stats.last_wake_event;
	}

	mutex_unlock(&pm->mutex);

	return 0;
}

static const struct mt7615_mcu_ops mt6765_mcu_ops = {
	.set_drv_ctrl = mt6765_mcu_drv_pmctrl,
	.set_fw_ctrl = mt6765_mcu_fw_pmctrl,
};

/* TODO: access point mode */
int mt6765_wmac_register(struct mt7615_dev *dev)
{
	int ret;

	mt7615_init_device(dev);
	mt6765_init_wiphy(dev);
	INIT_DELAYED_WORK(&dev->mphy.mac_work, mt6765_mac_work);
	INIT_WORK(&dev->ba_work, mt6765_ba_work);
	skb_queue_head_init(&dev->ba_event_list);
	dev->mt76.wcid_mask[0] |= GENMASK(MT6765_STA_WLAN_IDX - 1, 0);
	dev->load_firmware = mt6765_load_firmware;
	dev->mcu_ops = &mt6765_mcu_ops;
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
	if (!ret)
		ret = mt6765_load_nvram(dev);
	if (ret)
		goto err_stop;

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
