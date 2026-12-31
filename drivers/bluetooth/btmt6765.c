// SPDX-License-Identifier: GPL-2.0-only
/*
 * Bluetooth function of the MediaTek MT6765 SoC
 *
 * The mt6765-consys driver starts the function, and exchanges HCI packets with
 * it through a serial port that the whole connectivity subsystem shares.
 */

#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/skbuff.h>
#include <linux/soc/mediatek/mt6765-consys.h>
#include <linux/usb.h>
#include <linux/workqueue.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "btmtk.h"
#include "hci_uart.h"

/* Copy of the calibration of the device, it starts with the address */
#define BT_NVRAM	"mediatek/mt6765/bt_nvram.bin"

struct btmt6765 {
	struct hci_dev *hdev;
	struct mt6765_consys *consys;
	struct work_struct tx_work;
	struct sk_buff_head txq;
	struct sk_buff *rx_skb;
	struct hci_uart hu;	/* for h4_recv_buf() */
};

/*
 * The controller claims to support the synchronization train, but refuses
 * HCI_OP_READ_SYNC_TRAIN_PARAMS, which would make the initialization fail.
 * Nothing uses this feature, so hide it.
 */
static void btmt6765_fix_features(struct sk_buff *skb)
{
	struct hci_rp_read_local_ext_features *rp = (void *)skb->data;

	if (skb->len >= sizeof(*rp) && !rp->status && rp->page == 2)
		rp->features[0] &= ~LMP_SYNC_TRAIN;
}

/*
 * The controller accepts the basic LE commands but does not list them as
 * supported. The events they need would stay disabled, and a scan would never
 * find anything.
 */
static void btmt6765_fix_commands(struct sk_buff *skb)
{
	struct hci_rp_read_local_commands *rp = (void *)skb->data;

	if (skb->len < sizeof(*rp) || rp->status)
		return;

	rp->commands[26] |= 0x08;	/* LE Set Scan Enable */
	rp->commands[26] |= 0x10;	/* LE Create Connection */
	rp->commands[27] |= 0x04;	/* LE Connection Update */
	rp->commands[27] |= 0x20;	/* LE Read Remote Features */
}

static int btmt6765_recv_event(struct hci_dev *hdev, struct sk_buff *skb)
{
	const int hlen = sizeof(struct hci_event_hdr) +
			 sizeof(struct hci_ev_cmd_complete);
	struct hci_event_hdr *hdr = (void *)skb->data;
	struct hci_ev_cmd_complete *ev = (void *)(hdr + 1);

	if (skb->len > hlen && hdr->evt == HCI_EV_CMD_COMPLETE) {
		skb_pull(skb, hlen);
		switch (le16_to_cpu(ev->opcode)) {
		case HCI_OP_READ_LOCAL_EXT_FEATURES:
			btmt6765_fix_features(skb);
			break;
		case HCI_OP_READ_LOCAL_COMMANDS:
			btmt6765_fix_commands(skb);
			break;
		}
		skb_push(skb, hlen);
	}

	return hci_recv_frame(hdev, skb);
}

static const struct h4_recv_pkt btmt6765_recv_pkts[] = {
	{ H4_RECV_ACL,		.recv = hci_recv_frame },
	{ H4_RECV_SCO,		.recv = hci_recv_frame },
	{ H4_RECV_EVENT,	.recv = btmt6765_recv_event },
};

static void btmt6765_recv(void *priv, const u8 *data, size_t len)
{
	struct btmt6765 *bt = priv;

	bt->hdev->stat.byte_rx += len;
	bt->rx_skb = h4_recv_buf(&bt->hu, bt->rx_skb, data, len,
				 btmt6765_recv_pkts,
				 ARRAY_SIZE(btmt6765_recv_pkts));
	if (IS_ERR(bt->rx_skb)) {
		bt_dev_err(bt->hdev, "Frame reassembly failed (%ld)",
			   PTR_ERR(bt->rx_skb));
		bt->hdev->stat.err_rx++;
		bt->rx_skb = NULL;
	}
}

static void btmt6765_tx_work(struct work_struct *work)
{
	struct btmt6765 *bt = container_of(work, struct btmt6765, tx_work);
	struct hci_dev *hdev = bt->hdev;
	struct sk_buff *skb;
	int err;

	while ((skb = skb_dequeue(&bt->txq))) {
		err = mt6765_consys_bt_send(bt->consys, skb->data, skb->len);
		if (err) {
			bt_dev_err(hdev, "Failed to send (%d)", err);
			hdev->stat.err_tx++;
			kfree_skb(skb);
			continue;
		}

		hdev->stat.byte_tx += skb->len;
		switch (hci_skb_pkt_type(skb)) {
		case HCI_COMMAND_PKT:
			hdev->stat.cmd_tx++;
			break;
		case HCI_ACLDATA_PKT:
			hdev->stat.acl_tx++;
			break;
		case HCI_SCODATA_PKT:
			hdev->stat.sco_tx++;
			break;
		}
		kfree_skb(skb);
	}
}

static int btmt6765_open(struct hci_dev *hdev)
{
	struct btmt6765 *bt = hci_get_drvdata(hdev);

	return mt6765_consys_bt_open(bt->consys, btmt6765_recv, bt);
}

static int btmt6765_flush(struct hci_dev *hdev)
{
	struct btmt6765 *bt = hci_get_drvdata(hdev);

	skb_queue_purge(&bt->txq);

	return 0;
}

static int btmt6765_close(struct hci_dev *hdev)
{
	struct btmt6765 *bt = hci_get_drvdata(hdev);

	skb_queue_purge(&bt->txq);
	cancel_work_sync(&bt->tx_work);

	mt6765_consys_bt_close(bt->consys);

	kfree_skb(bt->rx_skb);
	bt->rx_skb = NULL;

	return 0;
}

/* Runs after every open, because the address is lost without power */
static int btmt6765_setup(struct hci_dev *hdev)
{
	const struct firmware *fw;
	bdaddr_t addr;
	int err;

	err = firmware_request_nowarn(&fw, BT_NVRAM, hdev->dev.parent);
	if (err) {
		bt_dev_warn(hdev, "No %s, using the default address", BT_NVRAM);
		return 0;
	}

	if (fw->size < sizeof(addr) || !is_valid_ether_addr(fw->data)) {
		bt_dev_warn(hdev, "No valid address in %s", BT_NVRAM);
	} else {
		baswap(&addr, (const bdaddr_t *)fw->data);
		err = btmtk_set_bdaddr(hdev, &addr);
	}
	release_firmware(fw);

	return err;
}

static int btmt6765_send_frame(struct hci_dev *hdev, struct sk_buff *skb)
{
	struct btmt6765 *bt = hci_get_drvdata(hdev);

	/* Prepend skb with frame type */
	memcpy(skb_push(skb, 1), &hci_skb_pkt_type(skb), 1);

	skb_queue_tail(&bt->txq, skb);
	schedule_work(&bt->tx_work);

	return 0;
}

static int btmt6765_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hci_dev *hdev;
	struct btmt6765 *bt;
	int err;

	bt = devm_kzalloc(dev, sizeof(*bt), GFP_KERNEL);
	if (!bt)
		return -ENOMEM;

	bt->consys = dev_get_drvdata(dev->parent);
	if (!bt->consys)
		return -ENODEV;

	INIT_WORK(&bt->tx_work, btmt6765_tx_work);
	skb_queue_head_init(&bt->txq);

	hdev = hci_alloc_dev();
	if (!hdev)
		return -ENOMEM;

	bt->hdev = hdev;
	bt->hu.hdev = hdev;
	platform_set_drvdata(pdev, bt);

	hdev->bus = HCI_UART;
	hci_set_drvdata(hdev, bt);
	SET_HCIDEV_DEV(hdev, dev);

	hdev->open = btmt6765_open;
	hdev->close = btmt6765_close;
	hdev->flush = btmt6765_flush;
	hdev->setup = btmt6765_setup;
	hdev->send = btmt6765_send_frame;
	hdev->set_bdaddr = btmtk_set_bdaddr;

	hdev->manufacturer = 70;
	hci_set_quirk(hdev, HCI_QUIRK_NON_PERSISTENT_SETUP);

	err = hci_register_dev(hdev);
	if (err < 0) {
		hci_free_dev(hdev);
		return dev_err_probe(dev, err,
				     "failed to register the HCI device\n");
	}

	return 0;
}

static void btmt6765_remove(struct platform_device *pdev)
{
	struct btmt6765 *bt = platform_get_drvdata(pdev);

	hci_unregister_dev(bt->hdev);
	hci_free_dev(bt->hdev);
}

static const struct of_device_id btmt6765_of_match[] = {
	{ .compatible = "mediatek,mt6765-bluetooth" },
	{ }
};
MODULE_DEVICE_TABLE(of, btmt6765_of_match);

static struct platform_driver btmt6765_driver = {
	.probe = btmt6765_probe,
	.remove = btmt6765_remove,
	.driver = {
		.name = "btmt6765",
		.of_match_table = btmt6765_of_match,
	},
};
module_platform_driver(btmt6765_driver);

MODULE_FIRMWARE(BT_NVRAM);
MODULE_DESCRIPTION("MediaTek MT6765 Bluetooth driver");
MODULE_LICENSE("GPL");
