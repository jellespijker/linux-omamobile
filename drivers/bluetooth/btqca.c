// SPDX-License-Identifier: GPL-2.0-only
/*
 *  Bluetooth supports for Qualcomm Atheros chips
 *
 *  Copyright (c) 2015 The Linux Foundation. All rights reserved.
 */
#include <linux/module.h>
#include <linux/crc32.h>
#include <linux/ctype.h>
#include <linux/hex.h>
#include <linux/firmware.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include <net/bluetooth/bluetooth.h>
#include <net/bluetooth/hci_core.h>

#include "btqca.h"

/* Bring-up parameters, described where they are defined */
static bool qca_tlv_reply_lenient;
static unsigned int qca_log_replies;

int qca_read_soc_version(struct hci_dev *hdev, struct qca_btsoc_version *ver,
			 enum qca_btsoc_type soc_type)
{
	struct sk_buff *skb;
	struct edl_event_hdr *edl;
	char cmd;
	int err = 0;
	u8 event_type = HCI_EV_VENDOR;
	u8 rlen = sizeof(*edl) + sizeof(*ver);
	u8 rtype = EDL_APP_VER_RES_EVT;

	bt_dev_dbg(hdev, "QCA Version Request");

	/* Unlike other SoC's sending version command response as payload to
	 * VSE event. WCN3991 sends version command response as a payload to
	 * command complete event.
	 */
	if (soc_type >= QCA_WCN3991) {
		event_type = 0;
		rlen += 1;
		rtype = EDL_PATCH_VER_REQ_CMD;
	}

	cmd = EDL_PATCH_VER_REQ_CMD;
	skb = __hci_cmd_sync_ev(hdev, EDL_PATCH_CMD_OPCODE, EDL_PATCH_CMD_LEN,
				&cmd, event_type, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "Reading QCA version information failed (%d)",
			   err);
		return err;
	}

	if (qca_log_replies || qca_tlv_reply_lenient)
		bt_dev_info(hdev, "QCA r0s: version reply (%u bytes): %*ph", skb->len,
			    (int)min_t(unsigned int, skb->len, 20), skb->data);

	/*
	 * tlv_reply_lenient: on the retry after a failed setup (run 3) the
	 * reply came with the Command Complete's own header still in front,
	 * "01 00 fc" (ncmd 1, opcode 0xfc00), then the expected parameters.
	 */
	if (qca_tlv_reply_lenient && soc_type >= QCA_WCN3991 &&
	    skb->len == rlen + 3 && skb->data[1] == 0x00 &&
	    skb->data[2] == 0xfc && skb->data[4] == rtype) {
		bt_dev_info(hdev, "QCA r0s: version reply carried its Command Complete header; removed");
		skb_pull(skb, 3);
	}

	/*
	 * tlv_reply_lenient: a WCN3991-or-newer reply longer than expected
	 * is taken as the stock HAL takes it (status byte, sub-opcode, then
	 * the fields at fixed offsets); a reply to an earlier patch segment
	 * (sub-opcode 0x1e) is never taken for a version.
	 */
	if (skb->len != rlen &&
	    !(qca_tlv_reply_lenient && soc_type >= QCA_WCN3991 &&
	      skb->len > rlen && skb->data[1] == rtype)) {
		bt_dev_err(hdev, "QCA Version size mismatch len %d", skb->len);
		if (skb->len >= 2 && skb->data[1] == EDL_PATCH_TLV_REQ_CMD)
			bt_dev_err(hdev, "QCA r0s: that is a reply to a patch segment, not to the version request");
		err = -EILSEQ;
		goto out;
	}

	edl = (struct edl_event_hdr *)(skb->data);

	if (edl->cresp != EDL_CMD_REQ_RES_EVT ||
	    edl->rtype != rtype) {
		bt_dev_err(hdev, "QCA Wrong packet received %d %d", edl->cresp,
			   edl->rtype);
		err = -EIO;
		goto out;
	}

	if (soc_type >= QCA_WCN3991)
		memcpy(ver, edl->data + 1, sizeof(*ver));
	else
		memcpy(ver, &edl->data, sizeof(*ver));

	bt_dev_info(hdev, "QCA Product ID   :0x%08x",
		    le32_to_cpu(ver->product_id));
	bt_dev_info(hdev, "QCA SOC Version  :0x%08x",
		    le32_to_cpu(ver->soc_id));
	bt_dev_info(hdev, "QCA ROM Version  :0x%08x",
		    le16_to_cpu(ver->rom_ver));
	bt_dev_info(hdev, "QCA Patch Version:0x%08x",
		    le16_to_cpu(ver->patch_ver));

	if (ver->soc_id == 0 || ver->rom_ver == 0)
		err = -EILSEQ;

out:
	kfree_skb(skb);
	if (err)
		bt_dev_err(hdev, "QCA Failed to get version (%d)", err);

	return err;
}
EXPORT_SYMBOL_GPL(qca_read_soc_version);

static int qca_read_fw_build_info(struct hci_dev *hdev)
{
	struct sk_buff *skb;
	struct edl_event_hdr *edl;
	char *build_label;
	char cmd;
	int build_lbl_len, err = 0;

	bt_dev_dbg(hdev, "QCA read fw build info");

	cmd = EDL_GET_BUILD_INFO_CMD;
	skb = __hci_cmd_sync_ev(hdev, EDL_PATCH_CMD_OPCODE, EDL_PATCH_CMD_LEN,
				&cmd, 0, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "Reading QCA fw build info failed (%d)",
			   err);
		return err;
	}

	if (skb->len < sizeof(*edl)) {
		err = -EILSEQ;
		goto out;
	}

	edl = (struct edl_event_hdr *)(skb->data);

	if (edl->cresp != EDL_CMD_REQ_RES_EVT ||
	    edl->rtype != EDL_GET_BUILD_INFO_CMD) {
		bt_dev_err(hdev, "QCA Wrong packet received %d %d", edl->cresp,
			   edl->rtype);
		err = -EIO;
		goto out;
	}

	if (skb->len < sizeof(*edl) + 1) {
		err = -EILSEQ;
		goto out;
	}

	build_lbl_len = edl->data[0];

	if (skb->len < sizeof(*edl) + 1 + build_lbl_len) {
		err = -EILSEQ;
		goto out;
	}

	build_label = kstrndup(&edl->data[1], build_lbl_len, GFP_KERNEL);
	if (!build_label) {
		err = -ENOMEM;
		goto out;
	}

	hci_set_fw_info(hdev, "%s", build_label);

	bt_dev_info(hdev, "QCA FW build version: %s", build_label);

	kfree(build_label);
out:
	kfree_skb(skb);
	return err;
}

static int qca_send_patch_config_cmd(struct hci_dev *hdev)
{
	const u8 cmd[] = { EDL_PATCH_CONFIG_CMD, 0x01, 0, 0, 0 };
	struct sk_buff *skb;
	struct edl_event_hdr *edl;
	int err;

	bt_dev_dbg(hdev, "QCA Patch config");

	skb = __hci_cmd_sync_ev(hdev, EDL_PATCH_CMD_OPCODE, sizeof(cmd),
				cmd, 0, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "Sending QCA Patch config failed (%d)", err);
		return err;
	}

	if (skb->len != 2) {
		bt_dev_err(hdev, "QCA Patch config cmd size mismatch len %d", skb->len);
		err = -EILSEQ;
		goto out;
	}

	edl = (struct edl_event_hdr *)(skb->data);

	if (edl->cresp != EDL_PATCH_CONFIG_RES_EVT || edl->rtype != EDL_PATCH_CONFIG_CMD) {
		bt_dev_err(hdev, "QCA Wrong packet received %d %d", edl->cresp,
			   edl->rtype);
		err = -EIO;
		goto out;
	}

	err = 0;

out:
	kfree_skb(skb);
	return err;
}

static int qca_read_fw_board_id(struct hci_dev *hdev, u16 *bid)
{
	u8 cmd;
	struct sk_buff *skb;
	struct edl_event_hdr *edl;
	int err = 0;

	cmd = EDL_GET_BID_REQ_CMD;
	skb = __hci_cmd_sync_ev(hdev, EDL_PATCH_CMD_OPCODE, EDL_PATCH_CMD_LEN,
				&cmd, 0, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "Reading QCA board ID failed (%d)", err);
		return err;
	}

	edl = skb_pull_data(skb, sizeof(*edl));
	if (!edl) {
		bt_dev_err(hdev, "QCA read board ID with no header");
		err = -EILSEQ;
		goto out;
	}

	if (qca_log_replies || qca_tlv_reply_lenient)
		bt_dev_info(hdev, "QCA r0s: board ID reply (%u bytes after cresp/rtype): %02x %02x %*ph",
			    skb->len, edl->cresp, edl->rtype,
			    (int)min_t(unsigned int, skb->len, 8), skb->data);

	if (edl->cresp != EDL_CMD_REQ_RES_EVT ||
	    edl->rtype != EDL_GET_BID_REQ_CMD) {
		bt_dev_err(hdev, "QCA Wrong packet: %d %d", edl->cresp, edl->rtype);
		if (edl->rtype == EDL_PATCH_TLV_REQ_CMD)
			bt_dev_err(hdev, "QCA r0s: that is a reply to a patch segment, not to the board ID request");
		err = -EIO;
		goto out;
	}

	if (skb->len < 3) {
		err = -EILSEQ;
		goto out;
	}

	*bid = (edl->data[1] << 8) + edl->data[2];
	bt_dev_dbg(hdev, "%s: bid = %x", __func__, *bid);
	if (qca_log_replies || qca_tlv_reply_lenient)
		bt_dev_info(hdev, "QCA r0s: board ID 0x%04x", *bid);

out:
	kfree_skb(skb);
	return err;
}

int qca_send_pre_shutdown_cmd(struct hci_dev *hdev)
{
	struct sk_buff *skb;
	int err;

	bt_dev_dbg(hdev, "QCA pre shutdown cmd");

	skb = __hci_cmd_sync_ev(hdev, QCA_PRE_SHUTDOWN_CMD, 0,
				NULL, HCI_EV_CMD_COMPLETE, HCI_INIT_TIMEOUT);

	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "QCA preshutdown_cmd failed (%d)", err);
		return err;
	}

	kfree_skb(skb);

	return 0;
}
EXPORT_SYMBOL_GPL(qca_send_pre_shutdown_cmd);

static bool qca_filename_has_extension(const char *filename)
{
	const char *suffix = strrchr(filename, '.');

	/* File extensions require a dot, but not as the first or last character */
	if (!suffix || suffix == filename || *(suffix + 1) == '\0')
		return 0;

	/* Avoid matching directories with names that look like files with extensions */
	return !strchr(suffix, '/');
}

static bool qca_get_alt_nvm_file(char *filename, size_t max_size)
{
	char fwname[64];
	const char *suffix;

	/* nvm file name has an extension, replace with .bin */
	if (qca_filename_has_extension(filename)) {
		suffix = strrchr(filename, '.');
		strscpy(fwname, filename, suffix - filename + 1);
		snprintf(fwname + (suffix - filename),
		       sizeof(fwname) - (suffix - filename), ".bin");
		/* If nvm file is already the default one, return false to skip the retry. */
		if (strcmp(fwname, filename) == 0)
			return false;

		snprintf(filename, max_size, "%s", fwname);
		return true;
	}
	return false;
}

static bool qca_ack_each_segment;
module_param_named(ack_each_segment, qca_ack_each_segment, bool, 0644);
MODULE_PARM_DESC(ack_each_segment, "wait for the controller's reply to every patch segment (bring-up)");

/*
 * Bring-up: send the patch in smaller segments than the 243 bytes the
 * protocol allows, and wait after each one that is not acknowledged. With
 * both set every packet is short and has left the UART before the next one
 * is queued, and a monitor shows after which segment the controller answers.
 */
static unsigned int qca_seg_size;
module_param_named(seg_size, qca_seg_size, uint, 0644);
MODULE_PARM_DESC(seg_size, "patch segment size, 1 to 243 bytes, 0 for 243 (bring-up)");

static unsigned int qca_seg_delay_ms;
module_param_named(seg_delay_ms, qca_seg_delay_ms, uint, 0644);
MODULE_PARM_DESC(seg_delay_ms, "wait after each unacknowledged patch segment, in ms (bring-up)");

/*
 * Bring-up (Galaxy S22, QCA6490 = WCN6855 2.1 over UART).
 *
 * The controller answers a patch segment with a Command Complete for
 * 0xfc00 whose parameters are three bytes, "00 1e 03", where this driver
 * expects two ("00 1e") for a WCN3991 or newer and fails the download with
 * "QCA TLV response size mismatch".
 *
 * Samsung's Bluetooth HAL for this phone (PatchDLManager in
 * android.hardware.bluetooth@1.0-impl-qti.so on the vendor partition)
 * parses such a reply differently: once the version reply has come as a
 * Command Complete (it then sets its "unified HCI" flag), it reads the
 * status of a TLV download (sub-opcode 0x1e) from the Command Complete's
 * own status byte, the first parameter, and ignores what follows. The
 * third byte is read as a status only in the Vendor Specific Event layout
 * (cresp, rtype, status), where 0x03 is the HAL's SIGNATURE_ERROR. In the
 * Command Complete layout the extra byte sits where the version reply has
 * its unexplained byte before the product ID, which this driver skips too
 * (qca_read_soc_version(), "edl->data + 1").
 *
 * tlv_reply_lenient=1 accepts such a reply as the HAL does. Whether the
 * patch really took is then shown by the patch version the controller
 * reports afterwards (reread_version).
 */
module_param_named(tlv_reply_lenient, qca_tlv_reply_lenient, bool, 0644);
MODULE_PARM_DESC(tlv_reply_lenient,
		 "accept a longer TLV segment Command Complete whose status is 0, as the stock HAL does (bring-up)");

module_param_named(log_replies, qca_log_replies, uint, 0644);
MODULE_PARM_DESC(log_replies,
		 "log the raw reply of the first N acknowledged patch segments and of the last one (bring-up)");

static int qca_patch_config = -1;
module_param_named(patch_config, qca_patch_config, int, 0644);
MODULE_PARM_DESC(patch_config,
		 "send EDL patch config (0x28) with this 32-bit value before a WCN6855 patch download, -1 to not send it (bring-up)");

/*
 * Bring-up: the r0s controller answers segments 0..N-2 at once and the
 * last one not within the core's 2 s command timer ("command 0xfc00 tx
 * timeout", run 2 on 2026-12-05); the core then cancels the wait. The
 * stock HAL sends the last segment of a download-mode-3 file and reads one
 * event after it with no 2 s limit (TlvDnldReq: the last segment sets the
 * "read a reply" flag that HciSendVsCmd honours). With this set, under
 * tlv_reply_lenient, the last segment is sent without the core's wait and
 * timer, the driver sleeps this long for the controller to check and
 * apply the patch, and the version read that follows shows the outcome
 * (a late segment reply taken for it is reported as such). 0: as before.
 */
static unsigned int qca_last_seg_wait_ms;
module_param_named(last_seg_wait_ms, qca_last_seg_wait_ms, uint, 0644);
MODULE_PARM_DESC(last_seg_wait_ms,
		 "with tlv_reply_lenient: send the last patch segment without waiting for its reply and sleep this long, in ms (bring-up)");

/*
 * Set while waiting after the last segment; hci_qca logs the events it
 * receives then and sets qca_r0s_vse_seen on a vendor event. The r0s
 * controller sends "ff 05 00 00 00 13 01" about 140 ms after the last
 * segment of the patch and of the NVM (runs 3, 2026-12-05); the wait ends
 * 50 ms after it.
 */
bool qca_r0s_watch_events;
EXPORT_SYMBOL_GPL(qca_r0s_watch_events);
bool qca_r0s_vse_seen;
EXPORT_SYMBOL_GPL(qca_r0s_vse_seen);

/*
 * Bring-up: NVM tag 17 (HCI transport) byte 0. The driver sets bit 7
 * (software in-band sleep) on every controller; the stock r0s NVM
 * (hpnv21.bab) has 0x15 there, and stock Android uses the BT_WAKE/HOST_WAKE
 * GPIOs for sleep (btpower.c, BT_LPM), not in-band sleep. 0 keeps the
 * file's byte; -1 is the driver's behaviour. Pair with hci_uart ibs_off=1.
 */
static int qca_nvm_ibs = -1;
module_param_named(nvm_ibs, qca_nvm_ibs, int, 0644);
MODULE_PARM_DESC(nvm_ibs,
		 "NVM tag 17 in-band sleep bit: -1 set it (default), 0 leave the file's byte (bring-up)");

/*
 * Bring-up: with tlv_reply_lenient on WCN6855, send the stock HAL's
 * commands between the NVM and HCI_Reset, in its order (SocInit):
 * GetBuildInfoReq (0xfc00 20), GetAddOnFeatureList (0xfc1d), GetOTPBytesInfo
 * (0xfc09 00 0a), each waited for as the HAL does once a download has set
 * its "read a reply" flag, then EnableControllerLog (0xfc17 00 00, no
 * wait). DisableInternalLdo (0xfc0c 32) only runs on stock with an
 * external LDO and EnableEnhControllerLog only on some products with an
 * unlocked boot state; both are left out. Every event is logged.
 */
static bool qca_stock_post_nvm;
module_param_named(stock_post_nvm, qca_stock_post_nvm, bool, 0644);
MODULE_PARM_DESC(stock_post_nvm,
		 "with tlv_reply_lenient on WCN6855: the stock HAL's commands between the NVM and HCI_Reset (bring-up)");

/*
 * Bring-up: the r0s controller answers the first command after the NVM
 * download once ("0e 07 01 00 fc 10 ff 13 01": status 0x10, which the core
 * turns into -ETIMEDOUT at once) and then nothing (runs 5A/5B). One
 * suspect is the baud rate in NVM tag 17: stock switches to 3.2 Mbaud
 * before the download and its NVM says 0x11 (3.2 Mbaud); this driver
 * writes its own rate there (0x00, 115200 here).
 *
 * nvm_baud: write this code into tag 17 byte 1 instead (0x11 stock's
 * 3.2 Mbaud, 0x0e 3 Mbaud); -1 is the driver's behaviour.
 * post_nvm_probe: after the NVM, read the version at the current host
 * speed; without an answer and with nvm_baud set, switch the host UART to
 * that code's speed (the Exynos UART stops at 3 Mbaud) and read it again;
 * keep the speed that answered, else go back.
 */
static int qca_nvm_baud = -1;
module_param_named(nvm_baud, qca_nvm_baud, int, 0644);
MODULE_PARM_DESC(nvm_baud, "baud code written into NVM tag 17, -1 the operating rate (bring-up)");

static bool qca_post_nvm_probe;
module_param_named(post_nvm_probe, qca_post_nvm_probe, bool, 0644);
MODULE_PARM_DESC(post_nvm_probe,
		 "after the NVM, probe the controller with a version read at the current and at the NVM speed (bring-up)");

unsigned int (*qca_r0s_host_baud)(struct hci_dev *hdev, unsigned int speed);
EXPORT_SYMBOL_GPL(qca_r0s_host_baud);

static unsigned int qca_r0s_baud_of(int code)
{
	static const unsigned int rates[] = {
		[QCA_BAUDRATE_115200] = 115200, [QCA_BAUDRATE_57600] = 57600,
		[QCA_BAUDRATE_38400] = 38400, [QCA_BAUDRATE_19200] = 19200,
		[QCA_BAUDRATE_9600] = 9600, [QCA_BAUDRATE_230400] = 230400,
		[QCA_BAUDRATE_250000] = 250000, [QCA_BAUDRATE_460800] = 460800,
		[QCA_BAUDRATE_500000] = 500000, [QCA_BAUDRATE_720000] = 720000,
		[QCA_BAUDRATE_921600] = 921600, [QCA_BAUDRATE_1000000] = 1000000,
		[QCA_BAUDRATE_1250000] = 1250000, [QCA_BAUDRATE_2000000] = 2000000,
		[QCA_BAUDRATE_3000000] = 3000000, [QCA_BAUDRATE_4000000] = 4000000,
		[QCA_BAUDRATE_1600000] = 1600000, [QCA_BAUDRATE_3200000] = 3200000,
		[QCA_BAUDRATE_3500000] = 3500000,
	};

	if (code < 0 || code >= ARRAY_SIZE(rates))
		return 0;
	return rates[code];
}

/*
 * Bring-up, runs 5A-6A: after the NVM the controller answers a version
 * read (EDL 0x19), answers the next vendor command with
 * "0e 07 01 00 fc 10 ff 13 01" (GetBuildInfoReq) or nothing (0xfc17), and
 * then nothing at all.
 *
 * post_nvm_reset: right after the NVM (and the probe), send HCI_Reset
 * before any vendor command, log what comes back, and go on.
 * stock_order: follow the stock SocInit more closely around the downloads:
 * no extra version read after the patch (use reread_version=0 or 1) but
 * the stock GetBoardIdReq (EDL 0x23) there, as DownloadTlvFile does; and
 * no 0xfc17 after the NVM: stock sends EnableControllerLog only for its
 * SoC type 2 and otherwise EnableEnhControllerLog, which is off on most
 * products.
 */
static bool qca_post_nvm_reset;
module_param_named(post_nvm_reset, qca_post_nvm_reset, bool, 0644);
MODULE_PARM_DESC(post_nvm_reset, "send HCI_Reset first after the NVM (bring-up)");

static bool qca_stock_order;
module_param_named(stock_order, qca_stock_order, bool, 0644);
MODULE_PARM_DESC(stock_order,
		 "with tlv_reply_lenient: board ID read after the patch, no 0xfc17 after the NVM (bring-up)");

/*
 * Bring-up, run 7A: after the NVM exactly one command is answered (the
 * version read), then the controller sends nothing at all (rx counter
 * flat, no framing errors) while our bytes go out. One explanation: it
 * restarts into the patched firmware after that and comes up at another
 * speed. post_nvm_scan="115200,3000000,..." waits post_nvm_scan_pause_ms
 * after the probe, then for each speed switches the host UART and reads
 * the version; it stays at the first speed that answers, else goes back.
 */
static char *qca_post_nvm_scan;
module_param_named(post_nvm_scan, qca_post_nvm_scan, charp, 0444);
MODULE_PARM_DESC(post_nvm_scan,
		 "after the NVM, read the version at each of these host speeds (comma separated) (bring-up)");

static unsigned int qca_post_nvm_scan_pause_ms = 300;
module_param_named(post_nvm_scan_pause_ms, qca_post_nvm_scan_pause_ms, uint, 0644);
MODULE_PARM_DESC(post_nvm_scan_pause_ms, "pause before the speed scan, in ms (bring-up)");

/*
 * Bring-up: the stock HAL rewrites two NVM tags for this chip family
 * (PatchDLManager::UpdateNewNvmFormat, used when the product ID is above
 * 0x0a): tag 17 byte 1 to its UART speed, and tag 27 (sleep) to
 * out-of-band sleep: byte 1 = 3, bytes 5-8 = 01 01 09 08 ("OOB enabled
 * SLEEP_EN: 1, BT_WAKE: 9, HOST_WAKE: 8", the chip's GPIOs wired to the
 * AP's BT_WAKE and HOST_WAKE). The driver instead only sets byte 0 bit 0,
 * leaving the file's in-band sleep (byte 1 = 1). nvm_stock_sleep=1 writes
 * stock's tag 27; pair with nvm_ibs=0 and hci_uart ibs_off=1. BT_WAKE is
 * held at "awake" by the board's pin state.
 */
static bool qca_nvm_stock_sleep;
module_param_named(nvm_stock_sleep, qca_nvm_stock_sleep, bool, 0644);
MODULE_PARM_DESC(nvm_stock_sleep,
		 "NVM tag 27 as the stock HAL writes it: out-of-band sleep on chip GPIOs 9/8 (bring-up)");

/*
 * Bring-up, runs 6A-9C: after the patch download the controller answers
 * the EDL version read but answers board ID (0x23) and build info (0x20)
 * with status 0x10 at once, and ignores HCI_Reset. pre_patch_probe=1 sends
 * the same commands (board ID, build info, HCI_Read_Local_Version) before
 * the download, to tell whether the ROM answers them at all.
 */
static bool qca_pre_patch_probe;
module_param_named(pre_patch_probe, qca_pre_patch_probe, bool, 0644);
MODULE_PARM_DESC(pre_patch_probe,
		 "before the patch download, send board ID, build info and HCI_Read_Local_Version (bring-up)");

/*
 * Bring-up: byte overrides for NVM tags, "tag:offset=value[,...]" (decimal
 * or 0x), applied to the tag's data after the driver's own changes. The
 * stock HAL applies the board's /vendor/firmware/bt_nvm_loading.xml to the
 * NVM the same way (PatchDLManager::ReadTlvInfo, UpdateNvmFromXML) before
 * it sends it; on r0s that changes tag 36, "External Power Configuration",
 * among RF settings.
 */
static char *qca_nvm_patch;
module_param_named(nvm_patch, qca_nvm_patch, charp, 0444);
MODULE_PARM_DESC(nvm_patch, "NVM byte overrides, tag:offset=value[,...] (bring-up)");

/*
 * nvm_patch_file: the same overrides from a file under qca/ (one or more
 * "tag:offset=value" per line or comma separated; '#' starts a comment
 * line), e.g. converted from the board's bt_nvm_loading.xml. Loaded for
 * every NVM download. nvm_dump: log the NVM as sent, 32 bytes a line.
 * The CRC32 (zlib's) of the NVM as sent is logged whenever either is set.
 */
static char *qca_nvm_patch_file;
module_param_named(nvm_patch_file, qca_nvm_patch_file, charp, 0444);
MODULE_PARM_DESC(nvm_patch_file, "file under qca/ with NVM byte overrides (bring-up)");

static bool qca_nvm_dump;
module_param_named(nvm_dump, qca_nvm_dump, bool, 0644);
MODULE_PARM_DESC(nvm_dump, "log the NVM as sent (bring-up)");

/* Contents of nvm_patch_file during an NVM download */
static char *qca_r0s_nvm_patch_text;

static void qca_r0s_nvm_patch_list(struct hci_dev *hdev, const char *src,
				   u16 tag_id, u16 tag_len, u8 *data)
{
	unsigned int changed = 0, same = 0;
	char *list, *p, *tok;

	if (!src || !*src)
		return;
	list = kstrdup(src, GFP_KERNEL);
	if (!list)
		return;

	p = list;
	while ((tok = strsep(&p, ",\n"))) {
		unsigned int tag, off, val;

		tok = strim(tok);
		if (!*tok || *tok == '#')
			continue;
		if (sscanf(tok, "%i:%i=%i", &tag, &off, &val) != 3) {
			bt_dev_err(hdev, "QCA r0s: NVM override \"%s\" not understood", tok);
			continue;
		}
		if (tag != tag_id)
			continue;
		if (off >= tag_len || val > 0xff) {
			bt_dev_err(hdev, "QCA r0s: NVM tag %u offset %u out of range (length %u)",
				   tag, off, tag_len);
			continue;
		}
		if (data[off] == val) {
			same++;
			continue;
		}
		if (changed < 16)
			bt_dev_info(hdev, "QCA r0s: NVM tag %u byte %u: 0x%02x -> 0x%02x",
				    tag, off, data[off], val);
		data[off] = val;
		changed++;
	}
	kfree(list);

	if (changed || same)
		bt_dev_info(hdev, "QCA r0s: NVM tag %u: %u bytes changed, %u already as asked",
			    tag_id, changed, same);
}

static void qca_r0s_nvm_patch_tag(struct hci_dev *hdev, u16 tag_id,
				  u16 tag_len, u8 *data)
{
	qca_r0s_nvm_patch_list(hdev, qca_nvm_patch, tag_id, tag_len, data);
	qca_r0s_nvm_patch_list(hdev, qca_r0s_nvm_patch_text, tag_id, tag_len,
			       data);
}

static void qca_r0s_nvm_load_patch_file(struct hci_dev *hdev)
{
	const struct firmware *fw;
	char name[64];

	if (!qca_nvm_patch_file || !*qca_nvm_patch_file)
		return;
	snprintf(name, sizeof(name), "qca/%s", qca_nvm_patch_file);
	if (request_firmware(&fw, name, &hdev->dev)) {
		bt_dev_err(hdev, "QCA r0s: no NVM patch file %s", name);
		return;
	}
	qca_r0s_nvm_patch_text = kmemdup_nul(fw->data, fw->size, GFP_KERNEL);
	bt_dev_info(hdev, "QCA r0s: NVM patch file %s, %zu bytes", name,
		    fw->size);
	release_firmware(fw);
}

/*
 * Bring-up: the stock HAL writes the phone's Bluetooth address into NVM
 * tag 2 (PatchDLManager::ReadTlvInfo, from BluetoothAddress::
 * GetLocalAddress, i.e. /mnt/vendor/efs/bluetooth/bt_addr), least
 * significant byte first. nvm_bdaddr_file=<name under qca/> holds it as
 * text, "AA:BB:CC:DD:EE:FF" or 12 hex digits, most significant first. The
 * address is identifying: it is never logged, only that it was written.
 */
static char *qca_nvm_bdaddr_file;
module_param_named(nvm_bdaddr_file, qca_nvm_bdaddr_file, charp, 0444);
MODULE_PARM_DESC(nvm_bdaddr_file, "file under qca/ with the address for NVM tag 2 (bring-up)");

static u8 qca_r0s_bdaddr[6];
static bool qca_r0s_bdaddr_valid;

static void qca_r0s_load_bdaddr(struct hci_dev *hdev)
{
	const struct firmware *fw;
	char name[64], hex[13];
	unsigned int i, n = 0;

	qca_r0s_bdaddr_valid = false;
	if (!qca_nvm_bdaddr_file || !*qca_nvm_bdaddr_file)
		return;
	snprintf(name, sizeof(name), "qca/%s", qca_nvm_bdaddr_file);
	if (request_firmware(&fw, name, &hdev->dev)) {
		bt_dev_err(hdev, "QCA r0s: no address file %s", name);
		return;
	}
	for (i = 0; i < fw->size && n < 12; i++)
		if (isxdigit(fw->data[i]))
			hex[n++] = fw->data[i];
	hex[n] = 0;
	release_firmware(fw);

	/* hex is most significant first; tag 2 wants least significant first */
	if (n != 12 || hex2bin(qca_r0s_bdaddr, hex, 6)) {
		bt_dev_err(hdev, "QCA r0s: address file %s not understood", name);
		return;
	}
	for (i = 0; i < 3; i++)
		swap(qca_r0s_bdaddr[i], qca_r0s_bdaddr[5 - i]);
	qca_r0s_bdaddr_valid = true;
	memzero_explicit(hex, sizeof(hex));
}

/*
 * Bring-up, from a stock Android trace (2026-12-05): after SetBaudRateReq
 * to 3.2 Mbaud the stock HAL sends the 806 patch segments of a mode-3 file
 * without reading anything (0.62 s) and reads one event after the last; the
 * controller only answers that one. At 115200 without the speed change
 * this controller answered every segment with "00 1e 03", and at 3 Mbaud
 * (run 9B) it did not answer segment 0, which the lenient mode waited for.
 * honour_dnld_mode=1 keeps the file's download mode under
 * tlv_reply_lenient (the last segment still goes through last_seg_wait_ms).
 */
static bool qca_honour_dnld_mode;
module_param_named(honour_dnld_mode, qca_honour_dnld_mode, bool, 0644);
MODULE_PARM_DESC(honour_dnld_mode,
		 "with tlv_reply_lenient: do not wait for replies the file's download mode says do not come (bring-up)");

static unsigned int qca_reread_version;
module_param_named(reread_version, qca_reread_version, uint, 0644);
MODULE_PARM_DESC(reread_version,
		 "read the controller version again: 1 after setup, 2 also after the patch download (bring-up)");

static char *qca_rampatch_override;
module_param_named(rampatch, qca_rampatch_override, charp, 0444);
MODULE_PARM_DESC(rampatch, "patch file under qca/ to use instead of the default name (bring-up)");

static char *qca_nvm_override;
module_param_named(nvm, qca_nvm_override, charp, 0444);
MODULE_PARM_DESC(nvm, "NVM file under qca/ to use instead of the default name (bring-up)");

/* State of the download in progress, for the bring-up logging above */
static unsigned int qca_dl_seg_idx;
static unsigned int qca_dl_extra_count;
static int qca_dl_extra_last = -1;

/*
 * Status names of DownloadAndCmdExeStatus() in the stock HAL, by value
 * (its jump table; 0x00 is success). For log lines only.
 */
static const char *qca_stock_status_name(u8 status)
{
	static const char *const names[] = {
		[0x00] = "success",
		[0x01] = "patch length",
		[0x02] = "patch version",
		[0x03] = "SIGNATURE_ERROR",
		[0x04] = "NO_MEMORY_ERROR",
		[0x05] = "NVM_TAG_ERROR",
		[0x06] = "NVM_LENGTH_ERROR",
		[0x07] = "BT_MODE_ERRO",
		[0x0e] = "UNKOWN_ERROR",
		[0x10] = "TYPE_ERROR",
		[0x11] = "IMAGE_TYPE_ERROR",
		[0x13] = "CRC_ERROR",
		[0x14] = "ID_ERROR",
		[0x15] = "WRONG_VER_ERROR",
		[0x16] = "SMALL_VER_ERROR",
		[0x17] = "REGION_ERROR",
		[0x18] = "NO_PATCH_ERROR",
		[0x19] = "WRONG_ANTI_ROLLBACK_ERROR",
		[0x20] = "OTP_WR_ERROR",
		[0x21] = "INVALID_PATCH_PER_OTP_ERROR",
		[0x22] = "INVALID_PATCH_HEADER_ERROR",
		[0x23] = "INVALID_RSA_KEY_ERROR",
		[0x24] = "INVALID_RSA_SIGNATURE_ERROR",
		[0x25] = "INVALID_SERIAL_NUMBER_ERROR",
	};

	if (status < ARRAY_SIZE(names) && names[status])
		return names[status];

	return "undefined";
}

/*
 * Bring-up: EDL patch config with a chosen value. The stock HAL sends this
 * 9-byte frame, 01 00 fc 05 28 <le32 value>, from the property
 * persist.vendor.bluetooth.patch_config (default "0x01"), but only before
 * an ELF patch, not before a TLV one like hpbtfw21.tlv.
 */
static int qca_send_patch_config_val(struct hci_dev *hdev, u32 val)
{
	u8 cmd[5] = { EDL_PATCH_CONFIG_CMD };
	struct sk_buff *skb;
	int err = 0;

	put_unaligned_le32(val, cmd + 1);
	bt_dev_info(hdev, "QCA r0s: sending patch config %*ph", (int)sizeof(cmd), cmd);

	skb = __hci_cmd_sync_ev(hdev, EDL_PATCH_CMD_OPCODE, sizeof(cmd), cmd, 0,
				HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "QCA r0s: patch config got no reply (%d)", err);
		return err;
	}

	bt_dev_info(hdev, "QCA r0s: patch config reply (%u bytes): %*ph", skb->len,
		    (int)min_t(unsigned int, skb->len, 16), skb->data);
	if (skb->len < 2 || skb->data[0] || skb->data[1] != EDL_PATCH_CONFIG_CMD)
		err = -EIO;

	kfree_skb(skb);
	return err;
}

static int qca_tlv_check_data(struct hci_dev *hdev,
			       struct qca_fw_config *config,
			       u8 *fw_data, size_t fw_size,
			       enum qca_btsoc_type soc_type)
{
	const u8 *data;
	u32 type_len;
	u16 tag_id, tag_len;
	int idx, length;
	struct tlv_type_hdr *tlv;
	struct tlv_type_patch *tlv_patch;
	struct tlv_type_nvm *tlv_nvm;
	uint8_t nvm_baud_rate = config->user_baud_rate;
	u8 type;

	config->dnld_mode = QCA_SKIP_EVT_NONE;
	config->dnld_type = QCA_SKIP_EVT_NONE;

	switch (config->type) {
	case ELF_TYPE_PATCH:
		if (fw_size < 7)
			return -EINVAL;

		/* r0s bring-up: ack_each_segment=1 waits for every segment */
		if (!qca_ack_each_segment) {
			config->dnld_mode = QCA_SKIP_EVT_VSE_CC;
			config->dnld_type = QCA_SKIP_EVT_VSE_CC;
		}

		bt_dev_dbg(hdev, "File Class        : 0x%x", fw_data[4]);
		bt_dev_dbg(hdev, "Data Encoding     : 0x%x", fw_data[5]);
		bt_dev_dbg(hdev, "File version      : 0x%x", fw_data[6]);
		break;
	case TLV_TYPE_PATCH:
		if (fw_size < sizeof(struct tlv_type_hdr) + sizeof(struct tlv_type_patch))
			return -EINVAL;

		tlv = (struct tlv_type_hdr *)fw_data;
		type_len = le32_to_cpu(tlv->type_len);
		tlv_patch = (struct tlv_type_patch *)tlv->data;

		/* For Rome version 1.1 to 3.1, all segment commands
		 * are acked by a vendor specific event (VSE).
		 * For Rome >= 3.2, the download mode field indicates
		 * if VSE is skipped by the controller.
		 * In case VSE is skipped, only the last segment is acked.
		 */
		config->dnld_mode = tlv_patch->download_mode;
		config->dnld_type = config->dnld_mode;
		if (qca_ack_each_segment) {
			config->dnld_mode = QCA_SKIP_EVT_NONE;
			config->dnld_type = QCA_SKIP_EVT_NONE;
		}

		BT_DBG("TLV Type\t\t : 0x%x", type_len & 0x000000ff);
		BT_DBG("Total Length           : %d bytes",
		       le32_to_cpu(tlv_patch->total_size));
		BT_DBG("Patch Data Length      : %d bytes",
		       le32_to_cpu(tlv_patch->data_length));
		BT_DBG("Signing Format Version : 0x%x",
		       tlv_patch->format_version);
		BT_DBG("Signature Algorithm    : 0x%x",
		       tlv_patch->signature);
		BT_DBG("Download mode          : 0x%x",
		       tlv_patch->download_mode);
		BT_DBG("Reserved               : 0x%x",
		       tlv_patch->reserved1);
		BT_DBG("Product ID             : 0x%04x",
		       le16_to_cpu(tlv_patch->product_id));
		BT_DBG("Rom Build Version      : 0x%04x",
		       le16_to_cpu(tlv_patch->rom_build));
		BT_DBG("Patch Version          : 0x%04x",
		       le16_to_cpu(tlv_patch->patch_version));
		BT_DBG("Reserved               : 0x%x",
		       le16_to_cpu(tlv_patch->reserved2));
		BT_DBG("Patch Entry Address    : 0x%x",
		       le32_to_cpu(tlv_patch->entry));
		break;

	case TLV_TYPE_NVM:
		if (fw_size < sizeof(struct tlv_type_hdr))
			return -EINVAL;

		tlv = (struct tlv_type_hdr *)fw_data;

		type_len = le32_to_cpu(tlv->type_len);
		length = type_len >> 8;
		type = type_len & 0xff;

		/* Some NVM files have more than one set of tags, only parse
		 * the first set when it has type 2 for now. When there is
		 * more than one set there is an enclosing header of type 4.
		 */
		if (type == 4) {
			if (fw_size < 2 * sizeof(struct tlv_type_hdr))
				return -EINVAL;

			tlv++;

			type_len = le32_to_cpu(tlv->type_len);
			length = type_len >> 8;
			type = type_len & 0xff;
		}

		BT_DBG("TLV Type\t\t : 0x%x", type);
		BT_DBG("Length\t\t : %d bytes", length);

		if (type != 2)
			break;

		if (fw_size < length + (tlv->data - fw_data))
			return -EINVAL;

		idx = 0;
		data = tlv->data;
		while (idx + sizeof(struct tlv_type_nvm) <= length) {
			tlv_nvm = (struct tlv_type_nvm *)(data + idx);

			tag_id = le16_to_cpu(tlv_nvm->tag_id);
			tag_len = le16_to_cpu(tlv_nvm->tag_len);

			if (length < idx + sizeof(struct tlv_type_nvm) + tag_len)
				return -EINVAL;

			/* Update NVM tags as needed */
			switch (tag_id) {
			case EDL_TAG_ID_BD_ADDR:
				if (tag_len != sizeof(bdaddr_t))
					return -EINVAL;

				if (qca_r0s_bdaddr_valid) {
					memcpy(tlv_nvm->data, qca_r0s_bdaddr, 6);
					bt_dev_info(hdev, "QCA r0s: NVM tag 2 written: 6 bytes");
				}

				memcpy(&config->bdaddr, tlv_nvm->data, sizeof(bdaddr_t));

				break;

			case EDL_TAG_ID_HCI:
				if (tag_len < 3)
					return -EINVAL;

				/* HCI transport layer parameters
				 * enabling software inband sleep
				 * onto controller side.
				 */
				if (qca_nvm_ibs < 0)
					tlv_nvm->data[0] |= 0x80;

				/* UART Baud Rate */
				if (qca_tlv_reply_lenient || qca_nvm_ibs >= 0)
					bt_dev_info(hdev, "QCA r0s: NVM tag 17 file %*ph, baud byte set to 0x%02x, in-band sleep bit %s",
						    (int)min_t(int, tag_len, 6),
						    tlv_nvm->data, nvm_baud_rate,
						    qca_nvm_ibs < 0 ? "set" : "as in the file");
				if (qca_nvm_baud >= 0) {
					bt_dev_info(hdev, "QCA r0s: NVM baud byte 0x%02x (nvm_baud) instead of 0x%02x",
						    qca_nvm_baud, nvm_baud_rate);
					nvm_baud_rate = qca_nvm_baud;
				}
				if (soc_type >= QCA_WCN3991)
					tlv_nvm->data[1] = nvm_baud_rate;
				else
					tlv_nvm->data[2] = nvm_baud_rate;

				break;

			case EDL_TAG_ID_DEEP_SLEEP:
				if (tag_len < 1)
					return -EINVAL;

				/* Sleep enable mask
				 * enabling deep sleep feature on controller.
				 */
				tlv_nvm->data[0] |= 0x01;

				if (qca_nvm_stock_sleep && tag_len >= 9) {
					bt_dev_info(hdev, "QCA r0s: NVM tag 27 file %*ph",
						    (int)min_t(int, tag_len, 11), tlv_nvm->data);
					tlv_nvm->data[1] = 0x03;
					tlv_nvm->data[5] = 0x01;
					tlv_nvm->data[6] = 0x01;
					tlv_nvm->data[7] = 0x09;
					tlv_nvm->data[8] = 0x08;
					bt_dev_info(hdev, "QCA r0s: NVM tag 27 now %*ph (stock out-of-band sleep)",
						    (int)min_t(int, tag_len, 11), tlv_nvm->data);
				}

				break;
			}

			qca_r0s_nvm_patch_tag(hdev, tag_id, tag_len,
					      tlv_nvm->data);
			idx += sizeof(struct tlv_type_nvm) + tag_len;
		}
		break;

	default:
		BT_ERR("Unknown TLV type %d", config->type);
		return -EINVAL;
	}

	return 0;
}

static int qca_tlv_send_segment(struct hci_dev *hdev, int seg_size,
				const u8 *data, enum qca_tlv_dnld_mode mode,
				enum qca_btsoc_type soc_type, bool last)
{
	struct sk_buff *skb;
	struct edl_event_hdr *edl;
	struct tlv_seg_resp *tlv_resp;
	u8 cmd[MAX_SIZE_PER_TLV_SEGMENT + 2];
	int err = 0;
	u8 event_type = HCI_EV_VENDOR;
	u8 rlen = (sizeof(*edl) + sizeof(*tlv_resp));
	u8 rtype = EDL_TVL_DNLD_RES_EVT;

	cmd[0] = EDL_PATCH_TLV_REQ_CMD;
	cmd[1] = seg_size;
	memcpy(cmd + 2, data, seg_size);

	if (last && qca_tlv_reply_lenient && qca_last_seg_wait_ms &&
	    soc_type >= QCA_WCN3991) {
		bt_dev_info(hdev, "QCA r0s: last segment %u (%d bytes) sent without a wait; sleeping %u ms",
			    qca_dl_seg_idx, seg_size, qca_last_seg_wait_ms);
		err = __hci_cmd_send(hdev, EDL_PATCH_CMD_OPCODE, seg_size + 2,
				     cmd);
		if (err)
			return err;
		WRITE_ONCE(qca_r0s_vse_seen, false);
		WRITE_ONCE(qca_r0s_watch_events, true);
		{
			unsigned long end = jiffies +
				msecs_to_jiffies(qca_last_seg_wait_ms);

			while (time_before(jiffies, end) &&
			       !READ_ONCE(qca_r0s_vse_seen))
				msleep(20);
		}
		if (READ_ONCE(qca_r0s_vse_seen))
			msleep(50);
		WRITE_ONCE(qca_r0s_watch_events, false);
		bt_dev_info(hdev, "QCA r0s: done waiting after the last segment (%s)",
			    READ_ONCE(qca_r0s_vse_seen) ? "vendor event seen" :
			    "timed out, no vendor event");
		return 0;
	}

	if (mode == QCA_SKIP_EVT_VSE_CC || mode == QCA_SKIP_EVT_VSE) {
		err = __hci_cmd_send(hdev, EDL_PATCH_CMD_OPCODE, seg_size + 2,
				     cmd);
		if (!err && qca_seg_delay_ms)
			msleep(qca_seg_delay_ms);
		return err;
	}

	/* Unlike other SoC's sending version command response as payload to
	 * VSE event. WCN3991 sends version command response as a payload to
	 * command complete event.
	 */
	if (soc_type >= QCA_WCN3991) {
		event_type = 0;
		rlen = sizeof(*edl);
		rtype = EDL_PATCH_TLV_REQ_CMD;
	}

	skb = __hci_cmd_sync_ev(hdev, EDL_PATCH_CMD_OPCODE, seg_size + 2, cmd,
				event_type, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "QCA Failed to send TLV segment (%d)", err);
		return err;
	}

	if (qca_dl_seg_idx < qca_log_replies || (qca_log_replies && last))
		bt_dev_info(hdev, "QCA r0s: segment %u reply (%u bytes): %*ph",
			    qca_dl_seg_idx, skb->len,
			    (int)min_t(unsigned int, skb->len, 16), skb->data);

	if (skb->len != rlen && !(soc_type >= QCA_WCN3991 &&
				  qca_tlv_reply_lenient && skb->len > rlen)) {
		bt_dev_err(hdev, "QCA TLV response size mismatch (%u bytes: %*ph)",
			   skb->len, (int)min_t(unsigned int, skb->len, 8),
			   skb->data);
		if (soc_type >= QCA_WCN3991 && skb->len > rlen)
			bt_dev_err(hdev,
				   "QCA r0s: segment %u: Command Complete status 0x%02x (stock HAL: %s), extra byte 0x%02x (%s only in the VSE layout)",
				   qca_dl_seg_idx, skb->data[0],
				   qca_stock_status_name(skb->data[0]),
				   skb->data[rlen],
				   qca_stock_status_name(skb->data[rlen]));
		err = -EILSEQ;
		goto out;
	}

	edl = (struct edl_event_hdr *)(skb->data);

	if (edl->cresp != EDL_CMD_REQ_RES_EVT || edl->rtype != rtype) {
		bt_dev_err(hdev, "QCA TLV with error stat 0x%x rtype 0x%x",
			   edl->cresp, edl->rtype);
		if (soc_type >= QCA_WCN3991)
			bt_dev_err(hdev, "QCA r0s: segment %u status 0x%02x is %s to the stock HAL",
				   qca_dl_seg_idx, edl->cresp,
				   qca_stock_status_name(edl->cresp));
		err = -EIO;
	}

	if (!err && skb->len > rlen) {
		/* tlv_reply_lenient: what the stock HAL accepts */
		if (!qca_dl_extra_count || skb->data[rlen] != qca_dl_extra_last)
			bt_dev_info(hdev,
				    "QCA r0s: segment %u accepted as the stock HAL does: status 0x00, extra byte 0x%02x ignored",
				    qca_dl_seg_idx, skb->data[rlen]);
		qca_dl_extra_count++;
		qca_dl_extra_last = skb->data[rlen];
	}

	if (soc_type >= QCA_WCN3991)
		goto out;

	tlv_resp = (struct tlv_seg_resp *)(edl->data);
	if (tlv_resp->result) {
		bt_dev_err(hdev, "QCA TLV with error stat 0x%x rtype 0x%x (0x%x)",
			   edl->cresp, edl->rtype, tlv_resp->result);
	}

out:
	kfree_skb(skb);

	return err;
}

static int qca_inject_cmd_complete_event(struct hci_dev *hdev)
{
	struct hci_event_hdr *hdr;
	struct hci_ev_cmd_complete *evt;
	struct sk_buff *skb;

	skb = bt_skb_alloc(sizeof(*hdr) + sizeof(*evt) + 1, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;

	hdr = skb_put(skb, sizeof(*hdr));
	hdr->evt = HCI_EV_CMD_COMPLETE;
	hdr->plen = sizeof(*evt) + 1;

	evt = skb_put(skb, sizeof(*evt));
	evt->ncmd = 1;
	evt->opcode = cpu_to_le16(QCA_HCI_CC_OPCODE);

	skb_put_u8(skb, QCA_HCI_CC_SUCCESS);

	hci_skb_pkt_type(skb) = HCI_EVENT_PKT;

	return hci_recv_frame(hdev, skb);
}

static int qca_download_firmware(struct hci_dev *hdev,
				 struct qca_fw_config *config,
				 enum qca_btsoc_type soc_type,
				 u8 rom_ver)
{
	const struct firmware *fw;
	u8 *data;
	const u8 *segment;
	int ret, size, remain, seg_max, i = 0;

	bt_dev_info(hdev, "QCA Downloading %s", config->fwname);

	ret = request_firmware(&fw, config->fwname, &hdev->dev);
	if (ret) {
		/* If the board-specific file is missing, try loading the default
		 * one, unless that was attempted already.
		 */
		if (config->type == TLV_TYPE_NVM &&
		    qca_get_alt_nvm_file(config->fwname, sizeof(config->fwname))) {
			bt_dev_info(hdev, "QCA Downloading %s", config->fwname);
			ret = request_firmware(&fw, config->fwname, &hdev->dev);
			if (ret) {
				bt_dev_err(hdev, "QCA Failed to request file: %s (%d)",
					   config->fwname, ret);
				return ret;
			}
		} else {
			bt_dev_err(hdev, "QCA Failed to request file: %s (%d)",
				   config->fwname, ret);
			return ret;
		}
	}

	size = fw->size;
	data = vmalloc(fw->size);
	if (!data) {
		bt_dev_err(hdev, "QCA Failed to allocate memory for file: %s",
			   config->fwname);
		release_firmware(fw);
		return -ENOMEM;
	}

	memcpy(data, fw->data, size);
	release_firmware(fw);

	if (config->type == TLV_TYPE_NVM) {
		qca_r0s_nvm_load_patch_file(hdev);
		qca_r0s_load_bdaddr(hdev);
	}
	ret = qca_tlv_check_data(hdev, config, data, size, soc_type);
	kfree(qca_r0s_nvm_patch_text);
	qca_r0s_nvm_patch_text = NULL;
	if (ret)
		goto out;

	if (config->type == TLV_TYPE_NVM && qca_r0s_bdaddr_valid &&
	    (qca_nvm_dump || qca_nvm_patch_file || qca_nvm_patch)) {
		/* The CRC with the known rest would give the address away */
		bt_dev_info(hdev, "QCA r0s: NVM as sent: %d bytes; no CRC or dump with an address in tag 2",
			    size);
	} else if (config->type == TLV_TYPE_NVM &&
		   (qca_nvm_dump || qca_nvm_patch_file || qca_nvm_patch)) {
		bt_dev_info(hdev, "QCA r0s: NVM as sent: %d bytes, crc32 %08x",
			    size, crc32_le(~0, data, size) ^ ~0);
		if (qca_nvm_dump) {
			int off;

			for (off = 0; off < size; off += 32)
				bt_dev_info(hdev, "QCA r0s: NVM %04x: %*ph", off,
					    min(32, size - off), data + off);
		}
	}

	/*
	 * tlv_reply_lenient: this controller answers every segment, whatever
	 * the file's download mode says. Not waiting for those replies lets
	 * the download outrun the UART (the "last" segment then matched the
	 * first segment's reply while ~17 s of patch were still queued at
	 * 115200 baud) and later commands take the stale replies. The stock
	 * HAL reads a reply after every segment in this mode.
	 */
	if (qca_tlv_reply_lenient && soc_type >= QCA_WCN3991 &&
	    config->dnld_mode != QCA_SKIP_EVT_NONE && qca_honour_dnld_mode) {
		bt_dev_info(hdev, "QCA r0s: file download mode %d honoured: no reply awaited before the last segment",
			    config->dnld_mode);
	} else if (qca_tlv_reply_lenient && soc_type >= QCA_WCN3991 &&
	    config->dnld_mode != QCA_SKIP_EVT_NONE) {
		bt_dev_info(hdev, "QCA r0s: waiting for every segment's reply (file download mode %d)",
			    config->dnld_mode);
		config->dnld_mode = QCA_SKIP_EVT_NONE;
		config->dnld_type = QCA_SKIP_EVT_NONE;
	}

	segment = data;
	remain = size;
	qca_dl_extra_count = 0;
	qca_dl_extra_last = -1;
	seg_max = MAX_SIZE_PER_TLV_SEGMENT;
	if (qca_seg_size && qca_seg_size < MAX_SIZE_PER_TLV_SEGMENT)
		seg_max = qca_seg_size;
	if (seg_max != MAX_SIZE_PER_TLV_SEGMENT || qca_seg_delay_ms)
		bt_dev_info(hdev, "QCA segments of %d bytes, %u ms apart",
			    seg_max, qca_seg_delay_ms);

	while (remain > 0) {
		int segsize = min(seg_max, remain);

		/*
		 * The index is counted outside bt_dev_dbg(): with dynamic
		 * debug its arguments are evaluated only when enabled.
		 */
		qca_dl_seg_idx = i++;
		bt_dev_dbg(hdev, "Send segment %u, size %d", qca_dl_seg_idx, segsize);

		remain -= segsize;
		/* The last segment is always acked regardless download mode */
		if (!remain || segsize < seg_max)
			config->dnld_mode = QCA_SKIP_EVT_NONE;

		ret = qca_tlv_send_segment(hdev, segsize, segment,
					   config->dnld_mode, soc_type, !remain);
		if (ret) {
			if (qca_log_replies || qca_tlv_reply_lenient)
				bt_dev_err(hdev, "QCA r0s: %s stopped at segment %u of %d (%d)",
					   config->fwname, qca_dl_seg_idx,
					   DIV_ROUND_UP(size, seg_max), ret);
			goto out;
		}

		segment += segsize;
	}

	if (qca_dl_extra_count)
		bt_dev_info(hdev, "QCA r0s: %s sent; %u segment replies carried an extra byte (last 0x%02x)",
			    config->fwname, qca_dl_extra_count, qca_dl_extra_last);

	/* Latest qualcomm chipsets are not sending a command complete event
	 * for every fw packet sent. They only respond with a vendor specific
	 * event for the last packet. This optimization in the chip will
	 * decrease the BT in initialization time. Here we will inject a command
	 * complete event to avoid a command timeout error message.
	 */
	if (config->dnld_type == QCA_SKIP_EVT_VSE_CC ||
	    config->dnld_type == QCA_SKIP_EVT_VSE)
		ret = qca_inject_cmd_complete_event(hdev);

out:
	vfree(data);

	return ret;
}

static int qca_disable_soc_logging(struct hci_dev *hdev)
{
	struct sk_buff *skb;
	u8 cmd[2];
	int err;

	cmd[0] = QCA_DISABLE_LOGGING_SUB_OP;
	cmd[1] = 0x00;
	skb = __hci_cmd_sync_ev(hdev, QCA_DISABLE_LOGGING, sizeof(cmd), cmd,
				HCI_EV_CMD_COMPLETE, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "QCA Failed to disable soc logging(%d)", err);
		return err;
	}

	kfree_skb(skb);

	return 0;
}

/*
 * tlv_reply_lenient on WCN6855: the r0s controller does not answer
 * 0xfc17 with sub-opcode 0x14 within 2 s (run 3: "command 0xfc17 tx
 * timeout", the setup failed and the retry lost the patch). The stock HAL
 * (PatchDLManager::EnableControllerLog) sends 0xfc17 "00 00" (or "00 01"
 * on a debug build) and, in its unified-HCI mode, reads no reply. Do the
 * same: send it without a wait, then give the controller a moment.
 */
static void qca_r0s_stock_controller_log(struct hci_dev *hdev)
{
	static const u8 cmd[2] = { 0x00, 0x00 };
	int err;

	err = __hci_cmd_send(hdev, QCA_DISABLE_LOGGING, sizeof(cmd), cmd);
	bt_dev_info(hdev, "QCA r0s: sent 0xfc17 %*ph as the stock HAL does, no wait (%d)",
		    (int)sizeof(cmd), cmd, err);
	WRITE_ONCE(qca_r0s_watch_events, true);
	msleep(100);
	WRITE_ONCE(qca_r0s_watch_events, false);
}

/* One stock HAL command with a waited-for reply, everything logged */
static void qca_r0s_stock_cmd(struct hci_dev *hdev, const char *name,
			      u16 opcode, const u8 *param, u8 plen)
{
	struct sk_buff *skb;

	bt_dev_info(hdev, "QCA r0s: stock %s: 0x%04x %*ph", name, opcode,
		    (int)plen, param);
	WRITE_ONCE(qca_r0s_watch_events, true);
	skb = __hci_cmd_sync_ev(hdev, opcode, plen, param, 0, HCI_INIT_TIMEOUT);
	WRITE_ONCE(qca_r0s_watch_events, false);
	if (IS_ERR(skb)) {
		bt_dev_err(hdev, "QCA r0s: stock %s: no reply (%ld)", name,
			   PTR_ERR(skb));
		return;
	}
	bt_dev_info(hdev, "QCA r0s: stock %s reply (%u bytes): %*ph", name,
		    skb->len, (int)min_t(unsigned int, skb->len, 32), skb->data);
	kfree_skb(skb);
}

static void qca_r0s_stock_post_nvm(struct hci_dev *hdev)
{
	static const u8 build_info[] = { EDL_GET_BUILD_INFO_CMD };
	static const u8 otp[] = { 0x00, 0x0a };

	qca_r0s_stock_cmd(hdev, "GetBuildInfoReq", EDL_PATCH_CMD_OPCODE,
			  build_info, sizeof(build_info));
	qca_r0s_stock_cmd(hdev, "GetAddOnFeatureList", 0xfc1d, NULL, 0);
	qca_r0s_stock_cmd(hdev, "GetOTPBytesInfo", 0xfc09, otp, sizeof(otp));
}

int qca_set_bdaddr_rome(struct hci_dev *hdev, const bdaddr_t *bdaddr)
{
	struct sk_buff *skb;
	u8 cmd[9];
	int err;

	cmd[0] = EDL_NVM_ACCESS_SET_REQ_CMD;
	cmd[1] = 0x02; 			/* TAG ID */
	cmd[2] = sizeof(bdaddr_t);	/* size */
	memcpy(cmd + 3, bdaddr, sizeof(bdaddr_t));
	skb = __hci_cmd_sync_ev(hdev, EDL_NVM_ACCESS_OPCODE, sizeof(cmd), cmd,
				HCI_EV_VENDOR, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "QCA Change address command failed (%d)", err);
		return err;
	}

	kfree_skb(skb);

	return 0;
}
EXPORT_SYMBOL_GPL(qca_set_bdaddr_rome);

static int qca_check_bdaddr(struct hci_dev *hdev, const struct qca_fw_config *config)
{
	struct hci_rp_read_bd_addr *bda;
	struct sk_buff *skb;
	int err;

	if (bacmp(&hdev->public_addr, BDADDR_ANY))
		return 0;

	skb = __hci_cmd_sync(hdev, HCI_OP_READ_BD_ADDR, 0, NULL,
			     HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "Failed to read device address (%d)", err);
		return err;
	}

	if (skb->len != sizeof(*bda)) {
		bt_dev_err(hdev, "Device address length mismatch");
		kfree_skb(skb);
		return -EIO;
	}

	bda = (struct hci_rp_read_bd_addr *)skb->data;
	if (!bacmp(&bda->bdaddr, &config->bdaddr))
		hci_set_quirk(hdev, HCI_QUIRK_USE_BDADDR_PROPERTY);

	kfree_skb(skb);

	return 0;
}

static void qca_get_nvm_name_by_board(char *fwname, size_t max_size,
		const char *stem, enum qca_btsoc_type soc_type,
		struct qca_btsoc_version ver, u8 rom_ver, u16 bid)
{
	const char *variant;
	const char *prefix;

	/* Set the default value to variant and prefix */
	variant = "";
	prefix = "b";

	if (soc_type == QCA_QCA2066)
		prefix = "";

	if (soc_type == QCA_WCN6855 || soc_type == QCA_QCA2066) {
		/* If the chip is manufactured by GlobalFoundries */
		if ((le32_to_cpu(ver.soc_id) & QCA_HSP_GF_SOC_MASK) == QCA_HSP_GF_SOC_ID)
			variant = "g";
	}

	if (rom_ver != 0) {
		if (bid == 0x0 || bid == 0xffff)
			snprintf(fwname, max_size, "qca/%s%02x%s.bin", stem, rom_ver, variant);
		else
			snprintf(fwname, max_size, "qca/%s%02x%s.%s%02x", stem, rom_ver,
						variant, prefix, bid);
	} else {
		if (bid == 0x0 || bid == 0xffff)
			snprintf(fwname, max_size, "qca/%s%s.bin", stem, variant);
		else
			snprintf(fwname, max_size, "qca/%s%s.%s%02x", stem, variant, prefix, bid);
	}
}

/*
 * Bring-up: read the version again and compare the patch version with the
 * one read before the download. A patch that took changes it from the ROM's
 * value to the patch file's (TLV header bytes 0x14-0x15: 0x687c for the
 * stock hpbtfw21.tlv).
 */
static void qca_r0s_log_version(struct hci_dev *hdev,
				enum qca_btsoc_type soc_type,
				struct qca_btsoc_version before, const char *when)
{
	struct qca_btsoc_version now;
	int err;

	err = qca_read_soc_version(hdev, &now, soc_type);
	if (err) {
		bt_dev_err(hdev, "QCA r0s: version %s not read (%d)", when, err);
		return;
	}

	bt_dev_info(hdev, "QCA r0s: patch version %s 0x%04x (before 0x%04x): %s",
		    when, le16_to_cpu(now.patch_ver),
		    le16_to_cpu(before.patch_ver),
		    now.patch_ver != before.patch_ver ? "patch applied" :
		    "unchanged");
}

static bool qca_r0s_probe_at(struct hci_dev *hdev,
			     enum qca_btsoc_type soc_type, const char *where)
{
	struct qca_btsoc_version v;
	int err;

	WRITE_ONCE(qca_r0s_watch_events, true);
	err = qca_read_soc_version(hdev, &v, soc_type);
	WRITE_ONCE(qca_r0s_watch_events, false);
	bt_dev_info(hdev, "QCA r0s: post-NVM version read %s: %d%s", where, err,
		    err ? "" : " (the controller answers)");
	return !err;
}

static void qca_r0s_post_nvm_probe(struct hci_dev *hdev,
				   enum qca_btsoc_type soc_type,
				   struct qca_btsoc_version ver, u8 baudrate)
{
	unsigned int now = qca_r0s_baud_of(baudrate);
	unsigned int nvm = qca_nvm_baud >= 0 ? qca_r0s_baud_of(qca_nvm_baud) : now;
	unsigned int got;

	if (qca_r0s_probe_at(hdev, soc_type, "at the operating speed"))
		return;

	if (!nvm || nvm == now || !qca_r0s_host_baud) {
		bt_dev_info(hdev, "QCA r0s: no other speed to try (NVM %u, now %u)",
			    nvm, now);
		return;
	}

	got = qca_r0s_host_baud(hdev, nvm);
	bt_dev_info(hdev, "QCA r0s: host UART to the NVM speed %u: got %u", nvm, got);
	if (got && qca_r0s_probe_at(hdev, soc_type, "at the NVM speed"))
		return;

	got = qca_r0s_host_baud(hdev, now);
	bt_dev_info(hdev, "QCA r0s: host UART back to %u: got %u", now, got);
}

static void qca_r0s_post_nvm_scan(struct hci_dev *hdev,
				  enum qca_btsoc_type soc_type, u8 baudrate)
{
	unsigned int now = qca_r0s_baud_of(baudrate);
	char *list, *p, *tok;
	char where[48];

	if (!qca_r0s_host_baud) {
		bt_dev_err(hdev, "QCA r0s: speed scan: no host baud hook");
		return;
	}
	list = kstrdup(qca_post_nvm_scan, GFP_KERNEL);
	if (!list)
		return;

	bt_dev_info(hdev, "QCA r0s: speed scan after %u ms: %s",
		    qca_post_nvm_scan_pause_ms, qca_post_nvm_scan);
	msleep(qca_post_nvm_scan_pause_ms);

	p = list;
	while ((tok = strsep(&p, ","))) {
		unsigned int speed, got;

		if (kstrtouint(strim(tok), 0, &speed) || !speed)
			continue;
		got = qca_r0s_host_baud(hdev, speed);
		snprintf(where, sizeof(where), "at %u (host got %u)", speed, got);
		if (got && qca_r0s_probe_at(hdev, soc_type, where)) {
			bt_dev_info(hdev, "QCA r0s: speed scan: the controller answers at %u; staying there",
				    got);
			kfree(list);
			return;
		}
	}

	bt_dev_info(hdev, "QCA r0s: speed scan: no answer at any speed; host back to %u: got %u",
		    now, qca_r0s_host_baud(hdev, now));
	kfree(list);
}

int qca_uart_setup(struct hci_dev *hdev, uint8_t baudrate,
		   enum qca_btsoc_type soc_type, struct qca_btsoc_version ver,
		   const char *firmware_name, const char *rampatch_name)
{
	struct qca_fw_config config = {};
	const char *variant = "";
	int err;
	u8 rom_ver = 0;
	u32 soc_ver;
	u16 boardid = 0;

	bt_dev_dbg(hdev, "QCA setup on UART");

	soc_ver = get_soc_ver(ver.soc_id, ver.rom_ver);

	bt_dev_info(hdev, "QCA controller version 0x%08x", soc_ver);

	config.user_baud_rate = baudrate;

	/* Firmware files to download are based on ROM version.
	 * ROM version is derived from last two bytes of soc_ver.
	 */
	if (soc_type == QCA_WCN3988)
		rom_ver = ((soc_ver & 0x00000f00) >> 0x05) | (soc_ver & 0x0000000f);
	else if (soc_type == QCA_WCN3998)
		rom_ver = ((soc_ver & 0x0000f000) >> 0x07) | (soc_ver & 0x0000000f);
	else
		rom_ver = ((soc_ver & 0x00000f00) >> 0x04) | (soc_ver & 0x0000000f);

	if (soc_type == QCA_WCN6750)
		qca_send_patch_config_cmd(hdev);
	else if (soc_type == QCA_WCN6855 && qca_patch_config >= 0)
		/* Bring-up: the outcome is logged, the download goes on */
		qca_send_patch_config_val(hdev, qca_patch_config);

	if (qca_pre_patch_probe) {
		static const u8 build_info[] = { EDL_GET_BUILD_INFO_CMD };
		u16 bid = 0;
		int e;

		WRITE_ONCE(qca_r0s_watch_events, true);
		e = qca_read_fw_board_id(hdev, &bid);
		WRITE_ONCE(qca_r0s_watch_events, false);
		bt_dev_info(hdev, "QCA r0s: before the patch: board ID read %d, 0x%04x",
			    e, bid);
		qca_r0s_stock_cmd(hdev, "GetBuildInfoReq before the patch",
				  EDL_PATCH_CMD_OPCODE, build_info,
				  sizeof(build_info));
		qca_r0s_stock_cmd(hdev, "HCI_Read_Local_Version before the patch",
				  HCI_OP_READ_LOCAL_VERSION, NULL, 0);
	}

	if (qca_rampatch_override && *qca_rampatch_override) {
		bt_dev_info(hdev, "QCA r0s: patch file qca/%s (module parameter)",
			    qca_rampatch_override);
		rampatch_name = qca_rampatch_override;
	}
	if (qca_nvm_override && *qca_nvm_override) {
		bt_dev_info(hdev, "QCA r0s: NVM file qca/%s (module parameter)",
			    qca_nvm_override);
		firmware_name = qca_nvm_override;
	}

	/* Download rampatch file */
	config.type = TLV_TYPE_PATCH;
	if (rampatch_name) {
		snprintf(config.fwname, sizeof(config.fwname), "qca/%s", rampatch_name);
	} else {
		switch (soc_type) {
		case QCA_QCA2066:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/hpbtfw%02x.tlv", rom_ver);
			break;
		case QCA_QCA6390:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/htbtfw%02x.tlv", rom_ver);
			break;
		case QCA_WCN3950:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/cmbtfw%02x.tlv", rom_ver);
			break;
		case QCA_WCN3990:
		case QCA_WCN3991:
		case QCA_WCN3998:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/crbtfw%02x.tlv", rom_ver);
			break;
		case QCA_WCN3988:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/apbtfw%02x.tlv", rom_ver);
			break;
		case QCA_WCN6750:
			/* Choose mbn file by default.If mbn file is not found
			 * then choose tlv file
			 */
			config.type = ELF_TYPE_PATCH;
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/msbtfw%02x.mbn", rom_ver);
			break;
		case QCA_WCN6855:
			/* Due to historical reasons, WCN685x chip has been using firmware
			 * without the "wcn" prefix. The mapping between the chip and its
			 * corresponding firmware has now been corrected.
			 */
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/wcnhpbtfw%02x.tlv", rom_ver);
			break;
		case QCA_WCN7850:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/hmtbtfw%02x.tlv", rom_ver);
			break;
		default:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/rampatch_%08x.bin", soc_ver);
		}
	}

	err = qca_download_firmware(hdev, &config, soc_type, rom_ver);
	/* For WCN6750, if mbn file is not present then check for
	 * tlv file.
	 */
	if (err < 0 && soc_type == QCA_WCN6750) {
		bt_dev_dbg(hdev, "QCA Failed to request file: %s (%d)",
			   config.fwname, err);
		config.type = TLV_TYPE_PATCH;
		snprintf(config.fwname, sizeof(config.fwname),
			 "qca/msbtfw%02x.tlv", rom_ver);
		bt_dev_info(hdev, "QCA Downloading %s", config.fwname);
		err = qca_download_firmware(hdev, &config, soc_type, rom_ver);
	} else if (err < 0 && !rampatch_name && soc_type == QCA_WCN6855) {
		snprintf(config.fwname, sizeof(config.fwname),
			 "qca/hpbtfw%02x.tlv", rom_ver);
		err = qca_download_firmware(hdev, &config, soc_type, rom_ver);
	}

	if (err < 0) {
		bt_dev_err(hdev, "QCA Failed to request file: %s (%d)",
			   config.fwname, err);
		return err;
	}

	/* Give the controller some time to get ready to receive the NVM */
	msleep(10);

	if (qca_reread_version >= 2)
		qca_r0s_log_version(hdev, soc_type, ver, "after the patch download");

	if (qca_stock_order && qca_tlv_reply_lenient &&
	    soc_type == QCA_WCN6855) {
		u16 bid = 0;
		int e;

		WRITE_ONCE(qca_r0s_watch_events, true);
		e = qca_read_fw_board_id(hdev, &bid);
		WRITE_ONCE(qca_r0s_watch_events, false);
		bt_dev_info(hdev, "QCA r0s: stock GetBoardIdReq after the patch: %d, board ID 0x%04x",
			    e, bid);
	}

	if (soc_type == QCA_QCA2066 || soc_type == QCA_WCN7850)
		qca_read_fw_board_id(hdev, &boardid);

	/* Download NVM configuration */
	config.type = TLV_TYPE_NVM;
	if (firmware_name) {
		/* The firmware name has an extension, use it directly */
		if (qca_filename_has_extension(firmware_name)) {
			snprintf(config.fwname, sizeof(config.fwname), "qca/%s", firmware_name);
		} else {
			qca_read_fw_board_id(hdev, &boardid);
			qca_get_nvm_name_by_board(config.fwname, sizeof(config.fwname),
				 firmware_name, soc_type, ver, 0, boardid);
		}
	} else {
		switch (soc_type) {
		case QCA_QCA2066:
			qca_get_nvm_name_by_board(config.fwname,
						  sizeof(config.fwname),
						  "hpnv", soc_type, ver,
						  rom_ver, boardid);
			break;
		case QCA_QCA6390:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/htnv%02x.bin", rom_ver);
			break;
		case QCA_WCN3950:
			if (le32_to_cpu(ver.soc_id) == QCA_WCN3950_SOC_ID_T)
				variant = "t";
			else if (le32_to_cpu(ver.soc_id) == QCA_WCN3950_SOC_ID_S)
				variant = "s";

			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/cmnv%02x%s.bin", rom_ver, variant);
			break;
		case QCA_WCN3990:
		case QCA_WCN3991:
		case QCA_WCN3998:
			if (le32_to_cpu(ver.soc_id) == QCA_WCN3991_SOC_ID)
				variant = "u";

			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/crnv%02x%s.bin", rom_ver, variant);
			break;
		case QCA_WCN3988:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/apnv%02x.bin", rom_ver);
			break;
		case QCA_WCN6750:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/msnv%02x.bin", rom_ver);
			break;
		case QCA_WCN6855:
			qca_read_fw_board_id(hdev, &boardid);
			qca_get_nvm_name_by_board(config.fwname, sizeof(config.fwname),
						  "wcnhpnv", soc_type, ver, rom_ver, boardid);
			break;
		case QCA_WCN7850:
			qca_get_nvm_name_by_board(config.fwname, sizeof(config.fwname),
				 "hmtnv", soc_type, ver, rom_ver, boardid);
			break;
		default:
			snprintf(config.fwname, sizeof(config.fwname),
				 "qca/nvm_%08x.bin", soc_ver);
		}
	}

	err = qca_download_firmware(hdev, &config, soc_type, rom_ver);
	if (err < 0 && !firmware_name && soc_type == QCA_WCN6855) {
		qca_get_nvm_name_by_board(config.fwname, sizeof(config.fwname),
					  "hpnv", soc_type, ver, rom_ver, boardid);
		err = qca_download_firmware(hdev, &config, soc_type, rom_ver);
	}

	if (err < 0) {
		bt_dev_err(hdev, "QCA Failed to request file: %s (%d)",
			   config.fwname, err);
		return err;
	}

	if (qca_post_nvm_probe)
		qca_r0s_post_nvm_probe(hdev, soc_type, ver, baudrate);

	if (qca_post_nvm_scan && *qca_post_nvm_scan)
		qca_r0s_post_nvm_scan(hdev, soc_type, baudrate);

	if (qca_post_nvm_reset) {
		int e;

		bt_dev_info(hdev, "QCA r0s: HCI_Reset first after the NVM");
		WRITE_ONCE(qca_r0s_watch_events, true);
		e = __hci_reset_sync(hdev);
		WRITE_ONCE(qca_r0s_watch_events, false);
		bt_dev_info(hdev, "QCA r0s: HCI_Reset after the NVM: %d%s", e,
			    e ? "" : " (the controller answers)");
	}

	switch (soc_type) {
	case QCA_QCA2066:
	case QCA_QCA6390:
	case QCA_WCN3991:
	case QCA_WCN6750:
	case QCA_WCN6855:
	case QCA_WCN7850:
		if (soc_type == QCA_WCN6855 && qca_tlv_reply_lenient) {
			if (qca_stock_post_nvm)
				qca_r0s_stock_post_nvm(hdev);
			if (qca_stock_order)
				bt_dev_info(hdev, "QCA r0s: no 0xfc17 (stock_order)");
			else
				qca_r0s_stock_controller_log(hdev);
			break;
		}
		err = qca_disable_soc_logging(hdev);
		if (err < 0)
			return err;
		break;
	default:
		break;
	}

	/* WCN399x and WCN6750 supports the Microsoft vendor extension with 0xFD70 as the
	 * VsMsftOpCode.
	 */
	switch (soc_type) {
	case QCA_WCN3950:
	case QCA_WCN3988:
	case QCA_WCN3990:
	case QCA_WCN3991:
	case QCA_WCN3998:
	case QCA_WCN6750:
		hci_set_msft_opcode(hdev, 0xFD70);
		break;
	default:
		break;
	}

	/* Perform HCI reset */
	err = __hci_reset_sync(hdev);
	if (err < 0) {
		bt_dev_err(hdev, "QCA Failed to run HCI_RESET (%d)", err);
		return err;
	}
	bt_dev_dbg(hdev, "QCA HCI_RESET succeed");

	switch (soc_type) {
	case QCA_WCN3991:
	case QCA_WCN6750:
	case QCA_WCN6855:
	case QCA_WCN7850:
		/* get fw build info */
		err = qca_read_fw_build_info(hdev);
		if (err < 0)
			return err;
		break;
	default:
		break;
	}

	if (qca_reread_version)
		qca_r0s_log_version(hdev, soc_type, ver, "after setup");

	err = qca_check_bdaddr(hdev, &config);
	if (err)
		return err;

	bt_dev_info(hdev, "QCA setup on UART is completed");

	return 0;
}
EXPORT_SYMBOL_GPL(qca_uart_setup);

int qca_set_bdaddr(struct hci_dev *hdev, const bdaddr_t *bdaddr)
{
	bdaddr_t bdaddr_swapped;
	struct sk_buff *skb;
	int err;

	baswap(&bdaddr_swapped, bdaddr);

	skb = __hci_cmd_sync_ev(hdev, EDL_WRITE_BD_ADDR_OPCODE, 6,
				&bdaddr_swapped, 0, HCI_INIT_TIMEOUT);
	if (IS_ERR(skb)) {
		err = PTR_ERR(skb);
		bt_dev_err(hdev, "QCA Change address cmd failed (%d)", err);
		return err;
	}

	kfree_skb(skb);

	return 0;
}
EXPORT_SYMBOL_GPL(qca_set_bdaddr);


MODULE_AUTHOR("Ben Young Tae Kim <ytkim@qca.qualcomm.com>");
MODULE_DESCRIPTION("Bluetooth support for Qualcomm Atheros family");
MODULE_LICENSE("GPL");
