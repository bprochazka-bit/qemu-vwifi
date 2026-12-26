// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * vwifi — cfg80211 glue for the vwifi-virt QEMU device
 *
 * This is a FULL-MAC driver: the device runs the 802.11 state machine,
 * so cfg80211 talks to it directly and mac80211 is not involved at all.
 * Registering with mac80211 instead would mean running a second,
 * competing state machine on top of one that has already scanned,
 * authenticated, associated and installed keys.
 *
 * Each cfg80211 operation becomes one control opcode, and each device
 * event becomes one cfg80211 notification. That symmetry is the whole
 * driver.
 */

#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <net/cfg80211.h>

#include "vwifi_drv.h"

/* struct vwifi_scan_req carries at most four trailing SSID entries. */
#define VWIFI_MAX_SCAN_SSIDS	4
#define VWIFI_DEFAULT_TX_POWER_DBM	20
#define VWIFI_SCAN_TIMEOUT_MS	10000

/* ============================================================
 * Channel tables
 * ============================================================ */

/*
 * The 5 GHz mask in struct vwifi_caps is a bitmask over THIS list, not
 * over raw channel numbers — 165 does not fit in 64 bits otherwise.
 * The order must match the device's table in op_scan(); if you add a
 * channel here, add it there in the same position.
 */
static const u8 vwifi_unii_channels[] = {
	36, 40, 44, 48, 52, 56, 60, 64,
	100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144,
	149, 153, 157, 161, 165,
};

/* Legacy rates only. The device reports HT/VHT capability, but the
 * medium's rate handling is per-frame metadata rather than a negotiated
 * rate set, so advertising a legacy set keeps cfg80211 honest. */
static struct ieee80211_rate vwifi_rates[] = {
	{ .bitrate = 10,  .hw_value = 0x02 },
	{ .bitrate = 20,  .hw_value = 0x04 },
	{ .bitrate = 55,  .hw_value = 0x0B },
	{ .bitrate = 110, .hw_value = 0x16 },
	{ .bitrate = 60,  .hw_value = 0x0C },
	{ .bitrate = 90,  .hw_value = 0x12 },
	{ .bitrate = 120, .hw_value = 0x18 },
	{ .bitrate = 180, .hw_value = 0x24 },
	{ .bitrate = 240, .hw_value = 0x30 },
	{ .bitrate = 360, .hw_value = 0x48 },
	{ .bitrate = 480, .hw_value = 0x60 },
	{ .bitrate = 540, .hw_value = 0x6C },
};

/* Skip the four CCK rates when describing the 5 GHz band. */
#define VWIFI_CCK_RATES 4

static u16 vwifi_chan_to_freq_24(u8 ch)
{
	if (ch == 14)
		return 2484;
	if (ch >= 1 && ch <= 13)
		return 2407 + 5 * ch;
	return 0;
}

static int vwifi_build_channels(struct vwifi_priv *p)
{
	unsigned int i, n;

	/* 2.4 GHz: the mask is over raw channel numbers, bit N = channel N. */
	n = 0;
	for (i = 1; i <= 14; i++)
		if (p->caps.supported_channels_24 & BIT(i))
			n++;

	if (n) {
		p->channels_2ghz = devm_kcalloc(p->dev, n,
						sizeof(*p->channels_2ghz),
						GFP_KERNEL);
		if (!p->channels_2ghz)
			return -ENOMEM;

		n = 0;
		for (i = 1; i <= 14; i++) {
			u16 freq;

			if (!(p->caps.supported_channels_24 & BIT(i)))
				continue;
			freq = vwifi_chan_to_freq_24(i);
			if (!freq)
				continue;
			p->channels_2ghz[n].band        = NL80211_BAND_2GHZ;
			p->channels_2ghz[n].center_freq = freq;
			p->channels_2ghz[n].hw_value    = freq;
			p->channels_2ghz[n].max_power   = 20;
			n++;
		}
		p->n_channels_2ghz = n;

		p->band_2ghz.band       = NL80211_BAND_2GHZ;
		p->band_2ghz.channels   = p->channels_2ghz;
		p->band_2ghz.n_channels = p->n_channels_2ghz;
		p->band_2ghz.bitrates   = vwifi_rates;
		p->band_2ghz.n_bitrates = ARRAY_SIZE(vwifi_rates);
		p->wiphy->bands[NL80211_BAND_2GHZ] = &p->band_2ghz;
	}

	/* 5 GHz: the mask indexes vwifi_unii_channels[]. */
	n = 0;
	for (i = 0; i < ARRAY_SIZE(vwifi_unii_channels); i++)
		if (p->caps.supported_channels_5 & BIT_ULL(i))
			n++;

	if (n) {
		p->channels_5ghz = devm_kcalloc(p->dev, n,
						sizeof(*p->channels_5ghz),
						GFP_KERNEL);
		if (!p->channels_5ghz)
			return -ENOMEM;

		n = 0;
		for (i = 0; i < ARRAY_SIZE(vwifi_unii_channels); i++) {
			if (!(p->caps.supported_channels_5 & BIT_ULL(i)))
				continue;
			p->channels_5ghz[n].band        = NL80211_BAND_5GHZ;
			p->channels_5ghz[n].center_freq =
				5000 + 5 * vwifi_unii_channels[i];
			p->channels_5ghz[n].hw_value =
				p->channels_5ghz[n].center_freq;
			p->channels_5ghz[n].max_power = 20;
			n++;
		}
		p->n_channels_5ghz = n;

		p->band_5ghz.band       = NL80211_BAND_5GHZ;
		p->band_5ghz.channels   = p->channels_5ghz;
		p->band_5ghz.n_channels = p->n_channels_5ghz;
		p->band_5ghz.bitrates   = vwifi_rates + VWIFI_CCK_RATES;
		p->band_5ghz.n_bitrates =
			ARRAY_SIZE(vwifi_rates) - VWIFI_CCK_RATES;
		p->wiphy->bands[NL80211_BAND_5GHZ] = &p->band_5ghz;
	}

	if (!p->n_channels_2ghz && !p->n_channels_5ghz) {
		dev_err(p->dev, "device reports no usable channels\n");
		return -ENODEV;
	}
	return 0;
}

/* ============================================================
 * Cipher / AKM translation
 * ============================================================ */

static u16 vwifi_cipher_from_nl(u32 suite)
{
	switch (suite) {
	case WLAN_CIPHER_SUITE_WEP40:	return VWIFI_CIPHER_WEP40;
	case WLAN_CIPHER_SUITE_WEP104:	return VWIFI_CIPHER_WEP104;
	case WLAN_CIPHER_SUITE_TKIP:	return VWIFI_CIPHER_TKIP;
	case WLAN_CIPHER_SUITE_CCMP:	return VWIFI_CIPHER_CCMP128;
	case WLAN_CIPHER_SUITE_GCMP_256:return VWIFI_CIPHER_GCMP256;
	case WLAN_CIPHER_SUITE_AES_CMAC:return VWIFI_CIPHER_BIP_CMAC128;
	case WLAN_CIPHER_SUITE_BIP_GMAC_256:return VWIFI_CIPHER_BIP_GMAC256;
	default:			return VWIFI_CIPHER_NONE;
	}
}

static u16 vwifi_akm_from_nl(u32 suite)
{
	switch (suite) {
	/* The SHA-256 variants differ only in the RSN element, which
	 * wpa_supplicant supplies. */
	case WLAN_AKM_SUITE_PSK_SHA256:
	case WLAN_AKM_SUITE_PSK:	return VWIFI_AKM_PSK;
	case WLAN_AKM_SUITE_SAE:	return VWIFI_AKM_SAE;
	case WLAN_AKM_SUITE_8021X_SHA256:
	case WLAN_AKM_SUITE_8021X:	return VWIFI_AKM_8021X;
	case WLAN_AKM_SUITE_8021X_SUITE_B_192:return VWIFI_AKM_8021X_192;
	default:			return VWIFI_AKM_NONE;
	}
}

static u16 vwifi_auth_from_nl(enum nl80211_auth_type t)
{
	switch (t) {
	case NL80211_AUTHTYPE_SHARED_KEY:	return VWIFI_AUTH_SHARED;
	case NL80211_AUTHTYPE_SAE:		return VWIFI_AUTH_SAE;
	default:				return VWIFI_AUTH_OPEN;
	}
}

/* ============================================================
 * Scan bookkeeping
 *
 * p->scan_req is touched from the cfg80211 ops (under the wiphy lock)
 * and from the response workqueue (which is NOT under it), so every
 * transition goes through ring_lock. Claiming rather than reading means
 * exactly one context can ever complete a given request -- completing
 * one twice is a use-after-free, since cfg80211 owns the memory.
 * ============================================================ */

struct cfg80211_scan_request *vwifi_scan_claim(struct vwifi_priv *p)
{
	struct cfg80211_scan_request *req;
	unsigned long flags;

	spin_lock_irqsave(&p->ring_lock, flags);
	req = p->scan_req;
	p->scan_req = NULL;
	spin_unlock_irqrestore(&p->ring_lock, flags);
	return req;
}

/*
 * If SCAN_COMPLETE is ever lost, scan_req would stay set and every
 * later scan would fail with -EBUSY for the lifetime of the module.
 */
void vwifi_scan_timeout_fn(struct work_struct *work)
{
	struct vwifi_priv *p = container_of(to_delayed_work(work),
					    struct vwifi_priv, scan_timeout);
	struct cfg80211_scan_request *req = vwifi_scan_claim(p);
	struct cfg80211_scan_info info = { .aborted = true };

	if (!req)
		return;

	dev_warn(p->dev, "scan timed out with no SCAN_COMPLETE\n");
	cfg80211_scan_done(req, &info);
}

/*
 * End our scan now, as aborted, if one is outstanding. Called when the
 * interface stops and for NL80211_CMD_ABORT_SCAN.
 *
 * The interface-down case is the one that matters. cfg80211 checks at
 * NETDEV_DOWN that the driver has finished any scan on the interface;
 * if not it warns and completes and frees the request itself. Our
 * scan_req would then still point at the freed request, and the device's
 * SCAN_COMPLETE a moment later would complete it a second time: a
 * use-after-free that ended in "kernel BUG at net/wireless/core.h" the
 * first time anyone took this interface down mid-scan (2026-12-20).
 * Claiming it here means that late completion finds nothing to claim.
 */
void vwifi_scan_abort(struct vwifi_priv *p)
{
	struct cfg80211_scan_info info = { .aborted = true };
	struct cfg80211_scan_request *req = vwifi_scan_claim(p);

	if (!req)
		return;

	cancel_delayed_work(&p->scan_timeout);
	/* Best effort: stop the device sweeping. Its own completion, if it
	 * still sends one, is dropped by handle_scan_complete. */
	vwifi_ctrl_cmd(p, VWIFI_OP_SCAN_ABORT, NULL, 0, NULL, 0, NULL);
	cfg80211_scan_done(req, &info);
}

/* ============================================================
 * cfg80211 operations
 * ============================================================ */

static int vwifi_op_scan(struct wiphy *wiphy,
			 struct cfg80211_scan_request *request)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);
	u8 buf[sizeof(struct vwifi_scan_req) + 4 * 34];
	struct vwifi_scan_req *req = (void *)buf;
	u32 len = sizeof(*req);
	unsigned long irqflags;
	unsigned int i, j;
	bool busy;
	int ret;

	spin_lock_irqsave(&p->ring_lock, irqflags);
	busy = p->scan_req != NULL;
	spin_unlock_irqrestore(&p->ring_lock, irqflags);
	if (busy)
		return -EBUSY;

	memset(buf, 0, sizeof(buf));
	req->dwell_ms = 100;

	/* Translate the requested channel list into the device's two
	 * masks. An empty mask means "all", which is what cfg80211 asking
	 * for every channel amounts to anyway. */
	for (i = 0; i < request->n_channels; i++) {
		u32 freq = request->channels[i]->center_freq;

		if (freq == 2484) {
			req->channel_mask_24 |= BIT(14);
		} else if (freq >= 2412 && freq <= 2472) {
			req->channel_mask_24 |= BIT((freq - 2407) / 5);
		} else if (freq >= 5000) {
			u8 ch = (freq - 5000) / 5;

			for (j = 0; j < ARRAY_SIZE(vwifi_unii_channels); j++) {
				if (vwifi_unii_channels[j] == ch) {
					req->channel_mask_5 |= BIT_ULL(j);
					break;
				}
			}
		}
	}

	/* Directed SSIDs, capped at what the device advertised. */
	req->num_ssids = min_t(u16, request->n_ssids, VWIFI_MAX_SCAN_SSIDS);

	for (i = 0; i < req->num_ssids; i++) {
		u8 *entry = buf + sizeof(*req) + i * 34;
		u8 ssid_len = min_t(u8, request->ssids[i].ssid_len, 32);

		entry[0] = ssid_len;
		memcpy(entry + 1, request->ssids[i].ssid, ssid_len);
		len += 34;
	}

	/*
	 * Submit BEFORE publishing the request. vwifi_ctrl_cmd() drains
	 * the response ring inline, so publishing first would let a stale
	 * SCAN_COMPLETE from the previous scan complete this brand-new
	 * one -- cfg80211 warns, and the new scan then hangs forever.
	 */
	ret = vwifi_ctrl_cmd(p, VWIFI_OP_SCAN, buf, len, NULL, 0, NULL);
	if (ret) {
		dev_warn(p->dev, "SCAN rejected by device: %d\n", ret);
		return ret;
	}

	/*
	 * An empty scan is the hardest thing to debug from userspace,
	 * because "no networks" looks the same whether nothing was on the
	 * air, the device never scanned, or the driver dropped what came
	 * back. Log what was actually asked for so the next line in dmesg
	 * can be compared against it.
	 */
	p->scan_bss_count = 0;
	dev_dbg(p->dev,
		"scan: %u chan requested -> mask24=0x%04x mask5=0x%llx, %u ssid(s), dwell %u ms\n",
		request->n_channels, req->channel_mask_24,
		(unsigned long long)req->channel_mask_5,
		req->num_ssids, req->dwell_ms);

	spin_lock_irqsave(&p->ring_lock, irqflags);
	p->scan_req = request;
	spin_unlock_irqrestore(&p->ring_lock, irqflags);

	/*
	 * mod_delayed_work(), not schedule_delayed_work(): the latter is a
	 * no-op when the work is already pending, and it can be. If a scan
	 * loses its SCAN_COMPLETE, this backstop fires and is briefly
	 * queued; a scan starting in that window would silently get no
	 * backstop of its own, and if it also lost its completion nothing
	 * would ever call cfg80211_scan_done(). `iw scan` then blocks until
	 * its netlink socket overflows -- which reports as ENOBUFS several
	 * minutes later and says nothing about scanning at all.
	 */
	mod_delayed_work(system_wq, &p->scan_timeout,
			 msecs_to_jiffies(VWIFI_SCAN_TIMEOUT_MS));
	return 0;
}

static void vwifi_op_abort_scan(struct wiphy *wiphy, struct wireless_dev *wdev)
{
	vwifi_scan_abort(wiphy_priv(wiphy));
}

/* Take the pending connect, if any: its BSS reference passes to the caller. */
static bool vwifi_conn_take(struct vwifi_priv *p, struct cfg80211_bss **bss)
{
	unsigned long flags;
	bool was;

	spin_lock_irqsave(&p->ring_lock, flags);
	was = p->connecting;
	p->connecting = false;
	*bss = p->conn_bss;
	p->conn_bss = NULL;
	spin_unlock_irqrestore(&p->ring_lock, flags);
	return was;
}

/*
 * The BSS to hand cfg80211 with a connect result. cfg80211 needs one in
 * its table: given none it looks the BSSID up itself, and an entry more
 * than 30 s old has expired by then -- NetworkManager will connect from
 * a scan that old -- so the lookup fails, cfg80211 WARNs (sme.c,
 * bss_not_found) and the connection is left half made. Seen 1 in 10
 * connects before this.
 */
static struct cfg80211_bss *vwifi_conn_bss(struct vwifi_priv *p,
					   struct cfg80211_bss *held,
					   const u8 *bssid, bool success)
{
	struct ieee80211_channel *chan;
	u8 ie[2 + IEEE80211_MAX_SSID_LEN];

	if (held && ether_addr_equal(held->bssid, bssid))
		return held;
	if (held)
		cfg80211_put_bss(p->wiphy, held);

	held = cfg80211_get_bss(p->wiphy, NULL, bssid, NULL, 0,
				IEEE80211_BSS_TYPE_ESS, IEEE80211_PRIVACY_ANY);
	if (held || !success || !p->conn_freq)
		return held;

	/* Not even a stale entry: make a minimal one, as brcmfmac does. */
	chan = ieee80211_get_channel(p->wiphy, p->conn_freq);
	if (!chan)
		return NULL;
	ie[0] = WLAN_EID_SSID;
	ie[1] = p->conn_ssid_len;
	memcpy(ie + 2, p->conn_ssid, p->conn_ssid_len);
	return cfg80211_inform_bss(p->wiphy, chan, CFG80211_BSS_FTYPE_UNKNOWN,
				   bssid, 0, WLAN_CAPABILITY_ESS, 100,
				   ie, 2 + p->conn_ssid_len, 0, GFP_KERNEL);
}

static int vwifi_op_connect(struct wiphy *wiphy, struct net_device *ndev,
			    struct cfg80211_connect_params *sme)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);
	struct cfg80211_bss *bss, *old;
	unsigned long flags;
	u8 *buf;
	struct vwifi_connect_req *req;
	u32 len;
	int ret;

	if (sme->ssid_len > 32)
		return -EINVAL;

	len = sizeof(*req) + sme->ie_len;
	buf = kzalloc(len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	req = (void *)buf;
	if (sme->bssid)
		ether_addr_copy(req->bssid, sme->bssid);
	req->ssid_len = sme->ssid_len;
	memcpy(req->ssid, sme->ssid, sme->ssid_len);
	/*
	 * Take a channel from either source cfg80211 offers. wpa_supplicant
	 * leaves ->channel NULL when it is willing to let the driver roam
	 * and only fills ->channel_hint from the BSS it picked; without the
	 * hint the device would associate on whatever it was last tuned to,
	 * which after a scan is the pre-scan channel -- nothing in
	 * particular on a radio that has never been tuned.
	 */
	if (sme->channel)
		req->channel_freq = sme->channel->center_freq;
	else if (sme->channel_hint)
		req->channel_freq = sme->channel_hint->center_freq;

	req->auth_algo = vwifi_auth_from_nl(sme->auth_type);
	req->cipher_pairwise = sme->crypto.n_ciphers_pairwise ?
		vwifi_cipher_from_nl(sme->crypto.ciphers_pairwise[0]) :
		VWIFI_CIPHER_NONE;
	req->cipher_group = sme->crypto.cipher_group ?
		vwifi_cipher_from_nl(sme->crypto.cipher_group) :
		VWIFI_CIPHER_NONE;
	req->akm_suite = sme->crypto.n_akm_suites ?
		vwifi_akm_from_nl(sme->crypto.akm_suites[0]) :
		VWIFI_AKM_NONE;

	if (sme->mfp != NL80211_MFP_NO)
		req->flags |= VWIFI_CONNECT_F_MFP;

	if (sme->ie_len) {
		req->assoc_ie_len = sme->ie_len;
		memcpy(buf + sizeof(*req), sme->ie, sme->ie_len);
	}

	/* Hold the target BSS until the result (see vwifi_conn_bss). */
	bss = cfg80211_get_bss(wiphy, sme->channel ?: sme->channel_hint,
			       sme->bssid ?: sme->bssid_hint,
			       sme->ssid, sme->ssid_len,
			       IEEE80211_BSS_TYPE_ESS, IEEE80211_PRIVACY_ANY);
	vwifi_conn_take(p, &old);
	spin_lock_irqsave(&p->ring_lock, flags);
	p->connecting = true;
	p->conn_bss = bss;
	p->conn_freq = req->channel_freq;
	p->conn_ssid_len = sme->ssid_len;
	memcpy(p->conn_ssid, sme->ssid, sme->ssid_len);
	spin_unlock_irqrestore(&p->ring_lock, flags);
	if (old)
		cfg80211_put_bss(wiphy, old);

	ret = vwifi_ctrl_cmd(p, VWIFI_OP_CONNECT, buf, len, NULL, 0, NULL);
	kfree(buf);
	if (ret && vwifi_conn_take(p, &bss) && bss)
		cfg80211_put_bss(wiphy, bss);

	/*
	 * Return the error and report NOTHING. A non-zero return from
	 * .connect means the attempt never started, and cfg80211 tears its
	 * own state down and answers userspace with the errno. Calling
	 * cfg80211_connect_result() as well would fire a CONNECT event at
	 * a wdev that has just been reset, after userspace already saw the
	 * failure -- which desynchronizes wpa_supplicant's state machine.
	 */
	return ret;
}

/* ============================================================
 * SAE (WPA3-Personal), by cfg80211 external authentication
 *
 * The device cannot compute SAE and neither can this driver, so
 * wpa_supplicant does: we ask it to with an EXTERNAL_AUTH event, it
 * sends its Commit and Confirm through .mgmt_tx, the AP's come back as
 * received management frames, and .external_auth delivers the verdict.
 * The device then associates. See struct vwifi_sae_auth.
 * ============================================================ */

static int vwifi_sae_send(struct vwifi_priv *p, u16 transaction, u16 status,
			  const u8 *body, u16 body_len)
{
	struct vwifi_sae_auth *a;
	int ret;

	a = kzalloc(sizeof(*a) + body_len, GFP_KERNEL);
	if (!a)
		return -ENOMEM;
	ether_addr_copy(a->bssid, p->sae_bssid);
	a->transaction = transaction;
	a->status = status;
	a->body_len = body_len;
	if (body_len)
		memcpy(a + 1, body, body_len);
	ret = vwifi_ctrl_cmd(p, VWIFI_OP_SAE_AUTH, a, sizeof(*a) + body_len,
			     NULL, 0, NULL);
	kfree(a);
	return ret;
}

static int vwifi_op_external_auth(struct wiphy *wiphy, struct net_device *ndev,
				  struct cfg80211_external_auth_params *params)
{
	return vwifi_sae_send(wiphy_priv(wiphy), 0, params->status, NULL, 0);
}

/* SAE authentication frames only; the device builds everything else. */
static int vwifi_op_mgmt_tx(struct wiphy *wiphy, struct wireless_dev *wdev,
			    struct cfg80211_mgmt_tx_params *params, u64 *cookie)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);
	const struct ieee80211_mgmt *m = (const void *)params->buf;
	const size_t hdr = offsetof(struct ieee80211_mgmt, u.auth.variable);
	u16 seq;
	int ret;

	if (params->len < hdr || !ieee80211_is_auth(m->frame_control) ||
	    le16_to_cpu(m->u.auth.auth_alg) != WLAN_AUTH_SAE)
		return -EOPNOTSUPP;
	seq = le16_to_cpu(m->u.auth.auth_transaction);
	if (seq != 1 && seq != 2)
		return -EINVAL;

	ret = vwifi_sae_send(p, seq, le16_to_cpu(m->u.auth.status_code),
			     params->buf + hdr, params->len - hdr);
	if (ret)
		return ret;

	*cookie = get_random_u32() | 1;
	if (!params->dont_wait_for_ack)
		cfg80211_mgmt_tx_status(wdev, *cookie, params->buf,
					params->len, true, GFP_KERNEL);
	return 0;
}

/*
 * Ask userspace to authenticate. cfg80211 addresses the request to
 * whoever owns the connect, which nl80211 records only once .connect has
 * returned -- and the device asks from inside it. Taking the wiphy lock
 * waits for that; it cannot be done in the event handler, because
 * .connect holds the lock while it waits for the response queue.
 */
void vwifi_sae_start_fn(struct work_struct *work)
{
	struct vwifi_priv *p = container_of(work, struct vwifi_priv, sae_work);
	struct cfg80211_external_auth_params ea = {};
	int ret = -ENOTCONN;

	wiphy_lock(p->wiphy);
	if (p->connecting && p->ndev) {
		ea.action = NL80211_EXTERNAL_AUTH_START;
		ether_addr_copy(ea.bssid, p->sae_bssid);
		ea.ssid.ssid_len = p->conn_ssid_len;
		memcpy(ea.ssid.ssid, p->conn_ssid, p->conn_ssid_len);
		ea.key_mgmt_suite = WLAN_AKM_SUITE_SAE;
		ret = cfg80211_external_auth_request(p->ndev, &ea, GFP_KERNEL);
	}
	wiphy_unlock(p->wiphy);
	if (ret)
		dev_warn(p->dev, "SAE: could not ask userspace to authenticate: %d\n",
			 ret);
}

static void handle_sae(struct vwifi_priv *p, const void *payload, u32 len)
{
	const struct vwifi_sae_ev *ev = payload;

	if (len < sizeof(*ev) || len < sizeof(*ev) + ev->frame_len || !p->ndev)
		return;

	switch (ev->kind) {
	case VWIFI_SAE_EV_COMMIT_NEEDED:
		ether_addr_copy(p->sae_bssid, ev->bssid);
		schedule_work(&p->sae_work);
		break;
	case VWIFI_SAE_EV_COMMIT_RX:
	case VWIFI_SAE_EV_CONFIRM_RX:
		cfg80211_rx_mgmt(&p->wdev, p->conn_freq, 0,
				 (const u8 *)(ev + 1), ev->frame_len, 0);
		break;
	default:
		/* CONFIRM_RESEND: wpa_supplicant has its own retransmit
		 * timer. ERROR: an ASSOC_RESULT follows and says so. */
		break;
	}
}

static int vwifi_op_disconnect(struct wiphy *wiphy, struct net_device *ndev,
			       u16 reason_code)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);
	struct vwifi_disconnect_req req = { .reason_code = reason_code };
	struct cfg80211_bss *bss;
	int ret;

	/* A connect still in flight is abandoned: cfg80211 forgets it on
	 * return, so its result, if the device still sends one, is stale. */
	if (vwifi_conn_take(p, &bss) && bss)
		cfg80211_put_bss(wiphy, bss);

	ret = vwifi_ctrl_cmd(p, VWIFI_OP_DISCONNECT, &req, sizeof(req),
			     NULL, 0, NULL);

	/*
	 * Report the disconnect now rather than on the device's event. On
	 * interface removal (rmmod, unbind) cfg80211 calls this from
	 * unregister_netdev() after remove() has already stopped event
	 * processing, so the event would never be handled and cfg80211
	 * would unregister a wdev it still thinks is connected (WARN in
	 * _cfg80211_unregister_wdev). The event, when it comes, finds
	 * nothing connected and is ignored.
	 */
	if (p->connected) {
		p->connected = false;
		eth_zero_addr(p->bssid);
		netif_carrier_off(ndev);
		cfg80211_disconnected(ndev, reason_code, NULL, 0, true,
				      GFP_KERNEL);
	}
	return ret;
}

static int vwifi_op_add_key(struct wiphy *wiphy, struct net_device *ndev,
			    int link_id, u8 key_index, bool pairwise,
			    const u8 *mac_addr, struct key_params *params)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);
	struct vwifi_key key;

	if (params->key_len > sizeof(key.key))
		return -EINVAL;

	memset(&key, 0, sizeof(key));
	if (mac_addr)
		ether_addr_copy(key.id.mac, mac_addr);
	key.id.key_idx  = key_index;
	key.id.pairwise = pairwise ? 1 : 0;
	key.cipher      = vwifi_cipher_from_nl(params->cipher);
	key.key_len     = params->key_len;
	memcpy(key.key, params->key, params->key_len);

	return vwifi_ctrl_cmd(p, VWIFI_OP_SET_KEY, &key, sizeof(key),
			      NULL, 0, NULL);
}

static int vwifi_op_del_key(struct wiphy *wiphy, struct net_device *ndev,
			    int link_id, u8 key_index, bool pairwise,
			    const u8 *mac_addr)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);
	struct vwifi_key_id id;

	memset(&id, 0, sizeof(id));
	if (mac_addr)
		ether_addr_copy(id.mac, mac_addr);
	id.key_idx  = key_index;
	id.pairwise = pairwise ? 1 : 0;

	return vwifi_ctrl_cmd(p, VWIFI_OP_DEL_KEY, &id, sizeof(id),
			      NULL, 0, NULL);
}

/*
 * The device tracks the default key implicitly from what has been
 * installed, so there is nothing to send. Returning an error here would
 * fail association, so accept and ignore.
 */
static int vwifi_op_set_default_key(struct wiphy *wiphy,
				    struct net_device *ndev, int link_id,
				    u8 key_index, bool unicast, bool multicast)
{
	return 0;
}

/*
 * TX power. Without these, "iw dev <dev> info" simply omits the txpower
 * line -- nl80211 has nothing to report, because it asks the driver.
 *
 * The value is advertised, not enforced: the medium's propagation model
 * uses per-node TX power set on the hub's control socket (SET_TXPOWER),
 * not anything the guest asks for. Accepting the set and reporting it
 * back is honest about that -- it is what the radio claims, and the
 * medium is free to disagree.
 */
/*
 * The #ifdefs in these op signatures come from the Makefile, which reads
 * the kernel's own cfg80211.h: see the note there on why not
 * LINUX_VERSION_CODE.
 */
static int vwifi_op_set_tx_power(struct wiphy *wiphy, struct wireless_dev *wdev,
#ifdef VWIFI_TXPOWER_RADIO_IDX
				 int radio_idx,
#endif
				 enum nl80211_tx_power_setting type, int mbm)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);

	switch (type) {
	case NL80211_TX_POWER_AUTOMATIC:
		p->tx_power_dbm = VWIFI_DEFAULT_TX_POWER_DBM;
		return 0;
	case NL80211_TX_POWER_LIMITED:
	case NL80211_TX_POWER_FIXED:
		if (mbm < 0)
			return -EINVAL;
		p->tx_power_dbm = MBM_TO_DBM(mbm);
		return 0;
	default:
		return -EINVAL;
	}
}

static int vwifi_op_get_tx_power(struct wiphy *wiphy, struct wireless_dev *wdev,
#ifdef VWIFI_GET_TXPOWER_RADIO_IDX
				 int radio_idx,
#endif
#ifdef VWIFI_GET_TXPOWER_LINK_ID
				 unsigned int link_id,
#endif
				 int *dbm)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);

	*dbm = p->tx_power_dbm;
	return 0;
}

/*
 * Track the link's signal and raise CQM events across the threshold
 * wpa_supplicant set. Called from the RX interrupt, hence GFP_ATOMIC.
 * The average is a cheap 7/8 EWMA in dBm.
 */
void vwifi_signal_update(struct vwifi_priv *p, s8 rssi)
{
	int s = p->have_signal ? (p->signal * 7 + rssi) / 8 : rssi;
	s32 lo = p->cqm_thold - (s32)p->cqm_hyst;
	s32 hi = p->cqm_thold + (s32)p->cqm_hyst;

	p->signal = (s8)s;
	p->have_signal = true;

	if (!p->cqm_thold || !p->connected || !p->ndev)
		return;
	if (s < lo && p->cqm_state != -1) {
		p->cqm_state = -1;
		cfg80211_cqm_rssi_notify(p->ndev,
					 NL80211_CQM_RSSI_THRESHOLD_EVENT_LOW,
					 s, GFP_ATOMIC);
	} else if (s > hi && p->cqm_state != 1) {
		p->cqm_state = 1;
		cfg80211_cqm_rssi_notify(p->ndev,
					 NL80211_CQM_RSSI_THRESHOLD_EVENT_HIGH,
					 s, GFP_ATOMIC);
	}
}

static int vwifi_op_set_cqm_rssi_config(struct wiphy *wiphy,
					struct net_device *ndev,
					s32 rssi_thold, u32 rssi_hyst)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);

	p->cqm_thold = rssi_thold;	/* 0 turns it off */
	p->cqm_hyst  = rssi_hyst;
	p->cqm_state = 0;		/* report the current side next frame */
	return 0;
}

static int vwifi_op_get_station(struct wiphy *wiphy, struct net_device *ndev,
				const u8 *mac, struct station_info *sinfo)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);

	if (!p->connected || !ether_addr_equal(mac, p->bssid))
		return -ENOENT;

	sinfo->filled = BIT_ULL(NL80211_STA_INFO_TX_PACKETS) |
			BIT_ULL(NL80211_STA_INFO_RX_PACKETS) |
			BIT_ULL(NL80211_STA_INFO_TX_BYTES) |
			BIT_ULL(NL80211_STA_INFO_RX_BYTES);
	sinfo->tx_packets = ndev->stats.tx_packets;
	sinfo->rx_packets = ndev->stats.rx_packets;
	sinfo->tx_bytes   = ndev->stats.tx_bytes;
	sinfo->rx_bytes   = ndev->stats.rx_bytes;
	if (p->have_signal) {
		sinfo->filled |= BIT_ULL(NL80211_STA_INFO_SIGNAL) |
				 BIT_ULL(NL80211_STA_INFO_SIGNAL_AVG);
		sinfo->signal = p->signal;
		sinfo->signal_avg = p->signal;
	}
	return 0;
}

static int vwifi_op_change_iface(struct wiphy *wiphy, struct net_device *ndev,
				 enum nl80211_iftype type,
				 struct vif_params *params)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);
	int ret;

	switch (type) {
	case NL80211_IFTYPE_STATION:
		ret = vwifi_monitor_set_mode(p, false);
		break;
	case NL80211_IFTYPE_MONITOR:
		ret = vwifi_monitor_set_mode(p, true);
		break;
	default:
		return -EOPNOTSUPP;
	}

	/*
	 * Recording the new type is the driver's job: cfg80211 checks it
	 * after this returns (WARN in cfg80211_change_iface) and otherwise
	 * goes on treating a monitor interface as a station -- `iw dev`
	 * says "managed" and monitor tools refuse it.
	 */
	if (!ret)
		ndev->ieee80211_ptr->iftype = type;
	return ret;
}

/*
 * Park the radio on a channel for monitoring. In STA mode the channel
 * comes from the connect request instead, so this is monitor-only.
 */
static int vwifi_op_set_monitor_channel(struct wiphy *wiphy,
#ifdef VWIFI_MONCHAN_NETDEV
					struct net_device *ndev,
#endif
					struct cfg80211_chan_def *chandef)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);
	struct vwifi_channel ch;
	int ret;

	if (!chandef || !chandef->chan)
		return -EINVAL;

	memset(&ch, 0, sizeof(ch));
	ch.primary_freq = chandef->chan->center_freq;
	ch.flags = (chandef->chan->band == NL80211_BAND_5GHZ) ?
		VWIFI_CHAN_FLAG_5GHZ : VWIFI_CHAN_FLAG_2GHZ;
	if (chandef->center_freq1)
		ch.center_freq1 = chandef->center_freq1;

	ret = vwifi_ctrl_cmd(p, VWIFI_OP_SET_CHANNEL, &ch, sizeof(ch),
			     NULL, 0, NULL);
	if (!ret)
		p->monitor_freq = ch.primary_freq;
	return ret;
}

/*
 * Without this cfg80211 reports no channel for the interface, and tools
 * that check it refuse to run: aireplay-ng says "channel -1" and asks
 * for --ignore-negative-one. Legacy 20 MHz, which is all the device does.
 */
static int vwifi_op_get_channel(struct wiphy *wiphy, struct wireless_dev *wdev,
#ifdef VWIFI_GET_CHANNEL_LINK_ID
				unsigned int link_id,
#endif
				struct cfg80211_chan_def *chandef)
{
	struct vwifi_priv *p = wiphy_priv(wiphy);
	u32 freq = p->monitor ? p->monitor_freq :
		   (p->connected ? p->assoc_freq : 0);
	struct ieee80211_channel *chan;

	chan = freq ? ieee80211_get_channel(wiphy, freq) : NULL;
	if (!chan)
		return -ENODATA;
	cfg80211_chandef_create(chandef, chan, NL80211_CHAN_NO_HT);
	return 0;
}

static const struct cfg80211_ops vwifi_cfg80211_ops = {
	.scan			= vwifi_op_scan,
	.abort_scan		= vwifi_op_abort_scan,
	.connect		= vwifi_op_connect,
	.disconnect		= vwifi_op_disconnect,
	.external_auth		= vwifi_op_external_auth,
	.mgmt_tx		= vwifi_op_mgmt_tx,
	.add_key		= vwifi_op_add_key,
	.del_key		= vwifi_op_del_key,
	.set_default_key	= vwifi_op_set_default_key,
	.get_station		= vwifi_op_get_station,
	.set_tx_power		= vwifi_op_set_tx_power,
	.get_tx_power		= vwifi_op_get_tx_power,
	.change_virtual_intf	= vwifi_op_change_iface,
	.set_monitor_channel	= vwifi_op_set_monitor_channel,
	.get_channel		= vwifi_op_get_channel,
	.set_cqm_rssi_config	= vwifi_op_set_cqm_rssi_config,
};

const struct cfg80211_ops *vwifi_cfg80211_ops_get(void)
{
	return &vwifi_cfg80211_ops;
}

/* ============================================================
 * Device events -> cfg80211 notifications
 * ============================================================ */

static void handle_bss_found(struct vwifi_priv *p, const void *payload, u32 len)
{
	const struct vwifi_bss_entry *bss = payload;
	struct cfg80211_inform_bss data = {};
	struct ieee80211_channel *chan;
	const struct ieee80211_mgmt *mgmt;
	struct cfg80211_bss *cbss;
	u32 frame_len;

	if (len < sizeof(*bss)) {
		dev_warn(p->dev, "BSS_FOUND truncated: %u < %zu\n",
			 len, sizeof(*bss));
		return;
	}

	frame_len = bss->ie_len;
	if (frame_len < offsetof(struct ieee80211_mgmt, u.beacon.variable) ||
	    sizeof(*bss) + frame_len > len) {
		dev_warn(p->dev,
			 "BSS_FOUND %pM: bad frame length %u (payload %u)\n",
			 bss->bssid, frame_len, len);
		return;
	}

	/*
	 * A frequency the wiphy does not know about is the most likely
	 * reason for a silently empty scan: the device reports a channel
	 * outside the set built from GET_CAPS, and cfg80211 has nowhere to
	 * file the result. Worth a warning rather than a silent drop.
	 */
	chan = ieee80211_get_channel(p->wiphy, bss->channel_freq);
	if (!chan) {
		dev_warn(p->dev,
			 "BSS_FOUND %pM on unknown freq %u MHz -- dropped\n",
			 bss->bssid, bss->channel_freq);
		return;
	}

	data.chan   = chan;
	data.signal = bss->rssi * 100;	/* dBm -> mBm */

	/*
	 * The device sends the whole beacon or probe response, not just
	 * its IE tail, so hand cfg80211 the frame and let it parse. That
	 * keeps IE handling in one place rather than duplicating the
	 * parser here.
	 */
	mgmt = (const struct ieee80211_mgmt *)((const u8 *)payload +
					       sizeof(*bss));

	cbss = cfg80211_inform_bss_frame_data(p->wiphy, &data,
					      (struct ieee80211_mgmt *)mgmt,
					      frame_len, GFP_KERNEL);
	if (!cbss) {
		dev_warn(p->dev, "cfg80211 rejected BSS %pM (%u MHz, %u byte frame)\n",
			 bss->bssid, bss->channel_freq, frame_len);
		return;
	}

	p->scan_bss_count++;
	dev_dbg(p->dev, "BSS %pM %u MHz %d dBm, %u byte frame\n",
		bss->bssid, bss->channel_freq, bss->rssi, frame_len);
	cfg80211_put_bss(p->wiphy, cbss);
}

static void handle_scan_complete(struct vwifi_priv *p,
				 const void *payload, u32 len)
{
	struct cfg80211_scan_info info = {};
	struct cfg80211_scan_request *req = vwifi_scan_claim(p);

	/* No claim means no scan of ours is outstanding -- a stale
	 * completion from a previous one, or the timeout beat us here. */
	if (!req)
		return;

	cancel_delayed_work(&p->scan_timeout);

	if (len >= sizeof(s32))
		info.aborted = (*(const s32 *)payload) != 0;

	/*
	 * The one number worth having when a scan comes back empty: zero
	 * here means nothing reached the driver, so the question is on the
	 * device or the medium, not in this file. Run QEMU's device with
	 * verbose=on to see whether it observed any beacons at all.
	 */
	if (p->scan_bss_count == 0)
		dev_info(p->dev,
			 "scan complete%s: no BSS reported by the device\n",
			 info.aborted ? " (aborted)" : "");
	else
		/* Frames, not distinct BSSes: the device reports a beacon
		 * and a probe response separately for a BSS it has heard
		 * both from, and cfg80211 merges them by BSSID. */
		dev_dbg(p->dev, "scan complete%s: %u BSS frames\n",
			info.aborted ? " (aborted)" : "", p->scan_bss_count);

	cfg80211_scan_done(req, &info);
}

static void handle_assoc_result(struct vwifi_priv *p,
				const void *payload, u32 len)
{
	const struct vwifi_assoc_result *ar = payload;
	struct cfg80211_bss *bss;
	const u8 *resp_ie = NULL;
	u16 resp_ie_len = 0;

	if (len < sizeof(*ar) || !p->ndev)
		return;

	/* No connect pending: it was abandoned, or this is a duplicate. */
	if (!vwifi_conn_take(p, &bss)) {
		if (bss)
			cfg80211_put_bss(p->wiphy, bss);
		dev_dbg(p->dev, "assoc result %u with no connect pending: dropped\n",
			ar->status_code);
		return;
	}

	if (ar->ie_len && sizeof(*ar) + ar->ie_len <= len) {
		resp_ie = (const u8 *)payload + sizeof(*ar);
		resp_ie_len = ar->ie_len;
	}

	if (ar->status_code == 0) {
		ether_addr_copy(p->bssid, ar->bssid);
		p->have_signal = false;	/* a new link: no history */
		p->cqm_state = 0;
		p->connected = true;
		netif_carrier_on(p->ndev);
	}

	/* The BSS reference passes to cfg80211, success or not. */
	bss = vwifi_conn_bss(p, bss, ar->bssid, ar->status_code == 0);
	if (ar->status_code == 0)
		p->assoc_freq = (bss && bss->channel) ? bss->channel->center_freq :
							p->conn_freq;
	cfg80211_connect_bss(p->ndev, ar->bssid, bss, NULL, 0,
			     resp_ie, resp_ie_len, ar->status_code, GFP_KERNEL,
			     NL80211_TIMEOUT_UNSPECIFIED);
}

static void handle_disconnected(struct vwifi_priv *p,
				const void *payload, u32 len)
{
	const struct vwifi_disconnect_ev *ev = payload;
	struct cfg80211_bss *bss;
	u16 reason = WLAN_REASON_UNSPECIFIED;
	bool local = false;

	if (len >= sizeof(*ev)) {
		reason = ev->reason_code;
		local = ev->local != 0;
	}

	if (!p->ndev)
		return;

	/*
	 * Three cases. A connect still pending failed: report it as the
	 * connect's result, which is what cfg80211 is waiting for. Connected:
	 * an ordinary disconnect. Neither: the device confirming a disconnect
	 * we already reported (vwifi_op_disconnect), or of nothing at all --
	 * it answers DISCONNECT that way even when idle -- so nothing to say.
	 */
	if (vwifi_conn_take(p, &bss)) {
		cfg80211_connect_bss(p->ndev, NULL, bss, NULL, 0, NULL, 0,
				     WLAN_STATUS_UNSPECIFIED_FAILURE, GFP_KERNEL,
				     NL80211_TIMEOUT_UNSPECIFIED);
		return;
	}
	if (bss)
		cfg80211_put_bss(p->wiphy, bss);
	if (!p->connected)
		return;

	p->connected = false;
	eth_zero_addr(p->bssid);
	netif_carrier_off(p->ndev);

	cfg80211_disconnected(p->ndev, reason, NULL, 0, local, GFP_KERNEL);
}

static void handle_link_state(struct vwifi_priv *p,
			      const void *payload, u32 len)
{
	u32 up;

	if (len < sizeof(u32) || !p->ndev)
		return;

	up = *(const u32 *)payload;
	dev_info(p->dev, "medium link %s\n", up ? "up" : "down");

	/*
	 * This is the hub connection, not the 802.11 association. Losing
	 * it means the association is gone too, but the device sends its
	 * own DISCONNECTED for that — do not synthesise one here.
	 */
	if (!up && p->connected)
		netif_carrier_off(p->ndev);
}

void vwifi_handle_event(struct vwifi_priv *p, u16 event,
			const void *payload, u32 len)
{
	switch (event) {
	case VWIFI_EV_BSS_FOUND:
		handle_bss_found(p, payload, len);
		break;
	case VWIFI_EV_SCAN_COMPLETE:
		handle_scan_complete(p, payload, len);
		break;
	case VWIFI_EV_ASSOC_RESULT:
		handle_assoc_result(p, payload, len);
		break;
	case VWIFI_EV_DISCONNECTED:
		handle_disconnected(p, payload, len);
		break;
	case VWIFI_EV_KEY_INSTALLED:
		/* Informational: cfg80211 already believes the key is in. */
		break;
	case VWIFI_EV_LINK_STATE:
		handle_link_state(p, payload, len);
		break;
	case VWIFI_EV_SAE_AUTH:
		handle_sae(p, payload, len);
		break;
	case VWIFI_EV_MGMT_RX:
		/* Only needed for things like ANQP. STA-mode association is
		 * handled in the device, so nothing to do yet. */
		break;
	default:
		dev_dbg(p->dev, "unhandled event 0x%04x\n", event);
		break;
	}
}

/* ============================================================
 * Registration
 * ============================================================ */

/*
 * No iface_combinations here, deliberately.
 *
 * cfg80211 rejects a combination that permits only one interface --
 * wiphy_verify_combinations() in net/wireless/core.c:
 *
 *     // Combinations with just one interface aren't real,
 *     // however we make an exception for DFS.
 *     if (WARN_ON((c->max_interfaces < 2) && !c->radar_detect_widths))
 *             return -EINVAL;
 *
 * This driver supports exactly one interface at a time, so declaring a
 * combination for it made wiphy_register() fail with -EINVAL and a
 * WARNING backtrace. Combinations are optional; omitting them is how a
 * single-interface driver says what it can do. interface_modes still
 * advertises STA and monitor, and cfg80211 allows one of them at a time.
 */

static const u32 vwifi_cipher_suites[] = {
	WLAN_CIPHER_SUITE_CCMP,
	WLAN_CIPHER_SUITE_AES_CMAC,	/* only with VWIFI_CAP_SAE_MFP */
	WLAN_CIPHER_SUITE_GCMP_256,	/* these two: and VWIFI_CAP_WPA3 */
	WLAN_CIPHER_SUITE_BIP_GMAC_256,
};
#define VWIFI_N_CIPHERS_BASE 1

/* Authentication frames, both ways, for SAE. */
static const struct ieee80211_txrx_stypes
vwifi_mgmt_stypes[NUM_NL80211_IFTYPES] = {
	[NL80211_IFTYPE_STATION] = {
		.tx = BIT(IEEE80211_STYPE_AUTH >> 4),
		.rx = BIT(IEEE80211_STYPE_AUTH >> 4),
	},
};

int vwifi_cfg80211_init(struct vwifi_priv *p)
{
	struct net_device *ndev;
	struct vwifi_op_mode mode;
	u8 addr[ETH_ALEN];
	bool addr_is_random = false;
	u32 rsp_len = 0;
	int ret;

	/* Ask the device what it is before describing it to cfg80211. */
	ret = vwifi_ctrl_cmd(p, VWIFI_OP_GET_CAPS, NULL, 0,
			     &p->caps, sizeof(p->caps), &rsp_len);
	if (ret) {
		dev_err(p->dev, "GET_CAPS failed: %d\n", ret);
		return ret;
	}
	if (rsp_len < sizeof(p->caps)) {
		dev_err(p->dev, "short GET_CAPS response (%u bytes)\n", rsp_len);
		return -EPROTO;
	}

	ret = vwifi_build_channels(p);
	if (ret)
		return ret;

	/* Clamp to what vwifi_op_scan can actually encode -- the scan
	 * request carries at most four SSIDs. Advertising the device's
	 * number unchecked would also truncate into wiphy's u8. */
	p->wiphy->max_scan_ssids = min_t(u16, p->caps.max_scan_ssids ?: 4,
					 VWIFI_MAX_SCAN_SSIDS);
	/* struct vwifi_scan_req has nowhere to put probe-request IEs, so
	 * claiming support for them would be a lie. */
	p->wiphy->max_scan_ie_len = 0;
	p->wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	p->tx_power_dbm = VWIFI_DEFAULT_TX_POWER_DBM;
	p->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	/* Only offered if the device actually implements it -- monitor RX
	 * and injection both go through the device's raw path. */
	if (p->caps.caps & VWIFI_CAP_MONITOR)
		p->wiphy->interface_modes |= BIT(NL80211_IFTYPE_MONITOR);
	p->wiphy->cipher_suites = vwifi_cipher_suites;
	p->wiphy->n_cipher_suites = VWIFI_N_CIPHERS_BASE;
	if (p->caps.caps & VWIFI_CAP_SAE_MFP) {
		p->wiphy->n_cipher_suites = (p->caps.caps & VWIFI_CAP_WPA3) ?
			ARRAY_SIZE(vwifi_cipher_suites) : 2;
		p->wiphy->features |= NL80211_FEATURE_SAE;
		p->wiphy->mgmt_stypes = vwifi_mgmt_stypes;
	}

	/*
	 * Settle the station address BEFORE registering the wiphy.
	 *
	 * `-device vwifi-virt,mac=...` arrives here as caps.default_mac and
	 * nowhere else, and it is not enough to put it on the netdev: the
	 * address a wireless device reports as *permanent* is what userspace
	 * treats as the real one. NetworkManager randomizes a Wi-Fi MAC for
	 * scanning by default (wifi.scan-rand-mac-address) and restores the
	 * permanent address afterwards; with no permanent address to restore
	 * the interface simply keeps a random one, and the MAC the user
	 * configured never sticks. So it goes in three places that must
	 * agree: wiphy->perm_addr (what nl80211 reports), ndev->perm_addr
	 * (what ethtool reports), and the netdev's current address.
	 *
	 * An all-zero or multicast MAC from the device would register fine
	 * and then fail eth_validate_addr() at every ip-link-up, which is
	 * an opaque way to be broken.
	 */
	if (is_valid_ether_addr(p->caps.default_mac)) {
		memcpy(addr, p->caps.default_mac, ETH_ALEN);
	} else {
		dev_warn(p->dev,
			 "device reported an invalid MAC; using a random one\n");
		eth_random_addr(addr);
		addr_is_random = true;
	}
	memcpy(p->wiphy->perm_addr, addr, ETH_ALEN);

	ret = wiphy_register(p->wiphy);
	if (ret) {
		dev_err(p->dev, "wiphy_register failed: %d\n", ret);
		return ret;
	}

	ndev = alloc_netdev(0, "wlan%d", NET_NAME_ENUM, ether_setup);
	if (!ndev) {
		ret = -ENOMEM;
		goto err_wiphy;
	}

	p->ndev = ndev;
	ndev->netdev_ops = &vwifi_netdev_ops;
	ndev->needs_free_netdev = true;
	SET_NETDEV_DEV(ndev, p->dev);

	p->wdev.wiphy  = p->wiphy;
	p->wdev.netdev = ndev;
	p->wdev.iftype = NL80211_IFTYPE_STATION;
	ndev->ieee80211_ptr = &p->wdev;

	eth_hw_addr_set(ndev, addr);
	memcpy(ndev->perm_addr, addr, ETH_ALEN);
	/* Say so when we made the address up, rather than letting userspace
	 * treat an invention as the hardware's own. */
	if (addr_is_random)
		ndev->addr_assign_type = NET_ADDR_RANDOM;

	ret = register_netdev(ndev);
	if (ret) {
		dev_err(p->dev, "register_netdev failed: %d\n", ret);
		goto err_netdev;
	}

	netif_carrier_off(ndev);

	/* Park the device in STA mode and tell it the MAC we registered. */
	mode.mode = VWIFI_MODE_STA;
	vwifi_ctrl_cmd(p, VWIFI_OP_SET_OP_MODE, &mode, sizeof(mode),
		       NULL, 0, NULL);
	vwifi_ctrl_cmd(p, VWIFI_OP_SET_STA_MAC, ndev->dev_addr, ETH_ALEN,
		       NULL, 0, NULL);

	return 0;

err_netdev:
	free_netdev(ndev);
	p->ndev = NULL;
err_wiphy:
	wiphy_unregister(p->wiphy);
	return ret;
}

void vwifi_cfg80211_deinit(struct vwifi_priv *p)
{
	struct cfg80211_bss *bss;

	cancel_work_sync(&p->sae_work);
	if (p->ndev) {
		unregister_netdev(p->ndev);
		p->ndev = NULL;
	}
	/* A connect that never got its result still holds its BSS. */
	if (vwifi_conn_take(p, &bss), bss)
		cfg80211_put_bss(p->wiphy, bss);
	if (p->wiphy)
		wiphy_unregister(p->wiphy);
}
