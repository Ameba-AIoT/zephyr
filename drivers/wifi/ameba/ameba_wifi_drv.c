/*
 * Copyright (c) 2026 Realtek Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#if defined(CONFIG_BT_COEXIST)
#include "rtw_coex_ipc.h"
#endif
#include <zephyr/kernel.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/net_pkt.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/device.h>
#include <soc.h>
#include "diag.h"

#include "ameba_wifi.h"
#include <zephyr/net/wifi_nm.h>
#include <zephyr/net/conn_mgr/connectivity_wifi_mgmt.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ameba_wifi, CONFIG_WIFI_LOG_LEVEL);
/* use global iface pointer to support any ethernet driver */
/* necessary for wifi callback functions */
static struct net_if *ameba_wifi_iface[2];
static struct ameba_wifi_runtime ameba_data[2];

extern void (*p_wifi_join_info_free)(uint8_t iface_type);

K_MSGQ_DEFINE(ameba_wifi_msgq, sizeof(struct ameba_system_event),
	      CONFIG_AMEBA_WIFI_EVENT_QUEUE_SIZE, 4);
K_THREAD_STACK_DEFINE(ameba_wifi_event_stack, CONFIG_AMEBA_WIFI_EVENT_STACK_SIZE);

static struct k_thread ameba_wifi_event_thread;

/* wifi_connect_zephyr() blocks until association completes, keep it off net_mgmt */
K_THREAD_STACK_DEFINE(ameba_wifi_conn_stack, CONFIG_AMEBA_WIFI_CONNECT_STACK_SIZE);
static struct k_work_q ameba_wifi_conn_wq;
static struct k_work ameba_wifi_conn_work;
static struct ameba_wifi_conn_req ameba_conn_req;

/*
 * Bumped by every connect and disconnect request. A connect attempt whose
 * generation is no longer current was superseded (typically by a disconnect
 * issued while it was queued or associating) and must not bring the link up.
 */
static atomic_t ameba_conn_gen;
/* for add dhcp callback in mgmt_thread in net_mgmt */
static struct net_mgmt_event_callback ameba_dhcp_cb;

static int dev_init_done;
static unsigned char if_init_idx;

/* called in mgmt_thread in net_mgmt */
static void wifi_event_handler(struct net_mgmt_event_callback *cb, uint64_t mgmt_event,
			       struct net_if *iface)
{
	struct ameba_wifi_runtime *data = &ameba_data[STA_WLAN_INDEX];

	if (iface != ameba_wifi_iface[STA_WLAN_INDEX]) {
		return;
	}

	/*
	 * DHCP_BOUND is also raised after every lease renewal, report only once per
	 * association, and never for a lease left over from a previous association.
	 */
	if (mgmt_event == NET_EVENT_IPV4_DHCP_BOUND && !data->connect_reported &&
	    data->state == RTK_STA_CONNECTED) {
		data->connect_reported = 1;
		wifi_mgmt_raise_connect_result_event(iface, 0);
	}
}

/* for sema give to rtk_wifi_event_task */
int ameba_event_send_internal(int32_t event_id, void *event_data, size_t event_data_size,
			      uint32_t ticks_to_wait)
{
	struct ameba_system_event evt = {0};

	evt.event_id = event_id;

	if (event_data_size > sizeof(evt.event_info)) {
		LOG_ERR("MSG %d not find %d > %d", event_id, event_data_size,
			sizeof(evt.event_info));
		return -EIO;
	}

	if (event_data != NULL && event_data_size > 0) {
		memcpy(&evt.event_info, event_data, event_data_size);
	}

	/* Callers run in SDK tasks, never block them on a full queue */
	if (k_msgq_put(&ameba_wifi_msgq, &evt, K_TICKS(ticks_to_wait)) != 0) {
		LOG_ERR("Wi-Fi event %d dropped, queue full", event_id);
		return -ENOMEM;
	}

	return 0;
}

/* Runs in the SDK Wi-Fi event task, only translate and queue the event */
static void ameba_wifi_join_status_hdl(uint8_t *evt_info)
{
	const struct ameba_rtw_join_status_info *info =
		(const struct ameba_rtw_join_status_info *)evt_info;
	struct ameba_wifi_event_sta_disconnected disc = {0};

	switch (info->status) {
	case RTW_JOINSTATUS_SUCCESS:
		ameba_event_send_internal(RTK_WIFI_EVENT_STA_CONNECTED, NULL, 0, 0);
		break;
	case RTW_JOINSTATUS_FAIL:
		disc.reason = info->priv.fail.fail_reason;
		disc.join_fail = 1;
		ameba_event_send_internal(RTK_WIFI_EVENT_STA_DISCONNECTED, &disc, sizeof(disc), 0);
		break;
	case RTW_JOINSTATUS_DISCONNECT:
		/* A new connect request tears down the old link first, not a real loss */
		if (info->priv.disconnect.disconn_reason ==
		    RTW_DISCONN_RSN_APP_CONN_WITHOUT_DISCONN) {
			break;
		}
		disc.reason = info->priv.disconnect.disconn_reason;
		ameba_event_send_internal(RTK_WIFI_EVENT_STA_DISCONNECTED, &disc, sizeof(disc), 0);
		break;
	default:
		break;
	}
}

/* Overrides the weak table */
struct rtw_event_hdl_func_t event_external_hdl[] = {
	{RTW_EVENT_JOIN_STATUS, ameba_wifi_join_status_hdl},
};
uint16_t array_len_of_event_external_hdl = ARRAY_SIZE(event_external_hdl);

SRAMDRAM_ONLY_TEXT_SECTION
static int ameba_wifi_send(const struct device *dev, struct net_pkt *pkt)
{
	const int pkt_len = net_pkt_get_len(pkt);
	int idx;

	struct net_if *iface = net_pkt_iface(pkt);

	if (ameba_wifi_iface[STA_WLAN_INDEX] == iface) {
		idx = STA_WLAN_INDEX;
	} else {
		idx = SOFTAP_WLAN_INDEX;
	}

#if defined(CONFIG_WHC_HOST)
#if defined(CONFIG_SOC_SERIES_AMEBAD)
	(void)idx;
	(void)pkt;
	(void)pkt_len; /* single-core WiFi: TX handled by WiFi task */
#else
	whc_host_send_zephyr(idx, pkt, pkt_len);
#endif
#else
	rltk_wlan_send(idx, pkt, pkt_len);
#endif

	return 0;
}

/* Copy rx frame into a net_pkt, so the caller can release its rx buffer before
 * the frame goes through the net stack.
 */
SRAMDRAM_ONLY_TEXT_SECTION
void *eth_rtk_rx_alloc(uint8_t idx, void *buffer, uint16_t len)
{
	struct net_pkt *pkt;

	if (ameba_wifi_iface[idx] == NULL) {
		LOG_ERR("network interface unavailable");
		return NULL;
	}

	/* Caller holds the WiFi rx buffer, keep the wait short */
	pkt = net_pkt_rx_alloc_with_buffer(ameba_wifi_iface[idx], len, AF_UNSPEC, 0, K_MSEC(10));
	if (!pkt) {
		LOG_ERR("Failed to get net buffer");
		goto err;
	}

	if (net_pkt_write(pkt, buffer, len) < 0) {
		LOG_ERR("Failed to write pkt");
		net_pkt_unref(pkt);
		goto err;
	}

	return pkt;

err:
#if defined(CONFIG_NET_STATISTICS_WIFI)
	ameba_data[idx].stats.errors.rx++;
#endif

	return NULL;
}

/* Push a net_pkt from eth_rtk_rx_alloc() to the net stack */
SRAMDRAM_ONLY_TEXT_SECTION
int eth_rtk_rx_submit(uint8_t idx, void *pkt_addr)
{
	struct net_pkt *pkt = (struct net_pkt *)pkt_addr;
#if defined(CONFIG_NET_STATISTICS_WIFI)
	size_t len = net_pkt_get_len(pkt);
#endif

	if (net_recv_data(ameba_wifi_iface[idx], pkt) < 0) {
		LOG_ERR("Failed to push received data");
		net_pkt_unref(pkt);
#if defined(CONFIG_NET_STATISTICS_WIFI)
		ameba_data[idx].stats.errors.rx++;
#endif
		return -EIO;
	}

#if defined(CONFIG_NET_STATISTICS_WIFI)
	ameba_data[idx].stats.bytes.received += len;
	ameba_data[idx].stats.pkts.rx++;
#endif

	return 0;
}

/* should called in driver after rx */
SRAMDRAM_ONLY_TEXT_SECTION
int eth_rtk_rx(uint8_t idx, void *buffer, uint16_t len)
{
	void *pkt = eth_rtk_rx_alloc(idx, buffer, len);

	if (pkt == NULL) {
		return -EIO;
	}

	return eth_rtk_rx_submit(idx, pkt);
}

uint8_t *ameba_wifi_get_ip(uint8_t idx)
{
	struct net_if_ipv4 *ipv4;

	if (net_if_config_ipv4_get(ameba_wifi_iface[idx], &ipv4) < 0) {
		return NULL;
	}

	for (int i = 0; i < NET_IF_MAX_IPV4_ADDR; i++) {
		if (ipv4->unicast[i].ipv4.is_used) {
			return (uint8_t *)&ipv4->unicast[i].ipv4.address.in_addr;
		}
	}

	return NULL;
}

uint8_t *ameba_wifi_get_gw(uint8_t idx)
{
	struct net_if_ipv4 *ipv4;

	if (net_if_config_ipv4_get(ameba_wifi_iface[idx], &ipv4) < 0) {
		return NULL;
	}

	return (uint8_t *)&ipv4->gw;
}

/* Map an SDK RTW_80211_* wireless mode onto the highest Zephyr link mode it includes */
static enum wifi_link_mode ameba_wifi_wireless_mode(uint8_t wmode)
{
	if (wmode & RTW_80211_AX) {
		return WIFI_6;
	} else if (wmode & RTW_80211_AC) {
		return WIFI_5;
	} else if (wmode & RTW_80211_N) {
		return WIFI_4;
	} else if (wmode & RTW_80211_G) {
		return WIFI_3;
	} else if (wmode & RTW_80211_A) {
		return WIFI_2;
	} else if (wmode & RTW_80211_B) {
		return WIFI_1;
	}
	return WIFI_LINK_MODE_UNKNOWN;
}

/* Convert an SDK enum rtw_rate code into Mbps, 0 if unknown */
static float ameba_wifi_rate_mbps(uint8_t rate)
{
	const uint16_t *vht_rate_x10 =
		ameba_vht_rate_x10[wifi_user_config.sgi ? AMEBA_GI_SHORT : AMEBA_GI_LONG];

	if (rate >= RTW_RATE_HE1SS_MCS0 &&
	    rate < RTW_RATE_HE1SS_MCS0 + ARRAY_SIZE(ameba_he_rate_x10)) {
		return ameba_he_rate_x10[rate - RTW_RATE_HE1SS_MCS0] / 10.0f;
	}

	if (rate >= RTW_RATE_VHT1SS_MCS0 && rate < RTW_RATE_VHT1SS_MCS0 + AMEBA_VHT_MCS_NUM) {
		return vht_rate_x10[rate - RTW_RATE_VHT1SS_MCS0] / 10.0f;
	}

	if (rate >= RTW_RATE_MCS0 && rate < RTW_RATE_MCS0 + AMEBA_HT_MCS_NUM) {
		return vht_rate_x10[rate - RTW_RATE_MCS0] / 10.0f;
	}

	/* Legacy (CCK/OFDM) codes are the rate in units of 500 kbps */
	if (rate >= RTW_RATE_1M && rate <= RTW_RATE_54M) {
		return rate / 2.0f;
	}

	return 0.0f;
}

static enum wifi_security_type ameba_wifi_security_type(uint32_t rtw_security,
							enum wifi_mfp_options *mfp)
{
	*mfp = WIFI_MFP_DISABLE;

	switch (rtw_security & ~ENTERPRISE_ENABLED) {
	case RTW_SECURITY_OPEN:
		return WIFI_SECURITY_TYPE_NONE;
	case RTW_SECURITY_WEP_PSK:
	case RTW_SECURITY_WEP_SHARED:
		return WIFI_SECURITY_TYPE_WEP;
	case RTW_SECURITY_WPA_TKIP_PSK:
	case RTW_SECURITY_WPA_AES_PSK:
	case RTW_SECURITY_WPA_MIXED_PSK:
		return WIFI_SECURITY_TYPE_WPA_PSK;
	case RTW_SECURITY_WPA2_TKIP_PSK:
	case RTW_SECURITY_WPA2_AES_PSK:
	case RTW_SECURITY_WPA2_MIXED_PSK:
	case RTW_SECURITY_WPA2_AES_CMAC:
		return WIFI_SECURITY_TYPE_PSK;
	case RTW_SECURITY_WPA_WPA2_TKIP_PSK:
	case RTW_SECURITY_WPA_WPA2_AES_PSK:
	case RTW_SECURITY_WPA_WPA2_MIXED_PSK:
	case RTW_SECURITY_WPA2_WPA3_MIXED:
	case RTW_SECURITY_WPA3_OWE:
		return WIFI_SECURITY_TYPE_WPA_AUTO_PERSONAL;
	case RTW_SECURITY_WPA3_AES_PSK:
		*mfp = WIFI_MFP_REQUIRED;
		return WIFI_SECURITY_TYPE_SAE;
	default:
		return WIFI_SECURITY_TYPE_UNKNOWN;
	}
}

static int ameba_scan_done_cb(unsigned int scanned_AP_num, void *user_data)
{
	struct wifi_scan_result res;
	char *scan_buf;

	/* scanned no AP*/
	if (scanned_AP_num == 0) {
		LOG_DBG("No Wi-Fi AP found");
		goto report;
	}

	scan_buf = rtos_mem_zmalloc(scanned_AP_num * sizeof(struct rtw_scan_result));
	if (scan_buf == NULL) {
		LOG_DBG("Failed to malloc buffer to print scan results");
		goto report;
	}

	if (wifi_get_scan_records(&scanned_AP_num, scan_buf) < 0) {
		LOG_DBG("Unable to retrieve AP records");
		goto free_buf;
	}

	if (ameba_data[STA_WLAN_INDEX].scan_cb) {
		for (int i = 0; i < scanned_AP_num; i++) {
			struct rtw_scan_result *scanned_AP_info =
				(struct rtw_scan_result *)(scan_buf +
							   i * (sizeof(struct rtw_scan_result)));
			int ssid_len = MIN(scanned_AP_info->ssid.len, WIFI_SSID_MAX_LEN);

			memset(&res, 0, sizeof(struct wifi_scan_result));
			res.ssid_length = ssid_len;
			memcpy(res.ssid, scanned_AP_info->ssid.val, ssid_len);
			res.rssi = scanned_AP_info->signal_strength;
			res.channel = scanned_AP_info->channel;
			memcpy(res.mac, scanned_AP_info->bssid.octet, WIFI_MAC_ADDR_LEN);
			res.mac_length = WIFI_MAC_ADDR_LEN;
			if (res.channel > 14) {
				res.band = WIFI_FREQ_BAND_5_GHZ;
			} else {
				res.band = WIFI_FREQ_BAND_2_4_GHZ;
			}

			res.security =
				ameba_wifi_security_type(scanned_AP_info->security, &res.mfp);

			ameba_data[STA_WLAN_INDEX].scan_cb(ameba_wifi_iface[STA_WLAN_INDEX], 0,
							   &res);
			/* ensure notifications get delivered */
			k_yield();
		}
	}

free_buf:
	rtos_mem_free(scan_buf);

report:
	if (ameba_data[STA_WLAN_INDEX].scan_cb) {
		/* report end of scan event, callback in mgmt.c to inform upper */
		ameba_data[STA_WLAN_INDEX].scan_cb(ameba_wifi_iface[STA_WLAN_INDEX], 0, NULL);
		ameba_data[STA_WLAN_INDEX].scan_cb = NULL;
	}

	return 0;
}

void ameba_wifi_handle_connect_event(void)
{
	ameba_event_send_internal(RTK_WIFI_EVENT_STA_CONNECTED, NULL, 0, 0);
}

/* Map an SDK join failure onto a wifi_conn_status for the connect result */
static int ameba_wifi_join_fail_status(int32_t reason)
{
	switch (-reason) {
	case RTK_ERR_WIFI_CONN_INVALID_KEY:
	case RTK_ERR_WIFI_CONN_AUTH_PASSWORD_WRONG:
	case RTK_ERR_WIFI_CONN_4WAY_PASSWORD_WRONG:
		return WIFI_STATUS_CONN_WRONG_PASSWORD;
	default:
		return WIFI_STATUS_CONN_FAIL;
	}
}

static int ameba_wifi_status(const struct device *dev, struct wifi_iface_status *status);

/*
 * Notify NET_EVENT_WIFI_IFACE_STATUS subscribers of a STA state change.
 * ameba_wifi_status() does a blocking SDK query only while connected
 */
static void ameba_wifi_raise_sta_status(void)
{
	struct net_if *iface = ameba_wifi_iface[STA_WLAN_INDEX];
	struct wifi_iface_status status = {0};

	/* Reuse the iface_status handler so the event matches "wifi status" */
	(void)ameba_wifi_status(net_if_get_device(iface), &status);

	wifi_mgmt_raise_iface_status_event(iface, &status);
}

static void ameba_wifi_sta_connected(void)
{
	struct ameba_wifi_runtime *data = &ameba_data[STA_WLAN_INDEX];
	struct net_if *iface = ameba_wifi_iface[STA_WLAN_INDEX];

	if (data->state == RTK_STA_CONNECTED) {
		return;
	}

	/*
	 * Every association is reported twice (JOIN_STATUS and the connect call
	 * returning). After an app disconnect only a new connect request may bring
	 * the link up again, never a late duplicate of the old association.
	 */
	if (data->state != RTK_STA_CONNECTING && data->disconn_by_app) {
		return;
	}

	data->state = RTK_STA_CONNECTED;
	data->connect_reported = 0;
	/* A disconnect that never produced a link-down event must not mask the next loss */
	data->disconn_by_app = 0;

	if (IS_ENABLED(CONFIG_RTK_WIFI_STA_AUTO_DHCPV4) && data->dhcp_init == 0) {
		/* Later associations are picked up by DHCP on IF_UP */
		net_dhcpv4_start(iface);
		data->dhcp_init = 1;
	}

	/* Leaving dormant makes the iface oper-up, which conn_mgr tracks */
	net_if_dormant_off(iface);

	if (!IS_ENABLED(CONFIG_RTK_WIFI_STA_AUTO_DHCPV4)) {
		wifi_mgmt_raise_connect_result_event(iface, 0);
	}

	ameba_wifi_raise_sta_status();
}

static void ameba_wifi_sta_disconnected(const struct ameba_wifi_event_sta_disconnected *disc)
{
	struct ameba_wifi_runtime *data = &ameba_data[STA_WLAN_INDEX];
	struct net_if *iface = ameba_wifi_iface[STA_WLAN_INDEX];
	uint8_t prev_state = data->state;

	data->connect_reported = 0;

	if (data->disconn_by_app && !disc->join_fail) {
		/* ameba_wifi_disconnect() already reported the result */
		data->disconn_by_app = 0;
		return;
	}

	if (prev_state == RTK_STA_CONNECTING && !disc->join_fail) {
		/* Link-down of a previous association, the pending attempt reports itself */
		return;
	}

	if (prev_state == RTK_STA_CONNECTED) {
		/* Dormant drops the iface oper-down, DHCP releases its lease on IF_DOWN */
		net_if_dormant_on(iface);
		data->state = RTK_STA_STARTED;
		LOG_INF("Wi-Fi link lost, reason %d", disc->reason);
		/* Non-zero tells an unintended loss from an app disconnect (status 0) */
		wifi_mgmt_raise_disconnect_result_event(iface, WIFI_REASON_DISCONN_UNSPECIFIED);
		ameba_wifi_raise_sta_status();
	} else if (prev_state == RTK_STA_CONNECTING) {
		data->state = RTK_STA_STARTED;
		LOG_INF("Wi-Fi association failed, reason %d", disc->reason);
		wifi_mgmt_raise_connect_result_event(iface,
						     ameba_wifi_join_fail_status(disc->reason));
		ameba_wifi_raise_sta_status();
	}
}

static void ameba_wifi_event_task(void)
{
	struct ameba_system_event evt;

	while (1) {
		k_msgq_get(&ameba_wifi_msgq, &evt, K_FOREVER);

		switch (evt.event_id) {
		case RTK_WIFI_EVENT_STA_START:
			ameba_data[STA_WLAN_INDEX].state = RTK_STA_STARTED;
			net_eth_carrier_on(ameba_wifi_iface[STA_WLAN_INDEX]);
			break;
		case RTK_WIFI_EVENT_STA_STOP:
			ameba_data[STA_WLAN_INDEX].state = RTK_STA_STOPPED;
			net_eth_carrier_off(ameba_wifi_iface[STA_WLAN_INDEX]);
			break;
		case RTK_WIFI_EVENT_STA_CONNECTED:
			ameba_wifi_sta_connected();
			break;
		case RTK_WIFI_EVENT_STA_DISCONNECTED:
			ameba_wifi_sta_disconnected(&evt.event_info.sta_disconnected);
			break;
		case RTK_WIFI_EVENT_SCAN_DONE:
			break;
		case RTK_WIFI_EVENT_AP_STOP:
			ameba_data[SOFTAP_WLAN_INDEX].state = RTK_AP_STOPPED;
			net_eth_carrier_off(ameba_wifi_iface[SOFTAP_WLAN_INDEX]);
			break;
		case RTK_WIFI_EVENT_AP_STACONNECTED:
			ameba_data[SOFTAP_WLAN_INDEX].state = RTK_AP_CONNECTED;
			break;
		case RTK_WIFI_EVENT_AP_STADISCONNECTED:
			ameba_data[SOFTAP_WLAN_INDEX].state = RTK_AP_DISCONNECTED;
			break;
		default:
			break;
		}
	}
}

static int ameba_wifi_disconnect(const struct device *dev)
{
	int ret;
	struct ameba_wifi_runtime *data = dev->data;
	struct net_if *iface = ameba_wifi_iface[STA_WLAN_INDEX];

	/* Supersede any pending or in-flight connect attempt first */
	atomic_inc(&ameba_conn_gen);
	(void)k_work_cancel(&ameba_wifi_conn_work);

	/* The SDK reports this as RTW_JOINSTATUS_DISCONNECT, the event task ignores it */
	data->disconn_by_app = 1;
	ret = wifi_disconnect();

	/*
	 * Only go dormant: DHCP drops its lease on IF_DOWN and restarts on IF_UP by
	 * itself. Do not call net_dhcpv4_stop() here
	 */
	net_if_dormant_on(iface);

	data->connect_reported = 0;
	data->state = RTK_STA_STARTED;

	wifi_mgmt_raise_disconnect_result_event(iface, ret);
	/* Not connected any more, so this takes no blocking SDK query */
	ameba_wifi_raise_sta_status();

	return ret;
}

static void ameba_wifi_conn_work_handler(struct k_work *work)
{
	struct ameba_wifi_conn_req *req = &ameba_conn_req;
	uint32_t gen = req->gen;
	int ret;

	ARG_UNUSED(work);

	if (gen != (uint32_t)atomic_get(&ameba_conn_gen)) {
		/* Disconnected before the attempt started */
		return;
	}

	ret = wifi_connect_zephyr(req->ssid, req->ssid_len, req->psk_len ? req->psk : NULL,
				  req->psk_len, req->channel);

	if (gen != (uint32_t)atomic_get(&ameba_conn_gen)) {
		/*
		 * Disconnected while associating. wifi_disconnect() may have raced the
		 * join and lost, so drop whatever link this attempt left behind.
		 */
		if (ret == 0) {
			(void)wifi_disconnect();
		}
		return;
	}

	if (ret) {
		struct ameba_wifi_event_sta_disconnected disc = {
			.reason = ret,
			.join_fail = 1,
		};

		LOG_ERR("Failed to connect to Wi-Fi access point (%d)", ret);
		/* Funnel through the event task so the result is raised exactly once */
		ameba_event_send_internal(RTK_WIFI_EVENT_STA_DISCONNECTED, &disc, sizeof(disc), 0);
		return;
	}

	ameba_event_send_internal(RTK_WIFI_EVENT_STA_CONNECTED, NULL, 0, 0);
}

static int ameba_wifi_connect(const struct device *dev, struct wifi_connect_req_params *params)
{
	struct ameba_wifi_runtime *data = dev->data;
	struct ameba_wifi_conn_req *req = &ameba_conn_req;
	const uint8_t *psk;
	uint8_t psk_len;

	if (data->state == RTK_STA_CONNECTING) {
		return -EALREADY;
	}

	if (params->ssid_length == 0 || params->ssid_length > WIFI_SSID_MAX_LEN) {
		return -EINVAL;
	}

	if (params->security == WIFI_SECURITY_TYPE_PSK) {
		psk = params->psk;
		psk_len = params->psk_length;
	} else if (params->security == WIFI_SECURITY_TYPE_SAE ||
		   params->security == WIFI_SECURITY_TYPE_SAE_H2E ||
		   params->security == WIFI_SECURITY_TYPE_SAE_AUTO ||
		   params->security == WIFI_SECURITY_TYPE_FT_SAE) {
		psk = params->sae_password;
		psk_len = params->sae_password_length;
		if (psk_len == 0) {
			/* Stored credentials (CONNECT_STORED) only fill in psk */
			psk = params->psk;
			psk_len = params->psk_length;
		}
	} else if (params->security == WIFI_SECURITY_TYPE_NONE) {
		psk = NULL;
		psk_len = 0;
	} else {
		LOG_ERR("Authentication method not supported %d", params->security);
		return -EIO;
	}

	if (psk_len > sizeof(req->psk) - 1) {
		return -EINVAL;
	}

	if (data->state == RTK_STA_CONNECTED) {
		net_if_dormant_on(ameba_wifi_iface[STA_WLAN_INDEX]);
	}

	data->state = RTK_STA_CONNECTING;
	data->connect_reported = 0;

	memcpy(data->status.ssid, params->ssid, params->ssid_length);
	data->status.ssid[params->ssid_length] = '\0';

	/* params is only valid for the duration of this call */
	memcpy(req->ssid, params->ssid, params->ssid_length);
	req->ssid_len = params->ssid_length;
	if (psk_len > 0) {
		memcpy(req->psk, psk, psk_len);
	}
	req->psk[psk_len] = '\0';
	req->psk_len = psk_len;
	req->channel = (params->channel != WIFI_CHANNEL_ANY) ? params->channel : 0;
	req->gen = (uint32_t)atomic_inc(&ameba_conn_gen) + 1;

	k_work_submit_to_queue(&ameba_wifi_conn_wq, &ameba_wifi_conn_work);

	return 0;
}

static int ameba_wifi_scan(const struct device *dev, struct wifi_scan_params *params,
			   scan_result_cb_t cb)
{
	struct ameba_wifi_runtime *data = dev->data;
	int ret;

	if (data->scan_cb != NULL) {
		LOG_DBG("Scan callback in progress");
		return -EINPROGRESS;
	}

	p_wifi_join_info_free = NULL;
	data->scan_cb = cb;

	ret = wifi_scan_networks_zephyr((uint32_t)ameba_scan_done_cb);
	if (ret) {
		LOG_ERR("Failed to start Wi-Fi scanning");
		return -EAGAIN;
	}

	return 0;
}

static void configure_ap_mode(struct net_if *iface)
{
	struct in_addr ipaddr, netmask, gateway;

	if (net_addr_pton(AF_INET, CONFIG_RTK_AP_IPV4_ADDR, &ipaddr) < 0) {
		LOG_ERR("Invalid IP address");
		return;
	}

	if (net_addr_pton(AF_INET, CONFIG_RTK_AP_IPV4_NETMASK, &netmask) < 0) {
		LOG_ERR("Invalid netmask");
		return;
	}

	if (net_addr_pton(AF_INET, CONFIG_RTK_AP_IPV4_GATEWAY, &gateway) < 0) {
		LOG_ERR("Invalid gateway");
		return;
	}

	net_if_ipv4_addr_add(iface, &ipaddr, NET_ADDR_MANUAL, 0);
	net_if_ipv4_set_netmask_by_addr(iface, &ipaddr, &netmask);
	net_if_ipv4_set_gw(iface, &gateway);
}

static int ameba_wifi_ap_enable(const struct device *dev, struct wifi_connect_req_params *params)
{
	struct ameba_wifi_runtime *data = dev->data;
	int ret;

	configure_ap_mode(ameba_wifi_iface[1]);

	/* Build Wi-Fi configuration for AP mode */
	memcpy(data->status.ssid, params->ssid, params->ssid_length);
	data->status.ssid[params->ssid_length] = '\0';

	if (params->channel == WIFI_CHANNEL_ANY) {
		params->channel = 0;
	}

	if (params->security >= WIFI_SECURITY_TYPE_SAE &&
	    params->security <= WIFI_SECURITY_TYPE_SAE_AUTO) {
		ret = wifi_start_ap_zephyr((uint8_t *)params->ssid, params->ssid_length,
					   (uint8_t *)params->psk, params->psk_length,
					   params->channel, 1);
	} else {
		ret = wifi_start_ap_zephyr((uint8_t *)params->ssid, params->ssid_length,
					   (uint8_t *)params->psk, params->psk_length,
					   params->channel, 0);
	}

	if (ret) {
		LOG_ERR("Failed to enable Wi-Fi AP mode");
		return -EAGAIN;
	}

	net_eth_carrier_on(ameba_wifi_iface[SOFTAP_WLAN_INDEX]);
	ameba_data[SOFTAP_WLAN_INDEX].state = RTK_STAAP_STARTED;

	return 0;
}

static int ameba_wifi_ap_disable(const struct device *dev)
{
	(void)dev;

	int ret = wifi_stop_ap();

	net_eth_carrier_off(ameba_wifi_iface[SOFTAP_WLAN_INDEX]);
	ameba_data[SOFTAP_WLAN_INDEX].state = RTK_AP_STOPPED;

	return ret;
}

static int ameba_wifi_status(const struct device *dev, struct wifi_iface_status *status)
{
	struct ameba_wifi_runtime *data = dev->data;
	uint8_t idx = data->if_idx;
	uint32_t security_type = RTW_SECURITY_OPEN;
	uint8_t ssid_len = 0, wmode = 0;
	int channel = 0;
	union rtw_phy_stats phy_stats;
	union rtw_traffic_stats stats = {0};

	status->link_mode = WIFI_LINK_MODE_UNKNOWN;

	if (idx == STA_WLAN_INDEX && data->state >= RTK_STA_CONNECTED) {
		status->state = WIFI_STATE_COMPLETED;
		status->iface_mode = WIFI_MODE_INFRA;
	} else if (idx == SOFTAP_WLAN_INDEX && data->state >= RTK_STAAP_STARTED) {
		status->state = WIFI_SAP_IFACE_ENABLED;
		status->iface_mode = WIFI_MODE_AP;
	} else {
		/* Do not rely on the caller having zeroed the struct */
		status->state =
			(idx == STA_WLAN_INDEX) ? WIFI_STATE_DISCONNECTED : WIFI_SAP_IFACE_DISABLED;
		return 0;
	}

	if (wifi_get_setting_zephyr(idx, status->ssid, &ssid_len, status->bssid, &channel,
				    &security_type) != 0) {
		LOG_ERR("Failed to get Wi-Fi setting for iface %d", idx);
		return -EIO;
	}
	status->ssid_len = ssid_len;
	status->channel = channel;

	if (status->channel > 14) {
		status->band = WIFI_FREQ_BAND_5_GHZ;
	} else {
		status->band = WIFI_FREQ_BAND_2_4_GHZ;
	}

	if (idx == STA_WLAN_INDEX) {
		wifi_get_phy_stats(STA_WLAN_INDEX, NULL, &phy_stats);
		status->rssi = (int)phy_stats.sta.rssi;
		wifi_get_wireless_mode(&wmode);
	}

	status->security = ameba_wifi_security_type(security_type, &status->mfp);
	if (wmode) {
		status->link_mode = ameba_wifi_wireless_mode(wmode);
	}

	if (idx == STA_WLAN_INDEX) {
		if (wifi_get_traffic_stats(STA_WLAN_INDEX, &stats) == 0) {
			status->current_phy_tx_rate =
				ameba_wifi_rate_mbps(stats.sta.cur_tx_data_rate);
		}
	}

	return 0;
}

static void ameba_wifi_init(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);
	struct ameba_wifi_runtime *dev_data = dev->data;
	struct ethernet_context *eth_ctx = net_if_l2_data(iface);
	struct wifi_nm_instance *nm = wifi_nm_get_instance("rtk_wifi_nm");

	eth_ctx->eth_if_type = L2_ETH_IF_TYPE_WIFI;
	ameba_wifi_iface[if_init_idx] = iface;
	dev_data->state = RTK_STA_STOPPED;
	dev_data->if_idx = if_init_idx;

	if (if_init_idx == STA_WLAN_INDEX) {
		wifi_init();

		int retries = 1000;

		while (!wifi_is_running(STA_WLAN_INDEX) && retries--) {
			k_msleep(1);
		}
		if (retries < 0) {
			LOG_ERR("WiFi failed to start after timeout");
		}
	}

	/* Start interface when we are actually connected with Wi-Fi network */
	wifi_get_mac_address(if_init_idx, (struct rtw_mac *)dev_data->mac_addr, 1);

	/* Assign link local address. */
	net_if_set_link_addr(iface, dev_data->mac_addr, 6, NET_LINK_ETHERNET);

	ethernet_init(iface);
	net_if_carrier_off(iface);

	if (if_init_idx == STA_WLAN_INDEX) {
		/* Radio is up but not associated: carrier on, dormant until joined */
		net_if_dormant_on(iface);
		net_eth_carrier_on(iface);
		dev_data->state = RTK_STA_STARTED;
	}

	nm->mgd_ifaces[if_init_idx].iface = NULL;
	if (if_init_idx == STA_WLAN_INDEX) {
		wifi_nm_register_mgd_type_iface(nm, WIFI_TYPE_STA, iface);
	} else {
		wifi_nm_register_mgd_type_iface(nm, WIFI_TYPE_SAP, iface);
	}

	if_init_idx++;
}

static int ameba_wifi_dev_init(const struct device *dev)
{
	if (dev_init_done != 0) {
		return 0;
	}

	k_tid_t tid = k_thread_create(&ameba_wifi_event_thread, ameba_wifi_event_stack,
				      CONFIG_AMEBA_WIFI_EVENT_STACK_SIZE,
				      (k_thread_entry_t)ameba_wifi_event_task, NULL, NULL, NULL, 14,
				      K_INHERIT_PERMS, K_NO_WAIT);

	k_thread_name_set(tid, dev->name);

	k_work_queue_start(&ameba_wifi_conn_wq, ameba_wifi_conn_stack,
			   K_THREAD_STACK_SIZEOF(ameba_wifi_conn_stack),
			   CONFIG_AMEBA_WIFI_CONNECT_THREAD_PRIO, NULL);
	k_thread_name_set(&ameba_wifi_conn_wq.thread, "ameba_wifi_conn");
	k_work_init(&ameba_wifi_conn_work, ameba_wifi_conn_work_handler);

	/* add event call back in net_mgmt */
	if (IS_ENABLED(CONFIG_RTK_WIFI_STA_AUTO_DHCPV4)) {
		net_mgmt_init_event_callback(&ameba_dhcp_cb, wifi_event_handler, DHCPV4_MASK);
		net_mgmt_add_event_callback(&ameba_dhcp_cb);
	}

#if defined(CONFIG_BT_COEXIST)
	coex_ipc_entry();
#endif
	dev_init_done++;

	return 0;
}

/* Center frequency in MHz of a 2.4 GHz or 5 GHz channel number, 0 if unknown */
static unsigned short ameba_wifi_chan_to_freq(uint8_t channel)
{
	if (channel == 14) {
		return 2484;
	}
	if (channel >= 1 && channel <= 13) {
		return 2407 + 5 * channel;
	}
	if (channel >= 32 && channel <= 177) {
		return 5000 + 5 * channel;
	}
	return 0;
}

/* 5 GHz channels that require DFS (radar detection): U-NII-2A and U-NII-2C */
static bool ameba_wifi_chan_is_dfs(uint8_t channel)
{
	return (channel >= 52 && channel <= 64) || (channel >= 100 && channel <= 144);
}

static int ameba_wifi_reg_domain_get(struct wifi_reg_domain *reg_domain)
{
	struct rtw_country_code_table cc = {0};
	struct rtw_channel_list *ch_list;
	unsigned int num = 0;
	int ret = 0;

	if (wifi_get_countrycode(&cc) != 0) {
		LOG_ERR("Failed to get country code");
		return -EIO;
	}

	reg_domain->country_code[0] = cc.char2[0];
	reg_domain->country_code[1] = cc.char2[1];

	/* The channel list is only filled in when the caller provides a buffer */
	if (reg_domain->chan_info == NULL) {
		reg_domain->num_channels = 0;
		return 0;
	}

	/* 85 bytes, keep it off the caller's stack */
	ch_list = k_malloc(sizeof(*ch_list));
	if (ch_list == NULL) {
		return -ENOMEM;
	}
	memset(ch_list, 0, sizeof(*ch_list));

	if (wifi_get_channel_list(ch_list) != 0) {
		LOG_ERR("Failed to get channel list");
		ret = -EIO;
		goto out;
	}

	for (unsigned int i = 0; i < MIN(ch_list->ch_num, RTW_MAX_CHANNEL_NUM); i++) {
		uint8_t channel = ch_list->ch_info[i].channel;
		unsigned short freq = ameba_wifi_chan_to_freq(channel);
		struct wifi_reg_chan_info *ci;

		if (freq == 0) {
			continue;
		}

		ci = &reg_domain->chan_info[num++];
		memset(ci, 0, sizeof(*ci));
		ci->center_frequency = freq;
		ci->supported = 1;
		ci->passive_only =
			(ch_list->ch_info[i].scan_type == AMEBA_RTW_SCAN_PASSIVE) ? 1 : 0;
		ci->dfs = ameba_wifi_chan_is_dfs(channel) ? 1 : 0;
		/* The SDK does not report the per-channel power limit */
		ci->max_power = 0;
	}
	reg_domain->num_channels = num;

out:
	k_free(ch_list);
	return ret;
}

static int ameba_wifi_reg_domain_set(struct wifi_reg_domain *reg_domain)
{
	uint8_t cc[WIFI_COUNTRY_CODE_LEN];
	int ret;

	/* The SDK has no notion of "force", it always applies the requested code */
	memcpy(cc, reg_domain->country_code, sizeof(cc));

	ret = wifi_set_countrycode(cc);
	if (ret == 0) {
		return 0;
	}

	LOG_ERR("Failed to set country code %c%c (%d)", cc[0], cc[1], ret);

	switch (ret) {
	case -RTK_ERR_BADARG:
		/* Not in ameba_wifi_country_code_table_usrcfg.c */
		return -EINVAL;
	case -RTK_ERR_NOMEM:
		return -ENOMEM;
	default:
		return -EIO;
	}
}

static int ameba_wifi_reg_domain(const struct device *dev, struct wifi_reg_domain *reg_domain)
{
	ARG_UNUSED(dev);

	if (reg_domain->oper == WIFI_MGMT_SET) {
		return ameba_wifi_reg_domain_set(reg_domain);
	}

	return ameba_wifi_reg_domain_get(reg_domain);
}

#if defined(CONFIG_NET_STATISTICS_WIFI)
static int ameba_wifi_stats(const struct device *dev, struct net_stats_wifi *stats)
{
	struct ameba_wifi_runtime *data = dev->data;

	*stats = data->stats;
	return 0;
}
#endif

static const struct wifi_mgmt_ops ameba_wifi_mgmt = {
	.scan = ameba_wifi_scan,
	.connect = ameba_wifi_connect,
	.disconnect = ameba_wifi_disconnect,
	.ap_enable = ameba_wifi_ap_enable,
	.ap_disable = ameba_wifi_ap_disable,
	.iface_status = ameba_wifi_status,
#if defined(CONFIG_NET_STATISTICS_WIFI)
	.get_stats = ameba_wifi_stats,
#endif
	.reg_domain = ameba_wifi_reg_domain,
};

static const struct net_wifi_mgmt_offload rtk_api = {
	.wifi_iface.iface_api.init = ameba_wifi_init,
	.wifi_iface.send = ameba_wifi_send,
	.wifi_mgmt_api = &ameba_wifi_mgmt,
};

/* inst replace by DT_DRV_COMPAT(inst) */
NET_DEVICE_DT_INST_DEFINE(0, ameba_wifi_dev_init, NULL, &ameba_data[STA_WLAN_INDEX], NULL,
			  CONFIG_WIFI_INIT_PRIORITY, &rtk_api, ETHERNET_L2,
			  NET_L2_GET_CTX_TYPE(ETHERNET_L2), NET_ETH_MTU);

DEFINE_WIFI_NM_INSTANCE(rtk_wifi_nm, &ameba_wifi_mgmt);
CONNECTIVITY_WIFI_MGMT_BIND(Z_DEVICE_DT_DEV_ID(DT_DRV_INST(0)));

NET_DEVICE_DT_INST_DEFINE(1, ameba_wifi_dev_init, NULL, &ameba_data[SOFTAP_WLAN_INDEX], NULL,
			  CONFIG_WIFI_INIT_PRIORITY, &rtk_api, ETHERNET_L2,
			  NET_L2_GET_CTX_TYPE(ETHERNET_L2), NET_ETH_MTU);
