/*
 * Copyright (c) 2026 Realtek Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_WIFI_AMEBA_AMEBA_WIFI_H_
#define ZEPHYR_DRIVERS_WIFI_AMEBA_AMEBA_WIFI_H_

#include "os_wrapper_semaphore.h"
#include "rtw_autoconf.h"
#include "wifi_api_types.h"
#include "wifi_api_ext.h"
#include "os_wrapper_memory.h"

#define DT_DRV_COMPAT   realtek_ameba_wifi
#define DHCPV4_MASK     (NET_EVENT_IPV4_DHCP_BOUND | NET_EVENT_IPV4_DHCP_STOP)
#define MAX_IP_ADDR_LEN 16

#define AMEBA_GI_LONG     0 /* 800 ns */
#define AMEBA_GI_SHORT    1 /* 400 ns */
#define AMEBA_HT_MCS_NUM  8
#define AMEBA_VHT_MCS_NUM ARRAY_SIZE(ameba_vht_rate_x10[0])

/* HT MCS0-7 share the VHT MCS0-7 values */
static const uint16_t ameba_vht_rate_x10[][10] = {
	[AMEBA_GI_LONG] = {65, 130, 195, 260, 390, 520, 585, 650, 780, 867},
	[AMEBA_GI_SHORT] = {72, 144, 217, 289, 433, 578, 650, 722, 867, 963},
};

static const uint16_t ameba_he_rate_x10[] = {
	86, 172, 258, 344, 516, 688, 774, 860, 1032, 1147, /* HE MCS0-9 */
};

struct rtk_wifi_status {
	char ssid[WIFI_SSID_MAX_LEN + 1];
	char pass[WIFI_PSK_MAX_LEN + 1];
	bool connected;
	uint8_t channel;
	int rssi;
} __packed;

struct ameba_wifi_runtime {
	uint8_t mac_addr[6];
#if defined(CONFIG_NET_STATISTICS_WIFI)
	struct net_stats_wifi stats;
#endif
	struct rtk_wifi_status status;
	scan_result_cb_t scan_cb;
	uint8_t if_idx;
	uint8_t state;
	uint8_t dhcp_init;
	uint8_t connect_reported;
	uint8_t disconn_by_app;
};

enum ameba_system_event_id {
	SYSTEM_EVENT_WIFI_READY = 0,
	SYSTEM_EVENT_SCAN_DONE,
	SYSTEM_EVENT_STA_START,
	SYSTEM_EVENT_STA_STOP,
	SYSTEM_EVENT_STA_CONNECTED,
	SYSTEM_EVENT_STA_DISCONNECTED,

	RTK_WIFI_EVENT_STA_START,
	RTK_WIFI_EVENT_STA_STOP,
	RTK_WIFI_EVENT_STA_CONNECTED,
	RTK_WIFI_EVENT_STA_DISCONNECTED,
	RTK_WIFI_EVENT_SCAN_DONE,
	RTK_WIFI_EVENT_AP_STOP,
	RTK_WIFI_EVENT_AP_STACONNECTED,
	RTK_WIFI_EVENT_AP_STADISCONNECTED,
};

struct ameba_wifi_event_sta_connected {
	uint8_t bssid[6]; /*!< BSSID of the connected AP */
	uint8_t ssid[32]; /*!< SSID of the connected AP */
	uint8_t ssid_len; /*!< Length of the SSID */
	uint8_t channel;  /*!< Channel of the connected AP */
} __packed;

struct ameba_wifi_event_sta_disconnected {
	int32_t reason;
	uint8_t join_fail;
} __packed;

union ameba_system_event_info {
	struct ameba_wifi_event_sta_connected sta_connected;
	struct ameba_wifi_event_sta_disconnected sta_disconnected;
} __packed;

struct ameba_wifi_conn_req {
	uint8_t ssid[WIFI_SSID_MAX_LEN];
	uint8_t ssid_len;
	uint8_t psk[MAX(WIFI_PSK_MAX_LEN, WIFI_SAE_PSWD_MAX_LEN) + 1];
	uint8_t psk_len;
	uint8_t channel;
	/* Generation this request belongs to, see ameba_conn_gen */
	uint32_t gen;
} __packed;
/*
 * Mirror of the SDK event ABI (component/wifi/api/wifi_api_event.h), which is
 * not shipped with the HAL. Only the fields used by this driver are declared.
 */
#define RTW_EVENT_JOIN_STATUS                    2
#define RTW_EVENT_MAX                            11
#define RTW_JOINSTATUS_SUCCESS                   9
#define RTW_JOINSTATUS_FAIL                      10
#define RTW_JOINSTATUS_DISCONNECT                11
#define RTW_DISCONN_RSN_APP_BASE                 60100
#define RTW_DISCONN_RSN_APP_BASE_END             60199
#define RTW_DISCONN_RSN_APP_CONN_WITHOUT_DISCONN 60102

/* -RTK_ERR_WIFI_CONN_* codes from rtk_status.h that cannot recover by retrying */
#define RTK_ERR_WIFI_BASE                     0x1000
#define RTK_ERR_WIFI_CONN_INVALID_KEY         (RTK_ERR_WIFI_BASE + 11)
#define RTK_ERR_WIFI_CONN_AUTH_PASSWORD_WRONG (RTK_ERR_WIFI_BASE + 14)
#define RTK_ERR_WIFI_CONN_4WAY_PASSWORD_WRONG (RTK_ERR_WIFI_BASE + 17)

struct rtw_event_hdl_func_t {
	uint16_t evt_id;
	void (*handler)(uint8_t *evt_info);
};

struct ameba_rtw_join_status_info {
	union {
		struct {
			int32_t fail_reason;
			uint16_t reason_or_status_code;
		} fail;
		struct {
			uint16_t disconn_reason;
		} disconnect;
	} priv;
	uint8_t status;
	uint8_t channel;
	uint8_t bssid[6];
	int8_t rssi;
};

struct ameba_system_event {
	enum ameba_system_event_id event_id;
	union ameba_system_event_info event_info;
} __packed;

enum rtk_state_flag {
	RTK_STA_STOPPED = 0,
	RTK_AP_STOPPED = 0,
	RTK_STA_STARTED,
	RTK_STA_CONNECTING,
	RTK_STA_CONNECTED,
	RTK_STAAP_STARTED,
	RTK_AP_CONNECTED,
	RTK_AP_DISCONNECTED,
};

void wifi_init(void);
int wifi_get_scan_records(unsigned int *AP_num, char *scan_buf);
int rltk_wlan_send(int idx, void *pkt_addr, uint32_t len);
int whc_host_send_zephyr(int idx, void *pkt_addr, uint32_t len);
void wlan_int_enable(void);
int wifi_get_setting_zephyr(uint8_t idx, char *ssid, uint8_t *ssid_len, char *bssid, int *channel,
			    uint32_t *security);
int wifi_connect_zephyr(uint8_t *ssid, uint8_t ssid_len, uint8_t *psk, uint8_t psk_len,
			uint8_t channel);
int wifi_start_ap_zephyr(uint8_t *ssid, uint8_t ssid_len, uint8_t *psk, uint8_t psk_len,
			 uint8_t channel, uint8_t wpa3_en);

int wifi_on(u8 mode);
int wifi_is_running(unsigned char wlan_idx);
int wifi_disconnect(void);
int wifi_stop_ap(void);
int _wifi_on_ap(void);
int _wifi_off_ap(void);
int wifi_scan_networks_zephyr(u32 call_back);
s32 wifi_get_join_status(u8 *join_status);
int wifi_is_connected_to_ap(void);
void rtw_psk_wpa_deinit(u8 port);
void rtw_wakelock_timeout(uint32_t timeoutms);
void wifi_event_init(void);
void wifi_indication(unsigned int event, char *buf, int buf_len, int flags);
void rtw_psk_disconnect_hdl(char *buf, int buf_len, int flags, void *userdata);

/*
 * scan_type values written by the firmware (enum _RT_SCAN_TYPE in rom_rtw_defs.h).
 * Note: wifi_api_types.h documents "0 for active, 1 for passive", which does not
 * match what the firmware actually writes; active is 2, not 0.
 */
#define AMEBA_RTW_SCAN_PASSIVE 1
#define AMEBA_RTW_SCAN_ACTIVE  2

#endif /* ZEPHYR_DRIVERS_WIFI_AMEBA_AMEBA_WIFI_H_ */
