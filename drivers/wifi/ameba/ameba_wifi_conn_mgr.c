/*
 * Copyright (c) 2026 Realtek Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>
#include <zephyr/net/wifi_credentials.h>
#include <zephyr/net/conn_mgr_connectivity.h>
#include <zephyr/net/conn_mgr_connectivity_impl.h>
#include <zephyr/net/conn_mgr/connectivity_wifi_mgmt.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(ameba_wifi_cm, CONFIG_WIFI_LOG_LEVEL);

#define AMEBA_CM_WIFI_EVENTS (NET_EVENT_WIFI_CONNECT_RESULT | NET_EVENT_WIFI_DISCONNECT_RESULT)

/* Only the STA instance is bound, so a single context is enough */
static struct ameba_cm_ctx {
	struct conn_mgr_conn_binding *binding;
	struct k_work_delayable timeout_work;
	struct net_mgmt_event_callback wifi_cb;
	bool connecting;
	/* Bumped per attempt so a stale timeout cannot end a newer attempt */
	uint32_t attempt;
	uint32_t timeout_attempt;
} ameba_cm;

/* Must be called with the binding lock held */
static void ameba_cm_attempt_end(void)
{
	ameba_cm.connecting = false;
	ameba_cm.attempt++;
	k_work_cancel_delayable(&ameba_cm.timeout_work);
}

static void ameba_cm_timeout_handler(struct k_work *work)
{
	struct conn_mgr_conn_binding *binding = ameba_cm.binding;
	struct net_if *iface = binding->iface;

	ARG_UNUSED(work);

	conn_mgr_binding_lock(binding);

	if (!ameba_cm.connecting || ameba_cm.timeout_attempt != ameba_cm.attempt) {
		conn_mgr_binding_unlock(binding);
		return;
	}

	ameba_cm_attempt_end();
	conn_mgr_binding_unlock(binding);

	LOG_WRN("Wi-Fi connection timed out");
	/* Stop the attempt (and SDK auto-reconnect) before conn_mgr reacts */
	(void)net_mgmt(NET_REQUEST_WIFI_DISCONNECT, iface, NULL, 0);
	net_mgmt_event_notify(NET_EVENT_CONN_IF_TIMEOUT, iface);
}

static void ameba_cm_wifi_event_handler(struct net_mgmt_event_callback *cb, uint64_t mgmt_event,
					struct net_if *iface)
{
	struct conn_mgr_conn_binding *binding = ameba_cm.binding;
	const struct wifi_status *status = cb->info;
	int reason;

	if (binding == NULL || iface != binding->iface) {
		return;
	}

	if (mgmt_event != NET_EVENT_WIFI_CONNECT_RESULT || status == NULL) {
		return;
	}

	conn_mgr_binding_lock(binding);

	if (!ameba_cm.connecting) {
		/* e.g. a reconnect by the SDK, or a DHCP renewal */
		conn_mgr_binding_unlock(binding);
		return;
	}

	if (status->status == 0) {
		ameba_cm_attempt_end();
		conn_mgr_binding_unlock(binding);
		return;
	}

	if (status->conn_status != WIFI_STATUS_CONN_WRONG_PASSWORD) {
		/* Retryable: SDK auto-reconnect retries, the timeout bounds the attempt */
		conn_mgr_binding_unlock(binding);
		return;
	}

	ameba_cm_attempt_end();
	conn_mgr_binding_unlock(binding);

	/* Wrong credentials never succeed on retry */
	reason = status->conn_status;
	LOG_ERR("Wi-Fi connection failed: wrong password");
	/*
	 * Cancel the SDK auto-reconnect armed by the failed join while the iface is
	 * still admin-up; conn_mgr may take it down on the fatal error.
	 */
	(void)net_mgmt(NET_REQUEST_WIFI_DISCONNECT, iface, NULL, 0);
	net_mgmt_event_notify_with_info(NET_EVENT_CONN_IF_FATAL_ERROR, iface, &reason,
					sizeof(reason));
}

static void ameba_cm_init(struct conn_mgr_conn_binding *const binding)
{
	ameba_cm.binding = binding;
	k_work_init_delayable(&ameba_cm.timeout_work, ameba_cm_timeout_handler);

	net_mgmt_init_event_callback(&ameba_cm.wifi_cb, ameba_cm_wifi_event_handler,
				     AMEBA_CM_WIFI_EVENTS);
	net_mgmt_add_event_callback(&ameba_cm.wifi_cb);

	if (!IS_ENABLED(CONFIG_AMEBA_WIFI_CM_AUTO_CONNECT)) {
		conn_mgr_binding_set_flag(binding, CONN_MGR_IF_NO_AUTO_CONNECT, true);
	}

	/* The SDK reconnects on its own after link loss */
	conn_mgr_binding_set_flag(binding, CONN_MGR_IF_PERSISTENT, true);

	/* Retryable failures are only bounded by this timeout; 0 waits forever */
	binding->timeout = CONFIG_AMEBA_WIFI_CM_CONNECT_TIMEOUT;
}

static int ameba_cm_connect(struct conn_mgr_conn_binding *const binding)
{
	int timeout = binding->timeout;
	int ret;

	/* CONNECT_STORED returns 0 without connecting when nothing is stored */
	if (!IS_ENABLED(CONFIG_WIFI_CREDENTIALS_STATIC) && wifi_credentials_is_empty()) {
		LOG_ERR("No stored Wi-Fi credentials, add one with \"wifi cred add\"");
		return -ENOENT;
	}

	if (ameba_cm.connecting) {
		/* An attempt is already running, let it report */
		return 0;
	}

	ameba_cm.connecting = true;
	ameba_cm.attempt++;
	ameba_cm.timeout_attempt = ameba_cm.attempt;
	if (timeout != CONN_MGR_IF_NO_TIMEOUT) {
		k_work_reschedule(&ameba_cm.timeout_work, K_SECONDS(timeout));
	}

	/*
	 * Non-blocking: the driver associates on its own work queue. A busy driver
	 * shows up here as -ENOEXEC (wifi_mgmt remaps -EALREADY), so only fail the
	 * attempt when nothing was queued at all.
	 */
	ret = net_mgmt(NET_REQUEST_WIFI_CONNECT_STORED, binding->iface, NULL, 0);
	if (ret < 0 && ret != -ENOEXEC) {
		ameba_cm_attempt_end();
		LOG_ERR("Wi-Fi connect request failed (%d)", ret);
		return ret;
	}

	return 0;
}

static int ameba_cm_disconnect(struct conn_mgr_conn_binding *const binding)
{
	ameba_cm_attempt_end();

	return net_mgmt(NET_REQUEST_WIFI_DISCONNECT, binding->iface, NULL, 0);
}

static struct conn_mgr_conn_api ameba_cm_api = {
	.init = ameba_cm_init,
	.connect = ameba_cm_connect,
	.disconnect = ameba_cm_disconnect,
};

CONN_MGR_CONN_DEFINE(CONNECTIVITY_WIFI_MGMT, &ameba_cm_api);
