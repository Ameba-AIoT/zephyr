/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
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

LOG_MODULE_REGISTER(conn_mgr_wifi, CONFIG_NET_CONNECTION_MANAGER_LOG_LEVEL);

#define CM_WIFI_WIFI_EVENTS (NET_EVENT_WIFI_CONNECT_RESULT | NET_EVENT_WIFI_DISCONNECT_RESULT)

/* Retry delays within one attempt double from MIN up to MAX (seconds) */
#define CM_WIFI_RETRY_MIN_S CONFIG_NET_CONNECTION_MANAGER_WIFI_RETRY_MIN_S
#define CM_WIFI_RETRY_MAX_S CONFIG_NET_CONNECTION_MANAGER_WIFI_RETRY_MAX_S

/*
 * Generic conn_mgr connectivity implementation for drivers exposing wifi_mgmt.
 * Persistence and retries are done here, so the driver or its firmware must not
 * reconnect on its own while this implementation is used:
 *  - a connection attempt re-requests association with backoff until it
 *    succeeds or the conn_mgr timeout elapses;
 *  - an unintended link loss starts a new attempt if the iface is persistent.
 * See connectivity_wifi_mgmt.h for what the driver has to report.
 */

CONN_MGR_CONN_DECLARE_PUBLIC(CONNECTIVITY_WIFI_MGMT);

/* One Wi-Fi event callback serves every bound iface */
static struct net_mgmt_event_callback cm_wifi_wifi_cb;
static bool cm_wifi_wifi_cb_added;

static struct conn_mgr_wifi_ctx *cm_wifi_ctx_get(struct conn_mgr_conn_binding *binding)
{
	return binding->ctx;
}

/*
 * k_work_cancel_delayable() cannot stop a handler that already runs and waits
 * for the binding lock. Such a handler is stale when its attempt has ended, or
 * when a newer attempt has scheduled the same work again.
 */
static bool cm_wifi_work_is_stale(struct conn_mgr_wifi_ctx *ctx, struct k_work_delayable *dwork,
				  uint32_t scheduled_attempt)
{
	return !ctx->connecting || scheduled_attempt != ctx->attempt ||
	       (k_work_delayable_busy_get(dwork) & (K_WORK_DELAYED | K_WORK_QUEUED)) != 0;
}

static void cm_wifi_attempt_end(struct conn_mgr_wifi_ctx *ctx)
{
	ctx->connecting = false;
	ctx->attempt++;
	k_work_cancel_delayable(&ctx->timeout_work);
	k_work_cancel_delayable(&ctx->retry_work);
}

static void cm_wifi_schedule_retry(struct conn_mgr_wifi_ctx *ctx)
{
	uint8_t delay = ctx->backoff_s;

	ctx->retry_attempt = ctx->attempt;
	k_work_reschedule(&ctx->retry_work, K_SECONDS(delay));
	ctx->backoff_s = MIN(ctx->backoff_s * 2, CM_WIFI_RETRY_MAX_S);

	LOG_INF("Wi-Fi connect retry in %u s", delay);
}

static int cm_wifi_request(struct conn_mgr_conn_binding *binding)
{
	int ret;

	/* CONNECT_STORED returns 0 without connecting when nothing is stored */
	if (!IS_ENABLED(CONFIG_WIFI_CREDENTIALS_STATIC) && wifi_credentials_is_empty()) {
		LOG_ERR("No stored Wi-Fi credentials, add one with \"wifi cred add\"");
		return -ENOENT;
	}

	/*
	 * Non-blocking: the driver associates on its own work queue. A busy driver
	 * shows up here as -ENOEXEC (wifi_mgmt remaps -EALREADY); its pending
	 * association reports through CONNECT_RESULT like any other.
	 */
	ret = net_mgmt(NET_REQUEST_WIFI_CONNECT_STORED, binding->iface, NULL, 0);
	if (ret < 0 && ret != -ENOEXEC) {
		LOG_ERR("Wi-Fi connect request failed (%d)", ret);
		return ret;
	}

	return 0;
}

/*
 * Start a connection attempt with a fresh timeout. The first association is
 * requested now, or after the minimum backoff when reconnecting after a loss.
 */
static int cm_wifi_attempt_begin(struct conn_mgr_conn_binding *binding, bool deferred)
{
	struct conn_mgr_wifi_ctx *ctx = cm_wifi_ctx_get(binding);
	int timeout = binding->timeout;
	int ret;

	ctx->connecting = true;
	ctx->attempt++;
	ctx->backoff_s = CM_WIFI_RETRY_MIN_S;
	if (timeout != CONN_MGR_IF_NO_TIMEOUT) {
		ctx->timeout_attempt = ctx->attempt;
		k_work_reschedule(&ctx->timeout_work, K_SECONDS(timeout));
	}

	if (deferred) {
		cm_wifi_schedule_retry(ctx);
		return 0;
	}

	ret = cm_wifi_request(binding);
	if (ret == -ENOENT) {
		/* Nothing to connect to: the app adds credentials and connects again */
		cm_wifi_attempt_end(ctx);
		return ret;
	}

	if (ret < 0) {
		/* A rejected request is just a failed sub-attempt */
		cm_wifi_schedule_retry(ctx);
	}

	return 0;
}

static void cm_wifi_timeout_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct conn_mgr_wifi_ctx *ctx = CONTAINER_OF(dwork, struct conn_mgr_wifi_ctx, timeout_work);
	struct conn_mgr_conn_binding *binding = ctx->binding;
	struct net_if *iface = binding->iface;

	conn_mgr_binding_lock(binding);

	if (cm_wifi_work_is_stale(ctx, &ctx->timeout_work, ctx->timeout_attempt)) {
		conn_mgr_binding_unlock(binding);
		return;
	}

	cm_wifi_attempt_end(ctx);
	conn_mgr_binding_unlock(binding);

	LOG_WRN("Wi-Fi connection timed out");
	/* Abort an association that may still be in flight before conn_mgr reacts */
	(void)net_mgmt(NET_REQUEST_WIFI_DISCONNECT, iface, NULL, 0);
	net_mgmt_event_notify(NET_EVENT_CONN_IF_TIMEOUT, iface);
}

/* Call without the binding lock held, conn_mgr handles the event under it */
static void cm_wifi_report_fatal(struct net_if *iface, int reason)
{
	net_mgmt_event_notify_with_info(NET_EVENT_CONN_IF_FATAL_ERROR, iface, &reason,
					sizeof(reason));
}

static void cm_wifi_retry_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct conn_mgr_wifi_ctx *ctx = CONTAINER_OF(dwork, struct conn_mgr_wifi_ctx, retry_work);
	struct conn_mgr_conn_binding *binding = ctx->binding;
	int ret;

	conn_mgr_binding_lock(binding);

	if (cm_wifi_work_is_stale(ctx, &ctx->retry_work, ctx->retry_attempt)) {
		conn_mgr_binding_unlock(binding);
		return;
	}

	ret = cm_wifi_request(binding);
	if (ret == -ENOENT) {
		/* Credentials deleted meanwhile: nothing left to try, report it as fatal */
		cm_wifi_attempt_end(ctx);
	} else if (ret < 0) {
		cm_wifi_schedule_retry(ctx);
	}

	conn_mgr_binding_unlock(binding);

	if (ret == -ENOENT) {
		cm_wifi_report_fatal(binding->iface, ret);
	}
}

/* Returns true when the attempt failed for good and a fatal error must be reported */
static bool cm_wifi_handle_connect_result(struct conn_mgr_wifi_ctx *ctx, int status)
{
	if (status == 0) {
		ctx->connected = true;
		if (ctx->connecting) {
			cm_wifi_attempt_end(ctx);
		}
		return false;
	}

	if (!ctx->connecting) {
		return false;
	}

	if (status != WIFI_STATUS_CONN_WRONG_PASSWORD) {
		/* Retryable: try again with backoff, the timeout bounds the attempt */
		cm_wifi_schedule_retry(ctx);
		return false;
	}

	/* Wrong credentials never succeed on retry */
	cm_wifi_attempt_end(ctx);
	LOG_ERR("Wi-Fi connection failed: wrong password");

	return true;
}

/*
 * The driver reports an intended disconnect (conn_mgr, shell or app request)
 * with status 0 and an unintended link loss with a wifi_disconn_reason > 0.
 */
static void cm_wifi_handle_disconnect_result(struct conn_mgr_conn_binding *binding, int status)
{
	struct conn_mgr_wifi_ctx *ctx = cm_wifi_ctx_get(binding);
	bool was_connected = ctx->connected;

	ctx->connected = false;

	if (status <= 0) {
		/* An app disconnect outside conn_mgr ("wifi disconnect") also stops retries */
		if (ctx->connecting) {
			cm_wifi_attempt_end(ctx);
		}
		return;
	}

	if (ctx->connecting) {
		/* Link dropped before CONNECT_RESULT (e.g. during DHCP): retry */
		cm_wifi_schedule_retry(ctx);
		return;
	}

	if (!was_connected || !net_if_is_admin_up(binding->iface) ||
	    conn_mgr_binding_get_flag(binding, CONN_MGR_IF_DISCONNECTING) ||
	    !conn_mgr_binding_get_flag(binding, CONN_MGR_IF_PERSISTENT)) {
		return;
	}

	LOG_INF("Wi-Fi link lost (reason %d), reconnecting", status);
	(void)cm_wifi_attempt_begin(binding, true);
}

static void cm_wifi_wifi_event_handler(struct net_mgmt_event_callback *cb, uint64_t mgmt_event,
				       struct net_if *iface)
{
	struct conn_mgr_conn_binding *binding = conn_mgr_if_get_binding(iface);
	const struct wifi_status *status = cb->info;
	struct conn_mgr_wifi_ctx *ctx;
	bool fatal = false;

	/* Only ifaces bound to this implementation, and only after their init ran */
	if (binding == NULL || status == NULL ||
	    binding->impl != &CONN_MGR_CONN_IMPL_GET_NAME(CONNECTIVITY_WIFI_MGMT)) {
		return;
	}

	ctx = cm_wifi_ctx_get(binding);
	if (ctx->binding != binding) {
		return;
	}

	conn_mgr_binding_lock(binding);

	if (mgmt_event == NET_EVENT_WIFI_CONNECT_RESULT) {
		fatal = cm_wifi_handle_connect_result(ctx, status->status);
	} else if (mgmt_event == NET_EVENT_WIFI_DISCONNECT_RESULT) {
		cm_wifi_handle_disconnect_result(binding, status->status);
	}

	conn_mgr_binding_unlock(binding);

	if (fatal) {
		cm_wifi_report_fatal(iface, status->status);
	}
}

static void cm_wifi_init(struct conn_mgr_conn_binding *const binding)
{
	struct conn_mgr_wifi_ctx *ctx = cm_wifi_ctx_get(binding);

	*ctx = (struct conn_mgr_wifi_ctx){0};
	k_work_init_delayable(&ctx->timeout_work, cm_wifi_timeout_handler);
	k_work_init_delayable(&ctx->retry_work, cm_wifi_retry_handler);
	ctx->binding = binding;

	/* conn_mgr calls init for each binding in turn, from a single thread */
	if (!cm_wifi_wifi_cb_added) {
		net_mgmt_init_event_callback(&cm_wifi_wifi_cb, cm_wifi_wifi_event_handler,
					     CM_WIFI_WIFI_EVENTS);
		net_mgmt_add_event_callback(&cm_wifi_wifi_cb);
		cm_wifi_wifi_cb_added = true;
	}

	if (!IS_ENABLED(CONFIG_NET_CONNECTION_MANAGER_WIFI_AUTO_CONNECT)) {
		conn_mgr_binding_set_flag(binding, CONN_MGR_IF_NO_AUTO_CONNECT, true);
	}

	conn_mgr_binding_set_flag(binding, CONN_MGR_IF_PERSISTENT, true);

	/* Retryable failures are only bounded by this timeout; 0 waits forever */
	binding->timeout = CONFIG_NET_CONNECTION_MANAGER_WIFI_CONNECT_TIMEOUT;
}

static int cm_wifi_connect(struct conn_mgr_conn_binding *const binding)
{
	struct conn_mgr_wifi_ctx *ctx = cm_wifi_ctx_get(binding);

	if (ctx->connecting) {
		/* An attempt is already running, let it report */
		return 0;
	}

	return cm_wifi_attempt_begin(binding, false);
}

static int cm_wifi_disconnect(struct conn_mgr_conn_binding *const binding)
{
	cm_wifi_attempt_end(cm_wifi_ctx_get(binding));

	return net_mgmt(NET_REQUEST_WIFI_DISCONNECT, binding->iface, NULL, 0);
}

static struct conn_mgr_conn_api cm_wifi_api = {
	.init = cm_wifi_init,
	.connect = cm_wifi_connect,
	.disconnect = cm_wifi_disconnect,
};

CONN_MGR_CONN_DEFINE(CONNECTIVITY_WIFI_MGMT, &cm_wifi_api);
