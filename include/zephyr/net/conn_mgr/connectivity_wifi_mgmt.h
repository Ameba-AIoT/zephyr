/*
 * Copyright (c) 2024 CSIRO
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Connectivity implementation for drivers exposing the wifi_mgmt API
 */

#ifndef ZEPHYR_INCLUDE_CONN_MGR_CONNECTIVITY_WIFI_MGMT_H_
#define ZEPHYR_INCLUDE_CONN_MGR_CONNECTIVITY_WIFI_MGMT_H_

#include <zephyr/kernel.h>
#include <zephyr/net/conn_mgr_connectivity_impl.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Per-iface state of the generic WIFI_MGMT connectivity implementation
 *
 * Stored in the binding context, one per bound iface.
 *
 * With CONFIG_CONNECTIVITY_WIFI_MGMT_GENERIC a bound Wi-Fi driver has to:
 *  - report every NET_REQUEST_WIFI_CONNECT outcome through
 *    NET_EVENT_WIFI_CONNECT_RESULT (0 once connectivity is ready, a
 *    wifi_conn_status otherwise) and reject a request while one is pending;
 *  - report an unintended link loss through NET_EVENT_WIFI_DISCONNECT_RESULT
 *    with a non-zero enum wifi_disconn_reason, and an application requested
 *    disconnect with 0 (or a negative error). Only a non-zero reason starts
 *    a reconnection when the iface is persistent;
 *  - keep the iface carrier, dormancy and DHCP up to date itself;
 *  - not reconnect on its own (driver, library or firmware auto-reconnect).
 */
struct conn_mgr_wifi_ctx {
	/** Binding this context belongs to, set by the implementation init */
	struct conn_mgr_conn_binding *binding;
	/** Ends a connection attempt that has not succeeded in time */
	struct k_work_delayable timeout_work;
	/** Requests association again after a backoff delay */
	struct k_work_delayable retry_work;
	/** A connection attempt is in progress */
	bool connecting;
	/** The iface is associated and has completed CONNECT_RESULT */
	bool connected;
	/** Bumped when an attempt begins or ends */
	uint32_t attempt;
	/** Attempt that timeout_work was scheduled for */
	uint32_t timeout_attempt;
	/** Attempt that retry_work was scheduled for */
	uint32_t retry_attempt;
	/** Next retry delay in seconds */
	uint8_t backoff_s;
};

/**
 * Context type for generic WIFI_MGMT connectivity backend.
 */
#if defined(CONFIG_CONNECTIVITY_WIFI_MGMT_GENERIC)
#define CONNECTIVITY_WIFI_MGMT_CTX_TYPE struct conn_mgr_wifi_ctx
#else
#define CONNECTIVITY_WIFI_MGMT_CTX_TYPE void *
#endif

/**
 * @brief Associate the generic WIFI_MGMT implementation with a network device
 *
 * @param dev_id Network device id.
 */
#define CONNECTIVITY_WIFI_MGMT_BIND(dev_id)                                                        \
	IF_ENABLED(CONFIG_NET_CONNECTION_MANAGER_CONNECTIVITY_WIFI_MGMT,  \
		   (CONN_MGR_CONN_DECLARE_PUBLIC(CONNECTIVITY_WIFI_MGMT); \
		    CONN_MGR_BIND_CONN(dev_id, CONNECTIVITY_WIFI_MGMT)))

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_CONN_MGR_CONNECTIVITY_WIFI_MGMT_H_ */
