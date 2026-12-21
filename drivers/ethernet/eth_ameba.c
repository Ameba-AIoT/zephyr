/*
 * Copyright (c) 2025 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT realtek_ameba_mac

#include <ameba_soc.h>

#include <ethernet/eth_stats.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/phy.h>
#include <zephyr/random/random.h>
#include <zephyr/kernel.h>
#include "eth.h"

LOG_MODULE_REGISTER(eth_ameba, CONFIG_ETHERNET_LOG_LEVEL);

BUILD_ASSERT((CONFIG_ETH_AMEBA_DESC_NUM & (CONFIG_ETH_AMEBA_DESC_NUM - 1)) == 0,
	     "CONFIG_ETH_AMEBA_DESC_NUM must be a power of two");

/* The RMII interrupt, and the PHY address on the MDIO bus */
#define ETH_AMEBA_PHY_NODE  DT_INST_PHANDLE(0, phy_handle)
#define ETH_AMEBA_PHY_ADDR  DT_REG_ADDR(ETH_AMEBA_PHY_NODE)
/* The MDIO bus the PHY sits on, its driver owns the MDC and MDIO pins */
#define ETH_AMEBA_MDIO_NODE DT_BUS(ETH_AMEBA_PHY_NODE)

#define ETH_AMEBA_CAPS (ETHERNET_LINK_10BASE | ETHERNET_LINK_100BASE)

/* Used when neither the devicetree nor the OTP holds a MAC address */
#define ETH_AMEBA_DEFAULT_OUI 0x00, 0xE0, 0x4C

/* The descriptors and the packet buffers are shared with the DMA, keep them out of the cache */
static uint8_t tx_descriptors[CONFIG_ETH_AMEBA_DESC_NUM][ETH_TX_DESC_SIZE] __nocache __aligned(32);
static uint8_t rx_descriptors[CONFIG_ETH_AMEBA_DESC_NUM][ETH_RX_DESC_SIZE] __nocache __aligned(32);
static uint8_t tx_pkt_buf[CONFIG_ETH_AMEBA_DESC_NUM][ETH_MAX_BUF_SIZE] __nocache __aligned(32);
static uint8_t rx_pkt_buf[CONFIG_ETH_AMEBA_DESC_NUM][ETH_MAX_BUF_SIZE] __nocache __aligned(32);

/*
 * The PHY driver of the HAL reaches the PHY through these, only inside Ethernet_Init(). That runs
 * before the timer of the PHY driver of Zephyr fires for the first time, so there is no lock.
 */
static const struct eth_mdio_ops eth_ameba_mdio_ops = {
	.mdio_read = Ethernet_ReadPhyReg,
	.mdio_write = Ethernet_WritePhyReg,
};

struct eth_ameba_dev_config {
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	const struct pinctrl_dev_config *pcfg;
	const struct device *mdio_dev;
	const struct device *phy_dev;
	void (*config_irq)(void);
};

struct eth_ameba_dev_data {
	struct net_if *iface;
	ETH_InitTypeDef handle;
	struct eth_phy_dev phy;
	uint8_t mac_addr[NET_ETH_ADDR_LEN];

	struct k_sem rx_sem;
	struct k_mutex tx_mutex;

	K_KERNEL_STACK_MEMBER(rx_thread_stack, CONFIG_ETH_AMEBA_RX_THREAD_STACK_SIZE);
	struct k_thread rx_thread;
};

static enum ethernet_hw_caps eth_ameba_caps(const struct device *dev)
{
	ARG_UNUSED(dev);
	return ETH_AMEBA_CAPS;
}

static int eth_ameba_set_config(const struct device *dev, enum ethernet_config_type type,
				const struct ethernet_config *config)
{
	struct eth_ameba_dev_data *const dev_data = dev->data;

	switch (type) {
	case ETHERNET_CONFIG_TYPE_MAC_ADDRESS:
		memcpy(dev_data->mac_addr, config->mac_address.addr, NET_ETH_ADDR_LEN);
		Ethernet_SetMacAddr(dev_data->mac_addr);
		return net_if_set_link_addr(dev_data->iface, dev_data->mac_addr,
					    sizeof(dev_data->mac_addr), NET_LINK_ETHERNET);
	case ETHERNET_CONFIG_TYPE_FILTER:
		/* The MAC accepts all multicast frames, there is no list to keep */
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int eth_ameba_send(const struct device *dev, struct net_pkt *pkt)
{
	struct eth_ameba_dev_data *dev_data = dev->data;
	ETH_PktMetaDef meta = {0};
	size_t len = net_pkt_get_len(pkt);
	uint8_t *buf;
	int ret = 0;

	if (len > ETH_MAX_BUF_SIZE) {
		LOG_ERR("TX frame too large: %zu", len);
		return -EMSGSIZE;
	}

	k_mutex_lock(&dev_data->tx_mutex, K_FOREVER);

	buf = Ethernet_GetTXPktInfo(&dev_data->handle);
	if (buf == NULL) {
		LOG_ERR("TX ring full");
		ret = -EAGAIN;
		goto out;
	}

	if (net_pkt_read(pkt, buf, len) != 0) {
		ret = -EIO;
		goto out;
	}

	meta.pkt_len = len;
	Ethernet_UpdateTXDESCAndSend(&dev_data->handle, &meta);

out:
	k_mutex_unlock(&dev_data->tx_mutex);

	return ret;
}

/* Give the frame at the head of the ring to the stack. Returns false when the ring is empty. */
static bool eth_ameba_rx_one(struct eth_ameba_dev_data *dev_data)
{
	ETH_PktMetaDef meta = {0};
	struct net_pkt *pkt;
	uint8_t *buf = Ethernet_GetRXPktInfo(&dev_data->handle, &meta);

	if (buf == NULL || meta.pkt_len == 0) {
		return false;
	}

	/* The MAC puts 2 bytes ahead of the frame. Nothing is left without them */
	if (meta.pkt_len > 2 && !meta.csum_ip && !meta.csum_l4 && !meta.rx_crc_err) {
		pkt = net_pkt_rx_alloc_with_buffer(dev_data->iface, meta.pkt_len - 2, AF_UNSPEC, 0,
						   K_MSEC(100));
		if (pkt == NULL) {
			eth_stats_update_errors_rx(dev_data->iface);
			LOG_ERR("Could not allocate rx buffer");
		} else if (net_pkt_write(pkt, buf + 2, meta.pkt_len - 2) != 0) {
			eth_stats_update_errors_rx(dev_data->iface);
			net_pkt_unref(pkt);
		} else if (net_recv_data(dev_data->iface, pkt) < 0) {
			net_pkt_unref(pkt);
		}
	} else if (meta.pkt_len > 2) {
		eth_stats_update_errors_rx(dev_data->iface);
	}

	/* Return the descriptors of the frame to the DMA, this advances the ring */
	Ethernet_ReleaseRXDesc(&dev_data->handle, dev_data->handle.ETH_RxSegmentCount);

	return true;
}

/* The PHY driver polls the link with a timer and calls this when it changes */
static void eth_ameba_phy_link_changed(const struct device *phy_dev, struct phy_link_state *state,
				       void *user_data)
{
	const struct device *dev = user_data;
	struct eth_ameba_dev_data *dev_data = dev->data;

	ARG_UNUSED(phy_dev);

	if (state->is_up) {
		LOG_INF("Link up");
		net_eth_carrier_on(dev_data->iface);
	} else {
		LOG_INF("Link down");
		net_eth_carrier_off(dev_data->iface);
	}
}

static void eth_ameba_rx_thread(void *arg1, void *arg2, void *arg3)
{
	const struct device *dev = arg1;
	struct eth_ameba_dev_data *dev_data = dev->data;

	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);

	while (true) {
		k_sem_take(&dev_data->rx_sem, K_FOREVER);

		while (eth_ameba_rx_one(dev_data)) {
		}
	}
}

static void eth_ameba_isr(const struct device *dev)
{
	struct eth_ameba_dev_data *dev_data = dev->data;
	/* Read the status once and clear every bit read, also the ones not acted on below */
	uint16_t status = Ethernet_GetPendingINT();

	Ethernet_ClearINT(status);

	/* RX done, or the RX ring ran dry: both mean the ring has to be drained and recycled */
	if (status & (BIT_ISR_ROK | BIT_ISR_RDU1)) {
		k_sem_give(&dev_data->rx_sem);
	}
}

static void eth_ameba_init_mac_addr(struct eth_ameba_dev_data *dev_data)
{
	static const uint8_t blank[NET_ETH_ADDR_LEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
	static const uint8_t zero[NET_ETH_ADDR_LEN] = {0};
	uint8_t *mac = dev_data->mac_addr;

	/* Start from all 0xFF so that a failed read counts as a blank OTP */
	memset(mac, 0xFF, NET_ETH_ADDR_LEN);
	OTP_LogicalRead(mac, EFUSE_ETH_MAC_ADDR, NET_ETH_ADDR_LEN);

	if (memcmp(mac, blank, NET_ETH_ADDR_LEN) == 0 || memcmp(mac, zero, NET_ETH_ADDR_LEN) == 0) {
		gen_random_mac(mac, ETH_AMEBA_DEFAULT_OUI);
	}
}

static int eth_ameba_initialize(const struct device *dev)
{
	const struct eth_ameba_dev_config *dev_cfg = dev->config;
	struct eth_ameba_dev_data *dev_data = dev->data;
	ETH_InitTypeDef *handle = &dev_data->handle;
	int res;

	k_mutex_init(&dev_data->tx_mutex);
	k_sem_init(&dev_data->rx_sem, 0, 1);

	/* The clock is shared, so do not bail out if it is on already */
	res = clock_control_on(dev_cfg->clock_dev, dev_cfg->clock_subsys);
	if (res < 0 && res != -EALREADY) {
		return res;
	}

	res = pinctrl_apply_state(dev_cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (res < 0) {
		LOG_ERR("Could not configure ethernet pins");
		return res;
	}

	if (!device_is_ready(dev_cfg->mdio_dev)) {
		LOG_ERR("MDIO bus is not ready");
		return -ENODEV;
	}

	dev_data->phy.bus = &eth_ameba_mdio_ops;
	dev_data->phy.addr = ETH_AMEBA_PHY_ADDR;
	dev_data->phy.ops = &phy_rtl8201f_ops;

	Ethernet_StructInit(handle, &dev_data->phy);

	/* The stack parses the VLAN tag itself, the driver hands it the frame as received */
	handle->VlanConfig.Bits.RxStrip = ETH_VLAN_STRIP_DISABLE;

#if defined(CONFIG_ETH_AMEBA_PHY_CLK_PHY_XTAL) || defined(CONFIG_ETH_AMEBA_PHY_CLK_EXT_50M)
	/* Only one side may drive REF_CLK: the PHY does. The MDIO driver sets the clocks up */
	handle->MacConfig.Bits.RefClkDir = ETH_REFCLK_IN;
#endif

	memset(tx_descriptors, 0, sizeof(tx_descriptors));
	memset(rx_descriptors, 0, sizeof(rx_descriptors));

	handle->ETH_TxDescNum = CONFIG_ETH_AMEBA_DESC_NUM;
	handle->ETH_RxDescNum = CONFIG_ETH_AMEBA_DESC_NUM;
	handle->ETH_TxDesc = (ETH_TxDescTypeDef *)tx_descriptors;
	handle->ETH_RxDesc = (ETH_RxDescTypeDef *)rx_descriptors;
	handle->ETH_TxPktBuf = (uint8_t *)tx_pkt_buf;
	handle->ETH_RxPktBuf = (uint8_t *)rx_pkt_buf;

	eth_ameba_init_mac_addr(dev_data);
	memcpy(handle->ETH_MacAddr, dev_data->mac_addr, NET_ETH_ADDR_LEN);

	res = Ethernet_Init(handle);
	if (res != RTK_SUCCESS) {
		LOG_ERR("Ethernet_Init failed: %d", res);
		return -EIO;
	}

	dev_cfg->config_irq();

	k_thread_create(&dev_data->rx_thread, dev_data->rx_thread_stack,
			K_KERNEL_STACK_SIZEOF(dev_data->rx_thread_stack), eth_ameba_rx_thread,
			(void *)dev, NULL, NULL, K_PRIO_COOP(CONFIG_ETH_AMEBA_RX_THREAD_PRIORITY),
			0, K_NO_WAIT);
	k_thread_name_set(&dev_data->rx_thread, "ameba_eth");

	return 0;
}

static void eth_ameba_iface_init(struct net_if *iface)
{
	const struct device *dev = net_if_get_device(iface);
	const struct eth_ameba_dev_config *dev_cfg = dev->config;
	struct eth_ameba_dev_data *dev_data = dev->data;

	dev_data->iface = iface;

	net_if_set_link_addr(iface, dev_data->mac_addr, sizeof(dev_data->mac_addr),
			     NET_LINK_ETHERNET);

	ethernet_init(iface);

	/* Do not start the interface until the link is up */
	net_if_carrier_off(iface);

	/* This also reports the current state of the link */
	if (device_is_ready(dev_cfg->phy_dev)) {
		phy_link_callback_set(dev_cfg->phy_dev, eth_ameba_phy_link_changed, (void *)dev);
	} else {
		LOG_ERR("PHY device is not ready");
	}
}

static const struct device *eth_ameba_phy_get(const struct device *dev)
{
	const struct eth_ameba_dev_config *dev_cfg = dev->config;

	return dev_cfg->phy_dev;
}

static const struct ethernet_api eth_ameba_api = {
	.iface_api.init = eth_ameba_iface_init,
	.get_capabilities = eth_ameba_caps,
	.set_config = eth_ameba_set_config,
	.get_phy = eth_ameba_phy_get,
	.send = eth_ameba_send,
};

#define ETH_AMEBA_ETH_IRQ_INST(inst)                                                               \
	static void config_eth_ameba_eth_##inst##_irq(void)                                        \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(inst), DT_INST_IRQ(inst, priority), eth_ameba_isr,        \
			    DEVICE_DT_INST_GET(inst), 0);                                          \
		irq_enable(DT_INST_IRQN(inst));                                                    \
	}

#define ETH_AMEBA_ETH_INIT(inst)                                                                   \
	PINCTRL_DT_INST_DEFINE(inst);                                                              \
	ETH_AMEBA_ETH_IRQ_INST(inst)                                                               \
                                                                                                   \
	static const struct eth_ameba_dev_config eth_ameba_cfg_##inst = {                          \
		.clock_dev = DEVICE_DT_GET(DT_CLOCKS_CTLR(DT_INST_PARENT(inst))),                  \
		.clock_subsys = (clock_control_subsys_t)DT_CLOCKS_CELL(DT_INST_PARENT(inst), idx), \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),                                      \
		.mdio_dev = DEVICE_DT_GET(ETH_AMEBA_MDIO_NODE),                                    \
		.phy_dev = DEVICE_DT_GET(ETH_AMEBA_PHY_NODE),                                      \
		.config_irq = config_eth_ameba_eth_##inst##_irq,                                   \
	};                                                                                         \
                                                                                                   \
	static struct eth_ameba_dev_data eth_ameba_dev_##inst;                                     \
                                                                                                   \
	ETH_NET_DEVICE_DT_INST_DEFINE(inst, eth_ameba_initialize, NULL, &eth_ameba_dev_##inst,     \
				      &eth_ameba_cfg_##inst, CONFIG_ETH_INIT_PRIORITY,             \
				      &eth_ameba_api, NET_ETH_MTU);

DT_INST_FOREACH_STATUS_OKAY(ETH_AMEBA_ETH_INIT)
