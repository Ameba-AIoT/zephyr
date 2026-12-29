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
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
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

/* The MAC puts 2 bytes ahead of each received frame, and leaves the FCS at its end */
#define ETH_AMEBA_RX_PAD  2
#define ETH_AMEBA_FCS_LEN 4

/*
 * The MAC fills in the IPv4 header checksum and the TCP and UDP checksums of every frame it sends,
 * and checks them on every frame it receives, Ethernet_Init() switches both on. The ICMP checksum
 * is not covered, so it is left to the stack.
 */
#define ETH_AMEBA_CHKSUM_SUPPORT                                                                   \
	(ETHERNET_CHECKSUM_SUPPORT_IPV4_HEADER | ETHERNET_CHECKSUM_SUPPORT_TCP |                   \
	 ETHERNET_CHECKSUM_SUPPORT_UDP)

/* The longest eth_ameba_send() waits for a descriptor when the TX ring is full. A full frame takes
 * 1.23 ms on the wire at 10 Mbit/s, so this is only reached when the MAC does not send.
 */
#define ETH_AMEBA_TX_TIMEOUT K_MSEC(10)

/* The most eth_ameba_tx_offset() moves a frame into its TX buffer */
#define ETH_AMEBA_TX_OFFSET_MAX 3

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

#if defined(CONFIG_ETH_AMEBA_MULTICAST_FILTER)
	/* How many of the joined addresses hash to each of the 64 bits of the filter */
	uint8_t hash_cnt[64];
#endif

	struct k_sem rx_sem;
	/* Given by the TX done interrupt, which is on only while send() waits for a descriptor */
	struct k_sem tx_sem;
	struct k_mutex tx_mutex;

	K_KERNEL_STACK_MEMBER(rx_thread_stack, CONFIG_ETH_AMEBA_RX_THREAD_STACK_SIZE);
	struct k_thread rx_thread;

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	struct net_stats_eth stats;
	/* Held while the counters of the MAC are folded into the stats, any thread may do that */
	struct k_spinlock stats_lock;
	/* Values of the 16 bit counters of the MAC at the last read */
	struct {
		uint16_t rxerr;
		uint16_t txerr;
		uint16_t fae;
		uint16_t misspkt;
		uint16_t misspkt_rdu;
		uint16_t txmcol;
		uint16_t txabt;
		uint16_t txunderc;
	} hw_cnt;
#endif
};

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
/* The stack counts the frames, the bytes, the broadcast and the multicast frames. Here are the
 * errors, from the counters of the MAC, which are 16 bits wide and wrap around: fold what changed
 * since the last read into the wider ones of the stack. More than 65535 events between two reads
 * are lost.
 */
static uint32_t eth_ameba_cnt_delta(uint16_t *last, uint16_t now)
{
	uint16_t delta = now - *last;

	*last = now;

	return delta;
}

static void eth_ameba_read_hw_cnt(struct eth_ameba_dev_data *dev_data)
{
	struct net_stats_eth *stats = &dev_data->stats;
	ETHERNET_TypeDef *eth = (ETHERNET_TypeDef *)RMII_REG_BASE;
	k_spinlock_key_t key = k_spin_lock(&dev_data->stats_lock);

	stats->errors.rx += eth_ameba_cnt_delta(&dev_data->hw_cnt.rxerr, eth->ETH_RXERR);
	stats->errors.tx += eth_ameba_cnt_delta(&dev_data->hw_cnt.txerr, eth->ETH_TXERR);
	stats->error_details.rx_align_errors +=
		eth_ameba_cnt_delta(&dev_data->hw_cnt.fae, eth->ETH_FAE);
	stats->error_details.rx_missed_errors +=
		eth_ameba_cnt_delta(&dev_data->hw_cnt.misspkt, eth->ETH_MISSPKT);
	stats->error_details.rx_no_buffer_count +=
		eth_ameba_cnt_delta(&dev_data->hw_cnt.misspkt_rdu, eth->ETH_MISSPKT_RDU);
	stats->error_details.tx_aborted_errors +=
		eth_ameba_cnt_delta(&dev_data->hw_cnt.txabt, eth->ETH_TXABT);
	stats->error_details.tx_fifo_errors +=
		eth_ameba_cnt_delta(&dev_data->hw_cnt.txunderc, eth->ETH_TXUNDERC);
	stats->collisions += eth_ameba_cnt_delta(&dev_data->hw_cnt.txmcol, eth->ETH_TXMCOL);

	k_spin_unlock(&dev_data->stats_lock, key);
}

/* The stack asks for the stats several times for every frame, to count it, and only needs the
 * structure then. The counters of the MAC are read when all the stats are asked for.
 */
static struct net_stats_eth *eth_ameba_get_stats_type(const struct device *dev, uint32_t type)
{
	struct eth_ameba_dev_data *dev_data = dev->data;

	if (type != ETHERNET_STATS_TYPE_COMMON) {
		eth_ameba_read_hw_cnt(dev_data);
	}

	return &dev_data->stats;
}

#endif /* CONFIG_NET_STATISTICS_ETHERNET */

#if defined(CONFIG_ETH_AMEBA_MULTICAST_FILTER)
/* Write the hash table of the MAC from the joined addresses, all of it when promiscuous.
 * ETH_MAR0 holds the 8 bit registers MAR0 to MAR3, MAR0 in the top byte, and ETH_MAR4 holds
 * MAR4 to MAR7 alike.
 */
static void eth_ameba_write_filter(struct eth_ameba_dev_data *dev_data)
{
	ETHERNET_TypeDef *eth = (ETHERNET_TypeDef *)RMII_REG_BASE;
	bool all = (eth->ETH_RCR & BIT_AAP) != 0;
	uint32_t table[2] = {0};

	for (uint32_t i = 0; i < ARRAY_SIZE(dev_data->hash_cnt); i++) {
		if (all || dev_data->hash_cnt[i] != 0) {
			table[i / 32] |= BIT(i % 32);
		}
	}

	eth->ETH_MAR0 = BSWAP_32(table[0]);
	eth->ETH_MAR4 = BSWAP_32(table[1]);
}

/* The hash of an address is the upper 6 bits of its Ethernet CRC, as for the other Realtek MACs:
 * the CRC of crc32_ieee() before its final inversion, with the bits reversed.
 */
static void eth_ameba_set_filter(struct eth_ameba_dev_data *dev_data,
				 const struct ethernet_filter *filter)
{
	uint32_t crc = ~crc32_ieee(filter->mac_address.addr, NET_ETH_ADDR_LEN);
	uint32_t hash = __RBIT(crc) >> 26;

	if (filter->set) {
		dev_data->hash_cnt[hash]++;
	} else if (dev_data->hash_cnt[hash] != 0) {
		dev_data->hash_cnt[hash]--;
	}

	eth_ameba_write_filter(dev_data);
}
#endif /* CONFIG_ETH_AMEBA_MULTICAST_FILTER */

static enum ethernet_hw_caps eth_ameba_caps(const struct device *dev)
{
	enum ethernet_hw_caps caps = ETH_AMEBA_CAPS;

	ARG_UNUSED(dev);

	if (IS_ENABLED(CONFIG_NET_PROMISCUOUS_MODE)) {
		caps |= ETHERNET_PROMISC_MODE;
	}

	if (IS_ENABLED(CONFIG_NET_CHECKSUM_OFFLOAD)) {
		caps |= ETHERNET_HW_TX_CHKSUM_OFFLOAD | ETHERNET_HW_RX_CHKSUM_OFFLOAD;
	}

	if (IS_ENABLED(CONFIG_NET_VLAN)) {
		caps |= ETHERNET_HW_VLAN;
	}

	if (IS_ENABLED(CONFIG_ETH_AMEBA_MULTICAST_FILTER)) {
		caps |= ETHERNET_HW_FILTERING;
	}

	return caps;
}

static int eth_ameba_get_config(const struct device *dev, enum ethernet_config_type type,
				struct ethernet_config *config)
{
	ARG_UNUSED(dev);

	switch (type) {
	case ETHERNET_CONFIG_TYPE_RX_CHECKSUM_SUPPORT:
	case ETHERNET_CONFIG_TYPE_TX_CHECKSUM_SUPPORT:
		config->chksum_support = ETH_AMEBA_CHKSUM_SUPPORT;
		return 0;
	default:
		return -ENOTSUP;
	}
}

static int eth_ameba_set_config(const struct device *dev, enum ethernet_config_type type,
				const struct ethernet_config *config)
{
	struct eth_ameba_dev_data *const dev_data = dev->data;
	ETHERNET_TypeDef *eth = (ETHERNET_TypeDef *)RMII_REG_BASE;

	switch (type) {
	case ETHERNET_CONFIG_TYPE_MAC_ADDRESS:
		memcpy(dev_data->mac_addr, config->mac_address.addr, NET_ETH_ADDR_LEN);
		Ethernet_SetMacAddr(dev_data->mac_addr);
		return net_if_set_link_addr(dev_data->iface, dev_data->mac_addr,
					    sizeof(dev_data->mac_addr), NET_LINK_ETHERNET);
	case ETHERNET_CONFIG_TYPE_PROMISC_MODE:
		if (!IS_ENABLED(CONFIG_NET_PROMISCUOUS_MODE)) {
			return -ENOTSUP;
		}

		/* AAP: also accept the unicast frames for other stations. The frames for this
		 * station, the broadcasts and the multicasts are accepted without it.
		 */
		if (config->promisc_mode == ((eth->ETH_RCR & BIT_AAP) != 0)) {
			return -EALREADY;
		}

		if (config->promisc_mode) {
			eth->ETH_RCR |= BIT_AAP;
		} else {
			eth->ETH_RCR &= ~BIT_AAP;
		}

#if defined(CONFIG_ETH_AMEBA_MULTICAST_FILTER)
		/* Promiscuous also means the groups that were not joined */
		eth_ameba_write_filter(dev_data);
#endif

		return 0;
	case ETHERNET_CONFIG_TYPE_FILTER:
#if defined(CONFIG_ETH_AMEBA_MULTICAST_FILTER)
		if (config->filter.type != ETHERNET_FILTER_TYPE_DST_MAC_ADDRESS ||
		    !(config->filter.mac_address.addr[0] & 0x01)) {
			return -ENOTSUP;
		}

		eth_ameba_set_filter(dev_data, &config->filter);
#endif
		/* Without the filter the MAC accepts all multicast frames */
		return 0;
	default:
		return -ENOTSUP;
	}
}

/* The sender is faster than the wire: wait for the MAC to send a frame, do not drop one */
static uint8_t *eth_ameba_wait_tx(struct eth_ameba_dev_data *dev_data)
{
	ETHERNET_TypeDef *eth = (ETHERNET_TypeDef *)RMII_REG_BASE;
	k_timepoint_t end = sys_timepoint_calc(ETH_AMEBA_TX_TIMEOUT);
	uint8_t *buf;

	k_sem_reset(&dev_data->tx_sem);

	/* The status is latched from earlier frames, clear it before the check of the ring */
	eth->ETH_ISR = BIT_ISR_TOK_TI;
	eth->ETH_IMR |= BIT_IMR_TOK_TI;

	while ((buf = Ethernet_GetTXPktInfo(&dev_data->handle)) == NULL) {
		if (k_sem_take(&dev_data->tx_sem, sys_timepoint_timeout(end)) != 0) {
			break;
		}
	}

	eth->ETH_IMR &= ~BIT_IMR_TOK_TI;

	return buf;
}

/* How far into the TX buffer to write the frame. memcpy() copies by words only when both ends are
 * aligned. The pieces of a packet start on word boundaries, their places in the frame mostly do
 * not (the Ethernet header is 14 bytes), so line up the longest one.
 */
static size_t eth_ameba_tx_offset(struct net_pkt *pkt)
{
	size_t pos = 0;
	size_t max_len = 0;
	size_t offset = 0;

	for (struct net_buf *frag = pkt->buffer; frag != NULL; frag = frag->frags) {
		if (frag->len > max_len) {
			max_len = frag->len;
			offset = ((uintptr_t)frag->data - pos) & 3U;
		}

		pos += frag->len;
	}

	return offset;
}

static int eth_ameba_send(const struct device *dev, struct net_pkt *pkt)
{
	struct eth_ameba_dev_data *dev_data = dev->data;
	ETH_PktMetaDef meta = {0};
	size_t len = net_pkt_get_len(pkt);
	uint8_t *buf;
	int ret = 0;

	if (len > ETH_MAX_BUF_SIZE - ETH_AMEBA_TX_OFFSET_MAX) {
		LOG_ERR("TX frame too large: %zu", len);
		return -EMSGSIZE;
	}

	k_mutex_lock(&dev_data->tx_mutex, K_FOREVER);

	buf = Ethernet_GetTXPktInfo(&dev_data->handle);
	if (buf == NULL) {
		buf = eth_ameba_wait_tx(dev_data);
	}

	if (buf == NULL) {
		LOG_ERR("TX ring full");
		ret = -EAGAIN;
		goto out;
	}

	/* The TX DMA takes any byte address, point the descriptor at the start of the frame.
	 * Ethernet_GetTXPktInfo() rounds it down to the start of the buffer again.
	 */
	buf += eth_ameba_tx_offset(pkt);
	dev_data->handle.ETH_TxDesc[dev_data->handle.ETH_TxDescCurrentNum].addr = (uint32_t)buf;

	if (net_pkt_read(pkt, buf, len) != 0) {
		ret = -EIO;
		goto out;
	}

	meta.pkt_len = len;
	Ethernet_UpdateTXDESCAndSend(&dev_data->handle, &meta);

out:
	k_mutex_unlock(&dev_data->tx_mutex);

#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	/* The stack counts every failed send in errors.tx, only the drop is added here */
	if (ret == -EAGAIN) {
		k_spinlock_key_t key = k_spin_lock(&dev_data->stats_lock);

		dev_data->stats.tx_dropped++;
		k_spin_unlock(&dev_data->stats_lock, key);
	}
#endif

	return ret;
}

/*
 * Make a net_pkt of the frame. The frame starts 2 bytes into the buffer, and memcpy() copies by
 * words only when both ends are aligned: a copy that starts at the frame is done byte by byte,
 * about 4 times slower. So the 2 bytes are copied along, from the start of the buffer to the start
 * of the first fragment, and dropped afterwards.
 */
static struct net_pkt *eth_ameba_rx_pkt(struct net_if *iface, const uint8_t *buf, size_t len)
{
	size_t left = len + ETH_AMEBA_RX_PAD;
	struct net_buf *frag;
	struct net_pkt *pkt;

	pkt = net_pkt_rx_alloc_on_iface(iface, K_MSEC(100));
	if (pkt == NULL) {
		return NULL;
	}

	/* The room for the 2 bytes is asked as headroom, the length is limited to the MTU */
	if (net_pkt_alloc_buffer_with_reserve(pkt, len, ETH_AMEBA_RX_PAD, 0, K_MSEC(100)) != 0) {
		net_pkt_unref(pkt);
		return NULL;
	}

	/* Use the headroom for the 2 bytes */
	net_buf_reserve(pkt->buffer, 0);
	for (frag = pkt->buffer; frag != NULL && left > 0; frag = frag->frags) {
		size_t n = MIN(left, net_buf_tailroom(frag));

		net_buf_add_mem(frag, buf, n);
		buf += n;
		left -= n;
	}

	if (left != 0) {
		net_pkt_unref(pkt);
		return NULL;
	}

	net_buf_pull(pkt->buffer, ETH_AMEBA_RX_PAD);
	net_pkt_cursor_init(pkt);

	return pkt;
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

	/* The length counts the frame and its FCS, not the 2 bytes ahead of the frame */
	if (meta.pkt_len > ETH_AMEBA_FCS_LEN && !meta.csum_ip && !meta.csum_l4 &&
	    !meta.rx_crc_err) {
		size_t len = meta.pkt_len - ETH_AMEBA_FCS_LEN;

		pkt = eth_ameba_rx_pkt(dev_data->iface, buf, len);
		if (pkt == NULL) {
			eth_stats_update_errors_rx(dev_data->iface);
			LOG_ERR("Could not allocate rx buffer");
		} else if (net_recv_data(dev_data->iface, pkt) < 0) {
			net_pkt_unref(pkt);
		}
	} else if (meta.pkt_len > ETH_AMEBA_FCS_LEN) {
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

	if (status & BIT_ISR_TOK_TI) {
		k_sem_give(&dev_data->tx_sem);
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
	k_sem_init(&dev_data->tx_sem, 0, 1);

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

	if (IS_ENABLED(CONFIG_ETH_AMEBA_MULTICAST_FILTER)) {
		/* Ethernet_Init() accepts every group, start empty and fill as they are joined */
		((ETHERNET_TypeDef *)RMII_REG_BASE)->ETH_MAR0 = 0;
		((ETHERNET_TypeDef *)RMII_REG_BASE)->ETH_MAR4 = 0;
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
	.get_config = eth_ameba_get_config,
	.get_phy = eth_ameba_phy_get,
#if defined(CONFIG_NET_STATISTICS_ETHERNET)
	.get_stats_type = eth_ameba_get_stats_type,
#endif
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
