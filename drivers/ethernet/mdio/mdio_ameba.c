/*
 * Copyright (c) 2025 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT realtek_ameba_mdio

#include <ameba_soc.h>

#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/mdio.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(mdio_ameba, CONFIG_MDIO_LOG_LEVEL);

/*
 * The MDIO engine runs from the MAC clock and the PHY needs its reference clock to answer, so the
 * clocks are set up here: the devicetree initializes this driver before the PHY and the MAC.
 */

#if defined(CONFIG_ETH_AMEBA_PHY_CLK_SOC_50M) || defined(CONFIG_ETH_AMEBA_PHY_CLK_SOC_25M) ||      \
	defined(CONFIG_ETH_AMEBA_PHY_CLK_EXT_50M)
BUILD_ASSERT(DT_INST_NODE_HAS_PROP(0, ext_clk_pin),
	     "ext-clk-pin is required when the clock goes through the EXTCLK pin");
/* Pin number of HAL, the same encoding as AMEBA_PORT_PIN() */
#define MDIO_AMEBA_EXT_CLK_PIN DT_INST_PROP(0, ext_clk_pin)
#endif

struct mdio_ameba_config {
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	const struct pinctrl_dev_config *pincfg;
};

static int mdio_ameba_read(const struct device *dev, uint8_t prtad, uint8_t regad, uint16_t *data)
{
	ARG_UNUSED(dev);

	return Ethernet_ReadPhyReg(prtad, regad, data) == RTK_SUCCESS ? 0 : -EIO;
}

static int mdio_ameba_write(const struct device *dev, uint8_t prtad, uint8_t regad, uint16_t data)
{
	ARG_UNUSED(dev);

	return Ethernet_WritePhyReg(prtad, regad, data) == RTK_SUCCESS ? 0 : -EIO;
}

static int mdio_ameba_config_clocks(void)
{
	int ret;

#if defined(CONFIG_ETH_AMEBA_PHY_CLK_EXT_50M)
	ret = Ethernet_MacClkConfig(ETH_MAC_CLK_EXT50M, MDIO_AMEBA_EXT_CLK_PIN);
#else
#if defined(CONFIG_ETH_AMEBA_PHY_CLK_SOC_50M)
	Ethernet_PhyClkConfig(MDIO_AMEBA_EXT_CLK_PIN, ETH_PHY_CLK_50M);
#elif defined(CONFIG_ETH_AMEBA_PHY_CLK_SOC_25M)
	Ethernet_PhyClkConfig(MDIO_AMEBA_EXT_CLK_PIN, ETH_PHY_CLK_25M);
#endif

	ret = Ethernet_MacClkConfig(ETH_MAC_CLK_INT50M, 0);
#endif

	return ret == RTK_SUCCESS ? 0 : -EIO;
}

static int mdio_ameba_init(const struct device *dev)
{
	const struct mdio_ameba_config *dev_cfg = dev->config;
	int ret;

	ret = mdio_ameba_config_clocks();
	if (ret < 0) {
		LOG_ERR("Ethernet clock config failed");
		return ret;
	}

	/* The clock is shared with the MAC, so do not bail out if it is on already */
	ret = clock_control_on(dev_cfg->clock_dev, dev_cfg->clock_subsys);
	if (ret < 0 && ret != -EALREADY) {
		LOG_ERR("Could not enable the MAC clock");
		return ret;
	}

	ret = pinctrl_apply_state(dev_cfg->pincfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("Could not configure MDC and MDIO pins");
		return ret;
	}

	return 0;
}

static DEVICE_API(mdio, mdio_ameba_api) = {
	.read = mdio_ameba_read,
	.write = mdio_ameba_write,
};

#define MDIO_AMEBA_DEVICE(inst)                                                                    \
	PINCTRL_DT_INST_DEFINE(inst);                                                              \
                                                                                                   \
	static const struct mdio_ameba_config mdio_ameba_config_##inst = {                         \
		.clock_dev = DEVICE_DT_GET(DT_CLOCKS_CTLR(DT_INST_PARENT(inst))),                  \
		.clock_subsys = (clock_control_subsys_t)DT_CLOCKS_CELL(DT_INST_PARENT(inst), idx), \
		.pincfg = PINCTRL_DT_INST_DEV_CONFIG_GET(inst),                                    \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(inst, mdio_ameba_init, NULL, NULL, &mdio_ameba_config_##inst,        \
			      POST_KERNEL, CONFIG_MDIO_INIT_PRIORITY, &mdio_ameba_api);

DT_INST_FOREACH_STATUS_OKAY(MDIO_AMEBA_DEVICE)
