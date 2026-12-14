/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_I2S_I2S_AMEBA_H_
#define ZEPHYR_DRIVERS_I2S_I2S_AMEBA_H_

#include <zephyr/drivers/dma.h>

/* Device constant configuration parameters */
struct i2s_ameba_cfg {
	AUDIO_SPORT_TypeDef *i2s;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
	const struct pinctrl_dev_config *pcfg;
	bool MultiIO;
	bool mono_stereo;
	uint8_t index;
	uint8_t pll_tune;
	uint16_t chn_len;
	uint32_t mclk_multiple;
	uint32_t mclk_fixed_max;
	uint32_t clock_mode;
	int irq;
};

struct i2s_dma_stream {
	const struct device *dma_dev;
	uint32_t dma_channel;
	struct dma_config dma_cfg;
};

struct i2s_ameba_stream {
	volatile int32_t state;
	struct i2s_config cfg;
	bool last_block;
	/* The DMA is stopped, with two FIFOs both DMAs call back and stop it once */
	bool dma_stopped;
	struct k_msgq out_queue;
};

/* Device run time data */
struct i2s_ameba_data {
	uint8_t tdmmode;
	uint8_t fifo_num;
	/* 24 bit data is only supported with more than 4 channels */
	bool unsupported_8_24;
	struct i2s_ameba_stream tx;
	struct i2s_ameba_stream rx;
	void *rx_out_msgs[CONFIG_I2S_RX_BLOCK_COUNT];
	/* RX ring, the DMA fills it and the DMA callback copies the received blocks out of it */
	uint8_t *rx_ring;
	uint32_t rx_rd;
	struct dma_block_config rx_blks[CONFIG_I2S_RX_BLOCK_COUNT];
#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
	struct dma_block_config rx_ext_blks[CONFIG_I2S_RX_BLOCK_COUNT];
#endif
	/* TX ring, i2s_write() advances tx_wr and the DMA callback advances tx_rd */
	uint8_t *tx_ring;
	volatile uint32_t tx_wr;
	volatile uint32_t tx_rd;
	struct k_sem tx_free;
	struct k_mutex tx_lock;
	/* Orders tx_wr between i2s_write() and the DMA callback, which moves it on an underrun */
	struct k_spinlock tx_ring_lock;
	/* tx_rd was moved one slot past the DMA on an underrun, see i2s_ameba_dma_tx_cb() */
	bool tx_rd_ahead;
	/* The TX DMA is configured for the ring from tx_rd, START only starts it */
	bool tx_dma_ready;
	struct dma_block_config tx_blks[CONFIG_I2S_TX_BLOCK_COUNT];
#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
	struct dma_block_config tx_ext_blks[CONFIG_I2S_TX_BLOCK_COUNT];
#endif
	struct i2s_dma_stream dma_rx;
	struct i2s_dma_stream dma_tx;
#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
	struct i2s_dma_stream dma_rx_ext;
	struct i2s_dma_stream dma_tx_ext;
#endif
};
#endif /* _ameba_I2S_H_ */
