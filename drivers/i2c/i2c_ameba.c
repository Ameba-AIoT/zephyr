/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @brief Driver for Realtek Ameba I2C interface
 */
#define DT_DRV_COMPAT realtek_ameba_i2c

/* Include <soc.h> before <ameba_soc.h> to avoid redefining unlikely() macro */
#include <soc.h>
#include <ameba_soc.h>

#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/clock_control.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(i2c_ameba, CONFIG_I2C_LOG_LEVEL);

#include "i2c-priv.h"

#ifdef CONFIG_I2C_AMEBA_DMA
#include <zephyr/drivers/dma.h>
#include <zephyr/cache.h>

struct i2c_ameba_dma {
	const struct device *dev;
	uint32_t channel;
	uint32_t slot;
};
#endif

struct i2c_ameba_data {
	uint32_t controller_mode;
	uint32_t target_address;
	uint32_t dev_config;
	struct k_sem bus_lock;
#if defined(CONFIG_I2C_AMEBA_POLLING) || defined(CONFIG_I2C_AMEBA_INTERRUPT)
	struct i2c_msg *msgs;
	uint8_t num_msgs;
	uint8_t tx_msg;
	uint8_t rx_msg;
	uint32_t tx_pos;
	uint32_t rx_pos;
	uint32_t rx_pending;
	uint32_t progress;
#endif
#ifdef CONFIG_I2C_AMEBA_INTERRUPT
	struct k_sem xfer_sem;
	int xfer_err;
#endif
#ifdef CONFIG_I2C_AMEBA_DMA
	struct dma_config dma_cfg;
	struct dma_block_config blk_cfg;
	volatile int flag_dma_done;
	uint32_t bus_khz;
#endif
};

struct i2c_ameba_config {
	I2C_TypeDef *I2Cx;
	uint32_t bitrate;
	uint32_t ip_clk;
	const struct pinctrl_dev_config *pcfg;
	const clock_control_subsys_t clock_subsys;
	const struct device *clock_dev;
#ifdef CONFIG_I2C_AMEBA_INTERRUPT
	void (*irq_cfg_func)(void);
#endif
#ifdef CONFIG_I2C_AMEBA_DMA
	struct i2c_ameba_dma dma_tx;
	struct i2c_ameba_dma dma_rx;
#endif
};

#define I2C_ABRT_NOACK                                                                             \
	(I2C_BIT_ABRT_7B_ADDR_NOACK | I2C_BIT_ABRT_10ADDR1_NOACK | I2C_BIT_ABRT_10ADDR2_NOACK |    \
	 I2C_BIT_ABRT_TXDATA_NOACK | I2C_BIT_ABRT_GCALL_NOACK)

/*
 * Flags for the last byte of msgs[idx]. Zephyr puts RESTART on the next message,
 * but the Ameba RESTART bit acts after the byte carrying it.
 */
static uint32_t i2c_ameba_end_cmd(const struct i2c_msg *msgs, uint8_t num_msgs, uint8_t idx,
				  uint32_t stop, uint32_t restart)
{
	if ((msgs[idx].flags & I2C_MSG_STOP) || (idx == num_msgs - 1)) {
		return stop;
	}
	if ((idx + 1 < num_msgs) && (msgs[idx + 1].flags & I2C_MSG_RESTART)) {
		return restart;
	}
	return 0;
}

static int i2c_ameba_abort(const struct device *dev)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *config = dev->config;
	uint32_t source = config->I2Cx->IC_TX_ABRT_SOURCE;

	if (source & I2C_ABRT_NOACK) {
		LOG_DBG("NACK from 0x%x (abort source 0x%x)", data->target_address, source);
	} else {
		LOG_ERR("Transfer to 0x%x aborted (abort source 0x%x)", data->target_address,
			source);
	}
	return -EIO;
}

static int i2c_ameba_xfer_end(const struct device *dev, int err)
{
	const struct i2c_ameba_config *config = dev->config;
	I2C_TypeDef *i2c = config->I2Cx;
	k_timepoint_t end = sys_timepoint_calc(K_MSEC(I2C_POLL_TIMEOUT_MS));

	I2C_ClearAllINT(i2c);
	while ((err != -ETIMEDOUT) && (i2c->IC_STATUS & I2C_BIT_MST_ACTIVITY)) {
		if (sys_timepoint_expired(end)) {
			err = (err != 0) ? err : -ETIMEDOUT;
			break;
		}
	}

	if (err != 0) {
		I2C_Cmd(i2c, DISABLE);
		/* Writing IC_TAR needs the controller idle with an empty TX FIFO, or disabled. */
		end = sys_timepoint_calc(K_MSEC(I2C_POLL_TIMEOUT_MS));
		while ((i2c->IC_ENABLE_STATUS & I2C_BIT_IC_EN) && !sys_timepoint_expired(end)) {
		}
	}
	return err;
}

#if defined(CONFIG_I2C_AMEBA_POLLING) || defined(CONFIG_I2C_AMEBA_INTERRUPT)
static bool i2c_ameba_tx_ready(const struct i2c_ameba_data *data)
{
	if (data->tx_msg >= data->num_msgs) {
		return false;
	}
	return ((data->msgs[data->tx_msg].flags & I2C_MSG_RW_MASK) == I2C_MSG_WRITE) ||
	       (data->rx_pending < I2C_TRX_BUFFER_DEPTH);
}

/*
 * Drain the RX FIFO and refill the TX FIFO. If the TX FIFO runs empty without a
 * STOP, the controller holds SCL low. Returns true when all bytes are done.
 */
static bool i2c_ameba_pump(const struct device *dev)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *config = dev->config;
	I2C_TypeDef *i2c = config->I2Cx;

	while ((data->rx_pending > 0) && (i2c->IC_STATUS & I2C_BIT_RFNE)) {
		struct i2c_msg *msg = &data->msgs[data->rx_msg];

		while (((msg->flags & I2C_MSG_RW_MASK) != I2C_MSG_READ) ||
		       (data->rx_pos == msg->len)) {
			msg = &data->msgs[++data->rx_msg];
			data->rx_pos = 0;
		}
		msg->buf[data->rx_pos++] = (uint8_t)i2c->IC_DATA_CMD;
		data->rx_pending--;
		data->progress++;
	}

	while (i2c_ameba_tx_ready(data) && (i2c->IC_STATUS & I2C_BIT_TFNF)) {
		const struct i2c_msg *msg = &data->msgs[data->tx_msg];
		uint32_t cmd;

		if ((msg->flags & I2C_MSG_RW_MASK) == I2C_MSG_READ) {
			cmd = I2C_BIT_CMD_RW;
			data->rx_pending++;
		} else {
			cmd = msg->buf[data->tx_pos];
		}
		if (++data->tx_pos == msg->len) {
			cmd |= i2c_ameba_end_cmd(data->msgs, data->num_msgs, data->tx_msg,
						 I2C_BIT_CMD_STOP, I2C_BIT_CMD_RESTART);
			data->tx_msg++;
			data->tx_pos = 0;
		}
		i2c->IC_DATA_CMD = cmd;
		data->progress++;
	}

	return (data->tx_msg == data->num_msgs) && (data->rx_pending == 0);
}

#ifdef CONFIG_I2C_AMEBA_INTERRUPT
static void i2c_ameba_isr(const struct device *dev)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *config = dev->config;
	I2C_TypeDef *i2c = config->I2Cx;
	uint32_t raw = i2c->IC_RAW_INTR_STAT;
	uint32_t mask = I2C_BIT_M_TX_ABRT;

	if (raw & I2C_BIT_TX_ABRT) {
		data->xfer_err = i2c_ameba_abort(dev);
		i2c->IC_INTR_MASK = 0;
		k_sem_give(&data->xfer_sem);
		return;
	}

	if (i2c_ameba_pump(dev)) {
		if (raw & I2C_BIT_STOP_DET) {
			i2c->IC_INTR_MASK = 0;
			k_sem_give(&data->xfer_sem);
			return;
		}
		mask |= I2C_BIT_M_STOP_DET;
	} else {
		if (data->rx_pending > 0) {
			i2c->IC_RX_TL = MIN(data->rx_pending, I2C_TRX_BUFFER_DEPTH / 2) - 1;
			mask |= I2C_BIT_M_RX_FULL;
		}
		if (i2c_ameba_tx_ready(data)) {
			mask |= I2C_BIT_M_TX_EMPTY;
		}
	}
	i2c->IC_INTR_MASK = mask;
}

static int i2c_ameba_fifo_wait(const struct device *dev)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *config = dev->config;
	I2C_TypeDef *i2c = config->I2Cx;
	uint32_t progress = data->progress;

	k_sem_reset(&data->xfer_sem);
	data->xfer_err = 0;
	i2c->IC_TX_TL = I2C_TRX_BUFFER_DEPTH / 2;
	i2c->IC_INTR_MASK = I2C_BIT_M_TX_EMPTY | I2C_BIT_M_TX_ABRT;

	while (k_sem_take(&data->xfer_sem, K_MSEC(I2C_POLL_TIMEOUT_MS)) != 0) {
		if (progress == data->progress) {
			i2c->IC_INTR_MASK = 0;
			return -ETIMEDOUT;
		}
		progress = data->progress;
	}
	return data->xfer_err;
}
#else
static int i2c_ameba_fifo_wait(const struct device *dev)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *config = dev->config;
	I2C_TypeDef *i2c = config->I2Cx;
	k_timepoint_t end = sys_timepoint_calc(K_MSEC(I2C_POLL_TIMEOUT_MS));
	uint32_t progress = data->progress;

	while (true) {
		uint32_t raw = i2c->IC_RAW_INTR_STAT;

		if (raw & I2C_BIT_TX_ABRT) {
			return i2c_ameba_abort(dev);
		}
		if (i2c_ameba_pump(dev) && (raw & I2C_BIT_STOP_DET)) {
			return 0;
		}
		if (progress != data->progress) {
			progress = data->progress;
			end = sys_timepoint_calc(K_MSEC(I2C_POLL_TIMEOUT_MS));
		} else if (sys_timepoint_expired(end)) {
			return -ETIMEDOUT;
		}
	}
}
#endif

static int i2c_ameba_fifo_xfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *config = dev->config;

	data->msgs = msgs;
	data->num_msgs = num_msgs;
	data->tx_msg = 0;
	data->tx_pos = 0;
	data->rx_msg = 0;
	data->rx_pos = 0;
	data->rx_pending = 0;
	I2C_ClearAllINT(config->I2Cx);

	return i2c_ameba_xfer_end(dev, i2c_ameba_fifo_wait(dev));
}
#endif

#ifdef CONFIG_I2C_AMEBA_DMA
static void i2c_ameba_dma_tx_cb(const struct device *dma_dev, void *user_data, uint32_t channel,
				int status)
{
	struct device *dev = user_data;
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *cfg = dev->config;
	I2C_TypeDef *i2c = cfg->I2Cx;

	I2C_DMAControl(i2c, I2C_BIT_TDMAE, DISABLE);
	data->flag_dma_done = 1;

	if (data->controller_mode != I2C_MASTER_MODE) {
		while (0 == I2C_CheckFlagState(i2c, I2C_BIT_TFE)) {
		}

		I2C_ClearAllINT(i2c);
	}

	if (dma_stop(cfg->dma_tx.dev, cfg->dma_tx.channel) < 0) {
		LOG_ERR("Stop tx ext dma failed !!");
	}

	if (status < 0) {
		LOG_ERR("DMA tx is in error state.");
	}

	if (data->controller_mode != I2C_MASTER_MODE) {
		I2C_Cmd(i2c, DISABLE);
	}
}

static void i2c_ameba_dma_rx_cb(const struct device *dma_dev, void *user_data, uint32_t channel,
				int status)
{
	struct device *dev = user_data;
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *cfg = dev->config;
	I2C_TypeDef *i2c = cfg->I2Cx;

	I2C_DMAControl(i2c, I2C_BIT_RDMAE, DISABLE);
	data->flag_dma_done = 1;

	if (data->controller_mode != I2C_MASTER_MODE) {
		while (0 == I2C_CheckFlagState(i2c, I2C_BIT_TFE)) {
		}

		I2C_ClearAllINT(i2c);
	}

	if (dma_stop(cfg->dma_rx.dev, cfg->dma_rx.channel) < 0) {
		LOG_ERR("Stop rx ext dma failed !!");
	}

	if (status < 0) {
		LOG_ERR("DMA rx is in error state.");
	}

	if (data->controller_mode != I2C_MASTER_MODE) {
		I2C_Cmd(i2c, DISABLE);
	}
}

static int i2c_tx_dma_config(const struct device *dev, uint8_t *pdata, uint32_t length)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *cfg = dev->config;
	struct dma_config *dma_cfg = &data->dma_cfg;
	struct dma_block_config *blk_cfg = &data->blk_cfg;

	memset(dma_cfg, 0, sizeof(*dma_cfg));
	memset(blk_cfg, 0, sizeof(*blk_cfg));
	dma_cfg->head_block = blk_cfg;
	blk_cfg->source_address = (uint32_t)pdata;
	blk_cfg->dest_address = (uint32_t)&cfg->I2Cx->IC_DATA_CMD;
	dma_cfg->dma_slot = cfg->dma_tx.slot;
	dma_cfg->dma_callback = i2c_ameba_dma_tx_cb;

	dma_cfg->channel_direction = MEMORY_TO_PERIPHERAL;
	dma_cfg->source_handshake = 1;
	dma_cfg->dest_handshake = 0;
	dma_cfg->channel_priority = 1; /* ? */

	/* Configure GDMA transfer */
	if (((length & 0x03) == 0) && (((uint32_t)(pdata) & 0x03) == 0)) {
		LOG_DBG(" 4-bytes aligned");
		/* 4-bytes aligned, move 4 bytes each transfer */
		dma_cfg->source_burst_length = 1;
		dma_cfg->source_data_size = 4;
		blk_cfg->block_size = length;
	} else {
		LOG_DBG(" not 4-bytes aligned");
		/* not 4-bytes aligned, move 1 byte each transfer */
		dma_cfg->source_burst_length = 4;
		dma_cfg->source_data_size = 1;
		blk_cfg->block_size = length;
	}

	dma_cfg->block_count = 1;
	blk_cfg->source_addr_adj = DMA_ADDR_ADJ_INCREMENT;
	blk_cfg->dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
	blk_cfg->source_reload_en = 0;
	blk_cfg->dest_reload_en = 0;
	blk_cfg->flow_control_mode = 0;

	dma_cfg->dest_data_size = 1;
	dma_cfg->dest_burst_length = 4;
	dma_cfg->user_data = (void *)dev;

	return dma_config(cfg->dma_tx.dev, cfg->dma_tx.channel, dma_cfg);
}

static int i2c_rx_dma_config(const struct device *dev, uint8_t *pdata, uint32_t length)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *cfg = dev->config;
	struct dma_config *dma_cfg = &data->dma_cfg;
	struct dma_block_config *blk_cfg = &data->blk_cfg;

	memset(dma_cfg, 0, sizeof(*dma_cfg));
	memset(blk_cfg, 0, sizeof(*blk_cfg));
	dma_cfg->head_block = blk_cfg;

	blk_cfg->source_address = (uint32_t)&cfg->I2Cx->IC_DATA_CMD;
	dma_cfg->dma_slot = cfg->dma_rx.slot;
	dma_cfg->dma_callback = i2c_ameba_dma_rx_cb;

	dma_cfg->channel_direction = PERIPHERAL_TO_MEMORY;
	dma_cfg->error_callback_dis = 1;
	dma_cfg->source_handshake = 0;
	dma_cfg->dest_handshake = 1;
	dma_cfg->channel_priority = 1;

	if (((uint32_t)(pdata) & 0x03) == 0) {
		/* 4-bytes aligned, move 4 bytes each transfer */
		dma_cfg->dest_burst_length = 1;
		dma_cfg->dest_data_size = 4;
	} else {
		/* 2-bytes aligned, move 2 bytes each transfer */
		dma_cfg->dest_burst_length = 4;
		dma_cfg->dest_data_size = 1;
	}

	blk_cfg->block_size = length;

	dma_cfg->block_count = 1;
	blk_cfg->dest_address = (uint32_t)pdata;
	blk_cfg->source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
	blk_cfg->dest_addr_adj = DMA_ADDR_ADJ_INCREMENT;
	blk_cfg->source_reload_en = 0;
	blk_cfg->dest_reload_en = 0;
	blk_cfg->flow_control_mode = 0;

	dma_cfg->source_data_size = 1;
	dma_cfg->source_burst_length = 4;
	dma_cfg->user_data = (void *)dev;

	return dma_config(cfg->dma_rx.dev, cfg->dma_rx.channel, dma_cfg);
}

static int i2c_send_dma_controller(const struct device *dev, uint8_t *pdata, uint32_t length,
				   uint32_t end_cmd)
{
	const struct i2c_ameba_config *cfg = dev->config;
	I2C_TypeDef *i2c = cfg->I2Cx;

	if (i2c_tx_dma_config(dev, pdata, length) < 0) {
		LOG_ERR("i2c tx dma config failed.");
		return -EIO;
	}
	sys_cache_data_flush_range(pdata, length);
	dma_start(cfg->dma_tx.dev, cfg->dma_tx.channel);

	I2C_DmaMode1Config(i2c, I2C_BIT_DMODE_ENABLE | end_cmd, length);
	I2C_DMAControl(i2c, I2C_BIT_TDMAE, ENABLE);

	return 0;
}

static int i2c_send_dma_target(const struct device *dev, uint8_t *pdata, uint32_t length)
{
	const struct i2c_ameba_config *cfg = dev->config;
	I2C_TypeDef *i2c = cfg->I2Cx;

	if (i2c_tx_dma_config(dev, pdata, length) < 0) {
		LOG_ERR("i2c tx dma config failed.");
		return -EIO;
	}
	sys_cache_data_flush_range(pdata, length);
	dma_start(cfg->dma_tx.dev, cfg->dma_tx.channel);

	I2C_DmaMode1Config(i2c, I2C_BIT_DMODE_ENABLE, length);
	while ((i2c->IC_RAW_INTR_STAT & I2C_BIT_RD_REQ) == 0) {
	}
	I2C_DMAControl(i2c, I2C_BIT_TDMAE, ENABLE);

	return 0;
}

static int i2c_receive_dma_controller(const struct device *dev, uint8_t *pdata, uint32_t length,
				      uint32_t end_cmd)
{
	const struct i2c_ameba_config *cfg = dev->config;
	I2C_TypeDef *i2c = cfg->I2Cx;

	if (i2c_rx_dma_config(dev, (uint8_t *)pdata, length) < 0) {
		LOG_ERR("i2c rx dma config failed.");
		return -EIO;
	}
	sys_cache_data_flush_and_invd_range(pdata, length);
	dma_start(cfg->dma_rx.dev, cfg->dma_rx.channel);
	I2C_DmaMode1Config(i2c, I2C_BIT_DMODE_ENABLE | I2C_BIT_DMODE_CMD | end_cmd, length);
	I2C_DMAControl(i2c, I2C_BIT_RDMAE, ENABLE);

	return 0;
}

static int i2c_receive_dma_target(const struct device *dev, uint8_t *pdata, uint32_t length)
{
	const struct i2c_ameba_config *cfg = dev->config;
	I2C_TypeDef *i2c = cfg->I2Cx;

	if (i2c_rx_dma_config(dev, (uint8_t *)pdata, length) < 0) {
		LOG_ERR("i2c rx dma config failed.");
		return -EIO;
	}
	sys_cache_data_flush_and_invd_range(pdata, length);
	dma_start(cfg->dma_rx.dev, cfg->dma_rx.channel);
	I2C_DmaMode1Config(i2c, I2C_BIT_DMODE_ENABLE, length);
	I2C_DMAControl(i2c, I2C_BIT_RDMAE, ENABLE);

	return 0;
}

static void i2c_ameba_dma_abort(const struct device *dev)
{
	const struct i2c_ameba_config *config = dev->config;
	I2C_TypeDef *i2c = config->I2Cx;

	/* Only a completed transfer clears DMA mode; left on, it restarts on enable. */
	I2C_DmaMode1Config(i2c, 0, 0);
	I2C_DMAControl(i2c, I2C_BIT_TDMAE | I2C_BIT_RDMAE, DISABLE);
	dma_stop(config->dma_tx.dev, config->dma_tx.channel);
	dma_stop(config->dma_rx.dev, config->dma_rx.channel);
}

static int i2c_ameba_dma_wait(const struct device *dev, uint32_t len, bool last)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *config = dev->config;
	I2C_TypeDef *i2c = config->I2Cx;
	/* DMA progress can't be polled, so add the block's bus time: ~9 SCL cycles per byte. */
	k_timepoint_t end =
		sys_timepoint_calc(K_MSEC(I2C_POLL_TIMEOUT_MS + len * 9U / data->bus_khz));

	while (true) {
		uint32_t raw = i2c->IC_RAW_INTR_STAT;

		if (raw & I2C_BIT_TX_ABRT) {
			return i2c_ameba_abort(dev);
		}
		if (data->flag_dma_done && !(i2c->IC_DMA_CMD & I2C_BIT_DMODE_ENABLE) &&
		    (!last || (raw & I2C_BIT_STOP_DET))) {
			return 0;
		}
		if (sys_timepoint_expired(end)) {
			return -ETIMEDOUT;
		}
	}
}

static int i2c_ameba_dma_xfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *config = dev->config;
	I2C_TypeDef *i2c = config->I2Cx;
	int err = 0;

	I2C_ClearAllINT(i2c);

	for (uint8_t i = 0; i < num_msgs && err == 0; i++) {
		uint32_t end_cmd = i2c_ameba_end_cmd(msgs, num_msgs, i, I2C_BIT_DMODE_STOP,
						     I2C_BIT_DMODE_RESTART);

		data->flag_dma_done = 0;
		if ((msgs[i].flags & I2C_MSG_RW_MASK) == I2C_MSG_WRITE) {
			err = i2c_send_dma_controller(dev, msgs[i].buf, msgs[i].len, end_cmd);
		} else {
			err = i2c_receive_dma_controller(dev, msgs[i].buf, msgs[i].len, end_cmd);
		}
		if (err == 0) {
			err = i2c_ameba_dma_wait(dev, msgs[i].len, i == num_msgs - 1);
		}
	}

	if (err != 0) {
		i2c_ameba_dma_abort(dev);
	}
	return i2c_ameba_xfer_end(dev, err);
}
#endif

static int i2c_ameba_configure(const struct device *dev, uint32_t dev_config)
{
	I2C_InitTypeDef I2C_InitStruct;

	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *config = dev->config;

	I2C_TypeDef *i2c = config->I2Cx;
	int err = 0;

	k_sem_take(&data->bus_lock, K_FOREVER);

	/* Disable I2C device */
	I2C_Cmd(i2c, DISABLE);

	I2C_StructInit(&I2C_InitStruct);

	if (config->ip_clk != 0U) {
		I2C_InitStruct.I2CIPClk = config->ip_clk;
	}

	if (dev_config & I2C_MODE_CONTROLLER) {
		I2C_InitStruct.I2CMaster = I2C_MASTER_MODE;
		/* Without RESTART_EN a requested RESTART becomes STOP + START. */
		I2C_InitStruct.I2CMstReSTR = ENABLE;
	} else {
		I2C_InitStruct.I2CMaster = I2C_SLAVE_MODE;
	}

	if (dev_config & I2C_ADDR_10_BITS) {
		I2C_InitStruct.I2CAddrMod = I2C_ADDR_10BIT;
	} else {
		I2C_InitStruct.I2CAddrMod = I2C_ADDR_7BIT;
	}

	switch (I2C_SPEED_GET(dev_config)) {
	case I2C_SPEED_STANDARD:
		I2C_InitStruct.I2CSpdMod = I2C_SS_MODE;
		I2C_InitStruct.I2CClk = (I2C_BITRATE_STANDARD / 1000);
		break;
	case I2C_SPEED_FAST:
		I2C_InitStruct.I2CSpdMod = I2C_FS_MODE;
		I2C_InitStruct.I2CClk = (I2C_BITRATE_FAST / 1000);
		break;
	case I2C_SPEED_HIGH:
		I2C_InitStruct.I2CSpdMod = I2C_HS_MODE;
		I2C_InitStruct.I2CClk = (I2C_BITRATE_HIGH / 1000);
		break;
	default:
		LOG_ERR("unsupported I2C speed %u", I2C_SPEED_GET(dev_config));
		err = -EINVAL;
		goto error;
	}

	data->controller_mode = I2C_InitStruct.I2CMaster;
	data->dev_config = dev_config;
#ifdef CONFIG_I2C_AMEBA_DMA
	data->bus_khz = I2C_InitStruct.I2CClk;
#endif

	I2C_Init(i2c, &I2C_InitStruct);

error:
	k_sem_give(&data->bus_lock);
	return err;
}

static int i2c_ameba_get_config(const struct device *dev, uint32_t *dev_config)
{
	struct i2c_ameba_data *data = dev->data;

	if (!data->dev_config) {
		return -EIO;
	}

	*dev_config = data->dev_config;

	return 0;
}

static int i2c_ameba_validate_msgs(struct i2c_msg *msgs, uint8_t num_msgs)
{
	struct i2c_msg *current = msgs;
	struct i2c_msg *next;

	/* restart check for write or read direction */
	for (uint8_t i = 1; i <= num_msgs; i++) {
		if (i < num_msgs) {
			next = current + 1;
			/*
			 * If there is a R/W transfer state change between messages,
			 * an explicit I2C_MSG_RESTART flag is needed for the second message.
			 */
			if (((current->flags & I2C_MSG_RW_MASK) !=
			     (next->flags & I2C_MSG_RW_MASK)) &&
			    ((next->flags & I2C_MSG_RESTART) == 0U)) {
				return -EINVAL;
			}
			/* Only the last message needs I2C_MSG_STOP flag to free the Bus. */
			if (current->flags & I2C_MSG_STOP) {
				return -EINVAL;
			}
		}

		if ((current->buf == NULL) || (current->len == 0U)) {
			return -EINVAL;
		}
		current++;
	}

	return 0;
}

static int i2c_ameba_transfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs,
			      uint16_t addr)
{
	struct i2c_ameba_data *data = dev->data;
	const struct i2c_ameba_config *config = dev->config;
	I2C_TypeDef *i2c = config->I2Cx;
	int err = 0;

	k_sem_take(&data->bus_lock, K_FOREVER);

	/* 1. Validate and setup message flags */
	err = i2c_ameba_validate_msgs(msgs, num_msgs);
	if (err != 0) {
		goto unlock;
	}

	/* 2. Hardware Configuration */
	I2C_SetSlaveAddress(i2c, addr);
	/* Enable i2c device */
	I2C_Cmd(i2c, ENABLE);
	data->target_address = addr;

	/* 3. Execute Transfer */
	if (data->controller_mode == I2C_MASTER_MODE) {
#ifdef CONFIG_I2C_AMEBA_DMA
		err = i2c_ameba_dma_xfer(dev, msgs, num_msgs);
#else
		err = i2c_ameba_fifo_xfer(dev, msgs, num_msgs);
#endif
		goto unlock;
	}

#if defined(CONFIG_I2C_AMEBA_DMA)
	for (uint8_t i = 0; i < num_msgs; ++i) {
		const struct i2c_msg *msg = &msgs[i];

		k_sleep(K_MSEC(5));
		data->flag_dma_done = 0;
		I2C_Cmd(i2c, ENABLE);
		if ((msg->flags & I2C_MSG_RW_MASK) == I2C_MSG_WRITE) {
			i2c_send_dma_target(dev, msg->buf, msg->len);
			while (data->flag_dma_done == 0) {
			}
		} else {
			i2c_receive_dma_target(dev, msg->buf, msg->len);
			while (data->flag_dma_done == 0) {
			}
		}
	}
#elif defined(CONFIG_I2C_AMEBA_POLLING)
	for (uint8_t i = 0; i < num_msgs; ++i) {
		const struct i2c_msg *msg = &msgs[i];
		uint32_t xfer_len;

		k_sleep(K_MSEC(5));
		if ((msg->flags & I2C_MSG_RW_MASK) == I2C_MSG_WRITE) {
			xfer_len = I2C_SlaveWrite(i2c, msg->buf, msg->len);
		} else {
			xfer_len = I2C_SlaveRead(i2c, msg->buf, msg->len);
		}

		if (xfer_len < msg->len) {
			LOG_ERR("I2C transfer aborted: %u/%u bytes (addr 0x%x)", xfer_len, msg->len,
				addr);
			err = -EIO;
			goto unlock;
		}
	}
#else
	LOG_ERR("I2C target mode is not supported in interrupt mode");
	err = -ENOTSUP;
#endif

unlock:
	k_sem_give(&data->bus_lock);
	return err;
}

static DEVICE_API(i2c, i2c_ameba_driver_api) = {
	.configure = i2c_ameba_configure,
	.get_config = i2c_ameba_get_config,
	.transfer = i2c_ameba_transfer,
};

static int i2c_ameba_init(const struct device *dev)
{
	const struct i2c_ameba_config *config = dev->config;
	struct i2c_ameba_data *data = dev->data;

	uint32_t bitrate_cfg;
	int err = 0;

	k_sem_init(&data->bus_lock, 1, 1);

	/*clk enable*/
	err = clock_control_on(config->clock_dev, (clock_control_subsys_t)config->clock_subsys);
	if (err < 0 && err != -EALREADY) {
		LOG_ERR("failed to enable i2c clock: %d", err);
		return err;
	}

	/* Configure pinmux  */
	err = pinctrl_apply_state(config->pcfg, PINCTRL_STATE_DEFAULT);
	if (err < 0) {
		return err;
	}

#ifdef CONFIG_I2C_AMEBA_INTERRUPT
	k_sem_init(&data->xfer_sem, 0, 1);
	config->irq_cfg_func();
#endif

#ifdef CONFIG_I2C_AMEBA_DMA
	if (config->dma_tx.dev == NULL || config->dma_rx.dev == NULL ||
	    !device_is_ready(config->dma_tx.dev) || !device_is_ready(config->dma_rx.dev)) {
		LOG_ERR("DMA channels not available");
		return -ENODEV;
	}
#endif

	bitrate_cfg = i2c_map_dt_bitrate(config->bitrate);
	err = i2c_ameba_configure(dev, I2C_MODE_CONTROLLER | bitrate_cfg);
	if (err < 0) {
		LOG_ERR("unsupported I2C bitrate %u", config->bitrate);
		return err;
	}

	return 0;
}

#ifdef CONFIG_I2C_AMEBA_DMA
#define I2C_AMEBA_DMA_CHANNEL(n, dir)                                                              \
	.dma_##dir = {COND_CODE_1(DT_INST_DMAS_HAS_NAME(n, dir),                                   \
		(.dev = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(n, dir)),                          \
		 .channel = DT_INST_DMAS_CELL_BY_NAME(n, dir, channel),                            \
		 .slot = DT_INST_DMAS_CELL_BY_NAME(n, dir, slot)),                                 \
		(0))},
#else
#define I2C_AMEBA_DMA_CHANNEL(n, dir)
#endif

#ifdef CONFIG_I2C_AMEBA_INTERRUPT
#define AMEBA_I2C_IRQ_HANDLER_DECL(n) static void i2c_ameba_irq_config_func_##n(void);
#define AMEBA_I2C_IRQ_HANDLER(n)                                                                   \
	static void i2c_ameba_irq_config_func_##n(void)                                            \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), i2c_ameba_isr,              \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}
#define AMEBA_I2C_IRQ_HANDLER_FUNC(n) .irq_cfg_func = i2c_ameba_irq_config_func_##n,
#else
#define AMEBA_I2C_IRQ_HANDLER_DECL(n) /* Not used */
#define AMEBA_I2C_IRQ_HANDLER(n)      /* Not used */
#define AMEBA_I2C_IRQ_HANDLER_FUNC(n) /* Not used */
#endif

#define AMEBA_I2C_INIT(n)                                                                          \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
	AMEBA_I2C_IRQ_HANDLER_DECL(n)                                                              \
	static struct i2c_ameba_data i2c_ameba_data_##n;                                           \
                                                                                                   \
	static const struct i2c_ameba_config i2c_ameba_config_##n = {                              \
		.I2Cx = (I2C_TypeDef *)DT_INST_REG_ADDR(n),                                        \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.bitrate = DT_INST_PROP(n, clock_frequency),                                       \
		.ip_clk = DT_INST_PROP_OR(n, ip_clock_frequency, 0),                               \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, idx),               \
		I2C_AMEBA_DMA_CHANNEL(n, tx) I2C_AMEBA_DMA_CHANNEL(n, rx)                          \
			AMEBA_I2C_IRQ_HANDLER_FUNC(n)};                                            \
	I2C_DEVICE_DT_INST_DEFINE(n, i2c_ameba_init, NULL, &i2c_ameba_data_##n,                    \
				  &i2c_ameba_config_##n, POST_KERNEL, CONFIG_I2C_INIT_PRIORITY,    \
				  &i2c_ameba_driver_api);                                          \
	AMEBA_I2C_IRQ_HANDLER(n)
DT_INST_FOREACH_STATUS_OKAY(AMEBA_I2C_INIT)
