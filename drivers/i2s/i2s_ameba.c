/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT realtek_ameba_i2s

/* Include <soc.h> before <ameba_soc.h> to avoid redefining unlikely() macro */
#include <soc.h>
#include <ameba_soc.h>
#include "ameba_audio_clock.h"
#include <string.h>

#include <zephyr/drivers/i2s.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>

#include <zephyr/kernel.h>
#include <zephyr/irq.h>
#include "i2s_ameba.h"

#include "dma_ameba_gdma.h"
#include <zephyr/cache.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(i2s_ameba);

#define I2S_AMEBA_SLOT_ALIGN 32

/*
 * The TX DMA describes the ring with one list item per slot. The slot the DMA is in tells which
 * slots are sent, that needs two slots at least.
 */
BUILD_ASSERT(CONFIG_I2S_TX_BLOCK_COUNT >= 2 && CONFIG_I2S_RX_BLOCK_COUNT >= 2);
BUILD_ASSERT(!IS_ENABLED(CONFIG_DMA_AMEBA) ||
	     (CONFIG_I2S_TX_BLOCK_COUNT <= CONFIG_DMA_AMEBA_LLI_POOL_SIZE &&
	      CONFIG_I2S_RX_BLOCK_COUNT <= CONFIG_DMA_AMEBA_LLI_POOL_SIZE));

#define I2S_AMEBA_TX_RING(n)                                                                       \
	static uint8_t i2s_ameba_tx_ring_##n[CONFIG_I2S_AMEBA_TX_RING_SIZE]                        \
		__aligned(I2S_AMEBA_SLOT_ALIGN);

#define I2S_AMEBA_RX_RING(n)                                                                       \
	static uint8_t i2s_ameba_rx_ring_##n[CONFIG_I2S_AMEBA_RX_RING_SIZE]                        \
		__aligned(I2S_AMEBA_SLOT_ALIGN);

static const struct i2s_config *i2s_ameba_config_get(const struct device *dev, enum i2s_dir dir);
static void i2s_ameba_tx_sport_fifo_empty_irq(const struct device *dev, bool enable);

static uint8_t *i2s_ameba_tx_slot(struct i2s_ameba_data *data, uint32_t idx)
{
	return data->tx_ring + (idx % CONFIG_I2S_TX_BLOCK_COUNT) * data->tx.cfg.block_size;
}

static uint8_t *i2s_ameba_rx_slot(struct i2s_ameba_data *data, uint32_t idx)
{
	return data->rx_ring + (idx % CONFIG_I2S_RX_BLOCK_COUNT) * data->rx.cfg.block_size;
}

/*
 * With more than 4 channels the frames are split over two FIFOs, FIFO0 takes the first 4 channels
 * and FIFO1 the rest. A slot holds all FIFO0 data of the block, then all FIFO1 data of the block.
 * Every sample takes 2 bytes, or 4 bytes for 24 and 32 bits.
 */
static bool i2s_ameba_two_fifos(const struct i2s_ameba_data *data)
{
	return data->fifo_num >= 2;
}

static uint32_t i2s_ameba_fifo0_part_size(const struct i2s_ameba_data *data, size_t block_size)
{
	return data->fifo_num == 2 ? block_size * 2 / 3 : block_size / 2;
}

/* Bytes of one frame that go to FIFO0 and to FIFO1 */
static void i2s_ameba_frame_fifo_bytes(const struct i2s_ameba_data *data, uint32_t word_bytes,
				       uint32_t *fifo0_bytes, uint32_t *fifo1_bytes)
{
	*fifo0_bytes = 4 * word_bytes;
	*fifo1_bytes = (data->fifo_num == 2 ? 2 : 4) * word_bytes;
}

/* Copy the frames of a block into the FIFO0 part and the FIFO1 part of a slot */
static void i2s_ameba_block_to_slot(struct i2s_ameba_data *data, uint8_t *slot, const uint8_t *src,
				    size_t size)
{
	size_t block_size = data->tx.cfg.block_size;
	uint32_t word_bytes = data->tx.cfg.word_size == 16U ? 2 : 4;
	uint32_t fifo0_bytes, fifo1_bytes, frame_bytes;
	uint8_t *fifo0_part = slot;
	uint8_t *fifo1_part = slot + i2s_ameba_fifo0_part_size(data, block_size);

	i2s_ameba_frame_fifo_bytes(data, word_bytes, &fifo0_bytes, &fifo1_bytes);
	frame_bytes = fifo0_bytes + fifo1_bytes;
	memset(slot, 0, block_size);
	for (size_t off = 0; off + frame_bytes <= size; off += frame_bytes) {
		memcpy(fifo0_part, src + off, fifo0_bytes);
		memcpy(fifo1_part, src + off + fifo0_bytes, fifo1_bytes);
		fifo0_part += fifo0_bytes;
		fifo1_part += fifo1_bytes;
	}
}

/*
 * The number of slots from the one at rd to the one the DMA is in. A DMA that moves a part of a
 * slot is at part_offset + position in the part, the slot is the address divided by the slot size.
 */
static uint32_t i2s_ameba_ring_slots_done(const uint8_t *ring, uint32_t pos, size_t block_size,
					  uint32_t count, uint32_t rd)
{
	uint32_t cur = (pos - (uint32_t)ring) / block_size % count;

	return (cur + count - rd % count) % count;
}

/*
 * The number of slots one FIFO part has done since rd, 0 when the position cannot be read. The
 * callback runs again with the next block, the count is a distance from rd and nothing is lost.
 */
static uint32_t i2s_ameba_fifo_slots_done(const struct i2s_dma_stream *dma, bool tx,
					  const uint8_t *ring, uint32_t part_offset,
					  size_t block_size, uint32_t count, uint32_t rd)
{
	struct dma_status st = {0};
	uint32_t pos;

	if (dma_get_status(dma->dma_dev, dma->dma_channel, &st) < 0) {
		LOG_ERR("Get the position of DMA channel %u failed", dma->dma_channel);
		return 0;
	}

	pos = tx ? st.read_position : st.write_position;

	return i2s_ameba_ring_slots_done(ring, pos - part_offset, block_size, count, rd);
}

/* A slot that holds no block is zero, the DMA never sends data of an older lap */
static void i2s_ameba_tx_slot_release(struct i2s_ameba_data *data)
{
	uint8_t *slot = i2s_ameba_tx_slot(data, data->tx_rd);

	memset(slot, 0, data->tx.cfg.block_size);
	sys_cache_data_flush_range(slot, data->tx.cfg.block_size);
	data->tx_rd++;
	k_sem_give(&data->tx_free);
}

/*
 * No slot is taken or written. i2s_ameba_write() takes a slot with the semaphore before it moves
 * tx_wr, tx_rd == tx_wr is true in between and the block would be lost if TX stopped then.
 */
static bool i2s_ameba_tx_ring_empty(struct i2s_ameba_data *data)
{
	return k_sem_count_get(&data->tx_free) == CONFIG_I2S_TX_BLOCK_COUNT;
}

static void i2s_ameba_tx_ring_reset(struct i2s_ameba_data *data)
{
	memset(data->tx_ring, 0, CONFIG_I2S_AMEBA_TX_RING_SIZE);
	sys_cache_data_flush_range(data->tx_ring, CONFIG_I2S_AMEBA_TX_RING_SIZE);
	data->tx_wr = 0;
	data->tx_rd = 0;
	data->tx_dma_ready = false;
	k_sem_reset(&data->tx_free);
	for (int i = 0; i < CONFIG_I2S_TX_BLOCK_COUNT; i++) {
		k_sem_give(&data->tx_free);
	}
}

/* Give the blocks that were received but not read back to the mem_slab */
static void i2s_ameba_rx_queue_purge(struct i2s_ameba_stream *stream)
{
	void *buffer;

	while (k_msgq_get(&stream->out_queue, &buffer, K_NO_WAIT) == 0) {
		if (buffer != NULL) {
			k_mem_slab_free(stream->cfg.mem_slab, buffer);
		}
	}
}

uint32_t i2s_ameba_tx_fifo_empty_handler(struct device *dev)
{
	const struct i2s_ameba_cfg *cfg = dev->config;
	struct i2s_ameba_data *data = dev->data;
	struct i2s_ameba_stream *stream = &data->tx;
	AUDIO_SPORT_TypeDef *SPORTx = cfg->i2s;

	if (data->fifo_num == 0 || data->fifo_num == 1) {
		if (SPORTx->SP_FIFO_CTRL & SP_BIT_TX_FIFO_EMPTY_INTR_0) {
			/* Clear TX FIFO0 irq. */
			SPORTx->SP_INT_CTRL |= SP_INTR_CLR_0(2);
			/* FIFO0 empty. */
			goto sport_end;
		}
	} else if (data->fifo_num == 2 || data->fifo_num == 3) {
		/*
		 * The SPORT needs both FIFOs for a frame, it stops when the first one is empty. The
		 * other one may still hold the zeros that the DMA sent after the last slot.
		 */
		if (SPORTx->SP_FIFO_CTRL &
		    (SP_BIT_TX_FIFO_EMPTY_INTR_0 | SP_BIT_TX_FIFO_EMPTY_INTR_1)) {
			/* Clear TX FIFO0 and FIFO1 irq. */
			SPORTx->SP_INT_CTRL |= SP_INTR_CLR_0(2);
			SPORTx->SP_INT_CTRL |= SP_INTR_CLR_1(2);
			goto sport_end;
		}
	}
	return 0;

sport_end:
	i2s_ameba_tx_sport_fifo_empty_irq(dev, 0);
	if (stream->state == I2S_STATE_STOPPING) {
		LOG_DBG("I2S TX FIFO is empty. Deinit AUDIO SPORT.");
		stream->state = I2S_STATE_READY;
		AUDIO_SP_Deinit(cfg->index, SP_DIR_TX);
	}
	return 0;
}

static void i2s_ameba_tx_sport_fifo_empty_irq(const struct device *dev, bool enable)
{
	const struct i2s_ameba_cfg *cfg = dev->config;
	struct i2s_ameba_data *data = dev->data;
	AUDIO_SPORT_TypeDef *SPORTx = cfg->i2s;

	if (data->fifo_num == 2 || data->fifo_num == 3) {
		if (enable) {
			SPORTx->SP_INT_CTRL |= SP_INT_ENABLE_DSP_1(BIT(4));
		} else {
			SPORTx->SP_INT_CTRL &= ~SP_INT_ENABLE_DSP_1(BIT(4));
		}
	}

	if (enable) {
		irq_connect_dynamic(cfg->irq, 0, (void *)i2s_ameba_tx_fifo_empty_handler,
				    (void *)dev, 0);
		SPORTx->SP_INT_CTRL |= SP_INT_ENABLE_DSP_0(BIT(4));
		irq_enable(cfg->irq);
	} else {
		SPORTx->SP_INT_CTRL &= ~SP_INT_ENABLE_DSP_0(BIT(4));
		irq_disable(cfg->irq);
		irq_connect_dynamic(cfg->irq, 0, NULL, NULL, 0);
	}
}

static void i2s_ameba_tx_stream_stop(const struct device *dev, bool drop)
{
	struct i2s_ameba_data *data = dev->data;
	struct i2s_ameba_stream *stream = &data->tx;
	const struct i2s_ameba_cfg *cfg = dev->config;

	/*
	 * With two FIFOs both DMAs call back, the DMAs are stopped once. A drop still cleans up
	 * after a stop that waited for the SPORT FIFO-EMPTY.
	 */
	if (!stream->dma_stopped) {
		stream->dma_stopped = true;

		/* Safe: called from DMA completion callback or when DMA is not running. */
		if (dma_stop(data->dma_tx.dma_dev, data->dma_tx.dma_channel) < 0) {
			LOG_ERR("Stop tx dma failed !!");
		}

#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
		if ((data->fifo_num == 2 || data->fifo_num == 3) &&
		    (dma_stop(data->dma_tx_ext.dma_dev, data->dma_tx_ext.dma_channel) < 0)) {
			LOG_ERR("Stop tx ext dma failed !!");
		}
#endif

		AUDIO_SP_DmaCmd(cfg->index, DISABLE);
	} else if (!drop) {
		return;
	}

	if (drop) {
		/* A PREPARE or DROP may come before the FIFO-EMPTY of the underrun */
		i2s_ameba_tx_sport_fifo_empty_irq(dev, 0);
		AUDIO_SP_Deinit(cfg->index, SP_DIR_TX);
		i2s_ameba_tx_ring_reset(data);
		stream->state = I2S_STATE_READY;
	} else {
		LOG_DBG("DMA DONE. Wait SPORT FIFO-EMPTY.");
		i2s_ameba_tx_sport_fifo_empty_irq(dev, 1);
	}
}

static void i2s_ameba_rx_stream_stop(const struct device *dev, bool drop)
{
	struct i2s_ameba_data *data = dev->data;
	struct i2s_ameba_stream *stream = &data->rx;
	const struct i2s_ameba_cfg *cfg = dev->config;

	/*
	 * With two FIFOs both DMAs call back, the DMAs are stopped once. A drop still gives back
	 * the received blocks after a stop that kept them, such as the one of an overrun.
	 */
	if (!stream->dma_stopped) {
		stream->dma_stopped = true;

		/* Safe: called from DMA completion callback or when DMA is not running. */
		if (dma_stop(data->dma_rx.dma_dev, data->dma_rx.dma_channel) < 0) {
			LOG_ERR("Stop rx dma failed !!");
		}

#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
		if ((data->fifo_num == 2 || data->fifo_num == 3) &&
		    (dma_stop(data->dma_rx_ext.dma_dev, data->dma_rx_ext.dma_channel) < 0)) {
			LOG_ERR("Stop rx ext dma failed !!");
		}
#endif

		AUDIO_SP_DmaCmd(cfg->index, DISABLE);
		AUDIO_SP_Deinit(cfg->index, SP_DIR_RX);
	}

	if (drop) {
		i2s_ameba_rx_queue_purge(stream);
	}
}

/* Fail RX: a reader that waits for a block is woken with a NULL one and gets -EIO */
static void i2s_ameba_rx_stream_fail(const struct device *dev)
{
	struct i2s_ameba_data *data = dev->data;
	struct i2s_ameba_stream *stream = &data->rx;
	void *wake = NULL;

	stream->state = I2S_STATE_ERROR;
	i2s_ameba_rx_stream_stop(dev, false);
	/* A full queue has no waiting reader */
	(void)k_msgq_put(&stream->out_queue, &wake, K_NO_WAIT);
}

static void i2s_ameba_dma_tx_cb(const struct device *dma_dev, void *user_data, uint32_t channel,
				int status)
{
	struct device *dev = user_data;
	struct i2s_ameba_data *data = dev->data;
	struct i2s_ameba_stream *stream = &data->tx;
	uint32_t n;

	if (status < 0) {
		/* The ring keeps raising the error until it is stopped */
		LOG_ERR("DMA tx is in error state.");
		stream->state = I2S_STATE_ERROR;
		i2s_ameba_tx_stream_stop(dev, false);
		/* Wake a writer that waits for a free slot, it gets -EIO */
		k_sem_reset(&data->tx_free);
		return;
	}

	/* A failed stream waits for PREPARE or DROP */
	if (stream->state == I2S_STATE_ERROR) {
		return;
	}

	/*
	 * The DMA follows the ring, the slots before the one it sends from are sent.
	 * Interrupts of several blocks may have merged into this one.
	 */
	n = i2s_ameba_fifo_slots_done(&data->dma_tx, true, data->tx_ring, 0, stream->cfg.block_size,
				      CONFIG_I2S_TX_BLOCK_COUNT, data->tx_rd);

#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
	if (i2s_ameba_two_fifos(data)) {
		/* A slot is sent when both FIFO parts are, the slower DMA counts */
		n = MIN(n, i2s_ameba_fifo_slots_done(
				   &data->dma_tx_ext, true, data->tx_ring,
				   i2s_ameba_fifo0_part_size(data, stream->cfg.block_size),
				   stream->cfg.block_size, CONFIG_I2S_TX_BLOCK_COUNT, data->tx_rd));
	}
#endif

	n = MIN(n, data->tx_wr - data->tx_rd);
	while (n--) {
		i2s_ameba_tx_slot_release(data);
	}

	/* Underrun: i2s_write() fails until PREPARE or DROP */
	if (stream->state == I2S_STATE_RUNNING && !stream->last_block &&
	    i2s_ameba_tx_ring_empty(data)) {
		stream->state = I2S_STATE_ERROR;
		LOG_ERR("I2S TX underrun");
		i2s_ameba_tx_stream_stop(dev, false);
		return;
	}

	if (stream->last_block || i2s_ameba_tx_ring_empty(data) ||
	    (stream->state != I2S_STATE_RUNNING && stream->state != I2S_STATE_STOPPING)) {
		i2s_ameba_tx_stream_stop(dev, false);
	}
}

/* Interleave the frames from the FIFO0 part and the FIFO1 part of a slot into a block */
static void i2s_ameba_slot_to_block(struct i2s_ameba_data *data, uint8_t *dst, const uint8_t *slot)
{
	size_t block_size = data->rx.cfg.block_size;
	uint32_t word_bytes = data->rx.cfg.word_size == 16U ? 2 : 4;
	uint32_t fifo0_bytes, fifo1_bytes, frame_bytes;
	const uint8_t *fifo0_part = slot;
	const uint8_t *fifo1_part = slot + i2s_ameba_fifo0_part_size(data, block_size);

	i2s_ameba_frame_fifo_bytes(data, word_bytes, &fifo0_bytes, &fifo1_bytes);
	frame_bytes = fifo0_bytes + fifo1_bytes;
	for (size_t off = 0; off + frame_bytes <= block_size; off += frame_bytes) {
		memcpy(dst + off, fifo0_part, fifo0_bytes);
		memcpy(dst + off + fifo0_bytes, fifo1_part, fifo1_bytes);
		fifo0_part += fifo0_bytes;
		fifo1_part += fifo1_bytes;
	}
}

/* Copy the slot at rx_rd into a block of the slab and queue it, false when there is no room */
static bool i2s_ameba_rx_slot_deliver(struct i2s_ameba_data *data)
{
	struct i2s_ameba_stream *stream = &data->rx;
	uint8_t *slot = i2s_ameba_rx_slot(data, data->rx_rd);
	void *buffer;

	if (k_mem_slab_alloc(stream->cfg.mem_slab, &buffer, K_NO_WAIT) != 0) {
		LOG_ERR("buffer alloc from slab %p failed", stream->cfg.mem_slab);
		return false;
	}

	sys_cache_data_invd_range(slot, stream->cfg.block_size);
	if (i2s_ameba_two_fifos(data)) {
		i2s_ameba_slot_to_block(data, buffer, slot);
	} else {
		memcpy(buffer, slot, stream->cfg.block_size);
	}
	if (k_msgq_put(&stream->out_queue, &buffer, K_NO_WAIT) != 0) {
		LOG_ERR("buffer %p -> out_queue %p failed", buffer, &stream->out_queue);
		k_mem_slab_free(stream->cfg.mem_slab, buffer);
		return false;
	}

	data->rx_rd++;
	return true;
}

static void i2s_ameba_dma_rx_cb(const struct device *dma_dev, void *user_data, uint32_t channel,
				int status)
{
	struct device *dev = user_data;
	struct i2s_ameba_data *data = dev->data;
	struct i2s_ameba_stream *stream = &data->rx;
	uint32_t n;

	if (status < 0) {
		LOG_ERR("DMA rx is in error state.");
		i2s_ameba_rx_stream_fail(dev);
		return;
	}

	if (stream->state == I2S_STATE_ERROR) {
		LOG_ERR("Error state in rx callback.");
		i2s_ameba_rx_stream_stop(dev, true);
		return;
	}

	/*
	 * The DMA follows the ring, the slots before the one it writes to are received.
	 * Interrupts of several blocks may have merged into this one.
	 */
	n = i2s_ameba_fifo_slots_done(&data->dma_rx, false, data->rx_ring, 0,
				      stream->cfg.block_size, CONFIG_I2S_RX_BLOCK_COUNT,
				      data->rx_rd);

#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
	if (i2s_ameba_two_fifos(data)) {
		/* A slot is received when both FIFO parts are, the slower DMA counts */
		n = MIN(n, i2s_ameba_fifo_slots_done(
				   &data->dma_rx_ext, false, data->rx_ring,
				   i2s_ameba_fifo0_part_size(data, stream->cfg.block_size),
				   stream->cfg.block_size, CONFIG_I2S_RX_BLOCK_COUNT, data->rx_rd));
	}
#endif

	while (n--) {
		if (!i2s_ameba_rx_slot_deliver(data)) {
			i2s_ameba_rx_stream_fail(dev);
			return;
		}
	}

	/* A STOP or DRAIN trigger ends the reception with the block that was received */
	if (stream->state == I2S_STATE_STOPPING) {
		i2s_ameba_rx_stream_stop(dev, false);
		stream->state = I2S_STATE_READY;
	}
}

static int i2s_ameba_enable_clock(const struct device *dev)
{
	const struct i2s_ameba_cfg *cfg = dev->config;

	if (!device_is_ready(cfg->clock_dev)) {
		LOG_ERR("clock control device not ready");
		return -ENODEV;
	}

	/* enables I2S peripheral */
	int ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);

	if (ret < 0 && ret != -EALREADY) {
		LOG_ERR("Could not enable I2S clock");
		return -EIO;
	}

	return 0;
}

static int i2s_ameba_start_state_check(struct i2s_ameba_stream *stream)
{
	int retry = 3;

	while (stream->state == I2S_STATE_STOPPING) {
		k_sleep(K_MSEC(1));
		LOG_WRN("Last SPORT is STOPPING, will wait a while...");
		if (retry-- < 0) {
			break;
		}
	}

	if ((stream->state != I2S_STATE_READY) && (stream->state != I2S_STATE_NOT_READY)) {
		LOG_ERR("Stream state (%d) is error for configure.", stream->state);
		return -EIO;
	}
	return 0;
}

static int i2s_ameba_configure(const struct device *dev, enum i2s_dir dir,
			       const struct i2s_config *i2s_cfg)
{
	struct i2s_ameba_data *data = dev->data;
	const struct i2s_ameba_cfg *const cfg = dev->config;
	uint8_t sp_dir;
	struct i2s_ameba_stream *stream;
	int ret = 0;

	ret = i2s_ameba_start_state_check(&data->tx);
	if (ret < 0) {
		LOG_ERR("I2S TX configure error: wrong state");
		return -EINVAL;
	}

	ret = i2s_ameba_start_state_check(&data->rx);
	if (ret < 0) {
		LOG_ERR("I2S RX configure error: wrong state");
		return -EINVAL;
	}

	if (dir == I2S_DIR_RX) {
		stream = &data->rx;
		sp_dir = SP_DIR_RX;
		AUDIO_SP_Deinit(cfg->index, SP_DIR_RX);
	} else if (dir == I2S_DIR_TX) {
		stream = &data->tx;
		sp_dir = SP_DIR_TX;
		AUDIO_SP_Deinit(cfg->index, SP_DIR_TX);
	} else {
		LOG_ERR("Unsupported I2S direction");
		data->tx.state = I2S_STATE_NOT_READY;
		data->rx.state = I2S_STATE_NOT_READY;
		return -EINVAL;
	}

	if (i2s_cfg->frame_clk_freq != 0U &&
	    (i2s_cfg->block_size % I2S_AMEBA_SLOT_ALIGN != 0U ||
	     (dir == I2S_DIR_TX &&
	      i2s_cfg->block_size * CONFIG_I2S_TX_BLOCK_COUNT > CONFIG_I2S_AMEBA_TX_RING_SIZE) ||
	     (dir == I2S_DIR_RX &&
	      i2s_cfg->block_size * CONFIG_I2S_RX_BLOCK_COUNT > CONFIG_I2S_AMEBA_RX_RING_SIZE))) {
		LOG_ERR("block_size %u is not a multiple of %u or the blocks exceed the ring",
			i2s_cfg->block_size, I2S_AMEBA_SLOT_ALIGN);
		return -EINVAL;
	}

	/*
	 * With more than 4 channels the frames are split over two FIFOs, a block of whole frames
	 * gives parts of 4 bytes multiples. 6 channels need 96 bytes multiples with the 32 bytes
	 * alignment, 8 channels are fine with it.
	 */
	if (i2s_cfg->frame_clk_freq != 0U && i2s_cfg->channels > 4U) {
		uint32_t frame_bytes = i2s_cfg->channels * (i2s_cfg->word_size == 16U ? 2U : 4U);

		if (i2s_cfg->block_size % frame_bytes != 0U) {
			LOG_ERR("block_size %u is not a multiple of the frame size %u",
				i2s_cfg->block_size, frame_bytes);
			return -EINVAL;
		}
	}

	memcpy(&stream->cfg, i2s_cfg, sizeof(struct i2s_config));

	if (i2s_cfg->frame_clk_freq == 0U) {
		LOG_WRN("Invalid frame_clk_freq %u", i2s_cfg->frame_clk_freq);
		if (dir == I2S_DIR_TX) {
			data->tx.state = I2S_STATE_NOT_READY;
		} else {
			data->rx.state = I2S_STATE_NOT_READY;
		}
		return 0;
	}

	SP_InitTypeDef SP_InitStruct;
	AUDIO_ClockParams Clock_Params = {0};
	AUDIO_InitParams Init_Params;
	bool slave;

	uint16_t chn_len1;
	uint16_t xtal_enable;

	/* choose XTAL or PLL */
	switch (cfg->chn_len) {
	case SP_TXCL_16:
		chn_len1 = SP_CL_16;
		break;
	case SP_TXCL_20:
		chn_len1 = SP_CL_20;
		break;
	case SP_TXCL_24:
		chn_len1 = SP_CL_24;
		break;
	default:
		chn_len1 = SP_CL_32;
		break;
	}

	if (cfg->MultiIO) {
		data->tdmmode = 0;
	} else {
		/*
		 * The tdm mode is normally decided by channels.
		 * For advanced setting, tdm can be different from channels,
		 * but need more codes to pad or deal with free channels!
		 */
		data->tdmmode = (i2s_cfg->channels - 1) / 2;
	}
	Init_Params.chn_len = chn_len1;
	Init_Params.chn_cnt = (data->tdmmode + 1U) * 2U;
	Init_Params.sr = i2s_cfg->frame_clk_freq;

	Init_Params.codec_multiplier_with_rate = cfg->mclk_multiple;
	Init_Params.sport_mclk_fixed_max = cfg->mclk_fixed_max;

	if (cfg->clock_mode == I2S_CLOCK_XTAL40M) {
		xtal_enable = 1;
	} else {
		xtal_enable = 0;
	}

	/* get MCLK div */
	Audio_Clock_Choose(xtal_enable, &Init_Params, &Clock_Params);

	AUDIO_SP_StructInit(&SP_InitStruct);

	/*
	 * set I2S Data Format
	 * 16-bit data extended on 32-bit channel length excluded
	 */
	if (i2s_cfg->word_size == 16U) {
		SP_InitStruct.SP_SelWordLen = 0;
	} else if (i2s_cfg->word_size == 24U) {
		SP_InitStruct.SP_SelWordLen = 2U;
	} else if (i2s_cfg->word_size == 32U) {
		SP_InitStruct.SP_SelWordLen = 4U;
	} else {
		LOG_ERR("invalid word size");
		return -EINVAL;
	}

	if ((i2s_cfg->options & I2S_OPT_PINGPONG) == I2S_OPT_PINGPONG) {
		LOG_ERR("Ping-pong mode not supported");
		return -ENOTSUP;
	}

	/* set I2S Standard */
	switch (i2s_cfg->format & I2S_FMT_DATA_FORMAT_MASK) {
	case I2S_FMT_DATA_FORMAT_I2S:
		if ((i2s_cfg->format & I2S_FMT_DATA_ORDER_LSB) || (i2s_cfg->channels == 3U)) {
			return -EINVAL;
		}
		SP_InitStruct.SP_SelDataFormat = i2s_cfg->format;
		break;

	case I2S_FMT_DATA_FORMAT_PCM_SHORT: /* PCM_A */
		SP_InitStruct.SP_SelDataFormat = i2s_cfg->format + 1U;
		break;

	case I2S_FMT_DATA_FORMAT_PCM_LONG:
		LOG_ERR("Unsupported I2S data format: I2S_FMT_DATA_FORMAT_PCM_LONG");
		return -EINVAL;

	case I2S_FMT_DATA_FORMAT_LEFT_JUSTIFIED:
		SP_InitStruct.SP_SelDataFormat = i2s_cfg->format - 2U;
		break;

	case I2S_FMT_DATA_FORMAT_RIGHT_JUSTIFIED:
		LOG_ERR("Unsupported I2S data format: I2S_FMT_DATA_FORMAT_RIGHT_JUSTIFIED");
		return -EINVAL;

	default:
		LOG_ERR("Unsupported I2S data format: others");
		return -EINVAL;
	}

	if (i2s_cfg->channels == 1U) {
		SP_InitStruct.SP_SelI2SMonoStereo = SP_CH_MONO;
	} else {
		SP_InitStruct.SP_SelI2SMonoStereo = SP_CH_STEREO;
	}

	/*
	 * channel = 1, use fifo-0.
	 * channel = 2, use fifo-0 for left and right.
	 * channel = 4, use fifo-0 and fifo-1.
	 * channel = 6, use fifo-0, fifo-1, and fifo-2.
	 * channel = 8, use fifo-0, fifo-1, fifo-2 and fifo-3.
	 */
	if ((i2s_cfg->channels % 2 == 1) && (i2s_cfg->channels != 1)) {
		return -EINVAL;
	}
#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
	if (i2s_cfg->channels > 8) {
		LOG_ERR("Do not support channels above 8.");
		return -EINVAL;
	}
#else
	if (i2s_cfg->channels > 4) {
		LOG_ERR("See macro: CONFIG_I2S_CHANNEL_EXT");
		return -EINVAL;
	}
#endif
	data->fifo_num = (i2s_cfg->channels - 1) / 2;
	data->unsupported_8_24 = false;
	if (i2s_cfg->word_size == 24U) {
		LOG_WRN("ATTENTION: i2s_ameba only support I2S_8_24 mode!! "
			"Data inside buffer must been padded by upper layer.");
		data->unsupported_8_24 = !i2s_ameba_two_fifos(data);
	}

	SP_InitStruct.SP_SelTDM = data->tdmmode;
	SP_InitStruct.SP_SelFIFO = data->fifo_num;
	SP_InitStruct.SP_SetMultiIO = cfg->MultiIO;
	SP_InitStruct.SP_SR = i2s_cfg->frame_clk_freq;
	SP_InitStruct.SP_SelChLen = cfg->chn_len;

#if defined(CONFIG_SOC_SERIES_AMEBASMART)
	/* Enable the chosen I2S PLL, route it to the SPORT and divide it. */
	switch (Clock_Params.Clock) {
	case PLL_CLOCK_98P304M:
		PLL_I2S_98P304M(ENABLE);
		RCC_PeriphClockSource_SPORT(cfg->index, CKSL_I2S_PLL98M);
		PLL_I2S_Div(cfg->index, Clock_Params.PLL_DIV);
		break;
	case PLL_CLOCK_45P1584M:
		PLL_I2S_45P158M(ENABLE);
		RCC_PeriphClockSource_SPORT(cfg->index, CKSL_I2S_PLL45M);
		PLL_I2S_Div(cfg->index, Clock_Params.PLL_DIV);
		break;
	case PLL_CLOCK_24P576M:
		PLL_I2S_24P576M(ENABLE);
		RCC_PeriphClockSource_SPORT(cfg->index, CKSL_I2S_PLL24M);
		PLL_I2S_Div(cfg->index, Clock_Params.PLL_DIV);
		break;
	case I2S_CLOCK_XTAL40M:
		RCC_PeriphClockSource_SPORT(cfg->index, CKSL_I2S_XTAL40M);
		break;
	default:
		LOG_ERR("No SPORT clock for rate %u", i2s_cfg->frame_clk_freq);
		return -ENOTSUP;
	}
	SP_InitStruct.SP_SelClk = Clock_Params.Clock / Clock_Params.PLL_DIV;

	/* SP_CTRL0.MCLK_SEL: 0 is /4, 1 is /2, 2 is /1. */
	switch (Clock_Params.MCLK_DIV) {
	case 1:
		AUDIO_SP_SetMclkDiv(cfg->index, 2);
		break;
	case 2:
		AUDIO_SP_SetMclkDiv(cfg->index, 1);
		break;
	default:
		AUDIO_SP_SetMclkDiv(cfg->index, 0);
		break;
	}
#else
	SP_InitStruct.SP_SelClk = cfg->clock_mode;

	/* set MCLK */
	AUDIO_SP_SetMclkDiv(cfg->index, Clock_Params.MCLK_NI, Clock_Params.MCLK_MI);
#endif

	if ((i2s_cfg->options & I2S_OPT_LOOPBACK) == I2S_OPT_LOOPBACK) {
		AUDIO_SP_SetSelfLPBK(cfg->index);
	}

	AUDIO_SP_Init(cfg->index, sp_dir, &SP_InitStruct);

	if (dir == I2S_DIR_TX) {
		data->tx.state = I2S_STATE_READY;
	} else {
		data->rx.state = I2S_STATE_READY;
	}

	if (i2s_cfg->options & I2S_OPT_FRAME_CLK_TARGET ||
	    i2s_cfg->options & I2S_OPT_BIT_CLK_TARGET) {
		slave = true; /* slave */
	} else {
		slave = false; /* master */
	}

	if ((i2s_cfg->options & I2S_OPT_LOOPBACK) == I2S_OPT_LOOPBACK) {
		/* Single i2s-loopback cannot be slave-mode (always need clock). */
		slave = false;
	}

	AUDIO_SP_SetMasterSlave(cfg->index, slave); /* master:0 slave:1 */

#if !defined(CONFIG_SOC_SERIES_AMEBASMART)
	/* AmebaSmart has no AUDIO_SP_SetPinMux(); it routes SPORT pins via pinctrl. */
	if (cfg->MultiIO == 1) {
		if (dir == I2S_DIR_RX) {
			switch (i2s_cfg->channels) {
			case 1:
			case 2: {
				AUDIO_SP_SetPinMux(cfg->index, DIN0_FUNC);
				break;
			}
			case 3:
			case 4:
				AUDIO_SP_SetPinMux(cfg->index, DIN0_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DIN1_FUNC);
				break;
			case 5:
			case 6:
				AUDIO_SP_SetPinMux(cfg->index, DIN0_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DIN1_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DIN2_FUNC);
				break;
			case 7:
			case 8:
				AUDIO_SP_SetPinMux(cfg->index, DIN0_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DIN1_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DIN2_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DIN3_FUNC);
				break;
			default:
				LOG_ERR("Unsupported I2S channel");
				return -EINVAL;
			}
		} else {
			switch (i2s_cfg->channels) {
			case 1:
			case 2:
				AUDIO_SP_SetPinMux(cfg->index, DOUT0_FUNC);
				break;
			case 3:
			case 4:
				AUDIO_SP_SetPinMux(cfg->index, DOUT0_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DOUT1_FUNC);
				break;
			case 5:
			case 6:
				AUDIO_SP_SetPinMux(cfg->index, DOUT0_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DOUT1_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DOUT2_FUNC);
				break;
			case 7:
			case 8:
				AUDIO_SP_SetPinMux(cfg->index, DOUT0_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DOUT1_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DOUT2_FUNC);
				AUDIO_SP_SetPinMux(cfg->index, DOUT3_FUNC);
				break;
			default:
				LOG_ERR("Unsupported I2S channel");
				return -EINVAL;
			}
		}
	} else { /* cfg->MultiIO == 0 */
		if (dir == I2S_DIR_RX) {
			AUDIO_SP_SetPinMux(cfg->index, DIN0_FUNC);
		} else {
			AUDIO_SP_SetPinMux(cfg->index, DOUT0_FUNC);
		}
	}
#endif /* !CONFIG_SOC_SERIES_AMEBASMART */

	/* Clear Software buffers for next transform. */
	i2s_ameba_rx_queue_purge(&data->rx);
	if (dir == I2S_DIR_TX) {
		i2s_ameba_tx_ring_reset(data);
	}

	return 0;
}

static const struct i2s_config *i2s_ameba_config_get(const struct device *dev, enum i2s_dir dir)
{
	struct i2s_ameba_data *data = dev->data;
	struct i2s_ameba_stream *stream;

	if (dir == I2S_DIR_RX) {
		stream = &data->rx;
	} else {
		stream = &data->tx;
	}

	if (stream->state == I2S_STATE_NOT_READY) {
		return NULL;
	}

	return &stream->cfg;
}

/*
 * Describe the part of every slot that goes to one FIFO as a cyclic list, starting with the slot
 * of block slot_first. part_offset and part_bytes tell where the part is in a slot.
 */
static int i2s_ameba_tx_fifo_dma_config(const struct device *dev, struct i2s_dma_stream *i2s_dma,
					struct dma_block_config *blks, volatile uint32_t *fifo,
					uint32_t slot_first, uint32_t part_offset,
					uint32_t part_bytes)
{
	struct i2s_ameba_data *data = dev->data;
	uint32_t handshake_index = i2s_dma->dma_cfg.dma_slot;

	memset(&i2s_dma->dma_cfg, 0, sizeof(struct dma_config));
	memset(blks, 0, CONFIG_I2S_TX_BLOCK_COUNT * sizeof(*blks));
	i2s_dma->dma_cfg.head_block = &blks[0];

	i2s_dma->dma_cfg.dma_slot = handshake_index;
	i2s_dma->dma_cfg.dma_callback = i2s_ameba_dma_tx_cb;

	i2s_dma->dma_cfg.channel_direction = MEMORY_TO_PERIPHERAL;
	i2s_dma->dma_cfg.complete_callback_en = 1;
	i2s_dma->dma_cfg.error_callback_dis = 1;
	i2s_dma->dma_cfg.source_handshake = 1;
	i2s_dma->dma_cfg.dest_handshake = 0;
	i2s_dma->dma_cfg.channel_priority = 1;
	i2s_dma->dma_cfg.cyclic = 1;

	/* The parts and the slots are multiples of 4 bytes, move 4 bytes */
	i2s_dma->dma_cfg.source_burst_length = 4;
	i2s_dma->dma_cfg.source_data_size = 4;

	i2s_dma->dma_cfg.block_count = CONFIG_I2S_TX_BLOCK_COUNT;
	for (uint32_t i = 0; i < CONFIG_I2S_TX_BLOCK_COUNT; i++) {
		struct dma_block_config *blk = &blks[i];

		blk->source_address =
			(uint32_t)i2s_ameba_tx_slot(data, slot_first + i) + part_offset;
		blk->dest_address = (uint32_t)fifo;
		blk->block_size = part_bytes;
		blk->source_addr_adj = DMA_ADDR_ADJ_INCREMENT;
		blk->dest_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
		blk->next_block = i + 1 < CONFIG_I2S_TX_BLOCK_COUNT ? &blks[i + 1] : NULL;
	}

	i2s_dma->dma_cfg.dest_data_size = 4;
	i2s_dma->dma_cfg.dest_burst_length = 4;
	i2s_dma->dma_cfg.user_data = (void *)dev;

	return dma_config(i2s_dma->dma_dev, i2s_dma->dma_channel, &i2s_dma->dma_cfg);
}

/* The DMA sends the slots of the ring in a cycle, starting with the slot of block slot_first */
static int i2s_ameba_tx_ring_dma_setup(const struct device *dev, uint32_t slot_first)
{
	struct i2s_ameba_data *data = dev->data;
	const struct i2s_ameba_cfg *cfg = dev->config;
	uint32_t length = data->tx.cfg.block_size;

	if (!i2s_ameba_two_fifos(data)) {
		return i2s_ameba_tx_fifo_dma_config(dev, &data->dma_tx, data->tx_blks,
						    &cfg->i2s->SP_TX_FIFO_0_WR_ADDR, slot_first, 0,
						    length);
	}

#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
	uint32_t fifo0_part_bytes = i2s_ameba_fifo0_part_size(data, length);
	uint32_t fifo1_part_bytes = length - fifo0_part_bytes;
	int ret = i2s_ameba_tx_fifo_dma_config(dev, &data->dma_tx, data->tx_blks,
					       &cfg->i2s->SP_TX_FIFO_0_WR_ADDR, slot_first, 0,
					       fifo0_part_bytes);

	if (ret < 0) {
		LOG_ERR("Config TX DMA failed!");
		return ret;
	}

	ret = i2s_ameba_tx_fifo_dma_config(dev, &data->dma_tx_ext, data->tx_ext_blks,
					   &cfg->i2s->SP_TX_FIFO_1_WR_ADDR, slot_first,
					   fifo0_part_bytes, fifo1_part_bytes);
	if (ret < 0) {
		LOG_ERR("Config TX DMA EXT failed!");
	}
	return ret;
#else
	return -ENOTSUP;
#endif
}

/*
 * Describe the part of every slot that one FIFO fills as a cyclic list, starting with the slot of
 * block slot_first. part_offset and part_bytes tell where the part is in a slot.
 */
static int i2s_ameba_rx_fifo_dma_config(const struct device *dev, struct i2s_dma_stream *i2s_dma,
					struct dma_block_config *blks,
					const volatile uint32_t *fifo, uint32_t slot_first,
					uint32_t part_offset, uint32_t part_bytes)
{
	struct i2s_ameba_data *data = dev->data;
	uint32_t handshake_index = i2s_dma->dma_cfg.dma_slot;

	memset(&i2s_dma->dma_cfg, 0, sizeof(struct dma_config));
	memset(blks, 0, CONFIG_I2S_RX_BLOCK_COUNT * sizeof(*blks));
	i2s_dma->dma_cfg.head_block = &blks[0];

	i2s_dma->dma_cfg.dma_slot = handshake_index;
	i2s_dma->dma_cfg.dma_callback = i2s_ameba_dma_rx_cb;

	i2s_dma->dma_cfg.channel_direction = PERIPHERAL_TO_MEMORY;
	i2s_dma->dma_cfg.complete_callback_en = 1;
	i2s_dma->dma_cfg.error_callback_dis = 1;
	i2s_dma->dma_cfg.source_handshake = 0;
	i2s_dma->dma_cfg.dest_handshake = 1;
	i2s_dma->dma_cfg.channel_priority = 1;
	i2s_dma->dma_cfg.cyclic = 1;

	i2s_dma->dma_cfg.source_burst_length = 8;
	i2s_dma->dma_cfg.source_data_size = 4;

	i2s_dma->dma_cfg.block_count = CONFIG_I2S_RX_BLOCK_COUNT;
	for (uint32_t i = 0; i < CONFIG_I2S_RX_BLOCK_COUNT; i++) {
		struct dma_block_config *blk = &blks[i];

		blk->source_address = (uint32_t)fifo;
		blk->dest_address = (uint32_t)i2s_ameba_rx_slot(data, slot_first + i) + part_offset;
		blk->block_size = part_bytes;
		blk->source_addr_adj = DMA_ADDR_ADJ_NO_CHANGE;
		blk->dest_addr_adj = DMA_ADDR_ADJ_INCREMENT;
		blk->next_block = i + 1 < CONFIG_I2S_RX_BLOCK_COUNT ? &blks[i + 1] : NULL;
	}

	i2s_dma->dma_cfg.dest_data_size = 4;
	i2s_dma->dma_cfg.dest_burst_length = 8;
	i2s_dma->dma_cfg.user_data = (void *)dev;

	return dma_config(i2s_dma->dma_dev, i2s_dma->dma_channel, &i2s_dma->dma_cfg);
}

/* The DMA fills the slots of the ring in a cycle, starting with the slot of block slot_first */
static int i2s_ameba_rx_ring_dma_setup(const struct device *dev, uint32_t slot_first)
{
	struct i2s_ameba_data *data = dev->data;
	const struct i2s_ameba_cfg *cfg = dev->config;
	uint32_t length = data->rx.cfg.block_size;

	if (!i2s_ameba_two_fifos(data)) {
		return i2s_ameba_rx_fifo_dma_config(dev, &data->dma_rx, data->rx_blks,
						    &cfg->i2s->SP_RX_FIFO_0_RD_ADDR, slot_first, 0,
						    length);
	}

#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
	uint32_t fifo0_part_bytes = i2s_ameba_fifo0_part_size(data, length);
	uint32_t fifo1_part_bytes = length - fifo0_part_bytes;
	int ret = i2s_ameba_rx_fifo_dma_config(dev, &data->dma_rx, data->rx_blks,
					       &cfg->i2s->SP_RX_FIFO_0_RD_ADDR, slot_first, 0,
					       fifo0_part_bytes);

	if (ret < 0) {
		LOG_ERR("Config RX DMA failed!");
		return ret;
	}

	ret = i2s_ameba_rx_fifo_dma_config(dev, &data->dma_rx_ext, data->rx_ext_blks,
					   &cfg->i2s->SP_RX_FIFO_1_RD_ADDR, slot_first,
					   fifo0_part_bytes, fifo1_part_bytes);
	if (ret < 0) {
		LOG_ERR("Config RX DMA EXT failed!");
	}
	return ret;
#else
	return -ENOTSUP;
#endif
}

static int i2s_ameba_tx_stream_start(const struct device *dev)
{
	struct i2s_ameba_data *data = dev->data;
	const struct i2s_ameba_cfg *cfg = dev->config;

	if (data->tx_rd == data->tx_wr) {
		LOG_ERR("No buffer in input queue to start");
		return -EIO;
	}

	if (data->unsupported_8_24) {
		return -EIO;
	}

	/*
	 * The SPORT stops when the first FIFO runs empty, with two FIFOs the other one still holds
	 * frames of the last run, they would be sent before the new data. Clear the hardware FIFOs.
	 */
	if (i2s_ameba_two_fifos(data)) {
		for (int i = 0; i <= data->fifo_num; i++) {
			AUDIO_SP_TXSetFifo(cfg->index, i, 0);
			AUDIO_SP_TXSetFifo(cfg->index, i, 1);
		}
	}

	if (!data->tx_dma_ready && i2s_ameba_tx_ring_dma_setup(dev, data->tx_rd) < 0) {
		LOG_ERR("i2s tx dma config failed.");
		return -EIO;
	}
	data->tx_dma_ready = false;
	data->tx.dma_stopped = false;

	/* Both FIFOs are started with nothing in between */
	dma_start(data->dma_tx.dma_dev, data->dma_tx.dma_channel);
#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
	if (i2s_ameba_two_fifos(data)) {
		dma_start(data->dma_tx_ext.dma_dev, data->dma_tx_ext.dma_channel);
	}
#endif

	/* Enable Tx */
	AUDIO_SP_TXStart(cfg->index, ENABLE);

	return 0;
}

static int i2s_ameba_rx_stream_start(const struct device *dev)
{
	struct i2s_ameba_data *data = dev->data;
	const struct i2s_ameba_cfg *cfg = dev->config;
	const struct i2s_config *stream_cfg_rx = i2s_ameba_config_get(dev, I2S_DIR_RX);
	int sample_time = 0;

	if (!IS_SP_SEL_RX_FIFO(data->fifo_num)) {
		return -EINVAL;
	}

	for (int i = 0; i <= data->fifo_num; i++) {
		/* Clear hardware RX FIFO. */
		AUDIO_SP_RXSetFifo(cfg->index, i, 0);
		AUDIO_SP_RXSetFifo(cfg->index, i, 1);
	}

	if (data->unsupported_8_24) {
		return -EIO;
	}

	/* The DMA writes every slot, none is read before it is written */
	data->rx_rd = 0;
	sys_cache_data_invd_range(data->rx_ring, CONFIG_I2S_AMEBA_RX_RING_SIZE);
	if (i2s_ameba_rx_ring_dma_setup(dev, 0) < 0) {
		LOG_ERR("i2s rx dma config failed.");
		return -EIO;
	}

	data->rx.dma_stopped = false;

	/* Both FIFOs are started with nothing in between */
	dma_start(data->dma_rx.dma_dev, data->dma_rx.dma_channel);
#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
	if (i2s_ameba_two_fifos(data)) {
		dma_start(data->dma_rx_ext.dma_dev, data->dma_rx_ext.dma_channel);
	}
#endif

	if (((stream_cfg_rx->options & I2S_OPT_LOOPBACK) == I2S_OPT_LOOPBACK) &&
	    (data->tx.state == I2S_STATE_RUNNING)) {
		/* Critically wait LRCLK to ignore hw-first sample(0) in loopback mode.
		 * TX start first, then start rx. Wait for a tx sample LRCLK.
		 * If RX first then TX, refer to CONFIG_I2S_TEST_ALLOWED_DATA_OFFSET.
		 * Attention: Do not print any logs in this delay region.
		 */
		sample_time = 1000000 / stream_cfg_rx->frame_clk_freq;
		k_busy_wait(sample_time);
	}

	/* Enable Rx */
	AUDIO_SP_RXStart(cfg->index, ENABLE);
	return 0;
}

static int i2s_ameba_trigger(const struct device *dev, enum i2s_dir dir, enum i2s_trigger_cmd cmd)
{
	struct i2s_ameba_data *data = dev->data;
	const struct i2s_ameba_cfg *cfg = dev->config;
	struct i2s_ameba_stream *stream;
	unsigned int key;
	int ret = 0;

	if (dir == I2S_DIR_RX) {
		stream = &data->rx;
	} else if (dir == I2S_DIR_TX) {
		stream = &data->tx;
	} else {
		LOG_ERR("Unsupported I2S direction");
		return -ENOSYS;
	}

	key = irq_lock();
	switch (cmd) {
	case I2S_TRIGGER_START:
		if (stream->state != I2S_STATE_READY) {
			LOG_DBG("START trigger: invalid state %u", stream->state);
			ret = -EIO;
			break;
		}

		/* SPORT DMA handshake */
		AUDIO_SP_DmaCmd(cfg->index, ENABLE);

		if (dir == I2S_DIR_TX) {
			ret = i2s_ameba_tx_stream_start(dev);
		} else {
			ret = i2s_ameba_rx_stream_start(dev);
		}
		if (ret < 0) {
			LOG_DBG("START trigger failed %d", ret);
			ret = -EIO;
			break;
		}
		stream->state = I2S_STATE_RUNNING;
		stream->last_block = false;
		break;

	case I2S_TRIGGER_DROP:
		if (stream->state == I2S_STATE_NOT_READY) {
			LOG_DBG("DROP trigger: invalid state %d", stream->state);
			ret = -EIO;
			break;
		}

		/* DMA cannot abort mid-transfer; for RUNNING state fall through to
		 * STOPPING flow so DMA completes the current block naturally.
		 */
		if (stream->state == I2S_STATE_RUNNING) {
			/* Stop as the I2S_TRIGGER_STOP. */
			stream->state = I2S_STATE_STOPPING;
			stream->last_block = true;
		} else if (stream->state == I2S_STATE_STOPPING) {
			/* Do nothing. */
		} else {
			/* Stop and drop immediately. */
			stream->state = I2S_STATE_READY;
			if (dir == I2S_DIR_TX) {
				i2s_ameba_tx_stream_stop(dev, true);
			} else {
				i2s_ameba_rx_stream_stop(dev, true);
			}
		}

		while (stream->state == I2S_STATE_STOPPING) {
			/* Release IRQ lock so DMA callback can fire and update state. */
			irq_unlock(key);
			k_sleep(K_MSEC(1));
			key = irq_lock();
		}
		if (stream->state != I2S_STATE_READY) {
			return -EIO;
		}

		if (dir == I2S_DIR_TX) {
			i2s_ameba_tx_ring_reset(data);
		} else {
			i2s_ameba_rx_queue_purge(stream);
		}
		break;

	case I2S_TRIGGER_STOP:
		if (stream->state != I2S_STATE_RUNNING) {
			LOG_DBG("STOP trigger: invalid state %d", stream->state);
			ret = -EIO;
			break;
		}

		stream->state = I2S_STATE_STOPPING;
		stream->last_block = true;
		break;

	case I2S_TRIGGER_DRAIN:
		if (stream->state != I2S_STATE_RUNNING) {
			LOG_DBG("DRAIN/STOP trigger: invalid state %d", stream->state);
			ret = -EIO;
			break;
		}

		stream->state = I2S_STATE_STOPPING;
		break;

	case I2S_TRIGGER_PREPARE:
		if (stream->state != I2S_STATE_ERROR) {
			LOG_DBG("PREPARE trigger: invalid state %d", stream->state);
			ret = -EIO;
			break;
		}
		AUDIO_SP_Reset(cfg->index);
		stream->state = I2S_STATE_READY;

		if (dir == I2S_DIR_TX) {
			i2s_ameba_tx_stream_stop(dev, true);
		} else {
			i2s_ameba_rx_stream_stop(dev, true);
		}
		break;
	default:
		LOG_ERR("Unsupported trigger cmd");
		ret = -EINVAL;
		break;
	}

	irq_unlock(key);
	return ret;
}

static int i2s_ameba_read(const struct device *dev, void **mem_block, size_t *size)
{
	struct i2s_ameba_data *data = dev->data;
	struct i2s_ameba_stream *stream = &data->rx;

	void *buffer;
	int status;

	if (stream->state == I2S_STATE_NOT_READY) {
		LOG_ERR("invalid state %d", stream->state);
		return -EIO;
	}

	/* A failed stream has nothing more to wait for */
	status = k_msgq_get(&stream->out_queue, &buffer,
			    stream->state == I2S_STATE_ERROR ? K_NO_WAIT
							     : SYS_TIMEOUT_MS(stream->cfg.timeout));
	if (status != 0) {
		if (stream->state == I2S_STATE_ERROR) {
			return -EIO;

		} else {
			LOG_DBG("need retry");
			return -EAGAIN;
		}
	}

	if (buffer == NULL) {
		/* Pass the wake-up on to another reader, not into a stream that was prepared */
		unsigned int key = irq_lock();

		if (stream->state == I2S_STATE_ERROR) {
			(void)k_msgq_put(&stream->out_queue, &buffer, K_NO_WAIT);
		}
		irq_unlock(key);
		return -EIO;
	}

	*mem_block = buffer;
	*size = stream->cfg.block_size;
	return 0;
}

static int i2s_ameba_write(const struct device *dev, void *mem_block, size_t size)
{
	struct i2s_ameba_data *data = dev->data;
	struct i2s_ameba_stream *stream = &data->tx;
	uint8_t *slot;
	int ret;

	if (stream->state != I2S_STATE_READY && stream->state != I2S_STATE_RUNNING) {
		LOG_ERR("invalid state (%d)", stream->state);
		return -EIO;
	}

	if (size > stream->cfg.block_size) {
		LOG_ERR("size %u is larger than the block size", size);
		return -EINVAL;
	}

	ret = k_sem_take(&data->tx_free, SYS_TIMEOUT_MS(stream->cfg.timeout));
	if (ret) {
		LOG_DBG("k_sem_take returned code %d", ret);
		return stream->state == I2S_STATE_ERROR ? -EIO : ret;
	}

	/* Writers take the free slots in turn */
	k_mutex_lock(&data->tx_lock, K_FOREVER);
	slot = i2s_ameba_tx_slot(data, data->tx_wr);
	if (i2s_ameba_two_fifos(data)) {
		i2s_ameba_block_to_slot(data, slot, mem_block, size);
	} else {
		memcpy(slot, mem_block, size);
		memset(slot + size, 0, stream->cfg.block_size - size);
	}
	sys_cache_data_flush_range(slot, stream->cfg.block_size);
	data->tx_wr++;

	/*
	 * Describe the ring to the DMA before START, building the list takes longer than the
	 * time from an RX START to a TX START allows at high rates. The ring does not move until
	 * START.
	 */
	if (!data->tx_dma_ready) {
		unsigned int key = irq_lock();

		if (stream->state == I2S_STATE_READY && !data->tx_dma_ready) {
			data->tx_dma_ready = i2s_ameba_tx_ring_dma_setup(dev, data->tx_rd) == 0;
		}
		irq_unlock(key);
	}
	k_mutex_unlock(&data->tx_lock);

	k_mem_slab_free(stream->cfg.mem_slab, mem_block);

	return 0;
}

static DEVICE_API(i2s, i2s_ameba_driver_api) = {
	.configure = i2s_ameba_configure,
	.config_get = i2s_ameba_config_get,
	.read = i2s_ameba_read,
	.write = i2s_ameba_write,
	.trigger = i2s_ameba_trigger,
};

static int i2s_ameba_initialize(const struct device *dev)
{
	const struct i2s_ameba_cfg *cfg = dev->config;
	struct i2s_ameba_data *data = dev->data;
	int ret;

	/* Enable I2S clock propagation */
	ret = i2s_ameba_enable_clock(dev);
	if (ret < 0) {
		LOG_ERR("clock enabling failed: %d", ret);
		return -EIO;
	}

	/* Configure dt provided device signals when available */
	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret < 0) {
		LOG_ERR("I2S pinctrl setup failed (%d)", ret);
		return ret;
	}

#if !defined(CONFIG_SOC_SERIES_AMEBASMART)
	/* AmebaSmart picks its clock source per sample rate in i2s_ameba_configure(). */
	switch (cfg->clock_mode) {
	case PLL_CLOCK_45P1584M:
		RCC_PeriphClockSource_SPORT(cfg->i2s, CKSL_I2S_CPUPLL);
		PLL_I2S_CLK_DIV(cfg->index, ENABLE, 1U);
		break;

	case PLL_CLOCK_98P304M:
		RCC_PeriphClockSource_SPORT(cfg->i2s, CKSL_I2S_CPUPLL);
		PLL_I2S_CLK_DIV(cfg->index, ENABLE, 0U);
		break;

	case I2S_CLOCK_XTAL40M:
		RCC_PeriphClockSource_SPORT(cfg->i2s, CKSL_I2S_XTAL40M);
		break;

	default:
		LOG_ERR("invalid clock");
		return -EINVAL;
	}
#endif /* !CONFIG_SOC_SERIES_AMEBASMART */

	/* Initialize the buffer queues */
	k_msgq_init(&data->rx.out_queue, (char *)data->rx_out_msgs, sizeof(void *),
		    CONFIG_I2S_RX_BLOCK_COUNT);
	k_sem_init(&data->tx_free, CONFIG_I2S_TX_BLOCK_COUNT, CONFIG_I2S_TX_BLOCK_COUNT);
	k_mutex_init(&data->tx_lock);

	AUDIO_SP_Reset(cfg->index);
	return 0;
}

/* src_dev and dest_dev should be 'MEMORY' or 'PERIPHERAL'. */
#define I2S_DMA_CHANNEL_INIT(index, dir)                                                           \
	.dma_dev = DEVICE_DT_GET(DT_INST_DMAS_CTLR_BY_NAME(index, dir)),                           \
	.dma_channel = DT_INST_DMAS_CELL_BY_NAME(index, dir, channel),                             \
	.dma_cfg = AMEBA_DMA_CONFIG(index, dir, 1, NULL),

#define I2S_DMA_CHANNEL(index, dir)                                                                \
	.dma_##dir = {COND_CODE_1(DT_INST_DMAS_HAS_NAME(index, dir),                               \
				  (I2S_DMA_CHANNEL_INIT(index, dir)), (NULL))},

#if defined(CONFIG_I2S_CHANNEL_EXT) && CONFIG_I2S_CHANNEL_EXT
#define I2S_DATA_INIT(n)                                                                           \
	I2S_DMA_CHANNEL(n, rx)                                                                     \
	I2S_DMA_CHANNEL(n, tx) I2S_DMA_CHANNEL(n, rx_ext) I2S_DMA_CHANNEL(n, tx_ext)
#else
#define I2S_DATA_INIT(n) I2S_DMA_CHANNEL(n, rx) I2S_DMA_CHANNEL(n, tx)
#endif

#define I2S_AMEBA_INIT(n)                                                                          \
                                                                                                   \
	PINCTRL_DT_INST_DEFINE(n);                                                                 \
                                                                                                   \
	static const struct i2s_ameba_cfg i2s_ameba_config_##n = {                                 \
		.i2s = (AUDIO_SPORT_TypeDef *)DT_INST_REG_ADDR(n),                                 \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_CLOCKS_CELL(n, idx),               \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(n),                                         \
		.index = DT_INST_PROP(n, index),                                                   \
		.mclk_multiple = DT_INST_PROP(n, mclk_multiple),                                   \
		.mclk_fixed_max = DT_INST_PROP(n, mclk_fixed_max),                                 \
		.MultiIO = DT_INST_PROP(n, multiio),                                               \
		.chn_len = DT_INST_PROP(n, chn_len),                                               \
		.mono_stereo = DT_INST_PROP(n, mono_stereo),                                       \
		.clock_mode = DT_INST_PROP(n, clock_mode),                                         \
		.pll_tune = DT_INST_PROP(n, pll_tune),                                             \
		.irq = DT_INST_IRQN(n),                                                            \
                                                                                                   \
	};                                                                                         \
                                                                                                   \
	I2S_AMEBA_TX_RING(n)                                                                       \
	I2S_AMEBA_RX_RING(n)                                                                       \
	static struct i2s_ameba_data i2s_ameba_data_##n = {                                        \
		I2S_DATA_INIT(n).tx_ring = i2s_ameba_tx_ring_##n,                                  \
		.rx_ring = i2s_ameba_rx_ring_##n,                                                  \
	};                                                                                         \
	DEVICE_DT_INST_DEFINE(n, &i2s_ameba_initialize, NULL, &i2s_ameba_data_##n,                 \
			      &i2s_ameba_config_##n, POST_KERNEL, CONFIG_I2S_INIT_PRIORITY,        \
			      &i2s_ameba_driver_api);

DT_INST_FOREACH_STATUS_OKAY(I2S_AMEBA_INIT)
