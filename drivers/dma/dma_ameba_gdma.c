/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT realtek_ameba_gdma

/* Include <soc.h> before <ameba_soc.h> to avoid redefining unlikely() macro */
#include <soc.h>
#include <ameba_soc.h>

#include "dma_ameba_gdma.h"
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(dma_ameba_gdma, CONFIG_DMA_LOG_LEVEL);

#define DMA_AMEBA_RING_READ_TRIES 8

/* The interrupts of a channel, they are masked while the channel is being stopped */
#define DMA_AMEBA_ISR_TYPES (TransferType | BlockType | ErrType)

struct dma_ameba_channel {
	uint32_t block_size;
	uint32_t block_num;
	uint32_t block_id;
	uint32_t src_trans_width;
	uint32_t dst_trans_width;
	uint32_t src_addr;
	uint32_t dst_addr;
	uint32_t chnl_priority;
	GDMA_InitTypeDef gdma_struct;
	dma_callback_t callback;
	void *user_data;
	struct GDMA_CH_LLI *link_node;
	uint8_t chnl_direction;
	bool block_cb_en;
	bool cyclic;
	bool busy;
};

struct dma_ameba_data {
	struct dma_context dma_ctx;
	/* define Bitmap variable for channel request */
	ATOMIC_DEFINE(channels_atomic, DT_INST_PROP(0, dma_channels));
	struct dma_ameba_channel *channel_status;
	struct GDMA_CH_LLI *lli_pool;
};

struct dma_ameba_config {
	uint32_t base;
	uint8_t channel_num;
	uint8_t instance_id;
	void (*config_irq)(const struct device *dev);
	struct device *src_dev;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
};

static inline int dma_ameba_data_size_convert(uint32_t data_size)
{
	switch (data_size) {
	case 1:
		return TrWidthOneByte;
	case 2:
		return TrWidthTwoBytes;
	case 4:
		return TrWidthFourBytes;
	default:
		LOG_ERR("data_size must be 1, 2, or 4 (size = %d)", data_size);
		return -EINVAL;
	}
}

static inline int dma_ameba_burst_size_convert(uint32_t burst_size)
{
	switch (burst_size) {
	case 1:
		return MsizeOne;
	case 4:
		return MsizeFour;
	case 8:
		return MsizeEight;
	case 16:
		return MsizeSixteen;
	default:
		LOG_ERR("burst size must be 1, 4, 8, 16 (size = %d)", burst_size);
		return -EINVAL;
	}
}

/*
 * A transfer is a hardware linked list of one or more blocks, so one interrupt maps to exactly
 * one callback: error first, then transfer complete, then a block complete when it was
 * requested. The last block raises Block and Transfer together and is reported as complete.
 */
static void dma_ameba_isr_handler(const struct device *dev, uint32_t channel)
{
	const struct dma_ameba_config *config = (const struct dma_ameba_config *)dev->config;
	struct dma_ameba_data *data = (struct dma_ameba_data *)dev->data;
	struct dma_ameba_channel *ch = &data->channel_status[channel];
	uint32_t isr_type;
	int status;

	/* If multiple blocks perform reload transmission, the reload bit needs to be cleared
	 * when transmitting to the second block in reverse order.
	 */
	if ((ch->gdma_struct.GDMA_ReloadSrc || ch->gdma_struct.GDMA_ReloadDst) &&
	    ch->block_num == ch->block_id + 2) {
		GDMA_ChCleanAutoReload(config->instance_id, channel, CLEAN_RELOAD_SRC_DST);
	}

	/* Clear only what was read, a status raised in between stays pending for the next ISR. */
	isr_type = GDMA_GetINTStatus(config->instance_id, channel);
	GDMA_ClearINTPendingBit(config->instance_id, channel, isr_type);

	if (isr_type & BlockType) {
		LOG_DBG("dma block %d transfer complete.", ch->block_id);
		ch->block_id++;
	}

	if (isr_type & ErrType) {
		ch->busy = false;
		status = -EIO;
	} else if (isr_type & TransferType) {
		ch->busy = false;
		status = DMA_STATUS_COMPLETE;
	} else if ((isr_type & BlockType) && ch->block_cb_en) {
		status = DMA_STATUS_BLOCK;
	} else {
		return;
	}

	if (ch->callback) {
		ch->callback(dev, ch->user_data, channel, status);
	}
}

/* 1. Extract parameter validation */
static int dma_ameba_validate_config(const struct dma_ameba_config *config, uint32_t channel,
				     struct dma_config *config_dma)
{
	struct dma_block_config *blk;

	if (!config_dma) {
		LOG_ERR("invalid dma config parameters");
		return -EINVAL;
	}

	if (channel >= config->channel_num) {
		LOG_ERR("channel id must be < (%d)", config->channel_num);
		return -EINVAL;
	}

	if (config_dma->head_block == NULL || config_dma->block_count == 0) {
		LOG_ERR("head_block and block_count must be set");
		return -EINVAL;
	}

	if (config_dma->block_count > CONFIG_DMA_AMEBA_LLI_POOL_SIZE) {
		LOG_ERR("block_count %d exceeds DMA_AMEBA_LLI_POOL_SIZE %d",
			config_dma->block_count, CONFIG_DMA_AMEBA_LLI_POOL_SIZE);
		return -EINVAL;
	}

	/* The list is walked block_count times when it is built, it must be long enough. */
	blk = config_dma->head_block;
	for (uint32_t i = 1; i < config_dma->block_count; i++) {
		blk = blk->next_block;
		if (blk == NULL) {
			LOG_ERR("block_count %d is larger than the next_block chain",
				config_dma->block_count);
			return -EINVAL;
		}
	}

	if ((config_dma->head_block->source_reload_en || config_dma->head_block->dest_reload_en) &&
	    (config_dma->block_count < 2 || config_dma->cyclic)) {
		LOG_ERR("reload needs at least two blocks and cannot be cyclic");
		return -EINVAL;
	}

	if (config_dma->channel_direction > PERIPHERAL_TO_MEMORY) {
		LOG_ERR("channel_direction (%d) is not supported", config_dma->channel_direction);
		return -ENOTSUP;
	}

	if (config_dma->head_block->source_gather_en && config_dma->head_block->dest_scatter_en) {
		LOG_ERR("Cannot enable source gather and dest scatter at the same time");
		return -EPERM;
	}

	if (config_dma->head_block->fifo_mode_control) {
		LOG_ERR("fifo_mode_control settings is not supported");
		return -ENOTSUP;
	}

	if (config_dma->channel_priority >= config->channel_num) {
		LOG_ERR("channel_priority must be < (%d)", config->channel_num);
		return -EINVAL;
	}

	if (config_dma->head_block->source_addr_adj == DMA_ADDR_ADJ_DECREMENT ||
	    config_dma->head_block->dest_addr_adj == DMA_ADDR_ADJ_DECREMENT) {
		LOG_ERR("dma does not support addr decrement mode");
		return -ENOTSUP;
	}

	return 0;
}

/* 2. Extract basic channel configurations (direction, width, burst) */
static int dma_ameba_config_basic(struct dma_ameba_data *data, uint32_t channel,
				  struct dma_config *config_dma)
{
	int ret;

	/* Configure direction and handshake interface */
	if (config_dma->channel_direction == MEMORY_TO_PERIPHERAL) {
		if (config_dma->head_block->flow_control_mode) {
			data->channel_status[channel].gdma_struct.GDMA_DIR = TTFCMemToPeri_PerCtrl;
		}
		if (!config_dma->dest_handshake) {
			data->channel_status[channel].gdma_struct.GDMA_DstHandshakeInterface =
				config_dma->dma_slot;
		} else {
			LOG_ERR("dma does not support software handshake");
			return -ENOTSUP;
		}
	} else if (config_dma->channel_direction == PERIPHERAL_TO_MEMORY) {
		if (config_dma->head_block->flow_control_mode) {
			data->channel_status[channel].gdma_struct.GDMA_DIR = TTFCPeriToMem_PerCtrl;
		}
		if (!config_dma->source_handshake) {
			data->channel_status[channel].gdma_struct.GDMA_SrcHandshakeInterface =
				config_dma->dma_slot;
		} else {
			LOG_ERR("dma does not support software handshake");
			return -ENOTSUP;
		}
	} else {
		/* Do nothing */
	}

	/* Configure width and burst size */
	ret = dma_ameba_data_size_convert(config_dma->source_data_size);
	if (ret != -EINVAL) {
		data->channel_status[channel].gdma_struct.GDMA_SrcDataWidth = ret;
	} else {
		return ret;
	}

	ret = dma_ameba_data_size_convert(config_dma->dest_data_size);
	if (ret != -EINVAL) {
		data->channel_status[channel].gdma_struct.GDMA_DstDataWidth = ret;
	} else {
		return ret;
	}

	ret = dma_ameba_burst_size_convert(config_dma->source_burst_length);
	if (ret != -EINVAL) {
		data->channel_status[channel].gdma_struct.GDMA_SrcMsize = ret;
	} else {
		return ret;
	}

	ret = dma_ameba_burst_size_convert(config_dma->dest_burst_length);
	if (ret != -EINVAL) {
		data->channel_status[channel].gdma_struct.GDMA_DstMsize = ret;
	} else {
		return ret;
	}

	return 0;
}

/*
 * Describe the blocks as a hardware linked list, one item per block. The last item ends the
 * list, or points back to the first one for a cyclic transfer.
 */
static void dma_ameba_config_lli(struct dma_ameba_data *data, uint32_t channel,
				 struct dma_config *config_dma)
{
	struct dma_ameba_channel *ch = &data->channel_status[channel];
	struct GDMA_CH_LLI *lli = &data->lli_pool[channel * CONFIG_DMA_AMEBA_LLI_POOL_SIZE];
	struct dma_block_config *blk = config_dma->head_block;
	uint32_t last = config_dma->block_count - 1;

	for (uint32_t i = 0; i <= last; i++) {
		/* The chain is as long as block_count, dma_ameba_validate_config() checked it. */
		__ASSERT_NO_MSG(blk != NULL);

		lli[i].LliEle.Sarx = blk->source_address;
		lli[i].LliEle.Darx = blk->dest_address;
		lli[i].BlockSize = blk->block_size >> ch->gdma_struct.GDMA_SrcDataWidth;

		if (i < last) {
			lli[i].pNextLli = &lli[i + 1];
		} else {
			lli[i].pNextLli = config_dma->cyclic ? &lli[0] : NULL;
		}

		blk = blk->next_block;
	}

	ch->link_node = lli;
}

static int dma_ameba_configure(const struct device *dev, uint32_t channel,
			       struct dma_config *config_dma)
{
	const struct dma_ameba_config *config = (const struct dma_ameba_config *)dev->config;
	struct dma_ameba_data *data = (struct dma_ameba_data *)dev->data;
	int ret;

	/* 1. Check parameters */
	ret = dma_ameba_validate_config(config, channel, config_dma);
	if (ret != 0) {
		return ret;
	}

	/* 2. Init GDMA struct and generic properties */
	GDMA_StructInit(&data->channel_status[channel].gdma_struct);
	data->channel_status[channel].gdma_struct.GDMA_Index = config->instance_id;
	data->channel_status[channel].gdma_struct.GDMA_ChNum = channel;
	data->channel_status[channel].gdma_struct.GDMA_DIR = config_dma->channel_direction;
	data->channel_status[channel].gdma_struct.GDMA_SrcAddr =
		config_dma->head_block->source_address;
	data->channel_status[channel].gdma_struct.GDMA_DstAddr =
		config_dma->head_block->dest_address;
	data->channel_status[channel].gdma_struct.GDMA_SrcInc =
		config_dma->head_block->source_addr_adj;
	data->channel_status[channel].gdma_struct.GDMA_DstInc =
		config_dma->head_block->dest_addr_adj;

	/* 3. Configure channel basic settings */
	ret = dma_ameba_config_basic(data, channel, config_dma);
	if (ret != 0) {
		return ret;
	}

	data->channel_status[channel].gdma_struct.GDMA_BlockSize =
		config_dma->head_block->block_size >>
		data->channel_status[channel].gdma_struct.GDMA_SrcDataWidth;

	/* 4. Multi-block transfer mode, a single block needs no list unless it repeats */
	data->channel_status[channel].link_node = NULL;
	if (config_dma->block_count > 1 || config_dma->cyclic) {
		GDMA_InitTypeDef *gdma = &data->channel_status[channel].gdma_struct;

		gdma->GDMA_ReloadSrc = config_dma->head_block->source_reload_en;
		gdma->GDMA_ReloadDst = config_dma->head_block->dest_reload_en;
		gdma->GDMA_LlpSrcEn = !gdma->GDMA_ReloadSrc &&
				      config_dma->channel_direction != PERIPHERAL_TO_MEMORY;
		gdma->GDMA_LlpDstEn = !gdma->GDMA_ReloadDst &&
				      config_dma->channel_direction != MEMORY_TO_PERIPHERAL;

		if (gdma->GDMA_LlpSrcEn || gdma->GDMA_LlpDstEn) {
			dma_ameba_config_lli(data, channel, config_dma);
		}
	}

	/* 5. Initialization and channel status recording */
	data->channel_status[channel].gdma_struct.GDMA_IsrType = DMA_AMEBA_ISR_TYPES;
	GDMA_Init(config->instance_id, channel, &data->channel_status[channel].gdma_struct);
	GDMA_SetChnlPriority(config->instance_id, channel, config_dma->channel_priority);

	/* 6. Scatter and gather mode */
#ifdef CONFIG_DMA_AMEBA_SCATTER_GATHER
	if (config_dma->head_block->source_gather_en &&
	    config_dma->head_block->source_gather_count) {
		GDMA_SourceGather(config->instance_id, channel,
				  config_dma->head_block->source_gather_count,
				  config_dma->head_block->source_gather_interval);
	} else if (config_dma->head_block->dest_scatter_en &&
		   config_dma->head_block->dest_scatter_count) {
		GDMA_DestinationScatter(config->instance_id, channel,
					config_dma->head_block->dest_scatter_count,
					config_dma->head_block->dest_scatter_interval);
	}
	/* else: normal DMA mode without scatter/gather - do nothing */
#endif

	if (data->channel_status[channel].link_node != NULL) {
		GDMA_SetLLP(config->instance_id, channel, config_dma->block_count,
			    data->channel_status[channel].link_node, config_dma->cyclic);
	}

	data->channel_status[channel].block_num = config_dma->block_count;
	data->channel_status[channel].block_size = config_dma->head_block->block_size;
	data->channel_status[channel].chnl_direction = config_dma->channel_direction;
	data->channel_status[channel].chnl_priority = config_dma->channel_priority;
	data->channel_status[channel].src_trans_width =
		data->channel_status[channel].gdma_struct.GDMA_SrcDataWidth;
	data->channel_status[channel].dst_trans_width =
		data->channel_status[channel].gdma_struct.GDMA_DstDataWidth;
	data->channel_status[channel].dst_addr = config_dma->head_block->dest_address;
	data->channel_status[channel].src_addr = config_dma->head_block->source_address;
	data->channel_status[channel].callback = config_dma->dma_callback;
	data->channel_status[channel].user_data = config_dma->user_data;
	data->channel_status[channel].block_id = 0;
	data->channel_status[channel].block_cb_en = config_dma->complete_callback_en;
	data->channel_status[channel].cyclic = config_dma->cyclic;

	return 0;
}

static int dma_ameba_start(const struct device *dev, uint32_t channel)
{
	const struct dma_ameba_config *config = (const struct dma_ameba_config *)dev->config;
	struct dma_ameba_data *data = (struct dma_ameba_data *)dev->data;

	if (channel >= config->channel_num) {
		LOG_ERR("channel id must be < (%d)", config->channel_num);
		return -EINVAL;
	}
	/* channel enable */
	GDMA_Cmd(config->instance_id, channel, ENABLE);

	data->channel_status[channel].busy = true;

	return 0;
}

static int dma_ameba_stop(const struct device *dev, uint32_t channel)
{
	const struct dma_ameba_config *config = (const struct dma_ameba_config *)dev->config;
	struct dma_ameba_data *data = (struct dma_ameba_data *)dev->data;
	int ret;

	if (channel >= config->channel_num) {
		LOG_ERR("channel id must be < (%d)", config->channel_num);
		return -EINVAL;
	}

	/* No callback may run while the channel is being stopped. */
	GDMA_INTConfig(config->instance_id, channel, DMA_AMEBA_ISR_TYPES, DISABLE);

	/*
	 * A running channel does not stop at once. Abort suspends it and disables it as soon as
	 * it is inactive, a channel that is not enabled is returned at once. Data a peripheral
	 * did not take yet is lost.
	 *
	 * The INACTIVE bit is not reliable on Amebasmart, it can be raised and dropped again, or
	 * never be raised for a channel that is not enabled. Abort would wait for it in vain, so
	 * the channel is disabled at once there.
	 */
#if defined(CONFIG_SOC_SERIES_AMEBASMART)
	GDMA_Cmd(config->instance_id, channel, DISABLE);
	ret = 0;
#else
	ret = GDMA_Abort(config->instance_id, channel) ? 0 : -ETIMEDOUT;
#endif /* CONFIG_SOC_SERIES_AMEBASMART */

	/* An interrupt raised right before the stop must not reach the next transfer. */
	GDMA_ClearINT(config->instance_id, channel);

	if (ret == 0) {
		data->channel_status[channel].busy = false;
	}

	GDMA_INTConfig(config->instance_id, channel, DMA_AMEBA_ISR_TYPES, ENABLE);

	if (ret != 0) {
		LOG_ERR("channel %d did not become inactive", channel);
	}

	return ret;
}

/*
 * Position of a ring = what was written out to the other side, in M2M and M2P alike.
 *
 * The blocks are the items of the list. They may follow each other, or not: the I2S with more
 * than 4 channels sends a slot as the part of FIFO0 and then the part of FIFO1, each FIFO has a
 * list over its parts and the part of the other FIFO is in between.
 *
 *         slot 0                      slot 1
 *   +-------------+-------------+-------------+-------------+
 *   | FIFO0 part  | FIFO1 part  | FIFO0 part  | FIFO1 part  |   one slot = one block of i2s
 *   +-------------+-------------+-------------+-------------+
 *                 |<- block 0 ->|             |<- block 1 ->|   the list of FIFO1
 *                               ^
 *                               curr_sar at the end of block 0 is in no block, it is in the gap
 *
 * curr_sar tells the block, the count (CTLx_H) tells how far in it.
 *
 *            block N                    block N+1
 *   |--------------------------|--------------------------|
 *   |<------ count ----->|                      count: written out, from the start of block N
 *   |<----------- curr_sar ---------->|         curr_sar: read from the source
 *                        |<-- FIFO -->|         the channel FIFO makes curr_sar run ahead
 *
 * - curr_sar in no block is the end of the block before it, take the block with the largest
 *   start that is not above it. Taking the first block reported the last one and a ring of
 *   blocks that are not adjacent never looked empty. If the blocks follow each other the end
 *   of the last block is the start of the first one, curr_sar is in it and this does not apply.
 * - curr_sar may already be in block N+1 while the count belongs to block N. If curr_sar is not
 *   further into its block than the count, take the block before: released later, never earlier.
 * - curr_sar shows the list item itself for a moment while the next item is fetched, read again.
 */
static void dma_ameba_ring_position(struct dma_ameba_data *data, uint8_t instance, uint32_t channel,
				    struct dma_status *status)
{
	struct dma_ameba_channel *ch = &data->channel_status[channel];
	struct GDMA_CH_LLI *lli = ch->link_node;
	uint32_t first = (uint32_t)lli;
	uint32_t last = first + ch->block_num * sizeof(struct GDMA_CH_LLI);
	bool rx = ch->chnl_direction == PERIPHERAL_TO_MEMORY;
	uint32_t addr = 0, done = 0;
	uint32_t blk = 0, off = 0, begin, len;
	int near = -1;
	bool found = false;

	for (int i = 0; i < DMA_AMEBA_RING_READ_TRIES; i++) {
		addr = rx ? GDMA_GetDstAddr(instance, channel) : GDMA_GetSrcAddr(instance, channel);
		done = GDMA_GetBlkSize(instance, channel);
		if (addr < first || addr >= last) {
			break;
		}
	}

	if (rx) {
		status->write_position = addr;
		return;
	}

	for (uint32_t i = 0; i < ch->block_num; i++) {
		begin = lli[i].LliEle.Sarx;
		len = lli[i].BlockSize << ch->src_trans_width;

		if (addr - begin < len) {
			blk = i;
			off = addr - begin;
			found = true;
			break;
		}
		if (addr >= begin && (near < 0 || begin > lli[near].LliEle.Sarx)) {
			near = i;
		}
	}

	if (!found && near >= 0) {
		blk = near;
		off = lli[near].BlockSize << ch->src_trans_width;
	}

	if (off <= done) {
		blk = (blk + ch->block_num - 1) % ch->block_num;
	}

	status->read_position = lli[blk].LliEle.Sarx + done;
}

static int dma_ameba_get_status(const struct device *dev, uint32_t channel,
				struct dma_status *status)
{
	const struct dma_ameba_config *config = (const struct dma_ameba_config *)dev->config;
	struct dma_ameba_data *data = (struct dma_ameba_data *)dev->data;

	if (channel >= config->channel_num) {
		LOG_ERR("channel id must be < (%d)", config->channel_num);
		return -EINVAL;
	}

	if (!status) {
		LOG_ERR("status is NULL");
		return -EINVAL;
	}

	status->busy = data->channel_status[channel].busy;
	status->dir = data->channel_status[channel].chnl_direction;

	if (data->channel_status[channel].cyclic) {
		dma_ameba_ring_position(data, config->instance_id, channel, status);
		return 0;
	}

	/* In the actual test, only the total amount of data can be read
	 * if it is greater than 2048 Bytes.
	 */
	status->pending_length = data->channel_status[channel].block_size -
				 GDMA_GetBlkSize(config->instance_id, channel);

	return 0;
}

static int dma_ameba_reload(const struct device *dev, uint32_t channel, uint32_t src, uint32_t dst,
			    size_t size)
{
	const struct dma_ameba_config *config = (const struct dma_ameba_config *)dev->config;
	struct dma_ameba_data *data = (struct dma_ameba_data *)dev->data;

	if (channel >= config->channel_num) {
		LOG_ERR("channel id must be < (%d)", config->channel_num);
		return -EINVAL;
	}
	/* update current channel's parameters. */
	data->channel_status[channel].src_addr = src;
	data->channel_status[channel].dst_addr = dst;
	data->channel_status[channel].block_size = size;

	GDMA_Cmd(config->instance_id, channel, DISABLE);
	GDMA_SetSrcAddr(config->instance_id, channel, src);
	GDMA_SetDstAddr(config->instance_id, channel, dst);
	/* The size required by the gdma hardware must be aligned
	 * with the source transmission width.
	 */
	size = size >> data->channel_status[channel].src_trans_width;
	GDMA_SetBlkSize(config->instance_id, channel, (uint32_t)size);

	return 0;
}

static int dma_ameba_suspend(const struct device *dev, uint32_t channel)
{
	const struct dma_ameba_config *config = (const struct dma_ameba_config *)dev->config;
	struct dma_ameba_data *data = (struct dma_ameba_data *)dev->data;

	if (channel >= config->channel_num) {
		LOG_ERR("channel id must be < (%d)", config->channel_num);
		return -EINVAL;
	}

	if (data->channel_status[channel].busy == false) {
		LOG_ERR("suspend channel not busy");
		return -EINVAL;
	}

	GDMA_Suspend(config->instance_id, channel);

	data->channel_status[channel].busy = false;

	return 0;
}

static int dma_ameba_resume(const struct device *dev, uint32_t channel)
{
	const struct dma_ameba_config *config = (const struct dma_ameba_config *)dev->config;
	struct dma_ameba_data *data = (struct dma_ameba_data *)dev->data;

	if (channel >= config->channel_num) {
		LOG_ERR("channel id must be < (%d)", config->channel_num);
		return -EINVAL;
	}

	if (data->channel_status[channel].busy == true) {
		LOG_ERR("resume channel is busy");
		return -EINVAL;
	}

	GDMA_Resume(config->instance_id, channel);

	data->channel_status[channel].busy = true;

	return 0;
}

static bool dma_ameba_chan_filter(const struct device *dev, int channel, void *filter_param)
{
	uint32_t requested_channel;

	if (!filter_param) {
		return true;
	}

	requested_channel = *(uint32_t *)filter_param;

	if (channel == requested_channel) {
		return true;
	}

	return false;
}

static int dma_ameba_init(const struct device *dev)
{
	const struct dma_ameba_config *config = (const struct dma_ameba_config *)dev->config;
	struct dma_ameba_data *data = (struct dma_ameba_data *)dev->data;
	int ret;

	if (!device_is_ready(config->clock_dev)) {
		LOG_ERR("clock control device not ready");
		return -ENODEV;
	}

	ret = clock_control_on(config->clock_dev, config->clock_subsys);
	if (ret < 0 && ret != -EALREADY) {
		LOG_ERR("Could not initialize clock (%d)", ret);
		return ret;
	}

	data->dma_ctx.dma_channels = config->channel_num;
	data->dma_ctx.magic = DMA_MAGIC;
	data->dma_ctx.atomic = data->channels_atomic;

	config->config_irq(dev);

	return 0;
}

static DEVICE_API(dma, dma_ameba_api) = {
	.config = dma_ameba_configure,
	.start = dma_ameba_start,
	.stop = dma_ameba_stop,
	.suspend = dma_ameba_suspend,
	.resume = dma_ameba_resume,
	.get_status = dma_ameba_get_status,
	.reload = dma_ameba_reload,
	.chan_filter = dma_ameba_chan_filter,
};

/*
 * Macro to CONNECT and enable each irq (order is given by the 'listify')
 * chan: channel of the DMA instance (assuming one irq per channel)
 * dma : dma instance (one GDMA instance on ameba)
 */
#define DMA_AMEBA_IRQ_CONNECT_CHANNEL(chan, dma)                                                   \
	do {                                                                                       \
		IRQ_CONNECT(DT_INST_IRQ_BY_IDX(dma, chan, irq),                                    \
			    DT_INST_IRQ_BY_IDX(dma, chan, priority), dma_ameba_irq_##dma##_##chan, \
			    DEVICE_DT_INST_GET(dma), 0);                                           \
		irq_enable(DT_INST_IRQ_BY_IDX(dma, chan, irq));                                    \
	} while (0)

/*
 * Macro to configure the irq for each dma instance (n)
 * Loop to CONNECT and enable each irq for each channel
 * Expecting as many irq as property <dma_channels>
 */
#define DMA_AMEBA_IRQ_CONNECT(n)                                                                   \
	static void dma_ameba_config_irq_##n(const struct device *dev)                             \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		LISTIFY(DT_INST_PROP(n, dma_channels),                                             \
				DMA_AMEBA_IRQ_CONNECT_CHANNEL,                                     \
				(;),                                                               \
				n);         \
	}

/*
 * Macro to instantiate the irq handler (order is given by the 'listify')
 * chan: channel of the DMA instance (assuming one irq per channel)
 * dma : dma instance (one GDMA instance on ameba)
 */
#define DMA_AMEBA_DEFINE_IRQ_HANDLER(chan, dma)                                                    \
	static void dma_ameba_irq_##dma##_##chan(const struct device *dev)                         \
	{                                                                                          \
		dma_ameba_isr_handler(dev, chan);                                                  \
	}

#define DMA_AMEBA_INIT(n)                                                                          \
	BUILD_ASSERT(DT_INST_PROP(n, dma_channels) == DT_NUM_IRQS(DT_DRV_INST(n)),                 \
		     "Nb of Channels and IRQ mismatch");                                           \
                                                                                                   \
	LISTIFY(DT_INST_PROP(n, dma_channels),                                                     \
			DMA_AMEBA_DEFINE_IRQ_HANDLER,                                              \
			(;),                                                                       \
			n);                  \
                                                                                                   \
	DMA_AMEBA_IRQ_CONNECT(n);                                                                  \
                                                                                                   \
	static const struct dma_ameba_config dma_config_##n = {                                    \
		.instance_id = n,                                                                  \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.channel_num = DT_INST_PROP(n, dma_channels),                                      \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (void *)DT_INST_CLOCKS_CELL(n, idx),                               \
		.config_irq = dma_ameba_config_irq_##n,                                            \
	};                                                                                         \
	static struct dma_ameba_channel dma_ameba_##n##_channels[DT_INST_PROP(n, dma_channels)];   \
	static struct GDMA_CH_LLI                                                                  \
		lli_pool_##n[DT_INST_PROP(n, dma_channels) * CONFIG_DMA_AMEBA_LLI_POOL_SIZE]       \
		__aligned(DT_INST_PROP(n, dma_buf_addr_alignment)) __nocache;                      \
	static struct dma_ameba_data dma_data_##n = {                                              \
		.channel_status = dma_ameba_##n##_channels,                                        \
		.lli_pool = lli_pool_##n,                                                          \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, &dma_ameba_init, NULL, &dma_data_##n, &dma_config_##n,            \
			      PRE_KERNEL_1, CONFIG_DMA_INIT_PRIORITY, &dma_ameba_api);

DT_INST_FOREACH_STATUS_OKAY(DMA_AMEBA_INIT);
