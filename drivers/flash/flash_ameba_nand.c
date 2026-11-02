/*
 * Copyright (c) 2026 Realtek Semiconductor Corp.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT realtek_ameba_spic_nand

/* Include <soc.h> before <ameba_soc.h> to avoid redefining unlikely() macro */
#include <soc.h>
#include <ameba_soc.h>

#include <errno.h>

#include <zephyr/drivers/flash.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(flash_ameba_nand, CONFIG_FLASH_LOG_LEVEL);

/* ROM NAND_* return value: NAND status register, 0xFF on timeout */
#define NAND_ROM_TIMEOUT 0xFFU
#define NAND_ECC_MASK    0x30U

/* Bad block marker: first two spare bytes of the first page of a block */
#define NAND_BBM_LEN  2U
#define NAND_BBM_GOOD 0xFFU
#define NAND_BBM_BAD  0x00U

struct flash_ameba_nand_config {
	struct flash_parameters parameters;
#ifdef CONFIG_FLASH_PAGE_LAYOUT
	struct flash_pages_layout layout;
#endif
	uint32_t size;
	uint32_t block_size;
	uint8_t page_shift;
	uint8_t block_shift;
};

struct flash_ameba_nand_data {
	struct k_mutex lock;
};

static bool flash_ameba_nand_valid_range(const struct device *dev, off_t addr, size_t size)
{
	const struct flash_ameba_nand_config *config = dev->config;

	return (addr >= 0) && ((size_t)addr <= config->size) &&
	       (size <= config->size - (size_t)addr);
}

static int flash_ameba_nand_lock(const struct device *dev)
{
	struct flash_ameba_nand_data *data = dev->data;

	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	k_mutex_lock(&data->lock, K_FOREVER);

	return 0;
}

static void flash_ameba_nand_unlock(const struct device *dev)
{
	struct flash_ameba_nand_data *data = dev->data;

	k_mutex_unlock(&data->lock);
}

static int flash_ameba_nand_check_read(uint32_t page, uint8_t status)
{
	if (status == NAND_ROM_TIMEOUT) {
		LOG_ERR("Page 0x%06x read timeout", page);
		return -ETIMEDOUT;
	}

	switch (status & NAND_ECC_MASK) {
	case NAND_STATUS_ECC_NO_BITFLIPS:
		return 0;
	case NAND_STATUS_ECC_UNCOR_ERROR:
		LOG_WRN("Page 0x%06x ECC uncorrectable", page);
		return -EBADMSG;
	case NAND_STATUS_ECC_HAS_BITFLIPS:
		LOG_DBG("Page 0x%06x bitflips corrected", page);
		return 0;
	default:
		/* GigaDevice: corrected at the ECC limit; other vendors: undefined */
		if (flash_init_para.FLASH_Id == FLASH_ID_GD) {
			LOG_WRN("Page 0x%06x bitflips corrected at ECC limit", page);
			return 0;
		}
		LOG_WRN("Page 0x%06x unknown ECC status 0x%02x", page, status);
		return -EBADMSG;
	}
}

static int flash_ameba_nand_page_read(uint32_t page, uint32_t column, uint8_t *buf, size_t len)
{
	uint8_t status = NAND_Page_Read(page, column, len, buf);

	return flash_ameba_nand_check_read(page, status);
}

static int flash_ameba_nand_read_bbm(const struct device *dev, off_t addr, bool *bad)
{
	const struct flash_ameba_nand_config *config = dev->config;
	uint32_t page = (uint32_t)addr >> config->page_shift;
	uint8_t bbm[NAND_BBM_LEN];
	uint8_t status;

	/* Only a timeout fails; the ECC result is ignored */
	status = NAND_Page_Read(page, config->parameters.write_block_size, sizeof(bbm), bbm);
	if (status == NAND_ROM_TIMEOUT) {
		LOG_ERR("Page 0x%06x read timeout", page);
		return -ETIMEDOUT;
	}

	*bad = (bbm[0] != NAND_BBM_GOOD) || (bbm[1] != NAND_BBM_GOOD);

	return 0;
}

static int flash_ameba_nand_read(const struct device *dev, off_t addr, void *dest, size_t size)
{
	const struct flash_ameba_nand_config *config = dev->config;
	const uint32_t page_size = config->parameters.write_block_size;
	uint8_t *dst = dest;
	int ret;

	if (size == 0U) {
		return 0;
	}

	if (!flash_ameba_nand_valid_range(dev, addr, size)) {
		return -EINVAL;
	}

	ret = flash_ameba_nand_lock(dev);
	if (ret != 0) {
		return ret;
	}

	while (size > 0U) {
		uint32_t page = (uint32_t)addr >> config->page_shift;
		uint32_t column = (uint32_t)addr & (page_size - 1U);
		size_t chunk = MIN(size, page_size - column);

		ret = flash_ameba_nand_page_read(page, column, dst, chunk);
		if (ret != 0) {
			break;
		}

		dst += chunk;
		addr += chunk;
		size -= chunk;
	}

	flash_ameba_nand_unlock(dev);

	return ret;
}

static int flash_ameba_nand_write(const struct device *dev, off_t addr, const void *src,
				  size_t size)
{
	const struct flash_ameba_nand_config *config = dev->config;
	const uint32_t page_size = config->parameters.write_block_size;
	const uint8_t *data = src;
	int ret;

	if (size == 0U) {
		return 0;
	}

	if (!flash_ameba_nand_valid_range(dev, addr, size)) {
		return -EINVAL;
	}

	if (((addr & (page_size - 1U)) != 0) || ((size & (page_size - 1U)) != 0U)) {
		return -EINVAL;
	}

	ret = flash_ameba_nand_lock(dev);
	if (ret != 0) {
		return ret;
	}

	while (size > 0U) {
		uint32_t page = (uint32_t)addr >> config->page_shift;
		uint8_t status = NAND_Page_Write(page, 0, page_size, (uint8_t *)data);

		if (status != 0U) {
			LOG_ERR("Page 0x%06x program failed (status 0x%02x)", page, status);
			ret = (status == NAND_ROM_TIMEOUT) ? -ETIMEDOUT : -EIO;
			break;
		}

		data += page_size;
		addr += page_size;
		size -= page_size;
	}

	flash_ameba_nand_unlock(dev);

	return ret;
}

static int flash_ameba_nand_erase(const struct device *dev, off_t addr, size_t size)
{
	const struct flash_ameba_nand_config *config = dev->config;
	bool bad;
	int ret;

	if (size == 0U) {
		return 0;
	}

	if (!flash_ameba_nand_valid_range(dev, addr, size)) {
		return -EINVAL;
	}

	if (((addr & (config->block_size - 1U)) != 0) ||
	    ((size & (config->block_size - 1U)) != 0U)) {
		return -EINVAL;
	}

	ret = flash_ameba_nand_lock(dev);
	if (ret != 0) {
		return ret;
	}

	while (size > 0U) {
		uint32_t page = (uint32_t)addr >> config->page_shift;
		uint8_t status;

		ret = flash_ameba_nand_read_bbm(dev, addr, &bad);
		if (ret != 0) {
			break;
		}
		if (bad) {
			LOG_WRN("Block 0x%04x (0x%08lx) is bad, erase stopped",
				(uint32_t)addr >> config->block_shift, (long)addr);
			ret = -EIO;
			break;
		}

		status = NAND_Erase(page);
		if (status != 0U) {
			LOG_ERR("Block at 0x%08lx erase failed (status 0x%02x)", (long)addr,
				status);
			ret = (status == NAND_ROM_TIMEOUT) ? -ETIMEDOUT : -EIO;
			break;
		}

		addr += config->block_size;
		size -= config->block_size;
	}

	flash_ameba_nand_unlock(dev);

	return ret;
}

static const struct flash_parameters *flash_ameba_nand_get_parameters(const struct device *dev)
{
	const struct flash_ameba_nand_config *config = dev->config;

	return &config->parameters;
}

static int flash_ameba_nand_get_size(const struct device *dev, uint64_t *size)
{
	const struct flash_ameba_nand_config *config = dev->config;

	*size = config->size;

	return 0;
}

#ifdef CONFIG_FLASH_PAGE_LAYOUT
static void flash_ameba_nand_page_layout(const struct device *dev,
					 const struct flash_pages_layout **layout,
					 size_t *layout_size)
{
	const struct flash_ameba_nand_config *config = dev->config;

	*layout = &config->layout;
	*layout_size = 1;
}
#endif /* CONFIG_FLASH_PAGE_LAYOUT */

#ifdef CONFIG_FLASH_EX_OP_ENABLED
static int flash_ameba_nand_check_block(const struct device *dev, off_t addr)
{
	const struct flash_ameba_nand_config *config = dev->config;

	if (!flash_ameba_nand_valid_range(dev, addr, 1) ||
	    ((addr & (config->block_size - 1U)) != 0)) {
		return -EINVAL;
	}

	return 0;
}

static int flash_ameba_nand_is_bad_block(const struct device *dev, off_t addr,
					 enum flash_block_status *status)
{
	bool bad;
	int ret;

	ret = flash_ameba_nand_read_bbm(dev, addr, &bad);
	if (ret == 0) {
		*status = bad ? FLASH_BLOCK_BAD : FLASH_BLOCK_GOOD;
	}

	return ret;
}

static int flash_ameba_nand_mark_bad_block(const struct device *dev, off_t addr)
{
	const struct flash_ameba_nand_config *config = dev->config;
	uint32_t page = (uint32_t)addr >> config->page_shift;
	uint8_t bbm[NAND_BBM_LEN] = {NAND_BBM_BAD, NAND_BBM_BAD};
	uint8_t status;

	status = NAND_Page_Write(page, config->parameters.write_block_size, sizeof(bbm), bbm);
	if (status != 0U) {
		LOG_ERR("Block at 0x%08lx mark bad failed (status 0x%02x)", (long)addr, status);
		return (status == NAND_ROM_TIMEOUT) ? -ETIMEDOUT : -EIO;
	}

	return 0;
}

static int flash_ameba_nand_ex_op(const struct device *dev, uint16_t code, const uintptr_t in,
				  void *out)
{
	const off_t *addr = (const off_t *)in;
	int ret;

	if ((code != FLASH_EX_OP_IS_BAD_BLOCK) && (code != FLASH_EX_OP_MARK_BAD_BLOCK)) {
		return -ENOTSUP;
	}

	if ((addr == NULL) || ((code == FLASH_EX_OP_IS_BAD_BLOCK) && (out == NULL))) {
		return -EINVAL;
	}

	ret = flash_ameba_nand_check_block(dev, *addr);
	if (ret != 0) {
		return ret;
	}

	ret = flash_ameba_nand_lock(dev);
	if (ret != 0) {
		return ret;
	}

	if (code == FLASH_EX_OP_IS_BAD_BLOCK) {
		ret = flash_ameba_nand_is_bad_block(dev, *addr, out);
	} else {
		ret = flash_ameba_nand_mark_bad_block(dev, *addr);
	}

	flash_ameba_nand_unlock(dev);

	return ret;
}
#endif /* CONFIG_FLASH_EX_OP_ENABLED */

static int flash_ameba_nand_init(const struct device *dev)
{
	const struct flash_ameba_nand_config *config = dev->config;
	struct flash_ameba_nand_data *data = dev->data;

	if (SYSCFG_OTP_BootFromNor()) {
		LOG_ERR("SoC boots from NOR flash, NAND not present");
		return -ENODEV;
	}

	/* Geometry detected by ROM/bootloader (OTP or ONFI) must match DT */
	if (flash_init_para.FLASH_pagesize_main_bit_exp != config->page_shift) {
		LOG_ERR("Page size %u does not match DT write-block-size %u",
			(uint32_t)BIT(flash_init_para.FLASH_pagesize_main_bit_exp),
			config->parameters.write_block_size);
		return -EINVAL;
	}

	k_mutex_init(&data->lock);

	LOG_INF("SPI NAND vendor 0x%02x, %u MB, page %u B, block %u KB", flash_init_para.FLASH_Id,
		config->size / MB(1), config->parameters.write_block_size,
		config->block_size / KB(1));

	return 0;
}

static DEVICE_API(flash, flash_ameba_nand_api) = {
	.read = flash_ameba_nand_read,
	.write = flash_ameba_nand_write,
	.erase = flash_ameba_nand_erase,
	.get_parameters = flash_ameba_nand_get_parameters,
	.get_size = flash_ameba_nand_get_size,
#ifdef CONFIG_FLASH_PAGE_LAYOUT
	.page_layout = flash_ameba_nand_page_layout,
#endif
#ifdef CONFIG_FLASH_EX_OP_ENABLED
	.ex_op = flash_ameba_nand_ex_op,
#endif
};

#define FLASH_AMEBA_NAND_PAGE_SIZE(n)  DT_INST_PROP(n, write_block_size)
#define FLASH_AMEBA_NAND_BLOCK_SIZE(n) DT_INST_PROP(n, erase_block_size)
#define FLASH_AMEBA_NAND_SIZE(n)       DT_INST_PROP(n, size_bytes)

#define FLASH_AMEBA_NAND_LAYOUT(n)                                                                 \
	IF_ENABLED(CONFIG_FLASH_PAGE_LAYOUT,                                                       \
		   (.layout = {                                                                    \
			    .pages_count = FLASH_AMEBA_NAND_SIZE(n) /                              \
					   FLASH_AMEBA_NAND_BLOCK_SIZE(n),                         \
			    .pages_size = FLASH_AMEBA_NAND_BLOCK_SIZE(n),                          \
		    },))

#define FLASH_AMEBA_NAND_INIT(n)                                                                   \
	BUILD_ASSERT(IS_POWER_OF_TWO(FLASH_AMEBA_NAND_PAGE_SIZE(n)),                               \
		     "write-block-size must be a power of 2");                                     \
	BUILD_ASSERT(IS_POWER_OF_TWO(FLASH_AMEBA_NAND_BLOCK_SIZE(n)),                              \
		     "erase-block-size must be a power of 2");                                     \
	BUILD_ASSERT(FLASH_AMEBA_NAND_BLOCK_SIZE(n) % FLASH_AMEBA_NAND_PAGE_SIZE(n) == 0,          \
		     "erase-block-size must be a multiple of write-block-size");                   \
	BUILD_ASSERT(FLASH_AMEBA_NAND_SIZE(n) % FLASH_AMEBA_NAND_BLOCK_SIZE(n) == 0,               \
		     "size-bytes must be a multiple of erase-block-size");                         \
	static const struct flash_ameba_nand_config flash_ameba_nand_config_##n = {                \
		.parameters =                                                                      \
			{                                                                          \
				.write_block_size = FLASH_AMEBA_NAND_PAGE_SIZE(n),                 \
				.erase_value = 0xff,                                               \
			},                                                                         \
		.size = FLASH_AMEBA_NAND_SIZE(n),                                                  \
		.block_size = FLASH_AMEBA_NAND_BLOCK_SIZE(n),                                      \
		.page_shift = LOG2(FLASH_AMEBA_NAND_PAGE_SIZE(n)),                                 \
		.block_shift = LOG2(FLASH_AMEBA_NAND_BLOCK_SIZE(n)),                               \
		FLASH_AMEBA_NAND_LAYOUT(n)};                                                       \
	static struct flash_ameba_nand_data flash_ameba_nand_data_##n;                             \
	DEVICE_DT_INST_DEFINE(n, flash_ameba_nand_init, NULL, &flash_ameba_nand_data_##n,          \
			      &flash_ameba_nand_config_##n, POST_KERNEL,                           \
			      CONFIG_FLASH_INIT_PRIORITY, &flash_ameba_nand_api);

DT_INST_FOREACH_STATUS_OKAY(FLASH_AMEBA_NAND_INIT)
