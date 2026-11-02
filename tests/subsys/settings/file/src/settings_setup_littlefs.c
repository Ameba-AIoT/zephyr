/*
 * Copyright (c) 2019 Nordic Semiconductor ASA
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "settings_test.h"
#include <zephyr/device.h>
#include <zephyr/fs/fs.h>
#include <zephyr/fs/littlefs.h>

#ifdef CONFIG_DISK_DRIVER_FTL
#define LITTLEFS_DISK DT_PROP(DT_COMPAT_GET_ANY_STATUS_OKAY(zephyr_ftl_dhara), disk_name)
#else
#define LITTLEFS_PARTITION	settings_file_partition
#define LITTLEFS_PARTITION_ID	PARTITION_ID(LITTLEFS_PARTITION)
#endif

/* LittleFS work area struct */
FS_LITTLEFS_DECLARE_DEFAULT_CONFIG(cstorage);
static struct fs_mount_t littlefs_mnt = {
	.type = FS_LITTLEFS,
	.fs_data = &cstorage,
#ifdef CONFIG_DISK_DRIVER_FTL
	.storage_dev = (void *)LITTLEFS_DISK,
	.flags = FS_MOUNT_FLAG_USE_DISK_ACCESS,
#else
	.storage_dev = (void *)LITTLEFS_PARTITION_ID,
#endif
	.mnt_point = TEST_FS_MPTR,
};

void *config_setup_fs(void)
{
	int rc;
#ifdef CONFIG_DISK_DRIVER_FTL
	rc = fs_mkfs(FS_LITTLEFS, (uintptr_t)LITTLEFS_DISK, NULL, FS_MOUNT_FLAG_USE_DISK_ACCESS);
	zassume_true(rc == 0, "formatting littlefs on disk [%d]\n", rc);
#else
	const struct flash_area *fap;

	rc = flash_area_open(LITTLEFS_PARTITION_ID, &fap);
	zassume_true(rc == 0, "opening flash area for erase [%d]\n", rc);

	rc = flash_area_flatten(fap, 0, fap->fa_size);
	zassume_true(rc == 0, "erasing flash area [%d]\n", rc);
#endif

	rc = fs_mount(&littlefs_mnt);
	zassume_true(rc == 0, "mounting littlefs [%d]\n", rc);
	settings_config_setup();
	return NULL;
}
