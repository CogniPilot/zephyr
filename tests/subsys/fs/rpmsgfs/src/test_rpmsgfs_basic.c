/*
 * Copyright (c) 2026 NXP
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <zephyr/ztest.h>
#include <zephyr/fs/fs.h>
#include "test_rpmsgfs.h"

void test_fs_basic(void);

/* Expected by test_fs_basic() */
struct fs_mount_t *fs_basic_test_mp = &testfs_mnt;

ZTEST(rpmsgfs, test_basic)
{
	zassert_equal(fs_mount(fs_basic_test_mp), 0, "mount failed");

	zassert_equal(delete_dir_recursive(fs_basic_test_mp->mnt_point), 0, "wiping mount failed");

	zassert_equal(fs_unmount(fs_basic_test_mp), 0, "mount failed");

	/* Common basic tests.
	 * (File system is mounted and unmounted during that test.)
	 */
	test_fs_basic();
}

ZTEST(rpmsgfs, test_read_sizes)
{
	static uint8_t wr[1000];
	static uint8_t rd[1200];
	struct fs_dirent entry;
	struct fs_file_t file;

	for (size_t i = 0; i < sizeof(wr); i++) {
		wr[i] = i * 7;
	}

	zassert_ok(fs_mount(&testfs_mnt));
	fs_file_t_init(&file);
	zassert_ok(fs_open(&file, "/sml/sizes", FS_O_CREATE | FS_O_RDWR | FS_O_TRUNC));
	zassert_equal(fs_write(&file, wr, sizeof(wr)), sizeof(wr));

	/* Exact size, answered in several messages */
	zassert_ok(fs_seek(&file, 0, FS_SEEK_SET));
	zassert_equal(fs_read(&file, rd, sizeof(wr)), sizeof(wr));
	zassert_mem_equal(rd, wr, sizeof(wr));

	/* More than the file holds, ends on the empty message */
	zassert_ok(fs_seek(&file, 0, FS_SEEK_SET));
	zassert_equal(fs_read(&file, rd, sizeof(rd)), sizeof(wr));
	zassert_mem_equal(rd, wr, sizeof(wr));

	/* Short read, then end of file, then a read of 0 bytes */
	zassert_ok(fs_seek(&file, 900, FS_SEEK_SET));
	zassert_equal(fs_read(&file, rd, 300), 100);
	zassert_mem_equal(rd, &wr[900], 100);
	zassert_equal(fs_read(&file, rd, 16), 0);
	zassert_equal(fs_read(&file, rd, 0), 0);

	/* The receive buffers now hold long replies; a stat reply must not pick up their tail */
	zassert_ok(fs_stat("/sml/sizes", &entry));
	zassert_str_equal(entry.name, "sizes");

	zassert_ok(fs_close(&file));
	zassert_ok(fs_unlink("/sml/sizes"));
}

ZTEST(rpmsgfs, test_rename_too_long)
{
	/* Each remote path fits ("/test" + 241 <= 255), the request with both does not */
	static char from[5 + 240 + 1] = "/sml/";
	static char to[5 + 240 + 1] = "/sml/";
	struct fs_statvfs sbuf;

	memset(from + 5, 'a', 240);
	memset(to + 5, 'b', 240);

	zassert_ok(fs_mount(&testfs_mnt));
	for (int i = 0; i < 2 * CONFIG_OPENAMP_RSC_TABLE_NUM_RPMSG_BUFF; i++) {
		zassert_equal(fs_rename(from, to), -ENOMEM);
	}

	/* No TX buffer was lost */
	zassert_ok(fs_statvfs("/sml", &sbuf));
}
