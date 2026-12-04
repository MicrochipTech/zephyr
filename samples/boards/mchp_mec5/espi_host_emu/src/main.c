/*
 * Copyright (c) 2024 Microchip Technology, Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdint.h>
#include <string.h>
#include <soc.h>
#include <mec_pcr_api.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/espi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/led.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/sys/sys_io.h>

#include <zephyr/logging/log_ctrl.h>
#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(app, CONFIG_LOG_DEFAULT_LEVEL);

#include "espi_debug.h"
#include "espi_hc_emu.h"

struct espi_status_data {
	void *buf;
	uint32_t bufsz;
	uint32_t nitems;
};

#define APP_FLAG_GET_STATUS_LOOP BIT(0)

/* 2026-11-13: Flash Channel sharing mode selected in the 40h write.
 * 1 = TAFS (target-attached flash, bit 11 = 1), as the Intel RVP host does.
 * 0 = CAFS (controller-attached flash, bit 11 = 0), the original behaviour.
 */
#define APP_FC_SELECT_TAFS 1

/* IMPORTANT: these must match eSPI Target application configuration */
#define TARGET_SRAM0_BASE_ADDR 0x20000000u
#define TARGET_SRAM0_SIZE 256u
#define TARGET_SRAM1_BASE_ADDR 0x20001000u
#define TARGET_SRAM1_SIZE 256u

#define TARGET_EMI0_BASE_ADDR 0x10000000u
#define TARGET_EMI1_BASE_ADDR 0x10001000u
#define EMI_HOST_TO_EC_MBOX_OFFSET 0
#define EMI_EC_TO_HOST_MBOX_OFFSET 1u
#define EMI_EC_ADDR_LSB_OFFSET 2u
#define EMI_EC_ADDR_MSB_OFFSET 3u
#define EMI_EC_DATA_OFFSET 4u
#define EMI_EC_INTR_SRC_LSB_OFFSET 8u
#define EMI_EC_INTR_SRC_MSB_OFFSET 9u
#define EMI_EC_INTR_MSK_LSB_OFFSET 0xAu
#define EMI_EC_INTR_MSK_MSB_OFFSET 0xBu
#define EMI_APP_ID_OFFSET 0xCu
#define EMI_APP_ID_ASSIGN_OFFSET 0x10u



static volatile uint32_t app_flags;
static volatile uint32_t spin_val;
static volatile int ret_val;
static volatile int app_main_exit;

static struct espi_status_data esd;
static struct espi_hc_context hc;
/* eSPI specification: maximum 64 VWire groups */
/* static struct espi_hc_vw hcvw[64]; */
static struct espi_hc_vw hcvw2[64];

static uint8_t data_buf[64];
static uint8_t data_buf2[64];

#define ESPI_CHAN_READY_PC_IDX 0
#define ESPI_CHAN_READY_VW_IDX 1
#define ESPI_CHAN_READY_OOB_IDX 2
#define ESPI_CHAN_READY_FC_IDX 3
volatile uint8_t chan_ready[4];

static uint8_t c2t_vw_host_idxs[] = {
	0x02u, 0x03u, 0x07u, 0x41u, 0x42u, 0x43u, 0x44u, 0x47u, 0x4au
};

static void spin_on(uint32_t id, int rval);
static int wait_espi_chan_ready(struct espi_hc_context *pch, uint16_t cfgid, int timeout_cnt);
int app_process_espi_status(struct espi_hc_context *hc, uint16_t espi_status,
			    struct espi_status_data *data);

/* ---- Target-specific TAF test settings ----
 * The TAF driver (espi_hc_emu.c) has no target-specific values: the request sizes and erase
 * sizes come from the target (40h/44h). Only the bench tests in this file depend on the target
 * and on what its flash holds. To run them on another target, check these values; each can
 * also be set at build time, e.g. -DEXTRA_CFLAGS="-DAPP_TAF_FLASH_SIZE=0x02000000".
 *   APP_TAF_TEST_ADDR, _PATTERN   known bytes the first read test expects (written before the
 *                                 run, e.g. from the target shell); the rest of 32 bytes is ff
 *   APP_TAF_EXT_ADDR, _PATTERN    extended read tests: bytes the target shell reads at this
 *                                 4 KB-aligned address; the rest of each read is ff
 *   APP_TAF_EXT_PATTERN_FC0       bytes at APP_TAF_EXT_ADDR + 0xfc0, repeated over 64 bytes
 *   APP_TAF_BLANK_ADDR            64 bytes that read all ff
 *   APP_TAF_FLASH_SIZE            flash size; the out-of-range tests use addresses past it
 *   APP_TAF_TEST_MIN              the erase and write tests never touch below this (target
 *                                 image); they use 0x200000-0x260fff, which must be unused
 *   APP_TAF_IMAGE_CHK0..3         image addresses read before and after those tests
 * Defaults: the MECC bench (MEC1757B rev B, N2HAPS image), 2026-12-03.
 */
#ifndef APP_TAF_TEST_ADDR
#define APP_TAF_TEST_ADDR	0x70000u
#endif
#ifndef APP_TAF_TEST_PATTERN
#define APP_TAF_TEST_PATTERN	{0xaa, 0xbb, 0xcc, 0xdd, 0xee}
#endif
#ifndef APP_TAF_EXT_ADDR
#define APP_TAF_EXT_ADDR	0x80000u
#endif
#ifndef APP_TAF_EXT_PATTERN
#define APP_TAF_EXT_PATTERN	{0x88, 0x89, 0x8a, 0x8b, 0x8c, 0x8d, 0x8e, 0x8f, \
				 0x98, 0x99, 0x9a, 0x9b, 0x9c, 0x9d, 0x9e, 0x9f}
#endif
#ifndef APP_TAF_EXT_PATTERN_FC0
#define APP_TAF_EXT_PATTERN_FC0	{0xff}
#endif
#ifndef APP_TAF_BLANK_ADDR
#define APP_TAF_BLANK_ADDR	0x100000u
#endif
#ifndef APP_TAF_FLASH_SIZE
#define APP_TAF_FLASH_SIZE	0x04000000u /* 64 MB */
#endif
#ifndef APP_TAF_TEST_MIN
#define APP_TAF_TEST_MIN	0x200000u
#endif
#ifndef APP_TAF_IMAGE_CHK0
#define APP_TAF_IMAGE_CHK0	0x0u
#define APP_TAF_IMAGE_CHK1	0x8000u
#define APP_TAF_IMAGE_CHK2	0x10000u
#define APP_TAF_IMAGE_CHK3	0x1f000u
#endif

/* TAF read test. Reads APP_TAF_TEST_LEN bytes at APP_TAF_TEST_ADDR over the flash channel and
 * checks them against APP_TAF_TEST_PATTERN, then ff.
 */
#define APP_TAF_TEST_LEN	32u
#define APP_FC_READY_POLLS	500	/* wait_espi_chan_ready count, 20 ms each (about 10 s) */

/* Bench tests of the general TAF read, run after the first read test. Expected data at
 * APP_TAF_EXT_ADDR and + 0xfc0 is the target shell's own read-back (see the settings).
 * APP_TAF_TEST_OUT_OF_RANGE is separate because a read past the flash may hang the target.
 * Both can be set at build time, e.g. -DEXTRA_CFLAGS=-DAPP_TAF_EXTENDED_TESTS=1.
 */
#ifndef APP_TAF_EXTENDED_TESTS
#define APP_TAF_EXTENDED_TESTS		0
#endif
#ifndef APP_TAF_TEST_OUT_OF_RANGE
#define APP_TAF_TEST_OUT_OF_RANGE	0
#endif

#define APP_TAF_BUF_LEN		64u	/* largest TAFS read (44h max read) */
#define APP_TAF_SETUP_POLLS	100u	/* T9 GET_STATUS polls, 10 ms apart */

static uint8_t taf_rbuf[APP_TAF_BUF_LEN];
static char taf_hex[APP_TAF_BUF_LEN * 3u + 1u];

static void app_taf_hex(const uint8_t *data, size_t len)
{
	size_t i = 0;

	taf_hex[0] = '\0';
	for (i = 0; i < len && i < APP_TAF_BUF_LEN; i++) {
		snprintk(&taf_hex[i * 3u], 4u, "%02x ", data[i]);
	}
}

/* Count bytes in data that differ from want[0..nwant-1] followed by 0xff */
static uint32_t app_taf_mismatch(const uint8_t *data, size_t len, const uint8_t *want,
				 size_t nwant)
{
	uint32_t bad = 0;
	size_t i = 0;

	for (i = 0; i < len; i++) {
		if (data[i] != ((i < nwant) ? want[i] : 0xffu)) {
			bad++;
		}
	}
	return bad;
}

static int app_taf_read_test(struct espi_hc_context *hc)
{
	static const uint8_t pattern[] = APP_TAF_TEST_PATTERN;
	uint32_t bad = 0;
	int ret = 0;

	LOG_INF("TAF read test: %u bytes at 0x%08x", APP_TAF_TEST_LEN, APP_TAF_TEST_ADDR);

	ret = espi_hc_ctx_emu_flash_read(hc, APP_TAF_TEST_ADDR, APP_TAF_TEST_LEN, taf_rbuf,
					 sizeof(taf_rbuf));
	if (ret) {
		LOG_ERR("TAF read failed (%d)", ret);
		return ret;
	}

	app_taf_hex(taf_rbuf, APP_TAF_TEST_LEN);
	LOG_INF("TAF read data: %s", taf_hex);

	bad = app_taf_mismatch(taf_rbuf, APP_TAF_TEST_LEN, pattern, sizeof(pattern));
	if (bad) {
		LOG_ERR("TAF read FAIL: %u of %u bytes differ from the expected pattern", bad,
			APP_TAF_TEST_LEN);
		return -EIO;
	}
	LOG_INF("TAF read PASS: %u bytes match", APP_TAF_TEST_LEN);
	return 0;
}

#if APP_TAF_EXTENDED_TESTS
/* Expected data = what the target's own shell reads at the same address (APP_TAF_EXT_*; on
 * the MECC bench: host and shell read the same, 2026-12-03). The host must return exactly what
 * the target reads. The rest of each range reads 0xff.
 */
static const uint8_t taf_pat80000[] = APP_TAF_EXT_PATTERN;
static const uint8_t taf_pat80fc0[] = APP_TAF_EXT_PATTERN_FC0; /* repeats over 64 bytes */
static uint8_t taf_want80fc0[64];

struct app_taf_case {
	const char *name;
	uint32_t addr;
	uint16_t len;
	int want_rc;
	const uint8_t *want; /* expected first bytes, the rest 0xff; NULL = all 0xff */
	uint8_t nwant;
};

static const struct app_taf_case taf_cases[] = {
	{"T2a len 1", APP_TAF_EXT_ADDR, 1u, 0, taf_pat80000, 1u},
	{"T2b len 16", APP_TAF_EXT_ADDR, 16u, 0, taf_pat80000, sizeof(taf_pat80000)},
	{"T2c len 64", APP_TAF_EXT_ADDR, 64u, 0, taf_pat80000, sizeof(taf_pat80000)},
	{"T3 len 64 (ends on 4 KB)", APP_TAF_EXT_ADDR + 0xfc0u, 64u, 0, taf_want80fc0, 64u},
	{"T4a len 32 (crosses 4 KB)", APP_TAF_EXT_ADDR + 0xff0u, 32u, -EINVAL, NULL, 0u},
	{"T4b len 0", APP_TAF_EXT_ADDR, 0u, -EINVAL, NULL, 0u},
	{"T4c len 65", APP_TAF_EXT_ADDR, 65u, -EINVAL, NULL, 0u},
	{"T6 len 64 (blank)", APP_TAF_BLANK_ADDR, 64u, 0, NULL, 0u},
};

static bool app_taf_case_run(struct espi_hc_context *hc, const struct app_taf_case *tc)
{
	uint8_t big[APP_TAF_BUF_LEN + 1u];
	uint8_t tag_before = hc->taf_tag;
	uint32_t bad = 0;
	int ret = 0;

	memset(taf_rbuf, 0, sizeof(taf_rbuf));
	if (tc->len > sizeof(taf_rbuf)) {
		/* len 65: give a big enough buffer so only the max read check can reject it */
		ret = espi_hc_ctx_emu_flash_read(hc, tc->addr, tc->len, big, sizeof(big));
	} else {
		ret = espi_hc_ctx_emu_flash_read(hc, tc->addr, tc->len, taf_rbuf,
						 sizeof(taf_rbuf));
	}

	if (ret != tc->want_rc) {
		LOG_ERR("TAF %s: FAIL rc=%d want=%d", tc->name, ret, tc->want_rc);
		return false;
	}
	/* A rejected read must be rejected before any request: no tag used */
	if (ret == -EINVAL && hc->taf_tag != tag_before) {
		LOG_ERR("TAF %s: FAIL tag used (%u -> %u)", tc->name, tag_before, hc->taf_tag);
		return false;
	}
	if (ret == 0) {
		bad = app_taf_mismatch(taf_rbuf, tc->len, tc->want, tc->want ? tc->nwant : 0u);
		if (bad) {
			app_taf_hex(taf_rbuf, tc->len);
			LOG_ERR("TAF %s: FAIL %u bytes differ: %s", tc->name, bad, taf_hex);
			return false;
		}
	}
	LOG_INF("TAF %s: PASS rc=%d", tc->name, ret);
	return true;
}

/* T5: back-to-back reads; tags must alternate 2, 3, 2, 3 */
static bool app_taf_t5(struct espi_hc_context *hc)
{
	uint8_t prev = 0;
	uint32_t n = 0;
	int ret = 0;

	for (n = 0; n < 20u; n++) {
		memset(taf_rbuf, 0, sizeof(taf_rbuf));
		ret = espi_hc_ctx_emu_flash_read(hc, APP_TAF_EXT_ADDR, 16u, taf_rbuf,
						 sizeof(taf_rbuf));
		if (ret || app_taf_mismatch(taf_rbuf, 16u, taf_pat80000, sizeof(taf_pat80000))) {
			LOG_ERR("TAF T5 back-to-back: FAIL at read %u rc=%d", n, ret);
			return false;
		}
		if ((hc->taf_tag != 2u && hc->taf_tag != 3u) || hc->taf_tag == prev) {
			LOG_ERR("TAF T5 back-to-back: FAIL tag %u after %u", hc->taf_tag, prev);
			return false;
		}
		prev = hc->taf_tag;
	}
	LOG_INF("TAF T5 back-to-back: PASS 20 reads, tags alternate 2/3");
	return true;
}

/* T9: a completion nobody fetched (as after a timeout) must be dropped by the next read */
static bool app_taf_t9(struct espi_hc_context *hc)
{
	/* Use the last tag: the next read uses the other one, so this completion can never be
	 * taken for the next read's own
	 */
	uint8_t stale_tag = hc->taf_tag;
	uint16_t status = 0;
	uint32_t polls = 0;
	int ret = 0;

	/* Request 32 bytes at 0x70000 and leave the completion in the target */
	ret = espi_hc_ctx_emu_put_flash_np_read(hc, APP_TAF_TEST_ADDR, APP_TAF_TEST_LEN,
						stale_tag, &status);
	if (ret) {
		LOG_ERR("TAF T9 stale completion: FAIL setup PUT_FLASH_NP rc=%d", ret);
		return false;
	}
	while (!(status & BIT(ESPI_STATUS_FC_AVAIL_POS)) && polls++ < APP_TAF_SETUP_POLLS) {
		k_sleep(K_MSEC(10));
		if (espi_hc_ctx_get_status(hc) == 0) {
			status = hc->pkt_status;
		}
	}
	if (!(status & BIT(ESPI_STATUS_FC_AVAIL_POS))) {
		LOG_ERR("TAF T9 stale completion: FAIL setup, no completion pending (0x%04x)",
			status);
		return false;
	}

	/* A normal read of something else must still return its own data */
	memset(taf_rbuf, 0, sizeof(taf_rbuf));
	ret = espi_hc_ctx_emu_flash_read(hc, APP_TAF_EXT_ADDR, 16u, taf_rbuf,
					 sizeof(taf_rbuf));
	if (ret || app_taf_mismatch(taf_rbuf, 16u, taf_pat80000, sizeof(taf_pat80000))) {
		LOG_ERR("TAF T9 stale completion: FAIL rc=%d", ret);
		return false;
	}

	/* Nothing may be left pending afterwards */
	ret = espi_hc_ctx_get_status(hc);
	if (ret || (hc->pkt_status & BIT(ESPI_STATUS_FC_AVAIL_POS))) {
		LOG_ERR("TAF T9 stale completion: FAIL completion still pending (rc %d, 0x%04x)",
			ret, hc->pkt_status);
		return false;
	}
	LOG_INF("TAF T9 stale completion: PASS (stale tag %u dropped, nothing pending)",
		stale_tag);
	return true;
}

static void app_taf_ext_tests(struct espi_hc_context *hc)
{
	uint32_t npass = 0, ntotal = 0;
	size_t i = 0;

	LOG_INF("TAF extended read tests");
	for (i = 0; i < sizeof(taf_want80fc0); i++) {
		taf_want80fc0[i] = taf_pat80fc0[i % sizeof(taf_pat80fc0)];
	}
	for (i = 0; i < ARRAY_SIZE(taf_cases); i++) {
		ntotal++;
		npass += app_taf_case_run(hc, &taf_cases[i]) ? 1u : 0u;
	}
	ntotal++;
	npass += app_taf_t5(hc) ? 1u : 0u;
	ntotal++;
	npass += app_taf_t9(hc) ? 1u : 0u;

#if APP_TAF_TEST_OUT_OF_RANGE
	{
		/* T7: past the end of the flash. Recorded, not judged: the target's TAF Limit
		 * register decides what is out of range. Expected -ENODATA (Unsuccessful
		 * Completion).
		 */
		int ret = espi_hc_ctx_emu_flash_read(hc, APP_TAF_FLASH_SIZE, 4u, taf_rbuf,
						     sizeof(taf_rbuf));

		app_taf_hex(taf_rbuf, 4u);
		LOG_INF("TAF T7 out of range 0x%08x len 4: RECORD rc=%d data %s",
			APP_TAF_FLASH_SIZE, ret, (ret == 0) ? taf_hex : "-");
	}
#endif

	LOG_INF("TAF ext: %u/%u PASS", npass, ntotal);
}
#endif /* APP_TAF_EXTENDED_TESTS */

/* Bench tests of the TAF erase (APP_TAF_ERASE_TESTS, off by default: the default image never
 * erases). They erase only at or above 0x200000 (APP_TAF_ERASE_MIN). Before the run the
 * target shell writes a marker (00 11 22 33 44 55 66) at each check point; see
 * specs/TAF-erase-spec.md.
 * A test passes when every check point read non-ff data before the erase, the points inside
 * the block read all ff after it and the points just past the block are unchanged. The
 * points past the 4K mark of the 32K and 64K blocks show the TAFS size code was decoded.
 * Before the tests the host reads the start of the target image (0x0..0x1f000) and checks
 * it again afterwards, and stops if 0x200000 reads the same as 0x0 (address aliasing).
 * APP_TAF_ERASE_OUT_OF_RANGE adds E5 (erase past the end of the flash), which runs last.
 * Build: -DEXTRA_CFLAGS="-DAPP_TAF_ERASE_TESTS=1 -DAPP_TAF_ERASE_OUT_OF_RANGE=1".
 */
#ifndef APP_TAF_ERASE_TESTS
#define APP_TAF_ERASE_TESTS		0
#endif
#ifndef APP_TAF_ERASE_OUT_OF_RANGE
#define APP_TAF_ERASE_OUT_OF_RANGE	0
#endif
#ifndef APP_TAF_WRITE_TESTS
#define APP_TAF_WRITE_TESTS		0
#endif
#ifndef APP_TAF_WRITE_OUT_OF_RANGE
#define APP_TAF_WRITE_OUT_OF_RANGE	0
#endif

#if APP_TAF_ERASE_TESTS || APP_TAF_WRITE_TESTS
/* The test helpers refuse erases and writes below this */
#define APP_TAF_ERASE_MIN	APP_TAF_TEST_MIN
BUILD_ASSERT(APP_TAF_TEST_MIN <= 0x200000u, "erase and write tests start at 0x200000");
#define APP_TAF_CHK_LEN		16u	  /* bytes read at each check point */
#define APP_TAF_CHK_MAX		4u

/* Image snapshot points (APP_TAF_IMAGE_CHK0..3) */
static const uint32_t taf_image_chk[APP_TAF_CHK_MAX] = {APP_TAF_IMAGE_CHK0, APP_TAF_IMAGE_CHK1,
							 APP_TAF_IMAGE_CHK2, APP_TAF_IMAGE_CHK3};
static uint8_t taf_image_before[APP_TAF_CHK_MAX][APP_TAF_CHK_LEN];

static bool app_taf_all_ff(const uint8_t *data, size_t len)
{
	size_t i = 0;

	for (i = 0; i < len; i++) {
		if (data[i] != 0xffu) {
			return false;
		}
	}
	return true;
}

/* Read APP_TAF_CHK_LEN bytes at addr into dst and log them */
static int app_taf_chk_read(struct espi_hc_context *hc, const char *what, uint32_t addr,
			    uint8_t *dst)
{
	int ret = espi_hc_ctx_emu_flash_read(hc, addr, APP_TAF_CHK_LEN, dst, APP_TAF_CHK_LEN);

	if (ret) {
		LOG_ERR("TAF %s 0x%08x: read failed (%d)", what, addr, ret);
		return ret;
	}
	app_taf_hex(dst, APP_TAF_CHK_LEN);
	LOG_INF("TAF %s 0x%08x: %s", what, addr, taf_hex);
	return 0;
}

/* Test guard (protects the target image): refuse an address below APP_TAF_ERASE_MIN, or one
 * that would land below it on a target that drops the high address bits and wraps at 4 MB up
 * to the flash size. A wrap at 2 MB or less is caught by the alias check.
 */
static bool app_taf_guard_ok(uint32_t addr)
{
	unsigned int k = 0;

	for (k = 22u; BIT(k) <= APP_TAF_FLASH_SIZE; k++) {
		if ((addr & BIT_MASK(k)) < APP_TAF_ERASE_MIN) {
			return false;
		}
	}
	return true;
}

/* Erase through the guard */
static int app_taf_erase(struct espi_hc_context *hc, uint32_t addr, uint32_t size)
{
	if (!app_taf_guard_ok(addr)) {
		LOG_ERR("TAF erase 0x%08x refused by test guard (< 0x%08x, or wraps there)", addr,
			APP_TAF_ERASE_MIN);
		return -EPERM;
	}
	return espi_hc_ctx_emu_flash_erase(hc, addr, size);
}

/* Image snapshot, and stop if the test area aliases the image (address corruption).
 * suite names the test set in the STOPPED line. 0 = go on.
 */
static int app_taf_image_snapshot(struct espi_hc_context *hc, const char *suite)
{
	uint8_t buf[APP_TAF_CHK_LEN];
	size_t i = 0;

	for (i = 0; i < APP_TAF_CHK_MAX; i++) {
		if (app_taf_chk_read(hc, "image before", taf_image_chk[i], taf_image_before[i])) {
			LOG_ERR("TAF %s tests: STOPPED, image read failed", suite);
			return -EIO;
		}
	}
	if (app_taf_chk_read(hc, "alias check", APP_TAF_ERASE_MIN, buf)) {
		LOG_ERR("TAF %s tests: STOPPED, read failed", suite);
		return -EIO;
	}
	if (!memcmp(buf, taf_image_before[0], sizeof(buf))) {
		LOG_ERR("TAF %s tests: STOPPED, 0x%08x reads the same as 0x0 (aliasing?)", suite,
			APP_TAF_ERASE_MIN);
		return -EIO;
	}
	return 0;
}

/* Image unchanged since app_taf_image_snapshot() */
static bool app_taf_image_check(struct espi_hc_context *hc)
{
	uint8_t buf[APP_TAF_CHK_LEN];
	bool image_ok = true;
	size_t i = 0;

	for (i = 0; i < APP_TAF_CHK_MAX; i++) {
		if (app_taf_chk_read(hc, "image after", taf_image_chk[i], buf) ||
		    memcmp(buf, taf_image_before[i], sizeof(buf))) {
			LOG_ERR("TAF image check 0x%08x: FAIL (changed or unreadable)",
				taf_image_chk[i]);
			image_ok = false;
		}
	}
	LOG_INF("TAF image check: %s", image_ok ? "PASS" : "FAIL");
	return image_ok;
}

#endif /* APP_TAF_ERASE_TESTS || APP_TAF_WRITE_TESTS */

#if APP_TAF_ERASE_TESTS
struct app_taf_erase_case {
	const char *name;
	uint32_t addr;
	uint32_t size;
	uint32_t gone[APP_TAF_CHK_MAX]; /* must read all ff after the erase; 0 = unused */
	uint32_t keep[APP_TAF_CHK_MAX]; /* must be unchanged; 0 = unused */
};

static const struct app_taf_erase_case taf_erase_cases[] = {
	{"E1 4K 0x200000", 0x200000u, 0x1000u, {0x200000u, 0x200400u}, {0x201000u}},
	{"E2 32K 0x220000", 0x220000u, 0x8000u, {0x220000u, 0x224000u, 0x226000u}, {0x230000u}},
	{"E3 64K 0x240000", 0x240000u, 0x10000u, {0x240000u, 0x244000u, 0x246000u},
	 {0x250000u}},
};

static uint8_t taf_keep_before[APP_TAF_CHK_MAX][APP_TAF_CHK_LEN];

static bool app_taf_erase_case_run(struct espi_hc_context *hc,
				   const struct app_taf_erase_case *tc)
{
	uint8_t buf[APP_TAF_CHK_LEN];
	bool ok = true;
	size_t i = 0;
	int ret = 0;

	/* Before: every check point must hold non-ff data, or the test proves nothing */
	for (i = 0; i < APP_TAF_CHK_MAX && tc->gone[i]; i++) {
		if (app_taf_chk_read(hc, "before (in block)", tc->gone[i], buf)) {
			return false;
		}
		if (app_taf_all_ff(buf, sizeof(buf))) {
			LOG_ERR("TAF %s: INCONCLUSIVE, 0x%08x already ff (marker missing)",
				tc->name, tc->gone[i]);
			return false;
		}
	}
	for (i = 0; i < APP_TAF_CHK_MAX && tc->keep[i]; i++) {
		if (app_taf_chk_read(hc, "before (past block)", tc->keep[i], taf_keep_before[i])) {
			return false;
		}
		if (app_taf_all_ff(taf_keep_before[i], APP_TAF_CHK_LEN)) {
			LOG_ERR("TAF %s: INCONCLUSIVE, 0x%08x already ff (marker missing)",
				tc->name, tc->keep[i]);
			return false;
		}
	}

	ret = app_taf_erase(hc, tc->addr, tc->size);
	if (ret) {
		LOG_ERR("TAF %s: FAIL rc=%d want=0", tc->name, ret);
		return false;
	}

	for (i = 0; i < APP_TAF_CHK_MAX && tc->gone[i]; i++) {
		if (app_taf_chk_read(hc, "after (in block)", tc->gone[i], buf)) {
			return false;
		}
		if (!app_taf_all_ff(buf, sizeof(buf))) {
			LOG_ERR("TAF %s: FAIL 0x%08x not erased", tc->name, tc->gone[i]);
			ok = false;
		}
	}
	for (i = 0; i < APP_TAF_CHK_MAX && tc->keep[i]; i++) {
		if (app_taf_chk_read(hc, "after (past block)", tc->keep[i], buf)) {
			return false;
		}
		if (memcmp(buf, taf_keep_before[i], sizeof(buf))) {
			LOG_ERR("TAF %s: FAIL 0x%08x changed (erase too large)", tc->name,
				tc->keep[i]);
			ok = false;
		}
	}

	LOG_INF("TAF %s: %s rc=%d", tc->name, ok ? "PASS" : "FAIL", ret);
	return ok;
}

/* E4: bad arguments are rejected before any request (no tag used) */
static bool app_taf_e4(struct espi_hc_context *hc)
{
	static const struct {
		const char *name;
		uint32_t addr;
		uint32_t size;
	} bad[] = {
		{"E4a 0x200800 4K (not aligned)", 0x200800u, 0x1000u},
		{"E4b 0x200000 size 8192", 0x200000u, 0x2000u},
		{"E4c 0x200000 size 0", 0x200000u, 0u},
	};
	uint8_t tag_before = 0;
	bool ok = true;
	size_t i = 0;
	int ret = 0;

	for (i = 0; i < ARRAY_SIZE(bad); i++) {
		tag_before = hc->taf_tag;
		ret = app_taf_erase(hc, bad[i].addr, bad[i].size);
		if (ret != -EINVAL || hc->taf_tag != tag_before) {
			LOG_ERR("TAF %s: FAIL rc=%d want=%d, tag %u -> %u", bad[i].name, ret,
				-EINVAL, tag_before, hc->taf_tag);
			ok = false;
		} else {
			LOG_INF("TAF %s: PASS rc=%d", bad[i].name, ret);
		}
	}
	return ok;
}

static void app_taf_erase_tests(struct espi_hc_context *hc)
{
	uint32_t npass = 0, ntotal = 0;
	size_t i = 0;
	int ret = 0;

	LOG_INF("TAF erase tests");

	if (app_taf_image_snapshot(hc, "erase")) {
		return;
	}

	for (i = 0; i < ARRAY_SIZE(taf_erase_cases); i++) {
		ntotal++;
		npass += app_taf_erase_case_run(hc, &taf_erase_cases[i]) ? 1u : 0u;
	}
	ntotal++;
	npass += app_taf_e4(hc) ? 1u : 0u;

	/* E6: the first read test still passes (0x70000 untouched) */
	ntotal++;
	ret = app_taf_read_test(hc);
	LOG_INF("TAF E6 read test after erases: %s rc=%d", ret ? "FAIL" : "PASS", ret);
	npass += ret ? 0u : 1u;

#if APP_TAF_ERASE_OUT_OF_RANGE
	{
		/* E5: past the end of the flash. Recorded, not judged. It aliases 0x201000 (the
		 * E1 neighbour marker) if the target drops the high address bits, so a wrap hits
		 * test data, not the image.
		 */
		uint8_t before[APP_TAF_CHK_LEN], buf[APP_TAF_CHK_LEN];

		if (!app_taf_chk_read(hc, "E5 alias before", 0x201000u, before)) {
			ret = app_taf_erase(hc, APP_TAF_FLASH_SIZE + 0x201000u, 0x1000u);
			LOG_INF("TAF E5 out of range 0x%08x 4K: RECORD rc=%d",
				APP_TAF_FLASH_SIZE + 0x201000u, ret);
			if (!app_taf_chk_read(hc, "E5 alias after", 0x201000u, buf)) {
				LOG_INF("TAF E5: 0x201000 %s", memcmp(buf, before, sizeof(buf)) ?
					"CHANGED (address wrapped)" : "unchanged");
			}
		}
	}
#endif

	/* Image unchanged */
	ntotal++;
	npass += app_taf_image_check(hc) ? 1u : 0u;

	LOG_INF("TAF erase: %u/%u PASS", npass, ntotal);
}
#endif /* APP_TAF_ERASE_TESTS */

/* Bench tests of the TAF write (APP_TAF_WRITE_TESTS, off by default: the default image never
 * writes). They use one 4 KB block at 0x260000, which W0 erases at the start of every run
 * (no shell markers needed). See specs/TAF-write-spec.md.
 * Read-back: written bytes must match and the other bytes in each read window must be ff.
 * W0 erase + all reads ff (precondition, not counted). W1-W5 writes, W6 bad arguments, W9
 * write at 0x260f00 (recorded, not counted), W8 past the end of the flash
 * (APP_TAF_WRITE_OUT_OF_RANGE; recorded, not counted; a wrap lands at 0x260700, which W0
 * erases next run), W7 the first read test again, img the image check. Summary over W1-W7
 * and img.
 * Build: -DEXTRA_CFLAGS="-DAPP_TAF_WRITE_TESTS=1 -DAPP_TAF_WRITE_OUT_OF_RANGE=1".
 */
#if APP_TAF_WRITE_TESTS
#define APP_TAF_WR_BLOCK	0x260000u /* 4 KB write test block */
#define APP_TAF_WR_RD_MAX	3u	  /* read windows per test */

struct app_taf_wcase {
	const char *name;
	uint32_t addr;
	uint16_t len;
	const uint8_t *data; /* NULL = pattern app_taf_pat(i) */
	uint32_t rd_addr[APP_TAF_WR_RD_MAX]; /* read windows; 0 = unused */
	uint16_t rd_len[APP_TAF_WR_RD_MAX];
	bool record;	 /* recorded, not counted */
};

static const uint8_t taf_w1_data[] = {0x00u, 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u, 0x00u,
				      0x01u, 0x02u, 0x04u, 0x10u, 0x20u, 0x40u, 0x12u, 0x24u};
static const uint8_t taf_w4_data[] = {0x52u};
static const uint8_t taf_w5_data[] = {0x01u, 0x02u, 0x04u, 0x10u};

/* W1-W5 are counted; W9 is recorded only */
static const struct app_taf_wcase taf_write_cases[] = {
	{"W1 16 B 0x260000", 0x260000u, 16u, taf_w1_data, {0x260000u}, {32u}},
	{"W2 64 B 0x260100 (page start)", 0x260100u, 64u, NULL, {0x260100u, 0x260140u},
	 {64u, 16u}},
	{"W3 64 B 0x260620 (not 64-aligned)", 0x260620u, 64u, NULL, {0x260600u, 0x260640u},
	 {64u, 64u}},
	{"W4 1 B 0x260201", 0x260201u, 1u, taf_w4_data, {0x260200u}, {16u}},
	{"W5 4 B 0x2604fc (page end)", 0x2604fcu, 4u, taf_w5_data,
	 {0x2604f0u, 0x260400u, 0x260500u}, {16u, 16u, 16u}},
	{"W9 16 B 0x260f00", 0x260f00u, 16u, NULL, {0x260f00u}, {16u}, true},
};

/* W8: past the end of the flash; a target that drops the high bits writes at 0x260700 */
#define APP_TAF_W8_ADDR		(APP_TAF_FLASH_SIZE + 0x260700u)
#define APP_TAF_W8_ALIAS	0x260700u
#define APP_TAF_W8_LEN		16u

static uint8_t taf_wbuf[APP_TAF_BUF_LEN + 1u]; /* + 1 for the len 65 case */
static uint8_t taf_wrd[APP_TAF_BUF_LEN];

/* 64 distinct values (an 8-byte shift or a dropped byte shows up) */
static uint8_t app_taf_pat(size_t i)
{
	return (uint8_t)(((i >> 3) << 4) | (i & 7u));
}

/* Write through the test guard */
static int app_taf_write(struct espi_hc_context *hc, uint32_t addr, const uint8_t *data,
			 uint16_t len)
{
	if (!app_taf_guard_ok(addr)) {
		LOG_ERR("TAF write 0x%08x refused by test guard (< 0x%08x, or wraps there)", addr,
			APP_TAF_ERASE_MIN);
		return -EPERM;
	}
	return espi_hc_ctx_emu_flash_write(hc, addr, data, len);
}

/* Read len bytes at addr into taf_wrd and log them */
static int app_taf_wr_read(struct espi_hc_context *hc, const char *what, uint32_t addr,
			   uint16_t len)
{
	int ret = 0;

	ret = espi_hc_ctx_emu_flash_read(hc, addr, len, taf_wrd, sizeof(taf_wrd));

	if (ret) {
		LOG_ERR("TAF %s 0x%08x len %u: read failed (%d)", what, addr, len, ret);
		return ret;
	}
	app_taf_hex(taf_wrd, len);
	LOG_INF("TAF %s 0x%08x: %s", what, addr, taf_hex);
	return 0;
}

static void app_taf_wcase_data(const struct app_taf_wcase *tc, uint8_t *dst)
{
	size_t i = 0;

	for (i = 0; i < tc->len; i++) {
		dst[i] = tc->data ? tc->data[i] : app_taf_pat(i);
	}
}

/* Check the window in taf_wrd: bytes inside the write match (masked), the rest are ff.
 * Returns the number of bad bytes.
 */
static uint32_t app_taf_wcase_bad(const struct app_taf_wcase *tc, uint32_t raddr,
				  uint16_t rlen)
{
	uint32_t a = 0, bad = 0;
	size_t i = 0;

	for (i = 0; i < rlen; i++) {
		a = raddr + i;
		if (a >= tc->addr && a < tc->addr + tc->len) {
			if (taf_wrd[i] != taf_wbuf[a - tc->addr]) {
				bad++;
			}
		} else if (taf_wrd[i] != 0xffu) {
			bad++;
		}
	}
	return bad;
}

/* W0: erase the block and check that every read window (and the W8 alias) is ff */
static bool app_taf_w0(struct espi_hc_context *hc)
{
	bool ok = true;
	size_t i = 0, j = 0;
	int ret = app_taf_erase(hc, APP_TAF_WR_BLOCK, 0x1000u);

	if (ret) {
		LOG_ERR("TAF W0 erase 0x%08x 4K: INCONCLUSIVE rc=%d", APP_TAF_WR_BLOCK, ret);
		return false;
	}
	for (i = 0; i < ARRAY_SIZE(taf_write_cases); i++) {
		for (j = 0; j < APP_TAF_WR_RD_MAX && taf_write_cases[i].rd_addr[j]; j++) {
			if (app_taf_wr_read(hc, "W0 before", taf_write_cases[i].rd_addr[j],
					    taf_write_cases[i].rd_len[j]) ||
			    !app_taf_all_ff(taf_wrd, taf_write_cases[i].rd_len[j])) {
				ok = false;
			}
		}
	}
	if (app_taf_wr_read(hc, "W0 before", APP_TAF_W8_ALIAS, APP_TAF_W8_LEN) ||
	    !app_taf_all_ff(taf_wrd, APP_TAF_W8_LEN)) {
		ok = false;
	}
	LOG_INF("TAF W0 erase 0x%08x + all ff: %s rc=%d", APP_TAF_WR_BLOCK,
		ok ? "PASS" : "INCONCLUSIVE", ret);
	return ok;
}

/* One write case: write, then read every window */
static bool app_taf_wcase_run(struct espi_hc_context *hc, const struct app_taf_wcase *tc,
			      bool record)
{
	uint32_t bad = 0, n = 0;
	size_t j = 0;
	int ret = 0;

	app_taf_wcase_data(tc, taf_wbuf);
	app_taf_hex(taf_wbuf, tc->len);
	LOG_INF("TAF %s data: %s", tc->name, taf_hex);

	ret = app_taf_write(hc, tc->addr, taf_wbuf, tc->len);
	if (ret) {
		LOG_ERR("TAF %s: %s rc=%d want=0", tc->name, record ? "RECORD" : "FAIL", ret);
		return false;
	}

	for (j = 0; j < APP_TAF_WR_RD_MAX && tc->rd_addr[j]; j++) {
		if (app_taf_wr_read(hc, "after", tc->rd_addr[j], tc->rd_len[j])) {
			LOG_ERR("TAF %s: %s, read-back failed", tc->name,
				record ? "RECORD" : "FAIL");
			return false;
		}
		n = app_taf_wcase_bad(tc, tc->rd_addr[j], tc->rd_len[j]);
		if (n) {
			LOG_ERR("TAF %s: %u bad byte(s) at 0x%08x", tc->name, n, tc->rd_addr[j]);
		}
		bad += n;
	}

	if (record) {
		LOG_INF("TAF %s: RECORD rc=%d", tc->name, ret);
		return bad == 0u;
	}
	LOG_INF("TAF %s: %s rc=%d", tc->name, bad ? "FAIL" : "PASS", ret);
	return bad == 0u;
}

/* W6: bad arguments are rejected before any request (no tag used). The API is called
 * directly, not through the test guard.
 */
static bool app_taf_w6(struct espi_hc_context *hc)
{
	static const struct {
		const char *name;
		uint32_t addr;
		uint16_t len;
		bool null_data;
	} bad[] = {
		{"W6a 0x260300 len 0", 0x260300u, 0u, false},
		{"W6b 0x260300 len 65", 0x260300u, 65u, false},
		{"W6c 0x2604f8 len 16 (page crossing)", 0x2604f8u, 16u, false},
		{"W6d 0x260300 data NULL", 0x260300u, 16u, true},
		{"W6e 0x2604fd len 4 (crosses the page by 1)", 0x2604fdu, 4u, false},
	};
	uint8_t tag_before = 0;
	bool ok = true;
	size_t i = 0;
	int ret = 0;

	memset(taf_wbuf, 0, sizeof(taf_wbuf));
	for (i = 0; i < ARRAY_SIZE(bad); i++) {
		tag_before = hc->taf_tag;
		ret = espi_hc_ctx_emu_flash_write(hc, bad[i].addr,
						  bad[i].null_data ? NULL : taf_wbuf, bad[i].len);
		if (ret != -EINVAL || hc->taf_tag != tag_before) {
			LOG_ERR("TAF %s: FAIL rc=%d want=%d, tag %u -> %u", bad[i].name, ret,
				-EINVAL, tag_before, hc->taf_tag);
			ok = false;
		} else {
			LOG_INF("TAF %s: PASS rc=%d", bad[i].name, ret);
		}
	}
	return ok;
}

static void app_taf_write_tests(struct espi_hc_context *hc)
{
	uint32_t npass = 0, ntotal = 0;
	bool pre_ok = false;
	size_t i = 0;
	int ret = 0;

	LOG_INF("TAF write tests");

	if (app_taf_image_snapshot(hc, "write")) {
		return;
	}

	pre_ok = app_taf_w0(hc);

	/* W1-W5, then W9 (recorded) */
	for (i = 0; i < ARRAY_SIZE(taf_write_cases); i++) {
		bool counted = !taf_write_cases[i].record;

		if (!pre_ok) {
			LOG_ERR("TAF %s: INCONCLUSIVE (W0 failed, not written)",
				taf_write_cases[i].name);
		} else if (app_taf_wcase_run(hc, &taf_write_cases[i], !counted) && counted) {
			npass++;
		}
		ntotal += counted ? 1u : 0u;
	}

	ntotal++;
	npass += app_taf_w6(hc) ? 1u : 0u;

#if APP_TAF_WRITE_OUT_OF_RANGE
	/* W8: past the end of the flash. Recorded, not judged. A target that drops the high address
	 * bits writes at 0x260700 (inside the test block, erased by W0 next run).
	 */
	{
		uint8_t before[APP_TAF_W8_LEN];

		if (!app_taf_wr_read(hc, "W8 alias before", APP_TAF_W8_ALIAS, APP_TAF_W8_LEN)) {
			memcpy(before, taf_wrd, sizeof(before));
			memset(taf_wbuf, 0, APP_TAF_W8_LEN);
			ret = app_taf_write(hc, APP_TAF_W8_ADDR, taf_wbuf, APP_TAF_W8_LEN);
			LOG_INF("TAF W8 out of range 0x%08x %u B: RECORD rc=%d", APP_TAF_W8_ADDR,
				APP_TAF_W8_LEN, ret);
			if (!app_taf_wr_read(hc, "W8 alias after", APP_TAF_W8_ALIAS,
					     APP_TAF_W8_LEN)) {
				LOG_INF("TAF W8: 0x%08x %s", APP_TAF_W8_ALIAS,
					memcmp(taf_wrd, before, sizeof(before)) ?
					"CHANGED (address wrapped)" : "unchanged");
			}
		}
	}
#endif

	/* W7: the first read test still passes (0x70000 untouched) */
	ntotal++;
	ret = app_taf_read_test(hc);
	LOG_INF("TAF W7 read test after writes: %s rc=%d", ret ? "FAIL" : "PASS", ret);
	npass += ret ? 0u : 1u;

	ntotal++;
	npass += app_taf_image_check(hc) ? 1u : 0u;

	LOG_INF("TAF write: %u/%u PASS", npass, ntotal);
}
#endif /* APP_TAF_WRITE_TESTS */

int main(void)
{
	int ret = 0;
	struct espi_hc_vw vwg = {0};
	uint32_t mem_addr = 0, mem_len = 0;
	uint32_t mem_data = 0, mem_data2 = 0;
	uint32_t io_addr_len = 0;
	uint32_t io_data = 0;
	uint32_t global_config = 0;
	uint32_t chan_config = 0;
	uint16_t cfgid = 0;
	uint16_t cmd_status = 0;
	uint8_t tag = 0;

	/* 2026: mec1723 + Hal */
	LOG_INF("MEC5 eSPI Host Controller emulation for board: %s", DT_N_COMPAT_MODEL_IDX_0);

	ret = espi_hc_ctx_emu_init(&hc);
	if (ret) {
		LOG_ERR("eSPI HC CTX EMU init error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	LOG_INF("Init eSPI HC emulation using QSPI0");
	ret = espi_hc_emu_init(MHZ(4));
	if (ret) {
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	LOG_INF("Wait for Target nREADY");
	do {
		ret = espi_hc_emu_is_target_ready();
	} while (ret == 0);

	LOG_INF("Target signalled Ready. De-assert ESPI_nRESET and send GET_CONFIG");
	ret = espi_hc_ctx_emu_ctrl(&hc, 1);
	if (ret) {
		LOG_ERR("Error eSPI HC emu control (enable)");
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* espi_hc_emu_espi_reset_n(1); */

	LOG_INF("Delay 100 ms to allow Target to print debug messages");
	k_sleep(K_MSEC(100));

	/* Get eSPI Device ID */
	LOG_INF("Read eSPI Device ID from Target");
	cfgid = ESPI_GET_CONFIG_DEV_ID;
	ret = espi_hc_ctx_emu_get_config(&hc, cfgid);
	if (ret) {
		LOG_ERR("FAIL: GET_CONFIG %u err (%d)", cfgid, ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_print_cap_word(cfgid, hc.version_id);
	espi_debug_pr_status(hc.pkt_status);

	LOG_INF("Read General Capabilities from Target");
	cfgid = ESPI_GET_CONFIG_GLB_CAP;
	ret = espi_hc_ctx_emu_get_config(&hc, cfgid);
	if (ret) {
		LOG_ERR("FAIL: GET_CONFIG %u err (%d)", cfgid, ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_print_cap_word(cfgid, hc.global_cap_cfg);
	espi_debug_pr_status(hc.pkt_status);

	if ((hc.global_cap_cfg & 0xf) != 0xfu) {
		LOG_ERR("PC, VW, OOB, FC are not all supported!");
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	LOG_INF("Make sure CRC packet check is enabled");
	global_config = hc.global_cap_cfg;

#ifdef CONFIG_SAMPLE_ESPI_ENABLE_PACKET_CRC
	global_config |= BIT(31);
#endif
#ifdef CONFIG_SAMPLE_USE_ESPI_ALERT_PIN
/* set bit[28] = 1 indicating Host wants to use ESPI_nALERT pin instead
	 * of in-band alert.
	 */
	global_config |= BIT(28);
#endif

	if (global_config != hc.global_cap_cfg) {
		/* Send new Global Configuration to Target */
		cfgid = ESPI_GET_CONFIG_GLB_CAP;
		ret = espi_hc_ctx_emu_set_config(&hc, cfgid, global_config);
		if (ret) {
			LOG_ERR("FAIL: SET_CONFIG %u err (%d)", cfgid, ret);
			spin_on((uint32_t)__LINE__, ret);
			goto app_exit;
		}
		espi_debug_pr_status(hc.pkt_status);

		LOG_INF("Read new General Capabilities from Target");
		cfgid = ESPI_GET_CONFIG_GLB_CAP;
		ret = espi_hc_ctx_emu_get_config(&hc, cfgid);
		if (ret) {
			LOG_ERR("FAIL: GET_CONFIG %u err (%d)", cfgid, ret);
			spin_on((uint32_t)__LINE__, ret);
			goto app_exit;
		}
		espi_debug_print_cap_word(cfgid, hc.global_cap_cfg);
		espi_debug_pr_status(hc.pkt_status);

		if ((hc.global_cap_cfg & 0xf) != 0xfu) {
			LOG_ERR("PC, VW, OOB, FC are not all supported!");
			spin_on((uint32_t)__LINE__, ret);
			goto app_exit;
		}
	}

	/* Read VW Capabilities from Target */
	LOG_INF("Read VWire Capabilities from Target");
	cfgid = ESPI_GET_CONFIG_VW_CAP;
	ret = espi_hc_ctx_emu_get_config(&hc, cfgid);
	if (ret) {
		LOG_ERR("FAIL: GET_CONFIG %u err (%d)", cfgid, ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_print_cap_word(cfgid, hc.vw_cap_cfg);
	espi_debug_pr_status(hc.pkt_status);

	/* Update VW Cap-Config
	 * Set Selected number of VW groups = Supported
	 * Enable VW Channel
	 * b[21:16] = operating maximum number of VW groups (R/W)
	 * b[13:8] = maximum number of VW groups the Target HW supports (R/O)
	 * b[1] = VW Channel Ready from Target (R/O)
	 * b[0] = VW Channel Enable set by Host (R/W)
	 */
	LOG_INF("Update VW Cap/Cfg: Set max supported VW groups to 8 and enable VW channel");
	chan_config = hc.vw_cap_cfg;
	chan_config &= ~(0x3fu << 16);
	chan_config |= (0x08u << 16); /* Set operating max to 8 VW groups */
	chan_config |= BIT(0); /* enable VW channel */
	LOG_INF("New VW Caps/Cfg = 0x%08x", chan_config);

	cfgid = ESPI_GET_CONFIG_VW_CAP;
	ret = espi_hc_ctx_emu_set_config(&hc, cfgid, chan_config);
	if (ret) {
		LOG_ERR("FAIL: sET_CONFIG %u err (%d)", cfgid, ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_pr_status(hc.pkt_status);

	LOG_INF("Poll reading VW Config until Target sets VW Ready");
	ret = wait_espi_chan_ready(&hc, cfgid, -1);
	if (ret) {
		goto app_exit;
	}

	espi_debug_print_cap_word(cfgid, hc.vw_cap_cfg);

	LOG_INF("Issue GET_STATUS");
	ret = espi_hc_ctx_get_status(&hc);
	if (ret) {
		LOG_ERR("GET_STATUS failed (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_pr_status(hc.pkt_status);

	esd.buf = &hcvw2;
	esd.bufsz = sizeof(hcvw2);
	esd.nitems = 0u;
	ret = app_process_espi_status(&hc, hc.pkt_status, &esd);
	if (ret) {
		LOG_ERR("App process eSPI status: %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	LOG_INF("Read OOB Channel configuration from Target");
	cfgid = ESPI_GET_CONFIG_OOB_CAP;
	ret = espi_hc_ctx_emu_get_config(&hc, cfgid);
	if (ret) {
		LOG_ERR("FAIL: GET_CONFIG %u err (%d)", cfgid, ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_print_cap_word(cfgid, hc.oob_cap_cfg);
	espi_debug_pr_status(hc.pkt_status);

	/* Enable OOB channel with maximum packet size 64 bytes
	 * b[10:8] = OOB message max. payload size (R/W)
	 * b[1] = ready (R/O)
	 * b[0] = enable (R/W)
	 */
	LOG_INF("Update OOB Config: Set max packet size to 64 bytes and enable OOB channel");
	chan_config = hc.oob_cap_cfg;
	LOG_INF("Current OOB Cap/Cfg = 0x%08x", chan_config);
	chan_config &= ~(0x7u << 8);
	chan_config |= (1u << 8); /* b[10:8]=001b is 64 bytes */
	chan_config |= BIT(0); /* enable OOB channel */
	LOG_INF("New OOB Caps/Cfg = 0x%08x", chan_config);

	cfgid = ESPI_GET_CONFIG_OOB_CAP;
	ret = espi_hc_ctx_emu_set_config(&hc, cfgid, chan_config);
	if (ret) {
		LOG_ERR("FAIL: SET_CONFIG %u err (%d)", cfgid, ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_pr_status(hc.pkt_status);

	LOG_INF("Poll reading OOB Config until Target sets OOB Ready");
	ret = wait_espi_chan_ready(&hc, cfgid, -1);
	if (ret) {
		goto app_exit;
	}

	LOG_INF("Issue GET_STATUS");
	ret = espi_hc_ctx_get_status(&hc);
	if (ret) {
		LOG_ERR("GET_STATUS failed (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_pr_status(hc.pkt_status);

	esd.buf = &hcvw2;
	esd.bufsz = sizeof(hcvw2);
	esd.nitems = 0u;
	ret = app_process_espi_status(&hc, hc.pkt_status, &esd);
	if (ret) {
		LOG_ERR("App process eSPI status: %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* Based on soft-straps reconfigure VW and OOB channels
	 * Increase VW operating max. groups to 0x3f
	 * No change to OOB. All we could do is increase max payload size.
	 */
	LOG_INF("Update VW Cap/Cfg: Set max supported VW groups to 0x3f");
	chan_config = hc.vw_cap_cfg;
	LOG_INF("Current VW Cap/Cfg = 0x%08x", chan_config);
	chan_config &= ~(0x3fu << 16);
	chan_config |= (0x3fu << 16); /* Set operating max to 63 VW groups */
	LOG_INF("New VW Caps/Cfg = 0x%08x", chan_config);

	cfgid = ESPI_GET_CONFIG_VW_CAP;
	ret = espi_hc_ctx_emu_set_config(&hc, cfgid, chan_config);
	if (ret) {
		LOG_ERR("FAIL: VW SET_CONFIG (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_pr_status(hc.pkt_status);

	LOG_INF("Issue GET_STATUS");
	ret = espi_hc_ctx_get_status(&hc);
	if (ret) {
		LOG_ERR("GET_STATUS failed (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	espi_debug_pr_status(hc.pkt_status);

	esd.buf = &hcvw2;
	esd.bufsz = sizeof(hcvw2);
	esd.nitems = 0u;
	ret = app_process_espi_status(&hc, hc.pkt_status, &esd);
	if (ret) {
		LOG_ERR("App process eSPI status: %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* Enable Flash Channel
	 * Set b[14:12]=001b max. read request size of 64 bytes
	 * Set b[11]: 1b TAFS or 0b CAFS, selected by APP_FC_SELECT_TAFS
	 * Set b[10:8]=001b max max payload size of 64 bytes
	 * Set b[4:2]=001b flash block erase size 4KB
	 * b[1]=ready (R/O)
	 * b[0]=enable (R/W)
	 */
	LOG_INF("Update FC Cap/Cfg and enable");
	chan_config = hc.fc_cap_cfg;
	LOG_INF("Current FC Cap/Cfg = 0x%08x", chan_config);
	LOG_INF("  b[17:16] = %u : sharing modes supported by target "
		"(1=CAFS only, 2=TAFS only, 3=both)", (chan_config >> 16) & 0x3u);
	chan_config &= ~((0x7u << 12) | BIT(11) | (0x7u << 8) | (0x7u << 2));
	chan_config |= ((1u << 12) | (1u << 8) | (1u << 2) | BIT(0));
#if APP_FC_SELECT_TAFS
	chan_config |= BIT(11);
	LOG_INF("Selecting TAFS: b[11] = 1");
#else
	LOG_INF("Selecting CAFS: b[11] = 0");
#endif
	LOG_INF("New FC Caps/Cfg = 0x%08x", chan_config);

	cfgid = ESPI_GET_CONFIG_FC_CAP;
	ret = espi_hc_ctx_emu_set_config(&hc, cfgid, chan_config);
	if (ret) {
		LOG_ERR("FAIL: FC SET_CONFIG (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_pr_status(hc.pkt_status);

	LOG_INF("Poll reading FC Config until Target sets FC Ready");
	ret = wait_espi_chan_ready(&hc, cfgid, APP_FC_READY_POLLS);
	if (ret) {
		goto app_exit;
	}
	LOG_INF("FC Cap/Cfg after Ready = 0x%08x", hc.fc_cap_cfg);
	LOG_INF("  b[11] sharing mode selected = %u (%s), b[1] ready = %u, b[0] enable = %u",
		(hc.fc_cap_cfg >> 11) & 1u, ((hc.fc_cap_cfg >> 11) & 1u) ? "TAFS" : "CAFS",
		(hc.fc_cap_cfg >> 1) & 1u, hc.fc_cap_cfg & 1u);

	LOG_INF("Issue GET_STATUS");
	ret = espi_hc_ctx_get_status(&hc);
	if (ret) {
		LOG_ERR("GET_STATUS failed (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_pr_status(hc.pkt_status);

	esd.buf = &hcvw2;
	esd.bufsz = sizeof(hcvw2);
	esd.nitems = 0u;
	ret = app_process_espi_status(&hc, hc.pkt_status, &esd);
	if (ret) {
		LOG_ERR("App process eSPI status: %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	k_sleep(K_MSEC(100));

	LOG_INF("Issue GET_STATUS");
	ret = espi_hc_ctx_get_status(&hc);
	if (ret) {
		LOG_ERR("GET_STATUS failed (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_pr_status(hc.pkt_status);

	esd.buf = &hcvw2;
	esd.bufsz = sizeof(hcvw2);
	esd.nitems = 0u;
	ret = app_process_espi_status(&hc, hc.pkt_status, &esd);
	if (ret) {
		LOG_ERR("App process eSPI status: %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* TAF read test. Runs after FC Ready, only when TAFS is
	 * selected: the test sends a TAFS request, which a CAFS target does not answer.
	 */
	if (APP_FC_SELECT_TAFS) {
		ret = espi_hc_ctx_emu_taf_init(&hc);
		if (ret) {
			/* No usable 44h: skip the TAF tests, continue with the rest of the boot */
			LOG_ERR("TAF init failed (%d): TAF read tests skipped", ret);
		} else {
			ret = app_taf_read_test(&hc);
			if (ret) {
				LOG_ERR("TAF read test failed (%d)", ret);
				spin_on((uint32_t)__LINE__, ret);
				goto app_exit;
			}
#if APP_TAF_EXTENDED_TESTS
			app_taf_ext_tests(&hc);
#endif
#if APP_TAF_ERASE_TESTS
			app_taf_erase_tests(&hc);
#endif
#if APP_TAF_WRITE_TESTS
			app_taf_write_tests(&hc);
#endif
		}
	}

	memset(&vwg, 0, sizeof(vwg));
	ret = espi_hc_get_vw_group_data(&hc, 5u, &vwg);
	if (ret) {
		LOG_ERR("Could not find VWire at Host Index 5h. (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	if ((vwg.valid & (BIT(0) | BIT(3))) == (BIT(0) | BIT(3))) {
		LOG_INF("TARGET_BOOT_LOAD_DONE/STATUS are valid");
		LOG_INF("TARGET_BOOT_LOAD_DONE = %lu", (vwg.levels & BIT(0)));
		LOG_INF("TARGET_BOOT_LOAD_DONE_STATUS = %lu", ((vwg.levels & BIT(3)) >> 3));
		if ((vwg.levels & (BIT(0) | BIT(3))) == (BIT(0) | BIT(3))) {
			LOG_INF("Both VWires set by Target as expected");
		} else {
			LOG_ERR("Target did not set TARGET_BOOT_LOAD_DONE/STATUS "
				"to expected values");
			spin_on((uint32_t)__LINE__, ret);
			goto app_exit;
		}
	} else {
		LOG_ERR("TARGET_BOOT_LOAD_DONE/STATUS VWire values are not valid!");
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	LOG_INF("Send default values of all Controller-to-Target VWires");
	ret = espi_hc_ctx_emu_put_mult_host_index(&hc, c2t_vw_host_idxs,
						  ARRAY_SIZE(c2t_vw_host_idxs),
						  ESPI_HC_EMU_PUT_VW_RST_VAL);
	if (ret) {
		LOG_ERR("C2T PUT_VW reset values failed (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	LOG_INF("Issue GET_STATUS");
	ret = espi_hc_ctx_get_status(&hc);
	if (ret) {
		LOG_ERR("GET_STATUS failed (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	espi_debug_pr_status(hc.pkt_status);

	esd.buf = &hcvw2;
	esd.bufsz = sizeof(hcvw2);
	esd.nitems = 0u;
	ret = app_process_espi_status(&hc, hc.pkt_status, &esd);
	if (ret) {
		LOG_ERR("App process eSPI status: %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* Host set Target's VCC_PWRGD input High */
	ret = espi_hc_emu_vcc_pwrgd(1);
	if (ret) {
		LOG_ERR("Set VCC_PWRGD error: %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* PUT_VWIRE SUS_WARN# = 1. Host index 0x41 bit 0 */
	LOG_INF("Host send C2T nSUS_WARN = 1");
	ret = espi_hc_set_ct_vwire(&hc, 0x41u, 0, 1);
	if (ret) {
		LOG_ERR("In HC CTX set SUS_WARN# = 1 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	ret = espi_hc_ctx_emu_put_host_index(&hc, 0x41u);
	if (ret) {
		LOG_ERR("PUT_VW Host Index 0x41 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* Send VW nSLP_S5=1. Host index 0x02 bit 2 */
	LOG_INF("Host send C2T nSLP_S5 = 1");
	ret = espi_hc_set_ct_vwire(&hc, 0x02u, 2, 1);
	if (ret) {
		LOG_ERR("In HC CTX set SLP_S5# = 1 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	ret = espi_hc_ctx_emu_put_host_index(&hc, 0x02u);
	if (ret) {
		LOG_ERR("PUT_VW Host Index 0x02 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* Send VW nSLP_S4=1. Host index 0x02 bit 1 */
	LOG_INF("Host send C2T nSLP_S4 = 1");
	ret = espi_hc_set_ct_vwire(&hc, 0x02u, 1, 1);
	if (ret) {
		LOG_ERR("In HC CTX set SLP_S4# = 1 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	ret = espi_hc_ctx_emu_put_host_index(&hc, 0x02u);
	if (ret) {
		LOG_ERR("PUT_VW Host Index 0x02 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* Send VW nSLP_S3=1, Host index 0x02 bit 0 */
	LOG_INF("Host send C2T nSLP_S3 = 1");
	ret = espi_hc_set_ct_vwire(&hc, 0x02u, 0, 1);
	if (ret) {
		LOG_ERR("In HC CTX set SLP_S3# = 1 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	ret = espi_hc_ctx_emu_put_host_index(&hc, 0x02u);
	if (ret) {
		LOG_ERR("PUT_VW Host Index 0x02 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* Send VW nSLP_A=1, Host index 0x41 bit 3 */
	LOG_INF("Host send C2T nSLP_A = 1");
	ret = espi_hc_set_ct_vwire(&hc, 0x41u, 3, 1);
	if (ret) {
		LOG_ERR("In HC CTX set SLP_A# = 1 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	ret = espi_hc_ctx_emu_put_host_index(&hc, 0x41u);
	if (ret) {
		LOG_ERR("PUT_VW Host Index 0x41 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* Send VW nSLP_LAN=1, Host index 0x42 bit 0 */
	LOG_INF("Host send C2T nSLP_LAN = 1");
	ret = espi_hc_set_ct_vwire(&hc, 0x42u, 0, 1);
	if (ret) {
		LOG_ERR("In HC CTX set SLP_LAN# = 1 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	ret = espi_hc_ctx_emu_put_host_index(&hc, 0x42u);
	if (ret) {
		LOG_ERR("PUT_VW Host Index 0x42 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* Send VW nSLP_WLAN=1, Host index 0x42 bit 1 */
	LOG_INF("Host send C2T nSLP_WLAN = 1");
	ret = espi_hc_set_ct_vwire(&hc, 0x42u, 1, 1);
	if (ret) {
		LOG_ERR("In HC CTX set SLP_WLAN# = 1 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	ret = espi_hc_ctx_emu_put_host_index(&hc, 0x42u);
	if (ret) {
		LOG_ERR("PUT_VW Host Index 0x42 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	/* Send nSUS_STAT=1 and nPLTRST=1
	 * nSUS_STAT Host index 0x03 bit 0
	 * nPLTRST Host index 0x03 bit 1
	 */
	LOG_INF("Host send C2T nSLP_WLAN = 1 and nPLTRST = 1");
	ret = espi_hc_set_ct_vwire(&hc, 0x03u, 0, 1);
	if (ret) {
		LOG_ERR("In HC CTX set SUS_STAT# = 1 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	ret = espi_hc_set_ct_vwire(&hc, 0x03u, 1, 1);
	if (ret) {
		LOG_ERR("In HC CTX set PLTRST# = 1 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	ret = espi_hc_ctx_emu_put_host_index(&hc, 0x03u);
	if (ret) {
		LOG_ERR("PUT_VW Host Index 0x03 error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	k_sleep(K_MSEC(50));

	/* write 1-byte to I/O 0x62 currently mapped to EC ACPI_EC0 */
	io_addr_len = 0x10062u;
	io_data = 0x5Au;
	cmd_status = 0u;
	LOG_INF("Write to ACPI_EC0 I/O: 1 byte data = 0x%02x", io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	io_addr_len = 0x10080u;
	io_data = 0x69u;
	cmd_status = 0u;
	LOG_INF("8-bit Write I/O Port 0x%02x = 0x%02x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	k_sleep(K_MSEC(50));


	io_addr_len = 0x10081u;
	io_data = 0x6Au;
	cmd_status = 0u;
	LOG_INF("8-bit Write I/O Port 0x%02x = 0x%02x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	k_sleep(K_MSEC(50));

	io_addr_len = 0x10082u;
	io_data = 0x6Bu;
	cmd_status = 0u;
	LOG_INF("8-bit Write I/O Port 0x%02x = 0x%02x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	k_sleep(K_MSEC(50));

	io_addr_len = 0x10083u;
	io_data = 0x6Cu;
	cmd_status = 0u;
	LOG_INF("8-bit Write I/O Port 0x%02x = 0x%02x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	k_sleep(K_MSEC(50));

	io_addr_len = 0x20080u;
	io_data = 0x4321u;
	cmd_status = 0u;
	LOG_INF("16-bit Write I/O Port 0x%02x = 0x%04x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	k_sleep(K_MSEC(50));

	io_addr_len = 0x20082u;
	io_data = 0x9876u;
	cmd_status = 0u;
	LOG_INF("16-bit Write I/O Port 0x%02x = 0x%04x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	k_sleep(K_MSEC(50));

	io_addr_len = 0x20081u;
	io_data = 0xA987u;
	cmd_status = 0u;
	LOG_INF("16-bit Write I/O Port 0x%02x = 0x%04x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	k_sleep(K_MSEC(50));

	io_addr_len = 0x40080u;
	io_data = 0x99887766u;
	cmd_status = 0u;
	LOG_INF("32-bit Write I/O Port 0x%02x = 0x%08x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}

	k_sleep(K_MSEC(50));

	io_addr_len = 0x10320u;
	io_data = 0x22u;
	cmd_status = 0u;
	LOG_INF("8-bit Write I/O Port 0x%02x = 0x%02x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	
	k_sleep(K_MSEC(50));

	io_addr_len = 0x10330u;
	io_data = 0x33u;
	cmd_status = 0u;
	LOG_INF("8-bit Write I/O Port 0x%02x = 0x%02x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	
	k_sleep(K_MSEC(50));

	io_addr_len = 0x10340u;
	io_data = 0x33u;
	cmd_status = 0u;
	LOG_INF("8-bit Write I/O Port 0x%02x = 0x%02x", io_addr_len, io_data);
	ret = espi_hc_emu_put_iowr(&hc, io_addr_len, io_data, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_IOWR error %d", ret);
		spin_on((uint32_t)__LINE__, ret);
		goto app_exit;
	}
	
	k_sleep(K_MSEC(50));

	/* eSPI Target memory mapped SRAM0, SRAM1, EMI0 and EMI1 try using eSPI PUT/GET_PC MEM32
	 * to access SRAM and EMI.
	 */

	tag = 0u;
	cmd_status = 0u;
	mem_addr = 0x20000000u;
	mem_data = 0x87654321u;

	LOG_INF("eSPI EMU PUT_MEMWR32_SHORT 4-bytes [0x%0x] = 0x%0x", mem_addr, mem_data);

	ret = espi_hc_emu_pc_memwr32_short(&hc, mem_addr, mem_data, 4u, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_MEMWR32_SHORT error (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
	}

	k_sleep(K_MSEC(50));

	esd.buf = &hcvw2;
	esd.bufsz = sizeof(hcvw2);
	esd.nitems = 0u;
	ret = app_process_espi_status(&hc, cmd_status, &esd);
	if (ret) {
		LOG_ERR("eSPI GET_STATUS failed: (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
	}

	LOG_INF("eSPI EMU PUT_MEMRD32 4-bytes from 0x%0x", mem_addr);

	cmd_status = 0u;
	mem_addr = 0x20000000u;
	mem_data2 = 0x55555555u;

	ret = espi_hc_emu_pc_memrd32_short(&hc, mem_addr, (uint8_t *)&mem_data2, 4u, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI PUT_MEMRD32_SHORT failed: (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
	}

	LOG_INF("Data from target = 0x%08x", mem_data2);

	ret = espi_hc_ctx_get_status(&hc);
	if (ret) {
		LOG_ERR("eSPI GET_STATUS failed: (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
	}

	LOG_INF("eSPI Status = 0x%04x", hc.pkt_status);

	tag = 1u;
	mem_addr = 0x20000014u;
	mem_len = 0x17u;
	for (size_t n = 0; n < mem_len; n++) {
		data_buf[n] = (uint8_t)(n + 1u);
	}

	LOG_INF("Memory write: %u bytes to 0x%0x", mem_len, mem_addr);

	cmd_status = 0;
	ret = espi_hc_emu_put_pc_mem_wr32(&hc, mem_addr, tag, data_buf, mem_len, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI MEM32 write failed: (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
	}

	ret = espi_hc_ctx_get_status(&hc);
	if (ret) {
		LOG_ERR("eSPI GET_STATUS failed: (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
	}

	LOG_INF("eSPI Status = 0x%04x", hc.pkt_status);

	LOG_INF("Memory read: %u bytes from 0x%0x", mem_len, mem_addr);
	memset(data_buf2, 0x55, sizeof(data_buf2));

	cmd_status = 0;
	ret = espi_hc_emu_put_pc_mem_rd32(&hc, mem_addr, tag, data_buf2, mem_len, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI MEM32 read failed: (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
	}

	ret = memcmp(data_buf, data_buf2, mem_len);
	if (ret == 0) {
		LOG_INF("MEM32 read data matches MEM32 write data: PASS");
	} else {
		LOG_ERR("MEM32 read data does not match MEM32 write data: FAIL");
	}

	ret = espi_hc_ctx_get_status(&hc);
	if (ret) {
		LOG_ERR("eSPI GET_STATUS failed: (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
	}

	LOG_INF("eSPI Status = 0x%04x", hc.pkt_status);


	/* Signal the Target we wrote to SRAM0 BAR */
	tag = 0u;
	cmd_status = 0u;
	mem_addr = 0x10000000u; /* EMI0 base. Offset 0 is Host-to-EC mailbox */
	mem_data = 0xA5u;

	LOG_INF("eSPI EMU PUT_MEMWR32_SHORT 1-byte [0x%0x] = 0x%02x", mem_addr, mem_data);

	ret = espi_hc_emu_pc_memwr32_short(&hc, mem_addr, mem_data, 1u, &cmd_status);
	if (ret) {
		LOG_ERR("eSPI EMU PUT_MEMWR32_SHORT error (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
	}

	k_sleep(K_MSEC(50));

	ret = espi_hc_ctx_get_status(&hc);
	if (ret) {
		LOG_ERR("eSPI GET_STATUS failed: (%d)", ret);
		spin_on((uint32_t)__LINE__, ret);
	}

	LOG_INF("eSPI Status = 0x%04x", hc.pkt_status);

	app_flags |= APP_FLAG_GET_STATUS_LOOP;
	if (app_flags & APP_FLAG_GET_STATUS_LOOP) {
		LOG_INF("Application loop issuing eSPI GET_STATUS");
	}

	while (app_flags & APP_FLAG_GET_STATUS_LOOP) {
		ret = espi_hc_ctx_get_status(&hc);
		if (ret) {
			LOG_ERR("GET_STATUS failed (%d)", ret);
			spin_on((uint32_t)__LINE__, ret);
			goto app_exit;
		}
		if (hc.pkt_status & ESPI_STATUS_ALL_AVAIL) {
			esd.buf = &hcvw2;
			esd.bufsz = sizeof(hcvw2);
			esd.nitems = 0u;
			ret = app_process_espi_status(&hc, hc.pkt_status, &esd);
		}

		k_sleep(K_MSEC(200));
	}

	LOG_INF("Application Done");
	spin_val = 99u;
	while (spin_val) {
		k_sleep(K_MSEC(100));
	}

app_exit:
	LOG_INF("App Exit");
	log_panic();
	app_main_exit = 1;

	return 0;
}

static void spin_on(uint32_t id, int rval)
{
	spin_val = id;
	ret_val = rval;

	LOG_INF("spin id = %u", id);

	while (spin_val) {
		;
	}
}

int app_process_espi_status(struct espi_hc_context *hc, uint16_t espi_status,
			    struct espi_status_data *data)
{
	int rc = 0;
	uint8_t nvw_recv = 0;

	if (!hc || !data) {
		return -EINVAL;
	}

	LOG_INF("Process eSPI protocol status = 0x%04x", espi_status);
	if (espi_status & BIT(ESPI_STATUS_VW_AVAIL_POS)) {
		LOG_INF("VWires available: Read VW groups");

		struct espi_hc_vw *vws = (struct espi_hc_vw *)data->buf;
		uint32_t nvws = data->bufsz / sizeof(struct espi_hc_vw);

		rc = espi_hc_ctx_emu_get_vws(hc, vws, (uint8_t)(nvws & 0xffu), &nvw_recv);
		if (rc) {
			return rc;
		}
		data->nitems = nvw_recv;
		rc = espi_hc_ctx_emu_update_t2c_vw(hc, vws, nvw_recv);
		if (rc) {
			LOG_ERR("eSPI HC CTX update T2C error %d", rc);
			return rc;
		}
		/* espi_debug_print_vws(hc->t2c_vw, ESPI_MAX_TC_VW_GROUPS); */
	}
	if (!(espi_status & BIT(ESPI_STATUS_PC_FREE_POS))) {
		LOG_INF("PC RX Queue Not Free");
	}
	if (espi_status & BIT(ESPI_STATUS_PC_AVAIL_POS)) {
		LOG_INF("PC TX has data");
		/* TODO Issue GET_PC */
	}
	if (espi_status & BIT(ESPI_STATUS_PC_NP_AVAIL_POS)) {
		LOG_INF("PC NP TX has data");
		/* TODO Issue GET_NP */
	}
	if (espi_status & BIT(ESPI_STATUS_OOB_AVAIL_POS)) {
		LOG_INF("OOB TX has data");
		/* TODO Issue GET_OOB */
	}
	if (espi_status & BIT(ESPI_STATUS_FC_AVAIL_POS)) {
		LOG_INF("FC TX has data");
		/* TODO Issue GET_FC */
	}
	if (espi_status & BIT(ESPI_STATUS_FC_NP_AVAIL_POS)) {
		LOG_INF("FC NP TX has data");
		/* TODO Issue GET_FC_NP */
	}

	return 0;
}

static int wait_espi_chan_ready(struct espi_hc_context *pch, uint16_t cfgid, int timeout_cnt)
{
	uint32_t *pcfg = NULL;
	int ret = 0;

	switch (cfgid) {
	case ESPI_GET_CONFIG_PC_CAP:
		pcfg = &pch->pc_cap_cfg;
		break;
	case ESPI_GET_CONFIG_VW_CAP:
		pcfg = &pch->vw_cap_cfg;
		break;
	case ESPI_GET_CONFIG_OOB_CAP:
		pcfg = &pch->oob_cap_cfg;
		break;
	case ESPI_GET_CONFIG_FC_CAP:
		pcfg = &pch->fc_cap_cfg;
		break;
	default:
		return -EINVAL;
	}

	do {
		ret = espi_hc_ctx_emu_get_config(&hc, cfgid);
		if (ret) {
			LOG_ERR("FAIL: GET_CONFIG %u err (%d)", cfgid, ret);
			return -EIO;
		}
		/* Ready is bit[1] for all channels */
		if (*pcfg & BIT(1)) {
			LOG_INF("Target set Channel Ready = 1");
			return 0;
		}
		k_sleep(K_MSEC(20));
		if (timeout_cnt == 0) {
			break;
		} else if (timeout_cnt > 0) {
			timeout_cnt--;
		}
	} while (1);

	LOG_ERR("TIMEOUT Target did not set Channel Ready to 1");
	return -ETIMEDOUT;
}
