/*
 * Copyright (c) 2026 Microchip Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Host-side `hdglue` bench for the DEC155x desktop glue logic on a DEC1551
 * Target. This Host plays the PCH, the board rails and the
 * PSU (boards/dglue_bench.overlay lists the wiring).
 *
 * Five outputs drive the Target glue inputs, six inputs watch the Target
 * glue outputs. Every input edge is time-stamped in the GPIO interrupt with
 * this board's own clock, independent of the Target's, and printed with the
 * time since the last Host output change.
 *
 *   hdglue pins                  show driven outputs and read inputs
 *   hdglue pin <out> <0|1>       drive one output
 *   hdglue pulse <out> <ms>      invert an output for <ms>, then restore
 *   hdglue log <on|off>          print input edges (default on)
 *   hdglue scen a                scenario A: AC plug-in, G3 -> S5
 *                                (ends with H2: VW channel on, S5 wires)
 *   hdglue scen b                scenario B: power button, S5 -> S0
 *   hdglue scen c                scenario C: shutdown, S0 -> S5
 *   hdglue scen d                scenario D: Deep Sleep, S5 -> DS5 -> S5
 *   hdglue scen e                scenario E: surprise AC loss from S0
 *   hdglue scen f                scenario F: watchdog reset from S5
 *                                (trigger: OOB_RST_WARN VWire)
 *   hdglue vw <wire> <0|1>       send one PCH virtual wire
 *                                (s3 s4 s5 pltrst susstat suswarn oobrst)
 *   hdglue g3                    back to G3 (rails/AC off, eSPI in reset)
 *   hdglue help
 *
 *   outputs: v5 v3 pwrgd slpsus pwrbtn   (V5_ALW_MON, V3_S5, PWRGD_PS,
 *                                         SLP_SUS#, PWRBTN#)
 *   inputs:  DPWROK RSMRST# PWR_GOOD_3V PLTRST_2# PS_ON# SIO_PWRBTN#
 *
 * Levels are ELECTRICAL (1 = high), also for the low-active signals.
 * The "hdglue" prefix is optional. Commands are read by polling the console
 * UART (no Zephyr shell, see vpggl_host.c). Edge lines are held while a
 * command is being typed and printed after Enter.
 */

#ifdef CONFIG_SAMPLE_DGLUE_HOST

#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/printk.h>
#include <zephyr/sys/util.h>

#include "espi_hc_emu.h"
#include "dglue_host.h"

LOG_MODULE_REGISTER(dglue_host, CONFIG_LOG_DEFAULT_LEVEL);

#define USER_NODE DT_PATH(zephyr_user)

BUILD_ASSERT(DT_PROP_LEN(USER_NODE, dglue_out_gpios) == 7,
	     "dglue-out-gpios: V5_ALW_MON V3_S5 PWRGD_PS SLP_SUS# PWRBTN# PWRGD_S0IX SLP_S0#");
BUILD_ASSERT(DT_PROP_LEN(USER_NODE, dglue_in_gpios) == 6,
	     "dglue-in-gpios: DPWROK RSMRST# PWR_GOOD_3V PLTRST_2# PS_ON# SIO_PWRBTN#");

enum { O_V5, O_V3, O_PWRGD, O_SLPSUS, O_PWRBTN, O_PGS0IX, O_SLPS0, O_NUM };
enum { I_DPWROK, I_RSMRST, I_PG3V, I_PLTRST2, I_PSON, I_SIOPB, I_NUM };

static const struct gpio_dt_spec outs[O_NUM] = {
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 0),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 1),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 2),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 3),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 4),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 5),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 6),
};
static const struct gpio_dt_spec ins[I_NUM] = {
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 0),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 1),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 2),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 3),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 4),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 5),
};

static const char *const out_key[O_NUM] = {"v5",     "v3",     "pwrgd", "slpsus",
					   "pwrbtn", "pgs0ix", "slps0"};
static const char *const out_name[O_NUM] = {"V5_ALW_MON", "V3_S5",      "PWRGD_PS", "SLP_SUS#",
					    "PWRBTN#",    "PWRGD_S0IX", "SLP_S0#"};
static const char *const out_tgt[O_NUM] = {"T112", "T046", "T036", "T221",
					   "T023", "T022", "T030"};
static const char *const in_name[I_NUM] = {"DPWROK", "RSMRST#", "PWR_GOOD_3V",
					   "PLTRST_2#", "PS_ON#", "SIO_PWRBTN#"};
static const char *const in_tgt[I_NUM] = {"T106", "T226", "T062", "T125", "T057", "T121"};

/* G3 idle: no AC, rails off, SLP_SUS# asserted, button released (high).
 * Bench model for S0ix: the alternate power path is always good
 * (PWRGD_S0IX high) and the PCH is not idle (SLP_S0# high) unless
 * scenario G moves them.
 */
static const uint8_t out_idle[O_NUM] = {0, 0, 0, 0, 1, 1, 1};
static uint8_t out_lvl[O_NUM];

/* Time of the last Host output change, for "since" deltas on input edges. */
static uint32_t t_out_cyc;
static int t_out_which = -1;

struct edge {
	uint32_t cyc;
	uint32_t out_cyc; /* last Host output change before this edge */
	int8_t out_which;
	uint8_t out_lvl;
	uint8_t in;
	uint8_t lvl;
};
K_MSGQ_DEFINE(edge_q, sizeof(struct edge), 256, 4);
static atomic_t edges_dropped;
static bool log_on = true;

static struct gpio_callback in_cb[I_NUM];
static struct espi_hc_context *hc;
static bool vw_up; /* H2: VW channel enabled, S5 wires sent */
static int64_t t_espi_rst_ms; /* last ESPI_nRESET assert (Target SUSWARN# window) */

/* ESPI_nRESET resets the VWires on both sides: put the Host copy back to
 * the reset values too, or the next PUT_VW of a group resends wires from
 * before the reset (e.g. SLP_S3# = 1 after scenario E, which pulses PS_ON#
 * in the next scenario A).
 */
static void vw_shadow_reset(void)
{
	for (size_t n = 0; n < ESPI_MAX_CT_VW_GROUPS; n++) {
		hc->c2t_vw[n].levels = hc->c2t_vw[n].reset_val;
		hc->c2t_vw[n].valid = 0u;
	}
	for (size_t n = 0; n < ESPI_MAX_TC_VW_GROUPS; n++) {
		hc->t2c_vw[n].levels = hc->t2c_vw[n].reset_val;
		hc->t2c_vw[n].valid = 0u;
	}
}

static void espi_reset_assert(void)
{
	vw_up = false;
	(void)espi_hc_ctx_emu_ctrl(hc, 0);
	vw_shadow_reset();
	t_espi_rst_ms = k_uptime_get();
}

/* Per input: time of the last falling [0] / rising [1] edge, edge counts. */
static volatile uint32_t last_edge_cyc[I_NUM][2];
static atomic_t edge_cnt[I_NUM];

#define out(...) do { printk(__VA_ARGS__); printk("\n"); } while (0)

static void in_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
	uint32_t now = k_cycle_get_32();

	ARG_UNUSED(port);
	for (int i = 0; i < I_NUM; i++) {
		if (cb == &in_cb[i] && (pins & BIT(ins[i].pin))) {
			struct edge e = {.cyc = now, .in = (uint8_t)i,
					 .lvl = (uint8_t)gpio_pin_get_dt(&ins[i]),
					 .out_cyc = t_out_cyc, .out_which = (int8_t)t_out_which,
					 .out_lvl = (t_out_which >= 0) ? out_lvl[t_out_which] : 0u};

			last_edge_cyc[i][e.lvl] = now;
			atomic_inc(&edge_cnt[i]);
			if (k_msgq_put(&edge_q, &e, K_NO_WAIT) != 0) {
				atomic_inc(&edges_dropped);
			}
		}
	}
}

/* Microseconds from a cycle count (wraps after a long run). */
static uint64_t cyc_us(uint32_t cyc)
{
	return k_cyc_to_us_floor64(cyc);
}

static void print_us(uint64_t us)
{
	printk("%u.%03u ms", (unsigned int)(us / 1000u), (unsigned int)(us % 1000u));
}

static void print_edges(void)
{
	struct edge e;

	while (k_msgq_get(&edge_q, &e, K_NO_WAIT) == 0) {
		if (!log_on) {
			continue;
		}
		printk("[edge] t=");
		print_us(cyc_us(e.cyc));
		printk(" %-11s(%s) = %u", in_name[e.in], in_tgt[e.in], e.lvl);
		if (e.out_which >= 0) {
			printk("   +");
			print_us(cyc_us(e.cyc - e.out_cyc));
			printk(" after %s=%u", out_name[e.out_which], e.out_lvl);
		}
		printk("\n");
	}
	if (atomic_get(&edges_dropped) != 0) {
		out("[edge] %d edge(s) dropped (queue full)", (int)atomic_set(&edges_dropped, 0));
	}
}

static int set_out(int o, uint8_t lvl)
{
	int ret = gpio_pin_set_dt(&outs[o], lvl);

	if (ret != 0) {
		out("error: %s: %d", out_name[o], ret);
		return ret;
	}
	t_out_cyc = k_cycle_get_32();
	t_out_which = o;
	out_lvl[o] = lvl;
	printk("[out ] t=");
	print_us(cyc_us(t_out_cyc));
	printk(" %-11s(%s) = %u\n", out_name[o], out_tgt[o], lvl);
	return 0;
}

static int pins_init(void)
{
	int ret;

	for (int i = 0; i < O_NUM; i++) {
		if (!gpio_is_ready_dt(&outs[i])) {
			LOG_ERR("dglue %s GPIO not ready", out_name[i]);
			return -ENODEV;
		}
		ret = gpio_pin_configure_dt(&outs[i], out_idle[i] ? GPIO_OUTPUT_HIGH
								  : GPIO_OUTPUT_LOW);
		if (ret != 0) {
			LOG_ERR("dglue %s configure: %d", out_name[i], ret);
			return ret;
		}
		out_lvl[i] = out_idle[i];
	}
	for (int i = 0; i < I_NUM; i++) {
		if (!gpio_is_ready_dt(&ins[i])) {
			LOG_ERR("dglue %s GPIO not ready", in_name[i]);
			return -ENODEV;
		}
		ret = gpio_pin_configure_dt(&ins[i], GPIO_INPUT);
		if (ret == 0) {
			ret = gpio_pin_interrupt_configure_dt(&ins[i], GPIO_INT_EDGE_BOTH);
		}
		if (ret == 0) {
			gpio_init_callback(&in_cb[i], in_isr, BIT(ins[i].pin));
			ret = gpio_add_callback(ins[i].port, &in_cb[i]);
		}
		if (ret != 0) {
			LOG_ERR("dglue %s input: %d", in_name[i], ret);
			return ret;
		}
	}
	return 0;
}

static int out_index(const char *s)
{
	for (int i = 0; i < O_NUM; i++) {
		if (strcmp(s, out_key[i]) == 0) {
			return i;
		}
	}
	out("error: output must be v5|v3|pwrgd|slpsus|pwrbtn|pgs0ix|slps0");
	return -1;
}

static int level_arg(const char *s)
{
	if (strcmp(s, "0") == 0 || strcmp(s, "1") == 0) {
		return s[0] - '0';
	}
	out("error: level must be 0 or 1");
	return -1;
}

static int cmd_pins(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	out("Host outputs -> Target inputs:");
	for (int i = 0; i < O_NUM; i++) {
		out("  %-7s %-11s -> %s = %u", out_key[i], out_name[i], out_tgt[i], out_lvl[i]);
	}
	out("Target outputs -> Host inputs:");
	for (int i = 0; i < I_NUM; i++) {
		out("  %-11s <- %s = %d", in_name[i], in_tgt[i], gpio_pin_get_dt(&ins[i]));
	}
	return 0;
}

static int cmd_pin(size_t argc, char **argv)
{
	int o = out_index(argv[1]);
	int lvl = level_arg(argv[2]);

	ARG_UNUSED(argc);
	if (o < 0 || lvl < 0) {
		return -EINVAL;
	}
	return set_out(o, (uint8_t)lvl);
}

static int cmd_pulse(size_t argc, char **argv)
{
	int o = out_index(argv[1]);
	long ms = strtol(argv[2], NULL, 0);

	ARG_UNUSED(argc);
	if (o < 0) {
		return -EINVAL;
	}
	if (ms <= 0 || ms > 60000) {
		out("error: pulse length must be 1..60000 ms");
		return -EINVAL;
	}
	uint8_t idle = out_lvl[o];

	(void)set_out(o, (uint8_t)!idle);
	k_msleep((int32_t)ms);
	return set_out(o, idle);
}

static int cmd_log(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	if (strcmp(argv[1], "on") == 0) {
		log_on = true;
	} else if (strcmp(argv[1], "off") == 0) {
		log_on = false;
	} else {
		out("error: log on|off");
		return -EINVAL;
	}
	out("edge log %s", log_on ? "on" : "off");
	return 0;
}

/* ---------------------------------------------------------------------
 * Scenarios (README section 4). The Host plays the board and the PCH:
 *   board: SLP_SUS# high -> S5 rail (V3_S5) up after T_S5_MS
 *   PCH:   DPWROK high -> SLP_SUS# high after T_SLPSUS_MS
 *          RSMRST# high -> eSPI link up (ESPI_nRESET released, GET_CONFIG)
 * ---------------------------------------------------------------------
 */
#define T_SLPSUS_MS 95u /* PCH: SLP_SUS# >= 95 ms after DPWROK */
#define T_S5_MS     10u /* board S5 regulator turn-on */

static unsigned int n_pass;
static unsigned int n_fail;

static uint32_t us_between(uint32_t c0, uint32_t c1)
{
	return (uint32_t)k_cyc_to_us_floor64(c1 - c0);
}

static void check(bool ok, const char *what, uint32_t us, bool show_time)
{
	if (ok) {
		n_pass++;
	} else {
		n_fail++;
	}
	printk("[scen] %s  %s", ok ? "PASS" : "FAIL", what);
	if (show_time) {
		printk(": ");
		print_us(us);
	}
	printk("\n");
}

/* Edge mark: wait_from() only accepts an edge of input i seen after it. */
struct mark {
	int n;
	uint32_t cyc;
};

static struct mark mark_of(int i)
{
	return (struct mark){(int)atomic_get(&edge_cnt[i]), k_cycle_get_32()};
}

/* Wait for input i to reach lvl through an edge after mark m; returns the
 * interrupt edge time, 0 on timeout. A level that was already there (no
 * edge) is not a response from the Target.
 */
static uint32_t wait_from(int i, int lvl, uint32_t timeout_ms, struct mark m)
{
	uint32_t t0 = k_uptime_get_32();

	while (gpio_pin_get_dt(&ins[i]) != lvl || (int)atomic_get(&edge_cnt[i]) == m.n) {
		if (k_uptime_get_32() - t0 >= timeout_ms) {
			return 0u;
		}
		k_msleep(1);
	}
	uint32_t e = last_edge_cyc[i][lvl];

	return ((int32_t)(e - m.cyc) >= 0) ? e : k_cycle_get_32();
}

static uint32_t wait_in(int i, int lvl, uint32_t timeout_ms)
{
	return wait_from(i, lvl, timeout_ms, mark_of(i));
}

static bool at_g3(void)
{
	for (int i = 0; i < O_NUM; i++) {
		if (out_lvl[i] != out_idle[i]) {
			return false;
		}
	}
	return !gpio_pin_get_dt(&ins[I_DPWROK]) && !gpio_pin_get_dt(&ins[I_RSMRST]);
}

static int cmd_g3(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	out("[scen] back to G3: rails off, AC off, eSPI in reset");
	espi_reset_assert();
	(void)set_out(O_PWRGD, 0);
	(void)set_out(O_V3, 0);
	(void)set_out(O_SLPSUS, 0);
	(void)set_out(O_V5, 0);
	(void)set_out(O_PWRBTN, 1);
	(void)set_out(O_PGS0IX, 1);
	(void)set_out(O_SLPS0, 1);
	k_msleep(200);
	print_edges();
	return 0;
}

/* ---------------------------------------------------------------------
 * H2: PCH virtual wires (Controller-to-Target)
 * ---------------------------------------------------------------------
 */
static const struct {
	const char *key;
	const char *name;
	uint8_t idx;
	uint8_t bit;
} vws[] = {
	{"s3", "SLP_S3#", 0x02u, 0u},       {"s4", "SLP_S4#", 0x02u, 1u},
	{"s5", "SLP_S5#", 0x02u, 2u},       {"susstat", "SUS_STAT#", 0x03u, 0u},
	{"pltrst", "PLTRST#", 0x03u, 1u},   {"suswarn", "SUSWARN#", 0x41u, 0u},
	{"oobrst", "OOB_RST_WARN", 0x03u, 2u}, /* scen f: bench WDT trigger */
	{"c10", "HOST_C10", 0x47u, 0u},        /* scen h: S0ix C10 term */
};
enum { VW_S3, VW_S4, VW_S5, VW_SUSSTAT, VW_PLTRST, VW_SUSWARN, VW_OOBRST, VW_C10 };

/* Set one wire and send its host index; returns the cycle count right after
 * the PUT_VW transaction finished (0 on error).
 */
static uint32_t put_vw(int w, uint8_t lvl)
{
	int ret = espi_hc_set_ct_vwire(hc, vws[w].idx, vws[w].bit, lvl);

	if (ret == 0) {
		ret = espi_hc_ctx_emu_put_host_index(hc, vws[w].idx);
	}
	uint32_t t = k_cycle_get_32();

	if (ret != 0) {
		out("[vw  ] PUT_VW %s = %u FAILED (%d)", vws[w].name, lvl, ret);
		return 0u;
	}
	out("[vw  ] PUT_VW %-9s = %u (index 0x%02x bit %u)", vws[w].name, lvl, vws[w].idx,
	    vws[w].bit);
	return t ? t : 1u;
}

/* Enable one eSPI channel: GET_CONFIG, clear clr / set set bits, SET_CONFIG,
 * then poll until the Target sets Channel Ready (bit 1, all channels).
 */
static int chan_on(const char *name, uint16_t cfgid, uint32_t *cap, uint32_t clr, uint32_t set,
		   bool wait_ready)
{
	int ret = espi_hc_ctx_emu_get_config(hc, cfgid);

	if (ret != 0) {
		out("[chan] %s: GET_CONFIG 0x%02x failed (%d)", name, cfgid, ret);
		return ret;
	}
	uint32_t before = *cap;
	uint32_t cfg = (before & ~clr) | set;

	ret = espi_hc_ctx_emu_set_config(hc, cfgid, cfg);
	if (ret != 0) {
		out("[chan] %s: SET_CONFIG 0x%02x = 0x%08x failed (%d)", name, cfgid, cfg, ret);
		return ret;
	}
	if (!wait_ready) {
		(void)espi_hc_ctx_emu_get_config(hc, cfgid);
		out("[chan] %s channel enabled: cap/cfg 0x%08x -> 0x%08x (ready not awaited)", name,
		    before, *cap);
		return 0;
	}
	for (int i = 0; i < 100; i++) {
		ret = espi_hc_ctx_emu_get_config(hc, cfgid);
		if (ret == 0 && (*cap & BIT(1))) {
			out("[chan] %s channel ready: cap/cfg 0x%08x -> 0x%08x", name, before, *cap);
			(void)espi_hc_ctx_get_status(hc);
			return 0;
		}
		k_msleep(1);
	}
	out("[chan] %s channel NOT ready: cap/cfg 0x%08x (wrote 0x%08x)", name, *cap, cfg);
	return -ETIMEDOUT;
}

/* H2: Peripheral channel enable + bus master enable, then VW channel
 * (operating max 8 groups). PC Ready is not awaited: the Target sets it only
 * after PLTRST# is deasserted (espi_mchp_mec5.c, PLTRST# VWire handler).
 */
static int pch_channels_on(void)
{
	int ret = chan_on("PC", ESPI_GET_CONFIG_PC_CAP, &hc->pc_cap_cfg, 0u, BIT(2) | BIT(0),
			  false);

	if (ret == 0) {
		ret = chan_on("VW", ESPI_GET_CONFIG_VW_CAP, &hc->vw_cap_cfg, 0x3fu << 16,
			      (0x08u << 16) | BIT(0), true);
	}
	return ret;
}

/* PCH state in S5 after RSMRST#: sleep wires asserted, PLTRST# asserted. */
static bool vw_send_s5(void)
{
	bool ok = true;

	ok &= put_vw(VW_SUSWARN, 1) != 0u;
	ok &= put_vw(VW_SUSSTAT, 1) != 0u;
	ok &= put_vw(VW_PLTRST, 0) != 0u;
	ok &= put_vw(VW_S5, 0) != 0u;
	ok &= put_vw(VW_S4, 0) != 0u;
	ok &= put_vw(VW_S3, 0) != 0u;
	return ok;
}

static int cmd_vw(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	int lvl = level_arg(argv[2]);

	if (!vw_up) {
		out("error: VW channel not up (run 'hdglue scen a' first)");
		return -EAGAIN;
	}
	for (size_t i = 0; i < ARRAY_SIZE(vws); i++) {
		if (strcmp(argv[1], vws[i].key) == 0 && lvl >= 0) {
			return put_vw((int)i, (uint8_t)lvl) ? 0 : -EIO;
		}
	}
	out("usage: hdglue vw <s3|s4|s5|pltrst|susstat|suswarn|oobrst> <0|1>");
	return -EINVAL;
}

/* Scenario A: AC plug-in, G3 -> S5 (README 4.A) */
static void scen_a(void)
{
	int base[I_NUM];
	uint32_t t_v5, t_dp, t_ss = 0u, t_v3 = 0u, t_rs = 0u;

	n_pass = 0u;
	n_fail = 0u;
	if (!at_g3()) {
		out("[scen] not in G3 - run 'hdglue g3' first (and reset the Target)");
		return;
	}
	for (int i = 0; i < I_NUM; i++) {
		base[i] = (int)atomic_get(&edge_cnt[i]);
	}
	out("[scen] ===== Scenario A: AC plug-in, G3 -> S5 =====");

	/* Start with eSPI in reset, like a PCH before RSMRST#, so the Target
	 * sees a real ESPI_RESET# release later even if an earlier run left
	 * the link up.
	 */
	espi_reset_assert();
	k_msleep(20);

	/* 1. AC in */
	(void)set_out(O_V5, 1);
	t_v5 = t_out_cyc;

	/* 2. Target: DPWROK (FW_DPWROK already set at Target boot) */
	t_dp = wait_in(I_DPWROK, 1, 500u);
	check(t_dp != 0u && us_between(t_v5, t_dp) >= 20000u &&
		      us_between(t_v5, t_dp) <= 100000u,
	      "A1 DPWROK rises 20-100 ms after V5_ALW_MON",
	      t_dp ? us_between(t_v5, t_dp) : 0u, t_dp != 0u);
	if (t_dp == 0u) {
		out("[scen] stop: no DPWROK");
		goto done;
	}

	/* 3. PCH: SLP_SUS# after DPWROK */
	uint32_t el_ms = us_between(t_dp, k_cycle_get_32()) / 1000u;

	if (el_ms < T_SLPSUS_MS) {
		k_msleep((int32_t)(T_SLPSUS_MS - el_ms));
	}
	(void)set_out(O_SLPSUS, 1);
	t_ss = t_out_cyc;
	printk("[scen] info  PCH model: SLP_SUS# high ");
	print_us(us_between(t_dp, t_ss));
	printk(" after DPWROK\n");

	/* 4. Board: S5 rail */
	k_msleep(T_S5_MS);
	(void)set_out(O_V3, 1);
	t_v3 = t_out_cyc;

	/* 5. Target: PCH-on rule -> RSMRST# (glue: >= 20 ms after V3_S5) */
	t_rs = wait_in(I_RSMRST, 1, 1000u);
	check(t_rs != 0u && us_between(t_v3, t_rs) >= 20000u,
	      "A2 RSMRST# rises >= 20 ms after V3_S5",
	      t_rs ? us_between(t_v3, t_rs) : 0u, t_rs != 0u);
	if (t_rs == 0u) {
		out("[scen] stop: no RSMRST#");
		goto done;
	}

	/* 6. Nothing beyond S5 may move */
	k_msleep(50);
	check(gpio_pin_get_dt(&ins[I_PG3V]) == 0 &&
		      (int)atomic_get(&edge_cnt[I_PG3V]) == base[I_PG3V],
	      "A3 PWR_GOOD_3V stays low (S5, no PWRGD_PS)", 0u, false);
	check(gpio_pin_get_dt(&ins[I_PLTRST2]) == 0 &&
		      (int)atomic_get(&edge_cnt[I_PLTRST2]) == base[I_PLTRST2],
	      "A4 PLTRST_2# stays low (PLTRST# asserted)", 0u, false);
	check(gpio_pin_get_dt(&ins[I_PSON]) == 1 &&
		      (int)atomic_get(&edge_cnt[I_PSON]) == base[I_PSON],
	      "A5 PS_ON# stays OFF (Hi-Z, pulled up: SLP_S3# low)", 0u, false);

	/* 7. PCH: eSPI link after RSMRST# */
	out("[scen] PCH: RSMRST# high -> release ESPI_nRESET, GET_CONFIG");
	uint32_t t_e0 = k_cycle_get_32();
	int ret = espi_hc_ctx_emu_ctrl(hc, 1);

	if (hc->version_id == 0u || hc->version_id == 0xffffffffu) {
		/* Seen once: first GET_CONFIG(0x04) after reset release came back
		 * with bits 7:6 of the response byte set (0xc8, CRC error). Retry
		 * once and say so - the first error stays in the log.
		 */
		out("[scen] info  first GET_CONFIG(0x04) failed - retry once");
		ret = espi_hc_ctx_emu_get_config(hc, 0x04u);
		if (ret == 0) {
			ret = espi_hc_ctx_emu_get_config(hc, 0x08u);
		}
	}
	uint32_t t_e1 = k_cycle_get_32();

	printk("[scen] info  eSPI: dev id 0x%08x, global cap 0x%08x (", hc->version_id,
	       hc->global_cap_cfg);
	print_us(us_between(t_e0, t_e1));
	printk(")\n");
	check(ret == 0 && hc->version_id != 0u && hc->version_id != 0xffffffffu,
	      "A6 eSPI link up after RSMRST# (GET_CONFIG answered)", 0u, false);
	if (ret != 0) {
		goto done;
	}

	/* 8. H2: PCH enables the VW channel and sends its S5 wire state */
	out("[scen] PCH: enable PC + VW channels, send S5 wires");
	ret = pch_channels_on();
	vw_up = (ret == 0) && vw_send_s5();
	k_msleep(20);
	check(vw_up && gpio_pin_get_dt(&ins[I_PSON]) == 1 &&
		      (int)atomic_get(&edge_cnt[I_PSON]) == base[I_PSON] &&
		      gpio_pin_get_dt(&ins[I_PLTRST2]) == 0,
	      "A7 PC enabled, VW ready, S5 wires sent; PS_ON# still off (no edge), "
	      "PLTRST_2# low", 0u, false);

done:
	printk("[scen] timeline (Host clock): V5_ALW_MON 0");
	if (t_dp != 0u) {
		printk(" | DPWROK +");
		print_us(us_between(t_v5, t_dp));
	}
	if (t_ss != 0u) {
		printk(" | SLP_SUS# +");
		print_us(us_between(t_v5, t_ss));
	}
	if (t_v3 != 0u) {
		printk(" | V3_S5 +");
		print_us(us_between(t_v5, t_v3));
	}
	if (t_rs != 0u) {
		printk(" | RSMRST# +");
		print_us(us_between(t_v5, t_rs));
	}
	printk("\n[scen] Scenario A RESULT: %u pass, %u fail\n", n_pass, n_fail);
}

/* Scenario B: power button, S5 -> S0 (README 4.B)
 *
 * Host models: user (button held 200 ms), PCH (16 ms PWRBTN# debounce, then
 * SLP_S5#/S4#/S3# high; PLTRST# released 20 ms after PCH_PWROK), PSU
 * (PWR_OK 150 ms after PS_ON#).
 */
#define T_BTN_HOLD_MS  200u
#define T_PCH_PB_MS    16u
#define T_PSU_PWROK_MS 150u
#define T_PLTRST_MS    20u

static void scen_b(void)
{
	uint32_t t_pb, t_sio = 0u, t_s3 = 0u, t_pson = 0u, t_sio_up = 0u;
	uint32_t t_pg = 0u, t_pg3 = 0u, t_plt = 0u, t_plt2 = 0u;

	n_pass = 0u;
	n_fail = 0u;
	if (!vw_up || !gpio_pin_get_dt(&ins[I_RSMRST]) || !gpio_pin_get_dt(&ins[I_PSON]) ||
	    out_lvl[O_PWRGD] != 0u || out_lvl[O_PWRBTN] != 1u) {
		out("[scen] not in S5 with VW up - run 'hdglue g3', reset Target, 'hdglue scen a'");
		return;
	}
	if (!gpio_pin_get_dt(&ins[I_SIOPB])) {
		out("[scen] stop: SIO_PWRBTN# (Host GPIO132) reads LOW before the press - "
		    "check its wiring/pull-up");
		return;
	}
	out("[scen] ===== Scenario B: power button, S5 -> S0 =====");

	struct mark m_sio = mark_of(I_SIOPB);
	struct mark m_pson = mark_of(I_PSON);
	struct mark m_plt2;

	/* 1. User presses the button */
	(void)set_out(O_PWRBTN, 0);
	t_pb = t_out_cyc;

	/* 2. Target: glue debounce -> IRQ -> FW drives SIO_PWRBTN# low */
	t_sio = wait_from(I_SIOPB, 0, T_BTN_HOLD_MS, m_sio);
	m_sio = mark_of(I_SIOPB);
	check(t_sio != 0u && us_between(t_pb, t_sio) >= 15000u &&
		      us_between(t_pb, t_sio) <= 40000u,
	      "B1 SIO_PWRBTN# low 15-40 ms after PWRBTN# (15 ms debounce + FW)",
	      t_sio ? us_between(t_pb, t_sio) : 0u, t_sio != 0u);
	if (t_sio == 0u) {
		(void)set_out(O_PWRBTN, 1);
		out("[scen] stop: no SIO_PWRBTN#");
		goto done;
	}

	/* 3. PCH: wake on PWRBTN#, leave S5 */
	k_msleep(T_PCH_PB_MS);
	(void)put_vw(VW_S5, 1);
	(void)put_vw(VW_S4, 1);
	t_s3 = put_vw(VW_S3, 1);

	/* 4. Target glue: PS_ON# low from SLP_S3# VWire (0x104 = 0x81) */
	t_pson = wait_from(I_PSON, 0, 100u, m_pson);
	check(t_s3 != 0u && t_pson != 0u && (int32_t)(t_pson - t_s3) < (int32_t)k_us_to_cyc_ceil32(10000u),
	      "B2 PS_ON# low within 10 ms of PUT_VW SLP_S3# = 1",
	      (t_pson && t_s3 && (int32_t)(t_pson - t_s3) > 0) ? us_between(t_s3, t_pson) : 0u,
	      t_pson != 0u);
	if (t_pson != 0u && t_s3 != 0u && (int32_t)(t_pson - t_s3) < 0) {
		out("[scen] info  PS_ON# fell during the PUT_VW SLP_S3# transaction (shown as 0)");
	}
	if (t_pson == 0u) {
		(void)set_out(O_PWRBTN, 1);
		out("[scen] stop: no PS_ON#");
		goto done;
	}

	/* 5. User releases the button */
	uint32_t held_ms = us_between(t_pb, k_cycle_get_32()) / 1000u;

	if (held_ms < T_BTN_HOLD_MS) {
		k_msleep((int32_t)(T_BTN_HOLD_MS - held_ms));
	}
	(void)set_out(O_PWRBTN, 1);

	/* 6. Target releases SIO_PWRBTN# (>= 50 ms low and SLP_S3# high) */
	t_sio_up = wait_from(I_SIOPB, 1, 500u, m_sio);
	check(t_sio_up != 0u && us_between(t_sio, t_sio_up) >= 50000u &&
		      (int32_t)(t_sio_up - t_s3) >= 0,
	      "B3 SIO_PWRBTN# low >= 50 ms, released after SLP_S3# VW",
	      t_sio_up ? us_between(t_sio, t_sio_up) : 0u, t_sio_up != 0u);

	/* 7. PSU: PWR_OK after PS_ON# */
	uint32_t el_ms = us_between(t_pson, k_cycle_get_32()) / 1000u;

	if (el_ms < T_PSU_PWROK_MS) {
		k_msleep((int32_t)(T_PSU_PWROK_MS - el_ms));
	}
	(void)set_out(O_PWRGD, 1);
	t_pg = t_out_cyc;

	/* 8. Target glue: PWR_GOOD_3V after the 100-120 ms delay */
	t_pg3 = wait_in(I_PG3V, 1, 500u);
	check(t_pg3 != 0u && us_between(t_pg, t_pg3) >= 100000u &&
		      us_between(t_pg, t_pg3) <= 120000u,
	      "B4 PWR_GOOD_3V rises 100-120 ms after PWRGD_PS",
	      t_pg3 ? us_between(t_pg, t_pg3) : 0u, t_pg3 != 0u);
	check(gpio_pin_get_dt(&ins[I_PLTRST2]) == 0,
	      "B5 PLTRST_2# still low while PLTRST# VWire asserted", 0u, false);
	if (t_pg3 == 0u) {
		out("[scen] stop: no PWR_GOOD_3V");
		goto done;
	}

	/* 9. PCH: release PLTRST# */
	k_msleep(T_PLTRST_MS);
	m_plt2 = mark_of(I_PLTRST2);
	t_plt = put_vw(VW_PLTRST, 1);
	t_plt2 = wait_from(I_PLTRST2, 1, 100u, m_plt2);
	check(t_plt != 0u && t_plt2 != 0u &&
		      (int32_t)(t_plt2 - t_plt) < (int32_t)k_us_to_cyc_ceil32(10000u),
	      "B6 PLTRST_2# follows PLTRST# VWire release within 10 ms",
	      (t_plt2 && t_plt && (int32_t)(t_plt2 - t_plt) > 0) ? us_between(t_plt, t_plt2) : 0u,
	      t_plt2 != 0u);

	/* 10. S0 steady state */
	k_msleep(50);
	check(gpio_pin_get_dt(&ins[I_DPWROK]) == 1 && gpio_pin_get_dt(&ins[I_RSMRST]) == 1 &&
		      gpio_pin_get_dt(&ins[I_PSON]) == 0 && gpio_pin_get_dt(&ins[I_PG3V]) == 1 &&
		      gpio_pin_get_dt(&ins[I_PLTRST2]) == 1 && gpio_pin_get_dt(&ins[I_SIOPB]) == 1,
	      "B7 S0: DPWROK RSMRST# PWR_GOOD_3V PLTRST_2# SIO_PWRBTN# high, PS_ON# low", 0u,
	      false);

done:
	printk("[scen] timeline (Host clock): PWRBTN# 0");
	if (t_sio) {
		printk(" | SIO_PWRBTN# low +");
		print_us(us_between(t_pb, t_sio));
	}
	if (t_s3) {
		printk(" | SLP_S3# VW +");
		print_us(us_between(t_pb, t_s3));
	}
	if (t_pson) {
		printk(" | PS_ON# low +");
		print_us(us_between(t_pb, t_pson));
	}
	if (t_sio_up) {
		printk(" | SIO_PWRBTN# high +");
		print_us(us_between(t_pb, t_sio_up));
	}
	if (t_pg) {
		printk(" | PWRGD_PS +");
		print_us(us_between(t_pb, t_pg));
	}
	if (t_pg3) {
		printk(" | PWR_GOOD_3V +");
		print_us(us_between(t_pb, t_pg3));
	}
	if (t_plt2) {
		printk(" | PLTRST_2# +");
		print_us(us_between(t_pb, t_plt2));
	}
	printk("\n[scen] Scenario B RESULT: %u pass, %u fail\n", n_pass, n_fail);
}

/* ---------------------------------------------------------------------
 * Scenario C: shutdown, S0 -> S5
 * PCH: PLTRST# low, SLP_S3# low, then SLP_S4#/SLP_S5# low. Board PSU:
 * PWR_OK low a little after PS_ON# goes off.
 * ---------------------------------------------------------------------
 */
#define T_SHUT_S3_MS 20u  /* PCH: PLTRST# assert -> SLP_S3# assert */
#define T_PSU_OFF_MS 10u  /* PSU: PS_ON# off -> PWR_OK low */
#define T_GLITCH_MS  150u /* watch beyond the 100-120 ms PWR_GOOD_3V delay */

/* Time from t_ref to t in us, 0 if t came first (edge during the PUT_VW). */
static uint32_t dt_us(uint32_t t_ref, uint32_t t)
{
	return (t_ref && t && (int32_t)(t - t_ref) > 0) ? us_between(t_ref, t) : 0u;
}

static bool within(uint32_t t_ref, uint32_t t, uint32_t us)
{
	return t_ref != 0u && t != 0u && (int32_t)(t - t_ref) < (int32_t)k_us_to_cyc_ceil32(us);
}

static void during_put(uint32_t t_ref, uint32_t t, const char *sig, const char *vw)
{
	if (t_ref != 0u && t != 0u && (int32_t)(t - t_ref) < 0) {
		out("[scen] info  %s changed during the PUT_VW %s transaction (shown as 0)", sig,
		    vw);
	}
}

static void scen_c(void)
{
	uint32_t t_plt, t_plt2, t_s3, t_pg3, t_pson, t_pgoff = 0u;

	n_pass = 0u;
	n_fail = 0u;
	if (!vw_up || out_lvl[O_PWRGD] != 1u || !gpio_pin_get_dt(&ins[I_PG3V]) ||
	    !gpio_pin_get_dt(&ins[I_PLTRST2]) || gpio_pin_get_dt(&ins[I_PSON])) {
		out("[scen] not in S0 - run 'hdglue scen b' first");
		return;
	}
	out("[scen] ===== Scenario C: shutdown, S0 -> S5 =====");

	struct mark m_plt2 = mark_of(I_PLTRST2);
	struct mark m_pg3 = mark_of(I_PG3V);
	struct mark m_pson = mark_of(I_PSON);

	/* 1. PCH asserts PLTRST# */
	t_plt = put_vw(VW_PLTRST, 0);
	t_plt2 = wait_from(I_PLTRST2, 0, 100u, m_plt2);
	check(within(t_plt, t_plt2, 10000u),
	      "C1 PLTRST_2# follows PLTRST# VWire assert within 10 ms",
	      dt_us(t_plt, t_plt2), t_plt2 != 0u);
	during_put(t_plt, t_plt2, "PLTRST_2#", "PLTRST#");

	/* 2. Still SLP_S3# high: PWR_GOOD_3V and PS_ON# must not move */
	k_msleep(T_SHUT_S3_MS);
	check(gpio_pin_get_dt(&ins[I_PG3V]) == 1 && gpio_pin_get_dt(&ins[I_PSON]) == 0 &&
		      atomic_get(&edge_cnt[I_PG3V]) == m_pg3.n &&
		      atomic_get(&edge_cnt[I_PSON]) == m_pson.n,
	      "C2 PWR_GOOD_3V high and PS_ON# on while SLP_S3# still high", 0u, false);

	/* 3. PCH drops SLP_S3#: glue drops PWR_GOOD_3V and turns PS_ON# off */
	t_s3 = put_vw(VW_S3, 0);
	t_pg3 = wait_from(I_PG3V, 0, 100u, m_pg3);
	check(within(t_s3, t_pg3, 10000u),
	      "C3 PWR_GOOD_3V falls within 10 ms of SLP_S3# = 0, no delay",
	      dt_us(t_s3, t_pg3), t_pg3 != 0u);
	during_put(t_s3, t_pg3, "PWR_GOOD_3V", "SLP_S3#");
	t_pson = wait_from(I_PSON, 1, 100u, m_pson);
	check(within(t_s3, t_pson, 10000u),
	      "C4 PS_ON# off within 10 ms of SLP_S3# = 0", dt_us(t_s3, t_pson),
	      t_pson != 0u);
	during_put(t_s3, t_pson, "PS_ON#", "SLP_S3#");
	(void)put_vw(VW_S4, 0);
	(void)put_vw(VW_S5, 0);

	/* 4. PSU off: PWR_OK falls; nothing may come back up */
	m_pg3 = mark_of(I_PG3V);
	m_plt2 = mark_of(I_PLTRST2);
	m_pson = mark_of(I_PSON);
	if (t_pson != 0u) {
		uint32_t el_ms = us_between(t_pson, k_cycle_get_32()) / 1000u;

		if (el_ms < T_PSU_OFF_MS) {
			k_msleep((int32_t)(T_PSU_OFF_MS - el_ms));
		}
	}
	(void)set_out(O_PWRGD, 0);
	t_pgoff = t_out_cyc;
	k_msleep(T_GLITCH_MS);
	check(atomic_get(&edge_cnt[I_PG3V]) == m_pg3.n &&
		      atomic_get(&edge_cnt[I_PLTRST2]) == m_plt2.n &&
		      atomic_get(&edge_cnt[I_PSON]) == m_pson.n,
	      "C5 no PWR_GOOD_3V / PLTRST_2# / PS_ON# edge for 150 ms after PWRGD_PS falls", 0u,
	      false);

	/* 5. S5 steady state */
	check(gpio_pin_get_dt(&ins[I_DPWROK]) == 1 && gpio_pin_get_dt(&ins[I_RSMRST]) == 1 &&
		      gpio_pin_get_dt(&ins[I_PSON]) == 1 && gpio_pin_get_dt(&ins[I_PG3V]) == 0 &&
		      gpio_pin_get_dt(&ins[I_PLTRST2]) == 0 && gpio_pin_get_dt(&ins[I_SIOPB]) == 1,
	      "C6 S5: DPWROK RSMRST# high, PWR_GOOD_3V PLTRST_2# low, PS_ON# off, SIO_PWRBTN# high",
	      0u, false);
	out("[scen] >>> Target should print 'PWRGD_STATE low: PWR_STATE not available (-134)' "
	    "(SLP_S3# from the VWire: no PWR_STATE)");

	printk("[scen] timeline (Host clock): PLTRST# VW 0");
	if (t_plt2) {
		printk(" | PLTRST_2# low +");
		print_us(dt_us(t_plt, t_plt2));
	}
	if (t_s3) {
		printk(" | SLP_S3# VW +");
		print_us(dt_us(t_plt, t_s3));
	}
	if (t_pg3) {
		printk(" | PWR_GOOD_3V low +");
		print_us(dt_us(t_plt, t_pg3));
	}
	if (t_pson) {
		printk(" | PS_ON# off +");
		print_us(dt_us(t_plt, t_pson));
	}
	if (t_pgoff) {
		printk(" | PWRGD_PS low +");
		print_us(dt_us(t_plt, t_pgoff));
	}
	printk("\n[scen] Scenario C RESULT: %u pass, %u fail\n", n_pass, n_fail);
}

/* ---------------------------------------------------------------------
 * Scenario D: Deep Sleep, S5 -> DS5 -> S5 (README 4.D)
 * PCH: SUSWARN# low, waits for SUSACK#, SLP_SUS# low (DS5), eSPI reset with
 * RSMRST#. Wake: SLP_SUS# high, link up again after RSMRST#, SUSWARN# high.
 * Board: S5 rail (V3_S5) off after RSMRST# low and back after SLP_SUS# high
 * (an EC rail enable in the reference firmware - not wired on the bench).
 * ---------------------------------------------------------------------
 */
#define T_SUSWARN_SKIP_MS 7500u /* Target ignores SUSWARN# 7 s after eSPI reset */
#define T_PCH_SUS_MS      5u    /* PCH: SUSACK# -> SLP_SUS# low */
#define T_RAIL_MS         10u   /* board: S5 rail off / on */
#define T_DS5_MS          500u  /* time spent in DS5 */
#define VW_TC_SUSACK_IDX  0x40u /* SUSACK# = host index 40h bit 0 */

/* Read a Target-to-Controller wire: GET_STATUS, GET_VWIRE when the Target
 * has wires available, then the Host's copy of the group.
 */
static int tc_vw_get(uint8_t idx, uint8_t bit, uint8_t *lvl)
{
	/* get_vws stores every group the Target returns (up to 64) */
	static struct espi_hc_vw buf[64];
	struct espi_hc_vw g = {0};
	uint8_t n = 0u;
	int ret = espi_hc_ctx_get_status(hc);

	if (ret == 0 && (hc->pkt_status & BIT(ESPI_STATUS_VW_AVAIL_POS))) {
		ret = espi_hc_ctx_emu_get_vws(hc, buf, ARRAY_SIZE(buf), &n);
		if (ret == 0) {
			for (uint8_t i = 0u; i < n; i++) {
				out("[tcvw] GET_VWIRE group %u/%u: index 0x%02x levels 0x%x valid 0x%x",
				    i + 1u, n, buf[i].host_index, buf[i].levels, buf[i].valid);
			}
			/* -ESRCH = a group the Host does not track; the rest is stored */
			ret = espi_hc_ctx_emu_update_t2c_vw(hc, buf, n);
			if (ret == -ESRCH) {
				ret = 0;
			}
		}
	}
	if (ret == 0) {
		ret = espi_hc_get_vw_group_data(hc, idx, &g);
	}
	if (ret == 0) {
		*lvl = (g.levels >> bit) & 1u;
	}
	return ret;
}

/* Poll SUSACK# until it reads lvl; returns the cycle count, 0 on timeout. */
static uint32_t wait_susack(uint8_t lvl, uint32_t timeout_ms)
{
	uint32_t t0 = k_uptime_get_32();
	uint8_t v = 0xffu;

	do {
		if (tc_vw_get(VW_TC_SUSACK_IDX, 0u, &v) == 0 && v == lvl) {
			return k_cycle_get_32();
		}
		k_msleep(1);
	} while (k_uptime_get_32() - t0 < timeout_ms);
	return 0u;
}

/* PCH after RSMRST#: release ESPI_nRESET, GET_CONFIG, channels, S5 wires. */
static int pch_link_up(void)
{
	int ret = espi_hc_ctx_emu_ctrl(hc, 1);

	if (hc->version_id == 0u || hc->version_id == 0xffffffffu) {
		out("[scen] info  first GET_CONFIG(0x04) failed - retry once");
		ret = espi_hc_ctx_emu_get_config(hc, 0x04u);
		if (ret == 0) {
			ret = espi_hc_ctx_emu_get_config(hc, 0x08u);
		}
	}
	if (ret == 0 && (hc->version_id == 0u || hc->version_id == 0xffffffffu)) {
		ret = -EIO;
	}
	if (ret == 0) {
		ret = pch_channels_on();
	}
	vw_up = (ret == 0) && vw_send_s5();
	return vw_up ? 0 : (ret ? ret : -EIO);
}

static void scen_d(void)
{
	uint32_t t_sw = 0u, t_ack = 0u, t_ss = 0u, t_rs = 0u, t_v3off = 0u;
	uint32_t t_wake = 0u, t_v3 = 0u, t_rs2 = 0u, t_ack2 = 0u;
	uint8_t v = 0xffu;

	n_pass = 0u;
	n_fail = 0u;
	if (!vw_up || !gpio_pin_get_dt(&ins[I_RSMRST]) || out_lvl[O_PWRGD] != 0u ||
	    out_lvl[O_SLPSUS] != 1u || out_lvl[O_V3] != 1u || !gpio_pin_get_dt(&ins[I_PSON])) {
		out("[scen] not in S5 with VW up - run 'hdglue scen a' (or 'scen c' from S0)");
		return;
	}
	out("[scen] ===== Scenario D: Deep Sleep, S5 -> DS5 -> S5 =====");

	int64_t since = k_uptime_get() - t_espi_rst_ms;

	if (since < T_SUSWARN_SKIP_MS) {
		out("[scen] info  waiting %u ms: Target ignores SUSWARN# for 7 s after eSPI reset",
		    (unsigned int)(T_SUSWARN_SKIP_MS - since));
		k_msleep((int32_t)(T_SUSWARN_SKIP_MS - since));
	}

	/* 0. S5: Target answered SUSWARN# = 1 with SUSACK# = 1 */
	check(tc_vw_get(VW_TC_SUSACK_IDX, 0u, &v) == 0 && v == 1u,
	      "D0 S5: SUSACK# = 1 (Target answered SUSWARN# = 1)", 0u, false);
	if (v != 1u) {
		out("[scen] stop: SUSACK# reads %u", v);
		goto done;
	}

	struct mark m_rs = mark_of(I_RSMRST);
	struct mark m_dp = mark_of(I_DPWROK);

	/* 1. PCH requests Deep Sleep */
	t_sw = put_vw(VW_SUSWARN, 0);
	t_ack = wait_susack(0u, 1000u);
	check(t_sw != 0u && t_ack != 0u,
	      "D1 SUSACK# = 0 after SUSWARN# = 0 (Deep Sleep entry)", dt_us(t_sw, t_ack),
	      t_ack != 0u);
	if (t_ack == 0u) {
		out("[scen] stop: no SUSACK#");
		goto done;
	}

	/* 2. PCH enters DS5: SLP_SUS# low -> glue drops RSMRST# */
	k_msleep(T_PCH_SUS_MS);
	(void)set_out(O_SLPSUS, 0);
	t_ss = t_out_cyc;
	t_rs = wait_from(I_RSMRST, 0, 100u, m_rs);
	check(within(t_ss, t_rs, 1000u),
	      "D2 RSMRST# falls within 1 ms of SLP_SUS# low, in hardware",
	      dt_us(t_ss, t_rs), t_rs != 0u);
	if (t_rs == 0u) {
		out("[scen] stop: RSMRST# did not fall");
		goto done;
	}

	/* PCH primary well off: eSPI in reset. Board: S5 rail off. */
	espi_reset_assert();
	k_msleep(T_RAIL_MS);
	(void)set_out(O_V3, 0);
	t_v3off = t_out_cyc;
	m_rs = mark_of(I_RSMRST);
	k_msleep(T_DS5_MS);
	check(gpio_pin_get_dt(&ins[I_DPWROK]) == 1 &&
		      atomic_get(&edge_cnt[I_DPWROK]) == m_dp.n &&
		      gpio_pin_get_dt(&ins[I_RSMRST]) == 0 &&
		      atomic_get(&edge_cnt[I_RSMRST]) == m_rs.n &&
		      gpio_pin_get_dt(&ins[I_PG3V]) == 0 && gpio_pin_get_dt(&ins[I_PLTRST2]) == 0 &&
		      gpio_pin_get_dt(&ins[I_PSON]) == 1,
	      "D3 DS5 (500 ms): DPWROK stays high, RSMRST# low, PWR_GOOD_3V PLTRST_2# low, "
	      "PS_ON# off", 0u, false);

	/* 3. Wake: PCH raises SLP_SUS#; RSMRST# must wait for the S5 rail */
	(void)set_out(O_SLPSUS, 1);
	t_wake = t_out_cyc;
	k_msleep(T_RAIL_MS);
	check(gpio_pin_get_dt(&ins[I_RSMRST]) == 0 && atomic_get(&edge_cnt[I_RSMRST]) == m_rs.n,
	      "D4 RSMRST# stays low after SLP_SUS# high while V3_S5 is off", 0u, false);
	(void)set_out(O_V3, 1);
	t_v3 = t_out_cyc;
	t_rs2 = wait_from(I_RSMRST, 1, 500u, m_rs);
	check(t_rs2 != 0u && us_between(t_v3, t_rs2) >= 20000u &&
		      us_between(t_v3, t_rs2) <= 100000u,
	      "D5 RSMRST# rises 20-100 ms after V3_S5 (FW_RESUME_RST set again)",
	      t_rs2 ? us_between(t_v3, t_rs2) : 0u, t_rs2 != 0u);
	if (t_rs2 == 0u) {
		out("[scen] stop: no RSMRST#");
		goto done;
	}

	/* 4. PCH: link up again, S5 wires incl. SUSWARN# = 1 */
	check(pch_link_up() == 0, "D6 eSPI link up again after RSMRST# (GET_CONFIG, VW, S5 wires)",
	      0u, false);
	if (!vw_up) {
		goto done;
	}
	t_ack2 = wait_susack(1u, 1000u);
	check(t_ack2 != 0u, "D7 SUSACK# = 1 again after SUSWARN# = 1 (PchSUSACKUpdate)", 0u,
	      false);
	k_msleep(20);
	check(gpio_pin_get_dt(&ins[I_DPWROK]) == 1 && gpio_pin_get_dt(&ins[I_RSMRST]) == 1 &&
		      gpio_pin_get_dt(&ins[I_PG3V]) == 0 && gpio_pin_get_dt(&ins[I_PLTRST2]) == 0 &&
		      gpio_pin_get_dt(&ins[I_PSON]) == 1 && gpio_pin_get_dt(&ins[I_SIOPB]) == 1,
	      "D8 back in S5: DPWROK RSMRST# high, PWR_GOOD_3V PLTRST_2# low, PS_ON# off", 0u,
	      false);

done:
	printk("[scen] timeline (Host clock): SUSWARN# VW 0");
	if (t_ack) {
		printk(" | SUSACK# 0 +");
		print_us(dt_us(t_sw, t_ack));
	}
	if (t_ss) {
		printk(" | SLP_SUS# low +");
		print_us(dt_us(t_sw, t_ss));
	}
	if (t_rs) {
		printk(" | RSMRST# low +");
		print_us(dt_us(t_sw, t_rs));
	}
	if (t_v3off) {
		printk(" | V3_S5 off +");
		print_us(dt_us(t_sw, t_v3off));
	}
	if (t_wake) {
		printk(" | SLP_SUS# high +");
		print_us(dt_us(t_sw, t_wake));
	}
	if (t_v3) {
		printk(" | V3_S5 on +");
		print_us(dt_us(t_sw, t_v3));
	}
	if (t_rs2) {
		printk(" | RSMRST# high +");
		print_us(dt_us(t_sw, t_rs2));
	}
	printk("\n[scen] Scenario D RESULT: %u pass, %u fail\n", n_pass, n_fail);
}

/* ---------------------------------------------------------------------
 * Scenario E: surprise AC loss from S0 (README 4.E)
 * Board: V5_ALW_MON drops; PSU holds PWR_OK 16 ms; S5 rail and the PCH
 * DSW well (SLP_SUS#) decay after that. PCH: RSMRST# low resets it, so it
 * asserts ESPI_RESET#. The Target's VTR stays on (EVB supply): the final
 * VTR collapse (E6) is not on this bench.
 * ---------------------------------------------------------------------
 */
#define T_HOLDUP_MS 16u /* PSU hold-up after AC loss */
#define T_DECAY_MS  20u /* S5 rail / DSW well decay after PWR_OK */

static void scen_e(void)
{
	uint32_t t_v5, t_dp, t_rs, t_pg3, t_pson, t_plt2 = 0u, t_pgoff = 0u;

	n_pass = 0u;
	n_fail = 0u;
	if (!vw_up || out_lvl[O_PWRGD] != 1u || !gpio_pin_get_dt(&ins[I_PG3V]) ||
	    !gpio_pin_get_dt(&ins[I_PLTRST2]) || gpio_pin_get_dt(&ins[I_PSON])) {
		out("[scen] not in S0 - run 'hdglue scen b' first");
		return;
	}
	out("[scen] ===== Scenario E: surprise AC loss from S0 =====");

	struct mark m_dp = mark_of(I_DPWROK);
	struct mark m_rs = mark_of(I_RSMRST);
	struct mark m_pg3 = mark_of(I_PG3V);
	struct mark m_pson = mark_of(I_PSON);
	struct mark m_plt2 = mark_of(I_PLTRST2);

	/* 1. AC lost */
	(void)set_out(O_V5, 0);
	t_v5 = t_out_cyc;

	/* 2. Glue, no firmware: DPWROK, RSMRST#, PWR_GOOD_3V, PS_ON# */
	t_dp = wait_from(I_DPWROK, 0, 100u, m_dp);
	t_rs = wait_from(I_RSMRST, 0, 100u, m_rs);
	t_pg3 = wait_from(I_PG3V, 0, 100u, m_pg3);
	t_pson = wait_from(I_PSON, 1, 100u, m_pson);

	/* 3. PCH: in reset with RSMRST# -> ESPI_RESET# (before any printing,
	 * so the PCH timing is not stretched by the UART)
	 */
	espi_reset_assert();
	uint32_t t_erst = k_cycle_get_32();

	check(within(t_v5, t_dp, 1000u),
	      "E1 DPWROK falls within 1 ms of V5_ALW_MON low (~100 ns)",
	      dt_us(t_v5, t_dp), t_dp != 0u);
	check(within(t_v5, t_rs, 1000u), "E2 RSMRST# falls within 1 ms (DPWROK low)",
	      dt_us(t_v5, t_rs), t_rs != 0u);
	check(within(t_v5, t_pg3, 1000u),
	      "E3 PWR_GOOD_3V falls within 1 ms (before RSMRST#)",
	      dt_us(t_v5, t_pg3), t_pg3 != 0u);
	if (t_pg3 && t_rs) {
		printk("[scen] info  PWR_GOOD_3V vs RSMRST# on the Host clock: %s (30 us "
		       "resolution - the 1 ns order needs a scope)\n",
		       t_pg3 == t_rs ? "same edge time" :
		       ((int32_t)(t_rs - t_pg3) > 0 ? "PWR_GOOD_3V first" : "RSMRST# first"));
	}
	check(within(t_v5, t_pson, 1000u), "E4 PS_ON# off within 1 ms (RSMRST# low)",
	      dt_us(t_v5, t_pson), t_pson != 0u);

	printk("[scen] PCH model: RSMRST# low -> ESPI_nRESET asserted +");
	print_us(dt_us(t_v5, t_erst));
	printk(" after V5_ALW_MON (VWires to reset values)\n");
	k_msleep(5);
	if (atomic_get(&edge_cnt[I_PLTRST2]) != m_plt2.n) {
		t_plt2 = last_edge_cyc[I_PLTRST2][0];
		printk("[scen] info  PLTRST_2# fell before PWRGD_PS: +");
		print_us(dt_us(t_v5, t_plt2));
		printk(" after V5_ALW_MON\n");
	}

	/* 4. PSU hold-up ends */
	uint32_t el_ms = us_between(t_v5, k_cycle_get_32()) / 1000u;

	if (el_ms < T_HOLDUP_MS) {
		k_msleep((int32_t)(T_HOLDUP_MS - el_ms));
	}
	(void)set_out(O_PWRGD, 0);
	t_pgoff = t_out_cyc;
	if (t_plt2 == 0u) {
		t_plt2 = wait_from(I_PLTRST2, 0, 100u, m_plt2);
	}
	check(t_plt2 != 0u && gpio_pin_get_dt(&ins[I_PLTRST2]) == 0,
	      "E5 PLTRST_2# low by the end of the PSU hold-up", dt_us(t_v5, t_plt2),
	      t_plt2 != 0u);

	/* 5. Rails decay; nothing may come back */
	k_msleep(T_DECAY_MS);
	(void)set_out(O_V3, 0);
	(void)set_out(O_SLPSUS, 0);
	m_dp = mark_of(I_DPWROK);
	m_rs = mark_of(I_RSMRST);
	m_pg3 = mark_of(I_PG3V);
	m_pson = mark_of(I_PSON);
	m_plt2 = mark_of(I_PLTRST2);
	k_msleep(150);
	check(atomic_get(&edge_cnt[I_DPWROK]) == m_dp.n &&
		      atomic_get(&edge_cnt[I_RSMRST]) == m_rs.n &&
		      atomic_get(&edge_cnt[I_PG3V]) == m_pg3.n &&
		      atomic_get(&edge_cnt[I_PSON]) == m_pson.n &&
		      atomic_get(&edge_cnt[I_PLTRST2]) == m_plt2.n &&
		      gpio_pin_get_dt(&ins[I_DPWROK]) == 0 && gpio_pin_get_dt(&ins[I_RSMRST]) == 0 &&
		      gpio_pin_get_dt(&ins[I_PG3V]) == 0 && gpio_pin_get_dt(&ins[I_PLTRST2]) == 0 &&
		      gpio_pin_get_dt(&ins[I_PSON]) == 1,
	      "E6 G3 (EC VTR still on): all glue outputs low / PS_ON# off, no edge for 150 ms",
	      0u, false);
	out("[scen] >>> Target should print 'PWRGD_STATE low: PWR_STATE not available (-134)' "
	    "(SLP_S3# from the VWire: no PWR_STATE)");
	out("[scen] >>> next run: 'hdglue scen a' (Host outputs are back at G3)");

	printk("[scen] timeline (Host clock): V5_ALW_MON 0");
	if (t_dp) {
		printk(" | DPWROK low +");
		print_us(dt_us(t_v5, t_dp));
	}
	if (t_rs) {
		printk(" | RSMRST# low +");
		print_us(dt_us(t_v5, t_rs));
	}
	if (t_pg3) {
		printk(" | PWR_GOOD_3V low +");
		print_us(dt_us(t_v5, t_pg3));
	}
	if (t_pson) {
		printk(" | PS_ON# off +");
		print_us(dt_us(t_v5, t_pson));
	}
	if (t_plt2) {
		printk(" | PLTRST_2# low +");
		print_us(dt_us(t_v5, t_plt2));
	}
	if (t_pgoff) {
		printk(" | PWRGD_PS low +");
		print_us(dt_us(t_v5, t_pgoff));
	}
	printk("\n[scen] Scenario E RESULT: %u pass, %u fail\n", n_pass, n_fail);
}

/* ---------------------------------------------------------------------
 * Scenario F: watchdog reset from S5 (README 4.F)
 * Target watchdog handler: RSMRST# = 0, DPWROK = 0, 100 ms, chip reset;
 * the boot path sets the glue up again. Bench trigger: PUT_VW
 * OOB_RST_WARN = 1 makes the Target firmware hang; its watchdog (1 s)
 * runs the handler. A debug-session Target build (DGLUE_WDT_REAL=0) runs
 * it at once, without a chip reset. PCH: RSMRST# low -> eSPI reset;
 * DPWROK low -> DSW reset, SLP_SUS# low. Board: S5 rail follows SLP_SUS#.
 * Then the PCH repeats scenario A from DPWROK on.
 * ---------------------------------------------------------------------
 */
#define T_BOOT_MAX_MS 3000u /* Target reboot + glue init */
#define T_WDT_MAX_MS  1500u /* trigger -> watchdog handler (Target: 1 s timeout) */

static void scen_f(void)
{
	uint32_t t_trig, t_rs = 0u, t_dp = 0u, t_dp2 = 0u, t_ss = 0u, t_v3 = 0u, t_rs2 = 0u;

	n_pass = 0u;
	n_fail = 0u;
	if (!vw_up || !gpio_pin_get_dt(&ins[I_RSMRST]) || !gpio_pin_get_dt(&ins[I_DPWROK]) ||
	    out_lvl[O_PWRGD] != 0u || !gpio_pin_get_dt(&ins[I_PSON])) {
		out("[scen] not in S5 with VW up - run 'hdglue scen a' (or 'scen c' from S0)");
		return;
	}
	out("[scen] ===== Scenario F: watchdog reset from S5 =====");

	struct mark m_rs = mark_of(I_RSMRST);
	struct mark m_dp = mark_of(I_DPWROK);
	struct mark m_pg3 = mark_of(I_PG3V);
	struct mark m_plt2 = mark_of(I_PLTRST2);
	struct mark m_pson = mark_of(I_PSON);

	/* 1. Bench trigger: the Target firmware hangs, its watchdog interrupt
	 * runs the handler (debug-session build: the handler runs at once).
	 */
	t_trig = put_vw(VW_OOBRST, 1);
	t_rs = wait_from(I_RSMRST, 0, T_WDT_MAX_MS, m_rs);
	t_dp = wait_from(I_DPWROK, 0, 200u, m_dp);
	if (t_rs) {
		espi_reset_assert(); /* PCH: RSMRST# low */
	}
	if (t_dp) {
		(void)set_out(O_SLPSUS, 0); /* PCH: DSW reset */
		t_ss = t_out_cyc;
		k_msleep(T_S5_MS);
		(void)set_out(O_V3, 0); /* board: S5 rail follows SLP_SUS# */
	}
	(void)espi_hc_set_ct_vwire(hc, 0x03u, 2u, 0u); /* trigger is reset with eSPI */
	check(t_rs != 0u && dt_us(t_trig, t_rs) < T_WDT_MAX_MS * 1000u,
	      "F1 RSMRST# falls within 1.5 s (watchdog handler: FW_RESUME_RST = 0)",
	      dt_us(t_trig, t_rs), t_rs != 0u);
	check(t_dp != 0u && t_rs != 0u &&
		      us_between(MIN(t_dp, t_rs), MAX(t_dp, t_rs)) < 1000u,
	      "F2 DPWROK falls with RSMRST# (FW_DPWROK = 0), within 1 ms",
	      dt_us(t_trig, t_dp), t_dp != 0u);
	if (t_dp && t_rs) {
		printk("[scen] info  FW writes RSMRST# then DPWROK ns apart; the Host saw %s "
		       "(30 us ticks, both IRQs pending together - order not resolvable)\n",
		       t_dp == t_rs ? "the same tick" :
		       ((int32_t)(t_rs - t_dp) > 0 ? "DPWROK first" : "RSMRST# first"));
	}
	if (t_dp == 0u) {
		out("[scen] stop: DPWROK did not fall");
		goto done;
	}

	/* 2. Target: 100 ms, chip reset, boot, glue setup: DPWROK up */
	m_dp = mark_of(I_DPWROK);
	t_dp2 = wait_from(I_DPWROK, 1, T_BOOT_MAX_MS, m_dp);
	check(t_dp2 != 0u && us_between(t_dp, t_dp2) >= 100000u,
	      "F3 DPWROK low >= 100 ms (handler delay + chip reset + boot), then back",
	      t_dp2 ? us_between(t_dp, t_dp2) : 0u, t_dp2 != 0u);
	if (t_dp2 == 0u) {
		out("[scen] stop: DPWROK did not come back (Target rebooted?)");
		goto done;
	}
	printk("[scen] info  DPWROK edges while low: %d (1 = clean, more = pin floated in "
	       "chip reset)\n", (int)atomic_get(&edge_cnt[I_DPWROK]) - m_dp.n);

	/* 3. PCH / board: scenario A from DPWROK on */
	m_rs = mark_of(I_RSMRST);
	uint32_t el_ms = us_between(t_dp2, k_cycle_get_32()) / 1000u;

	if (el_ms < T_SLPSUS_MS) {
		k_msleep((int32_t)(T_SLPSUS_MS - el_ms));
	}
	(void)set_out(O_SLPSUS, 1);
	k_msleep(T_S5_MS);
	(void)set_out(O_V3, 1);
	t_v3 = t_out_cyc;
	t_rs2 = wait_from(I_RSMRST, 1, 1000u, m_rs);
	check(t_rs2 != 0u && us_between(t_v3, t_rs2) >= 20000u,
	      "F4 RSMRST# rises >= 20 ms after V3_S5 again (PCH-on rule after reboot)",
	      t_rs2 ? us_between(t_v3, t_rs2) : 0u, t_rs2 != 0u);
	if (t_rs2 == 0u) {
		goto done;
	}
	check(pch_link_up() == 0, "F5 eSPI link up again after RSMRST# (GET_CONFIG, VW, S5 wires)",
	      0u, false);

	/* 4. Nothing beyond S5 moved through the reset */
	k_msleep(20);
	check(atomic_get(&edge_cnt[I_PG3V]) == m_pg3.n &&
		      atomic_get(&edge_cnt[I_PLTRST2]) == m_plt2.n &&
		      atomic_get(&edge_cnt[I_PSON]) == m_pson.n &&
		      gpio_pin_get_dt(&ins[I_PG3V]) == 0 && gpio_pin_get_dt(&ins[I_PLTRST2]) == 0 &&
		      gpio_pin_get_dt(&ins[I_PSON]) == 1,
	      "F6 PWR_GOOD_3V, PLTRST_2# low and PS_ON# off through the reset (no edge)", 0u,
	      false);
	out("[scen] >>> Target: check the new boot banner and its 'glue before init' line");

done:
	printk("[scen] timeline (Host clock): trigger 0");
	if (t_rs) {
		printk(" | RSMRST# low +");
		print_us(dt_us(t_trig, t_rs));
	}
	if (t_dp) {
		printk(" | DPWROK low +");
		print_us(dt_us(t_trig, t_dp));
	}
	if (t_ss) {
		printk(" | SLP_SUS# low +");
		print_us(dt_us(t_trig, t_ss));
	}
	if (t_dp2) {
		printk(" | DPWROK high +");
		print_us(dt_us(t_trig, t_dp2));
	}
	if (t_v3) {
		printk(" | V3_S5 on +");
		print_us(dt_us(t_trig, t_v3));
	}
	if (t_rs2) {
		printk(" | RSMRST# high +");
		print_us(dt_us(t_trig, t_rs2));
	}
	printk("\n[scen] Scenario F RESULT: %u pass, %u fail\n", n_pass, n_fail);
}

/* ---------------------------------------------------------------------
 * Scenario G: S0ix from S0 (README 4.G)
 * Target: s0ix child with detect-source "slp-s0" and pwrgd-source "s0ix";
 * the Target firmware enables S0ix detection on each PLTRST# release
 * (scenario B). In S0ix the PSU may idle (PWRGD_PS low) while PWR_GOOD_3V
 * follows PWRGD_S0IX from the alternate power path.
 * ---------------------------------------------------------------------
 */
#define T_S0IX_MS 20u  /* PCH: settle between S0ix wire changes */
#define T_WATCH_MS 200u /* watch PWR_GOOD_3V beyond its 100-120 ms delay */

static bool pg3_quiet(struct mark m)
{
	return gpio_pin_get_dt(&ins[I_PG3V]) == 1 && atomic_get(&edge_cnt[I_PG3V]) == m.n;
}

static void scen_g(void)
{
	uint32_t t_f, t_pg3, t_plt, t_plt2, t_pg, t_plt2b;

	n_pass = 0u;
	n_fail = 0u;
	if (!vw_up || out_lvl[O_PWRGD] != 1u || !gpio_pin_get_dt(&ins[I_PG3V]) ||
	    !gpio_pin_get_dt(&ins[I_PLTRST2]) || out_lvl[O_PGS0IX] != 1u ||
	    out_lvl[O_SLPS0] != 1u) {
		out("[scen] not in S0 - run 'hdglue scen b' first");
		return;
	}
	out("[scen] ===== Scenario G: S0ix from S0 =====");

	struct mark m_pg3 = mark_of(I_PG3V);
	struct mark m_plt2 = mark_of(I_PLTRST2);

	/* 1. PCH enters S0ix: PWRGD_STATE switches to PWRGD_S0IX (high) */
	(void)set_out(O_SLPS0, 0);
	k_msleep(T_S0IX_MS);
	check(pg3_quiet(m_pg3), "G1 SLP_S0# low (S0ix): PWR_GOOD_3V stays high, no edge", 0u,
	      false);

	/* 2. PSU idles in S0ix */
	(void)set_out(O_PWRGD, 0);
	k_msleep(T_WATCH_MS);
	bool g2 = pg3_quiet(m_pg3);

	check(g2, "G2 PWRGD_PS low in S0ix: PWR_GOOD_3V stays high (from PWRGD_S0IX)", 0u,
	      false);
	if (!g2) {
		out("[scen] info  PWR_GOOD_3V moved: S0ix not detected - check the Target "
		    "'[irq ] S0IX' line, DET_EN and the SLP_S0# polarity");
	}

	/* 3. Exit: PSU back first, then the PCH leaves S0ix */
	(void)set_out(O_PWRGD, 1);
	k_msleep(T_S0IX_MS);
	(void)set_out(O_SLPS0, 1);
	k_msleep(T_WATCH_MS);
	check(pg3_quiet(m_pg3) && gpio_pin_get_dt(&ins[I_PLTRST2]) == 1 &&
		      atomic_get(&edge_cnt[I_PLTRST2]) == m_plt2.n,
	      "G3 S0ix exit (PWRGD_PS, then SLP_S0# high): no PWR_GOOD_3V / PLTRST_2# edge", 0u,
	      false);

	/* 4. Fault: S0ix again with the PSU idle, then the alternate power
	 * good is lost
	 */
	(void)set_out(O_SLPS0, 0);
	k_msleep(T_S0IX_MS);
	(void)set_out(O_PWRGD, 0);
	k_msleep(T_S0IX_MS);
	m_pg3 = mark_of(I_PG3V);
	m_plt2 = mark_of(I_PLTRST2);
	(void)set_out(O_PGS0IX, 0);
	t_f = t_out_cyc;
	t_pg3 = wait_from(I_PG3V, 0, 100u, m_pg3);
	check(within(t_f, t_pg3, 1000u),
	      "G4 PWRGD_S0IX low in S0ix: PWR_GOOD_3V falls within 1 ms", dt_us(t_f, t_pg3),
	      t_pg3 != 0u);
	t_plt2 = wait_from(I_PLTRST2, 0, 10u, m_plt2);
	if (t_plt2 != 0u) {
		printk("[scen] info  PLTRST_2# fell with PWR_GOOD_3V: ");
		print_us(dt_us(t_f, t_plt2));
		printk(" (PCI_RST_x# is gated by PWRGD_STATE)\n");
	}

	/* 5. PCH: power good lost -> platform reset (Target: detection
	 * cleared). PLTRST_2# is already low from PWRGD_STATE: check the level.
	 */
	t_plt = put_vw(VW_PLTRST, 0);
	k_msleep(T_S0IX_MS);
	check(t_plt != 0u && gpio_pin_get_dt(&ins[I_PLTRST2]) == 0,
	      "G5 PCH resets the platform (PLTRST# VWire low): PLTRST_2# low", 0u, false);
	out("[scen] >>> Target should print 'PLTRST# low -> S0ix detection reads 0'");

	/* 6. Recovery to S0: S0ix wires idle, PSU back, PLTRST# released */
	(void)set_out(O_SLPS0, 1);
	(void)set_out(O_PGS0IX, 1);
	m_pg3 = mark_of(I_PG3V);
	(void)set_out(O_PWRGD, 1);
	t_pg = t_out_cyc;
	t_pg3 = wait_from(I_PG3V, 1, 300u, m_pg3);
	k_msleep(T_PLTRST_MS);
	m_plt2 = mark_of(I_PLTRST2);
	(void)put_vw(VW_PLTRST, 1);
	t_plt2b = wait_from(I_PLTRST2, 1, 100u, m_plt2);
	check(t_pg3 != 0u && us_between(t_pg, t_pg3) >= 100000u &&
		      us_between(t_pg, t_pg3) <= 125000u && t_plt2b != 0u,
	      "G6 back in S0: PWR_GOOD_3V 100-120 ms after PWRGD_PS, PLTRST_2# high",
	      t_pg3 ? us_between(t_pg, t_pg3) : 0u, t_pg3 != 0u);
	out("[scen] >>> Target should print 'PLTRST# high -> S0ix detection enabled, reads 1'");

	printk("[scen] Scenario G RESULT: %u pass, %u fail\n", n_pass, n_fail);
}

/* ---------------------------------------------------------------------
 * Scenario H: S0ix with the C10 term from the HOST_C10 VWire (README 4.H)
 * Target built with boards/s0ix_c10.overlay ("c10": S0ix = C10) or
 * boards/s0ix_slp_s0_and_c10.overlay ("and": S0ix = SLP_S0# AND C10).
 * Where S0ix is expected, the PSU idles briefly (PWRGD_PS low) and
 * PWR_GOOD_3V must stay high; where it is not, only the Target log
 * ('[irq ] S0IX') shows it, as dropping PWRGD_PS would drop PWR_GOOD_3V.
 * ---------------------------------------------------------------------
 */
static void s0ix_probe(const char *id, struct mark *m)
{
	char what[96];

	(void)set_out(O_PWRGD, 0);
	k_msleep(T_WATCH_MS);
	snprintk(what, sizeof(what), "%s S0ix expected: PWRGD_PS low, PWR_GOOD_3V stays high",
		 id);
	check(pg3_quiet(*m), what, 0u, false);
	(void)set_out(O_PWRGD, 1); /* PSU back while still in S0ix */
	k_msleep(T_WATCH_MS);
	*m = mark_of(I_PG3V);
}

static void no_edge(const char *id, const char *expect, struct mark m)
{
	char what[112];

	k_msleep(T_S0IX_MS);
	snprintk(what, sizeof(what), "%s no PWR_GOOD_3V edge (Target: %s)", id, expect);
	check(pg3_quiet(m), what, 0u, false);
}

static void scen_h(bool and_mode)
{
	n_pass = 0u;
	n_fail = 0u;
	if (!vw_up || out_lvl[O_PWRGD] != 1u || !gpio_pin_get_dt(&ins[I_PG3V]) ||
	    !gpio_pin_get_dt(&ins[I_PLTRST2]) || out_lvl[O_PGS0IX] != 1u ||
	    out_lvl[O_SLPS0] != 1u) {
		out("[scen] not in S0 - run 'hdglue scen b' first");
		return;
	}
	out("[scen] ===== Scenario H (%s): S0ix with C10 from the HOST_C10 VWire =====",
	    and_mode ? "SLP_S0# AND C10" : "C10");
	out("[scen] Target must be built with boards/s0ix_%s.overlay",
	    and_mode ? "slp_s0_and_c10" : "c10");

	struct mark m = mark_of(I_PG3V);

	(void)put_vw(VW_C10, 0); /* known start */
	k_msleep(T_S0IX_MS);

	/* 1. C10 only */
	(void)put_vw(VW_C10, 1);
	if (and_mode) {
		no_edge("H1 C10 = 1, SLP_S0# high:", "no S0IX line, SLP_S0# still high", m);
	} else {
		k_msleep(T_S0IX_MS);
		s0ix_probe("H1 C10 = 1, SLP_S0# high:", &m);
	}

	/* 2. C10 and SLP_S0# */
	(void)set_out(O_SLPS0, 0);
	if (and_mode) {
		k_msleep(T_S0IX_MS);
		s0ix_probe("H2 C10 = 1, SLP_S0# low:", &m);
	} else {
		no_edge("H2 C10 = 1, SLP_S0# low:", "still S0IX = 1, no new line", m);
	}

	/* 3. C10 off, SLP_S0# still low */
	(void)put_vw(VW_C10, 0);
	no_edge("H3 C10 = 0, SLP_S0# low:", "S0IX = 0", m);

	/* 4. SLP_S0# back high: S0 */
	(void)set_out(O_SLPS0, 1);
	no_edge("H4 SLP_S0# high, back in S0:", "no S0IX line", m);
	check(gpio_pin_get_dt(&ins[I_PLTRST2]) == 1,
	      "H5 PLTRST_2# high throughout (no platform reset)", 0u, false);

	printk("[scen] Scenario H RESULT: %u pass, %u fail\n", n_pass, n_fail);
}

static int cmd_scen(size_t argc, char **argv)
{
	if (strcmp(argv[1], "a") == 0) {
		scen_a();
	} else if (strcmp(argv[1], "b") == 0) {
		scen_b();
	} else if (strcmp(argv[1], "c") == 0) {
		scen_c();
	} else if (strcmp(argv[1], "d") == 0) {
		scen_d();
	} else if (strcmp(argv[1], "e") == 0) {
		scen_e();
	} else if (strcmp(argv[1], "f") == 0) {
		scen_f();
	} else if (strcmp(argv[1], "g") == 0) {
		scen_g();
	} else if (strcmp(argv[1], "h") == 0 && argc == 3 &&
		   (strcmp(argv[2], "c10") == 0 || strcmp(argv[2], "and") == 0)) {
		scen_h(strcmp(argv[2], "and") == 0);
	} else if (strcmp(argv[1], "h") == 0) {
		out("error: 'hdglue scen h c10' or 'hdglue scen h and' (match the Target build)");
		return -EINVAL;
	} else {
		out("error: scenarios: a b c d e f g h");
		return -EINVAL;
	}
	print_edges();
	return 0;
}

struct hcmd {
	const char *name;
	int (*fn)(size_t argc, char **argv);
	uint8_t argc; /* including the command name */
	const char *help;
	uint8_t argc_max; /* 0: exactly argc */
};

static const struct hcmd hcmds[] = {
	{"pins", cmd_pins, 1, "show driven outputs and read inputs"},
	{"pin", cmd_pin, 3, "<v5|v3|pwrgd|slpsus|pwrbtn|pgs0ix|slps0> <0|1>  drive an output"},
	{"pulse", cmd_pulse, 3, "<output> <ms>  invert an output briefly"},
	{"log", cmd_log, 2, "<on|off>  print Target output edges"},
	{"scen", cmd_scen, 2, "<a..h> [c10|and]  a = AC plug-in G3->S5 (+VW on), b = power button S5->S0, c = shutdown S0->S5, d = Deep Sleep S5->DS5->S5, e = AC loss from S0, f = watchdog reset from S5, g = S0ix from S0, h <c10|and> = S0ix with HOST_C10", 3},
	{"vw", cmd_vw, 3, "<s3|s4|s5|pltrst|susstat|suswarn|oobrst|c10> <0|1>  send a PCH VWire"},
	{"g3", cmd_g3, 1, "back to G3: rails/AC off, eSPI in reset"},
};

static void help(void)
{
	out("hdglue commands (levels are electrical, 1 = high):");
	for (size_t i = 0; i < ARRAY_SIZE(hcmds); i++) {
		out("  hdglue %-6s %s", hcmds[i].name, hcmds[i].help);
	}
}

#define MAX_ARGS 5

static void run_line(char *line)
{
	char *argv[MAX_ARGS];
	size_t argc = 0;
	char *save = NULL;

	for (char *t = strtok_r(line, " \t", &save); t != NULL && argc < MAX_ARGS;
	     t = strtok_r(NULL, " \t", &save)) {
		argv[argc++] = t;
	}
	if (argc == 0) {
		return;
	}
	if (strcmp(argv[0], "hdglue") == 0) {
		memmove(&argv[0], &argv[1], (argc - 1) * sizeof(argv[0]));
		argc--;
	}
	if (argc == 0 || strcmp(argv[0], "help") == 0) {
		help();
		return;
	}
	for (size_t i = 0; i < ARRAY_SIZE(hcmds); i++) {
		if (strcmp(argv[0], hcmds[i].name) == 0) {
			uint8_t amax = hcmds[i].argc_max ? hcmds[i].argc_max : hcmds[i].argc;

			if (argc < hcmds[i].argc || argc > amax) {
				out("usage: hdglue %s %s", hcmds[i].name, hcmds[i].help);
				return;
			}
			(void)hcmds[i].fn(argc, argv);
			return;
		}
	}
	out("unknown command '%s' (try 'hdglue help')", argv[0]);
}

static K_SEM_DEFINE(started, 0, 1);

static void reader(void *p1, void *p2, void *p3)
{
	const struct device *uart = DEVICE_DT_GET(DT_CHOSEN(zephyr_console));
	char line[64];
	size_t n = 0;
	unsigned char c;

	ARG_UNUSED(p1);
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	k_sem_take(&started, K_FOREVER);
	if (!device_is_ready(uart)) {
		LOG_ERR("console UART not ready: hdglue commands disabled");
		return;
	}
	printk("hdglue> ");

	while (true) {
		/* Hold edge lines while a command is being typed (they are
		 * time-stamped in the interrupt, so nothing is lost); print
		 * them once the line is empty again.
		 */
		if (n == 0) {
			print_edges();
		}
		if (uart_poll_in(uart, &c) != 0) {
			k_msleep(5);
			continue;
		}
		if (c == '\r' || c == '\n') {
			if (n > 0 || c == '\r') {
				printk("\n");
			}
			line[n] = '\0';
			run_line(line);
			n = 0;
			if (c == '\r') {
				printk("hdglue> ");
			}
		} else if (c == 0x08 || c == 0x7f) {
			if (n > 0) {
				n--;
				printk("\b \b");
			}
		} else if (c >= 0x20 && c < 0x7f && n < sizeof(line) - 1) {
			line[n++] = (char)c;
			uart_poll_out(uart, c); /* echo */
		}
	}
}

K_THREAD_DEFINE(hdglue_reader, 2048, reader, NULL, NULL, NULL, 7, 0, 0);

int dglue_host_start(struct espi_hc_context *ctx)
{
	int ret;

	hc = ctx;
	ret = pins_init();
	if (ret != 0) {
		return ret;
	}
	printk("hdglue: outputs at G3 idle (V5_ALW_MON=0 V3_S5=0 PWRGD_PS=0 SLP_SUS#=0 "
		"PWRBTN#=1), eSPI held in reset\n");
	printk("hdglue: clock %u Hz, edge resolution %u us\n",
		(unsigned int)sys_clock_hw_cycles_per_sec(),
		(unsigned int)(1000000u / sys_clock_hw_cycles_per_sec()));
	printk("hdglue build %s %s (H2 PC+VW channels, scen a-f)\n", __DATE__, __TIME__);
	printk("hdglue ready: type 'hdglue help'\n");
	k_sem_give(&started);
	return 0;
}

#endif /* CONFIG_SAMPLE_DGLUE_HOST */
