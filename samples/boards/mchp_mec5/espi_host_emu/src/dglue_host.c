/*
 * Copyright (c) 2026 Microchip Technology Inc.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Host-side `hdglue` bench for the DEC155x desktop glue logic (datasheet
 * ch51) on a DEC1551 Target. This Host plays the PCH, the board rails and the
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
 *   hdglue vw <wire> <0|1>       send one PCH virtual wire
 *                                (s3 s4 s5 pltrst susstat suswarn)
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

BUILD_ASSERT(DT_PROP_LEN(USER_NODE, dglue_out_gpios) == 5,
	     "dglue-out-gpios: V5_ALW_MON V3_S5 PWRGD_PS SLP_SUS# PWRBTN#");
BUILD_ASSERT(DT_PROP_LEN(USER_NODE, dglue_in_gpios) == 6,
	     "dglue-in-gpios: DPWROK RSMRST# PWR_GOOD_3V PLTRST_2# PS_ON# SIO_PWRBTN#");

enum { O_V5, O_V3, O_PWRGD, O_SLPSUS, O_PWRBTN, O_NUM };
enum { I_DPWROK, I_RSMRST, I_PG3V, I_PLTRST2, I_PSON, I_SIOPB, I_NUM };

static const struct gpio_dt_spec outs[O_NUM] = {
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 0),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 1),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 2),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 3),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_out_gpios, 4),
};
static const struct gpio_dt_spec ins[I_NUM] = {
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 0),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 1),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 2),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 3),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 4),
	GPIO_DT_SPEC_GET_BY_IDX(USER_NODE, dglue_in_gpios, 5),
};

static const char *const out_key[O_NUM] = {"v5", "v3", "pwrgd", "slpsus", "pwrbtn"};
static const char *const out_name[O_NUM] = {"V5_ALW_MON", "V3_S5", "PWRGD_PS", "SLP_SUS#",
					    "PWRBTN#"};
static const char *const out_tgt[O_NUM] = {"T112", "T046", "T036", "T221", "T023"};
static const char *const in_name[I_NUM] = {"DPWROK", "RSMRST#", "PWR_GOOD_3V",
					   "PLTRST_2#", "PS_ON#", "SIO_PWRBTN#"};
static const char *const in_tgt[I_NUM] = {"T106", "T226", "T062", "T125", "T057", "T121"};

/* G3 idle: no AC, rails off, SLP_SUS# asserted, button released (high). */
static const uint8_t out_idle[O_NUM] = {0, 0, 0, 0, 1};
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
	out("error: output must be v5|v3|pwrgd|slpsus|pwrbtn");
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
#define T_SLPSUS_MS 95u /* Fig 51-6: SLP_SUS# >= 95 ms after DPWROK */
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
	vw_up = false;
	(void)espi_hc_ctx_emu_ctrl(hc, 0);
	(void)set_out(O_PWRGD, 0);
	(void)set_out(O_V3, 0);
	(void)set_out(O_SLPSUS, 0);
	(void)set_out(O_V5, 0);
	(void)set_out(O_PWRBTN, 1);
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
};
enum { VW_S3, VW_S4, VW_S5, VW_SUSSTAT, VW_PLTRST, VW_SUSWARN };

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
	out("usage: hdglue vw <s3|s4|s5|pltrst|susstat|suswarn> <0|1>");
	return -EINVAL;
}

/* Scenario A: AC plug-in, G3 -> S5 (README 4.A, Fig 51-5) */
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
	vw_up = false;
	(void)espi_hc_ctx_emu_ctrl(hc, 0);
	k_msleep(20);

	/* 1. AC in */
	(void)set_out(O_V5, 1);
	t_v5 = t_out_cyc;

	/* 2. Target: DPWROK (FW_DPWROK already set by glue_logic_setting) */
	t_dp = wait_in(I_DPWROK, 1, 500u);
	check(t_dp != 0u && us_between(t_v5, t_dp) >= 20000u &&
		      us_between(t_v5, t_dp) <= 100000u,
	      "A1 DPWROK rises 20-100 ms after V5_ALW_MON (Table 51-9 t1)",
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

	/* 5. Target: iAMT_PCH_ON -> RSMRST# (glue: >= 20 ms after V3_S5) */
	t_rs = wait_in(I_RSMRST, 1, 1000u);
	check(t_rs != 0u && us_between(t_v3, t_rs) >= 20000u,
	      "A2 RSMRST# rises >= 20 ms after V3_S5 (Table 51-11 t1)",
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
		      gpio_pin_get_dt(&ins[I_PLTRST2]) == 0,
	      "A7 PC enabled, VW ready, S5 wires sent; PS_ON# still off, PLTRST_2# low", 0u, false);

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

/* Scenario B: power button, S5 -> S0 (README 4.B, Fig 51-1/51-2)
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
	      "B2 PS_ON# low within 10 ms of PUT_VW SLP_S3# = 1 (Tbl 51-6)",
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
	      "B3 SIO_PWRBTN# low >= 50 ms, released after SLP_S3# VW (Zanzibar)",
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
	      "B4 PWR_GOOD_3V rises 100-120 ms after PWRGD_PS (51.7, Fig 51-2)",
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
	      "B6 PLTRST_2# follows PLTRST# VWire release within 10 ms (Tbl 51-4)",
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

static int cmd_scen(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	if (strcmp(argv[1], "a") == 0) {
		scen_a();
	} else if (strcmp(argv[1], "b") == 0) {
		scen_b();
	} else {
		out("error: scenarios so far: a b");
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
};

static const struct hcmd hcmds[] = {
	{"pins", cmd_pins, 1, "show driven outputs and read inputs"},
	{"pin", cmd_pin, 3, "<v5|v3|pwrgd|slpsus|pwrbtn> <0|1>  drive an output"},
	{"pulse", cmd_pulse, 3, "<output> <ms>  invert an output briefly"},
	{"log", cmd_log, 2, "<on|off>  print Target output edges"},
	{"scen", cmd_scen, 2, "<a|b>  a = AC plug-in G3->S5 (+VW on), b = power button S5->S0"},
	{"vw", cmd_vw, 3, "<s3|s4|s5|pltrst|susstat|suswarn> <0|1>  send a PCH VWire"},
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
			if (argc != hcmds[i].argc) {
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
	LOG_INF("hdglue: outputs at G3 idle (V5_ALW_MON=0 V3_S5=0 PWRGD_PS=0 SLP_SUS#=0 "
		"PWRBTN#=1), eSPI held in reset");
	LOG_INF("hdglue: clock %u Hz, edge resolution %u us",
		(unsigned int)sys_clock_hw_cycles_per_sec(),
		(unsigned int)(1000000u / sys_clock_hw_cycles_per_sec()));
	LOG_INF("hdglue build %s %s (H2 PC+VW channels, scen a/b)", __DATE__, __TIME__);
	LOG_INF("hdglue ready: type 'hdglue help'");
	k_sem_give(&started);
	return 0;
}

#endif /* CONFIG_SAMPLE_DGLUE_HOST */
