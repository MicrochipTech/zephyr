# espi_host_emu: DGLUE (desktop glue logic) bench support

This Host EVB plays the PCH, the board rails and the PSU for bench-testing
the DEC155x desktop glue logic on a second EVB, the **Target**: a DEC1551
on `mec_assy6941_dec1557_nb`.

The Target application, the wiring with header pins, the scenarios and
the results live here:

| | |
|---|---|
| Repository | https://github.com/MicrochipTech/mec5_zapps_z4_4 |
| Branch | `c21974_1126_app_dec1551_dglue` |
| Path | `app_dglue` (see `app_dglue/README.md` for the wiring, devicetree setup, scenarios and bench notes) |
| Chip tested | DEC1551K-B0 (desktop glue logic) |

## What the Host does

1. Drives five Target glue inputs (V5_ALW_MON, V3_S5, PWRGD_PS, SLP_SUS#,
   PWRBTN#) and time-stamps six glue outputs (DPWROK, RSMRST#,
   PWR_GOOD_3V, PLTRST_2#, PS_ON#, SIO_PWRBTN#) in the GPIO interrupt
   (30 µs resolution).
2. Acts as the PCH on eSPI: releases ESPI_RESET# after RSMRST#, runs
   GET_CONFIG, enables the PC and VW channels, sends the SLP_Sx#, PLTRST#,
   SUS_STAT#, SUSWARN# and OOB_RST_WARN wires and reads SUSACK# back.
3. Runs scenarios A-H and prints PASS/FAIL per check, and takes `hdglue`
   commands on its console.

## Wiring (Host EVB <-> Target EVB)

Glue signals are 3.3 V (VTR1); eSPI is 1.8 V (VTR2). Common GND.

| Host | Dir | Target | Signal |
|---|---|---|---|
| GPIO106 J10.3 | → | GPIO112 | V5_ALW_MON |
| GPIO025 J10.4 | → | GPIO046 | V3_S5 |
| GPIO226 J10.6 | → | GPIO036 | PWRGD_PS |
| GPIO104 J4.2 | → | GPIO221 | SLP_SUS# |
| GPIO105 J4.4 | → | GPIO023 | PWRBTN# |
| GPIO126 J23.1 | → | GPIO022 | PWRGD_S0IX |
| GPIO060 J6.9 | → | GPIO030 | SLP_S0# |
| GPIO003 TP40.2 | ← | GPIO106 | DPWROK |
| GPIO202 J10.5 | ← | GPIO226 | RSMRST# |
| GPIO004 TP40.1 | ← | GPIO062 | PWR_GOOD_3V |
| GPIO140 TP252.1 | ← | GPIO125 | PLTRST_2# |
| GPIO057 J10.2 | ← | GPIO057 | PS_ON# (open drain, pull-up here) |
| GPIO132 TP252.2 | ← | GPIO121 | SIO_PWRBTN# |
| eSPI on J48 (QSPI emulation) | ↔ | eSPI | same pins as `README_vpggl.md` |

Target header pins are in `app_dglue/README.md`. **Set VTR2 to 1.8 V** on
this EVB (QSPI shared-port pins). GPIO057, GPIO202 and GPIO025 are also
handshake / VCC_PWRGD pins of the default sample; `dglue_bench.conf` turns
those uses off.

## Build

Built for `mec_assy6941/mec1753_qsz` (see `README_vpggl.md`, section Build):

```
west build -d build_dglue_host -b mec_assy6941/mec1753_qsz \
    samples/boards/mchp_mec5/espi_host_emu -- \
    -DEXTRA_CONF_FILE=boards/dglue_bench.conf \
    -DEXTRA_DTC_OVERLAY_FILE=boards/dglue_bench.overlay
```

Files for this support: `boards/dglue_bench.conf`,
`boards/dglue_bench.overlay`, `src/dglue_host.c`. The eSPI clock is 1 MHz
in this mode. Without the two bench files the sample builds and behaves as
before.

## Start-up order

1. Start the **Target** (`app_dglue`). It waits for the
   Host with all glue outputs low. Power the Target first: the Host
   outputs would otherwise drive into an unpowered Target.
2. Reset this **Host** (also right after flashing it). Expect
   `hdglue ready: type 'hdglue help'`.
3. `hdglue g3`, then `hdglue scen a`, then the run order below.

## Run order

Each scenario starts in the state the previous one ends in:

| Step | Command | Start → end |
|---|---|---|
| 1 | `hdglue g3` | → G3 |
| 2 | `scen a` | G3 → S5 |
| 3 | `scen b` | S5 → S0 |
| 4 | `scen c` | S0 → S5 |
| 5 | `scen d` | S5 → S5 |
| 6 | `scen f` | S5 → S5 (the Target reboots) |
| 7 | `scen b` | S5 → S0 |
| 8 | `scen g` | S0 → S0 |
| 9 | `scen e` | S0 → G3 |

- `scen h <c10|and>` runs from S0 in place of step 8 and needs a matching
  Target build.
- After step 9, or after a failed scenario, start again with `hdglue g3`
  and `scen a`.
- Scenario F with the real watchdog needs the Target image in SPI flash and
  no debugger attached (the watchdog pauses while the CPU is halted).
- F6 fails on this bench: the Target glue drives PLTRST_2# high while the
  Target is in chip reset (about 49 ms with the watchdog reset), so the
  "no edge" check sees a pulse. PWR_GOOD_3V and PS_ON# stay off. See the
  bench notes in `app_dglue/README.md`.

## Commands

Levels are electrical (1 = high). The `hdglue` prefix is optional.

| Command | Action |
|---|---|
| `hdglue pins` | Show driven outputs and read inputs |
| `hdglue pin <v5\|v3\|pwrgd\|slpsus\|pwrbtn\|pgs0ix\|slps0> <0\|1>` | Drive a Target glue input |
| `hdglue pulse <output> <ms>` | Invert an output for `<ms>`, then restore |
| `hdglue log <on\|off>` | Print Target output edges (default on) |
| `hdglue vw <s3\|s4\|s5\|pltrst\|susstat\|suswarn\|oobrst\|c10> <0\|1>` | Send one PCH VWire |
| `hdglue g3` | Back to G3: rails/AC off, eSPI in reset |
| `hdglue scen <a..h> [c10\|and]` | Run a scenario (below) |
| `hdglue help` | List the commands |

| Scenario | Flow | Start from |
|---|---|---|
| a | AC plug-in, G3 → S5, eSPI link up, S5 wires | G3 |
| b | power button, S5 → S0 | S5 |
| c | shutdown, S0 → S5 | S0 |
| d | Deep Sleep, S5 → DS5 → S5 (waits out the Target's 7 s SUSWARN# window) | S5 |
| e | surprise AC loss from S0 | S0 |
| f | watchdog reset from S5 (trigger: OOB_RST_WARN VWire hangs the Target firmware; its watchdog fires within 1 s) | S5 |
| g | S0ix: SLP_S0# low, PSU idle (PWR_GOOD_3V from PWRGD_S0IX), exit, then a PWRGD_S0IX fault and platform reset | S0 |
| h | S0ix with C10 from the HOST_C10 VWire: `h c10` (Target `s0ix_c10.overlay`) or `h and` (Target `s0ix_slp_s0_and_c10.overlay`, S0ix only with SLP_S0# AND C10) | S0 |

Results and expected Target logs are in `app_dglue/README.md`.

## Note

Like `hvpggl`, `hdglue` reads the console by polling the UART; it does not
use the Zephyr shell (with `CONFIG_SHELL` this Host EVB printed nothing).
