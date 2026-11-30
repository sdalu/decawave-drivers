/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * DW1000 probe: Linux/Raspberry Pi application.
 *
 * Where a board's shell offers the roles as `probe` commands, this
 * offers the same five (twr_init, twr_resp, tx, rx, temperature) and the
 * same three read-backs (info, config, power) as one argv-driven run:
 * bring the radio up, run the selected role once, report a summary,
 * exit. Both drive the roles in probe/src, so what is left here is
 * choosing values: argv, defaults and the pin wiring. It is deliberately
 * not a daemon: there is no protocol running underneath needing a
 * long-lived process, no reset signal, no debug channel: one role, one
 * run, one exit code. The role runs on main()'s own thread, which owns
 * the chip for the run: the interrupt line only latches a wake-up, and
 * the role takes its events itself (<dw1000/probe/exchange.h>).
 *
 * Needs a Raspberry Pi with a DW1000 attached and the bitters GPIO/SPI
 * library, so it builds nowhere else; see probe/app/unix/build.sh,
 * which takes BITTERS= and reads both trees' manifests.
 */

/* glibc's extensions, gethostname() among them under a strict -std. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <inttypes.h>
#include <limits.h>

#include <bitters.h>
#include <bitters/gpio.h>
#include <bitters/spi.h>
#include <bitters/rpi.h>
#include <bitters/version.h>

#include <dw1000/dw1000.h>
#include <dw1000/dw1000_send.h>
#include <dw1000/dw1000_state.h>
#include <dw1000/dw1000_version.h>
#include <dw1000/probe/callbacks.h>
#include <dw1000/probe/osal.h>
#include <dw1000/probe/record.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/exchange.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/settle.h>
#include <dw1000/probe/solo.h>

#include "config.h"

/* --rt: the probe's threads on SCHED_FIFO, one level below bitters'
 * own. --cpu's stress goes one level above its caller, so it still
 * preempts the sender, and lands at bitters' level, below the kernel's
 * threaded interrupt handlers. */
#define PROBE_RT_PRIORITY (BITTERS_REDUCED_LATENCY_PRIORITY - 1)


/*======================================================================*/
/* GPIO / SPI wiring                                                    */
/*======================================================================*/

static bitters_gpio_pin_t
dw1000_reset = RPI_GPIO_PIN_INITIALIZER(DW1000_RESET);
static bitters_gpio_pin_t
dw1000_irq   = RPI_GPIO_PIN_INITIALIZER(DW1000_IRQ);
static bitters_gpio_pin_t
dw1000_wakeup = RPI_GPIO_PIN_INITIALIZER(DW1000_WAKEUP);
static bitters_spi_t
dw1000_spi   = RPI_SPI_INITIALIZER(DW1000_SPI, 0);

/* dw1000_wakeup IS driven here, high, as the Pi's radio stack does. The
 * driver only asserts it at init and never on the transmit path, and a
 * board has no such line. But on this HAT the pin exists and is an
 * input to the chip, and left unconfigured it floats. */

/* SPI: initialised at the low speed (required during dw1000_initialise()
 * and dw1000_hardreset()); the driver's own _dw1000_spi_high_speed()/
 * _dw1000_spi_low_speed() (port/unix/dw/osal) switch cfg.speed for the
 * rest of a transaction. */
static struct bitters_spi_cfg dw1000_spi_cfg = {
    .mode     = BITTERS_SPI_MODE_0,
    .transfer = BITTERS_SPI_TRANSFER_MSB,
    .word     = BITTERS_SPI_WORDSIZE(8),
    .speed    = 3000000,
};
static dw1000_spi_driver_t dw1000_spi_drv = {
    .dev        = &dw1000_spi,
    .config     = &dw1000_spi_cfg,
    .low_speed  = 3000000,
    .high_speed = 20000000,
};


/*======================================================================*/
/* Driver bring-up                                                      */
/*======================================================================*/

/* Not calibrated for this instrument: 154.6 m is the figure the Pi's
 * radio stack uses on the same HAT, so that the two stay comparable.
 * The conversion is DW1000_METER_TO_CLOCK() in <dw1000/dw1000.h>,
 * floating point because metres as an integer are too coarse for an
 * antenna delay (one metre is 213 ticks), so the figure is written in
 * metres as it is everywhere it is measured and written down: 154.6 m
 * is 32951 ticks, 16475 after halving.
 *
 * A default and no more: --antenna-delay= (and its tx/rx halves) sets
 * another for one run, in the ticks the SETUP line prints.
 */
#define PROBE_ANTENNA_DELAY_ROUNDTRIP_M 154.6

static const dw1000_config_t dw1000_config = {
    .spi              = &dw1000_spi_drv,
    .irq              = &dw1000_irq,
    .reset            = &dw1000_reset,
    .wakeup           = &dw1000_wakeup,
    /* As the Pi's radio stack has them. Not for the LEDs: the driver's LED block
     * is also where PMSC_CTRL0's GPDCE and KHZCLKEN get enabled, beside
     * the driver author's own note "XXX: seems to be mandatory?!", and
     * with leds == 0 that block is skipped entirely. Under test. */
    .leds             = DW1000_LED_ALL,
    .leds_blink_time  = 3,
    .lde_loading      = 1,
    .rxauto           = 0,     // A sender leaves the chip's re-enable off: see hw/drivers/dw1000/README.md
    /* Not an experiment any more, and for the responder not a choice:
     * benched, 4 interleaved rounds of 30
     * exchanges per combination, a single-buffered responder resolved
     * 0 of 120: it hears the POLL and the FINAL and never the REPORT.
     * Double buffered it resolved 120 of 120. AUDIT.md carries the
     * table.
     *
     * The initiator does have a choice, which --no-dblbuff exposes, and
     * it costs about 2.3 cm on asym_mm (and slightly more spread). The
     * guide's older 6 to 10 cm figure is not reproduced here, and the
     * experiment that would attribute it (both ends single buffered)
     * cannot be run, because that configuration does not resolve. */
    .dblbuff          = 1,
    .tx_antenna_delay = DW1000_METER_TO_CLOCK(PROBE_ANTENNA_DELAY_ROUNDTRIP_M) / 2,
    .rx_antenna_delay = DW1000_METER_TO_CLOCK(PROBE_ANTENNA_DELAY_ROUNDTRIP_M) / 2,
    /* The probe's own, and only these (<dw1000/probe/callbacks.h>). */
    .cb.tx_done       = dw1000_probe_cb_tx_done,
    .cb.rx_timeout    = dw1000_probe_cb_rx_timeout,
    .cb.rx_error      = dw1000_probe_cb_rx_error,
    .cb.rx_ok         = dw1000_probe_cb_rx_ok,
};

static dw1000_t dw0;

/* The radio itself is not written here: its defaults are the library's
 * (dw1000_probe_radio_default(), the same on a board), every field can
 * be changed from argv, and the antenna delays above are this platform's
 * defaults for the two it leaves to the shell. main() resolves the lot
 * through the driver's own validation before the chip is touched. */


/*======================================================================*/
/* Interrupt line                                                       */
/*======================================================================*/

/* THE ONE INVIOLABLE RULE: this callback does exactly one thing, latch
 * the wake-up, and nothing else; the role waiting on the latch takes the
 * chip's events itself. It runs on one of bitters' own GPIO IRQ threads
 * (see bitters_gpio_irq_callback()'s own doc comment), not inside a real
 * signal handler, so calling into dw1000_wake() (a pthread mutex/cond
 * under probe/port/posix/osal/src/osal.c) is safe here the same way it
 * is safe from any ordinary thread.
 */
static void
dw1000_irq_cb(bitters_gpio_pin_t *pin, void *args)
{
    (void)pin;
    (void)args;

    dw1000_wake();
}


/*======================================================================*/
/* Line buffering: see <dw1000/probe/exchange.h>'s note on why the      */
/* roles take a callback rather than owning a buffer of their own. A    */
/* Linux process has no RAM budget to protect the way the DWM1001 does, */
/* so this one grows as the run needs it and has no cap: a board refuses */
/* a run its fixed buffer cannot hold, this does not have to.           */
/*======================================================================*/

static char   *line_buf;
static size_t  line_buf_cap;    /* in lines */
static size_t  line_buf_used;
static size_t  line_buf_dropped;

static void
line_buf_append(const char *line)
{
    if (line_buf_used >= line_buf_cap) {
        /* Grown between frames only in the sense that a role calls this
         * at the end of a step, never inside a wait; a doubling makes it
         * rare, and a run of 64 lines never grows at all. */
        size_t cap = line_buf_cap ? 2 * line_buf_cap : 64;
        char  *buf = realloc(line_buf, cap * DW1000_PROBE_RECORD_MAX);

        if (buf == NULL) {
            line_buf_dropped++;
            return;
        }
        line_buf     = buf;
        line_buf_cap = cap;
    }

    char *slot = line_buf + line_buf_used * DW1000_PROBE_RECORD_MAX;
    strncpy(slot, line, DW1000_PROBE_RECORD_MAX - 1);
    slot[DW1000_PROBE_RECORD_MAX - 1] = '\0';
    line_buf_used++;
}

static void
line_buf_dump(void)
{
    size_t i;

    for (i = 0; i < line_buf_used; i++)
        dw1000_emit(line_buf + i * DW1000_PROBE_RECORD_MAX);
    if (line_buf_dropped > 0)
        WARN("%zu line(s) lost: out of memory", line_buf_dropped);
    line_buf_used    = 0;
    line_buf_dropped = 0;
}

/* A multi-line block (the driver's radio state, the probe's chip info)
 * one INFO line at a time. */
static void
print_lines(char *text)
{
    for (char *p = text, *nl; p; p = nl) {
        nl = strchr(p, '\n');
        if (nl) *nl++ = '\0';
        INFO("%s", p);
    }
}


/*======================================================================*/
/* argv                                                                  */
/*======================================================================*/

static void
usage(FILE *out, const char *prog)
{
    fprintf(out,
        "usage: %s [options] <role> <arguments>\n"
        "\n"
        "roles:\n"
        "  twr_init <own_addr> <peer_addr> <count>\n"
        "  twr_resp <own_addr> <peer_addr> <count>\n"
        "              the two-node exchange; addresses in hex accepted\n"
        "              (0xc939); the initiator records (TWR lines); for\n"
        "              twr_resp, count is the most POLLs to answer, the\n"
        "              initiator's warm-up included, and it stops when\n"
        "              the initiator stops; twr_resp\n"
        "              answers whoever polls it, so its peer_addr is\n"
        "              unused, but required for symmetry\n"
        "  tx <count>  transmit count frames, --gap apart; with --lead,\n"
        "              each a delayed send carrying its timestamp\n"
        "  rx <seconds>\n"
        "              listen, counting received and rejected frames\n"
        "  rx          with --settle: listen until the die settles\n"
        "  temperature [<seconds>]\n"
        "              radio stopped, sample the die; no seconds: one\n"
        "              reading\n"
        "\n"
        "read-backs (bring the radio up, print, exit):\n"
        "  info        chip and lot id, OTP references, radio, power\n"
        "  config      the radio configuration read back off the chip\n"
        "  power       the applied transmit power read back off the chip\n"
        "\n"
        "options, every role:\n"
        "  --power=<dB>|auto transmit power, 0..30.5 on the 0.5 dB grid\n"
        "                    (default: auto)\n"
        "  --channel=N       1 2 3 4 5 7 (default 5)\n"
        "  --bitrate=KBPS    110 850 6800 (default 6800)\n"
        "  --prf=MHZ         16 64 (default 64)\n"
        "  --preamble=SYMBOLS  preamble length (default 128)\n"
        "  --pac=SYMBOLS     8 16 32 64 (default 8)\n"
        "  --code=N          preamble code, both ways (default 10);\n"
        "                    --tx-code=N, --rx-code=N for one of them\n"
        "  --sfd=decawave|standard  (default standard)\n"
        "  --antenna-delay=TICKS  both ways (default 16475);\n"
        "                    --tx-antenna-delay=, --rx-antenna-delay=\n"
        "  --node=NAME       origin node name emitted lines carry\n"
        "                    (default: this host's hostname)\n"
        "  --dblbuff         double-buffered receive (default)\n"
        "  --no-dblbuff      single-buffered, to compare against\n"
        "  --rt              the probe's threads SCHED_FIFO, below the\n"
        "                    kernel's interrupt threads, its memory locked;\n"
        "                    wants root\n"
        "options, one role:\n"
        "  --ss              twr_*: single-sided exchange, three frames\n"
        "  --warmup=N        twr_init: uncounted exchanges first (default 5)\n"
        "  --gap=MS          tx: between frames (default 10)\n"
        "  --jitter=US       tx, no --lead: each frame a random 0..US-1 us\n"
        "                    late in its slot, US at most the gap less the\n"
        "                    frame's airtime\n"
        "  --lead=US         tx: send each frame this far after the read\n"
        "                    that dates it, its timestamp embedded, and\n"
        "                    report the host latency and the late sends\n"
        "                    (above the preamble airtime, at most 40000)\n"
        "  --io[=keep|rearm] tx --lead: listen between the sends, so that a\n"
        "                    peer's frames (its own tx) load this node; keep\n"
        "                    (the default) through the driver's keep-on,\n"
        "                    rearm from the callbacks, as the stacks do\n"
        "  --cpu=BUSY/PERIOD tx --lead: a thread above the sender, on its\n"
        "                    processor, busy BUSY us of every PERIOD us\n"
        "  --settle          rx: until settled, rather than for <seconds>\n"
        "  --settle-window=S      rx: window length (default 30)\n"
        "  --settle-windows=N     rx: windows that must agree (default 4)\n"
        "  --settle-threshold=DEG rx: their means' spread below (0.2)\n"
        "  --settle-give-up=S     rx: give up after (default 900)\n"
        "                    each --settle-* implies --settle\n"
        "\n"
        "  --help            this, and exit\n"
        "  --version         the probe's driver and bitters, and exit\n",
        prog);
}

static bool
parse_addr(const char *s, uint16_t *out)
{
    char *end;
    long  v = strtol(s, &end, 0); /* base 0: "0xc939" accepted */

    if (*end != '\0' || v <= 0 || v > 0xffff)
        return false;
    *out = (uint16_t)v;
    return true;
}

/* Same grammar and grid as a board shell's `probe power`: tenths of a
 * dB, hand-parsed because the chip's grid is half-dB
 * steps and a float would only invite a value between two settings.
 */
static bool
parse_power(const char *s, uint8_t *encoded)
{
    if (strcmp(s, "auto") == 0) {
        *encoded = DW1000_TX_POWER_AUTO;
        return true;
    }

    const char *p = s;
    int tenths = 0, digits = 0;

    /* Stopped once well past the most (30.5 dB), as parse_cdeg() is: a
     * digit left over refuses the value, where taking it would overflow
     * int for a long enough one. */
    for (; *p >= '0' && *p <= '9' && tenths < 1000; p++) {
        tenths = tenths * 10 + (*p - '0');
        digits++;
    }
    tenths *= 10;
    if (*p == '.') {
        p++;
        if (*p < '0' || *p > '9')
            return false;
        tenths += (*p++ - '0');
    }
    if (digits == 0 || *p != '\0')
        return false;
    if (tenths % 5 != 0 || tenths > 305)
        return false;

    *encoded = DW1000_TX_POWER_05DB((uint8_t)(tenths / 5));
    return true;
}

/* A whole number in [min, max]. */
static bool
parse_ulong(const char *s, unsigned long min, unsigned long max,
            unsigned long *out)
{
    char *end;
    unsigned long v;

    if (*s < '0' || *s > '9')
        return false;
    v = strtoul(s, &end, 10);
    if (*end != '\0' || v < min || v > max)
        return false;
    *out = v;
    return true;
}

/* Degrees with at most two decimals, to hundredths: "0.2" -> 20. By hand
 * for the reason parse_power() gives; the same grammar as a board
 * shell's --settle-threshold. */
static bool
parse_cdeg(const char *s, uint16_t *out)
{
    const char *p = s;
    unsigned long v = 0;
    int digits = 0, decimals = 0;

    for (; *p >= '0' && *p <= '9' && v < 1000; p++, digits++)
        v = v * 10 + (unsigned long)(*p - '0');
    if (*p == '.')
        for (p++; *p >= '0' && *p <= '9' && decimals < 2; p++, decimals++)
            v = v * 10 + (unsigned long)(*p - '0');
    if (digits == 0 || *p != '\0')
        return false;
    for (; decimals < 2; decimals++)
        v *= 10;
    if (v == 0 || v > 65535)
        return false;
    *out = (uint16_t)v;
    return true;
}


/*======================================================================*/
/* Options                                                               */
/*======================================================================*/

/* What argv asked for: a role, or one of the read-backs. */
enum action { ACTION_ROLE, ACTION_INFO, ACTION_CONFIG, ACTION_POWER };

/* parse_args()'s answers besides an exit code, which is never negative:
 * go on with the run, and (from parse_option() alone) "--" ended the
 * options. EXIT_OK is 0, so 0 cannot be the go-on. */
#define PROBE_PARSE_GO_ON (-1)
#define PROBE_PARSE_END   (-2)

/* Everything argv sets, each with its default (probe_options_default()),
 * and what parse_args() derives from it before the chip is touched. */
struct probe_options {
    const char *prog;
    struct dw1000_probe_twr_params twr;
    bool     warmup_set;
    uint32_t gap_us;
    bool     gap_set;
    uint32_t jitter_us;
    /* lead_us 0: the frames go at once; io and the cpu stress are the
     * load added to the baseline, and want a lead. */
    struct dw1000_probe_tx_delayed_params delayed;
    bool     settle;
    bool     rt;
    struct dw1000_probe_settle_params settle_params;
    uint8_t  power;
    char     node_name[64];
    /* Default on, as the config template has it. The switch exists so a
     * bench run can interleave the two modes without rebuilding between
     * them, which is the only way to compare them against the same air.
     */
    bool     dblbuff;
    struct dw1000_probe_radio radio;

    /* The verb and its positional arguments. */
    const char          *verb;
    enum action          action;
    dw1000_probe_role_t  role;
    bool                 is_twr;
    long                 count;
    unsigned long        seconds;

    /* The radio, resolved from the options by the driver's rule. */
    struct dw1000_radio  probe_radio;
};

static void
probe_options_default(struct probe_options *o, const char *prog)
{
    *o = (struct probe_options){
        .prog          = prog,
        .twr           = DW1000_PROBE_TWR_PARAMS_DEFAULT,
        .warmup_set    = false,
        .gap_us        = DW1000_PROBE_TX_GAP_US,
        .gap_set       = false,
        .jitter_us     = 0,
        .delayed       = { 0 },
        .settle        = false,
        .rt            = false,
        .settle_params = DW1000_PROBE_SETTLE_PARAMS_DEFAULT,
        .power         = DW1000_TX_POWER_AUTO,
        .node_name     = {0},
        .dblbuff       = dw1000_config.dblbuff,
        .action        = ACTION_ROLE,
        .role          = DW1000_PROBE_ROLE__COUNT,
        .count         = 0,
        .seconds       = 0,
    };

    dw1000_probe_radio_default(&o->radio, dw1000_config.tx_antenna_delay,
                               dw1000_config.rx_antenna_delay);
}

/* One option of the probe's own (the radio's are the library's): its
 * value into o, PROBE_PARSE_GO_ON; "--", PROBE_PARSE_END; --help,
 * --version or a refusal, the exit code. A bad value DIEs. */
static int
parse_option(struct probe_options *o, const char *a)
{
    const char *prog = o->prog;
    unsigned long v;

    if (strcmp(a, "--ss") == 0) {
        o->twr.ss = true;
    } else if (strncmp(a, "--warmup=", 9) == 0) {
        if (!parse_ulong(a + 9, 0, 100000, &v))
            DIE("invalid --warmup value '%s'", a + 9);
        o->twr.warmup = (long)v;
        o->warmup_set = true;
    } else if (strncmp(a, "--gap=", 6) == 0) {
        if (!parse_ulong(a + 6, 0, UINT32_MAX / 1000, &v))
            DIE("invalid --gap value '%s'", a + 6);
        o->gap_us  = (uint32_t)v * 1000u;
        o->gap_set = true;
    } else if (strncmp(a, "--jitter=", 9) == 0) {
        if (!parse_ulong(a + 9, 1, UINT32_MAX, &v))
            DIE("invalid --jitter value '%s'", a + 9);
        o->jitter_us = (uint32_t)v;
    } else if (strncmp(a, "--lead=", 7) == 0) {
#if !DW1000_WITH_EXTENDED_SEND
        DIE("--lead needs the driver's extended send"
            " (DW1000_WITH_EXTENDED_SEND)");
#endif
        if (!parse_ulong(a + 7, 1, DW1000_PROBE_TX_LEAD_MAX_US, &v))
            DIE("invalid --lead value '%s' (1..%u)", a + 7,
                DW1000_PROBE_TX_LEAD_MAX_US);
        o->delayed.lead_us = (uint32_t)v;
    } else if (strcmp(a, "--io") == 0 || strcmp(a, "--io=keep") == 0) {
        o->delayed.io = DW1000_PROBE_IO_KEEP;
    } else if (strcmp(a, "--io=rearm") == 0) {
        o->delayed.io = DW1000_PROBE_IO_REARM;
    } else if (strncmp(a, "--cpu=", 6) == 0) {
        unsigned long busy, period;
        char *end;

        busy = strtoul(a + 6, &end, 10);
        if (*end != '/' ||
            !parse_ulong(end + 1, 2, 1000000, &period) ||
            busy == 0 || busy >= period)
            DIE("invalid --cpu value '%s' (BUSY/PERIOD, us, BUSY "
                "below PERIOD, PERIOD at most 1000000)", a + 6);
        o->delayed.cpu_busy_us   = (uint32_t)busy;
        o->delayed.cpu_period_us = (uint32_t)period;
    } else if (strcmp(a, "--rt") == 0) {
        o->rt = true;
    } else if (strcmp(a, "--settle") == 0) {
        o->settle = true;
    } else if (strncmp(a, "--settle-window=", 16) == 0) {
        if (!parse_ulong(a + 16, 1, UINT32_MAX, &v))
            DIE("invalid --settle-window value '%s'", a + 16);
        o->settle_params.window_s = (uint32_t)v;
        o->settle = true;
    } else if (strncmp(a, "--settle-windows=", 17) == 0) {
        if (!parse_ulong(a + 17, 2, DW1000_PROBE_SETTLE_WINDOWS_MAX, &v))
            DIE("invalid --settle-windows value '%s' (2..%d)", a + 17,
                DW1000_PROBE_SETTLE_WINDOWS_MAX);
        o->settle_params.windows = (uint8_t)v;
        o->settle = true;
    } else if (strncmp(a, "--settle-threshold=", 19) == 0) {
        if (!parse_cdeg(a + 19, &o->settle_params.threshold_cdeg))
            DIE("invalid --settle-threshold value '%s' (degrees, "
                "two decimals at most)", a + 19);
        o->settle = true;
    } else if (strncmp(a, "--settle-give-up=", 17) == 0) {
        if (!parse_ulong(a + 17, 1, UINT32_MAX, &v))
            DIE("invalid --settle-give-up value '%s'", a + 17);
        o->settle_params.give_up_s = (uint32_t)v;
        o->settle = true;
    } else if (strncmp(a, "--power=", 8) == 0) {
        if (!parse_power(a + 8, &o->power))
            DIE("invalid --power value '%s'", a + 8);
    } else if (strncmp(a, "--node=", 7) == 0) {
        /* The name is one word of a line a parser splits on spaces. */
        for (const char *c = a + 7; *c != '\0'; c++)
            if (*c == ' ' || (*c >= '\t' && *c <= '\r'))
                DIE("invalid --node value '%s' (no whitespace)", a + 7);
        strncpy(o->node_name, a + 7, sizeof(o->node_name) - 1);
    } else if (strcmp(a, "--dblbuff") == 0) {
        o->dblbuff = true;
    } else if (strcmp(a, "--no-dblbuff") == 0) {
        o->dblbuff = false;
    } else if (strcmp(a, "--help") == 0) {
        usage(stdout, prog);
        return EXIT_OK;
    } else if (strcmp(a, "--version") == 0) {
        printf("probe (unix): dw1000 %s / bitters %s\n",
               DW1000_VERSION_FULL, bitters_version());
        return EXIT_OK;
    } else if (strcmp(a, "--") == 0) {
        return PROBE_PARSE_END;
    } else {
        fprintf(stderr, "%s: unknown option %s\n", prog, a);
        usage(stderr, prog);
        return EXIT_USAGE;
    }
    return PROBE_PARSE_GO_ON;
}

/* The verb, and the options it is given checked against it. */
static int
parse_verb(struct probe_options *o, const char *verb)
{
    const char *prog = o->prog;

    /* The verb: a canonical role name, read through the one table that
     * spells them (<dw1000/probe/role.h>), or a read-back. */
    o->verb = verb;
    if      (strcmp(verb, "info")   == 0) o->action = ACTION_INFO;
    else if (strcmp(verb, "config") == 0) o->action = ACTION_CONFIG;
    else if (strcmp(verb, "power")  == 0) o->action = ACTION_POWER;
    else if (!dw1000_probe_role_lookup(verb, &o->role)) {
        fprintf(stderr, "%s: unknown role '%s'\n", prog, verb);
        usage(stderr, prog);
        return EXIT_USAGE;
    }

    enum action         action = o->action;
    dw1000_probe_role_t role   = o->role;

    o->is_twr = action == ACTION_ROLE &&
                (role == DW1000_PROBE_ROLE_TWR_INIT ||
                 role == DW1000_PROBE_ROLE_TWR_RESP);

    /* An option meant for one role and given to another is refused rather
     * than ignored: a run that silently dropped --settle would look like
     * one that settled. */
    if ((o->twr.ss && !o->is_twr) ||
        (o->warmup_set && !(action == ACTION_ROLE &&
                            role == DW1000_PROBE_ROLE_TWR_INIT)) ||
        (o->gap_set && !(action == ACTION_ROLE &&
                         role == DW1000_PROBE_ROLE_TX)) ||
        (o->jitter_us &&
         !(action == ACTION_ROLE && role == DW1000_PROBE_ROLE_TX)) ||
        (o->jitter_us && o->delayed.lead_us) ||
        (o->delayed.lead_us &&
         !(action == ACTION_ROLE && role == DW1000_PROBE_ROLE_TX)) ||
        ((o->delayed.io || o->delayed.cpu_busy_us) && !o->delayed.lead_us) ||
        (o->settle && !(action == ACTION_ROLE &&
                        role == DW1000_PROBE_ROLE_RX))) {
        fprintf(stderr, "%s: an option given does not apply to '%s'\n",
                prog, verb);
        return EXIT_USAGE;
    }
    if (o->settle && !dw1000_probe_settle_params_valid(&o->settle_params)) {
        fprintf(stderr, "%s: these settle values cannot settle: the give-up "
                "must cover the windows, a window one reading\n", prog);
        return EXIT_USAGE;
    }
    return PROBE_PARSE_GO_ON;
}

/* The verb's positional arguments: addresses, a count or seconds. */
static int
parse_positional(struct probe_options *o, char **args, int nargs)
{
    const char *prog = o->prog;
    unsigned long v;
    int           want     = 0;     /* positional arguments the verb takes */

    if (o->action == ACTION_ROLE) {
        switch (o->role) {
        case DW1000_PROBE_ROLE_TWR_INIT:
        case DW1000_PROBE_ROLE_TWR_RESP:  want = 3;                  break;
        case DW1000_PROBE_ROLE_TX:        want = 1;                  break;
        case DW1000_PROBE_ROLE_RX:        want = o->settle ? 0 : 1;  break;
        case DW1000_PROBE_ROLE_TEMPERATURE:
                                          want = nargs > 0 ? 1 : 0;  break;
        default:                                                     break;
        }
    }
    if (nargs != want) {
        usage(stderr, prog);
        return EXIT_USAGE;
    }

    if (o->is_twr) {
        if (!parse_addr(args[0], &o->twr.own_addr) ||
            !parse_addr(args[1], &o->twr.peer_addr)) {
            fprintf(stderr, "%s: invalid address\n", prog);
            return EXIT_USAGE;
        }
        args += 2;
    }
    if (o->is_twr ||
        (o->action == ACTION_ROLE && o->role == DW1000_PROBE_ROLE_TX)) {
        if (!parse_ulong(args[0], 1, LONG_MAX, &v)) {
            fprintf(stderr, "%s: invalid count '%s'\n", prog, args[0]);
            return EXIT_USAGE;
        }
        o->count = (long)v;
        o->twr.count = o->count;
    } else if (want == 1) {
        /* rx and temperature: seconds, bounded so that the sampling
         * arithmetic stays in range. */
        if (!parse_ulong(args[0], o->role == DW1000_PROBE_ROLE_RX ? 1 : 0,
                         UINT32_MAX / 1000, &o->seconds)) {
            fprintf(stderr, "%s: invalid seconds '%s'\n", prog, args[0]);
            return EXIT_USAGE;
        }
    }

    if (o->is_twr && !dw1000_probe_twr_params_valid(&o->twr)) {
        fprintf(stderr, "%s: these twr values cannot run: the two "
                "addresses must differ\n", prog);
        return EXIT_USAGE;
    }
    return PROBE_PARSE_GO_ON;
}

/* argv into o, every refusal made before the chip is touched: the exit
 * code to leave with, or PROBE_PARSE_GO_ON for a run. */
static int
parse_args(int argc, char *argv[], struct probe_options *o)
{
    const char *prog = argv[0];
    int         rc;

    probe_options_default(o, prog);

    while (argc > 1 && argv[1][0] == '-') {
        const char *a = argv[1];
        const char *why;

        /* The radio's own options, spelt by the library so that a board
         * takes exactly the same ones. */
        switch (dw1000_probe_radio_option(&o->radio, a, &why)) {
        case DW1000_PROBE_RADIO_OPTION_SET:
            argc--; argv++;
            continue;
        case DW1000_PROBE_RADIO_OPTION_BAD:
            fprintf(stderr, "%s: %s: %s\n", prog, a, why);
            return EXIT_USAGE;
        case DW1000_PROBE_RADIO_OPTION_NONE:
            break;
        }

        rc = parse_option(o, a);
        if (rc == PROBE_PARSE_END) {
            argc--; argv++;
            break;
        }
        if (rc != PROBE_PARSE_GO_ON)
            return rc;
        argc--; argv++;
    }

    if (argc < 2) {
        usage(stderr, prog);
        return EXIT_USAGE;
    }

    if ((rc = parse_verb(o, argv[1])) != PROBE_PARSE_GO_ON)
        return rc;
    if ((rc = parse_positional(o, argv + 2, argc - 2)) != PROBE_PARSE_GO_ON)
        return rc;

    if (o->node_name[0] == '\0') {
        if (gethostname(o->node_name, sizeof(o->node_name) - 1) != 0)
            strcpy(o->node_name, "-");
    }

    /* The combination, by the driver's rule, before the chip is touched:
     * a refused radio is a usage error, not a run that fails half-way. */
    {
        const char *why;

        if (!dw1000_probe_radio_resolve(&o->radio, o->power,
                                        &o->probe_radio, &why)) {
            fprintf(stderr, "%s: %s\n", prog, why);
            return EXIT_USAGE;
        }
    }
    return PROBE_PARSE_GO_ON;
}


/*======================================================================*/
/* Bring-up and tear-down                                                */
/*======================================================================*/

/* --rt if asked, then the scheduling as the kernel has it, said: whether
 * the run is real-time. */
static bool
set_scheduling(bool rt)
{
    bool realtime;

    /* --rt, before the first thread: bitters' GPIO thread, made when the
     * interrupt callback is registered, inherits the caller's
     * scheduling, and the role runs on the caller's thread. bitters_reduced_latency() locks the memory and
     * goes to SCHED_FIFO at its own level; the level is then lowered by
     * one (PROBE_RT_PRIORITY). */
    if (rt) {
        int err = bitters_reduced_latency();
        if (err < 0) {
            errno = -err;
            DIE_ERRNO("--rt: SCHED_FIFO or the memory lock was refused"
                      " (it wants root)");
        }
        const struct sched_param sp = { .sched_priority = PROBE_RT_PRIORITY };
        err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        if (err != 0) {
            errno = err;
            DIE_ERRNO("--rt: SCHED_FIFO %d was refused", PROBE_RT_PRIORITY);
        }
    }
    /* Every run says how it is scheduled, as the kernel has it rather
     * than as the options asked: a probe started under chrt is real-time
     * without --rt, and records from the two instruments must not be
     * mixed. Only --rt locks the memory. */
    {
        struct sched_param cur;
        int policy;
        int err = pthread_getschedparam(pthread_self(), &policy, &cur);
        if (err != 0) {
            errno = err;
            DIE_ERRNO("unable to read this thread's scheduling");
        }
        realtime = (policy == SCHED_FIFO) || (policy == SCHED_RR);
        if (realtime)
            INFO("Scheduling: %s %d%s",
                 policy == SCHED_FIFO ? "SCHED_FIFO" : "SCHED_RR",
                 cur.sched_priority, rt ? ", memory locked" : "");
        else
            INFO("Scheduling: ordinary");
    }
    return realtime;
}

/* The Pi (bitters, scheduling, pins, bus) and the chip, configured and
 * checked against the tx options: whether the run is real-time. Any
 * failure DIEs. Not const: dw1000_configure() takes the radio so. */
static bool
bring_up(struct probe_options *o)
{
    bool realtime;

    INFO("probe (unix): dw1000 %s / bitters %s",
        DW1000_VERSION_FULL, bitters_version());
    INFO("PID = %d", getpid());
    INFO("Antenna delay tx=%u / rx=%u",
        o->radio.tx_antenna_delay, o->radio.rx_antenna_delay);

    if (bitters_init() < 0)
        DIE_ERRNO("bitters library initialisation failed");

    realtime = set_scheduling(o->rt);

    struct bitters_gpio_cfg reset_cfg = {
        .dir    = BITTERS_GPIO_DIR_OUTPUT,
        .defval = 1, /* active-low: inactive is high */
        .label  = "dw1000-reset",
    };
    struct bitters_gpio_cfg irq_cfg = {
        .dir       = BITTERS_GPIO_DIR_INPUT,
        .interrupt = BITTERS_GPIO_INTERRUPT_RISING_EDGE,
        .label     = "dw1000-int",
    };
    struct bitters_gpio_cfg wakeup_cfg = {
        .dir    = BITTERS_GPIO_DIR_OUTPUT,
        .defval = 1,
        .label  = "dw1000-wakeup",
    };
    if (bitters_gpio_pin_enable(&dw1000_reset, &reset_cfg) < 0 ||
        bitters_gpio_pin_enable(&dw1000_wakeup, &wakeup_cfg) < 0 ||
        bitters_gpio_pin_enable(&dw1000_irq, &irq_cfg) < 0)
        DIE_ERRNO("unable to configure gpio for dw1000");

    if (bitters_spi_enable(&dw1000_spi, &dw1000_spi_cfg) < 0)
        DIE_ERRNO("unable to configure spi for dw1000");

    /* dw1000_init() keeps the pointer, so the copy the switch writes to
     * is static rather than automatic; the template above stays const. */
    static dw1000_config_t dw1000_config_run;
    dw1000_config_run                  = dw1000_config;
    dw1000_config_run.dblbuff          = o->dblbuff;
    dw1000_config_run.tx_antenna_delay = o->radio.tx_antenna_delay;
    dw1000_config_run.rx_antenna_delay = o->radio.rx_antenna_delay;
    /* --io listens for the whole run, which is the driver's keep-on: the
     * delayed tx role refuses io without it. No other role sets it. */
    dw1000_config_run.rx_keep_on       = o->delayed.io == DW1000_PROBE_IO_KEEP;

    dw1000_init(&dw0, &dw1000_config_run);
    /* init -> hardreset -> initialise, as every other host of this
     * driver brings the DW1000 up, the sniffer's included
     * (sniffer/app/unix/uwb_dw1000.c). */
    dw1000_hardreset(&dw0);
    if (dw1000_initialise(&dw0) < 0)
        DIE("DW1000 not identified");

    if (dw1000_configure(&dw0, &o->probe_radio) < 0)
        DIE("DW1000 radio configuration rejected");

    /* Only now is the airtime known, and a lead within it is one the
     * driver refuses for every frame. */
    if ((o->delayed.lead_us != 0) &&
        (DW1000_USEC_TO_CLOCK((uint64_t)o->delayed.lead_us) <=
         dw1000_tx_get_preamble_airtime(&dw0)))
        DIE("--lead=%" PRIu32 " is not above the preamble airtime, %.0f us",
            o->delayed.lead_us,
            DW1000_CLOCK_TO_USEC(dw1000_tx_get_preamble_airtime(&dw0)));

    /* And a jitter past the gap less the frame's airtime would overlap
     * two frames, the second refused. */
    if (o->jitter_us > dw1000_probe_tx_jitter_max_us(&dw0, o->gap_us))
        DIE("--jitter=%" PRIu32 " is above %" PRIu32 " us, the gap less"
            " the frame's airtime", o->jitter_us,
            dw1000_probe_tx_jitter_max_us(&dw0, o->gap_us));

    return realtime;
}

/* Read back off the chip, not echoed from the config: the two are
 * the same only when the chip honoured what it was asked. Printed
 * once at start-up, never inside an exchange: it is SPI traffic.
 * The identical lines come out of a board shell's `probe info`,
 * `probe config` and `probe power`, so the two platforms diff
 * directly. A role run prints the configuration and the power, so
 * that every run's log says what the radio was; a read-back prints
 * what it was asked for and nothing else. */
static void
report_radio(enum action action)
{
    dw1000_radio_state_t st;
    char                 text[DW1000_PROBE_INFO_MAX > DW1000_RADIO_STATE_MAX
                              ? DW1000_PROBE_INFO_MAX
                              : DW1000_RADIO_STATE_MAX];

    if (action == ACTION_INFO) {
        dw1000_probe_info_format(text, sizeof(text), &dw0);
        print_lines(text);
    }
    if (action != ACTION_POWER) {
        dw1000_get_radio_state(&dw0, &st);
        dw1000_radio_state_format(text, sizeof(text), &st);
        print_lines(text);
    }
    if (action != ACTION_CONFIG) {
        dw1000_probe_power_format(text, sizeof(text), &dw0);
        INFO("%s", text);
    }
}

static void
tear_down(void)
{
    if (bitters_spi_disable(&dw1000_spi) < 0)
        WARN_ERRNO("unable to disable spi for dw1000");
    if (bitters_gpio_pin_disable(&dw1000_irq) < 0)
        WARN_ERRNO("unable to disable the irq pin for dw1000");
    if (bitters_gpio_pin_disable(&dw1000_wakeup) < 0)
        WARN_ERRNO("unable to disable the wakeup pin for dw1000");
    if (bitters_gpio_pin_disable(&dw1000_reset) < 0)
        WARN_ERRNO("unable to disable the reset pin for dw1000");
}


/*======================================================================*/
/* The roles                                                             */
/*======================================================================*/

/* PROBE_TXTEST=1: the rawest possible transmit, bypassing the exchange,
 * the receiver and the event pass entirely: write, start, poll
 * TXFRS. A listener that hears this and not the exchange indicts the
 * exchange's interaction; one that hears neither indicts bring-up. */
static void
txtest(void)
{
    uint8_t f[20];
    int     done = 0, started = 0;
    int     count = atoi(getenv("PROBE_TXTEST"));
    if (count < 1) count = 100;
    for (int i = 0; i < (int)sizeof f; i++) f[i] = (uint8_t)i;
    const uint32_t budget_us = 5000 + (uint32_t)
        ((dw1000_tx_get_frame_airtime(&dw0, sizeof f + 2) * 1000000u
          + DW1000_TIME_CLOCK_HZ - 1) / DW1000_TIME_CLOCK_HZ);
    for (int n = 0; n < count; n++) {
        dw1000_txrx_off(&dw0);
        dw1000_tx_write_frame_data(&dw0, f, sizeof f, 0);
        int rc = dw1000_tx_fctrl(&dw0, sizeof f + 2, 0,
                                 DW1000_TX_IMMEDIATE);
        if (rc == 0)
            rc = dw1000_tx_start(&dw0, DW1000_TX_IMMEDIATE);
        if (rc == 0) started++;
        /* Until the frame is reported out, or its airtime and 5 ms
         * more have gone: a slow radio setting outlasts a fixed wait. */
        uint32_t waited = 0;
        bool     sent;
        while (!(sent = dw1000_tx_is_status_done(&dw0)) &&
               waited < budget_us) {
            dw1000_sleep(100);
            waited += 100;
        }
        if (sent) done++;
        dw1000_tx_clear_status_done(&dw0);
        /* 200 ms pitch, so 100 frames span 20 s: a listener attached
         * remotely starts ~5 s late, and a 2 s burst at
         * 20 ms was caught only at its tail (11-30 of 100). At this
         * pitch: 99 of 100. Change it and the count means nothing. */
        dw1000_sleep(waited < 200000 ? 200000 - waited : 0);
    }
    printf("TXTEST: %d/%d started, %d saw TXFRS\n", started, count, done);
    dw1000_txrx_off(&dw0);
}

static int
run_twr(const struct probe_options *o)
{
    if (o->role == DW1000_PROBE_ROLE_TWR_RESP) {
        struct dw1000_probe_twr_resp_result result =
            dw1000_probe_twr_resp_run(&dw0, &o->twr, o->node_name,
                                      line_buf_append);
        line_buf_dump();
        INFO("twr_resp: %" PRIu32 " POLLs answered, %" PRIu32
            " REPORTs sent", result.polled, result.answered);
        /* Only worth a line when it happened: an unconfirmed REPORT send
         * is the difference between "the peer did not hear us" and "we
         * never got it out", and the peer cannot tell them apart. */
        if (result.report_failed > 0)
            INFO("twr_resp: %" PRIu32 " REPORT send(s) unconfirmed",
                 result.report_failed);
    } else {
        struct dw1000_probe_twr_init_result result =
            dw1000_probe_twr_init_run(&dw0, &o->twr, o->node_name,
                                      line_buf_append);
        if (result.failed)
            DIE("twr_init: the warm-up was refused");
        line_buf_dump();
        INFO("twr_init: %" PRIu32 "/%" PRIu32
             " resolved (warmup=%ld, not counted)",
            result.resolved, result.attempted, o->twr.warmup);
    }
    return EXIT_OK;
}

/* Why the tx role refused to run, one WARN line. */
static void
tx_warn_refusal(const struct dw1000_probe_tx_result *result)
{
    switch (result->refusal) {
    case DW1000_PROBE_TX_REFUSED_JITTER:
        WARN("tx: --jitter is above what the gap leaves room for");
        break;
    case DW1000_PROBE_TX_REFUSED_IO_KEEP:
        WARN("tx: --io=keep needs rx_keep_on in the radio"
             " configuration");
        break;
    case DW1000_PROBE_TX_REFUSED_IO_REARM:
        WARN("tx: --io=rearm needs rx_keep_on off in the radio"
             " configuration");
        break;
    case DW1000_PROBE_TX_REFUSED_STRESS_DUTY:
        WARN("tx: --cpu wants a busy time above 0 and below its"
             " period");
        break;
    case DW1000_PROBE_TX_REFUSED_STRESS_PIN:
        WARN("tx: --cpu could not pin the sender to its processor,"
             " so the stress would not run beside it");
        break;
    case DW1000_PROBE_TX_REFUSED_STRESS_CLOCK:
        if (result->stress_step_us == 0)
            WARN("tx: --cpu needs a host clock that moves, and it"
                 " did not");
        else
            WARN("tx: --cpu wants a period of at least two steps"
                 " of the host clock, %" PRIu32 " us each",
                 result->stress_step_us);
        break;
    case DW1000_PROBE_TX_REFUSED_IO_START:
        WARN("tx: --io could not start the receiver");
        break;
    case DW1000_PROBE_TX_REFUSED_INTERVAL:
        WARN("tx: the sampling interval is out of range");
        break;
    case DW1000_PROBE_TX_REFUSED_STRESS_THREAD:
    default:
        WARN("tx: the --cpu stress could not be started: it wants"
             " root, and one level above this process it must stay"
             " below SCHED_FIFO 50, the kernel's interrupt threads");
        break;
    }
}

/* The delayed (--lead) run's summary: the sends, the load, the driver's
 * latency line. */
static void
tx_report_delayed(const struct probe_options *o,
                  const struct dw1000_probe_tx_result *result, bool realtime)
{
    const struct dw1000_probe_tx_delayed_params *delayed = &o->delayed;
    const char *io = delayed->io == DW1000_PROBE_IO_KEEP  ? "io"       :
                     delayed->io == DW1000_PROBE_IO_REARM ? "io rearm" :
                                                            NULL;
    char load[48];

    if (delayed->cpu_busy_us)
        snprintf(load, sizeof(load), "%s%scpu %" PRIu32 "/%" PRIu32
                 " us", io ? io : "", io ? ", " : "",
                 delayed->cpu_busy_us, delayed->cpu_period_us);
    else
        snprintf(load, sizeof(load), "%s", io ? io : "baseline");
    INFO("tx: %" PRIu32 "/%ld started, %" PRIu32 " late, %" PRIu32
         " busy, %" PRIu32 " refused, %" PRIu32 " completed, %"
         PRIu32 " consumed, lead %" PRIu32 " us, load %s%s",
         result->started, o->count, result->late, result->busy,
         result->refused, result->completed, result->consumed,
         delayed->lead_us, load, realtime ? ", rt" : "");
    if (delayed->cpu_busy_us)
        INFO("tx: %" PRIu32 " stress period%s missed",
             result->stress_missed,
             result->stress_missed == 1 ? "" : "s");
    if (delayed->io)
        INFO("tx: %" PRIu32 " frame%s heard between the sends",
             result->received, result->received == 1 ? "" : "s");
#if DW1000_WITH_PROFILING && DW1000_WITH_EXTENDED_SEND
    /* The driver's own line, the same bytes every stack prints. */
    dw1000_tx_late_counters_t late;
    dw1000_tx_latency_t       lat;
    char                      text[160];

    dw1000_tx_get_late_counters(&dw0, &late);
    dw1000_tx_get_latency(&dw0, &lat);
    dw1000_tx_latency_format(text, sizeof(text), &lat, &late);
    INFO("%s", text);
#endif
}

static int
run_tx(const struct probe_options *o, bool realtime)
{
#if DW1000_WITH_EXTENDED_SEND
    struct dw1000_probe_tx_result result = o->delayed.lead_us
        ? dw1000_probe_tx_delayed_run(&dw0, o->count, o->gap_us, &o->delayed,
                                      DW1000_PROBE_SAMPLE_INTERVAL_MS,
                                      o->node_name, line_buf_append)
        : dw1000_probe_tx_run(&dw0, o->count, o->gap_us, o->jitter_us,
                              DW1000_PROBE_SAMPLE_INTERVAL_MS,
                              o->node_name, line_buf_append);
#else
    /* --lead is refused at parsing without the extended send. */
    struct dw1000_probe_tx_result result =
        dw1000_probe_tx_run(&dw0, o->count, o->gap_us, o->jitter_us,
                            DW1000_PROBE_SAMPLE_INTERVAL_MS,
                            o->node_name, line_buf_append);
#endif
    line_buf_dump();
    if (result.failed) {
        tx_warn_refusal(&result);
        return EXIT_ERROR;
    }
    if (o->delayed.lead_us) {
        tx_report_delayed(o, &result, realtime);
    } else {
        if (o->jitter_us)
            INFO("tx: %" PRIu32 "/%ld started, %" PRIu32 " completed, %"
                 PRIu32 " consumed, jitter %" PRIu32 " us%s",
                 result.started, o->count, result.completed,
                 result.consumed, o->jitter_us, realtime ? ", rt" : "");
        else
            INFO("tx: %" PRIu32 "/%ld started, %" PRIu32 " completed, %"
                 PRIu32 " consumed%s", result.started, o->count,
                 result.completed, result.consumed,
                 realtime ? ", rt" : "");
    }
    /* Apart, so that a run says which path took them over. */
    INFO("tx: %" PRIu32 " consumed by a send, %" PRIu32
         " by a receiver start", result.consumed_in_send,
         result.consumed - result.consumed_in_send);
    INFO("tx: %" PRIu32 " frame%s more than %" PRIu32 " us behind"
         " the slot, the furthest %" PRIu32 " us", result.behind,
         result.behind == 1 ? "" : "s", result.behind_slack_us,
         result.behind_max_us);
    return EXIT_OK;
}

static int
run_rx(const struct probe_options *o)
{
    struct dw1000_probe_rx_result result = o->settle
        ? dw1000_probe_rx_settle_run(&dw0, &o->settle_params,
                                     o->node_name, line_buf_append)
        : dw1000_probe_rx_run(&dw0, (uint32_t)o->seconds,
                              DW1000_PROBE_SAMPLE_INTERVAL_MS,
                              o->node_name, line_buf_append);
    line_buf_dump();
    if (result.failed) {
        WARN("rx: failed to start the receiver");
        return EXIT_ERROR;
    }
    INFO("rx: %" PRIu32 " frame%s received over %" PRIu32 ".%" PRIu32 " s",
         result.received, result.received == 1 ? "" : "s",
         result.elapsed_ds / 10, result.elapsed_ds % 10);
    INFO("rx: %" PRIu32 " frames REJECTED by the chip "
         "(rx_error: bad CRC, PHR, SFD timeout)", result.rejected);
    INFO("rx: %" PRIu32 " receiver overrun%s (rx_error: both buffers"
         " held, frames lost)", result.overruns,
         result.overruns == 1 ? "" : "s");
    if (o->settle)
        INFO("rx: %s", dw1000_probe_settle_state_name(result.settle));
    return EXIT_OK;
}

static int
run_temperature(const struct probe_options *o)
{
    struct dw1000_probe_temperature_result result =
        dw1000_probe_temperature_run(&dw0, (uint32_t)o->seconds,
                                     DW1000_PROBE_SAMPLE_INTERVAL_MS,
                                     o->node_name, line_buf_append);
    line_buf_dump();
    INFO("temperature: %" PRIu32 " sample%s", result.samples,
         result.samples == 1 ? "" : "s");
    return EXIT_OK;
}

/* The role argv chose, on the interrupt line, then the radio shut down:
 * the exit code. */
static int
run_role(const struct probe_options *o, bool realtime)
{
    int rc = EXIT_OK;

    if (bitters_gpio_irq_callback(&dw1000_irq, dw1000_irq_cb, NULL) < 0)
        DIE_ERRNO("failed to attach DW1000 IRQ callback");

    if (getenv("PROBE_TXTEST") != NULL) {
        txtest();
        return rc;
    }

    switch (o->role) {
    case DW1000_PROBE_ROLE_TWR_RESP:
    case DW1000_PROBE_ROLE_TWR_INIT:
        rc = run_twr(o);
        break;
    case DW1000_PROBE_ROLE_TX:
        rc = run_tx(o, realtime);
        break;
    case DW1000_PROBE_ROLE_RX:
        rc = run_rx(o);
        break;
    case DW1000_PROBE_ROLE_TEMPERATURE:
        rc = run_temperature(o);
        break;
    default:
        break;
    }

    /* Shut the radio down before tearing down the pins and the bus. No
     * event pass follows: the role that ran them has returned, and
     * nothing else runs one, so no callback can re-arm the receiver
     * after this. */
    dw1000_txrx_off(&dw0);
    return rc;
}


/*======================================================================*/
/* main                                                                  */
/*======================================================================*/

int
main(int argc, char *argv[])
{
    struct probe_options o;
    bool                 realtime;
    int                  rc;

    rc = parse_args(argc, argv, &o);
    if (rc != PROBE_PARSE_GO_ON)
        return rc;

    realtime = bring_up(&o);
    report_radio(o.action);

    rc = o.action == ACTION_ROLE ? run_role(&o, realtime) : EXIT_OK;

    tear_down();
    free(line_buf);

    return rc;
}
