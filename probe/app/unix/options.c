/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The Unix probe's argv into struct probe_options (options.h); main.c
 * brings the chip up and runs what it asked for.
 */

/* glibc's extensions, gethostname() among them under a strict -std. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <dw1000/dw1000.h>
#include <dw1000/dw1000_send.h>
#include <dw1000/probe/exchange.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/settle.h>
#include <dw1000/probe/smoke.h>
#include <dw1000/probe/solo.h>
#include <dw1000/probe/spitime.h>

#include "options.h"


/*======================================================================*/
/* argv                                                                  */
/*======================================================================*/

void
usage(FILE *out, const char *prog)
{
    fprintf(out,
        "usage: %s [options] <role> <arguments> [options]\n"
        "\n"
        "roles:\n"
        "  twr init <own_addr> <peer_addr> <count>\n"
        "  twr resp <own_addr> <count>\n"
        "              the two-node exchange; addresses in hex accepted\n"
        "              (0xc939); the initiator records (TWR lines); for\n"
        "              twr resp, count is the most POLLs to answer, the\n"
        "              initiator's warm-up included, and it stops when\n"
        "              the initiator stops; twr resp\n"
        "              answers whoever polls it, so it takes no\n"
        "              peer address; twr init refuses own == peer\n"
        "  tx <count>  transmit count frames, --gap apart; with --lead,\n"
        "              each a delayed send carrying its timestamp\n"
        "  rx <seconds>\n"
        "              listen, counting received and rejected frames\n"
        "  rx          with --settle: listen until the die settles\n"
        "  temperature [<seconds>]\n"
        "              radio stopped, sample the die; no seconds: one\n"
        "              reading\n"
        "  rxoffstep send <cycles>\n"
        "  rxoffstep receive <seconds>\n"
        "              the counter's advance with the receiver off against\n"
        "              on: the sender's cycle of frames (ROSTEPTX lines), the\n"
        "              receiver's stamps of them (ROSTEPRX lines)\n"
        "  spitime <count>\n"
        "              time each driver operation count times, 1 to %u\n"
        "              (SPIOP lines, one per path: octets on the bus,\n"
        "              median, P99, min, max, net and raw)\n"
        "  smoke       check the reset line, the SPI bus at both speeds\n"
        "              and with the receiver on, the interrupt line, the\n"
        "              chip's clock and its sensors, one SMOKE line each;\n"
        "              sends nothing without --tx; exit status 2 when a\n"
        "              check fails\n"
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
        "  --run=ID          the run's id, run= on every line (default:\n"
        "                    UTC time to the second and the node,\n"
        "                    20261215T143201-rpi-a)\n"
        "  --dblbuff         double-buffered receive (default)\n"
        "  --no-dblbuff      single-buffered, to compare against\n"
        "  --rxauto          the chip re-enables the receiver itself after\n"
        "                    each frame (RXAUTR); for a receiver only\n"
        "  --no-rxauto       the driver re-enables it (default)\n"
        "  --rearm-stamp     rx: the driver dates its receiver re-enable,\n"
        "                    and the role prints a REARM line (one SPI\n"
        "                    access more per frame)\n"
        "  --rt              the probe's threads SCHED_FIFO, below the\n"
        "                    kernel's interrupt threads, its memory locked;\n"
        "                    wants root\n"
        "options, one role:\n"
        "  --ss              twr_*: single-sided exchange, three frames\n"
        "  --warmup=N        twr init: uncounted exchanges first (default 5)\n"
        "  --cir             twr_*: log the CIR of every frame of an exchange\n"
        "                    this node receives, a CIR line each, written\n"
        "                    between exchanges; slows the replies, so a\n"
        "                    run with it is not comparable with one without\n"
        "  --payload=BYTES   twr_*: pad each frame this node sends to BYTES\n"
        "                    octets on the air, CRC included, 14..127,\n"
        "                    when it is shorter (REPORT, 60, is never\n"
        "                    cut; default: no padding); each end pads\n"
        "                    what it sends, so give both ends the same\n"
        "                    value\n"
        "  --reply-lead=US   twr resp: RESPONSE a delayed send, its RMARKER\n"
        "                    US us after the POLL's RX timestamp\n"
        "  --reply-wait=US   twr resp: RESPONSE sent at once, once the host\n"
        "                    has waited US us from taking the POLL\n"
        "                    (default for both: at once, no wait); one of\n"
        "                    the two, US from one frame's airtime plus\n"
        "                    the host's setup (2000 us) to the frame\n"
        "                    timeout less both; the initiator learns it\n"
        "                    from REPORT\n"
        "  --pre-rx-us=US    twr resp: the receiver listens for the last US\n"
        "                    us before REPORT is sent, 1..1900 (the report\n"
        "                    delay less 100 us; default: idle)\n"
        "  --pre-rx-gap-us=G twr resp, with --pre-rx-us: the receiver is\n"
        "                    taken down G us before REPORT is sent, the\n"
        "                    radio idle until then; US + G at most 1900\n"
        "                    (default 0: taken down by the send)\n"
        "  --gap=MS          tx: between frames (default 10); twr init:\n"
        "                    between exchanges (default 20), which must\n"
        "                    cover the CIR lines' write at both ends\n"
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
        "  --leads=MS,MS     rxoffstep send: the long and the short lead\n"
        "                    (default 17,2)\n"
        "  --gap=MS          rxoffstep send: after each frame, whole ms,\n"
        "                    1 to 40 (default 10)\n"
        "  --rxon            rxoffstep send: the receiver on between the sends\n"
        "                    (default: never on)\n"
        "  --idleoff         rxoffstep send: the Y and W frames too\n"
        "  --cancel          rxoffstep send: the C send too, armed and\n"
        "                    taken back, never on the air\n"
        "  --dsweep=MS,...   rxoffstep send: a D frame at each lead\n"
        "  --sweep=MS,...    rxoffstep send: a W frame after each idle time\n"
        "  --onsweep=MS,...  rxoffstep send: a V frame after each on time\n"
        "                    (the leads and the lists: ms, three decimals\n"
        "                    at most, up to 40, eight per list)\n"
        "  --count=N         smoke: DEV_ID reads of spi_read, spi_rx and\n"
        "                    spi_tx, 1 to %u (default %u); speeds makes\n"
        "                    a tenth of them at each speed\n"
        "  --tx              smoke: spi_tx sends a frame every %u reads;\n"
        "                    puts frames on the air (skipped without)\n"
        "  --force           smoke: runs on past a failed bring-up (reset\n"
        "                    check, identification), to diagnose it\n"
        "\n"
        "  --help            this, and exit\n"
        "  --version         the probe's driver and bitters, and exit\n",
        prog, (unsigned)DW1000_PROBE_SPITIME_COUNT_MAX,
        (unsigned)DW1000_PROBE_SMOKE_COUNT_MAX,
        (unsigned)DW1000_PROBE_SMOKE_COUNT_DEFAULT,
        (unsigned)DW1000_PROBE_SMOKE_TX_READS);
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
    errno = 0;
    v = strtoul(s, &end, 10);
    if (errno == ERANGE || *end != '\0' || v < min || v > max)
        return false;
    *out = v;
    return true;
}


/*======================================================================*/
/* Options                                                               */
/*======================================================================*/

void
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
        .run_name      = {0},
        .dblbuff       = PROBE_DBLBUFF_DEFAULT,
        .rxauto        = false,
        .rearm_stamp   = false,
        .action        = ACTION_ROLE,
        .role          = DW1000_PROBE_ROLE__COUNT,
        .count         = 0,
        .seconds       = 0,
        .rxoffstep     = DW1000_PROBE_RXOFFSTEP_PARAMS_DEFAULT,
        .rxoffstep_set   = false,
        .rxoffstep_send  = false,
        .smoke         = { .count = DW1000_PROBE_SMOKE_COUNT_DEFAULT },
        .count_set     = false,
    };
    o->rxoffstep.app = "probe-unix";

    dw1000_probe_radio_default(
        &o->radio,
        DW1000_METER_TO_CLOCK(PROBE_ANTENNA_DELAY_ROUNDTRIP_M) / 2,
        DW1000_METER_TO_CLOCK(PROBE_ANTENNA_DELAY_ROUNDTRIP_M) / 2);
}

/* The value options, one seen flag each: a second use in one command
 * line is refused, since one value has to decide. Each name is its own
 * entry, so --code then --tx-code, two spellings for one field, is not
 * a repeat. Reset by every parse_args(). */
static struct {
    const char *name;
    bool        seen;
} value_options[] = {
    { "--warmup",           false },
    { "--payload",          false },
    { "--reply-lead",       false },
    { "--reply-wait",       false },
    { "--pre-rx-us",        false },
    { "--pre-rx-gap-us",    false },
    { "--gap",              false },
    { "--jitter",           false },
    { "--lead",             false },
    { "--io",               false },
    { "--cpu",              false },
    { "--settle-window",    false },
    { "--settle-windows",   false },
    { "--settle-threshold", false },
    { "--settle-give-up",   false },
    { "--leads",            false },
    { "--dsweep",           false },
    { "--sweep",            false },
    { "--onsweep",          false },
    { "--count",            false },
    { "--tx",               false },
    { "--force",            false },
    { "--power",            false },
    { "--node",             false },
    { "--run",              false },
    { "--channel",          false },
    { "--bitrate",          false },
    { "--prf",              false },
    { "--preamble",         false },
    { "--pac",              false },
    { "--code",             false },
    { "--tx-code",          false },
    { "--rx-code",          false },
    { "--sfd",              false },
    { "--antenna-delay",    false },
    { "--tx-antenna-delay", false },
    { "--rx-antenna-delay", false },
};

/* A value option given a second time DIEs, before its value is read. The
 * name is the text before '='; --io, --tx and --force are the ones
 * that stand bare. */
static void
refuse_repeat(const char *a)
{
    const char *eq   = strchr(a, '=');
    size_t      nlen = eq != NULL ? (size_t)(eq - a) : strlen(a);

    for (size_t i = 0; i < sizeof(value_options) / sizeof(value_options[0]);
         i++) {
        if (strlen(value_options[i].name) != nlen ||
            strncmp(a, value_options[i].name, nlen) != 0)
            continue;
        if (eq == NULL && strcmp(value_options[i].name, "--io") != 0 &&
            strcmp(value_options[i].name, "--tx") != 0 &&
            strcmp(value_options[i].name, "--force") != 0)
            return;
        if (value_options[i].seen)
            DIE("%s given twice: one value decides", value_options[i].name);
        value_options[i].seen = true;
        return;
    }
}

/* One option of the probe's own (the radio's are the library's): its
 * value into o, PROBE_PARSE_GO_ON; "--", PROBE_PARSE_END; --version,
 * PROBE_PARSE_VERSION; --help or a refusal, the exit code. A bad value
 * DIEs. */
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
    } else if (strcmp(a, "--cir") == 0) {
#if !DW1000_WITH_ACCUMULATOR
        DIE("--cir needs the driver's accumulator read"
            " (DW1000_WITH_ACCUMULATOR)");
#endif
        o->twr.cir = true;
    } else if (strncmp(a, "--payload=", 10) == 0) {
        if (!parse_ulong(a + 10, DW1000_PROBE_TWR_PAYLOAD_MIN,
                         DW1000_PROBE_TWR_PAYLOAD_MAX, &v))
            DIE("invalid --payload value '%s' (%d..%d octets, CRC included)",
                a + 10, DW1000_PROBE_TWR_PAYLOAD_MIN,
                DW1000_PROBE_TWR_PAYLOAD_MAX);
        o->twr.payload = (uint8_t)v;
    } else if (strncmp(a, "--reply-lead=", 13) == 0 ||
               strncmp(a, "--reply-wait=", 13) == 0) {
        const bool lead = a[8] == 'l';

        if (!parse_ulong(a + 13, 1, UINT32_MAX, &v))
            DIE("invalid %.12s value '%s'", a, a + 13);
        if (o->twr.reply != DW1000_PROBE_REPLY_IMMEDIATE)
            DIE("--reply-lead and --reply-wait exclude each other");
        o->twr.reply    = lead ? DW1000_PROBE_REPLY_LEAD
                               : DW1000_PROBE_REPLY_WAIT;
        o->twr.reply_us = (uint32_t)v;
    } else if (strncmp(a, "--pre-rx-us=", 12) == 0) {
        const uint32_t hi = o->twr.report_delay_us -
                            DW1000_PROBE_TWR_PRE_RX_MARGIN_US;

        if (!parse_ulong(a + 12, 1, hi, &v))
            DIE("invalid --pre-rx-us value '%s' (1..%u us, the report "
                "delay less %u us)", a + 12, hi,
                DW1000_PROBE_TWR_PRE_RX_MARGIN_US);
        o->twr.pre_rx_us = (uint32_t)v;
    } else if (strncmp(a, "--pre-rx-gap-us=", 16) == 0) {
        /* The pair's bound is parse_verb()'s. */
        const uint32_t hi = o->twr.report_delay_us -
                            DW1000_PROBE_TWR_PRE_RX_MARGIN_US;

        if (!parse_ulong(a + 16, 1, hi, &v))
            DIE("invalid --pre-rx-gap-us value '%s' (1..%u us, the report "
                "delay less %u us)", a + 16, hi,
                DW1000_PROBE_TWR_PRE_RX_MARGIN_US);
        o->twr.pre_rx_gap_us = (uint32_t)v;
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
        if (!dw1000_probe_parse_cdeg(a + 19,
                                     &o->settle_params.threshold_cdeg))
            DIE("invalid --settle-threshold value '%s' (degrees, "
                "two decimals at most)", a + 19);
        o->settle = true;
    } else if (strncmp(a, "--settle-give-up=", 17) == 0) {
        if (!parse_ulong(a + 17, 1, UINT32_MAX, &v))
            DIE("invalid --settle-give-up value '%s'", a + 17);
        o->settle_params.give_up_s = (uint32_t)v;
        o->settle = true;
    } else if (strncmp(a, "--leads=", 8) == 0) {
        uint32_t leads[2];

        if (dw1000_probe_rxoffstep_parse_ms(a + 8, leads, 2) != 2)
            DIE("invalid --leads value '%s' (FIRST,FIRED, ms)", a + 8);
        o->rxoffstep.first_us = leads[0];
        o->rxoffstep.fired_us = leads[1];
        o->rxoffstep_set      = true;
    } else if (strcmp(a, "--rxon") == 0) {
        o->rxoffstep.rxon = true;
        o->rxoffstep_set  = true;
    } else if (strcmp(a, "--idleoff") == 0) {
        o->rxoffstep.idleoff = true;
        o->rxoffstep_set     = true;
    } else if (strcmp(a, "--cancel") == 0) {
        o->rxoffstep.cancel = true;
        o->rxoffstep_set    = true;
    } else if (strncmp(a, "--dsweep=", 9) == 0) {
        size_t n = dw1000_probe_rxoffstep_parse_ms(a + 9, o->rxoffstep.dsweep_us,
                                                 DW1000_PROBE_RXOFFSTEP_SWEEP_MAX);
        if (n == 0)
            DIE("invalid --dsweep value '%s' (ms,...)", a + 9);
        o->rxoffstep.dsweeps = (uint8_t)n;
        o->rxoffstep_set     = true;
    } else if (strncmp(a, "--sweep=", 8) == 0) {
        size_t n = dw1000_probe_rxoffstep_parse_ms(a + 8, o->rxoffstep.sweep_us,
                                                 DW1000_PROBE_RXOFFSTEP_SWEEP_MAX);
        if (n == 0)
            DIE("invalid --sweep value '%s' (ms,...)", a + 8);
        o->rxoffstep.sweeps = (uint8_t)n;
        o->rxoffstep_set    = true;
    } else if (strncmp(a, "--onsweep=", 10) == 0) {
        size_t n = dw1000_probe_rxoffstep_parse_ms(a + 10,
                                                 o->rxoffstep.onsweep_us,
                                                 DW1000_PROBE_RXOFFSTEP_SWEEP_MAX);
        if (n == 0)
            DIE("invalid --onsweep value '%s' (ms,...)", a + 10);
        o->rxoffstep.onsweeps = (uint8_t)n;
        o->rxoffstep_set      = true;
    } else if (strncmp(a, "--count=", 8) == 0) {
        if (!parse_ulong(a + 8, 1, DW1000_PROBE_SMOKE_COUNT_MAX, &v))
            DIE("invalid --count value '%s' (1..%u)", a + 8,
                (unsigned)DW1000_PROBE_SMOKE_COUNT_MAX);
        o->smoke.count = (uint32_t)v;
        o->count_set   = true;
    } else if (strcmp(a, "--tx") == 0) {
        o->smoke.tx = true;
    } else if (strcmp(a, "--force") == 0) {
        o->force = true;
    } else if (strncmp(a, "--power=", 8) == 0) {
        if (!dw1000_probe_parse_power(a + 8, &o->power))
            DIE("invalid --power value '%s'", a + 8);
    } else if (strncmp(a, "--node=", 7) == 0) {
        /* The name is one word of a line a parser splits on spaces. */
        for (const char *c = a + 7; *c != '\0'; c++)
            if (*c == ' ' || (*c >= '\t' && *c <= '\r'))
                DIE("invalid --node value '%s' (no whitespace)", a + 7);
        if (strlen(a + 7) >= sizeof(o->node_name))
            DIE("invalid --node value '%s' (at most %zu characters)", a + 7,
                sizeof(o->node_name) - 1);
        strncpy(o->node_name, a + 7, sizeof(o->node_name) - 1);
    } else if (strncmp(a, "--run=", 6) == 0) {
        /* One word of a line, as the node name is. */
        for (const char *c = a + 6; *c != '\0'; c++)
            if (*c == ' ' || (*c >= '\t' && *c <= '\r'))
                DIE("invalid --run value '%s' (no whitespace)", a + 6);
        if (strlen(a + 6) >= sizeof(o->run_name))
            DIE("invalid --run value '%s' (at most %zu characters)", a + 6,
                sizeof(o->run_name) - 1);
        strncpy(o->run_name, a + 6, sizeof(o->run_name) - 1);
    } else if (strcmp(a, "--dblbuff") == 0) {
        o->dblbuff = true;
    } else if (strcmp(a, "--no-dblbuff") == 0) {
        o->dblbuff = false;
    } else if (strcmp(a, "--rxauto") == 0) {
        o->rxauto = true;
    } else if (strcmp(a, "--no-rxauto") == 0) {
        o->rxauto = false;
    } else if (strcmp(a, "--rearm-stamp") == 0) {
        o->rearm_stamp = true;
    } else if (strcmp(a, "--help") == 0) {
        usage(stdout, prog);
        return EXIT_OK;
    } else if (strcmp(a, "--version") == 0) {
        return PROBE_PARSE_VERSION;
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
parse_verb(struct probe_options *o, const char *verb, const char *end)
{
    const char *prog = o->prog;

    /* The verb: a canonical role name (with its end word for twr), read
     * through the one table that spells them (<dw1000/probe/role.h>), or
     * a read-back. */
    o->verb = verb;
    if      (strcmp(verb, "info")   == 0) o->action = ACTION_INFO;
    else if (strcmp(verb, "config") == 0) o->action = ACTION_CONFIG;
    else if (strcmp(verb, "power")  == 0) o->action = ACTION_POWER;
    else if (strcmp(verb, "twr_init") == 0 ||
             strcmp(verb, "twr_resp") == 0) {
        fprintf(stderr, "%s: unknown role '%s' (now: twr %s)\n", prog,
                verb, verb + 4);
        return EXIT_USAGE;
    } else if (strcmp(verb, "twr") == 0 && end == NULL) {
        fprintf(stderr, "%s: twr needs init or resp\n", prog);
        usage(stderr, prog);
        return EXIT_USAGE;
    } else if (!dw1000_probe_role_lookup(verb, end, &o->role)) {
        if (strcmp(verb, "twr") == 0)
            fprintf(stderr, "%s: twr: '%s' is neither init nor resp\n",
                    prog, end);
        else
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
    const bool is_twr_init = action == ACTION_ROLE &&
                             role == DW1000_PROBE_ROLE_TWR_INIT;
    const bool is_rxoffstep  = action == ACTION_ROLE &&
                             role == DW1000_PROBE_ROLE_RXOFFSTEP;

    if ((o->twr.ss && !o->is_twr) ||
        (o->twr.cir && !o->is_twr) ||
        (o->twr.payload != 0 && !o->is_twr) ||
        (o->twr.reply != DW1000_PROBE_REPLY_IMMEDIATE &&
         !(action == ACTION_ROLE && role == DW1000_PROBE_ROLE_TWR_RESP)) ||
        ((o->twr.pre_rx_us != 0 || o->twr.pre_rx_gap_us != 0) &&
         !(action == ACTION_ROLE && role == DW1000_PROBE_ROLE_TWR_RESP)) ||
        (o->warmup_set && !(action == ACTION_ROLE &&
                            role == DW1000_PROBE_ROLE_TWR_INIT)) ||
        (o->gap_set && !(is_twr_init || is_rxoffstep ||
                         (action == ACTION_ROLE &&
                          role == DW1000_PROBE_ROLE_TX))) ||
        (o->rxoffstep_set && !is_rxoffstep) ||
        ((o->count_set || o->smoke.tx || o->force) &&
         !(action == ACTION_ROLE && role == DW1000_PROBE_ROLE_SMOKE)) ||
        (o->jitter_us &&
         !(action == ACTION_ROLE && role == DW1000_PROBE_ROLE_TX)) ||
        (o->jitter_us && o->delayed.lead_us) ||
        (o->delayed.lead_us &&
         !(action == ACTION_ROLE && role == DW1000_PROBE_ROLE_TX)) ||
        ((o->delayed.io || o->delayed.cpu_busy_us) && !o->delayed.lead_us) ||
        (o->settle && !(action == ACTION_ROLE &&
                        role == DW1000_PROBE_ROLE_RX))) {
        fprintf(stderr, "%s: an option given does not apply to '%s%s%s'\n",
                prog, verb, end != NULL ? " " : "", end != NULL ? end : "");
        return EXIT_USAGE;
    }
    if (o->twr.pre_rx_gap_us != 0 && o->twr.pre_rx_us == 0) {
        fprintf(stderr, "%s: --pre-rx-gap-us needs --pre-rx-us\n", prog);
        return EXIT_USAGE;
    }
    if (o->twr.pre_rx_us + o->twr.pre_rx_gap_us >
        o->twr.report_delay_us - DW1000_PROBE_TWR_PRE_RX_MARGIN_US) {
        fprintf(stderr, "%s: --pre-rx-us and --pre-rx-gap-us together are "
                "at most %u us (the report delay less %u us)\n", prog,
                o->twr.report_delay_us - DW1000_PROBE_TWR_PRE_RX_MARGIN_US,
                DW1000_PROBE_TWR_PRE_RX_MARGIN_US);
        return EXIT_USAGE;
    }
    if (o->settle && !dw1000_probe_settle_params_valid(&o->settle_params)) {
        fprintf(stderr, "%s: these settle values cannot settle: the give-up "
                "must cover the windows, a window one reading\n", prog);
        return EXIT_USAGE;
    }
    return PROBE_PARSE_GO_ON;
}

/* rxoffstep's two arguments: the side, then cycles (send) or seconds
 * (receive). The cycle's options belong to the sender, and the receiving
 * side refuses them. */
static int
parse_rxoffstep(struct probe_options *o, char **args)
{
    const char *prog = o->prog;
    const char *why;
    unsigned long v;

    if (strcmp(args[0], "send") == 0) {
        o->rxoffstep_send = true;
    } else if (strcmp(args[0], "receive") != 0) {
        fprintf(stderr, "%s: rxoffstep: '%s' is neither send nor receive\n",
                prog, args[0]);
        return EXIT_USAGE;
    } else if (o->rxoffstep_set || o->gap_set) {
        fprintf(stderr, "%s: an option given does not apply to 'rxoffstep"
                " receive'\n", prog);
        return EXIT_USAGE;
    }

    if (!parse_ulong(args[1], 1, o->rxoffstep_send ? UINT32_MAX
                                                 : UINT32_MAX / 1000, &v)) {
        fprintf(stderr, "%s: invalid %s '%s'\n", prog,
                o->rxoffstep_send ? "cycles" : "seconds", args[1]);
        return EXIT_USAGE;
    }
    if (!o->rxoffstep_send) {
        o->seconds = v;
        return PROBE_PARSE_GO_ON;
    }

    o->rxoffstep.cycles = (uint32_t)v;
    if (o->gap_set)
        o->rxoffstep.gap_us = o->gap_us;
    if (!dw1000_probe_rxoffstep_params_valid(&o->rxoffstep, &why)) {
        fprintf(stderr, "%s: these rxoffstep values cannot run: %s\n",
                prog, why);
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
        case DW1000_PROBE_ROLE_TWR_INIT:  want = 3;                  break;
        case DW1000_PROBE_ROLE_TWR_RESP:  want = 2;                  break;
        case DW1000_PROBE_ROLE_TX:        want = 1;                  break;
        case DW1000_PROBE_ROLE_RX:        want = o->settle ? 0 : 1;  break;
        case DW1000_PROBE_ROLE_TEMPERATURE:
                                          want = nargs > 0 ? 1 : 0;  break;
        case DW1000_PROBE_ROLE_RXOFFSTEP:   want = 2;                  break;
        case DW1000_PROBE_ROLE_SPITIME:   want = 1;                  break;
        case DW1000_PROBE_ROLE_SMOKE:     want = 0;                  break;
        default:                                                     break;
        }
    }
    if (nargs != want) {
        usage(stderr, prog);
        return EXIT_USAGE;
    }

    if (o->is_twr) {
        const bool init = o->role == DW1000_PROBE_ROLE_TWR_INIT;

        if (!dw1000_probe_parse_addr(args[0], &o->twr.own_addr) ||
            (init &&
             !dw1000_probe_parse_addr(args[1], &o->twr.peer_addr))) {
            fprintf(stderr, "%s: invalid address\n", prog);
            return EXIT_USAGE;
        }
        args += init ? 2 : 1;
    }
    if (o->action == ACTION_ROLE && o->role == DW1000_PROBE_ROLE_RXOFFSTEP)
        return parse_rxoffstep(o, args);
    if (o->action == ACTION_ROLE && o->role == DW1000_PROBE_ROLE_SPITIME) {
        if (!parse_ulong(args[0], 1, DW1000_PROBE_SPITIME_COUNT_MAX, &v)) {
            fprintf(stderr, "%s: invalid count '%s' (1..%u)\n", prog,
                    args[0], DW1000_PROBE_SPITIME_COUNT_MAX);
            return EXIT_USAGE;
        }
        o->count = (long)v;
        return PROBE_PARSE_GO_ON;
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

    /* --gap is the tx role's own field and, for twr init, the time
     * between two exchanges. */
    if (o->is_twr && o->gap_set)
        o->twr.gap_us = o->gap_us;
    if (o->is_twr &&
        (!dw1000_probe_twr_params_valid(&o->twr) ||
         (o->role == DW1000_PROBE_ROLE_TWR_INIT &&
          o->twr.own_addr == o->twr.peer_addr))) {
        /* The gap is the cause when the shortest one would run, the
         * reply time when the same values at once would. */
        struct dw1000_probe_twr_params shortest = o->twr;
        struct dw1000_probe_twr_params at_once  = o->twr;

        shortest.gap_us   = 1;
        at_once.reply     = DW1000_PROBE_REPLY_IMMEDIATE;
        at_once.reply_us  = 0;
        if (o->twr.reply != DW1000_PROBE_REPLY_IMMEDIATE &&
            dw1000_probe_twr_params_valid(&at_once))
            fprintf(stderr, "%s: these twr values cannot run: a reply "
                    "time of %lu us is outside %u..%lu us, the host's "
                    "setup to the frame timeout less it\n", prog,
                    (unsigned long)o->twr.reply_us,
                    DW1000_PROBE_TWR_REPLY_SETUP_US,
                    (unsigned long)(o->twr.frame_timeout_us >
                                    DW1000_PROBE_TWR_REPLY_SETUP_US
                                    ? o->twr.frame_timeout_us -
                                      DW1000_PROBE_TWR_REPLY_SETUP_US
                                    : 0));
        else if (o->twr.gap_us != 0 &&
            !dw1000_probe_twr_params_valid(&o->twr) &&
            dw1000_probe_twr_params_valid(&shortest))
            fprintf(stderr, "%s: these twr values cannot run: a gap of "
                    "%lu ms leaves the responder's wait for the next POLL "
                    "(%lu ms) too short\n", prog,
                    (unsigned long)(o->twr.gap_us / 1000u),
                    (unsigned long)(o->twr.poll_timeout_us / 1000u));
        else
            fprintf(stderr, "%s: these twr values cannot run: the two "
                    "addresses must differ, the gap be above 0\n", prog);
        return EXIT_USAGE;
    }
    return PROBE_PARSE_GO_ON;
}

/* Options given after the role's arguments, the order a board's shell
 * takes (`probe rxoffstep send 150 --rxon`), moved in front of the verb,
 * in their order, so that the loop of parse_args() reads them as if they
 * led and every check of an option holds wherever it was given. After
 * the verb a word is an option when it starts with "--" and is more
 * than that, which no positional argument (an address, a count, a side)
 * does; a "--" before the verb ends the options, and nothing after it
 * moves. */
static void
hoist_options(int argc, char *argv[])
{
    int verb = 1;

    for (; verb < argc && argv[verb][0] == '-'; verb++)
        if (strcmp(argv[verb], "--") == 0)
            return;

    for (int i = verb + 1; i < argc; i++) {
        if (strncmp(argv[i], "--", 2) != 0 || argv[i][2] == '\0')
            continue;

        char *opt = argv[i];

        memmove(&argv[verb + 1], &argv[verb],
                (size_t)(i - verb) * sizeof(argv[0]));
        argv[verb++] = opt;
    }
}

/* argv into o, every refusal made before the chip is touched: the exit
 * code to leave with, PROBE_PARSE_GO_ON for a run, or
 * PROBE_PARSE_VERSION for the caller to print the version. */
int
parse_args(int argc, char *argv[], struct probe_options *o)
{
    const char *prog = argv[0];
    int         rc;

    probe_options_default(o, prog);
    for (size_t i = 0; i < sizeof(value_options) / sizeof(value_options[0]);
         i++)
        value_options[i].seen = false;

    hoist_options(argc, argv);
    while (argc > 1 && argv[1][0] == '-') {
        const char *a = argv[1];
        const char *why;

        refuse_repeat(a);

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

    /* twr is the one verb with an end word after it (init or resp);
     * every other verb is followed by its positional arguments. */
    {
        const bool twr  = strcmp(argv[1], "twr") == 0;
        const char *end = twr && argc > 2 ? argv[2] : NULL;
        const int  used = end != NULL ? 3 : 2;

        if ((rc = parse_verb(o, argv[1], end)) != PROBE_PARSE_GO_ON)
            return rc;
        if ((rc = parse_positional(o, argv + used, argc - used))
            != PROBE_PARSE_GO_ON)
            return rc;
    }

    if (o->node_name[0] == '\0') {
        if (gethostname(o->node_name, sizeof(o->node_name) - 1) != 0)
            strcpy(o->node_name, "-");
    }
    if (o->run_name[0] == '\0')
        probe_run_default(o->run_name, sizeof(o->run_name), time(NULL),
                          o->node_name);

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
/* The run, as the library takes it                                      */
/*======================================================================*/

void
probe_run_default(char *buf, size_t len, time_t now, const char *node)
{
    struct tm utc;
    size_t    n = 0;

    if (len == 0)
        return;
    buf[0] = '\0';
    if (gmtime_r(&now, &utc) != NULL)
        n = strftime(buf, len, "%Y%m%dT%H%M%S-", &utc);
    snprintf(buf + n, len - n, "%s", node);
}

bool
probe_cmd_join(char *buf, size_t len, int argc, char *const argv[])
{
    static const char safe[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz"
        "0123456789_@%+=:,./-";
    size_t pos = 0;

#define PUT(c)                                                          \
    do {                                                                \
        if (pos + 1 >= len)                                             \
            goto too_long;                                              \
        buf[pos++] = (c);                                               \
    } while (0)

    for (int i = 0; i < argc; i++) {
        const char *w     = argv[i];
        const bool  quote = w[0] == '\0' || w[strspn(w, safe)] != '\0';

        if (i > 0)
            PUT(' ');
        if (quote)
            PUT('\'');
        for (; *w != '\0'; w++) {
            if (*w == '\'') {
                PUT('\''); PUT('\\'); PUT('\''); PUT('\'');
            } else {
                PUT(*w);
            }
        }
        if (quote)
            PUT('\'');
    }
#undef PUT
    if (len > 0)
        buf[pos] = '\0';
    return true;

too_long:
    if (len > 0)
        buf[0] = '\0';
    return false;
}

void
probe_params_from_options(const struct probe_options *o,
                          struct dw1000_probe_params *p)
{
    dw1000_probe_params_default(p, o->role, o->radio.tx_antenna_delay,
                                o->radio.rx_antenna_delay);
    p->radio          = o->radio;
    p->power          = o->power;
    p->dblbuff        = o->dblbuff;
    p->rxauto         = o->rxauto;
    p->rearm_stamp    = o->rearm_stamp;
    p->rt             = o->rt;
    p->twr            = o->twr;
    p->count          = o->count;
    p->gap_us         = o->gap_us;
    p->jitter_us      = o->jitter_us;
    p->delayed        = o->delayed;
    p->seconds        = (uint32_t)o->seconds;
    p->interval_ms    = DW1000_PROBE_SAMPLE_INTERVAL_MS;
    p->settle         = o->settle;
    p->settle_params  = o->settle_params;
    p->rxoffstep_send = o->rxoffstep_send;
    p->rxoffstep      = o->rxoffstep;
    p->spitime.count  = (uint32_t)o->count;
    p->spitime.frame_wait_us = DW1000_PROBE_SPITIME_FRAME_WAIT_US;
    p->spitime.app    = "probe-unix";
    p->smoke          = o->smoke;
    p->force          = o->force;
}
