/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The Unix probe's argv: what it accepts, its defaults, and the exit
 * codes it answers with. Free of bitters, so that a host test can run it.
 */

#ifndef DW1000_PROBE_OPTIONS_H
#define DW1000_PROBE_OPTIONS_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/rxoffstep.h>
#include <dw1000/probe/exchange.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/run.h>
#include <dw1000/probe/settle.h>
#include <dw1000/probe/smoke.h>
#include <dw1000/probe/solo.h>
#include <dw1000/probe/spitime.h>

#define EXIT_OK		0
#define EXIT_USAGE	1
#define EXIT_ERROR	2

#define WARN(x, ...)					\
    fprintf(stderr, x "\n", ##__VA_ARGS__)

#define DIE(x, ...)					\
    do {						\
	fprintf(stderr, x "\n", ##__VA_ARGS__);	\
	exit(EXIT_ERROR);				\
    } while(0)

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

/* Double-buffered receive unless --no-dblbuff: the chip's configuration
 * (main.c) and the options' default both start from it. */
#define PROBE_DBLBUFF_DEFAULT 1

/* What argv asked for: a role, or one of the read-backs. */
enum action { ACTION_ROLE, ACTION_INFO, ACTION_CONFIG, ACTION_POWER };

/* parse_args()'s answers besides an exit code, which is never negative:
 * go on with the run, (from parse_option() alone) "--" ended the
 * options, and --version was asked for: main() prints it, since the
 * bitters half of it is not this file's to know, and exits EXIT_OK.
 * EXIT_OK is 0, so 0 cannot be the go-on. */
#define PROBE_PARSE_GO_ON   (-1)
#define PROBE_PARSE_END     (-2)
#define PROBE_PARSE_VERSION (-3)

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
    /* The run's id, `run=` on every line: --run, or by default the UTC
     * time to the second and the node (probe_run_default()). */
    char     run_name[64];
    /* Default on, as the config template has it. The switch exists so a
     * bench run can interleave the two modes without rebuilding between
     * them, which is the only way to compare them against the same air.
     */
    bool     dblbuff;
    /* RXAUTR, off unless --rxauto: a sender keeps it off (the driver's
     * README), and a receiver may want the chip to re-enable itself, to
     * compare the two against the same air. */
    bool     rxauto;
    /* The driver's re-arm stamp (dw1000_config_t::rx_rearm_stamp), off
     * unless --rearm-stamp: one SPI access more per frame, for the rx
     * role's REARM line. */
    bool     rearm_stamp;
    struct dw1000_probe_radio radio;

    /* rxoffstep: its cycle, and which side runs; rxoffstep_set when one of
     * its options was given, which the receiving side refuses. */
    struct dw1000_probe_rxoffstep_params rxoffstep;
    bool     rxoffstep_set;
    bool     rxoffstep_send;

    /* smoke: the DEV_ID reads of its read checks (--count), count_set
     * when given, spi_tx's sends (--tx), and running on past a failed
     * bring-up (--force): every other role refuses all three. */
    struct dw1000_probe_smoke_params smoke;
    bool     count_set;
    bool     force;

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

/* The usage text, naming prog, to out. */
void usage(FILE *out, const char *prog);

/* o set to every option's default, prog its program name. */
void probe_options_default(struct probe_options *o, const char *prog);

/* argv into o, every refusal made before the chip is touched: the exit
 * code to leave with, PROBE_PARSE_VERSION for --version, or
 * PROBE_PARSE_GO_ON for a run. A bad option value DIEs (EXIT_ERROR). */
int  parse_args(int argc, char *argv[], struct probe_options *o);

/* The command as typed, for the PARAMS line: argv's words joined by one
 * space, each quoted for a POSIX shell when it holds anything but
 * [A-Za-z0-9_@%+=:,./-], into buf. Called before parse_args(), which
 * reorders argv. False, buf empty, when it does not fit len. */
bool probe_cmd_join(char *buf, size_t len, int argc, char *const argv[]);

/* The default run id, when --run is not given: @p now in UTC to the
 * second, a dash, then @p node, cut to fit @p len (`20261215T143201-
 * rpi-a`): the two ends of a run started together join by hand. */
void probe_run_default(char *buf, size_t len, time_t now, const char *node);

/* What o asked for, as the library's params (<dw1000/probe/run.h>):
 * every value a role is run with comes from here. */
void probe_params_from_options(const struct probe_options *o,
                               struct dw1000_probe_params *p);

#endif
