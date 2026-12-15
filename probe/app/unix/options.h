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
#include <dw1000/probe/args.h>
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
 * A default and no more: --antenna-delay=TICKS (and its tx/rx halves)
 * sets another for one run, in the ticks the SETUP line prints.
 */
#define PROBE_ANTENNA_DELAY_ROUNDTRIP_M 154.6

/* Double-buffered receive unless --no-dblbuff: the chip's configuration
 * (main.c) and the options' default both start from it. */
#define PROBE_DBLBUFF_DEFAULT 1

/* What argv asked for: a role, or one of the read-backs. */
enum action { ACTION_ROLE, ACTION_INFO, ACTION_CONFIG, ACTION_POWER };

/* parse_args()'s answers besides an exit code, which is never negative:
 * go on with the run, and --version was asked for: main() prints it,
 * since the bitters half of it is not this file's to know, and exits
 * EXIT_OK. EXIT_OK is 0, so 0 cannot be the go-on. */
#define PROBE_PARSE_GO_ON   (-1)
#define PROBE_PARSE_VERSION (-3)

/* The commands this application runs: every one the library has. */
#define PROBE_CMDS DW1000_PROBE_CMDS_ALL

/* What argv sets. The run's values are the library's parser's
 * (<dw1000/probe/args.h>), into params; what is left here is this
 * host's: the names its lines carry, and what parse_args() derives
 * before the chip is touched. */
struct probe_options {
    const char *prog;
    char     node_name[64];
    /* The run's id, `run=` on every line: --run, or by default the UTC
     * time to the second and the node (probe_run_default()). */
    char     run_name[64];
    bool     node_set, run_set, rt_set;

    enum action              action;
    struct dw1000_probe_args args;
    /* Every value the role runs with, defaults filled in: the params
     * main() describes the run with (dw1000_probe_run_set()). */
    struct dw1000_probe_params params;

    /* The radio, resolved from params by the driver's rule. */
    struct dw1000_radio  probe_radio;
};

/* The usage text, naming prog, to out: the library's, then this
 * host's own options. */
void usage(FILE *out, const char *prog);

/* o set to every default, prog its program name: the library's
 * (dw1000_probe_params_default()), this platform's antenna delays,
 * double buffering on. */
void probe_options_default(struct probe_options *o, const char *prog);

/* argv into o, every refusal made before the chip is touched: the exit
 * code to leave with, PROBE_PARSE_VERSION for --version, or
 * PROBE_PARSE_GO_ON for a run. A refusal is one line on stderr and
 * EXIT_USAGE. */
int  parse_args(int argc, char *argv[], struct probe_options *o);

/* The command as typed, for the PARAMS line: argv's words joined by one
 * space, each quoted for a POSIX shell when it holds anything but
 * [A-Za-z0-9_@%+=:,./-], into buf. False, buf empty, when it does not
 * fit len. */
bool probe_cmd_join(char *buf, size_t len, int argc, char *const argv[]);

/* The default run id, when --run is not given: @p now in UTC to the
 * second, a dash, then @p node, cut to fit @p len (`20261215T143201-
 * rpi-a`): the two ends of a run started together join by hand. */
void probe_run_default(char *buf, size_t len, time_t now, const char *node);

#endif
