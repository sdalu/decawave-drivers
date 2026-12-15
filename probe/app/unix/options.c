/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * The Unix probe's argv into struct probe_options (options.h): the
 * library's parser (<dw1000/probe/args.h>) for the run's values, this
 * host's own options beside it; main.c brings the chip up and runs
 * what it asked for.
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
#include <dw1000/probe/args.h>
#include <dw1000/probe/check.h>
#include <dw1000/probe/exchange.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/settle.h>
#include <dw1000/probe/solo.h>
#include <dw1000/probe/spitime.h>

#include "options.h"


/*======================================================================*/
/* argv                                                                  */
/*======================================================================*/

static void
put_line(void *ctx, const char *line)
{
    fprintf((FILE *)ctx, "%s\n", line);
}

void
usage(FILE *out, const char *prog)
{
    dw1000_probe_args_usage(put_line, out, prog, PROBE_CMDS);
    fprintf(out,
        "\n"
        "this host's options, every role:\n"
        "  --node=NAME           the origin node= every line carries;\n"
        "                        default: this host's name\n"
        "  --run=ID              the run's id, run= on every line; default:\n"
        "                        UTC time to the second and the node,\n"
        "                        20261215T143201-rpi-a\n"
        "  --rt                  the probe's threads SCHED_FIFO, below the\n"
        "                        kernel's interrupt threads, its memory\n"
        "                        locked; wants root\n"
        "  --help                this, and exit\n"
        "  --version             the probe's driver and bitters, and exit\n"
        "  (--dblbuff is this host's default, --no-rxauto too; the\n"
        "  antenna delays default to %u ticks each way)\n",
        (unsigned)(DW1000_METER_TO_CLOCK(PROBE_ANTENNA_DELAY_ROUNDTRIP_M) / 2));
}


/*======================================================================*/
/* Options                                                               */
/*======================================================================*/

void
probe_options_default(struct probe_options *o, const char *prog)
{
    const uint16_t antd =
        DW1000_METER_TO_CLOCK(PROBE_ANTENNA_DELAY_ROUNDTRIP_M) / 2;

    memset(o, 0, sizeof(*o));
    o->prog   = prog;
    o->action = ACTION_ROLE;
    dw1000_probe_params_default(&o->params, DW1000_PROBE_ROLE__COUNT,
                                antd, antd);
    o->params.dblbuff       = PROBE_DBLBUFF_DEFAULT;
    o->params.rxoffstep.app = "probe-unix";
    o->params.spitime.app   = "probe-unix";
}

/* One word of a line, which a parser splits on spaces, into @p buf. */
static int
one_word(const char *opt, const char *v, char *buf, size_t len, char *err,
         size_t errlen)
{
    for (const char *c = v; *c != '\0'; c++)
        if (*c == ' ' || (*c >= '\t' && *c <= '\r')) {
            snprintf(err, errlen, "--%s=%s: one word, no whitespace", opt, v);
            return -1;
        }
    if (*v == '\0' || strlen(v) >= len) {
        snprintf(err, errlen, "--%s=%s: 1 to %zu characters", opt, v,
                 len - 1);
        return -1;
    }
    snprintf(buf, len, "%s", v);
    return 0;
}

/* This host's options: the library's parser hands over every option no
 * row of its table names (dw1000_probe_args_hook_t). */
static int
host_option(void *ctx, const char *arg, dw1000_probe_cmd_t cmd,
            struct dw1000_probe_params *p, char *err, size_t errlen)
{
    struct probe_options *o = ctx;
    const char *name = NULL;
    bool       *seen = NULL;

    (void)cmd;
    if (strncmp(arg, "--node=", 7) == 0 || strcmp(arg, "--node") == 0)
        name = "node", seen = &o->node_set;
    else if (strncmp(arg, "--run=", 6) == 0 || strcmp(arg, "--run") == 0)
        name = "run", seen = &o->run_set;
    else if (strcmp(arg, "--rt") == 0)
        name = "rt", seen = &o->rt_set;
    else
        return DW1000_PROBE_ARGS_NOT_MINE;

    if (*seen) {
        snprintf(err, errlen, "--%s given twice: one value decides", name);
        return -1;
    }
    *seen = true;
    if (strcmp(name, "rt") == 0) {
        p->rt = true;
        return 0;
    }
    if (strchr(arg, '=') == NULL) {
        snprintf(err, errlen, "--%s needs a value", name);
        return -1;
    }
    return name[0] == 'n'
        ? one_word(name, arg + 7, o->node_name, sizeof(o->node_name), err,
                   errlen)
        : one_word(name, arg + 6, o->run_name, sizeof(o->run_name), err,
                   errlen);
}

/* argv into o, every refusal made before the chip is touched: the exit
 * code to leave with, PROBE_PARSE_GO_ON for a run, or
 * PROBE_PARSE_VERSION for the caller to print the version. */
int
parse_args(int argc, char *argv[], struct probe_options *o)
{
    const char *prog = argv[0];
    char        err[256];
    const struct dw1000_probe_args_cfg cfg = {
        .cmds = PROBE_CMDS, .hook = host_option, .ctx = o,
    };

    probe_options_default(o, prog);

    /* --help and --version answer whatever else is given. */
    for (int i = 1; i < argc && strcmp(argv[i], "--") != 0; i++) {
        if (strcmp(argv[i], "--help") == 0) {
            usage(stdout, prog);
            return EXIT_OK;
        }
        if (strcmp(argv[i], "--version") == 0)
            return PROBE_PARSE_VERSION;
    }

    if (dw1000_probe_args_parse(argc - 1, argv + 1, &cfg, &o->params,
                                &o->args, err, sizeof(err)) < 0) {
        fprintf(stderr, "%s: %s\n", prog, err);
        return EXIT_USAGE;
    }
    switch (o->args.cmd) {
    case DW1000_PROBE_CMD_INFO:   o->action = ACTION_INFO;   break;
    case DW1000_PROBE_CMD_CONFIG: o->action = ACTION_CONFIG; break;
    case DW1000_PROBE_CMD_POWER:  o->action = ACTION_POWER;  break;
    default:                      o->action = ACTION_ROLE;   break;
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

        if (!dw1000_probe_radio_resolve(&o->params.radio, o->params.power,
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
