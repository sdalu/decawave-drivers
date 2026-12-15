/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The Unix probe's argv (probe/app/unix/options.c), with no Pi and no
 * bitters: parse_args() on argv arrays, the struct probe_options it
 * fills and the code it returns. It checks:
 *
 *  - the defaults a bare run starts from;
 *  - every verb and role, and the positional arguments each takes,
 *    one too few and one too many refused (twr init 3: own, peer,
 *    count; twr resp 2: own, count);
 *  - twr init refusing own == peer, and a bad address, count or seconds;
 *  - every option's accepted forms with the value stored, and each
 *    refused form: a bad value DIEs, checked in a forked child by its
 *    exit status and the first words of its stderr;
 *  - --reply-lead and --reply-wait: twr resp's alone, one of the two,
 *    a reply time outside the host's setup to the frame timeout less it
 *    refused;
 *  - --payload's range, 14 to 127 octets, both ends taken by either
 *    twr role and one past each refused;
 *  - --pre-rx-us's range, 1 to 1900 us (the report delay less 100 us),
 *    twr resp's alone, one past each end refused;
 *  - --pre-rx-gap-us, twr resp's, with --pre-rx-us, the two together at
 *    most 1900 us;
 *  - an option given to a role it does not apply to, refused (spitime
 *    takes none of the roles' own);
 *  - the radio options reaching the probe's own parser, and its refusals;
 *  - --help and --version, and "--" ending the options;
 *  - an unknown option and an unknown verb, with their exit codes and
 *    their message's first words;
 *  - --run, one word like --node;
 *  - the command as typed (probe_cmd_join()): a word quoted for a shell
 *    only when it needs it, a quote in it escaped, one too long for
 *    PARAMS refused;
 *  - every role's PARAMS line made from a command line through
 *    probe_params_from_options(), the params main() runs the role with:
 *    each value the command gave, by its key, the command as typed, and
 *    the origin with the run's id.
 *
 * One line per case; a failing case says why on its own line. Run by
 * tests/tests-probe.sh.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/run.h>
#include <dw1000/probe/settle.h>
#include <dw1000/probe/solo.h>

#include "options.h"

#include "../common/check.h"

/* An argv, "probe" first, and its argc. */
#define ARGV(...)  ((char *[]){ "probe", __VA_ARGS__, NULL })
#define ARGC(v)    argc_of(v)

static int
argc_of(char **v)
{
    int n = 0;

    while (v[n] != NULL)
        n++;
    return n;
}


/*----------------------------------------------------------------------*/
/* Running parse_args()                                                 */
/*----------------------------------------------------------------------*/

/* What one parse said: its code, stdout, stderr; and for a run that
 * DIEd, the child's exit status (-1 when it did not exit). */
struct parsed {
    int  rc;
    int  status;
    char out[8192];
    char err[1024];
};

static struct parsed     p;
static struct probe_options o;

static void
slurp(FILE *f, char *buf, size_t size)
{
    size_t n;

    rewind(f);
    n = fread(buf, 1, size - 1, f);
    buf[n] = '\0';
    fclose(f);
}

/* parse_args() on argv, its stdout and stderr captured. When dies, it
 * runs in a forked child instead, since DIE exits: the child's exit
 * status goes to p.status, and o is left untouched. */
static void
parse(char **argv, bool dies)
{
    FILE *fo = tmpfile();
    FILE *fe = tmpfile();
    int   so, se;

    memset(&p, 0, sizeof(p));
    p.status = -1;
    if (fo == NULL || fe == NULL) {
        snprintf(p.err, sizeof(p.err), "no temporary file");
        return;
    }
    fflush(stdout);
    fflush(stderr);
    if (dies) {
        pid_t pid = fork();
        int   ws;

        if (pid == 0) {
            struct probe_options child;

            dup2(fileno(fo), STDOUT_FILENO);
            dup2(fileno(fe), STDERR_FILENO);
            parse_args(ARGC(argv), argv, &child);
            fflush(NULL);
            _exit(99);              /* it returned: it did not DIE */
        }
        if (pid > 0 && waitpid(pid, &ws, 0) == pid && WIFEXITED(ws))
            p.status = WEXITSTATUS(ws);
    } else {
        so = dup(STDOUT_FILENO);
        se = dup(STDERR_FILENO);
        dup2(fileno(fo), STDOUT_FILENO);
        dup2(fileno(fe), STDERR_FILENO);
        p.rc = parse_args(ARGC(argv), argv, &o);
        fflush(stdout);
        fflush(stderr);
        dup2(so, STDOUT_FILENO);
        dup2(se, STDERR_FILENO);
        close(so);
        close(se);
    }
    slurp(fo, p.out, sizeof(p.out));
    slurp(fe, p.err, sizeof(p.err));
}

static bool
starts(const char *s, const char *prefix)
{
    return strncmp(s, prefix, strlen(prefix)) == 0;
}

/* A captured text up to its first newline, for a one-line reason:
 * "%.*s" takes the two. */
#define LINE(s)  (int)strcspn((s), "\n"), (s)

/* A run that goes on: GO_ON and nothing said. */
#define WANT_GO_ON()                                                    \
    do {                                                                \
        if (p.rc != PROBE_PARSE_GO_ON)                                  \
            return REASON("rc %d, stderr '%.*s'", p.rc, LINE(p.err)); \
        if (p.err[0] != '\0' || p.out[0] != '\0')                       \
            return REASON("said '%.*s%.*s'", LINE(p.out), LINE(p.err)); \
    } while (0)

/* A refusal: EXIT_USAGE and stderr opening with prefix. */
#define WANT_USAGE(prefix)                                              \
    do {                                                                \
        if (p.rc != EXIT_USAGE)                                         \
            return REASON("rc %d, want EXIT_USAGE", p.rc);              \
        if (!starts(p.err, (prefix)))                                   \
            return REASON("stderr '%.*s', want '%s'", LINE(p.err), (prefix)); \
    } while (0)

#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond))                                                    \
            return REASON("%s", #cond);                                 \
    } while (0)


/*----------------------------------------------------------------------*/
/* 1. Defaults                                                          */
/*----------------------------------------------------------------------*/

static const char *
case_defaults(void)
{
    const struct dw1000_probe_settle_params sd =
        DW1000_PROBE_SETTLE_PARAMS_DEFAULT;
    struct dw1000_probe_radio rd;

    parse(ARGV("rx", "5"), false);
    WANT_GO_ON();
    CHECK(strcmp(o.prog, "probe") == 0);
    CHECK(o.twr.warmup == 5 && !o.warmup_set && !o.twr.ss && !o.twr.cir);
    CHECK(o.twr.payload == 0 && o.twr.pre_rx_us == 0 &&
          o.twr.pre_rx_gap_us == 0);
    CHECK(o.twr.reply == DW1000_PROBE_REPLY_IMMEDIATE && o.twr.reply_us == 0);
    CHECK(o.gap_us == DW1000_PROBE_TX_GAP_US && !o.gap_set);
    CHECK(o.jitter_us == 0);
    CHECK(o.delayed.lead_us == 0 && o.delayed.io == DW1000_PROBE_IO_NONE);
    CHECK(o.delayed.cpu_busy_us == 0 && o.delayed.cpu_period_us == 0);
    CHECK(!o.settle && !o.rt);
    CHECK(o.settle_params.interval_ms == sd.interval_ms);
    CHECK(o.settle_params.window_s == sd.window_s);
    CHECK(o.settle_params.windows == sd.windows);
    CHECK(o.settle_params.threshold_cdeg == sd.threshold_cdeg);
    CHECK(o.settle_params.give_up_s == sd.give_up_s);
    CHECK(o.power == DW1000_TX_POWER_AUTO);
    CHECK(o.dblbuff);
    CHECK(!o.rxauto);
    /* 154.6 m round trip: 16475 ticks each way. */
    CHECK(o.radio.tx_antenna_delay == 16475);
    CHECK(o.radio.rx_antenna_delay == 16475);
    dw1000_probe_radio_default(&rd, 16475, 16475);
    CHECK(o.radio.channel == rd.channel && o.radio.prf_mhz == rd.prf_mhz);
    CHECK(o.radio.bitrate_kbps == rd.bitrate_kbps);
    CHECK(o.radio.preamble == rd.preamble && o.radio.pac == rd.pac);
    CHECK(o.radio.tx_code == rd.tx_code && o.radio.rx_code == rd.rx_code);
    CHECK(o.radio.sfd_decawave == rd.sfd_decawave);
    /* No --node: the host's name, never empty. */
    CHECK(o.node_name[0] != '\0');
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 2. Verbs, roles and their positional arguments                       */
/*----------------------------------------------------------------------*/

static const char *
case_readbacks(void)
{
    static const struct {
        const char *verb;
        enum action action;
    } rb[] = {
        { "info",   ACTION_INFO   },
        { "config", ACTION_CONFIG },
        { "power",  ACTION_POWER  },
    };

    for (size_t i = 0; i < sizeof(rb) / sizeof(rb[0]); i++) {
        parse(ARGV((char *)rb[i].verb), false);
        WANT_GO_ON();
        CHECK(o.action == rb[i].action && !o.is_twr);
        CHECK(strcmp(o.verb, rb[i].verb) == 0);

        parse(ARGV((char *)rb[i].verb, "1"), false);
        WANT_USAGE("usage: probe ");
    }
    return NULL;
}

static const char *
case_twr_init(void)
{
    parse(ARGV("twr", "init", "1", "0x2", "3"), false);
    WANT_GO_ON();
    CHECK(o.action == ACTION_ROLE && o.role == DW1000_PROBE_ROLE_TWR_INIT);
    CHECK(o.is_twr);
    CHECK(o.twr.own_addr == 1 && o.twr.peer_addr == 2);
    CHECK(o.count == 3 && o.twr.count == 3);

    parse(ARGV("twr", "init", "1", "2"), false);
    WANT_USAGE("usage: probe ");
    parse(ARGV("twr", "init", "1", "2", "3", "4"), false);
    WANT_USAGE("usage: probe ");
    return NULL;
}

static const char *
case_twr_resp(void)
{
    parse(ARGV("twr", "resp", "0xc939", "7"), false);
    WANT_GO_ON();
    CHECK(o.action == ACTION_ROLE && o.role == DW1000_PROBE_ROLE_TWR_RESP);
    CHECK(o.is_twr);
    CHECK(o.twr.own_addr == 0xc939);
    CHECK(o.count == 7 && o.twr.count == 7);

    parse(ARGV("twr", "resp", "1"), false);
    WANT_USAGE("usage: probe ");
    parse(ARGV("twr", "resp", "1", "2", "3"), false);
    WANT_USAGE("usage: probe ");
    return NULL;
}

static const char *
case_twr_refusals(void)
{
    parse(ARGV("twr", "init", "5", "5", "3"), false);
    WANT_USAGE("probe: these twr values cannot run");
    parse(ARGV("twr", "init", "1", "zz", "3"), false);
    WANT_USAGE("probe: invalid address");
    parse(ARGV("twr", "resp", "0", "3"), false);
    WANT_USAGE("probe: invalid address");
    parse(ARGV("twr", "resp", "1", "0"), false);
    WANT_USAGE("probe: invalid count '0'");
    return NULL;
}

/* twr takes its end as a second word: neither the bare verb, nor an end
 * that is not init or resp, nor the one-word forms are accepted. */
static const char *
case_twr_end(void)
{
    parse(ARGV("twr"), false);
    WANT_USAGE("probe: twr needs init or resp");
    parse(ARGV("twr", "bogus", "1", "3"), false);
    WANT_USAGE("probe: twr: 'bogus' is neither init nor resp");
    parse(ARGV("twr_init", "1", "2", "3"), false);
    WANT_USAGE("probe: unknown role 'twr_init' (now: twr init)");
    parse(ARGV("twr_resp", "1", "3"), false);
    WANT_USAGE("probe: unknown role 'twr_resp' (now: twr resp)");
    /* An end word given to a role that has none is one argument too many. */
    parse(ARGV("tx", "init", "3"), false);
    WANT_USAGE("usage: probe ");
    return NULL;
}

static const char *
case_tx(void)
{
    parse(ARGV("tx", "4"), false);
    WANT_GO_ON();
    CHECK(o.role == DW1000_PROBE_ROLE_TX && !o.is_twr && o.count == 4);

    parse(ARGV("tx"), false);
    WANT_USAGE("usage: probe ");
    parse(ARGV("tx", "1", "2"), false);
    WANT_USAGE("usage: probe ");
    parse(ARGV("tx", "-1"), false);
    WANT_USAGE("probe: invalid count '-1'");
    return NULL;
}

static const char *
case_rx(void)
{
    parse(ARGV("rx", "5"), false);
    WANT_GO_ON();
    CHECK(o.role == DW1000_PROBE_ROLE_RX && o.seconds == 5);

    parse(ARGV("rx"), false);
    WANT_USAGE("usage: probe ");
    parse(ARGV("rx", "0"), false);
    WANT_USAGE("probe: invalid seconds '0'");
    parse(ARGV("--settle", "rx"), false);
    WANT_GO_ON();
    CHECK(o.settle && o.seconds == 0);
    parse(ARGV("--settle", "rx", "5"), false);
    WANT_USAGE("usage: probe ");
    return NULL;
}

static const char *
case_temperature(void)
{
    parse(ARGV("temperature"), false);
    WANT_GO_ON();
    CHECK(o.role == DW1000_PROBE_ROLE_TEMPERATURE && o.seconds == 0);
    parse(ARGV("temperature", "0"), false);
    WANT_GO_ON();
    parse(ARGV("temperature", "10"), false);
    WANT_GO_ON();
    CHECK(o.seconds == 10);
    parse(ARGV("temperature", "1", "2"), false);
    WANT_USAGE("usage: probe ");
    return NULL;
}


static const char *
case_rxoffstep(void)
{
    parse(ARGV("rxoffstep", "send", "3"), false);
    WANT_GO_ON();
    CHECK(o.role == DW1000_PROBE_ROLE_RXOFFSTEP && o.rxoffstep_send);
    CHECK(o.rxoffstep.cycles == 3 && o.rxoffstep.first_us == 17000 &&
          o.rxoffstep.fired_us == 2000 && o.rxoffstep.gap_us == 10000 &&
          !o.rxoffstep.rxon && !o.rxoffstep.idleoff && !o.rxoffstep.cancel);
    CHECK(o.rxoffstep.sweeps == 0 && o.rxoffstep.onsweeps == 0 &&
          o.rxoffstep.dsweeps == 0);

    parse(ARGV("--leads=8,1.5", "--gap=5", "--rxon", "--idleoff",
               "--sweep=0.1,0.2", "--onsweep=0.5", "--cancel",
               "--dsweep=2,7,12,17", "rxoffstep", "send", "2"),
          false);
    WANT_GO_ON();
    CHECK(o.rxoffstep.cancel && o.rxoffstep.dsweeps == 4 &&
          o.rxoffstep.dsweep_us[0] == 2000 && o.rxoffstep.dsweep_us[1] == 7000 &&
          o.rxoffstep.dsweep_us[2] == 12000 && o.rxoffstep.dsweep_us[3] == 17000);
    CHECK(o.rxoffstep.first_us == 8000 && o.rxoffstep.fired_us == 1500 &&
          o.rxoffstep.gap_us == 5000 && o.rxoffstep.rxon && o.rxoffstep.idleoff);
    CHECK(o.rxoffstep.sweeps == 2 && o.rxoffstep.sweep_us[0] == 100 &&
          o.rxoffstep.sweep_us[1] == 200 && o.rxoffstep.onsweeps == 1 &&
          o.rxoffstep.onsweep_us[0] == 500);

    parse(ARGV("rxoffstep", "receive", "60"), false);
    WANT_GO_ON();
    CHECK(!o.rxoffstep_send && o.seconds == 60);

    parse(ARGV("rxoffstep", "send"), false);
    WANT_USAGE("usage: probe ");
    parse(ARGV("rxoffstep", "both", "3"), false);
    WANT_USAGE("probe: rxoffstep: 'both' is neither send nor receive");
    parse(ARGV("rxoffstep", "send", "0"), false);
    WANT_USAGE("probe: invalid cycles '0'");
    parse(ARGV("--rxon", "rxoffstep", "receive", "60"), false);
    WANT_USAGE("probe: an option given does not apply to 'rxoffstep receive'");
    parse(ARGV("--leads=1,2", "rxoffstep", "send", "3"), false);
    WANT_USAGE("probe: these rxoffstep values cannot run");
    /* The short lead is X's margin ahead of its first instant: from
     * 1 ms, and below the long lead, which X and Y span in all */
    parse(ARGV("--leads=8,0.5", "rxoffstep", "send", "3"), false);
    WANT_USAGE("probe: these rxoffstep values cannot run");
    parse(ARGV("--leads=2,2", "rxoffstep", "send", "3"), false);
    WANT_USAGE("probe: these rxoffstep values cannot run");
    parse(ARGV("--rxon", "tx", "3"), false);
    WANT_USAGE("probe: an option given does not apply to 'tx'");
    parse(ARGV("--sweep=41", "rxoffstep", "send", "1"), true);
    CHECK(p.status == EXIT_ERROR &&
          starts(p.err, "invalid --sweep value '41'"));
    parse(ARGV("--dsweep=2,41", "rxoffstep", "send", "1"), true);
    CHECK(p.status == EXIT_ERROR &&
          starts(p.err, "invalid --dsweep value '2,41'"));
    parse(ARGV("--dsweep=2", "rxoffstep", "receive", "60"), false);
    WANT_USAGE("probe: an option given does not apply to 'rxoffstep receive'");
    return NULL;
}

static const char *
case_spitime(void)
{
    parse(ARGV("spitime", "1"), false);
    WANT_GO_ON();
    CHECK(o.role == DW1000_PROBE_ROLE_SPITIME && o.count == 1);
    parse(ARGV("--no-dblbuff", "spitime", "1000"), false);
    WANT_GO_ON();
    CHECK(o.count == 1000 && !o.dblbuff);

    parse(ARGV("spitime"), false);
    WANT_USAGE("usage: probe ");
    parse(ARGV("spitime", "1", "2"), false);
    WANT_USAGE("usage: probe ");
    parse(ARGV("spitime", "0"), false);
    WANT_USAGE("probe: invalid count '0' (1..1000)");
    parse(ARGV("spitime", "1001"), false);
    WANT_USAGE("probe: invalid count '1001' (1..1000)");
    parse(ARGV("--gap=5", "spitime", "10"), false);
    WANT_USAGE("probe: an option given does not apply to 'spitime'");
    parse(ARGV("--rxon", "spitime", "10"), false);
    WANT_USAGE("probe: an option given does not apply to 'spitime'");
    parse(ARGV("spitime", "10", "--lead=500"), false);
    WANT_USAGE("probe: an option given does not apply to 'spitime'");
    return NULL;
}

static const char *
case_smoke(void)
{
    parse(ARGV("smoke"), false);
    WANT_GO_ON();
    CHECK(o.role == DW1000_PROBE_ROLE_SMOKE &&
          o.smoke.count == DW1000_PROBE_SMOKE_COUNT_DEFAULT &&
          !o.count_set && !o.smoke.tx);
    parse(ARGV("smoke", "--count=1"), false);
    WANT_GO_ON();
    CHECK(o.smoke.count == 1 && o.count_set);
    parse(ARGV("--count=10000000", "smoke"), false);
    WANT_GO_ON();
    CHECK(o.smoke.count == 10000000);

    parse(ARGV("smoke", "10"), false);
    WANT_USAGE("usage: probe ");
    parse(ARGV("--count=0", "smoke"), true);
    CHECK(p.status == EXIT_ERROR &&
          starts(p.err, "invalid --count value '0' (1..10000000)"));
    parse(ARGV("--count=10000001", "smoke"), true);
    CHECK(p.status == EXIT_ERROR &&
          starts(p.err, "invalid --count value '10000001'"));
    parse(ARGV("--count=5", "--count=6", "smoke"), true);
    CHECK(p.status == EXIT_ERROR &&
          starts(p.err, "--count given twice"));
    parse(ARGV("--count=5", "spitime", "10"), false);
    WANT_USAGE("probe: an option given does not apply to 'spitime'");
    parse(ARGV("--gap=5", "smoke"), false);
    WANT_USAGE("probe: an option given does not apply to 'smoke'");

    /* --tx: bare, smoke's alone, once */
    parse(ARGV("--tx", "smoke"), false);
    WANT_GO_ON();
    CHECK(o.role == DW1000_PROBE_ROLE_SMOKE && o.smoke.tx &&
          o.smoke.count == DW1000_PROBE_SMOKE_COUNT_DEFAULT);
    parse(ARGV("smoke", "--tx", "--count=7"), false);
    WANT_GO_ON();
    CHECK(o.smoke.tx && o.smoke.count == 7);
    parse(ARGV("--tx", "--tx", "smoke"), true);
    CHECK(p.status == EXIT_ERROR && starts(p.err, "--tx given twice"));
    parse(ARGV("--tx", "spitime", "10"), false);
    WANT_USAGE("probe: an option given does not apply to 'spitime'");
    parse(ARGV("--tx", "tx", "10"), false);
    WANT_USAGE("probe: an option given does not apply to 'tx'");
    parse(ARGV("--tx=1", "smoke"), false);
    WANT_USAGE("probe: unknown option --tx=1\n");
    parse(ARGV("smoke", "--force"), false);
    WANT_GO_ON();
    CHECK(o.force && !o.smoke.tx);
    parse(ARGV("--force", "--force", "smoke"), true);
    CHECK(p.status == EXIT_ERROR && starts(p.err, "--force given twice"));
    parse(ARGV("--force", "rx"), false);
    WANT_USAGE("probe: an option given does not apply to 'rx'");
    parse(ARGV("--force=1", "smoke"), false);
    WANT_USAGE("probe: unknown option --force=1\n");
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 3. The probe's own options                                           */
/*----------------------------------------------------------------------*/

static const char *
case_options_twr(void)
{
    parse(ARGV("--ss", "--warmup=7", "--gap=30",
               "twr", "init", "1", "2", "3"), false);
    WANT_GO_ON();
    CHECK(o.twr.ss && o.twr.warmup == 7 && o.warmup_set);
    CHECK(o.gap_us == 30000 && o.gap_set && o.twr.gap_us == 30000);
    parse(ARGV("--warmup=0", "twr", "init", "1", "2", "3"), false);
    WANT_GO_ON();
    CHECK(o.twr.warmup == 0);
    parse(ARGV("--ss", "twr", "resp", "1", "3"), false);
    WANT_GO_ON();
    CHECK(o.twr.ss);
    return NULL;
}

/* --reply-lead and --reply-wait: the mode and the value stored; the two
 * together DIE; a bad value DIEs naming the option; a reply time outside
 * the host's setup to the frame timeout less it refused with the range.
 * The airtime's part of the range is the radio's, checked once it is
 * up (dw1000_probe_twr_reply_range()). */
static const char *
case_options_reply(void)
{
    static const char *const bad[] = {
        "--reply-lead=0", "--reply-lead=", "--reply-lead=-1",
        "--reply-wait=1e3", "--reply-wait=4294967296",
    };

    parse(ARGV("--reply-lead=3000", "twr", "resp", "1", "3"), false);
    WANT_GO_ON();
    CHECK(o.twr.reply == DW1000_PROBE_REPLY_LEAD && o.twr.reply_us == 3000);
    parse(ARGV("twr", "resp", "1", "3", "--reply-wait=18000"), false);
    WANT_GO_ON();
    CHECK(o.twr.reply == DW1000_PROBE_REPLY_WAIT && o.twr.reply_us == 18000);
    parse(ARGV("--reply-lead=2000", "twr", "resp", "1", "3"), false);
    WANT_GO_ON();

    parse(ARGV("--reply-lead=3000", "--reply-wait=3000", "twr", "resp", "1",
               "3"), true);
    if (p.status != EXIT_ERROR ||
        !starts(p.err, "--reply-lead and --reply-wait exclude each other\n"))
        return REASON("both: exit %d, stderr '%.*s'", p.status, LINE(p.err));
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char want[64];

        snprintf(want, sizeof(want), "invalid %.12s value '%s'\n", bad[i],
                 bad[i] + 13);
        parse(ARGV((char *)bad[i], "twr", "resp", "1", "3"), true);
        if (p.status != EXIT_ERROR || !starts(p.err, want))
            return REASON("%s: exit %d, stderr '%.*s'", bad[i], p.status,
                          LINE(p.err));
    }

    parse(ARGV("--reply-lead=1999", "twr", "resp", "1", "3"), false);
    WANT_USAGE("probe: these twr values cannot run: a reply time of 1999 us"
               " is outside 2000..18000 us");
    parse(ARGV("--reply-wait=18001", "twr", "resp", "1", "3"), false);
    WANT_USAGE("probe: these twr values cannot run: a reply time of 18001"
               " us is outside 2000..18000 us");
    return NULL;
}

/* --payload: the shortest frame's 14 octets to a standard frame's 127,
 * both ends of the range taken, by either twr role; one past either end
 * DIEs naming the range, before the role is read. */
static const char *
case_options_payload(void)
{
    static const struct {
        const char *arg;
        uint8_t     want;
    } good[] = {
        { "--payload=14",  14  },
        { "--payload=60",  60  },
        { "--payload=100", 100 },
        { "--payload=127", 127 },
    };
    static const char *const bad[] = {
        "--payload=13", "--payload=128", "--payload=0", "--payload=",
        "--payload=-1", "--payload=1e2", "--payload=256",
    };

    for (size_t i = 0; i < sizeof(good) / sizeof(good[0]); i++) {
        parse(ARGV((char *)good[i].arg, "twr", "init", "1", "2", "3"), false);
        WANT_GO_ON();
        CHECK(o.twr.payload == good[i].want);
        parse(ARGV((char *)good[i].arg, "twr", "resp", "1", "3"), false);
        WANT_GO_ON();
        CHECK(o.twr.payload == good[i].want);
    }
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char want[96];

        snprintf(want, sizeof(want),
                 "invalid --payload value '%s' (14..127 octets, CRC "
                 "included)\n", bad[i] + 10);
        parse(ARGV((char *)bad[i], "twr", "init", "1", "2", "3"), true);
        if (p.status != EXIT_ERROR || !starts(p.err, want))
            return REASON("%s: exit %d, stderr '%.*s'", bad[i], p.status,
                          LINE(p.err));
    }
    return NULL;
}

/* --pre-rx-us: both ends of the range taken by twr resp, one past either
 * end DIEs naming the range, twr init refuses it. */
static const char *
case_options_pre_rx(void)
{
    static const struct {
        const char *arg;
        uint32_t    want;
    } good[] = {
        { "--pre-rx-us=1",    1 },
        { "--pre-rx-us=400",  400 },
        { "--pre-rx-us=1900", 1900 },
    };
    static const char *const bad[] = {
        "--pre-rx-us=0", "--pre-rx-us=1901", "--pre-rx-us=",
        "--pre-rx-us=-1", "--pre-rx-us=1e3", "--pre-rx-us=4294967296",
    };

    for (size_t i = 0; i < sizeof(good) / sizeof(good[0]); i++) {
        parse(ARGV((char *)good[i].arg, "twr", "resp", "1", "3"), false);
        WANT_GO_ON();
        CHECK(o.twr.pre_rx_us == good[i].want);
    }
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char want[96];

        snprintf(want, sizeof(want),
                 "invalid --pre-rx-us value '%s' (1..1900 us, the report "
                 "delay less 100 us)\n", bad[i] + 12);
        parse(ARGV((char *)bad[i], "twr", "resp", "1", "3"), true);
        if (p.status != EXIT_ERROR || !starts(p.err, want))
            return REASON("%s: exit %d, stderr '%.*s'", bad[i], p.status,
                          LINE(p.err));
    }
    parse(ARGV("--pre-rx-us=500", "twr", "init", "1", "2", "3"), false);
    WANT_USAGE("probe: an option given does not apply to 'twr init'");
    return NULL;
}

/* --pre-rx-gap-us: taken by twr resp with --pre-rx-us, the two together
 * at most the range's 1900 us, one past it DIEs or is refused; twr init
 * refuses it, and so does a gap alone. */
static const char *
case_options_pre_rx_gap(void)
{
    static const struct {
        const char *rx, *gap;
        uint32_t    want_rx, want_gap;
    } good[] = {
        { "--pre-rx-us=400",  "--pre-rx-gap-us=500",  400,  500 },
        { "--pre-rx-us=1",    "--pre-rx-gap-us=1899", 1,    1899 },
        { "--pre-rx-us=1899", "--pre-rx-gap-us=1",    1899, 1 },
        { "--pre-rx-gap-us=500", "--pre-rx-us=400",   400,  500 },
    };
    static const char *const bad[] = {
        "--pre-rx-gap-us=0", "--pre-rx-gap-us=1901", "--pre-rx-gap-us=",
        "--pre-rx-gap-us=-1", "--pre-rx-gap-us=1e3",
        "--pre-rx-gap-us=4294967296",
    };
    static const char *const over[][2] = {
        { "--pre-rx-us=1900", "--pre-rx-gap-us=1" },
        { "--pre-rx-us=1",    "--pre-rx-gap-us=1900" },
        { "--pre-rx-us=1000", "--pre-rx-gap-us=901" },
    };

    for (size_t i = 0; i < sizeof(good) / sizeof(good[0]); i++) {
        parse(ARGV((char *)good[i].rx, (char *)good[i].gap, "twr", "resp",
                   "1", "3"), false);
        WANT_GO_ON();
        CHECK(o.twr.pre_rx_us == good[i].want_rx &&
              o.twr.pre_rx_gap_us == good[i].want_gap);
    }
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        char want[104];

        snprintf(want, sizeof(want),
                 "invalid --pre-rx-gap-us value '%s' (1..1900 us, the "
                 "report delay less 100 us)\n", bad[i] + 16);
        parse(ARGV("--pre-rx-us=1", (char *)bad[i], "twr", "resp", "1", "3"),
              true);
        if (p.status != EXIT_ERROR || !starts(p.err, want))
            return REASON("%s: exit %d, stderr '%.*s'", bad[i], p.status,
                          LINE(p.err));
    }
    for (size_t i = 0; i < sizeof(over) / sizeof(over[0]); i++) {
        parse(ARGV((char *)over[i][0], (char *)over[i][1], "twr", "resp",
                   "1", "3"), false);
        WANT_USAGE("probe: --pre-rx-us and --pre-rx-gap-us together are at "
                   "most 1900 us (the report delay less 100 us)\n");
    }
    parse(ARGV("--pre-rx-gap-us=500", "twr", "resp", "1", "3"), false);
    WANT_USAGE("probe: --pre-rx-gap-us needs --pre-rx-us\n");
    parse(ARGV("--pre-rx-us=400", "--pre-rx-gap-us=500", "twr", "init",
               "1", "2", "3"), false);
    WANT_USAGE("probe: an option given does not apply to 'twr init'");
    parse(ARGV("--pre-rx-gap-us=500", "twr", "init", "1", "2", "3"), false);
    WANT_USAGE("probe: an option given does not apply to 'twr init'");
    return NULL;
}

static const char *
case_options_tx(void)
{
    parse(ARGV("--gap=15", "--jitter=100", "tx", "1"), false);
    WANT_GO_ON();
    CHECK(o.gap_us == 15000 && o.jitter_us == 100);

    parse(ARGV("--lead=5000", "--io", "--cpu=100/1000", "tx", "1"), false);
    WANT_GO_ON();
    CHECK(o.delayed.lead_us == 5000 && o.delayed.io == DW1000_PROBE_IO_KEEP);
    CHECK(o.delayed.cpu_busy_us == 100 && o.delayed.cpu_period_us == 1000);
    parse(ARGV("--lead=40000", "--io=keep", "tx", "1"), false);
    WANT_GO_ON();
    CHECK(o.delayed.lead_us == 40000 && o.delayed.io == DW1000_PROBE_IO_KEEP);
    parse(ARGV("--lead=1", "--io=rearm", "tx", "1"), false);
    WANT_GO_ON();
    CHECK(o.delayed.io == DW1000_PROBE_IO_REARM);
    return NULL;
}

static const char *
case_options_rx(void)
{
    parse(ARGV("--settle-window=10", "--settle-windows=3",
               "--settle-threshold=0.5", "--settle-give-up=1000",
               "rx"), false);
    WANT_GO_ON();
    CHECK(o.settle);
    CHECK(o.settle_params.window_s == 10 && o.settle_params.windows == 3);
    CHECK(o.settle_params.threshold_cdeg == 50);
    CHECK(o.settle_params.give_up_s == 1000);
    /* Each --settle-* implies --settle. */
    static char *each[] = { "--settle-window=30", "--settle-windows=4",
                            "--settle-threshold=0.2",
                            "--settle-give-up=900" };
    for (size_t i = 0; i < sizeof(each) / sizeof(each[0]); i++) {
        parse(ARGV(each[i], "rx"), false);
        WANT_GO_ON();
        CHECK(o.settle);
    }
    return NULL;
}

static const char *
case_options_any(void)
{
    uint8_t power;

    parse(ARGV("--rt", "--power=12.5", "--node=bench1", "--no-dblbuff",
               "tx", "1"), false);
    WANT_GO_ON();
    CHECK(o.rt && !o.dblbuff);
    CHECK(dw1000_probe_parse_power("12.5", &power) && o.power == power);
    CHECK(o.power != DW1000_TX_POWER_AUTO);
    CHECK(strcmp(o.node_name, "bench1") == 0);
    /* 63 characters fit whole. */
    parse(ARGV("--node=012345678901234567890123456789012345678901234567890123456789012",
               "tx", "1"), false);
    WANT_GO_ON();
    CHECK(strlen(o.node_name) == 63);
    parse(ARGV("--no-dblbuff", "--dblbuff", "--power=auto", "tx", "1"),
          false);
    WANT_GO_ON();
    CHECK(o.dblbuff && o.power == DW1000_TX_POWER_AUTO);
    parse(ARGV("--rxauto", "rx", "1"), false);
    WANT_GO_ON();
    CHECK(o.rxauto);
    parse(ARGV("--rxauto", "--no-rxauto", "rx", "1"), false);
    WANT_GO_ON();
    CHECK(!o.rxauto && !o.rearm_stamp);
    parse(ARGV("--rearm-stamp", "rx", "1"), false);
    WANT_GO_ON();
    CHECK(o.rearm_stamp);
    return NULL;
}

/* Each refused value DIEs: EXIT_ERROR, and the message names it. */
static const char *
case_options_refused(void)
{
    static const struct {
        const char *arg;
        const char *says;
    } bad[] = {
        { "--warmup=x",           "invalid --warmup value 'x'"           },
        { "--warmup=100001",      "invalid --warmup value '100001'"      },
        { "--warmup=-1",          "invalid --warmup value '-1'"          },
        { "--gap=",               "invalid --gap value ''"               },
        { "--gap=4294968",        "invalid --gap value '4294968'"        },
        { "--jitter=0",           "invalid --jitter value '0'"           },
        { "--lead=0",             "invalid --lead value '0' (1..40000)"  },
        { "--lead=40001",         "invalid --lead value '40001'"         },
        { "--cpu=100",            "invalid --cpu value '100'"            },
        { "--cpu=0/1000",         "invalid --cpu value '0/1000'"         },
        { "--cpu=1000/1000",      "invalid --cpu value '1000/1000'"      },
        { "--cpu=1/1000001",      "invalid --cpu value '1/1000001'"      },
        { "--settle-window=0",    "invalid --settle-window value '0'"    },
        { "--settle-windows=1",  "invalid --settle-windows value '1' (2..16)"},
        { "--settle-windows=17",  "invalid --settle-windows value '17'"  },
        { "--settle-threshold=x", "invalid --settle-threshold value 'x'" },
        { "--settle-give-up=0",   "invalid --settle-give-up value '0'"   },
        { "--power=31",           "invalid --power value '31'"           },
        { "--power=12.3",         "invalid --power value '12.3'"         },
        { "--node=a b",          "invalid --node value 'a b' (no whitespace)"},
        { "--node=a\tb",          "invalid --node value"                 },
        /* 64 characters: one too many for the 64-byte name. */
        { "--node=0123456789012345678901234567890123456789012345678901234567890123",
          "invalid --node value '0123456789012345678901234567890123456789012345678901234567890123' (at most 63 characters)" },
        /* A value strtoul reports as ERANGE on LP64; refused there by the
         * bound too, so this pins the refusal, not the ERANGE branch. */
        { "--settle-give-up=99999999999", "invalid --settle-give-up value" },
#if !DW1000_WITH_ACCUMULATOR
        { "--cir",                "--cir needs the driver's accumulator" },
#endif
    };

    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
        parse(ARGV((char *)bad[i].arg, "tx", "1"), true);
        if (p.status != EXIT_ERROR || !starts(p.err, bad[i].says))
            return REASON("%s: exit %d, stderr '%.*s'", bad[i].arg,
                          p.status, LINE(p.err));
    }
    return NULL;
}

/* A value option given twice DIEs naming it, whichever the option:
 * the probe's own, the radio's, and --io in either form. Two names for
 * one field are two options, not a repeat. */
static const char *
case_options_twice(void)
{
    static const char *const twice[][2] = {
        { "--warmup=1",         "--warmup=2"         },
        { "--payload=60",       "--payload=61"       },
        { "--pre-rx-us=1",      "--pre-rx-us=2"      },
        { "--pre-rx-gap-us=1",  "--pre-rx-gap-us=2"  },
        { "--reply-lead=3000",  "--reply-lead=4000"  },
        { "--reply-wait=3000",  "--reply-wait=3000"  },
        { "--gap=1",            "--gap=2"            },
        { "--jitter=1",         "--jitter=2"         },
#if DW1000_WITH_EXTENDED_SEND
        { "--lead=1",           "--lead=2"           },
#endif
        { "--io",               "--io=rearm"         },
        { "--io=keep",          "--io=keep"          },
        { "--cpu=1/1000",       "--cpu=2/1000"       },
        { "--settle-window=1",  "--settle-window=2"  },
        { "--settle-windows=2", "--settle-windows=3" },
        { "--settle-threshold=1", "--settle-threshold=2" },
        { "--settle-give-up=1", "--settle-give-up=2" },
        { "--leads=16,2",       "--leads=8,2"        },
        { "--dsweep=1",         "--dsweep=2"         },
        { "--sweep=1",          "--sweep=2"          },
        { "--onsweep=1",        "--onsweep=2"        },
        { "--power=10",        "--power=11"         },
        { "--node=a",           "--node=b"           },
        { "--channel=5",        "--channel=2"        },
        { "--bitrate=110",      "--bitrate=850"      },
        { "--prf=16",           "--prf=64"           },
        { "--preamble=128",     "--preamble=256"     },
        { "--pac=8",            "--pac=16"           },
        { "--code=3",           "--code=4"           },
        { "--tx-code=3",        "--tx-code=4"        },
        { "--rx-code=3",        "--rx-code=4"        },
        { "--sfd=standard",     "--sfd=standard"     },
        { "--antenna-delay=1",  "--antenna-delay=2"  },
        { "--tx-antenna-delay=1", "--tx-antenna-delay=2" },
        { "--rx-antenna-delay=1", "--rx-antenna-delay=2" },
    };
    char want[64];

    for (size_t i = 0; i < sizeof(twice) / sizeof(twice[0]); i++) {
        const char *eq   = strchr(twice[i][0], '=');
        int         nlen = eq != NULL ? (int)(eq - twice[i][0])
                                      : (int)strlen(twice[i][0]);

        snprintf(want, sizeof(want), "%.*s given twice: one value decides\n",
                 nlen, twice[i][0]);
        parse(ARGV((char *)twice[i][0], (char *)twice[i][1], "tx", "1"),
              true);
        if (p.status != EXIT_ERROR || !starts(p.err, want))
            return REASON("%s twice: exit %d, stderr '%.*s'", twice[i][0],
                          p.status, LINE(p.err));
    }

    /* Two names for one field, and a parse that starts clean. */
    parse(ARGV("--code=10", "--tx-code=11", "tx", "1"), false);
    WANT_GO_ON();
    parse(ARGV("--antenna-delay=1", "--tx-antenna-delay=2", "tx", "1"),
          false);
    WANT_GO_ON();
    parse(ARGV("--channel=5", "tx", "1"), false);
    WANT_GO_ON();
    parse(ARGV("--channel=2", "tx", "1"), false);
    WANT_GO_ON();
    return NULL;
}

/* An option meant for one role, given to another: refused. */
static const char *
case_options_misplaced(void)
{
    static char *const pairs[][5] = {
        { "--ss",             "tx",       "1",  NULL, NULL },
        { "--payload=100",    "tx",       "1",  NULL, NULL },
        { "--payload=100",    "rx",       "5",  NULL, NULL },
        { "--warmup=3",       "twr",      "resp", "1", "3" },
        { "--pre-rx-us=500",  "twr",      "init", "1", "2" },
        { "--pre-rx-us=500",  "rx",       "5",  NULL, NULL },
        { "--pre-rx-gap-us=500", "twr",   "init", "1", "2" },
        { "--pre-rx-gap-us=500", "rx",    "5",  NULL, NULL },
        { "--reply-lead=3000", "twr",     "init", "1", "2" },
        { "--reply-wait=3000", "tx",      "1",  NULL, NULL },
        { "--reply-lead=3000", "rx",      "5",  NULL, NULL },
        { "--gap=10",         "rx",       "5",  NULL, NULL },
        { "--jitter=10",      "rx",       "5",  NULL, NULL },
        { "--lead=100",       "rx",       "5",  NULL, NULL },
        { "--io",             "tx",       "1",  NULL, NULL },
        { "--cpu=1/10",       "tx",       "1",  NULL, NULL },
        { "--settle",         "tx",       "1",  NULL, NULL },
        { "--settle-window=5", "temperature", NULL, NULL, NULL },
    };

    for (size_t i = 0; i < sizeof(pairs) / sizeof(pairs[0]); i++) {
        char *argv[7] = { "probe", pairs[i][0], pairs[i][1], pairs[i][2],
                          pairs[i][3], pairs[i][4], NULL };
        const bool twr = strcmp(pairs[i][1], "twr") == 0;
        char  want[96];

        parse(argv, false);
        snprintf(want, sizeof(want),
                 "probe: an option given does not apply to '%s%s%s'",
                 pairs[i][1], twr ? " " : "", twr ? pairs[i][2] : "");
        if (p.rc != EXIT_USAGE || !starts(p.err, want))
            return REASON("%s %s: rc %d, stderr '%.*s'", pairs[i][0],
                          pairs[i][1], p.rc, LINE(p.err));
    }
    parse(ARGV("--jitter=10", "--lead=100", "tx", "1"), false);
    WANT_USAGE("probe: an option given does not apply to 'tx'");
    parse(ARGV("--settle-give-up=1", "rx"), false);
    WANT_USAGE("probe: these settle values cannot settle");
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 4. The radio's options, the probe library's                          */
/*----------------------------------------------------------------------*/

static const char *
case_radio(void)
{
    parse(ARGV("--channel=2", "--code=9", "--antenna-delay=16000",
               "--tx-antenna-delay=16001", "tx", "1"), false);
    WANT_GO_ON();
    CHECK(o.radio.channel == 2);
    CHECK(o.radio.tx_code == 9 && o.radio.rx_code == 9);
    CHECK(o.radio.tx_antenna_delay == 16001);
    CHECK(o.radio.rx_antenna_delay == 16000);

    parse(ARGV("--channel=6", "tx", "1"), false);
    WANT_USAGE("probe: --channel=6: ");
    parse(ARGV("--sfd=nonsense", "tx", "1"), false);
    WANT_USAGE("probe: --sfd=nonsense: ");
    /* Each value alone is fine; the combination is resolved after. */
    parse(ARGV("--prf=16", "--code=10", "tx", "1"), false);
    WANT_USAGE("probe: ");
    CHECK(strstr(p.err, "--prf") == NULL);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 5. --help, --version, "--", the unknown                              */
/*----------------------------------------------------------------------*/

static const char *
case_help_version(void)
{
    parse(ARGV("--help"), false);
    CHECK(p.rc == EXIT_OK);
    CHECK(starts(p.out, "usage: probe [options] <role> <arguments> [options]\n"));
    CHECK(p.err[0] == '\0');

    /* main() prints the version, since its bitters half is main()'s. */
    parse(ARGV("--version"), false);
    CHECK(p.rc == PROBE_PARSE_VERSION);
    CHECK(p.out[0] == '\0' && p.err[0] == '\0');
    return NULL;
}

static const char *
case_double_dash(void)
{
    parse(ARGV("--ss", "--", "twr", "resp", "1", "3"), false);
    WANT_GO_ON();
    CHECK(o.twr.ss && o.role == DW1000_PROBE_ROLE_TWR_RESP);

    /* After "--", an option is read as the verb. */
    parse(ARGV("--", "--settle", "rx"), false);
    WANT_USAGE("probe: unknown role '--settle'");
    return NULL;
}

/* Options after the role's arguments, the order a board's shell takes:
 * read as if they led, checked as if they led, and none after a "--". */
static const char *
case_options_after(void)
{
    parse(ARGV("rxoffstep", "send", "2", "--leads=8,1.5", "--gap=5",
               "--rxon", "--idleoff", "--sweep=0.1,0.2", "--onsweep=0.5"),
          false);
    WANT_GO_ON();
    CHECK(o.role == DW1000_PROBE_ROLE_RXOFFSTEP && o.rxoffstep_send);
    CHECK(o.rxoffstep.cycles == 2 && o.rxoffstep.first_us == 8000 &&
          o.rxoffstep.fired_us == 1500 && o.rxoffstep.gap_us == 5000 &&
          o.rxoffstep.rxon && o.rxoffstep.idleoff);
    CHECK(o.rxoffstep.sweeps == 2 && o.rxoffstep.sweep_us[1] == 200 &&
          o.rxoffstep.onsweeps == 1 && o.rxoffstep.onsweep_us[0] == 500);

    /* Split between the two places, the radio's among them */
    parse(ARGV("--rxon", "rxoffstep", "send", "3", "--idleoff",
               "--node=B2", "--sfd=decawave"), false);
    WANT_GO_ON();
    CHECK(o.rxoffstep.cycles == 3 && o.rxoffstep.rxon && o.rxoffstep.idleoff);
    CHECK(strcmp(o.node_name, "B2") == 0);

    /* The positional arguments stay where they were */
    parse(ARGV("twr", "init", "0x0b", "0x0d", "5", "--ss"), false);
    WANT_GO_ON();
    CHECK(o.twr.ss && o.twr.own_addr == 0x0b && o.twr.peer_addr == 0x0d);
    CHECK(o.count == 5 && o.twr.count == 5);

    /* The same refusals as before the role */
    parse(ARGV("rxoffstep", "receive", "60", "--rxon"), false);
    WANT_USAGE("probe: an option given does not apply to 'rxoffstep receive'");
    parse(ARGV("--gap=5", "rxoffstep", "send", "2", "--gap=6"), true);
    if (p.status != EXIT_ERROR ||
        !starts(p.err, "--gap given twice: one value decides\n"))
        return REASON("--gap before and after: exit %d, stderr '%.*s'",
                      p.status, LINE(p.err));

    /* After a "--", nothing is an option */
    parse(ARGV("--", "rxoffstep", "send", "3", "--rxon"), false);
    WANT_USAGE("usage: probe ");
    return NULL;
}

static const char *
case_unknown(void)
{
    parse(ARGV("--bogus", "tx", "1"), false);
    WANT_USAGE("probe: unknown option --bogus\nusage: probe ");
    parse(ARGV("dance", "1"), false);
    WANT_USAGE("probe: unknown role 'dance'\nusage: probe ");
    parse(ARGV("--rt"), false);
    WANT_USAGE("usage: probe ");
    return NULL;
}


/*----------------------------------------------------------------------*/
/* The run, as the PARAMS line records it                               */
/*----------------------------------------------------------------------*/

static const char *
case_run_option(void)
{
    parse(ARGV("--run=R-12", "rx", "5"), false);
    WANT_GO_ON();
    CHECK(strcmp(o.run_name, "R-12") == 0);
    /* Without --run: the UTC time to the second, a dash, the node. */
    parse(ARGV("--node=rpi-a", "rx", "5"), false);
    WANT_GO_ON();
    CHECK(strlen(o.run_name) == 15 + 1 + 5 && o.run_name[8] == 'T' &&
          strspn(o.run_name, "0123456789") == 8 &&
          strspn(o.run_name + 9, "0123456789") == 6 &&
          strcmp(o.run_name + 15, "-rpi-a") == 0);
    parse(ARGV("--run=a b", "rx", "5"), true);
    CHECK(p.status == EXIT_ERROR && starts(p.err, "invalid --run value"));
    return NULL;
}

static const char *
case_run_default(void)
{
    char buf[64];
    char node[80];

    /* 2026-12-15 14:32:01 UTC */
    probe_run_default(buf, sizeof(buf), (time_t)1797345121, "rpi-a");
    if (strcmp(buf, "20261215T143201-rpi-a") != 0)
        return REASON("'%s'", buf);
    /* A node too long for the id is cut, the id kept whole. */
    memset(node, 'n', sizeof(node) - 1);
    node[sizeof(node) - 1] = '\0';
    probe_run_default(buf, sizeof(buf), (time_t)1797345121, node);
    CHECK(strlen(buf) == sizeof(buf) - 1 &&
          strncmp(buf, "20261215T143201-nnn", 19) == 0);
    return NULL;
}

/* The command the `PARAMS cmd_part=` lines of @p lines (joined by
 * newlines) carry, each part unquoted, joined in order, into @p out;
 * false when a part is missing or out of order. */
static bool
cmd_of(const char *lines, char *out, size_t len)
{
    unsigned    want = 1, parts = 0;
    size_t      n    = 0;
    const char *l;

    out[0] = '\0';
    for (l = lines; l != NULL && *l != '\0';
         l = strchr(l, '\n') != NULL ? strchr(l, '\n') + 1 : NULL) {
        unsigned    i, of;
        const char *c;

        if (sscanf(l, "PARAMS cmd_part=%u/%u ", &i, &of) != 2)
            continue;
        if (i != want++ || (parts != 0 && of != parts))
            return false;
        parts = of;
        if ((c = strstr(l, " cmd='")) == NULL)
            return false;
        for (c += 6; *c != '\0' && *c != '\n'; c++) {
            if (strncmp(c, "'\\''", 4) == 0) {
                c += 3;
                if (n + 1 < len) out[n++] = '\'';
            } else if (*c == '\'') {
                break;
            } else if (n + 1 < len) {
                out[n++] = *c;
            }
        }
        out[n] = '\0';
    }
    return parts != 0 && want == parts + 1;
}

/* A command longer than one part, quotes in it and one at a cut: the
 * parts, each a line no longer than the others, give it back joined. */
static const char *
case_cmd_parts(void)
{
    static char cmd[DW1000_PROBE_CMD_MAX], lines[8 * DW1000_PROBE_RECORD_MAX];
    static char back[DW1000_PROBE_CMD_MAX];
    const struct dw1000_probe_run    run = { .run = "R", .cmd = cmd };
    const struct dw1000_probe_origin origin = {
        .node = "N", .role = DW1000_PROBE_ROLE_TX, .run = "R",
    };
    size_t n = 0;

    for (size_t i = 0; i < 2 * DW1000_PROBE_CMD_PART + 40; i++)
        cmd[i] = (i % 7 == 0 || i == DW1000_PROBE_CMD_PART - 1) ? '\''
                                                                : 'a';
    CHECK(dw1000_probe_cmd_parts(&run) == 3);
    for (unsigned k = 1; k <= 3; k++) {
        size_t w = dw1000_probe_cmd_format(lines + n, sizeof(lines) - n,
                                           &run, k, &origin);
        CHECK(w < DW1000_PROBE_RECORD_MAX);
        n += w;
        lines[n++] = '\n';
        lines[n]   = '\0';
    }
    CHECK(strstr(lines, "PARAMS cmd_part=3/3 cmd='") != NULL);
    if (!cmd_of(lines, back, sizeof(back)) || strcmp(back, cmd) != 0)
        return REASON("back '%.60s...'", back);
    /* No command: one part, `-`. */
    {
        const struct dw1000_probe_run none = { 0 };
        char one[DW1000_PROBE_RECORD_MAX];

        CHECK(dw1000_probe_cmd_parts(&none) == 1);
        dw1000_probe_cmd_format(one, sizeof(one), &none, 1, &origin);
        CHECK(strcmp(one, "PARAMS cmd_part=1/1 cmd=- node=N role=tx run=R")
              == 0);
    }
    return NULL;
}

static const char *
case_cmd_join(void)
{
    char  buf[64];
    char *v[] = { "probe", "--node=a b", "it's", "", "tx", "3", NULL };

    CHECK(probe_cmd_join(buf, sizeof(buf), ARGC(v), v));
    if (strcmp(buf, "probe '--node=a b' 'it'\\''s' '' tx 3") != 0)
        return REASON("joined '%s'", buf);
    /* One octet short of the command and its NUL: refused, empty. */
    CHECK(!probe_cmd_join(buf, strlen("probe '--node=a b' 'it'\\''s' '' tx 3"),
                          ARGC(v), v));
    CHECK(buf[0] == '\0');
    return NULL;
}

/* The PARAMS lines main() would have the role print for @p argv,
 * joined by newlines: the command joined first, as main() does before
 * parse_args() reorders argv. NULL when parsed, the lines in @p line. */
static const char *
params_of(char **argv, char *line, size_t len)
{
    static char cmd[DW1000_PROBE_CMD_MAX];
    struct dw1000_probe_params params;
    struct dw1000_probe_run    run = { 0 };

    if (!probe_cmd_join(cmd, sizeof(cmd), ARGC(argv), argv))
        return "the command does not join";
    parse(argv, false);
    if (p.rc != PROBE_PARSE_GO_ON)
        return REASON("rc %d, stderr '%.*s'", p.rc, LINE(p.err));
    probe_params_from_options(&o, &params);
    run.run    = o.run_name;
    run.cmd    = cmd;
    run.params = &params;

    const struct dw1000_probe_origin origin = {
        .node = o.node_name, .role = o.role, .run = o.run_name,
    };
    size_t n = dw1000_probe_params_format(line, len, &params, &run, &origin);

    for (unsigned k = 1; k <= dw1000_probe_cmd_parts(&run) && n + 1 < len;
         k++) {
        line[n++] = '\n';
        n += dw1000_probe_cmd_format(line + n, len - n, &run, k, &origin);
    }
    return NULL;
}

/* Every `key=value` of @p want, NULL-terminated, stands whole on @p line. */
static const char *
has_all(const char *line, const char *const *want)
{
    for (; *want != NULL; want++) {
        char        pat[96];
        const char *at;
        size_t      n = (size_t)snprintf(pat, sizeof(pat), " %s", *want);
        bool        found = false;

        for (at = strstr(line, pat); at != NULL && !found;
             at = strstr(at + 1, pat))
            found = at[n] == ' ' || at[n] == '\0';
        if (!found)
            return REASON("no %s: %.160s", *want, line);
    }
    return NULL;
}

static const char *
case_params_line(void)
{
    static char line[8 * DW1000_PROBE_RECORD_MAX];
    static const struct {
        char              *argv[32];
        const char        *want[32];
        const char        *tail;
    } t[] = {
        { { "probe", "--node=N1", "--run=R1", "--power=12.5", "--channel=2",
            "--prf=16", "--code=3", "--bitrate=850", "--preamble=1024",
            "--pac=32", "--sfd=decawave", "--antenna-delay=16000",
            "--no-dblbuff", "--rxauto", "--rearm-stamp", "--rt", "--ss",
            "--warmup=7", "--payload=40", "--gap=30",
            "twr", "init", "0xc939", "0x1234", "9", NULL },
          { "count=9", "warmup=7", "ss=1", "cir=0", "payload=40",
            "own_addr=0xc939", "peer_addr=0x1234", "gap_us=30000",
            "channel=2", "bitrate=850", "prf=16", "preamble=1024", "pac=32",
            "tx_code=3", "rx_code=3", "sfd=decawave", "tx_antd=16000",
            "rx_antd=16000", "tx_power_req_db=12.5", "dblbuff=0",
            "rxauto=1", "rearm_stamp=1", "rt=1", NULL },
          " node=N1 role=twr end=init run=" },
        { { "probe", "--node=N2", "--reply-wait=8000", "--pre-rx-us=500",
            "--pre-rx-gap-us=100", "--payload=60", "--tx-code=9",
            "--rx-code=11", "--tx-antenna-delay=16001",
            "--rx-antenna-delay=16002",
            "twr", "resp", "0xc939", "50", NULL },
          { "count=50", "ss=0", "payload=60", "own_addr=0xc939",
            "reply=wait", "reply_us=8000", "pre_rx_us=500",
            "pre_rx_gap_us=100", "tx_code=9", "rx_code=11",
            "tx_antd=16001", "rx_antd=16002", "tx_power_req_db=auto",
            "dblbuff=1", "rt=0", NULL },
          " node=N2 role=twr end=resp run=" },
        { { "probe", "--node=N3", "--gap=25", "--jitter=700", "tx", "40",
            NULL },
          { "count=40", "gap_us=25000", "jitter_us=700", "lead_us=0",
            "io=none", "cpu_busy_us=0", "interval_ms=1000", NULL },
          " node=N3 role=tx run=" },
        { { "probe", "--node=N3", "--lead=3000", "--io=rearm",
            "--cpu=100/1000", "tx", "40", NULL },
          { "count=40", "lead_us=3000", "io=rearm", "cpu_busy_us=100",
            "cpu_period_us=1000", NULL },
          " node=N3 role=tx run=" },
        { { "probe", "--node=N4", "--settle-window=10",
            "--settle-windows=3", "--settle-threshold=0.5",
            "--settle-give-up=300", "rx", NULL },
          { "seconds=0", "settle=1", "settle_window_s=10",
            "settle_windows=3", "settle_threshold_cdeg=50",
            "settle_give_up_s=300", NULL },
          " node=N4 role=rx run=" },
        { { "probe", "--node=N4", "rx", "17", NULL },
          { "seconds=17", "settle=0", "interval_ms=1000",
            "settle_window_s=-", NULL },
          " node=N4 role=rx run=" },
        { { "probe", "--node=N5", "temperature", "42", NULL },
          { "seconds=42", "interval_ms=1000", NULL },
          " node=N5 role=temperature run=" },
        { { "probe", "--node=N6", "rxoffstep", "send", "4", "--leads=16,3",
            "--gap=12", "--rxon", "--idleoff", "--cancel", "--dsweep=5,6",
            "--sweep=0.5", "--onsweep=1,2,3", NULL },
          { "side=send", "cycles=4", "first_us=16000", "fired_us=3000",
            "gap_us=12000", "rxon=1", "idleoff=1", "cancel=1",
            "dsweep_us=5000,6000", "sweep_us=500",
            "onsweep_us=1000,2000,3000", NULL },
          " node=N6 role=rxoffstep run=" },
        { { "probe", "--node=N6", "rxoffstep", "receive", "30", NULL },
          { "side=receive", "seconds=30", NULL },
          " node=N6 role=rxoffstep run=" },
        { { "probe", "--node=N7", "spitime", "77", NULL },
          { "count=77", "frame_wait_us=2000000", "event_wait_us=1000000",
            NULL },
          " node=N7 role=spitime run=" },
        { { "probe", "--node=N8", "--count=500", "--tx", "--force", "smoke",
            NULL },
          { "count=500", "tx=1", "force=1", NULL },
          " node=N8 role=smoke run=" },
    };

    for (size_t i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
        char       *argv[32];
        char        cmd[DW1000_PROBE_CMD_MAX];
        char        want[DW1000_PROBE_CMD_MAX + 16];
        const char *why;
        size_t      n = 0;

        /* A copy: parse_args() reorders the one it is given. */
        for (; t[i].argv[n] != NULL; n++)
            argv[n] = t[i].argv[n];
        argv[n] = NULL;
        if (!probe_cmd_join(cmd, sizeof(cmd), (int)n, argv))
            return "a command does not join";

        if ((why = params_of(argv, line, sizeof(line))) != NULL ||
            (why = has_all(line, t[i].want)) != NULL)
            return REASON("%s %s: %s", t[i].argv[n - 2], t[i].argv[n - 1],
                          why);
        if (strncmp(line, "PARAMS ", 7) != 0)
            return REASON("not a PARAMS line: %.160s", line);
        if (!cmd_of(line, want, sizeof(want)) || strcmp(want, cmd) != 0)
            return REASON("command '%s', want '%s'", want, cmd);
        /* --run given, or the default id: never `-`. */
        if (i == 0 ? strcmp(o.run_name, "R1") != 0
                   : strlen(o.run_name) < 17 || o.run_name[8] != 'T')
            return REASON("run id '%s'", o.run_name);
        /* Every line closes on the origin and that id. */
        snprintf(want, sizeof(want), "%s%s", t[i].tail, o.run_name);
        for (const char *l = line; l != NULL;
             l = strchr(l, '\n') != NULL ? strchr(l, '\n') + 1 : NULL) {
            size_t k = strchr(l, '\n') != NULL ? (size_t)(strchr(l, '\n') - l)
                                               : strlen(l);

            if (k < strlen(want) ||
                strncmp(l + k - strlen(want), want, strlen(want)) != 0)
                return REASON("origin, want '%s': %.*s", want, (int)k, l);
        }
    }
    return NULL;
}


int
main(void)
{
    step("defaults",                       case_defaults());
    step("read-backs info, config, power", case_readbacks());
    step("twr init: own, peer, count",     case_twr_init());
    step("twr resp: own, count",           case_twr_resp());
    step("twr: init or resp, nothing else", case_twr_end());
    step("twr: equal addresses, bad values", case_twr_refusals());
    step("tx: count",                      case_tx());
    step("rx: seconds, or --settle",       case_rx());
    step("temperature: seconds or none",   case_temperature());
    step("rxoffstep: send cycles, receive seconds", case_rxoffstep());
    step("spitime: count, 1 to 1000", case_spitime());
    step("smoke: no argument, --count 1 to 10000000, --tx bare and once,"
         " both its own only",
         case_smoke());
    step("options: twr",                   case_options_twr());
    step("options: --reply-lead, --reply-wait", case_options_reply());
    step("options: --payload, its range",  case_options_payload());
    step("options: --pre-rx-us, its range", case_options_pre_rx());
    step("options: --pre-rx-gap-us, its bound", case_options_pre_rx_gap());
    step("options: tx",                    case_options_tx());
    step("options: rx --settle-*",         case_options_rx());
    step("options: every role",            case_options_any());
    step("options: refused values DIE",    case_options_refused());
    step("options: a value given twice DIEs", case_options_twice());
    step("options: given to the wrong role", case_options_misplaced());
    step("radio options pass through",     case_radio());
    step("--help, --version",              case_help_version());
    step("\"--\" ends the options",        case_double_dash());
    step("options after the arguments",   case_options_after());
    step("unknown option, unknown verb",   case_unknown());
    step("--run, one word",                case_run_option());
    step("the command as typed",           case_cmd_join());
    step("the default run id",             case_run_default());
    step("a long command, cut into parts", case_cmd_parts());
    step("every role's PARAMS line holds what its command gave",
         case_params_line());

    return failures == 0 ? 0 : 1;
}
