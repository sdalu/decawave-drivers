/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The probe's grammar, with no Pi and no bitters: the library's parser
 * (probe/src/args.c, <dw1000/probe/args.h>) row by row, then the Unix
 * probe's argv (probe/app/unix/options.c) on it. It checks:
 *
 * THE TABLE, every row, read from the table itself, so that a row added
 * is checked without a line here:
 *  - its shape: a name, a help line, commands; no two rows of one name
 *    for one command; a command's optional positionals last;
 *  - its default, given as typed, leaves dw1000_probe_params_default()'s
 *    params as they were;
 *  - every option on every command: accepted where its rows say, refused
 *    elsewhere naming the commands that take it;
 *  - its range ends: the least and the most taken, one past each refused,
 *    the message naming the command, the option and the range;
 *  - every duration: a bare number refused, an unknown unit, a fraction
 *    of a microsecond, a fraction of a second where seconds are whole;
 *    one value in two units the same;
 *  - the usage text names every command and every row.
 *
 * THE UNIX PROBE'S ARGV, parse_args() on argv arrays:
 *  - the defaults a bare run starts from;
 *  - every verb and role, and the positionals each takes, one too few and
 *    one too many refused; a count positional for every role (check's
 *    reads too);
 *  - the cross checks: twr init's equal addresses, --reply-lead against
 *    --reply-wait and the reply time's range, twr's --listen frame and
 *    range, dsend without --lead or --gap,
 *    --cpu's busy time against its period, rx's duration against
 *    --settle, the settle and seq values that cannot run;
 *  - an option given twice refused; two spellings of one field are not
 *    a repeat;
 *  - options after the role's arguments, and "--" ending them;
 *  - this host's own options: --node, --run, --rt, --help, --version;
 *  - the command as typed (probe_cmd_join()), its parts on PARAMS lines,
 *    and every role's PARAMS line made from a command line: each value
 *    it gave, by its key, and the origin with the run's id.
 *
 * Every refusal is EXIT_USAGE and one line on stderr. One line per case;
 * a failing case says why on its own line. Run by tests/tests-probe.sh.
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <dw1000/dw1000.h>
#include <dw1000/probe/args.h>
#include <dw1000/probe/radio.h>
#include <dw1000/probe/role.h>
#include <dw1000/probe/run.h>
#include <dw1000/probe/settle.h>
#include <dw1000/probe/solo.h>

#include "options.h"

#define CHECK_REASON_MAX 512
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

static bool
starts(const char *s, const char *prefix)
{
    return strncmp(s, prefix, strlen(prefix)) == 0;
}

/* A captured text up to its first newline, for a one-line reason:
 * "%.*s" takes the two. */
#define LINE(s)  (int)strcspn((s), "\n"), (s)

#define CHECK(cond)                                                     \
    do {                                                                \
        if (!(cond))                                                    \
            return REASON("%s", #cond);                                 \
    } while (0)

#define ROWS        dw1000_probe_args_table
#define NROWS       dw1000_probe_args_rows
#define CMDS        dw1000_probe_args_cmds
#define ANTD        16475


/*======================================================================*/
/* The library's table                                                  */
/*======================================================================*/

static const struct dw1000_probe_args_cfg every = {
    .cmds = DW1000_PROBE_CMDS_ALL,
};

/* The params a parse starts from for @p cmd's role. */
static void
fresh(struct dw1000_probe_params *p, dw1000_probe_cmd_t cmd)
{
    dw1000_probe_params_default(p, CMDS[cmd].role, ANTD, ANTD);
}

/* The first command a row takes. */
static dw1000_probe_cmd_t
first_cmd(const struct dw1000_probe_arg *row)
{
    unsigned c = 0;

    while (c < DW1000_PROBE_CMD__COUNT && !(row->cmds & (1u << c)))
        c++;
    return (dw1000_probe_cmd_t)c;
}

/* A value in a row's unit as typed: seconds for a field held in them,
 * microseconds otherwise. */
static const char *
in_unit(char *buf, size_t len, const struct dw1000_probe_arg *row,
        uint64_t us)
{
    if (row->unit_us == 1000000u)
        snprintf(buf, len, "%" PRIu64 "s", us / 1000000u);
    else
        snprintf(buf, len, "%" PRIu64 "us", us);
    return buf;
}

/* How a row's value is typed for a sample: its default, or this. */
static const struct {
    const char *name;
    const char *value;
} sample_of[] = {
    { "tx-code",          "9"         },
    { "rx-code",          "9"         },
    { "antenna-delay",    "16000"     },
    { "tx-antenna-delay", "16001"     },
    { "rx-antenna-delay", "16002"     },
    { "len",              "60"        },
    { "reply-lead",       "3ms"       },
    { "reply-wait",       "3ms"       },
    { "jitter",           "100us"     },
    { "lead",             "1ms"       },
    { "io",               "keep"      },
    { "cpu",              "100us/1ms" },
    { "dsweep",           "2ms,7ms"   },
    { "sweep",            "100us"     },
    { "onsweep",          "1ms"       },
    { "force",            "sys,ldo"   },
    { "rxoff",            "3"         },
};


/* The frame a twr --listen row's sample names: the one its end sends
 * that takes a listen; "" for a row with no frame. */
static const char *
listen_frame_of(const struct dw1000_probe_arg *row)
{
    if (row->type != DW1000_PROBE_ARG_LISTEN || row->words == NULL)
        return "";
    return (row->cmds & (1u << DW1000_PROBE_CMD_TWR_INIT)) ? "poll:"
                                                           : "report:";
}

static const char *
sample(const struct dw1000_probe_arg *row)
{
    static char listen[48];

    if (row->type == DW1000_PROBE_ARG_LISTEN) {
        snprintf(listen, sizeof(listen), "%s400us,100us",
                 listen_frame_of(row));
        return listen;
    }
    for (size_t i = 0; i < sizeof(sample_of) / sizeof(sample_of[0]); i++)
        if (strcmp(sample_of[i].name, row->name) == 0)
            return sample_of[i].value;
    /* A gap with no default is dsend's, which requires one. */
    if (row->def == NULL && strcmp(row->name, "gap") == 0)
        return "10ms";
    /* The SFD has none: on the air it is required. */
    if (row->def == NULL && strcmp(row->name, "sfd") == 0)
        return "standard";
    return row->def;
}

/* The shortest words a command runs with: its verb, its word, its
 * required positionals, --sfd and dsend's two required options but
 * @p except; rx's duration left out where @p settles. */
static int
words_of(dw1000_probe_cmd_t cmd, bool settles, const char *except,
         char **argv)
{
    static char *const pos[DW1000_PROBE_CMD__COUNT][3] = {
        [DW1000_PROBE_CMD_TWR_INIT]          = { "0x1", "0x2", "3" },
        [DW1000_PROBE_CMD_TWR_RESP]          = { "0x1", "3" },
        [DW1000_PROBE_CMD_TX]                = { "3" },
        [DW1000_PROBE_CMD_RX]                = { "5s" },
        [DW1000_PROBE_CMD_SEQ_SEND]          = { "3" },
        [DW1000_PROBE_CMD_SEQ_RECEIVE]       = { "60s" },
        [DW1000_PROBE_CMD_SPITIME_CALLS]     = { "10" },
        [DW1000_PROBE_CMD_SPITIME_EVENTS]    = { "10" },
        [DW1000_PROBE_CMD_DSEND]             = { "3" },
    };
    int n = 0;

    argv[n++] = (char *)CMDS[cmd].verb;
    if (CMDS[cmd].word != NULL)
        argv[n++] = (char *)CMDS[cmd].word;
    for (int i = 0; i < 3 && pos[cmd][i] != NULL; i++)
        if (!(cmd == DW1000_PROBE_CMD_RX && settles))
            argv[n++] = pos[cmd][i];
    /* On the air the SFD is required: every command gets one. */
    if (strcmp(except, "sfd") != 0)
        argv[n++] = "--sfd=standard";
    if (cmd == DW1000_PROBE_CMD_DSEND && strcmp(except, "lead") != 0)
        argv[n++] = "--lead=1ms";
    if (cmd == DW1000_PROBE_CMD_DSEND && strcmp(except, "gap") != 0)
        argv[n++] = "--gap=10ms";
    return n;
}

static const char *
case_table_shape(void)
{
    for (size_t i = 0; i < NROWS; i++) {
        const struct dw1000_probe_arg *r = &ROWS[i];
        const bool pos = (r->flags & DW1000_PROBE_ARG_POSITIONAL) != 0;

        if (r->name == NULL || r->help == NULL || r->help[0] == '\0' ||
            r->cmds == 0 || (r->cmds & ~DW1000_PROBE_CMDS_ALL) != 0 ||
            r->type >= DW1000_PROBE_ARG__COUNT)
            return REASON("row %zu (%s): no name, help or commands", i,
                          r->name != NULL ? r->name : "?");
        if (!pos && r->type != DW1000_PROBE_ARG_FLAG && r->metavar == NULL)
            return REASON("--%s: no metavar", r->name);
        if ((r->type == DW1000_PROBE_ARG_DURATION ||
             r->type == DW1000_PROBE_ARG_DURATIONS ||
             r->type == DW1000_PROBE_ARG_PAIR ||
             r->type == DW1000_PROBE_ARG_LISTEN ||
             r->type == DW1000_PROBE_ARG_REPLY) &&
            (r->unit_us == 0 || r->max < r->min || r->max % r->unit_us != 0 ||
             (r->type != DW1000_PROBE_ARG_REPLY && r->min % r->unit_us != 0)))
            return REASON("--%s: its unit or range", r->name);
        if (r->type == DW1000_PROBE_ARG_COUNT && r->max < r->min)
            return REASON("--%s: its range", r->name);
        /* Bounds narrow a count, duration or reply row's range, never
         * widen it, and leave a value in it. */
        if (r->bounds != NULL) {
            uint64_t least, most;

            dw1000_probe_args_range(r, &least, &most);
            if ((r->type != DW1000_PROBE_ARG_COUNT &&
                 r->type != DW1000_PROBE_ARG_DURATION &&
                 r->type != DW1000_PROBE_ARG_REPLY) ||
                most < least || most > r->max ||
                least < (r->type == DW1000_PROBE_ARG_REPLY ? 1 : r->min))
                return REASON("--%s: its bounds", r->name);
        }
        /* One row of a name for each command. */
        for (size_t j = i + 1; j < NROWS; j++)
            if (strcmp(ROWS[j].name, r->name) == 0 &&
                !!(ROWS[j].flags & DW1000_PROBE_ARG_POSITIONAL) == pos &&
                (ROWS[j].cmds & r->cmds) != 0)
                return REASON("--%s: two rows for one command", r->name);
    }
    /* A command's optional positionals come last. */
    for (unsigned c = 0; c < DW1000_PROBE_CMD__COUNT; c++) {
        bool optional = false;

        for (size_t i = 0; i < NROWS; i++) {
            if (!(ROWS[i].flags & DW1000_PROBE_ARG_POSITIONAL) ||
                !(ROWS[i].cmds & (1u << c)))
                continue;
            if (optional && !(ROWS[i].flags & DW1000_PROBE_ARG_OPTIONAL))
                return REASON("%s: <%s> after an optional one", CMDS[c].name,
                              ROWS[i].name);
            optional = (ROWS[i].flags & DW1000_PROBE_ARG_OPTIONAL) != 0;
        }
    }
    return NULL;
}

/* Each default, given as typed, changes nothing; a settle row still sets
 * --settle, which it implies. */
static const char *
case_table_defaults(void)
{
    char err[256];

    for (size_t i = 0; i < NROWS; i++) {
        const struct dw1000_probe_arg *r = &ROWS[i];

        if (r->def == NULL)
            continue;
        for (unsigned c = 0; c < DW1000_PROBE_CMD__COUNT; c++) {
            struct dw1000_probe_params want, got;

            if (!(r->cmds & (1u << c)))
                continue;
            fresh(&want, (dw1000_probe_cmd_t)c);
            fresh(&got,  (dw1000_probe_cmd_t)c);
            if (dw1000_probe_args_apply(r, (dw1000_probe_cmd_t)c, r->def,
                                        &got, err, sizeof(err)) < 0)
                return REASON("%s --%s=%s: %s", CMDS[c].name, r->name,
                              r->def, err);
            if ((r->flags & DW1000_PROBE_ARG_SETTLE) &&
                c == DW1000_PROBE_CMD_TWR_INIT)
                want.twr.settle = true;
            else if (r->flags & DW1000_PROBE_ARG_SETTLE)
                want.settle = true;
            if (memcmp(&want, &got, sizeof(want)) != 0)
                return REASON("%s --%s=%s is not the default", CMDS[c].name,
                              r->name, r->def);
        }
    }
    return NULL;
}

/* Every option on every command: where one of its rows takes the
 * command the run is accepted, elsewhere refused naming them. */
static const char *
case_table_where(void)
{
    char err[512];

    for (size_t i = 0; i < NROWS; i++) {
        const struct dw1000_probe_arg *r = &ROWS[i];
        char opt[96];

        if (r->flags & DW1000_PROBE_ARG_POSITIONAL)
            continue;
        /* The first row of a name speaks for all of them. */
        if (dw1000_probe_args_find(r->name, DW1000_PROBE_CMD__COUNT) != r)
            continue;
        for (unsigned c = 0; c < DW1000_PROBE_CMD__COUNT; c++) {
            const struct dw1000_probe_arg *row =
                dw1000_probe_args_find(r->name, (dw1000_probe_cmd_t)c);
            const struct dw1000_probe_arg *as = row != NULL ? row : r;
            const bool settles = strcmp(as->name, "settle") == 0 ||
                                 (as->flags & DW1000_PROBE_ARG_SETTLE);
            const char *v = sample(as);
            struct dw1000_probe_params p;
            char *argv[12];
            int   n;

            if (v != NULL && as->type != DW1000_PROBE_ARG_FLAG)
                snprintf(opt, sizeof(opt), "--%s=%s", r->name, v);
            else
                snprintf(opt, sizeof(opt), "--%s", r->name);
            n = words_of((dw1000_probe_cmd_t)c, settles, r->name, argv);
            argv[n++] = opt;
            fresh(&p, (dw1000_probe_cmd_t)c);

            const int rc = dw1000_probe_args_parse(n, argv, &every, &p, NULL,
                                                   err, sizeof(err));
#if !DW1000_WITH_ACCUMULATOR
            if (strcmp(r->name, "cir") == 0 && row != NULL) {
                if (rc == 0 || strstr(err, "DW1000_WITH_ACCUMULATOR") == NULL)
                    return REASON("%s --cir: '%s'", CMDS[c].name, err);
                continue;
            }
#endif
#if !DW1000_WITH_TEST_FORCE
            if (row != NULL && row->type == DW1000_PROBE_ARG_WORDS &&
                strcmp(r->name, "force") == 0) {
                if (rc == 0 || strstr(err, "DW1000_WITH_TEST_FORCE") == NULL)
                    return REASON("%s %s: '%s'", CMDS[c].name, opt, err);
                continue;
            }
#endif
            if (row != NULL && rc != 0)
                return REASON("%s %s: refused: %s", CMDS[c].name, opt, err);
            if (row == NULL) {
                char want[64];

                snprintf(want, sizeof(want), "%s: --%s does not apply (only "
                         "to ", CMDS[c].name, r->name);
                if (rc == 0 || !starts(err, want))
                    return REASON("%s %s: '%s', want '%s...'", CMDS[c].name,
                                  opt, rc == 0 ? "accepted" : err, want);
            }
        }
    }
    return NULL;
}

/* One row's value on fresh params: 0, or -1 with the message in err. */
static int
try_row(const struct dw1000_probe_arg *r, const char *v, char *err,
        size_t len)
{
    struct dw1000_probe_params p;

    fresh(&p, first_cmd(r));
    return dw1000_probe_args_apply(r, first_cmd(r), v, &p, err, len);
}

/* A refusal of @p v names the command and the row as typed. */
static const char *
names_it(const struct dw1000_probe_arg *r, const char *v, const char *err)
{
    char want[160];

    if (r->flags & DW1000_PROBE_ARG_POSITIONAL)
        snprintf(want, sizeof(want), "%s: <%s> '%s': ",
                 CMDS[first_cmd(r)].name, r->name, v);
    else
        snprintf(want, sizeof(want), "%s: --%s=%s: ",
                 CMDS[first_cmd(r)].name, r->name, v);
    if (!starts(err, want))
        return REASON("'%s', want '%s...'", err, want);
    if (strstr(err, " to ") == NULL)
        return REASON("'%s' gives no range", err);
    return NULL;
}

static const char *
case_table_ranges(void)
{
    char err[256], lo[48], hi[48], below[48], above[48];
    const char *why;

    for (size_t i = 0; i < NROWS; i++) {
        const struct dw1000_probe_arg *r = &ROWS[i];
        const uint64_t u = r->unit_us;
        /* The range the parser checks: the row's own, a reply's from
         * 1 us; its bounds are the checks across rows'. */
        const uint64_t least = r->type == DW1000_PROBE_ARG_REPLY
                               ? 1 : r->min;
        const uint64_t most  = r->max;

        switch ((dw1000_probe_arg_type_t)r->type) {
        case DW1000_PROBE_ARG_COUNT:
            snprintf(lo, sizeof(lo), "%" PRIu64, least);
            snprintf(hi, sizeof(hi), "%" PRIu64, most);
            snprintf(below, sizeof(below), "%" PRIu64, least - 1);
            snprintf(above, sizeof(above), "%" PRIu64, most + 1);
            if (least == 0)
                below[0] = '\0';
            break;
        case DW1000_PROBE_ARG_DURATION:
        case DW1000_PROBE_ARG_REPLY:
            in_unit(lo, sizeof(lo), r, least);
            in_unit(hi, sizeof(hi), r, most);
            in_unit(below, sizeof(below), r, least - u);
            in_unit(above, sizeof(above), r, most + u);
            if (least == 0)
                below[0] = '\0';
            break;
        case DW1000_PROBE_ARG_DURATIONS: {
            char many[256] = "", more[300];
            size_t n = 0;

            in_unit(lo, sizeof(lo), r, r->min);
            in_unit(hi, sizeof(hi), r, r->max);
            snprintf(below, sizeof(below), "%s,0us", hi);
            snprintf(above, sizeof(above), "%s,%" PRIu64 "us", lo,
                     r->max + 1);
            /* As many as it takes, and one more. */
            for (unsigned k = 0; k < r->n; k++)
                n += (size_t)snprintf(many + n, sizeof(many) - n, "%s%s",
                                      k ? "," : "", lo);
            snprintf(more, sizeof(more), "%s,%s", many, lo);
            if (try_row(r, many, err, sizeof(err)) < 0)
                return REASON("--%s=%s: %s", r->name, many, err);
            if (try_row(r, more, err, sizeof(err)) == 0)
                return REASON("--%s=%s taken", r->name, more);
            break;
        }
        case DW1000_PROBE_ARG_LISTEN: {
            char a[24], b[24];

            /* The listen alone at its least, the idle 0us; both at
             * their most; the listen below, the idle above; each after
             * the row's frame, when it names one. */
            const char *f = listen_frame_of(r);

            in_unit(a, sizeof(a), r, r->min);
            snprintf(lo, sizeof(lo), "%s%s", f, a);
            in_unit(b, sizeof(b), r, r->max);
            snprintf(hi, sizeof(hi), "%s%s,%s", f, b, b);
            in_unit(a, sizeof(a), r, r->min - 1);
            snprintf(below, sizeof(below), "%s%s", f, a);
            in_unit(b, sizeof(b), r, r->max + 1);
            in_unit(a, sizeof(a), r, r->min);
            snprintf(above, sizeof(above), "%s%s,%s", f, a, b);
            if (r->min == 0)
                below[0] = '\0';
            break;
        }
        case DW1000_PROBE_ARG_PAIR: {
            char a[24], b[24];

            in_unit(a, sizeof(a), r, r->min);
            in_unit(b, sizeof(b), r, r->max);
            snprintf(lo, sizeof(lo), "%s%c%s", a, r->n, b);
            snprintf(hi, sizeof(hi), "%s%c%s", b, r->n, a);
            snprintf(below, sizeof(below), "0us%c%s", r->n, b);
            snprintf(above, sizeof(above), "%s%c%" PRIu64 "us", a, r->n,
                     r->max + 1);
            break;
        }
        default:
            continue;
        }
        if (try_row(r, lo, err, sizeof(err)) < 0)
            return REASON("%s=%s: %s", r->name, lo, err);
        if (try_row(r, hi, err, sizeof(err)) < 0)
            return REASON("%s=%s: %s", r->name, hi, err);
        if (below[0] != '\0') {
            if (try_row(r, below, err, sizeof(err)) == 0)
                return REASON("%s=%s taken", r->name, below);
            if ((why = names_it(r, below, err)) != NULL)
                return why;
        }
        if (most < UINT64_MAX / 2) {
            if (try_row(r, above, err, sizeof(err)) == 0)
                return REASON("%s=%s taken", r->name, above);
            if ((why = names_it(r, above, err)) != NULL)
                return why;
        }
    }
    return NULL;
}

/* A duration carries its unit, and one value in two units is one. */
static const char *
case_table_units(void)
{
    static const char *const bad[] = {
        "5", "5m", "5ns", "5 ms", "1.5", "0.5us", "ms", "1.ms", "-1ms",
        "1e3us", "",
    };
    static const char *const same[][2] = {
        { "1.5ms", "1500us" }, { "0.001s", "1000us" }, { "1ms", "1000us" },
    };
    char err[256];

    for (size_t i = 0; i < NROWS; i++) {
        const struct dw1000_probe_arg *r = &ROWS[i];
        const dw1000_probe_cmd_t c = first_cmd(r);
        struct dw1000_probe_params a, b;

        if (r->type != DW1000_PROBE_ARG_DURATION &&
            r->type != DW1000_PROBE_ARG_REPLY &&
            r->type != DW1000_PROBE_ARG_DURATIONS &&
            r->type != DW1000_PROBE_ARG_PAIR &&
            r->type != DW1000_PROBE_ARG_LISTEN)
            continue;
        for (size_t k = 0; k < sizeof(bad) / sizeof(bad[0]); k++) {
            char v[64];

            if (r->type == DW1000_PROBE_ARG_PAIR)
                snprintf(v, sizeof(v), "%s%c%s", bad[k], r->n, bad[k]);
            else
                snprintf(v, sizeof(v), "%s%s", listen_frame_of(r), bad[k]);
            if (try_row(r, v, err, sizeof(err)) == 0)
                return REASON("%s --%s=%s taken", CMDS[c].name, r->name, v);
        }
        if (r->unit_us == 1000000u) {
            /* Whole seconds: 2000ms is 2s, 1500ms none. */
            fresh(&a, c);
            fresh(&b, c);
            if (dw1000_probe_args_apply(r, c, "2s", &a, err, sizeof(err)) ||
                dw1000_probe_args_apply(r, c, "2000ms", &b, err, sizeof(err)))
                return REASON("--%s: %s", r->name, err);
            if (memcmp(&a, &b, sizeof(a)) != 0)
                return REASON("--%s: 2s is not 2000ms", r->name);
            if (try_row(r, "1500ms", err, sizeof(err)) == 0 ||
                strstr(err, "whole seconds") == NULL)
                return REASON("--%s=1500ms: '%s'", r->name, err);
            continue;
        }
        /* In microseconds: 1.5ms is 1500us, 0.001s 1000us; every
         * microsecond row's parse range holds them, and a pair's 2ms
         * second value. */
        if (r->max < (r->type == DW1000_PROBE_ARG_PAIR ? 2000u : 1500u) ||
            (r->type != DW1000_PROBE_ARG_REPLY && r->min > 1000))
            return REASON("--%s: the samples are outside its range",
                          r->name);
        for (size_t k = 0; k < sizeof(same) / sizeof(same[0]); k++) {
            char x[32], y[32];

            if (r->type == DW1000_PROBE_ARG_PAIR) {
                /* The second value of the pair at 2ms, the first below
                 * it: a lead pair as it runs. */
                snprintf(x, sizeof(x), "%s%c2ms", same[k][0], r->n);
                snprintf(y, sizeof(y), "%s%c2000us", same[k][1], r->n);
            } else {
                snprintf(x, sizeof(x), "%s%s", listen_frame_of(r),
                         same[k][0]);
                snprintf(y, sizeof(y), "%s%s", listen_frame_of(r),
                         same[k][1]);
            }
            fresh(&a, c);
            fresh(&b, c);
            if (dw1000_probe_args_apply(r, c, x, &a, err, sizeof(err)) ||
                dw1000_probe_args_apply(r, c, y, &b, err, sizeof(err)))
                return REASON("--%s: %s", r->name, err);
            if (memcmp(&a, &b, sizeof(a)) != 0)
                return REASON("--%s: %s is not %s", r->name, x, y);
        }
    }
    return NULL;
}

static char usage_text[16384];

static void
usage_put(void *ctx, const char *line)
{
    size_t n = strlen(usage_text);

    (void)ctx;
    snprintf(usage_text + n, sizeof(usage_text) - n, "%s\n", line);
}

static const char *
case_table_usage(void)
{
    char want[64];

    usage_text[0] = '\0';
    dw1000_probe_args_usage(usage_put, NULL, "probe", DW1000_PROBE_CMDS_ALL);
    CHECK(starts(usage_text, "usage: probe [options] <role> <arguments> "
                             "[options]\n"));
    for (unsigned c = 0; c < DW1000_PROBE_CMD__COUNT; c++) {
        snprintf(want, sizeof(want), "\n  %s", CMDS[c].name);
        if (strstr(usage_text, want) == NULL)
            return REASON("no %s", CMDS[c].name);
    }
    for (size_t i = 0; i < NROWS; i++) {
        snprintf(want, sizeof(want),
                 (ROWS[i].flags & DW1000_PROBE_ARG_POSITIONAL)
                 ? "\n  <%s> " : "\n  --%s", ROWS[i].name);
        if (strstr(usage_text, want) == NULL)
            return REASON("no %s", ROWS[i].name);
    }
    /* The ranges the libraries give for the default params, not the
     * fields' widths. */
    static const char *const bounds[] = {
        "seq send: the cycles to send; 1 to 536870911\n",
        " 2357999us; default 20ms\n",
        "RX timestamp; 2ms to 18ms,\n",
        "taking the POLL; 2ms to 18ms,\n",
        " narrowed by the frame's airtime\n",
    };
    for (size_t i = 0; i < sizeof(bounds) / sizeof(bounds[0]); i++)
        if (strstr(usage_text, bounds[i]) == NULL)
            return REASON("no '%s'", bounds[i]);
    for (const char *l = usage_text; *l != '\0'; l = strchr(l, '\n') + 1)
        if (strcspn(l, "\n") > 78)
            return REASON("a line past 78: %.*s", LINE(l));
    return NULL;
}


/*======================================================================*/
/* The Unix probe's argv                                                */
/*======================================================================*/

/* What one parse said: its code, stdout, stderr. */
struct parsed {
    int  rc;
    char out[16384];
    char err[1024];
};

static struct parsed        p;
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

/* parse_args() on argv as given, its stdout and stderr captured. */
static void
parse_bare(char **argv)
{
    FILE *fo = tmpfile();
    FILE *fe = tmpfile();
    int   so, se;

    memset(&p, 0, sizeof(p));
    if (fo == NULL || fe == NULL) {
        snprintf(p.err, sizeof(p.err), "no temporary file");
        p.rc = -99;
        return;
    }
    fflush(stdout);
    fflush(stderr);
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
    slurp(fo, p.out, sizeof(p.out));
    slurp(fe, p.err, sizeof(p.err));
}

/* parse_bare(), with --sfd=standard put first when argv names no SFD:
 * a run on the air requires one, and the steps that are not about it
 * give it as every caller must. case_sfd() is the one about it. */
static void
parse(char **argv)
{
    char *with[64];
    int   n = 0;

    for (int i = 0; argv[i] != NULL; i++)
        if (strncmp(argv[i], "--sfd", 5) == 0) {
            parse_bare(argv);
            return;
        }
    with[n++] = argv[0];
    with[n++] = "--sfd=standard";
    for (int i = 1; argv[i] != NULL && n < 63; i++)
        with[n++] = argv[i];
    with[n] = NULL;
    parse_bare(with);
}

/* A run that goes on: GO_ON and nothing said. */
#define WANT_GO_ON()                                                    \
    do {                                                                \
        if (p.rc != PROBE_PARSE_GO_ON)                                  \
            return REASON("rc %d, stderr '%.*s'", p.rc, LINE(p.err));   \
        if (p.err[0] != '\0' || p.out[0] != '\0')                       \
            return REASON("said '%.*s%.*s'", LINE(p.out), LINE(p.err)); \
    } while (0)

/* A refusal: EXIT_USAGE and one line on stderr, opening with prefix. */
#define WANT_USAGE(prefix)                                              \
    do {                                                                \
        if (p.rc != EXIT_USAGE)                                         \
            return REASON("rc %d, want EXIT_USAGE", p.rc);              \
        if (!starts(p.err, (prefix)))                                   \
            return REASON("stderr '%.*s', want '%s'", LINE(p.err),      \
                          (prefix));                                    \
        if (strchr(p.err, '\n') != p.err + strlen(p.err) - 1)           \
            return REASON("stderr not one line: '%s'", p.err);         \
    } while (0)

static const char *
case_defaults(void)
{
    const struct dw1000_probe_settle_params sd =
        DW1000_PROBE_SETTLE_PARAMS_DEFAULT;
    const struct dw1000_probe_twr_params td = DW1000_PROBE_TWR_PARAMS_DEFAULT;
    struct dw1000_probe_radio rd;

    parse(ARGV("rx", "5s"));
    WANT_GO_ON();
    CHECK(strcmp(o.prog, "probe") == 0);
    CHECK(o.action == ACTION_ROLE && o.args.cmd == DW1000_PROBE_CMD_RX);
    CHECK(o.params.twr.warmup == td.warmup && !o.params.twr.ss &&
          !o.params.twr.cir && o.params.twr.len == 0 &&
          o.params.len == 0 && o.params.seq.len == 0);
    CHECK(o.params.twr.gap_us == td.gap_us &&
          o.params.twr.listen_frame == DW1000_PROBE_TWR_FRAME_NONE &&
          o.params.twr.listen.listen_us == 0 &&
          o.params.twr.listen.idle_us == 0);
    CHECK(o.params.twr.reply == DW1000_PROBE_REPLY_IMMEDIATE &&
          o.params.twr.reply_us == 0);
    CHECK(o.params.gap_us == DW1000_PROBE_TX_GAP_US &&
          o.params.jitter_us == 0);
    CHECK(o.params.dsend.lead_us == 0 &&
          o.params.dsend.io == DW1000_PROBE_IO_NONE &&
          o.params.dsend.cpu_busy_us == 0);
    CHECK(!o.params.settle && !o.params.rt);
    CHECK(memcmp(&o.params.settle_params, &sd, sizeof(sd)) == 0);
    CHECK(o.params.power == DW1000_TX_POWER_AUTO);
    CHECK(o.params.dblbuff && !o.params.rxauto && !o.params.rearm_stamp);
    CHECK(o.params.check.reads == DW1000_PROBE_CHECK_READS_DEFAULT);
    CHECK(strcmp(o.params.seq.app, "probe-unix") == 0 &&
          strcmp(o.params.spitime.app, "probe-unix") == 0);
    /* 154.6 m round trip: 16475 ticks each way. */
    CHECK(o.params.radio.tx_antenna_delay == 16475 &&
          o.params.radio.rx_antenna_delay == 16475);
    /* Zeroed first: memcmp() reads the padding too, and o's is zero. */
    memset(&rd, 0, sizeof(rd));
    dw1000_probe_radio_default(&rd, 16475, 16475);
    CHECK(memcmp(&o.params.radio, &rd, sizeof(rd)) == 0);
    /* No --node: the host's name, never empty. */
    CHECK(o.node_name[0] != '\0');
    return NULL;
}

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
        parse(ARGV((char *)rb[i].verb, "--channel=2"));
        WANT_GO_ON();
        CHECK(o.action == rb[i].action && o.params.radio.channel == 2);

        parse(ARGV((char *)rb[i].verb, "1"));
        WANT_USAGE("probe: ");
        CHECK(strstr(p.err, "one argument too many: '1'") != NULL);
        parse(ARGV((char *)rb[i].verb, "--ss"));
        WANT_USAGE("probe: ");
        CHECK(strstr(p.err, "--ss does not apply") != NULL);
    }
    return NULL;
}

static const char *
case_twr_init(void)
{
    parse(ARGV("twr", "init", "0x1", "0x2", "3"));
    WANT_GO_ON();
    CHECK(o.action == ACTION_ROLE &&
          o.params.role == DW1000_PROBE_ROLE_TWR_INIT);
    CHECK(o.params.twr.own_addr == 1 && o.params.twr.peer_addr == 2);
    CHECK(o.params.twr.count == 3);

    parse(ARGV("twr", "init", "0x1", "0x2"));
    WANT_USAGE("probe: twr init: needs <count>");
    parse(ARGV("twr", "init", "0x1", "0x2", "3", "4"));
    WANT_USAGE("probe: twr init: one argument too many: '4'");
    return NULL;
}

static const char *
case_twr_resp(void)
{
    parse(ARGV("twr", "resp", "0xc939", "7"));
    WANT_GO_ON();
    CHECK(o.params.role == DW1000_PROBE_ROLE_TWR_RESP);
    CHECK(o.params.twr.own_addr == 0xc939 && o.params.twr.count == 7);

    parse(ARGV("twr", "resp", "0x1"));
    WANT_USAGE("probe: twr resp: needs <count>");
    parse(ARGV("twr", "resp", "0x1", "2", "3"));
    WANT_USAGE("probe: twr resp: one argument too many: '3'");
    return NULL;
}

static const char *
case_twr_refusals(void)
{
    parse(ARGV("twr", "init", "0x5", "0x5", "3"));
    WANT_USAGE("probe: twr init: <own_addr> and <peer_addr> are the same");
    parse(ARGV("twr", "init", "0x1", "zz", "3"));
    WANT_USAGE("probe: twr init: <peer_addr> 'zz': an address, 0x0001 to "
               "0xffff");
    parse(ARGV("twr", "resp", "0x0", "3"));
    WANT_USAGE("probe: twr resp: <own_addr> '0x0': an address");
    /* Hex only: neither decimal nor octal is read as an address. */
    parse(ARGV("twr", "resp", "10", "3"));
    WANT_USAGE("probe: twr resp: <own_addr> '10': an address");
    parse(ARGV("twr", "resp", "010", "3"));
    WANT_USAGE("probe: twr resp: <own_addr> '010': an address");
    parse(ARGV("twr", "resp", "0x1", "0"));
    WANT_USAGE("probe: twr resp: <count> '0': a whole number, 1 to ");
    /* The gap: up to the longest a default double-sided run takes with
     * 3 POLLs lost in a row, the responder's 10s wait less 1us, over 4,
     * less the longest attempt, 142ms. The bench's 1s is taken. */
    parse(ARGV("--gap=2357999us", "twr", "init", "0x1", "0x2", "3"));
    WANT_GO_ON();
    CHECK(o.params.twr.gap_us == 2357999);
    parse(ARGV("--gap=1s", "twr", "init", "0x1", "0x2", "3"));
    WANT_GO_ON();
    parse(ARGV("--gap=2358000us", "twr", "init", "0x1", "0x2", "3"));
    WANT_USAGE("probe: twr init: --gap=2358ms is above 2357999us: the "
               "responder's wait for the next POLL (10s) must outlast 3 "
               "POLLs lost in a row\n");
    /* The parser checks the field's range, the check across rows the
     * params the parse holds: a shorter wait than the default's, as a
     * board's settings hold, refuses less; a longer one takes more. */
    {
        struct dw1000_probe_params q;
        char *w[] = { "--gap=1s", "twr", "init", "0x1", "0x2", "3",
                      "--sfd=standard", NULL };
        char  err[256];

        fresh(&q, DW1000_PROBE_CMD_TWR_INIT);
        q.twr.poll_timeout_us = 1000000U;
        CHECK(dw1000_probe_args_parse(7, w, &every, &q, NULL, err,
                                      sizeof(err)) < 0);
        if (strcmp(err, "twr init: --gap=1s is above 107999us: the "
                   "responder's wait for the next POLL (1s) must outlast "
                   "3 POLLs lost in a row") != 0)
            return REASON("'%s'", err);
        fresh(&q, DW1000_PROBE_CMD_TWR_INIT);
        q.twr.poll_timeout_us = 20000000U;
        w[0] = "--gap=4s";
        if (dw1000_probe_args_parse(7, w, &every, &q, NULL, err,
                                    sizeof(err)) < 0)
            return REASON("a 20s POLL wait, --gap=4s: '%s'", err);
        CHECK(q.twr.gap_us == 4000000U);
    }
    return NULL;
}

/* twr, seq and spitime take their second word: neither alone, nor another
 * word, nor the one-word forms. */
static const char *
case_twr_end(void)
{
    parse(ARGV("twr"));
    WANT_USAGE("probe: twr needs init or resp");
    parse(ARGV("twr", "bogus", "1", "3"));
    WANT_USAGE("probe: twr: 'bogus' is not init or resp");
    parse(ARGV("twr_init", "1", "2", "3"));
    WANT_USAGE("probe: unknown role 'twr_init'");
    parse(ARGV("seq"));
    WANT_USAGE("probe: seq needs send or receive");
    parse(ARGV("seq", "both", "3"));
    WANT_USAGE("probe: seq: 'both' is not send or receive");
    parse(ARGV("rxoffstep", "send", "3"));
    WANT_USAGE("probe: unknown role 'rxoffstep'");
    /* An end word given to a role that has none is not its count. */
    parse(ARGV("tx", "init", "3"));
    WANT_USAGE("probe: tx: <count> 'init': a whole number");
    return NULL;
}

static const char *
case_tx(void)
{
    parse(ARGV("tx", "4"));
    WANT_GO_ON();
    CHECK(o.params.role == DW1000_PROBE_ROLE_TX && o.params.count == 4);

    parse(ARGV("tx"));
    WANT_USAGE("probe: tx: needs <count>");
    parse(ARGV("tx", "1", "2"));
    WANT_USAGE("probe: tx: one argument too many: '2'");
    parse(ARGV("tx", "-1"));
    WANT_USAGE("probe: tx: <count> '-1': a whole number");
    return NULL;
}

/* --force: a set of words, in any order, each once, stored one bit per
 * word; the rest refused naming the row. Applied to the row alone: the
 * build's own refusal without DW1000_WITH_TEST_FORCE comes after. */
static const char *
case_force_words(void)
{
    static const struct { const char *v; int bits; } t[] = {
        { "sys,ldo", 0x09 }, { "ldo,sys", 0x09 }, { "rx", 0x02 },
        { "sys,rx,pll,ldo", 0x0f }, { "pll", 0x04 },
        { "", -1 }, { "sys,", -1 }, { ",sys", -1 }, { "bogus", -1 },
        { "sys,sys", -1 }, { "SYS", -1 }, { "sys,,ldo", -1 },
    };
    const struct dw1000_probe_arg *r =
        dw1000_probe_args_find("force", DW1000_PROBE_CMD_SEQ_SEND);
    char err[256];

    if (r == NULL || r->type != DW1000_PROBE_ARG_WORDS)
        return "seq send has no --force of words";
    for (size_t i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
        struct dw1000_probe_params p;

        fresh(&p, DW1000_PROBE_CMD_SEQ_SEND);
        const int rc = dw1000_probe_args_apply(r, DW1000_PROBE_CMD_SEQ_SEND,
                                               t[i].v, &p, err, sizeof(err));
        if (t[i].bits < 0 ? rc == 0 : (rc != 0 || p.seq.force != t[i].bits))
            return REASON("--force=%s: rc %d, 0x%02x, want %d", t[i].v, rc,
                          (unsigned)p.seq.force, t[i].bits);
        if (rc != 0 && strstr(err, "--force") == NULL)
            return REASON("--force=%s: '%s' does not name the row",
                          t[i].v, err);
    }
    return NULL;
}

static const char *
case_rx(void)
{
    parse(ARGV("rx", "5s"));
    WANT_GO_ON();
    CHECK(o.params.role == DW1000_PROBE_ROLE_RX && o.params.seconds == 5);
    parse(ARGV("rx", "120000ms"));
    WANT_GO_ON();
    CHECK(o.params.seconds == 120);

    parse(ARGV("rx"));
    WANT_USAGE("probe: rx: needs <duration>, or --settle");
    parse(ARGV("rx", "5"));
    WANT_USAGE("probe: rx: <duration> '5': a duration takes its unit, us, "
               "ms or s, 1s to ");
    parse(ARGV("rx", "2min"));
    WANT_USAGE("probe: rx: <duration> '2min': a duration takes its unit");
    parse(ARGV("rx", "0s"));
    WANT_USAGE("probe: rx: <duration> '0s': out of range, 1s to ");
    parse(ARGV("rx", "1500ms"));
    WANT_USAGE("probe: rx: <duration> '1500ms': whole seconds only");
    parse(ARGV("--settle", "rx"));
    WANT_GO_ON();
    CHECK(o.params.settle && o.params.seconds == 0);
    parse(ARGV("--settle", "rx", "5s"));
    WANT_USAGE("probe: rx: <duration> does not go with --settle");
    return NULL;
}

static const char *
case_temperature(void)
{
    parse(ARGV("temperature"));
    WANT_GO_ON();
    CHECK(o.params.role == DW1000_PROBE_ROLE_TEMPERATURE &&
          o.params.seconds == 0);
    parse(ARGV("temperature", "0s"));
    WANT_GO_ON();
    parse(ARGV("temperature", "10s"));
    WANT_GO_ON();
    CHECK(o.params.seconds == 10);
    parse(ARGV("temperature", "1s", "2s"));
    WANT_USAGE("probe: temperature: one argument too many: '2s'");

    /* --settle, as rx takes it: no duration with it. */
    parse(ARGV("--settle", "temperature"));
    WANT_GO_ON();
    CHECK(o.params.settle && o.params.seconds == 0);
    parse(ARGV("--settle", "temperature", "5s"));
    WANT_USAGE("probe: temperature: <duration> does not go with --settle: "
               "it samples until settled");
    parse(ARGV("--settle", "temperature", "0s"));
    WANT_USAGE("probe: temperature: <duration> does not go with --settle");
    parse(ARGV("temperature", "--settle-window=10s", "--settle-windows=3",
               "--settle-threshold=0.5", "--settle-give-up=1000s"));
    WANT_GO_ON();
    CHECK(o.params.settle && o.params.settle_params.window_s == 10 &&
          o.params.settle_params.windows == 3 &&
          o.params.settle_params.threshold_cdeg == 50 &&
          o.params.settle_params.give_up_s == 1000);
    parse(ARGV("--settle-give-up=1s", "temperature"));
    WANT_USAGE("probe: temperature: these settle values cannot settle");

    /* --rxoff: its own schedule, so neither a duration nor --settle. */
    parse(ARGV("temperature", "--rxoff=3"));
    WANT_GO_ON();
    CHECK(o.params.rxoff == 3 && !o.params.settle && o.params.seconds == 0);
    parse(ARGV("temperature", "--rxoff=0"));
    WANT_USAGE("probe: temperature: --rxoff=0: a whole number, 1 to 100000");
    parse(ARGV("temperature", "--rxoff=3", "5s"));
    WANT_USAGE("probe: temperature: --rxoff does not go with <duration>");
    parse(ARGV("temperature", "--rxoff=3", "--settle"));
    WANT_USAGE("probe: temperature: --rxoff does not go with --settle");
    parse(ARGV("rx", "5s", "--rxoff=3"));
    WANT_USAGE("probe: rx: --rxoff does not apply (only to temperature)");

    parse(ARGV("--settle", "tx", "3"));
    WANT_USAGE("probe: tx: --settle does not apply (only to twr init, rx, "
               "temperature)");
    return NULL;
}

static const char *
case_seq(void)
{
    const struct dw1000_probe_seq_params *r = &o.params.seq;

    parse(ARGV("seq", "send", "3"));
    WANT_GO_ON();
    CHECK(o.params.role == DW1000_PROBE_ROLE_SEQ_SEND);
    CHECK(r->cycles == 3 && r->first_us == 17000 && r->fired_us == 2000 &&
          r->gap_us == 10000 && !r->rxon && !r->idleoff && !r->cancel);
    CHECK(r->sweeps == 0 && r->onsweeps == 0 && r->dsweeps == 0);
    CHECK(r->listen.listen_us == 0 && r->listen.idle_us == 0);

    parse(ARGV("--leads=8ms,1.5ms", "--gap=5ms", "--rxon", "--idleoff",
               "--sweep=100us,0.2ms", "--onsweep=500us", "--cancel",
               "--dsweep=2ms,7ms,12ms,17ms", "--listen=400us,0.1ms", "seq",
               "send", "2"));
    WANT_GO_ON();
    CHECK(r->cancel && r->dsweeps == 4 && r->dsweep_us[0] == 2000 &&
          r->dsweep_us[1] == 7000 && r->dsweep_us[2] == 12000 &&
          r->dsweep_us[3] == 17000);
    CHECK(r->first_us == 8000 && r->fired_us == 1500 && r->gap_us == 5000 &&
          r->rxon && r->idleoff);
    CHECK(r->sweeps == 2 && r->sweep_us[0] == 100 && r->sweep_us[1] == 200 &&
          r->onsweeps == 1 && r->onsweep_us[0] == 500);
    CHECK(r->listen.listen_us == 400 && r->listen.idle_us == 100);

    parse(ARGV("seq", "receive", "60s"));
    WANT_GO_ON();
    CHECK(o.params.role == DW1000_PROBE_ROLE_SEQ_RECEIVE &&
          o.params.seconds == 60);

    parse(ARGV("seq", "send"));
    WANT_USAGE("probe: seq send: needs <cycles>");
    parse(ARGV("seq", "send", "0"));
    WANT_USAGE("probe: seq send: <cycles> '0': a whole number, 1 to ");
    /* Up to UINT32_MAX over the default cycle's 8 frames; an optional
     * frame narrows it across rows. */
    parse(ARGV("seq", "send", "536870911"));
    WANT_GO_ON();
    CHECK(o.params.seq.cycles == 536870911u);
    parse(ARGV("seq", "send", "536870912"));
    WANT_USAGE("probe: seq send: these seq values cannot run: too many "
               "cycles: the frame numbers would wrap\n");
    parse(ARGV("--idleoff", "seq", "send", "536870911"));
    WANT_USAGE("probe: seq send: these seq values cannot run: too many "
               "cycles: the frame numbers would wrap\n");
    parse(ARGV("--rxon", "seq", "receive", "60s"));
    WANT_USAGE("probe: seq receive: --rxon does not apply (only to "
               "seq send)");
    parse(ARGV("--gap=5ms", "seq", "receive", "60s"));
    WANT_USAGE("probe: seq receive: --gap does not apply (only to "
               "twr init, tx, seq send, dsend)");
    parse(ARGV("--leads=1ms,2ms", "seq", "send", "3"));
    WANT_USAGE("probe: seq send: these seq values cannot run");
    /* The short lead is X's margin ahead of its first instant: from
     * 1 ms, and below the long lead, which X and Y span in all */
    parse(ARGV("--leads=8ms,0.5ms", "seq", "send", "3"));
    WANT_USAGE("probe: seq send: these seq values cannot run");
    parse(ARGV("--leads=2ms,2ms", "seq", "send", "3"));
    WANT_USAGE("probe: seq send: these seq values cannot run");
    parse(ARGV("--leads=17,2", "seq", "send", "3"));
    WANT_USAGE("probe: seq send: --leads=17,2: two durations joined "
               "by ','");
    parse(ARGV("--sweep=41ms", "seq", "send", "1"));
    WANT_USAGE("probe: seq send: --sweep=41ms: 1 to 8 durations");
    parse(ARGV("--dsweep=2ms,41ms", "seq", "send", "1"));
    WANT_USAGE("probe: seq send: --dsweep=2ms,41ms: 1 to 8 durations");
    /* The listen: from 1us, its idle from 0us, each to 40ms; the idle
     * alone is no listen. */
    parse(ARGV("--listen=40ms,40ms", "seq", "send", "1"));
    WANT_GO_ON();
    CHECK(r->listen.listen_us == 40000 && r->listen.idle_us == 40000);
    parse(ARGV("--listen=1us,0us", "seq", "send", "1"));
    WANT_GO_ON();
    CHECK(r->listen.listen_us == 1 && r->listen.idle_us == 0);
    parse(ARGV("--listen=0us,100us", "seq", "send", "1"));
    WANT_USAGE("probe: seq send: --listen=0us,100us: LISTEN[,IDLE], the "
               "listen 1us to 40ms, the idle 0us to 40ms");
    parse(ARGV("--listen=400us,40001us", "seq", "send", "1"));
    WANT_USAGE("probe: seq send: --listen=400us,40001us: LISTEN[,IDLE]");
    parse(ARGV("--listen=400", "seq", "send", "1"));
    WANT_USAGE("probe: seq send: --listen=400: LISTEN[,IDLE]");
    parse(ARGV("--listen=400us,", "seq", "send", "1"));
    WANT_USAGE("probe: seq send: --listen=400us,: LISTEN[,IDLE]");
    parse(ARGV("--listen=400us", "seq", "receive", "60s"));
    WANT_USAGE("probe: seq receive: --listen does not apply");
    parse(ARGV("--rxon", "tx", "3"));
    WANT_USAGE("probe: tx: --rxon does not apply");
    return NULL;
}

static const char *
case_spitime(void)
{
    parse(ARGV("spitime", "calls", "1"));
    WANT_GO_ON();
    CHECK(o.params.role == DW1000_PROBE_ROLE_SPITIME &&
          o.params.spitime.count == 1 && !o.params.spitime.events);
    parse(ARGV("--no-dblbuff", "spitime", "events", "1000"));
    WANT_GO_ON();
    CHECK(o.params.spitime.count == 1000 && o.params.spitime.events &&
          !o.params.dblbuff);
    parse(ARGV("--rearm-stamp", "spitime", "events", "10"));
    WANT_GO_ON();
    CHECK(o.params.rearm_stamp);

    parse(ARGV("spitime", "10"));
    WANT_USAGE("probe: spitime: '10' is not calls or events");
    parse(ARGV("spitime"));
    WANT_USAGE("probe: spitime needs calls or events");
    parse(ARGV("spitime", "calls"));
    WANT_USAGE("probe: spitime calls: needs <count>");
    parse(ARGV("spitime", "events", "1001"));
    WANT_USAGE("probe: spitime events: <count> '1001': a whole number, 1 "
               "to 1000");
    parse(ARGV("--gap=5ms", "spitime", "calls", "10"));
    WANT_USAGE("probe: spitime calls: --gap does not apply");
    parse(ARGV("spitime", "events", "10", "--lead=500us"));
    WANT_USAGE("probe: spitime events: --lead does not apply (only to "
               "dsend)");
    parse(ARGV("spitime", "events", "10", "--rxauto"));
    WANT_USAGE("probe: spitime events: --rxauto does not apply");
    parse(ARGV("--rearm-stamp", "spitime", "calls", "10"));
    WANT_USAGE("probe: spitime calls: --rearm-stamp does not apply (only "
               "to twr init, twr resp, seq receive, spitime events)");
    parse(ARGV("--rearm-stamp", "rx", "1s"));
    WANT_USAGE("probe: rx: --rearm-stamp does not apply");
    return NULL;
}

/* rxclear takes no argument, and no option of its own. */
static const char *
case_rxclear(void)
{
    parse(ARGV("rxclear"));
    WANT_GO_ON();
    CHECK(o.action == ACTION_ROLE &&
          o.params.role == DW1000_PROBE_ROLE_RXCLEAR);
    parse(ARGV("--no-dblbuff", "--channel=2", "rxclear"));
    WANT_GO_ON();
    CHECK(!o.params.dblbuff && o.params.radio.channel == 2);

    parse(ARGV("rxclear", "1"));
    WANT_USAGE("probe: rxclear: one argument too many: '1'");
    parse(ARGV("--air", "rxclear"));
    WANT_USAGE("probe: rxclear: --air does not apply (only to check)");
    parse(ARGV("--rxauto", "rxclear"));
    WANT_USAGE("probe: rxclear: --rxauto does not apply");
    return NULL;
}

/* check's reads are its positional, as every role's count is. */
static const char *
case_check(void)
{
    parse(ARGV("check"));
    WANT_GO_ON();
    CHECK(o.params.role == DW1000_PROBE_ROLE_CHECK &&
          o.params.check.reads == DW1000_PROBE_CHECK_READS_DEFAULT &&
          !o.params.check.air && !o.params.force);
    parse(ARGV("check", "1"));
    WANT_GO_ON();
    CHECK(o.params.check.reads == 1);
    parse(ARGV("check", "10000000", "--air", "--force"));
    WANT_GO_ON();
    CHECK(o.params.check.reads == 10000000 && o.params.check.air &&
          o.params.force);

    parse(ARGV("check", "--reads=10"));
    WANT_USAGE("probe: check: unknown option --reads=10");
    parse(ARGV("check", "0"));
    WANT_USAGE("probe: check: <reads> '0': a whole number, 1 to 10000000");
    parse(ARGV("check", "10000001"));
    WANT_USAGE("probe: check: <reads> '10000001': a whole number");
    parse(ARGV("check", "1", "2"));
    WANT_USAGE("probe: check: one argument too many: '2'");
    parse(ARGV("--air", "--air", "check"));
    WANT_USAGE("probe: check: --air given twice");
    parse(ARGV("--air=1", "check"));
    WANT_USAGE("probe: check: --air=1: takes no value");
    parse(ARGV("--tx", "check"));
    WANT_USAGE("probe: check: unknown option --tx");
    parse(ARGV("--air", "spitime", "calls", "10"));
    WANT_USAGE("probe: spitime calls: --air does not apply (only to check)");
    parse(ARGV("--force", "rx", "1s"));
    WANT_USAGE("probe: rx: --force does not apply (only to seq send, check)");
    return NULL;
}

static const char *
case_options_twr(void)
{
    parse(ARGV("--ss", "--warmup=7", "--gap=30ms",
               "twr", "init", "0x1", "0x2", "3"));
    WANT_GO_ON();
    CHECK(o.params.twr.ss && o.params.twr.warmup == 7);
    CHECK(o.params.twr.gap_us == 30000 &&
          o.params.gap_us == DW1000_PROBE_TX_GAP_US);
    parse(ARGV("--warmup=0", "twr", "init", "0x1", "0x2", "3"));
    WANT_GO_ON();
    CHECK(o.params.twr.warmup == 0);
    parse(ARGV("--ss", "--len=60", "twr", "resp", "0x1", "3"));
    WANT_GO_ON();
    CHECK(o.params.twr.ss && o.params.twr.len == 60);
    /* The ranges: the shortest frame's 14 octets to a standard frame's
     * 127; a warm-up up to 100000. */
    parse(ARGV("--len=14", "twr", "init", "0x1", "0x2", "3"));
    WANT_GO_ON();
    parse(ARGV("--len=127", "twr", "resp", "0x1", "3"));
    WANT_GO_ON();
    CHECK(o.params.twr.len == 127);
    parse(ARGV("--len=13", "twr", "init", "0x1", "0x2", "3"));
    WANT_USAGE("probe: twr init: --len=13: a whole number, 14 to 127");
    parse(ARGV("--len=128", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --len=128: a whole number, 14 to 127");
    parse(ARGV("--warmup=100001", "twr", "init", "0x1", "0x2", "3"));
    WANT_USAGE("probe: twr init: --warmup=100001: a whole number, 0 to "
               "100000");
    /* --len is one meaning for twr, tx and seq send, each its own
     * field; --payload is no option. */
    parse(ARGV("--len=100", "tx", "1"));
    WANT_GO_ON();
    CHECK(o.params.len == 100 && o.params.twr.len == 0 &&
          o.params.seq.len == 0);
    parse(ARGV("--len=127", "seq", "send", "1"));
    WANT_GO_ON();
    CHECK(o.params.seq.len == 127 && o.params.len == 0);
    parse(ARGV("--len=13", "tx", "1"));
    WANT_USAGE("probe: tx: --len=13: a whole number, 14 to 127");
    parse(ARGV("--len=128", "seq", "send", "1"));
    WANT_USAGE("probe: seq send: --len=128: a whole number, 14 to 127");
    parse(ARGV("--len=100", "rx", "5s"));
    WANT_USAGE("probe: rx: --len does not apply (only to twr init, twr "
               "resp, tx, seq send)");
    parse(ARGV("--len=100", "dsend", "--lead=1ms", "--gap=10ms", "1"));
    WANT_USAGE("probe: dsend: --len does not apply");
    parse(ARGV("--payload=100", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: unknown option --payload=100");
    parse(ARGV("--warmup=3", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --warmup does not apply (only to twr "
               "init)");
    parse(ARGV("--gap=30ms", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --gap does not apply");

    /* --settle: the initiator's own rule, in twr's params, not rx's. */
    parse(ARGV("--settle", "twr", "init", "0x1", "0x2", "3"));
    WANT_GO_ON();
    CHECK(o.params.twr.settle && !o.params.settle &&
          o.params.twr.settle_params.window_s == 30 &&
          o.params.twr.settle_params.windows == 4 &&
          o.params.twr.settle_params.threshold_cdeg == 20 &&
          o.params.twr.settle_params.give_up_s == 900);
    parse(ARGV("twr", "init", "0x1", "0x2", "3", "--settle-window=10s",
               "--settle-windows=3", "--settle-threshold=0.5",
               "--settle-give-up=1000s"));
    WANT_GO_ON();
    CHECK(o.params.twr.settle && !o.params.settle &&
          o.params.twr.settle_params.window_s == 10 &&
          o.params.twr.settle_params.windows == 3 &&
          o.params.twr.settle_params.threshold_cdeg == 50 &&
          o.params.twr.settle_params.give_up_s == 1000 &&
          o.params.settle_params.window_s == 30);
    parse(ARGV("--settle-give-up=1s", "twr", "init", "0x1", "0x2", "3"));
    WANT_USAGE("probe: twr init: these settle values cannot settle");
    parse(ARGV("--settle", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --settle does not apply (only to twr "
               "init, rx, temperature)");
#if !DW1000_WITH_ACCUMULATOR
    parse(ARGV("--cir", "twr", "init", "0x1", "0x2", "3"));
    WANT_USAGE("probe: twr init: --cir needs the driver's accumulator read");
#endif
    return NULL;
}

/* --reply-lead and --reply-wait: the mode and the value stored; the two
 * together refused; a reply time outside the host's setup to the frame
 * timeout less it refused with the range. The airtime's part of the
 * range is the radio's, checked once it is up. */
static const char *
case_options_reply(void)
{
    parse(ARGV("--reply-lead=3ms", "twr", "resp", "0x1", "3"));
    WANT_GO_ON();
    CHECK(o.params.twr.reply == DW1000_PROBE_REPLY_LEAD &&
          o.params.twr.reply_us == 3000);
    parse(ARGV("twr", "resp", "0x1", "3", "--reply-wait=18ms"));
    WANT_GO_ON();
    CHECK(o.params.twr.reply == DW1000_PROBE_REPLY_WAIT &&
          o.params.twr.reply_us == 18000);
    parse(ARGV("--reply-lead=2ms", "twr", "resp", "0x1", "3"));
    WANT_GO_ON();

    parse(ARGV("--reply-lead=3ms", "--reply-wait=3ms", "twr", "resp", "0x1",
               "3"));
    WANT_USAGE("probe: twr resp: --reply-lead and --reply-wait exclude each "
               "other");
    parse(ARGV("--reply-lead=1999us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --reply-lead=1999us is outside 2ms to "
               "18ms, the host's setup to the frame timeout less it\n");
    parse(ARGV("--reply-wait=18001us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --reply-wait=18001us is outside 2ms to "
               "18ms, the host's setup to the frame timeout less it\n");
    /* The range across rows is the params the parse holds: a shorter
     * frame timeout than the default's, as a board's settings hold,
     * narrows it. */
    {
        struct dw1000_probe_params q;
        char *w[] = { "--reply-lead=9ms", "twr", "resp", "0x1", "3", NULL };
        char  err[256];

        fresh(&q, DW1000_PROBE_CMD_TWR_RESP);
        q.twr.frame_timeout_us = 10000U;
        CHECK(dw1000_probe_args_parse(5, w, &every, &q, NULL, err,
                                      sizeof(err)) < 0);
        if (strcmp(err, "twr resp: --reply-lead=9ms is outside 2ms to 8ms, "
                   "the host's setup to the frame timeout less it") != 0)
            return REASON("'%s'", err);
    }
    parse(ARGV("--reply-wait=3000", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --reply-wait=3000: a duration takes its "
               "unit");
    parse(ARGV("--reply-lead=3ms", "twr", "init", "0x1", "0x2", "3"));
    WANT_USAGE("probe: twr init: --reply-lead does not apply (only to twr "
               "resp)");
    return NULL;
}

/* --listen for twr: the frame this end sends that takes one, poll at
 * the initiator, report at the responder; FRAME:LISTEN[,IDLE], the two
 * together at most the time before the frame less 100us (1900us before
 * REPORT, --gap less 100us before POLL); RESPONSE and FINAL refused,
 * and why. report:L,G is today's REPORT window, L then G. */
static const struct twr_listen_case {
    const char *opt;
    uint32_t    listen_us, idle_us;
} twr_listen_good[] = {
    { "--listen=report:400us,500us",  400,  500 },
    { "--listen=report:1us,1899us",   1,    1899 },
    { "--listen=report:1.899ms,1us",  1899, 1 },
    { "--listen=report:1900us",       1900, 0 },
    { "--listen=report:400us,0us",    400,  0 },
};

static const char *
case_options_listen(void)
{
    static const char *const over[] = {
        "--listen=report:1900us,1us", "--listen=report:1us,1900us",
        "--listen=report:1ms,901us",
    };

    for (size_t i = 0; i < sizeof(twr_listen_good) / sizeof(twr_listen_good[0]);
         i++) {
        parse(ARGV((char *)twr_listen_good[i].opt, "twr", "resp", "0x1", "3"));
        WANT_GO_ON();
        CHECK(o.params.twr.listen_frame == DW1000_PROBE_TWR_FRAME_REPORT &&
              o.params.twr.listen.listen_us == twr_listen_good[i].listen_us &&
              o.params.twr.listen.idle_us == twr_listen_good[i].idle_us);
    }
    for (size_t i = 0; i < sizeof(over) / sizeof(over[0]); i++) {
        parse(ARGV((char *)over[i], "twr", "resp", "0x1", "3"));
        WANT_USAGE("probe: twr resp: --listen=report: LISTEN and IDLE "
                   "together are at most 1900us (the report delay less "
                   "100us)");
    }
    parse(ARGV("--listen=report:1901us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --listen=report:1901us: FRAME:LISTEN"
               "[,IDLE], the listen 1us to 1900us, the idle 0us to 1900us");
    parse(ARGV("--listen=report:0us,500us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --listen=report:0us,500us: FRAME:LISTEN");
    parse(ARGV("--listen=400us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --listen=400us: FRAME:LISTEN[,IDLE], "
               "FRAME one of poll response final report");
    parse(ARGV("--listen=ack:400us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --listen=ack:400us: FRAME:LISTEN[,IDLE], "
               "FRAME one of poll response final report");
    parse(ARGV("--listen=REPORT:400us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --listen=REPORT:400us: FRAME:LISTEN");

    /* The frames that take none, and why; the frames of the other end. */
    parse(ARGV("--listen=response:400us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --listen=response: RESPONSE answers the "
               "frame the receiver just took, after the reply time the "
               "exchange measures: a listen before it would change it");
    parse(ARGV("--listen=final:400us", "twr", "init", "0x1", "0x2", "3"));
    WANT_USAGE("probe: twr init: --listen=final: FINAL answers the frame "
               "the receiver just took");
    parse(ARGV("--listen=poll:400us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: --listen=poll: this end sends no POLL; it "
               "takes report");
    parse(ARGV("--listen=report:400us", "twr", "init", "0x1", "0x2", "3"));
    WANT_USAGE("probe: twr init: --listen=report: this end sends no REPORT; "
               "it takes poll");

    /* POLL: inside the gap, less 100us. */
    parse(ARGV("--listen=poll:400us,100us", "twr", "init", "0x1", "0x2", "3"));
    WANT_GO_ON();
    CHECK(o.params.twr.listen_frame == DW1000_PROBE_TWR_FRAME_POLL &&
          o.params.twr.listen.listen_us == 400 &&
          o.params.twr.listen.idle_us == 100);
    parse(ARGV("--gap=5ms", "--listen=poll:4ms,900us", "twr", "init", "0x1",
               "0x2", "3"));
    WANT_GO_ON();
    parse(ARGV("--gap=5ms", "--listen=poll:4ms,901us", "twr", "init", "0x1",
               "0x2", "3"));
    WANT_USAGE("probe: twr init: --listen=poll: LISTEN and IDLE together "
               "are at most 4900us (the gap less 100us)");
    parse(ARGV("--listen=poll:20ms", "twr", "init", "0x1", "0x2", "3"));
    WANT_USAGE("probe: twr init: --listen=poll: LISTEN and IDLE together "
               "are at most 19900us (the gap less 100us)");

    parse(ARGV("--listen=report:400us", "tx", "3"));
    WANT_USAGE("probe: tx: --listen does not apply (only to twr init, twr "
               "resp, seq send)");
    parse(ARGV("--pre-rx=400us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: unknown option --pre-rx=400us");
    parse(ARGV("--pre-rx-gap=400us", "twr", "resp", "0x1", "3"));
    WANT_USAGE("probe: twr resp: unknown option --pre-rx-gap=400us");
    return NULL;
}

static const char *
case_options_tx(void)
{
    parse(ARGV("--gap=15ms", "--jitter=100us", "tx", "1"));
    WANT_GO_ON();
    CHECK(o.params.gap_us == 15000 && o.params.jitter_us == 100);
    parse(ARGV("--gap=0us", "tx", "1"));
    WANT_GO_ON();
    CHECK(o.params.gap_us == 0);

    /* The delayed sends are dsend's: tx refuses their options. */
    parse(ARGV("--lead=5ms", "tx", "1"));
    WANT_USAGE("probe: tx: --lead does not apply (only to dsend)");
    parse(ARGV("--io", "tx", "1"));
    WANT_USAGE("probe: tx: --io does not apply (only to dsend)");
    parse(ARGV("--cpu=1us/10us", "tx", "1"));
    WANT_USAGE("probe: tx: --cpu does not apply (only to dsend)");
    return NULL;
}

/* dsend: its count, --lead and --gap required, --io and --cpu its loads;
 * no --jitter. */
static const char *
case_options_dsend(void)
{
    parse(ARGV("--lead=5ms", "--gap=7ms", "--io", "--cpu=100us/1ms",
               "dsend", "1"));
    WANT_GO_ON();
    CHECK(o.params.role == DW1000_PROBE_ROLE_DSEND && o.params.count == 1);
    CHECK(o.params.gap_us == 7000);
    CHECK(o.params.dsend.lead_us == 5000 &&
          o.params.dsend.io == DW1000_PROBE_IO_KEEP);
    CHECK(o.params.dsend.cpu_busy_us == 100 &&
          o.params.dsend.cpu_period_us == 1000);
    parse(ARGV("dsend", "1", "--lead=40ms", "--gap=0us", "--io=keep"));
    WANT_GO_ON();
    CHECK(o.params.dsend.lead_us == 40000 && o.params.gap_us == 0);
    parse(ARGV("--lead=1us", "--gap=1ms", "--io=rearm", "dsend", "1"));
    WANT_GO_ON();
    CHECK(o.params.dsend.io == DW1000_PROBE_IO_REARM);

    parse(ARGV("--gap=1ms", "dsend", "1"));
    WANT_USAGE("probe: dsend: needs --lead: it has no default");
    parse(ARGV("--lead=1ms", "dsend", "1"));
    WANT_USAGE("probe: dsend: needs --gap: it has no default");
    parse(ARGV("--lead=1ms", "--gap=1ms", "dsend"));
    WANT_USAGE("probe: dsend: needs <count>");
    parse(ARGV("--jitter=10us", "--lead=100us", "--gap=1ms", "dsend", "1"));
    WANT_USAGE("probe: dsend: --jitter does not apply (only to tx)");
    parse(ARGV("--lead=1ms", "--gap=1ms", "--cpu=1ms/1ms", "dsend", "1"));
    WANT_USAGE("probe: dsend: --cpu: BUSY must be below PERIOD");
    parse(ARGV("--lead=1ms", "--gap=1ms", "--cpu=100", "dsend", "1"));
    WANT_USAGE("probe: dsend: --cpu=100: two durations joined by '/'");
    parse(ARGV("--lead=1ms", "--gap=1ms", "--cpu=1us/1001ms", "dsend", "1"));
    WANT_USAGE("probe: dsend: --cpu=1us/1001ms: two durations joined by "
               "'/', each 1us to 1s");
    parse(ARGV("--lead=40001us", "--gap=1ms", "dsend", "1"));
    WANT_USAGE("probe: dsend: --lead=40001us: out of range, 1us to 40ms");
    parse(ARGV("--io=bogus", "--lead=1ms", "--gap=1ms", "dsend", "1"));
    WANT_USAGE("probe: dsend: --io=bogus: one of none keep rearm");
    parse(ARGV("--gap=10", "--lead=1ms", "dsend", "1"));
    WANT_USAGE("probe: dsend: --gap=10: a duration takes its unit");
    return NULL;
}

static const char *
case_options_rx(void)
{
    static char *each[] = { "--settle-window=30s", "--settle-windows=4",
                            "--settle-threshold=0.2",
                            "--settle-give-up=900s" };

    parse(ARGV("--settle-window=10s", "--settle-windows=3",
               "--settle-threshold=0.5", "--settle-give-up=1000s", "rx"));
    WANT_GO_ON();
    CHECK(o.params.settle);
    CHECK(o.params.settle_params.window_s == 10 &&
          o.params.settle_params.windows == 3);
    CHECK(o.params.settle_params.threshold_cdeg == 50);
    CHECK(o.params.settle_params.give_up_s == 1000);
    /* Each --settle-* implies --settle. */
    for (size_t i = 0; i < sizeof(each) / sizeof(each[0]); i++) {
        parse(ARGV(each[i], "rx"));
        WANT_GO_ON();
        CHECK(o.params.settle);
    }
    parse(ARGV("--settle-windows=1", "rx"));
    WANT_USAGE("probe: rx: --settle-windows=1: a whole number, 2 to 16");
    parse(ARGV("--settle-windows=17", "rx"));
    WANT_USAGE("probe: rx: --settle-windows=17: a whole number, 2 to 16");
    parse(ARGV("--settle-give-up=1s", "rx"));
    WANT_USAGE("probe: rx: these settle values cannot settle");
    parse(ARGV("--settle-window=5s", "tx", "3"));
    WANT_USAGE("probe: tx: --settle-window does not apply (only "
               "to twr init, rx, temperature)");
    parse(ARGV("--settle-threshold=x", "rx"));
    WANT_USAGE("probe: rx: --settle-threshold=x: degrees, two decimals at "
               "most");
    return NULL;
}

static const char *
case_options_any(void)
{
    uint8_t power;

    parse(ARGV("--rt", "--power=12.5", "--node=bench1", "--no-dblbuff",
               "tx", "1"));
    WANT_GO_ON();
    CHECK(o.params.rt && !o.params.dblbuff);
    CHECK(dw1000_probe_parse_power("12.5", &power) &&
          o.params.power == power);
    CHECK(strcmp(o.node_name, "bench1") == 0);
    /* 63 characters fit whole. */
    parse(ARGV("--node=012345678901234567890123456789012345678901234567890123456789012",
               "tx", "1"));
    WANT_GO_ON();
    CHECK(strlen(o.node_name) == 63);
    parse(ARGV("--no-dblbuff", "--dblbuff", "--power=auto", "tx", "1"));
    WANT_GO_ON();
    CHECK(o.params.dblbuff && o.params.power == DW1000_TX_POWER_AUTO);
    /* The receiver's switches: the roles that listen take them. */
    parse(ARGV("--rxauto", "rx", "1s"));
    WANT_GO_ON();
    CHECK(o.params.rxauto);
    parse(ARGV("--rxauto", "--no-rxauto", "rx", "1s"));
    WANT_GO_ON();
    CHECK(!o.params.rxauto && !o.params.rearm_stamp);
    parse(ARGV("--rearm-stamp", "twr", "resp", "0x1", "3"));
    WANT_GO_ON();
    CHECK(o.params.rearm_stamp);
    parse(ARGV("--rxauto", "tx", "1"));
    WANT_USAGE("probe: tx: --rxauto does not apply (only to twr init, twr "
               "resp, rx, seq receive)");
    parse(ARGV("--rearm-stamp", "check"));
    WANT_USAGE("probe: check: --rearm-stamp does not apply");

    parse(ARGV("--power=31", "tx", "1"));
    WANT_USAGE("probe: tx: --power=31: dB, 0 to 30.5");
    parse(ARGV("--power=12.3", "tx", "1"));
    WANT_USAGE("probe: tx: --power=12.3: dB");
    parse(ARGV("--node=a b", "tx", "1"));
    WANT_USAGE("probe: --node=a b: one word, no whitespace");
    parse(ARGV("--node=a\tb", "tx", "1"));
    WANT_USAGE("probe: --node=a\tb: one word");
    /* 64 characters: one too many for the 64-byte name. */
    parse(ARGV("--node=0123456789012345678901234567890123456789012345678901234567890123",
               "tx", "1"));
    WANT_USAGE("probe: --node=0123456789012345678901234567890123456789012345678901234567890123: 1 to 63 characters");
    parse(ARGV("--node", "tx", "1"));
    WANT_USAGE("probe: --node needs a value");
    parse(ARGV("--rt", "--rt", "tx", "1"));
    WANT_USAGE("probe: --rt given twice");
    /* A `*` starts a line's trailer: refused in any word, a host
     * option's, a library option's, a positional or the verb. */
    parse(ARGV("--node=a*b", "tx", "1"));
    WANT_USAGE("probe: '--node=a*b': no word may hold a '*'");
    parse(ARGV("--run=r*", "tx", "1"));
    WANT_USAGE("probe: '--run=r*': no word may hold a '*'");
    parse(ARGV("--gap=1ms*", "tx", "1"));
    WANT_USAGE("probe: '--gap=1ms*': no word may hold a '*'");
    parse(ARGV("tx", "1*"));
    WANT_USAGE("probe: '1*': no word may hold a '*'");
    parse(ARGV("*"));
    WANT_USAGE("probe: '*': no word may hold a '*'");
    return NULL;
}

/* An option given twice is refused naming it, whichever the option: the
 * library's, the radio's, this host's, and --io in either form. Two
 * spellings of one field are two options, not a repeat. */
static const char *
case_options_twice(void)
{
    static char *const twice[][2] = {
        { "--gap=1ms",          "--gap=2ms"          },
        { "--io",               "--io=rearm"         },
        { "--io=keep",          "--io=keep"          },
        { "--power=10",         "--power=11"         },
        { "--node=a",           "--node=b"           },
        { "--run=a",            "--run=b"            },
        { "--channel=5",        "--channel=2"        },
        { "--code=3",           "--code=4"           },
        { "--antenna-delay=1",  "--antenna-delay=2"  },
        { "--dblbuff",          "--dblbuff"          },
        { "--lead=1ms",         "--lead=2ms"         },
    };
    char want[96];

    for (size_t i = 0; i < sizeof(twice) / sizeof(twice[0]); i++) {
        const char *eq   = strchr(twice[i][0], '=');
        int         nlen = eq != NULL ? (int)(eq - twice[i][0])
                                      : (int)strlen(twice[i][0]);
        const bool  host = starts(twice[i][0], "--node") ||
                           starts(twice[i][0], "--run");

        /* dsend: every option above is one of its own; a repeat is
         * refused before its two required options are looked for. */
        snprintf(want, sizeof(want), "probe: %s%.*s given twice: one value "
                 "decides\n", host ? "" : "dsend: ", nlen, twice[i][0]);
        parse(ARGV(twice[i][0], twice[i][1], "dsend", "1"));
        if (p.rc != EXIT_USAGE || strcmp(p.err, want) != 0)
            return REASON("%s twice: rc %d, stderr '%.*s'", twice[i][0],
                          p.rc, LINE(p.err));
    }

    /* Two names for one field, and a parse that starts clean. */
    parse(ARGV("--code=10", "--tx-code=11", "tx", "1"));
    WANT_GO_ON();
    parse(ARGV("--antenna-delay=1", "--tx-antenna-delay=2", "tx", "1"));
    WANT_GO_ON();
    parse(ARGV("--channel=5", "tx", "1"));
    WANT_GO_ON();
    parse(ARGV("--channel=2", "tx", "1"));
    WANT_GO_ON();
    return NULL;
}

/* A command on the air names its SFD; one that sends and hears
 * nothing does not have to. */
static const char *
case_sfd(void)
{
    static const struct {
        const char *name;
        char       *argv[8];
    } air[] = {
        { "twr init",       { "probe", "twr", "init", "0x1", "0x2", "3" } },
        { "twr resp",       { "probe", "twr", "resp", "0x1", "3" } },
        { "tx",             { "probe", "tx", "1" } },
        { "rx",             { "probe", "rx", "5s" } },
        { "seq send",       { "probe", "seq", "send", "3" } },
        { "seq receive",    { "probe", "seq", "receive", "60s" } },
        { "spitime calls",  { "probe", "spitime", "calls", "1" } },
        { "spitime events", { "probe", "spitime", "events", "10" } },
        { "rxclear",        { "probe", "rxclear" } },
        { "dsend",          { "probe", "--lead=1ms", "--gap=1ms", "dsend",
                              "1" } },
        { "check",          { "probe", "--air", "check" } },
    };
    static const struct {
        char *argv[4];
    } quiet[] = {
        { { "probe", "temperature" } },
        { { "probe", "check" } },
        { { "probe", "info" } },
        { { "probe", "config" } },
        { { "probe", "power" } },
    };
    char want[96];

    for (size_t i = 0; i < sizeof(air) / sizeof(air[0]); i++) {
        char *with[10];
        int   n = 0;

        parse_bare((char **)air[i].argv);
        snprintf(want, sizeof(want), "probe: %s: needs --sfd=decawave or "
                 "--sfd=standard: the SFD has no default", air[i].name);
        WANT_USAGE(want);

        with[n++] = air[i].argv[0];
        with[n++] = "--sfd=standard";
        for (int k = 1; air[i].argv[k] != NULL; k++)
            with[n++] = air[i].argv[k];
        with[n] = NULL;
        parse_bare(with);
        WANT_GO_ON();
        CHECK(!o.params.radio.sfd_decawave);
#if DW1000_WITH_PROPRIETARY_SFD
        with[1] = "--sfd=decawave";
        parse_bare(with);
        WANT_GO_ON();
        CHECK(o.params.radio.sfd_decawave);
#endif
    }
    for (size_t i = 0; i < sizeof(quiet) / sizeof(quiet[0]); i++) {
        parse_bare((char **)quiet[i].argv);
        WANT_GO_ON();
    }
    return NULL;
}

static const char *
case_radio(void)
{
    parse(ARGV("--channel=2", "--code=9", "--antenna-delay=16000",
               "--tx-antenna-delay=16001", "tx", "1"));
    WANT_GO_ON();
    CHECK(o.params.radio.channel == 2);
    CHECK(o.params.radio.tx_code == 9 && o.params.radio.rx_code == 9);
    CHECK(o.params.radio.tx_antenna_delay == 16001);
    CHECK(o.params.radio.rx_antenna_delay == 16000);

    parse(ARGV("--channel=6", "tx", "1"));
    WANT_USAGE("probe: tx: --channel=6: ");
    parse(ARGV("--sfd=nonsense", "tx", "1"));
    WANT_USAGE("probe: tx: --sfd=nonsense: ");
    /* Each value alone is fine; the combination is resolved after. */
    parse(ARGV("--prf=16", "--code=10", "tx", "1"));
    WANT_USAGE("probe: ");
    CHECK(strstr(p.err, "--prf") == NULL);
    return NULL;
}

static const char *
case_help_version(void)
{
    parse(ARGV("--help"));
    CHECK(p.rc == EXIT_OK);
    CHECK(starts(p.out, "usage: probe [options] <role> <arguments> "
                        "[options]\n"));
    CHECK(strstr(p.out, "\n  --node=NAME") != NULL &&
          strstr(p.out, "\n  --rt") != NULL &&
          strstr(p.out, "\n  --run=ID") != NULL);
    CHECK(p.err[0] == '\0');
    /* Whatever else is given. */
    parse(ARGV("tx", "--help"));
    CHECK(p.rc == EXIT_OK && starts(p.out, "usage: probe "));

    /* main() prints the version, since its bitters half is main()'s. */
    parse(ARGV("--version"));
    CHECK(p.rc == PROBE_PARSE_VERSION);
    CHECK(p.out[0] == '\0' && p.err[0] == '\0');
    return NULL;
}

static const char *
case_double_dash(void)
{
    parse(ARGV("--ss", "--", "twr", "resp", "0x1", "3"));
    WANT_GO_ON();
    CHECK(o.params.twr.ss && o.params.role == DW1000_PROBE_ROLE_TWR_RESP);

    /* After "--", an option is a word. */
    parse(ARGV("--", "--settle", "rx"));
    WANT_USAGE("probe: unknown role '--settle'");
    parse(ARGV("--", "seq", "send", "3", "--rxon"));
    WANT_USAGE("probe: seq send: one argument too many: '--rxon'");
    return NULL;
}

/* Options after the role's arguments, the order a board's shell takes:
 * read as if they led, checked as if they led. */
static const char *
case_options_after(void)
{
    const struct dw1000_probe_seq_params *r = &o.params.seq;

    parse(ARGV("seq", "send", "2", "--leads=8ms,1.5ms", "--gap=5ms",
               "--rxon", "--idleoff", "--sweep=100us,200us",
               "--onsweep=500us"));
    WANT_GO_ON();
    CHECK(o.params.role == DW1000_PROBE_ROLE_SEQ_SEND && r->cycles == 2 &&
          r->first_us == 8000 &&
          r->fired_us == 1500 && r->gap_us == 5000 && r->rxon && r->idleoff);
    CHECK(r->sweeps == 2 && r->sweep_us[1] == 200 && r->onsweeps == 1 &&
          r->onsweep_us[0] == 500);

    /* Split between the two places, the radio's and the host's among
     * them */
    parse(ARGV("--rxon", "seq", "send", "3", "--idleoff",
               "--node=B2", "--sfd=decawave"));
    WANT_GO_ON();
    CHECK(r->cycles == 3 && r->rxon && r->idleoff);
    CHECK(strcmp(o.node_name, "B2") == 0 && o.params.radio.sfd_decawave);

    /* Between the positionals too */
    parse(ARGV("twr", "init", "0x0b", "--ss", "0x0d", "5"));
    WANT_GO_ON();
    CHECK(o.params.twr.ss && o.params.twr.own_addr == 0x0b &&
          o.params.twr.peer_addr == 0x0d && o.params.twr.count == 5);

    parse(ARGV("--gap=5ms", "seq", "send", "2", "--gap=6ms"));
    WANT_USAGE("probe: seq send: --gap given twice: one value "
               "decides");
    return NULL;
}

static const char *
case_unknown(void)
{
    parse(ARGV("--bogus", "tx", "1"));
    WANT_USAGE("probe: tx: unknown option --bogus");
    parse(ARGV("dance", "1"));
    WANT_USAGE("probe: unknown role 'dance'");
    parse(ARGV("--rt"));
    WANT_USAGE("probe: no role given");
    parse(ARGV("--count=5", "tx", "1"));
    WANT_USAGE("probe: tx: unknown option --count=5");
    return NULL;
}


/*----------------------------------------------------------------------*/
/* The run, as the PARAMS line records it                               */
/*----------------------------------------------------------------------*/

static const char *
case_run_option(void)
{
    parse(ARGV("--run=R-12", "rx", "5s"));
    WANT_GO_ON();
    CHECK(strcmp(o.run_name, "R-12") == 0);
    /* Without --run: the UTC time to the second, a dash, the node. */
    parse(ARGV("--node=rpi-a", "rx", "5s"));
    WANT_GO_ON();
    CHECK(strlen(o.run_name) == 15 + 1 + 5 && o.run_name[8] == 'T' &&
          strspn(o.run_name, "0123456789") == 8 &&
          strspn(o.run_name + 9, "0123456789") == 6 &&
          strcmp(o.run_name + 15, "-rpi-a") == 0);
    parse(ARGV("--run=a b", "rx", "5s"));
    WANT_USAGE("probe: --run=a b: one word");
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
 * joined by newlines. NULL when parsed, the lines in @p line. */
static const char *
params_of(char **argv, char *line, size_t len)
{
    static char cmd[DW1000_PROBE_CMD_MAX];
    struct dw1000_probe_run run = { 0 };

    if (!probe_cmd_join(cmd, sizeof(cmd), ARGC(argv), argv))
        return "the command does not join";
    parse(argv);
    if (p.rc != PROBE_PARSE_GO_ON)
        return REASON("rc %d, stderr '%.*s'", p.rc, LINE(p.err));
    run.run    = o.run_name;
    run.cmd    = cmd;
    run.params = &o.params;

    const struct dw1000_probe_origin origin = {
        .node = o.node_name, .role = o.params.role, .run = o.run_name,
    };
    size_t n = dw1000_probe_params_format(line, len, &o.params, &run,
                                          &origin);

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
            found = at[n] == ' ' || at[n] == '\0' || at[n] == '\n';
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
            "--warmup=7", "--len=40", "--gap=30ms", "--settle-windows=3",
            "twr", "init", "0xc939", "0x1234", "9", NULL },
          { "count=9", "warmup=7", "ss=1", "cir=0", "len=40",
            "own_addr=0xc939", "peer_addr=0x1234", "gap_us=30000",
            "settle=1", "settle_window_s=30", "settle_windows=3",
            "settle_threshold_cdeg=20", "settle_give_up_s=900",
            "channel=2", "bitrate=850", "prf=16", "preamble=1024", "pac=32",
            "tx_code=3", "rx_code=3", "sfd=decawave", "tx_antd=16000",
            "rx_antd=16000", "tx_power_req_db=12.5", "dblbuff=0",
            "rxauto=1", "rearm_stamp=1", "rt=1", NULL },
          " node=N1 role=twr end=init run=" },
        { { "probe", "--node=N2", "--reply-wait=8ms",
            "--listen=report:500us,100us", "--len=60", "--tx-code=9",
            "--rx-code=11", "--tx-antenna-delay=16001",
            "--rx-antenna-delay=16002",
            "twr", "resp", "0xc939", "50", NULL },
          { "count=50", "ss=0", "len=60", "own_addr=0xc939",
            "reply=wait", "reply_us=8000", "listen=report", "listen_us=500",
            "listen_idle_us=100", "tx_code=9", "rx_code=11",
            "tx_antd=16001", "rx_antd=16002", "tx_power_req_db=auto",
            "dblbuff=1", "rt=0", NULL },
          " node=N2 role=twr end=resp run=" },
        { { "probe", "--node=N3", "--gap=25ms", "--jitter=700us", "tx", "40",
            NULL },
          { "count=40", "gap_us=25000", "jitter_us=700", "len=0",
            "interval_ms=1000", NULL },
          " node=N3 role=tx run=" },
        { { "probe", "--node=N3", "--len=127", "tx", "40", NULL },
          { "count=40", "len=127", NULL },
          " node=N3 role=tx run=" },
        { { "probe", "--node=N3", "--lead=3ms", "--io=rearm",
            "--cpu=100us/1ms", "--gap=4ms", "dsend", "40", NULL },
          { "count=40", "gap_us=4000", "lead_us=3000", "io=rearm",
            "cpu_busy_us=100", "cpu_period_us=1000", "interval_ms=1000",
            NULL },
          " node=N3 role=dsend run=" },
        { { "probe", "--node=N4", "--settle-window=10s",
            "--settle-windows=3", "--settle-threshold=0.5",
            "--settle-give-up=300s", "rx", NULL },
          { "seconds=0", "settle=1", "settle_window_s=10",
            "settle_windows=3", "settle_threshold_cdeg=50",
            "settle_give_up_s=300", NULL },
          " node=N4 role=rx run=" },
        { { "probe", "--node=N4", "rx", "17s", NULL },
          { "seconds=17", "settle=0", "interval_ms=1000",
            "settle_window_s=-", NULL },
          " node=N4 role=rx run=" },
        { { "probe", "--node=N5", "temperature", "42s", NULL },
          { "seconds=42", "settle=0", "interval_ms=1000",
            "settle_window_s=-", NULL },
          " node=N5 role=temperature run=" },
        { { "probe", "--node=N5", "--settle-window=10s", "temperature",
            NULL },
          { "seconds=0", "settle=1", "settle_window_s=10",
            "settle_windows=4", "settle_threshold_cdeg=20",
            "settle_give_up_s=900", NULL },
          " node=N5 role=temperature run=" },
        { { "probe", "--node=N6", "seq", "send", "4",
            "--leads=16ms,3ms", "--gap=12ms", "--rxon", "--idleoff",
            "--cancel", "--dsweep=5ms,6ms", "--sweep=0.5ms",
            "--onsweep=1ms,2ms,3ms", "--listen=400us,50us", "--len=127",
            NULL },
          { "cycles=4", "first_us=16000", "fired_us=3000",
            "gap_us=12000", "rxon=1", "idleoff=1", "cancel=1", "len=127",
            "listen_us=400", "listen_idle_us=50",
            "dsweep_us=5000,6000", "sweep_us=500",
            "onsweep_us=1000,2000,3000", NULL },
          " node=N6 role=seq end=send run=" },
        { { "probe", "--node=N6", "seq", "send", "4", NULL },
          { "cycles=4", "listen_us=-", "listen_idle_us=-", NULL },
          " node=N6 role=seq end=send run=" },
        { { "probe", "--node=N6", "seq", "receive", "30s", NULL },
          { "seconds=30", NULL },
          " node=N6 role=seq end=receive run=" },
        { { "probe", "--node=N7", "spitime", "calls", "77", NULL },
          { "side=calls", "count=77", "frame_wait_us=2000000",
            "event_wait_us=1000000", NULL },
          " node=N7 role=spitime run=" },
        { { "probe", "--node=N7", "--rearm-stamp", "spitime", "events", "5",
            NULL },
          { "side=events", "count=5", "rearm_stamp=1", NULL },
          " node=N7 role=spitime run=" },
        { { "probe", "--node=N8", "--air", "--force", "check", "500", NULL },
          { "reads=500", "air=1", "force=1", NULL },
          " node=N8 role=check run=" },
        { { "probe", "--node=N9", "--channel=2", "rxclear", NULL },
          { "channel=2", "dblbuff=1", "rxauto=0", NULL },
          " node=N9 role=rxclear run=" },
    };

    for (size_t i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
        char       *argv[32];
        char        cmd[DW1000_PROBE_CMD_MAX];
        char        want[DW1000_PROBE_CMD_MAX + 16];
        const char *why;
        size_t      n = 0;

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
    step("table: every row's shape",       case_table_shape());
    step("table: every default is the default", case_table_defaults());
    step("table: every option, every role: taken where its rows say, "
         "refused elsewhere", case_table_where());
    step("table: every range's ends",      case_table_ranges());
    step("table: every duration takes its unit", case_table_units());
    step("table: the usage names every role and row", case_table_usage());

    step("defaults",                       case_defaults());
    step("read-backs info, config, power", case_readbacks());
    step("twr init: own, peer, count",     case_twr_init());
    step("twr resp: own, count",           case_twr_resp());
    step("twr, seq, spitime: their second word", case_twr_end());
    step("twr: equal addresses, bad values, the gap", case_twr_refusals());
    step("tx: count",                      case_tx());
    step("rx: a duration, or --settle",    case_rx());
    step("seq send: --force's words",     case_force_words());
    step("temperature: a duration or none", case_temperature());
    step("seq: send cycles, receive a duration", case_seq());
    step("spitime calls, spitime events: count, 1 to 1000",
         case_spitime());
    step("check: reads positional, --air and --force its own",
         case_check());
    step("rxclear: no argument, no option of its own", case_rxclear());
    step("options: twr",                   case_options_twr());
    step("options: --reply-lead, --reply-wait", case_options_reply());
    step("options: twr --listen", case_options_listen());
    step("options: tx",                    case_options_tx());
    step("options: dsend",                 case_options_dsend());
    step("options: rx --settle-*",         case_options_rx());
    step("options: every role, the receiver's, this host's",
         case_options_any());
    step("options: a value given twice",   case_options_twice());
    step("radio options pass through",     case_radio());
    step("--sfd, required on the air",     case_sfd());
    step("--help, --version",              case_help_version());
    step("\"--\" ends the options",        case_double_dash());
    step("options after the arguments",    case_options_after());
    step("unknown option, unknown role",   case_unknown());
    step("--run, one word",                case_run_option());
    step("the command as typed",           case_cmd_join());
    step("the default run id",             case_run_default());
    step("a long command, cut into parts", case_cmd_parts());
    step("every role's PARAMS line holds what its command gave",
         case_params_line());

    return failures == 0 ? 0 : 1;
}
