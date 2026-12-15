/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * What the reproducibility steps of the role tests share: that a run's
 * log alone says what ran. Each step describes a run
 * (dw1000_probe_run_set()) whose values differ from the defaults, runs
 * the role, and hands repro_check() the three lines it wrote besides its
 * measurements:
 *
 *  - SETUP, the build identity: the driver's version and the run's
 *    application, firmware, host, scheduling and governor;
 *  - PARAMS, every value given, each `key=value` the step names, then
 *    the command as typed on `PARAMS cmd_part=I/N` lines, each part
 *    between single quotes, its quote escaped, the parts joined giving
 *    the command back;
 *  - END, exactly one, the last line;
 *
 * each line ending with the origin and the run's id, never `run=-`.
 *
 * Included after ../common/check.h, whose REASON() it uses.
 */

#ifndef DW1000_TESTS_PROBE_REPRO_H
#define DW1000_TESTS_PROBE_REPRO_H

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include <dw1000/dw1000_version.h>
#include <dw1000/probe/run.h>

/* The run every reproducibility step describes: its id, a command
 * holding a single quote, and an identity in every field. */
#define REPRO_RUN_ID   "R7"
#define REPRO_CMD      "probe --run=R7 it's"

/* The PARAMS lines of a run, joined by newlines. */
#define REPRO_PARAMS_MAX (8 * DW1000_PROBE_RECORD_MAX)

static void
repro_params_append(char *buf, size_t len, const char *line)
{
    size_t n = strlen(buf);

    if (n > 0 && n + 1 < len)
        buf[n++] = '\n';
    snprintf(buf + n, len - n, "%s", line);
}

static struct dw1000_probe_params repro_params;
static const struct dw1000_probe_run repro_run = {
    .run    = REPRO_RUN_ID,
    .cmd    = REPRO_CMD,
    .id     = { .app = "repro-app", .bitters = "1.3.7",
                .firmware = "fw-1234", .host = "Host-1.0",
                .sched = "fifo/49", .governor = "performance" },
    .params = &repro_params,
};

/* The params a step starts from: the library's for @p role, a power and
 * `rt` that are not the defaults; the run set with them. */
static struct dw1000_probe_params *
repro_begin(dw1000_probe_role_t role, uint16_t antd)
{
    dw1000_probe_params_default(&repro_params, role, antd, antd);
    repro_params.power = DW1000_TX_POWER_05DB(15);
    repro_params.rt    = true;
    dw1000_probe_run_set(&repro_run);
    return &repro_params;
}

/* Whether ` key=value` stands whole in @p line: followed by a space or
 * the line's end. */
static bool
repro_has(const char *line, const char *kv)
{
    char        pat[160];
    const char *at;
    size_t      n;

    n = (size_t)snprintf(pat, sizeof(pat), " %s", kv);
    for (at = strstr(line, pat); at != NULL; at = strstr(at + 1, pat))
        if (at[n] == ' ' || at[n] == '\0')
            return true;
    return false;
}

/* Whether @p line ends with its origin: @p node, @p role_end (`twr
 * end=init`, `rx`, ...) and the run's id. */
static bool
repro_origin_last(const char *line, const char *node, const char *role_end)
{
    char   want[160];
    size_t n = (size_t)snprintf(want, sizeof(want),
                                " node=%s role=%s run=" REPRO_RUN_ID,
                                node, role_end);
    size_t l = strlen(line);

    return l >= n && strcmp(line + l - n, want) == 0;
}

/* The command the `PARAMS cmd_part=` lines of @p params (joined by
 * newlines) carry, each part unquoted and the parts joined in order,
 * into @p out; false when a part is missing or out of order. */
static bool
repro_cmd_of(const char *params, char *out, size_t len)
{
    unsigned    want = 1, parts = 0;
    size_t      n    = 0;
    const char *l;

    out[0] = '\0';
    for (l = params; l != NULL && *l != '\0';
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

/* The three lines of a run: NULL when SETUP carries the identity,
 * PARAMS every one of @p want (NULL-terminated) and the command, one
 * END was written, and every line ends with the origin. Forgets the
 * run. */
static const char *
repro_check(const char *setup, const char *params, const char *end,
            unsigned ends, const char *node, const char *role_end,
            const char *const *want)
{
    dw1000_probe_run_set(NULL);

    if (strncmp(setup, "SETUP ", 6) != 0)
        return REASON("no SETUP: '%.200s'", setup);
    if (strstr(setup, " driver=" DW1000_VERSION_FULL " app=repro-app"
                      " bitters=1.3.7 firmware=fw-1234 host=Host-1.0 sched=fifo/49"
                      " governor=performance node=") == NULL)
        return REASON("SETUP without the build identity: %.200s", setup);
    if (!repro_origin_last(setup, node, role_end))
        return REASON("SETUP's origin: %.200s", setup);

    if (strncmp(params, "PARAMS ", 7) != 0)
        return REASON("no PARAMS line: '%.200s'", params);
    for (; *want != NULL; want++)
        if (!repro_has(params, *want))
            return REASON("PARAMS without %s: %.150s", *want, params);
    {
        char        cmd[DW1000_PROBE_CMD_MAX];
        char        one[REPRO_PARAMS_MAX];
        const char *l = params;

        if (!repro_cmd_of(params, cmd, sizeof(cmd)) ||
            strcmp(cmd, REPRO_CMD) != 0)
            return REASON("PARAMS's command '%s': %.200s", cmd, params);
        /* Every PARAMS line ends with the origin. */
        while (l != NULL && *l != '\0') {
            const char *nl = strchr(l, '\n');
            size_t      k  = nl != NULL ? (size_t)(nl - l) : strlen(l);

            snprintf(one, sizeof(one), "%.*s", (int)k, l);
            if (!repro_origin_last(one, node, role_end))
                return REASON("a PARAMS line's origin: %.200s", one);
            l = nl != NULL ? nl + 1 : NULL;
        }
    }

    if (ends != 1 || strncmp(end, "END ", 4) != 0)
        return REASON("%u END lines, wanted one: '%.200s'", ends, end);
    if (!repro_origin_last(end, node, role_end))
        return REASON("END's origin: %.200s", end);
    return NULL;
}

#endif
