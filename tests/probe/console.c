/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The console line on a board: the library's dw1000_emit()
 * (probe/src/emit.c) over the Zephyr port's dw1000_console()
 * (probe/port/zephyr/osal/src/console.c), on the host, built against the
 * stand-in headers under tests/probe/zephyr and this file's printk(),
 * which models the logger printk goes through under CONFIG_LOG_PRINTK:
 *
 *  - each printk() is one message, whose package is a header, the format
 *    pointer, and per "%s" argument a pointer, an index octet and the
 *    string copied up to its NUL;
 *  - a message whose package is over 2047 octets is dropped whole.
 *
 * The port: lines of 0, 1, 255, 256, 2047, 2048 and 5700 octets, and the
 * lengths around a piece's boundary, each come out whole, its trailer
 * and its newline after it, no message dropped; a line under the piece
 * size is one message, as it always was.
 *
 * The trailer, `*N:CRC`: the CRC-32 against zlib's on known strings; a
 * run of lines of every size, CIR-long ones crossing the 255-octet
 * pieces, reassembled from the console and checked by the verifier
 * below, N from 1 at the reset and continuous; and the verifier, given
 * the same console with one octet changed, one line cut short and one
 * line dropped, finds each.
 */

#include <inttypes.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <dw1000/probe/osal.h>
#include <dw1000/probe/record.h>

#include "../common/check.h"
#include "../../probe/src/emit.h"

#define LOGGER_PACKAGE_MAX 2047
#define PACKAGE_HEADER     4    /* the package's descriptor */
#define PACKAGE_POINTER    4    /* the format, and each argument */

#define CONSOLE_MAX        65536

static char        written[CONSOLE_MAX];
static size_t      nwritten;
static size_t      messages;
static size_t      dropped;
static const char *refused;     /* a conversion the model does not know */

void printk(const char *fmt, ...);

void
printk(const char *fmt, ...)
{
    static char text[8192];
    size_t      ntext   = 0;
    size_t      package = PACKAGE_HEADER + PACKAGE_POINTER;
    va_list     ap;

    va_start(ap, fmt);
    for (const char *p = fmt; *p != '\0'; p++) {
        if (*p != '%') {
            if (ntext < sizeof(text))
                text[ntext++] = *p;
            continue;
        }
        if (p[1] != 's') {
            refused = fmt;
            va_end(ap);
            return;
        }
        p++;
        const char  *s = va_arg(ap, const char *);
        const size_t n = strlen(s);

        package += PACKAGE_POINTER + 1 + n + 1;
        for (size_t i = 0; i < n && ntext < sizeof(text); i++)
            text[ntext++] = s[i];
    }
    va_end(ap);

    messages++;
    if (package > LOGGER_PACKAGE_MAX || nwritten + ntext >= sizeof(written)) {
        dropped++;
        return;
    }
    memcpy(written + nwritten, text, ntext);
    nwritten += ntext;
}

static void
console_clear(void)
{
    nwritten = messages = dropped = 0;
    refused  = NULL;
}

/* The CIR-like text the lines are cut from: base64's alphabet. */
static char text_src[5700 + 1];

/*----------------------------------------------------------------------*/
/* The port                                                             */
/*----------------------------------------------------------------------*/

static const char *
case_port_line(size_t len)
{
    static const char trailer[] = "*7:0123abcd";
    const char        keep      = text_src[len];

    console_clear();
    text_src[len] = '\0';
    dw1000_console(text_src, trailer);
    text_src[len] = keep;

    if (refused != NULL)
        return REASON("printk() called with \"%s\", which the logger "
                      "model does not know", refused);
    if (dropped != 0)
        return REASON("%zu of %zu messages dropped by the logger",
                      dropped, messages);
    if (nwritten != len + sizeof(trailer) ||
        memcmp(written, text_src, len) != 0 ||
        memcmp(written + len, trailer, sizeof(trailer) - 1) != 0 ||
        written[nwritten - 1] != '\n')
        return REASON("came out as %zu octets, not the line, its trailer "
                      "and its newline", nwritten);
    if (len < 256 && messages != 1)
        return REASON("took %zu messages, not one", messages);
    return NULL;
}

/*----------------------------------------------------------------------*/
/* The verifier                                                         */
/*----------------------------------------------------------------------*/

/* The CRC-32 as zlib computes it, written apart from the library's. */
static uint32_t
crc32_ref(const char *s, size_t n)
{
    uint32_t crc = 0xFFFFFFFFu;

    for (size_t i = 0; i < n; i++) {
        crc ^= (uint8_t)s[i];
        for (int b = 0; b < 8; b++)
            crc = (crc & 1u) ? (crc >> 1) ^ 0xEDB88320u : crc >> 1;
    }
    return ~crc;
}

/* What the verifier found in a console's text. */
struct verdict {
    unsigned lines;     /* lines read                                 */
    unsigned bad_crc;   /* lines whose CRC does not match             */
    unsigned no_trailer;/* lines with no `*N:CRC`                     */
    unsigned gaps;      /* places where N does not follow the last N  */
};

/* Split @p text, @p n octets, into lines; split each on its last `*`;
 * check the CRC of what comes before it and that N follows the last
 * line's, from 1. */
static struct verdict
verify(const char *text, size_t n)
{
    struct verdict v = { 0 };
    uint32_t       last = 0;

    for (size_t at = 0; at < n; ) {
        const char  *nl  = memchr(text + at, '\n', n - at);
        const size_t end = nl != NULL ? (size_t)(nl - text) : n;
        const char  *star = NULL;

        for (size_t i = at; i < end; i++)
            if (text[i] == '*')
                star = text + i;
        v.lines++;

        unsigned long ln;
        unsigned long crc;
        char          tail[32];
        const size_t  tl = star != NULL ? (size_t)(text + end - star) : 0;
        int           used = 0;

        if (star == NULL || tl >= sizeof(tail)) {
            v.no_trailer++;
        } else {
            memcpy(tail, star, tl);
            tail[tl] = '\0';
            if (sscanf(tail, "*%lu:%8lx%n", &ln, &crc, &used) != 2 ||
                (size_t)used != tl || tl < 11 || tail[tl - 9] != ':') {
                v.no_trailer++;
            } else {
                if (crc32_ref(text + at, (size_t)(star - (text + at))) !=
                    (uint32_t)crc)
                    v.bad_crc++;
                if (ln != (unsigned long)last + 1)
                    v.gaps++;
                last = (uint32_t)ln;
            }
        }
        at = end + 1;
    }
    return v;
}

/*----------------------------------------------------------------------*/
/* The steps                                                            */
/*----------------------------------------------------------------------*/

static const char *
step_crc_known(void)
{
    static const char end[] =
        "END attempted=20 ok=20 node=D3 role=twr end=init run=D3-D4-1";
    char trailer[DW1000_PROBE_TRAILER_MAX];

    if (dw1000_probe_crc32("123456789", 9) != 0xCBF43926u)
        return REASON("CRC-32 of \"123456789\" is %08" PRIx32
                      ", zlib's cbf43926",
                      dw1000_probe_crc32("123456789", 9));
    if (dw1000_probe_crc32("", 0) != 0)
        return "CRC-32 of nothing is not 0, as zlib's";
    /* zlib.crc32() of the END line, computed apart. */
    if (dw1000_probe_crc32(end, sizeof(end) - 1) != 0x3BE2BB57u)
        return REASON("CRC-32 of the END line is %08" PRIx32
                      ", zlib's 3be2bb57",
                      dw1000_probe_crc32(end, sizeof(end) - 1));
    dw1000_probe_trailer_format(trailer, sizeof(trailer), 437, end);
    if (strcmp(trailer, "*437:3be2bb57") != 0)
        return REASON("trailer \"%s\", want \"*437:3be2bb57\"", trailer);
    dw1000_probe_trailer_format(trailer, sizeof(trailer), UINT32_MAX, end);
    if (strlen(trailer) != DW1000_PROBE_TRAILER_MAX - 1)
        return REASON("the widest trailer is %zu octets, not %d",
                      strlen(trailer), DW1000_PROBE_TRAILER_MAX - 1);
    return NULL;
}

/* The lengths of the run below: short lines, and long ones each side of
 * the 255-octet pieces, a CIR line's included. */
static const size_t run_lens[] = {
    40, 600, 1, 254, 255, 256, 510, 511, 2047, 2048, 5400, 5700, 0, 77,
};
#define RUN_LINES (sizeof(run_lens) / sizeof(run_lens[0]))

/* Every line through dw1000_emit(), the counter reset first. */
static void
emit_run(void)
{
    console_clear();
    _dw1000_probe_emit_reset();
    for (size_t i = 0; i < RUN_LINES; i++) {
        const char keep = text_src[run_lens[i]];

        text_src[run_lens[i]] = '\0';
        dw1000_emit(text_src);
        text_src[run_lens[i]] = keep;
    }
}

static const char *
step_run_verified(void)
{
    emit_run();
    if (dropped != 0 || refused != NULL)
        return REASON("%zu of %zu messages dropped", dropped, messages);

    const struct verdict v = verify(written, nwritten);

    if (v.lines != RUN_LINES || v.bad_crc || v.no_trailer || v.gaps)
        return REASON("%u lines (want %zu), %u bad CRC, %u without a "
                      "trailer, %u gaps", v.lines, RUN_LINES, v.bad_crc,
                      v.no_trailer, v.gaps);
    /* And each line's text is the one handed in, ahead of its `*`. */
    size_t at = 0;
    for (size_t i = 0; i < RUN_LINES; i++) {
        if (memcmp(written + at, text_src, run_lens[i]) != 0 ||
            written[at + run_lens[i]] != '*')
            return REASON("line %zu (%zu octets) not whole", i + 1,
                          run_lens[i]);
        const char *nl = memchr(written + at, '\n', nwritten - at);
        at = (size_t)(nl - written) + 1;
    }
    /* A second run numbers from 1 again. */
    emit_run();
    if (strncmp(written + run_lens[0], "*1:", 3) != 0)
        return "a run after a reset does not number from 1";
    return NULL;
}

/* The same console damaged three ways: the verifier finds each. */
static const char *
step_damage_found(void)
{
    static char copy[CONSOLE_MAX];
    struct verdict v;
    size_t n, line2, line3;

    emit_run();
    line2 = (size_t)((const char *)memchr(written, '\n', nwritten) -
                     written) + 1;
    line3 = (size_t)((const char *)memchr(written + line2, '\n',
                                          nwritten - line2) - written) + 1;

    /* One octet changed, inside the first line's text. */
    memcpy(copy, written, nwritten);
    copy[3] ^= 0x01;
    v = verify(copy, nwritten);
    if (v.bad_crc != 1)
        return REASON("a changed octet: %u bad CRCs, want 1", v.bad_crc);

    /* The second line cut short: its last 30 octets lost, its trailer
     * with them, the newline kept. */
    memcpy(copy, written, line3 - 31);
    memcpy(copy + line3 - 31, written + line3 - 1, nwritten - (line3 - 1));
    n = nwritten - 30;
    v = verify(copy, n);
    if (v.bad_crc + v.no_trailer == 0)
        return "a cut line went unnoticed";

    /* The second line dropped whole. */
    memcpy(copy, written, line2);
    memcpy(copy + line2, written + line3, nwritten - line3);
    n = line2 + nwritten - line3;
    v = verify(copy, n);
    if (v.gaps != 1 || v.bad_crc != 0)
        return REASON("a dropped line: %u gaps, %u bad CRCs, want 1 and 0",
                      v.gaps, v.bad_crc);
    return NULL;
}

int
main(void)
{
    static const size_t lens[] = {
        0, 1, 254, 255, 256, 257, 509, 510, 511, 2047, 2048, 5700,
    };
    char what[64];

    for (size_t i = 0; i < sizeof(text_src) - 1; i++)
        text_src[i] = "CIR0123456789abcdefghijklmnopqrstuvwxyz+/="[i % 42];
    text_src[sizeof(text_src) - 1] = '\0';

    for (size_t i = 0; i < sizeof(lens) / sizeof(lens[0]); i++) {
        snprintf(what, sizeof(what), "a %zu-octet line, whole", lens[i]);
        step(what, case_port_line(lens[i]));
    }
    step("the CRC-32 is zlib's, the trailer its format",
         step_crc_known());
    step("a run's lines, reassembled, verified: N from 1, every CRC",
         step_run_verified());
    step("a changed octet, a cut line and a dropped line are found",
         step_damage_found());
    return failures != 0;
}
