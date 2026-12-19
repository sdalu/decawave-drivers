/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The Zephyr port's console line (probe/port/zephyr/osal/src/emit.c) on
 * the host, built against the stand-in headers under tests/probe/zephyr
 * and this file's printk(), which models the logger printk goes through
 * under CONFIG_LOG_PRINTK:
 *
 *  - each printk() is one message, whose package is a header, the format
 *    pointer, and per "%s" argument a pointer, an index octet and the
 *    string copied up to its NUL;
 *  - a message whose package is over 2047 octets is dropped whole.
 *
 * Lines of 0, 1, 255, 256, 2047, 2048 and 5700 octets, and the lengths
 * around a piece's boundary, each come out whole with its newline and no
 * message dropped; a line under the piece size is one message, as it
 * always was.
 */

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include <dw1000/probe/osal.h>

#include "../common/check.h"

#define LOGGER_PACKAGE_MAX 2047
#define PACKAGE_HEADER     4    /* the package's descriptor */
#define PACKAGE_POINTER    4    /* the format, and each argument */

static char        written[8192];
static size_t      nwritten;
static size_t      messages;
static size_t      dropped;
static const char *refused;     /* a conversion the model does not know */

void printk(const char *fmt, ...);

void
printk(const char *fmt, ...)
{
    char    text[8192];
    size_t  ntext   = 0;
    size_t  package = PACKAGE_HEADER + PACKAGE_POINTER;
    va_list ap;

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
    if (package > LOGGER_PACKAGE_MAX) {
        dropped++;
        return;
    }
    if (nwritten + ntext >= sizeof(written)) {
        dropped++;
        return;
    }
    memcpy(written + nwritten, text, ntext);
    nwritten += ntext;
}

static const char *
case_line(char *line, size_t len)
{
    const char keep = line[len];

    nwritten = messages = dropped = 0;
    refused  = NULL;
    line[len] = '\0';
    dw1000_emit(line);
    line[len] = keep;

    if (refused != NULL)
        return REASON("printk() called with \"%s\", which the logger "
                      "model does not know", refused);
    if (dropped != 0)
        return REASON("%zu of %zu messages dropped by the logger",
                      dropped, messages);
    if (nwritten != len + 1 || memcmp(written, line, len) != 0 ||
        written[len] != '\n')
        return REASON("came out as %zu octets, not the line and its "
                      "newline", nwritten);
    if (len < 256 && messages != 1)
        return REASON("took %zu messages, not one", messages);
    return NULL;
}

int
main(void)
{
    static char         line[5700 + 1];
    static const size_t lens[] = {
        0, 1, 254, 255, 256, 257, 509, 510, 511, 2047, 2048, 5700,
    };
    char                what[64];

    for (size_t i = 0; i < sizeof(line) - 1; i++)
        line[i] = "CIR0123456789abcdefghijklmnopqrstuvwxyz+/="[i % 42];
    line[sizeof(line) - 1] = '\0';

    for (size_t i = 0; i < sizeof(lens) / sizeof(lens[0]); i++) {
        snprintf(what, sizeof(what), "a %zu-octet line, whole", lens[i]);
        step(what, case_line(line, lens[i]));
    }
    return failures != 0;
}
