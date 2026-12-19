/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file    console.c
 * @brief   The probe's console line for Zephyr: dw1000_console().
 *
 * printk() under CONFIG_LOG_PRINTK makes one log message per call, and
 * a message's package holds at most 2047 octets (an 11-bit length that
 * no Kconfig widens): a longer one is dropped whole. A CIR line is some
 * 5.4 KB. So a line of CONSOLE_PIECE octets or more is written in pieces
 * of CONSOLE_PIECE - 1 octets, each its own printk(), the trailer and
 * the newline with the last. A shorter line is one printk(), the line,
 * its trailer and its newline.
 *
 * Each piece is copied, NUL-terminated, to the stack: cbprintf packages
 * a string argument up to its NUL whatever the precision, so a "%.*s"
 * on the line itself would package the whole rest of it. The cost is
 * CONSOLE_PIECE octets of stack in dw1000_console()'s frame and no
 * static RAM.
 *
 * Pieces keep the line's order. Another thread or an interrupt that
 * prints between two pieces lands inside the line, which its trailer
 * then fails (dw1000_emit()).
 */

#if __has_include(<zephyr/version.h>)
#include <zephyr/version.h>
#else
#include <version.h>
#endif
#if (KERNEL_VERSION_NUMBER < 0x030100) || defined(CONFIG_LEGACY_INCLUDE_PATH)
#include <sys/printk.h>
#else
#include <zephyr/sys/printk.h>
#endif

#include <string.h>

#include <dw1000/probe/osal.h>

/* A piece's copy and its NUL. A piece's package (the copy, its NUL, the
 * trailer, the format and argument pointers, a header) stays far below
 * 2047 octets. */
#define CONSOLE_PIECE 256

void
dw1000_console(const char *line, const char *trailer)
{
    const size_t len = strlen(line);
    char         piece[CONSOLE_PIECE];

    if (len < CONSOLE_PIECE) {
        printk("%s%s\n", line, trailer);
        return;
    }
    for (size_t at = 0; at < len; ) {
        const size_t n = len - at < CONSOLE_PIECE - 1 ? len - at
                                                      : CONSOLE_PIECE - 1;

        memcpy(piece, line + at, n);
        piece[n] = '\0';
        at += n;
        if (at == len)
            printk("%s%s\n", piece, trailer);
        else
            printk("%s", piece);
    }
}
