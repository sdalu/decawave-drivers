/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * How every C test under tests/ reports: one line per step, "ok: what"
 * or "FAIL: what (reason)", and a count of the failures for main() to
 * return. A step that fails says on that same line which of its
 * assertions went, so the output stays one line per step without
 * becoming useless when something breaks.
 *
 * A step formats the reason it failed for with REASON(), into one buffer:
 * one step runs at a time, and the reason is printed before the next one
 * starts. CHECK_REASON_MAX, defined before this is included, sizes it.
 *
 * Included by each test's own translation unit, which is all one test
 * is: everything here is static.
 */

#ifndef DW1000_TESTS_COMMON_CHECK_H
#define DW1000_TESTS_COMMON_CHECK_H

#include <stdio.h>

#ifndef CHECK_REASON_MAX
#define CHECK_REASON_MAX 256
#endif

static int  failures;
static char reason[CHECK_REASON_MAX];

#define REASON(...) (snprintf(reason, sizeof(reason), __VA_ARGS__), reason)

static void
step(const char *what, const char *why)
{
    if (why == NULL) {
	printf("ok: %s\n", what);
    } else {
	printf("FAIL: %s (%s)\n", what, why);
	failures++;
    }
}

#endif
