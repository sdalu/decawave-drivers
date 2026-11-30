/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A fixture for tests/sniffer/dissect.c: a shared object that exports
 * the right entry point and returns a dissector built against an older
 * interface (abi 1). dissect_load() must refuse it, naming both numbers.
 */

#include "dissect.h"

static size_t
_describe(const struct dissect_frame *frame, char *out, size_t outsz)
{
    (void)frame;
    (void)out;
    (void)outsz;
    return 0;
}

static const struct dissector plugin_abi1 = {
    .abi      = 1,
    .name     = "plugin-abi1",
    .version  = "fixture",
    .describe = _describe,
};

DISSECT_EXPORT const struct dissector *uwb_dissector(void);

DISSECT_EXPORT const struct dissector *
uwb_dissector(void)
{
    return &plugin_abi1;
}
