/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A fixture for tests/sniffer/dissect.c: a shared object that exports
 * only the symbol name an earlier interface used, uwb_dissector_v1, and
 * not uwb_dissector. dissect_load() must refuse it as not a dissector.
 */

#include "dissect.h"

static const struct dissector plugin_v1sym = {
    .abi      = DISSECT_ABI,
    .name     = "plugin-v1sym",
    .describe = NULL,
};

DISSECT_EXPORT const struct dissector *uwb_dissector_v1(void);

DISSECT_EXPORT const struct dissector *
uwb_dissector_v1(void)
{
    return &plugin_v1sym;
}
