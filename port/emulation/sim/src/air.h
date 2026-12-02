/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The air medium: the test is the medium. ctx is a struct emu_air
 * (medium_air.c); inbound frames and completions come from the test.
 */

#ifndef DW1000_EMULATION_AIR_H
#define DW1000_EMULATION_AIR_H

#include "medium.h"

extern const struct emu_medium emu_medium_air;

struct dw1000_emulation_air;
struct emu_air;

/* The medium context for the test's ops @p air (their argument @p ctx),
 * for a node on emu_medium_air: its detach frees it. Fatal if an op is
 * missing or out of memory.
 */
struct emu_air *e_air_new(const struct dw1000_emulation_air *air, void *ctx);

#endif
