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

#endif
