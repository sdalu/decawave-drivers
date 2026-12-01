/*
 * Copyright (c) 2019
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_SNIFFER_CMDLINE_H
#define DW1000_SNIFFER_CMDLINE_H

#include "config.h"

int cmdline_parse(struct config *config, int argc, const char* argv[]);

#endif
