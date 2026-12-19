/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* The stand-in for Zephyr's <zephyr/sys/printk.h>: tests/probe/console.c
 * defines printk() as the logger it models. */

#ifndef DW1000_TESTS_ZEPHYR_SYS_PRINTK_H
#define DW1000_TESTS_ZEPHYR_SYS_PRINTK_H

void printk(const char *fmt, ...);

#endif
