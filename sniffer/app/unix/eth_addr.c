/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The one piece of eth.c that needs no Linux header, kept apart so that
 * the host tests can build it.
 */

#include <stddef.h>
#include <stdint.h>

#include "eth.h"

/* A hex digit's value, or -1: sscanf's %x would also take a sign, a
 * leading space and a one-digit field. */
static int
_hex(char c)
{
    if ((c >= '0') && (c <= '9'))
	return c - '0';
    if ((c >= 'a') && (c <= 'f'))
	return c - 'a' + 10;
    if ((c >= 'A') && (c <= 'F'))
	return c - 'A' + 10;
    return -1;
}

int
eth_parse_addr(const char *str, uint8_t *addr)
{
    _Static_assert(ETH_HWADDR_SIZE >= 6, "an address is six bytes");

    uint8_t val[6];

    if (str == NULL)
	return -1;

    /* Six fields of two hex digits, separated by ':': 17 characters. */
    for (int i = 0; i < 6; i++) {
	const char *f  = str + (3 * i);
	const int   hi = _hex(f[0]);
	const int   lo = (hi < 0) ? -1 : _hex(f[1]);

	if (lo < 0)
	    return -1;
	if ((i < 5) && (f[2] != ':'))
	    return -1;
	val[i] = (uint8_t)((hi << 4) | lo);
    }
    if (str[17] != '\0')
	return -1;

    for (int i = 0; i < 6; i++)
	addr[i] = val[i];

    return 0;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
