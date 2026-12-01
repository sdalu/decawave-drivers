/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * eth_parse_addr() (sniffer/app/unix/eth_addr.c): exactly six fields of
 * two hex digits separated by ':', in either case, and nothing else.
 * The forms sscanf's %02x let through (a sign, a leading space, a
 * one-digit field) and a short or long string are refused, and a
 * refusal leaves the output untouched.
 */

#include <stdint.h>
#include <string.h>

#include "eth.h"

#include "../common/check.h"

static const char *
case_accepts(void)
{
    static const uint8_t want[6] = { 0x00, 0x1a, 0x2b, 0x3c, 0x4d, 0x5e };
    uint8_t              a[6];

    if (eth_parse_addr("00:1A:2b:3C:4d:5E", a) != 0)
	return "00:1A:2b:3C:4d:5E refused";
    if (memcmp(a, want, 6) != 0)
	return "00:1A:2b:3C:4d:5E parsed to other bytes";
    return NULL;
}

static const char *
case_refuses(void)
{
    static const char *const bad[] = {
	"-1:2:3:4:5:6", " d: c:+4:a:3:e", "1:2:3:4:5:6",
	"00:11:22:33:44:5", "00:11:22:33:44:55:", "00:11:22:33:44:55 ",
	"00:11:22:33:44:5g", "00-11-22-33-44-55", "+0:11:22:33:44:55",
	"", NULL,
    };
    uint8_t a[6];

    memset(a, 0xaa, sizeof a);
    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
	if (eth_parse_addr(bad[i], a) == 0)
	    return REASON("'%s' accepted", bad[i] ? bad[i] : "(null)");
	for (size_t k = 0; k < 6; k++)
	    if (a[k] != 0xaa)
		return REASON("'%s' refused but wrote the output",
			      bad[i] ? bad[i] : "(null)");
    }
    return NULL;
}

int
main(void)
{
    step("six two-digit hex fields, either case", case_accepts());
    step("signs, spaces, short and long forms refused", case_refuses());

    return failures == 0 ? 0 : 1;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
