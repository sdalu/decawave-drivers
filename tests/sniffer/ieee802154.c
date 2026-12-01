/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The reference dissector's MAC header parse
 * (sniffer/dissectors/ieee802154), called through its accept() and
 * describe() hooks on hand-built frames.
 *
 * Covers:
 *  - a frame of version 0 (802.15.4-2003) and one of version 1
 *    (802.15.4-2006) are described and accepted;
 *  - a frame of version 2 (802.15.4-2015), whose header layout this
 *    parse does not implement, is neither described nor accepted, and
 *    so is one of the reserved version 3.
 *
 * One line per case; a failing case says why on its own line. Run by
 * tests/tests-sniffer.sh.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ieee802154.h"

#include "../common/check.h"


/* A data frame with short destination and source addresses and no PAN id
 * compression: FCF, sequence number, two PAN ids and addresses, one
 * payload octet, and the two CRC octets. @p version goes in FCF bits
 * 12..13. */
static size_t
_frame(uint8_t *out, unsigned version)
{
    unsigned fcf = 0x1u | (2u << 10) | (version << 12) | (2u << 14);
    static const uint8_t rest[] = {
	0x07,			/* sequence number          */
	0xcd, 0xab, 0x02, 0x01,	/* dst PAN 0xabcd, dst 0x0102 */
	0xcd, 0xab, 0x04, 0x03,	/* src PAN 0xabcd, src 0x0304 */
	0x55,			/* payload                  */
	0x00, 0x00,		/* CRC                      */
    };

    out[0] = (uint8_t)(fcf & 0xffu);
    out[1] = (uint8_t)(fcf >> 8);
    memcpy(&out[2], rest, sizeof(rest));
    return 2 + sizeof(rest);
}

static const char *
_check(unsigned version, bool want)
{
    uint8_t             data[32];
    struct dissect_frame f;
    char                line[128];
    size_t              n;
    bool                acc;

    memset(&f, 0, sizeof(f));
    f.data = data;
    f.length = f.reported = _frame(data, version);

    n   = ieee802154_dissector.describe(&f, line, sizeof(line));
    acc = ieee802154_dissector.accept(&f);

    if ((n != 0) != want)
	return REASON("version %u: describe returned %zu (\"%s\"), wanted %s",
		      version, n, line, want ? "a line" : "0");
    if (acc != want)
	return REASON("version %u: accept returned %d, wanted %d",
		      version, acc, want);
    return NULL;
}

int
main(void)
{
    step("frame version 0 is described and accepted", _check(0, true));
    step("frame version 1 is described and accepted", _check(1, true));
    step("frame version 2 is neither described nor accepted",
	 _check(2, false));
    step("frame version 3 is neither described nor accepted",
	 _check(3, false));
    return failures != 0;
}
