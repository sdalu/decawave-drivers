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
 *    so is one of the reserved version 3;
 *  - a frame that failed its FCS and parses is neither described nor
 *    accepted;
 *  - open() takes only the exact form types=NAME[,NAME...]: a types=
 *    after another word, or a word after it, is refused.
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

static const char *
_bad_fcs(void)
{
    uint8_t             data[32];
    struct dissect_frame f;
    char                line[128];

    memset(&f, 0, sizeof(f));
    f.data = data;
    f.length = f.reported = _frame(data, 0);
    f.flags = DISSECT_F_BAD_FCS;

    if (ieee802154_dissector.describe(&f, line, sizeof(line)) != 0)
	return "a bad-FCS frame was described";
    if (ieee802154_dissector.accept(&f))
	return "a bad-FCS frame was accepted";

    f.flags = 0;
    if (!ieee802154_dissector.accept(&f))
	return "the same frame without the flag was refused";
    return NULL;
}

static const char *
_open_args(void)
{
    static const char *const bad[] = {
	"foo,types=data", "types=data,foo", "foo", "types=", "xtypes=data",
	"types=data ", "types=,data",
    };
    uint8_t             data[32];
    struct dissect_frame f;

    for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
	if (ieee802154_dissector.open(bad[i], NULL) == 0)
	    return REASON("args '%s' accepted", bad[i]);

    if (ieee802154_dissector.open("types=data,ack", NULL) != 0)
	return "types=data,ack refused";

    /* The frame is of type data; a refused open() left the mask alone. */
    memset(&f, 0, sizeof(f));
    f.data = data;
    f.length = f.reported = _frame(data, 0);
    if (!ieee802154_dissector.accept(&f))
	return "a data frame is refused after types=data,ack";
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
    step("a frame that failed its FCS is neither described nor accepted",
	 _bad_fcs());
    step("open() takes only types=NAME[,NAME...], the whole string",
	 _open_args());
    return failures != 0;
}
