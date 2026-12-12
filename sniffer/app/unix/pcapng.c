/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A pcapng writer for captured UWB frames: exactly the three block types
 * the pcapng spec describes (Section Header, Interface Description,
 * Enhanced Packet), in native byte order, and no other pcapng feature.
 * Wireshark and tcpdump both read this with no plugin, which classic
 * pcap cannot be made to do for a per-packet comment: that is the whole
 * reason this format was picked over the one the rest of the program
 * already knows (see sniffer/README.md; today the only output path
 * wraps a frame in an ethernet frame that no dissector understands).
 *
 * This file touches nothing Linux-specific and nothing chip-specific
 * beyond capture.h, whose struct capture_frame is the writer's one
 * input: no bitters, no <dw1000/dw1000.h> call, nothing that only
 * builds on the Raspberry Pi. That is deliberate, and it is what lets
 * tests/sniffer/pcapng.c link and run on a host that cannot build the
 * rest of the application at all: the block layout is provable with no
 * chip present, the same way tests/probe/format.c proves the probe's
 * line format with no radio.
 *
 * Byte order: the pcapng spec is explicit that every multi-byte field is
 * written in the host's own order and never swapped, because the
 * Section Header Block's byte_order_magic is what tells a reader which
 * order was used. Every block also repeats its own total length once
 * before its body and once after; writing the same computed value twice
 * is all that takes, since nothing here needs to seek back and patch it
 * in: every length is known before the first byte of its block goes out.
 */

#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <sys/stat.h>

#include "capture.h"
#include "pcapng.h"
#include "wire.h"

/* One open file at a time, exactly as eth.c keeps its socket in a
 * static struct: nothing here is reentrant, and nothing in this
 * program needs it to be. NULL means "not open". */
static FILE *pcapng_file;

/* Whether every block is flushed as soon as it is written: true for
 * stdout and for a pipe, where a live reader (wireshark -k -i -) would
 * otherwise see nothing until stdio's buffer filled or the run ended. */
static bool pcapng_live;

/* Round n up to the next multiple of 4: pcapng pads every option value
 * and every packet's data to that boundary, so both writers below share
 * this rather than each spelling out the same mask. */
static size_t
round4(size_t n)
{
    return (n + 3u) & ~(size_t)3u;
}

/* The one place a short fwrite() is turned into a negative errno.
 * Nothing here retries: stdio's own buffering means a short fwrite()
 * only happens once the underlying write(2) has already failed, so
 * there is nothing left worth retrying. */
static int
wr_raw(const void *data, size_t len)
{
    if (len == 0)
	return 0;

    errno = 0;
    if (fwrite(data, 1, len, pcapng_file) != len)
	return errno ? -errno : -EIO;
    return 0;
}

static int
wr_u16(uint16_t v)
{
    return wr_raw(&v, sizeof(v));
}

static int
wr_u32(uint32_t v)
{
    return wr_raw(&v, sizeof(v));
}

static int
wr_u64(uint64_t v)
{
    return wr_raw(&v, sizeof(v));
}

/* 0..3 zero bytes: never more than an option's value or a packet's data
 * here need to round up by. */
static int
wr_pad(size_t len)
{
    static const uint8_t zero[4];

    return wr_raw(zero, len);
}

/* One option: its code, the value's true length (padding excluded, as
 * the pcapng spec requires), the value, and the padding that brings the
 * next field back onto a multiple of 4. opt_endofopt carries neither a
 * value nor padding, so it is written directly by the callers below
 * instead of through this. */
static int
wr_option(uint16_t code, const void *value, size_t len)
{
    int rc;

    rc = wr_u16(code);
    if (rc < 0)
	return rc;
    rc = wr_u16((uint16_t)len);
    if (rc < 0)
	return rc;
    rc = wr_raw(value, len);
    if (rc < 0)
	return rc;
    return wr_pad(round4(len) - len);
}

static int
wr_endofopt(void)
{
    int rc;

    rc = wr_u16(0);
    if (rc < 0)
	return rc;
    return wr_u16(0);
}

#define PCAPNG_BLOCKTYPE_SHB	0x0A0D0D0Au
#define PCAPNG_BYTEORDER_MAGIC	0x1A2B3C4Du
#define PCAPNG_BLOCKTYPE_IDB	0x00000001u
#define PCAPNG_BLOCKTYPE_EPB	0x00000006u

#define PCAPNG_OPT_SHB_USERAPPL	4u
#define PCAPNG_OPT_IF_TSRESOL	9u
#define PCAPNG_OPT_COMMENT	1u
#define PCAPNG_OPT_EPB_FLAGS	2u

/* The EPB flags word of a frame that failed its CRC: bit 24, "CRC
 * error" among the link-layer-dependent errors of the Enhanced Packet
 * Block flags word (draft-ietf-opsawg-pcapng-06, section 4.3.1), bits
 * numbered from 0 as the least significant, the word in the byte order
 * of its Section Header Block, which here is the host's. */
#define PCAPNG_EPB_FLAGS_CRC_ERROR	(UINT32_C(1) << 24)

/* LINKTYPE_IEEE802_15_4_WITH_FCS, not the _NOFCS one (230): capture.h's
 * note on the CRC says a captured frame is forwarded whole, CRC
 * included, so the with-FCS link type is the one that matches what is
 * actually on the wire here. */
#define PCAPNG_LINKTYPE_IEEE802_15_4_WITH_FCS	195u

static int
write_shb(void)
{
    char   userappl[64];
    int    n;
    size_t vlen, opt_total, total;
    int    rc;

    /* "uwb-sniffer <version>": VERSION is the same build-time macro
     * cmdline.c reports for -V, so a capture and the program that wrote
     * it always agree on what made it. */
    n = snprintf(userappl, sizeof(userappl), "uwb-sniffer %s", VERSION);
    if (n < 0)
	return -EIO;
    vlen = strlen(userappl);	/* what snprintf() actually left behind,
				   even if the call above truncated it */

    opt_total = 4u + round4(vlen);
    total     = 28u + opt_total + 4u;	/* fixed part, one option, opt_endofopt */

    rc = wr_u32(PCAPNG_BLOCKTYPE_SHB);
    if (rc < 0)
	return rc;
    rc = wr_u32((uint32_t)total);
    if (rc < 0)
	return rc;
    rc = wr_u32(PCAPNG_BYTEORDER_MAGIC);
    if (rc < 0)
	return rc;
    rc = wr_u16(1);	/* version_major */
    if (rc < 0)
	return rc;
    rc = wr_u16(0);	/* version_minor */
    if (rc < 0)
	return rc;
    rc = wr_u64(UINT64_C(0xFFFFFFFFFFFFFFFF));	/* section_length: unknown */
    if (rc < 0)
	return rc;

    rc = wr_option(PCAPNG_OPT_SHB_USERAPPL, userappl, vlen);
    if (rc < 0)
	return rc;
    rc = wr_endofopt();
    if (rc < 0)
	return rc;

    return wr_u32((uint32_t)total);
}

static int
write_idb(uint32_t snaplen)
{
    static const uint8_t tsresol = 9;	/* nanoseconds; see the pcapng spec */
    uint32_t opt_total, total;
    int      rc;

    opt_total = 4u + round4(1u);
    total     = 20u + opt_total + 4u;	/* fixed part, one option, opt_endofopt */

    rc = wr_u32(PCAPNG_BLOCKTYPE_IDB);
    if (rc < 0)
	return rc;
    rc = wr_u32(total);
    if (rc < 0)
	return rc;
    rc = wr_u16(PCAPNG_LINKTYPE_IEEE802_15_4_WITH_FCS);
    if (rc < 0)
	return rc;
    rc = wr_u16(0);	/* reserved */
    if (rc < 0)
	return rc;
    rc = wr_u32(snaplen);
    if (rc < 0)
	return rc;

    rc = wr_option(PCAPNG_OPT_IF_TSRESOL, &tsresol, 1u);
    if (rc < 0)
	return rc;
    rc = wr_endofopt();
    if (rc < 0)
	return rc;

    return wr_u32(total);
}

/* One human-readable line for the packet comment, filled in only when
 * CAPTURE_F_METADATA says frame->meta was read: rx_time and the two
 * powers are the chip's own account of the frame, drift_ppm and
 * carrier_ppm are the transmitter's clock offset against this receiver's
 * own (positive: the transmitter runs fast) from the time tracking and
 * from the carrier integrator, and fp/noise
 * are the driver's quality figures (dw1000_rxinfo_t::first_path,
 * std_noise, max_noise; see capture.h).
 *
 * Three fields carry a sentinel rather than every value it can hold. A
 * power of CAPTURE_POWER_NONE (an estimate off a zero preamble
 * accumulation count) prints "n/a" instead of a number, for signal and
 * for firstpath alike, since capture.h documents the very same sentinel
 * for both fields; a carrier_drift of CAPTURE_DRIFT_NONE prints
 * "carrier_ppm=n/a"; and a clock_interval of zero (RX_TTCKI not
 * available) prints "drift_ppm=n/a" rather than divide by it. The
 * time tracking's offset is negated on the way: RXTOFS is positive when
 * this receiver's clock runs fast (capture.h).
 *
 * Returns the length actually written, excluding the terminating NUL:
 * what wr_option() below needs, and never more than bufsz - 1, so a
 * wide value cannot make this module claim an option longer than what
 * it actually wrote.
 */
static size_t
format_meta_comment(char *buf, size_t bufsz, const struct capture_meta *meta)
{
    char signal[24];
    char firstpath[24];
    char drift[48];
    char carrier[32];

    if (meta->power_signal == CAPTURE_POWER_NONE)
	snprintf(signal, sizeof(signal), "n/a");
    else
	snprintf(signal, sizeof(signal), "%.3fdBm",
		 meta->power_signal / 1000.0);

    if (meta->power_firstpath == CAPTURE_POWER_NONE)
	snprintf(firstpath, sizeof(firstpath), "n/a");
    else
	snprintf(firstpath, sizeof(firstpath), "%.3fdBm",
		 meta->power_firstpath / 1000.0);

    if (meta->clock_interval == 0)
	snprintf(drift, sizeof(drift), "n/a");
    else
	snprintf(drift, sizeof(drift), "%.3f",
		 -1e6 * (double)meta->clock_offset
		      / (double)meta->clock_interval);

    if (meta->carrier_drift == CAPTURE_DRIFT_NONE)
	snprintf(carrier, sizeof(carrier), "n/a");
    else
	snprintf(carrier, sizeof(carrier), "%.3f", meta->carrier_drift / 1e6);

    snprintf(buf, bufsz,
	     "rx_time=%" PRIu64 " signal=%s firstpath=%s drift_ppm=%s"
	     " carrier_ppm=%s fp=%u noise=%u/%u",
	     meta->rx_time, signal, firstpath, drift, carrier,
	     (unsigned)meta->first_path,
	     (unsigned)meta->std_noise, (unsigned)meta->max_noise);

    return strlen(buf);
}

/* Large enough for format_meta_comment() at its widest (a 20-digit
 * rx_time, both powers and both drifts at their most negative, and the
 * widest fp/noise pair), with room to spare. */
#define PCAPNG_COMMENT_MAX 224

/* The UWBS header as the second comment: PCAPNG_UWBS_PREFIX, then the
 * bytes wire_encode() produced as lowercase hex. Sized from
 * WIRE_MAX_SIZE, the most wire_encode() writes. */
#define PCAPNG_UWBS_MAX \
    (sizeof(PCAPNG_UWBS_PREFIX) - 1u + 2u * (size_t)WIRE_MAX_SIZE)

/* Fill @p out with the second comment for @p frame. Returns its length,
 * or 0 when wire_encode() wrote nothing. */
static size_t
format_uwbs_comment(char *out, size_t outsz, const struct capture_frame *frame)
{
    static const char digits[] = "0123456789abcdef";
    uint8_t hdr[WIRE_MAX_SIZE];
    size_t  n, i, pos = sizeof(PCAPNG_UWBS_PREFIX) - 1u;

    n = wire_encode(hdr, sizeof(hdr), frame);
    if (n == 0 || n > sizeof(hdr) || pos + 2u * n > outsz)
	return 0;

    memcpy(out, PCAPNG_UWBS_PREFIX, pos);
    for (i = 0; i < n; i++) {
	out[pos++] = digits[hdr[i] >> 4];
	out[pos++] = digits[hdr[i] & 0xfu];
    }
    return pos;
}

/* The packet timestamp. The host clock is read at the start of the
 * receive callback, so it carries the scheduling jitter of that start;
 * the chip's own RX_STAMP does not, and is exact to about 15.65 ps. The
 * chip counter is only 40 bits (it wraps every 17.2 s) and knows no
 * calendar, so the timestamp is the host clock at an anchor frame plus
 * the chip's time since it: anchor_wall (ns) and anchor_rx (chip units).
 *
 * The anchor is renewed when it cannot be trusted any more:
 *  - the frame is more than TS_GAP_NS after the previous one by the host
 *    clock: the counter may have wrapped several times, and the closest
 *    unwrapping can no longer tell how many;
 *  - the time derived from the chip differs from the host clock by more
 *    than TS_DRIFT_NS: the two crystals (a few tens of ppm apart) have
 *    drifted that far, or the host clock was stepped;
 *  - the host clock is more than TS_SPAN_NS past the anchor: the
 *    conversion below would overflow 64 bits.
 * A frame without metadata has no chip time: it takes its host time and
 * the anchor is dropped, since the frames after it cannot be placed
 * against it. A renewal can step the time back; frame_timestamp()
 * below keeps the file's order. */
#define TS_GAP_NS	INT64_C(1000000000)
#define TS_DRIFT_NS	INT64_C(2000000)
#define TS_SPAN_NS	INT64_C(100000000000000)

/* The chip counter: 40 bits, in units of 1/(128 * 499.2 MHz). */
#define TS_RX_BITS	40u
#define TS_RX_MASK	((UINT64_C(1) << TS_RX_BITS) - 1u)
#define TS_RX_WRAP	((int64_t)1 << TS_RX_BITS)

/* A unit is 1e9 / 63897600000 ns = 625 / 39936 ns exactly (the quotient
 * of 1e9 and 63897600000, both divided by 1.6e6). Units are converted
 * with these two integers, never through a floating point value. */
#define TS_NS_NUM	INT64_C(625)
#define TS_NS_DEN	INT64_C(39936)

static bool    ts_anchored;
static int64_t ts_anchor_wall;	/* ns, CLOCK_REALTIME            */
static uint64_t ts_anchor_rx;	/* chip units, 40 bits           */
static int64_t ts_prev_wall;	/* ns, the previous frame's wall */
static bool    ts_have_last;	/* a timestamp has been returned  */
static uint64_t ts_last;	/* ns, the last one returned     */

/* Chip units to nanoseconds, rounded to nearest, sign kept. The product
 * units * 625 cannot overflow: |units| stays below 2^46 here (TS_SPAN_NS
 * is about 6.4e12 units, one wrap is 2^40), and 2^46 * 625 < 2^56. */
static int64_t
units_to_ns(int64_t units)
{
    if (units < 0)
	return -units_to_ns(-units);
    return (units * TS_NS_NUM + TS_NS_DEN / 2) / TS_NS_DEN;
}

/* Nanoseconds to chip units, rounded to nearest, sign kept. The product
 * ns * 39936 stays below 2^63 for |ns| up to TS_SPAN_NS (1e14 * 39936
 * is about 4.0e18; 2^63 is about 9.2e18). */
static int64_t
ns_to_units(int64_t ns)
{
    if (ns < 0)
	return -ns_to_units(-ns);
    return (ns * TS_NS_DEN + TS_NS_NUM / 2) / TS_NS_NUM;
}

/* floor(a / b) for b > 0 */
static int64_t
floor_div(int64_t a, int64_t b)
{
    int64_t q = a / b;

    return (a % b < 0) ? q - 1 : q;
}

/* The EPB timestamp of @p frame before the order is enforced. */
static uint64_t
frame_time(const struct capture_frame *frame)
{
    int64_t wall = (int64_t)frame->wall.tv_sec * INT64_C(1000000000)
		   + (int64_t)frame->wall.tv_nsec;
    int64_t prev = ts_prev_wall;
    int64_t derived;
    int64_t delta, raw, k;

    ts_prev_wall = wall;

    if (!(frame->flags & CAPTURE_F_METADATA)) {
	ts_anchored = false;
	return (uint64_t)wall;
    }

    if (ts_anchored) {
	delta = wall - ts_anchor_wall;
	if (wall - prev > TS_GAP_NS || delta > TS_SPAN_NS ||
	    delta < -TS_SPAN_NS)
	    ts_anchored = false;
    }

    if (ts_anchored) {
	/* The chip's time since the anchor, modulo the counter; the host
	 * clock says how many wraps lie in between: the one that lands
	 * closest to it. */
	raw = (int64_t)((frame->meta.rx_time - ts_anchor_rx) & TS_RX_MASK);
	k = floor_div(ns_to_units(delta) - raw + TS_RX_WRAP / 2,
		      TS_RX_WRAP);
	derived = ts_anchor_wall + units_to_ns(raw + k * TS_RX_WRAP);
	if (derived - wall > TS_DRIFT_NS || wall - derived > TS_DRIFT_NS)
	    ts_anchored = false;
    }

    if (!ts_anchored) {
	ts_anchored    = true;
	ts_anchor_wall = wall;
	ts_anchor_rx   = frame->meta.rx_time & TS_RX_MASK;
	return (uint64_t)wall;
    }
    return (uint64_t)derived;
}

/* The EPB timestamp of @p frame, in nanoseconds since the epoch. A
 * re-anchor to the host clock can step back (a chip crystal faster than
 * the host's runs ahead of it until the bound is hit), so a time not
 * after the previous one is held one nanosecond past it: the file never
 * shows a packet earlier than the one before it. The anchor stays as
 * frame_time() computed it. */
static uint64_t
frame_timestamp(const struct capture_frame *frame)
{
    uint64_t t = frame_time(frame);

    if (ts_have_last && (t <= ts_last))
	t = ts_last + 1;
    ts_last      = t;
    ts_have_last = true;
    return t;
}

static int
write_epb(
const struct capture_frame *frame, const char *note)
{
    uint64_t ns;
    uint32_t captured_len, original_len, total;
    size_t   padded_data;
    char     comment[PCAPNG_COMMENT_MAX];
    char     uwbs[PCAPNG_UWBS_MAX];
    size_t   uwbs_len;
    size_t   comment_len = 0;
    int      have_comment;
    int      rc;
    const bool bad_fcs = (frame->flags & CAPTURE_F_BAD_FCS) != 0;

    ns = frame_timestamp(frame);

    captured_len = (uint32_t)frame->length;
    original_len = (uint32_t)frame->reported;
    padded_data  = round4(frame->length);

    /* The radio's account of the frame, then a dissector's, in that order
     * and separated by a bar: the radio part is always the same shape and
     * always true, while the dissector part is whatever a plugin made of
     * the bytes, so putting the dependable half first keeps a comment
     * readable even when the other half is missing or wrong. Either half
     * on its own is a comment; neither means no readable comment, only the UWBS one. */
    comment[0]   = '\0';
    have_comment = 0;

    /* A frame that failed its CRC says so first, ahead of everything a
     * reader would otherwise take as a reading of a good frame. */
    if (bad_fcs) {
	comment_len  = (size_t)snprintf(comment, sizeof(comment), "fcs=bad");
	have_comment = 1;
    }

    if (frame->flags & CAPTURE_F_METADATA) {
	size_t room = sizeof(comment) - comment_len;

	if (comment_len > 0) {
	    comment[comment_len++] = ' ';
	    room--;
	}
	comment_len += format_meta_comment(comment + comment_len, room,
					   &frame->meta);
	have_comment = 1;
    }

    if ((note != NULL) && (note[0] != '\0')) {
	int n = snprintf(comment + comment_len, sizeof(comment) - comment_len,
			 "%s%s", have_comment ? " | " : "", note);
	/* snprintf() reports what it WOULD have written, so a note that
	 * did not fit must not be counted as though it had: the option
	 * length would then run past the buffer. */
	if (n > 0) {
	    size_t room = sizeof(comment) - comment_len - 1;
	    comment_len += ((size_t)n > room) ? room : (size_t)n;
	}
	have_comment = 1;
    }

    /* Written for every frame, metadata or not: the header's own flag
     * says whether the metadata block follows. */
    uwbs_len = format_uwbs_comment(uwbs, sizeof(uwbs), frame);
    if (uwbs_len == 0)
	return -EIO;

    total = 32u + (uint32_t)padded_data
	    + (uint32_t)(4u + round4(uwbs_len)) + 4u;
    if (have_comment)
	total += (uint32_t)(4u + round4(comment_len));
    if (bad_fcs)
	total += 4u + 4u;	/* epb_flags: option header and 32 bits */

    rc = wr_u32(PCAPNG_BLOCKTYPE_EPB);
    if (rc < 0)
	return rc;
    rc = wr_u32(total);
    if (rc < 0)
	return rc;
    rc = wr_u32(0);	/* interface_id: the one IDB this writer emits */
    if (rc < 0)
	return rc;
    rc = wr_u32((uint32_t)(ns >> 32));	/* timestamp_high */
    if (rc < 0)
	return rc;
    rc = wr_u32((uint32_t)ns);		/* timestamp_low */
    if (rc < 0)
	return rc;
    rc = wr_u32(captured_len);
    if (rc < 0)
	return rc;
    rc = wr_u32(original_len);
    if (rc < 0)
	return rc;

    rc = wr_raw(frame->data, frame->length);
    if (rc < 0)
	return rc;
    rc = wr_pad(padded_data - frame->length);
    if (rc < 0)
	return rc;

    if (bad_fcs) {
	/* Host byte order, like every other word this writer emits. */
	const uint32_t flagsval = PCAPNG_EPB_FLAGS_CRC_ERROR;

	rc = wr_option(PCAPNG_OPT_EPB_FLAGS, &flagsval, sizeof(flagsval));
	if (rc < 0)
	    return rc;
    }
    if (have_comment) {
	rc = wr_option(PCAPNG_OPT_COMMENT, comment, comment_len);
	if (rc < 0)
	    return rc;
    }
    rc = wr_option(PCAPNG_OPT_COMMENT, uwbs, uwbs_len);
    if (rc < 0)
	return rc;
    rc = wr_endofopt();
    if (rc < 0)
	return rc;

    return wr_u32(total);
}

/* Hand what the blocks just written left in stdio's buffer to the
 * file, when its reader may be reading live (pcapng_live). */
static int
flush_live(void)
{
    if (!pcapng_live)
	return 0;

    errno = 0;
    if (fflush(pcapng_file) != 0)
	return errno ? -errno : -EIO;
    return 0;
}

int
pcapng_open(const char *path, uint32_t snaplen)
{
    FILE        *f;
    struct stat  st;
    int          rc;

    if (pcapng_file != NULL)
	return -EBUSY;

    if (strcmp(path, "-") == 0) {
	f = stdout;
    } else {
	f = fopen(path, "wb");
	if (f == NULL)
	    return -errno;
    }

    pcapng_file = f;
    ts_anchored = false;
    ts_have_last = false;
    pcapng_live = f == stdout ||
	(fstat(fileno(f), &st) == 0 && S_ISFIFO(st.st_mode));

    rc = write_shb();
    if (rc < 0)
	goto fail;
    rc = write_idb(snaplen);
    if (rc < 0)
	goto fail;
    rc = flush_live();
    if (rc < 0)
	goto fail;

    return 0;

 fail:
    if (f != stdout)
	fclose(f);
    pcapng_file = NULL;
    return rc;
}

int
pcapng_write(const struct capture_frame *frame, const char *note)
{
    int rc;

    if (pcapng_file == NULL)
	return -EBADF;

    rc = write_epb(frame, note);
    if (rc < 0)
	return rc;
    return flush_live();
}

int
pcapng_close(void)
{
    FILE *f = pcapng_file;
    int   rc = 0;

    if (f == NULL)
	return -EBADF;

    /* stdout is not this module's to close: whoever set the process up
     * opened it, long before pcapng_open() ran, and may still want to
     * write to it afterwards. Flushing is what a writer owes it
     * instead, so nothing buffered here is still sitting in stdio when
     * this returns. */
    errno = 0;
    if (f == stdout) {
	if (fflush(f) != 0)
	    rc = errno ? -errno : -EIO;
    } else {
	if (fclose(f) != 0)
	    rc = errno ? -errno : -EIO;
    }

    pcapng_file = NULL;
    return rc;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
