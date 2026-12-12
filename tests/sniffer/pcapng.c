/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * pcapng.c is provable with no chip and no radio, the same way
 * tests/probe/format.c proves the probe's line format: it never
 * includes <dw1000/dw1000.h> itself, only capture.h's struct
 * capture_frame, so this links pcapng.c alone and drives it with frames
 * built by hand. Checks:
 *
 *  - the Section Header Block and the Interface Description Block,
 *    field by field: both magics, the version, the unknown section
 *    length, linktype 195, the snaplen given to pcapng_open(), the
 *    if_tsresol option (value 9), and opt_endofopt closing each;
 *  - every block read anywhere in this file (through one shared helper)
 *    has its leading and trailing total-length words agree, and both
 *    are multiples of 4;
 *  - an Enhanced Packet Block whose captured length is not a multiple
 *    of 4, so the padding after packet_data is exercised;
 *  - a truncated frame, whose original_len comes out larger than its
 *    captured_len;
 *  - a frame with CAPTURE_F_METADATA carries the opt_comment,
 *    code 1, with the length and text format_meta_comment() specifies,
 *    first; every frame, with or without the flag, ends its comments
 *    with PCAPNG_UWBS_PREFIX and the hex of what wire_encode() writes
 *    for the same frame, compared byte for byte;
 *  - a frame with CAPTURE_F_BAD_FCS carries one epb_flags option (code
 *    2, length 4, no padding) holding 0x01000000, a readable comment
 *    that begins "fcs=bad" (the metadata line follows it when there is
 *    one) and the UWBS comment last; a good frame has none of them;
 *  - the two comment sentinels: a power of CAPTURE_POWER_NONE prints
 *    "n/a" in place of a number (signal and firstpath alike), and a
 *    clock_interval of 0 prints "drift_ppm=n/a" rather than dividing by
 *    zero;
 *  - the EPB timestamp: bytes 4..7 and 8..11 of the body hold the high
 *    and low 32 bits of ONE 64-bit nanosecond count, not two 32-bit
 *    fields of their own, and not swapped; frame_init()'s fixture
 *    (tv_sec = 1700000000, tv_nsec = 123456789) gives a count whose high
 *    half is non-zero, so a swap, a half written alone, or seconds and
 *    nanoseconds kept as two separate fields all show up here;
 *  - a three-packet file, left on disk (its path is printed) for
 *    tcpdump -r to read outside this program, which is the one check
 *    this file cannot make of itself;
 *  - a block written to a pipe, stdout's or a named one, is readable
 *    from it as soon as pcapng_write() returns, with nothing left for
 *    pcapng_close() to deliver: a live reader shows the frame at once.
 *
 * One line per case; a failing case says why on its own line.
 * tests/tests-sniffer.sh builds and runs it.
 */

#include <errno.h>
#include <stdbool.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "capture.h"
#include "pcapng.h"
#include "wire.h"

#include "../common/check.h"

/* build.sh (around line 127) passes this on the compiler command line,
 * the same way it passes it for cmdline.c's -V; a compile that has not,
 * such as this one, gets a placeholder here rather than one hidden
 * inside pcapng.c, which must never invent a version of its own. */
#ifndef VERSION
#define VERSION "test-0.0.0"
#endif


/*----------------------------------------------------------------------*/
/* Reading a pcapng file back, byte-exact, with no library but this      */
/*----------------------------------------------------------------------*/

/* Every block this writer can produce fits comfortably under this: the
 * widest is a three-packet file's EPB carrying up to a few hundred
 * bytes of payload plus a comment, and no case here goes further. */
#define BLOCK_BODY_MAX 2048

struct block {
    uint32_t type;
    uint32_t total_len;
    uint8_t  body[BLOCK_BODY_MAX];	/* between the two length words */
    size_t   body_len;			/* total_len - 12 */
};

static uint32_t
get_u32(const uint8_t *p)
{
    uint32_t v;

    memcpy(&v, p, sizeof(v));
    return v;
}

static uint16_t
get_u16(const uint8_t *p)
{
    uint16_t v;

    memcpy(&v, p, sizeof(v));
    return v;
}

static uint64_t
get_u64(const uint8_t *p)
{
    uint64_t v;

    memcpy(&v, p, sizeof(v));
    return v;
}

/* Reads one block, checking the two structural properties the pcapng
 * specification requires of every one of them: the leading and trailing total-length
 * words agree, and both are multiples of 4. Every case below reads its
 * blocks through this, so those two properties are proved once for
 * every block in every file this test writes, not just for one of them.
 *
 * Returns 1 with *out filled in, 0 on a clean EOF between blocks, or -1
 * (with *why set) on anything short, mismatched, or misaligned.
 */
static int
read_block(FILE *f, struct block *out, const char **why)
{
    uint8_t  hdr[8];
    uint32_t trailer;
    size_t   n;

    n = fread(hdr, 1, sizeof(hdr), f);
    if (n == 0)
	return 0;
    if (n != sizeof(hdr)) {
	*why = "short block header";
	return -1;
    }

    out->type      = get_u32(hdr);
    out->total_len = get_u32(hdr + 4);

    if (out->total_len % 4 != 0) {
	*why = "block_total_length is not a multiple of 4";
	return -1;
    }
    if (out->total_len < 12) {
	*why = "block_total_length too small to hold its own length words";
	return -1;
    }
    out->body_len = out->total_len - 12;
    if (out->body_len > sizeof(out->body)) {
	*why = "block body larger than this test can hold";
	return -1;
    }

    if (out->body_len > 0 &&
	fread(out->body, 1, out->body_len, f) != out->body_len) {
	*why = "short block body";
	return -1;
    }

    if (fread(&trailer, sizeof(trailer), 1, f) != 1) {
	*why = "short trailing block_total_length";
	return -1;
    }
    if (trailer != out->total_len) {
	*why = "leading and trailing block_total_length disagree";
	return -1;
    }

    return 1;
}


/*----------------------------------------------------------------------*/
/* Building frames                                                       */
/*----------------------------------------------------------------------*/

static void
frame_init(struct capture_frame *f, size_t length, size_t reported)
{
    size_t i;

    memset(f, 0, sizeof(*f));
    for (i = 0; i < length; i++)
	f->data[i] = (uint8_t)(i * 7 + 3);	/* a pattern, not all zero */
    f->length   = length;
    f->reported = reported;
    f->wall.tv_sec  = 1700000000;
    f->wall.tv_nsec = 123456789;
}

/* A fresh path under TMPDIR (or /tmp), fixed per case rather than
 * mkstemp()'d: nothing here runs two cases at once, and a fixed name
 * means the file gate 2 hands to tcpdump -r is exactly the one this
 * prints, with no need to thread a name back out any other way.
 */
static void
test_path(char *buf, size_t bufsz, const char *name)
{
    const char *dir = getenv("TMPDIR");

    if (dir == NULL || dir[0] == '\0')
	dir = "/tmp";
    snprintf(buf, bufsz, "%s/pcapng-test-%s", dir, name);
}


/* Write @p fr alone to a fresh file at @p path, as the sniffer would:
 * open with @p snaplen, one frame with the comment @p note (NULL for
 * none), close. NULL when all three succeed, else what failed. */
static const char *
write_one(const char *path, uint32_t snaplen, const struct capture_frame *fr,
	  const char *note)
{
    int rc;

    if ((rc = pcapng_open(path, snaplen)) != 0)
	return REASON("pcapng_open: %d", rc);
    if ((rc = pcapng_write(fr, note)) != 0) {
	/* Closed and removed here, so the next case does not meet an open
	 * writer and fail for that instead. */
	(void)pcapng_close();
	unlink(path);
	return REASON("pcapng_write: %d", rc);
    }
    if ((rc = pcapng_close()) != 0)
	return REASON("pcapng_close: %d", rc);
    return NULL;
}

/* Open the file at @p path and read past its Section Header and
 * Interface Description blocks, into @p b, leaving @p *fp on the first
 * Enhanced Packet Block. A file whose headers do not read is a failure
 * for every test that steps over them, not only for the test of them
 * (case_shb_idb()). NULL when the file is open there, else what failed,
 * with nothing left open. */
static const char *
open_past_headers(const char *path, FILE **fp, struct block *b)
{
    const char *why;
    FILE       *f = fopen(path, "rb");

    if (f == NULL)
	return REASON("fopen(%s) failed", path);
    if (read_block(f, b, &why) != 1) {
	fclose(f);
	return "SHB missing";
    }
    if (read_block(f, b, &why) != 1) {
	fclose(f);
	return "IDB missing";
    }
    *fp = f;
    return NULL;
}

/* The options of an EPB whose body is @p b, for a frame of @p length
 * bytes: every opt_comment found, in order, then opt_endofopt, then the
 * end of the body (so each length and each padding is proved). */
#define OPTS_MAX 4

struct opts {
    bool           has_flags;	/* an epb_flags option (code 2) was seen */
    uint32_t       flags;
    size_t         n;
    const uint8_t *txt[OPTS_MAX];
    size_t         len[OPTS_MAX];
};

static const char *
walk_options(const struct block *b, size_t length, struct opts *o)
{
    size_t off = 20 + ((length + 3u) & ~(size_t)3u);

    o->n = 0;
    o->has_flags = false;
    for (;;) {
	uint16_t code, len;

	if (off + 4 > b->body_len)
	    return "EPB options run past the block";
	code = get_u16(&b->body[off]);
	len  = get_u16(&b->body[off + 2]);
	off += 4;
	if (code == 0) {
	    if (len != 0)
		return "opt_endofopt has a length";
	    break;
	}
	if (code == 2) {
	    /* epb_flags: one 32-bit word, so no padding, in host byte order
	     * like the rest of the file. At most one. */
	    if (len != 4)
		return REASON("epb_flags length %u, want 4", len);
	    if (o->has_flags)
		return "EPB carries two epb_flags options";
	    if (off + 4 > b->body_len)
		return "EPB option runs past the block";
	    o->has_flags = true;
	    o->flags     = get_u32(&b->body[off]);
	    off += 4;
	    continue;
	}
	if (code != 1)
	    return REASON("EPB option code %u, want 1 (opt_comment) or 2"
			  " (epb_flags)", code);
	if (o->n == OPTS_MAX)
	    return "EPB carries too many options";
	if (off + ((len + 3u) & ~3u) > b->body_len)
	    return "EPB option runs past the block";
	o->txt[o->n] = &b->body[off];
	o->len[o->n] = len;
	o->n++;
	off += (len + 3u) & ~3u;
    }
    if (off != b->body_len)
	return "EPB has bytes past opt_endofopt";
    return NULL;
}

/* The last comment of @p o is the UWBS header of @p fr: the prefix, then
 * wire_encode()'s bytes for the same frame as lowercase hex. */
static const char *
check_uwbs_comment(const struct opts *o, const struct capture_frame *fr)
{
    static const char digits[] = "0123456789abcdef";
    uint8_t       hdr[WIRE_MAX_SIZE];
    char          want[sizeof(PCAPNG_UWBS_PREFIX) + 2 * WIRE_MAX_SIZE];
    size_t        n, i, pos = strlen(PCAPNG_UWBS_PREFIX);

    if (o->n == 0)
	return "EPB carries no comment, want the UWBS header";
    n = wire_encode(hdr, sizeof(hdr), fr);
    if (n == 0)
	return "wire_encode() wrote nothing";
    memcpy(want, PCAPNG_UWBS_PREFIX, pos);
    for (i = 0; i < n; i++) {
	want[pos++] = digits[hdr[i] >> 4];
	want[pos++] = digits[hdr[i] & 0xfu];
    }
    if (o->len[o->n - 1] != pos)
	return REASON("UWBS comment length %zu, want %zu",
		      o->len[o->n - 1], pos);
    if (memcmp(o->txt[o->n - 1], want, pos) != 0)
	return REASON("UWBS comment '%.*s' != '%.*s'", (int)pos,
		      (const char *)o->txt[o->n - 1], (int)pos, want);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 1. Section Header Block and Interface Description Block, field by     */
/*    field                                                               */
/*----------------------------------------------------------------------*/

static const char *
case_shb_idb(void)
{
    char         path[256];
    char         userappl[64];
    FILE        *f;
    struct block b;
    const char  *why;
    int          rc;
    size_t       off;
    uint16_t     code, len;

    test_path(path, sizeof(path), "shb-idb.pcapng");

    rc = pcapng_open(path, 1500);
    if (rc != 0)
	return REASON("pcapng_open: %d", rc);
    rc = pcapng_close();
    if (rc != 0)
	return REASON("pcapng_close: %d", rc);

    f = fopen(path, "rb");
    if (f == NULL)
	return REASON("fopen(%s) failed", path);

    /* --- SHB --- */
    rc = read_block(f, &b, &why);
    if (rc != 1) {
	fclose(f);
	return rc == 0 ? "SHB missing" : REASON("SHB: %s", why);
    }
    if (b.type != 0x0A0D0D0Au) {
	fclose(f);
	return REASON("SHB block_type 0x%08x", b.type);
    }
    if (get_u32(&b.body[0]) != 0x1A2B3C4Du) {
	fclose(f);
	return "SHB byte_order_magic wrong";
    }
    if (get_u16(&b.body[4]) != 1 || get_u16(&b.body[6]) != 0) {
	fclose(f);
	return "SHB version is not 1.0";
    }
    if (get_u64(&b.body[8]) != UINT64_C(0xFFFFFFFFFFFFFFFF)) {
	fclose(f);
	return "SHB section_length is not -1 (unknown)";
    }

    snprintf(userappl, sizeof(userappl), "uwb-sniffer %s", VERSION);
    off  = 16;	/* byte_order_magic(4) + version(2+2) + section_length(8) */
    code = get_u16(&b.body[off]);
    len  = get_u16(&b.body[off + 2]);
    if (code != 4) {
	fclose(f);
	return REASON("SHB first option code %u, want 4 (shb_userappl)", code);
    }
    if (len != strlen(userappl) ||
	memcmp(&b.body[off + 4], userappl, len) != 0) {
	fclose(f);
	return REASON("SHB shb_userappl != \"%s\"", userappl);
    }
    off += 4 + ((len + 3u) & ~3u);
    if (get_u16(&b.body[off]) != 0 || get_u16(&b.body[off + 2]) != 0) {
	fclose(f);
	return "SHB missing opt_endofopt after shb_userappl";
    }
    off += 4;
    if (off != b.body_len) {
	fclose(f);
	return REASON("SHB has %zu trailing byte(s) past opt_endofopt",
		      b.body_len - off);
    }

    /* --- IDB --- */
    rc = read_block(f, &b, &why);
    if (rc != 1) {
	fclose(f);
	return rc == 0 ? "IDB missing" : REASON("IDB: %s", why);
    }
    if (b.type != 1) {
	fclose(f);
	return REASON("IDB block_type 0x%08x", b.type);
    }
    if (get_u16(&b.body[0]) != 195) {
	fclose(f);
	return REASON("IDB linktype %u, want 195", get_u16(&b.body[0]));
    }
    if (get_u16(&b.body[2]) != 0) {
	fclose(f);
	return "IDB reserved field is not 0";
    }
    if (get_u32(&b.body[4]) != 1500) {
	fclose(f);
	return REASON("IDB snaplen %u, want 1500", get_u32(&b.body[4]));
    }

    off  = 8;
    code = get_u16(&b.body[off]);
    len  = get_u16(&b.body[off + 2]);
    if (code != 9) {
	fclose(f);
	return REASON("IDB first option code %u, want 9 (if_tsresol)", code);
    }
    if (len != 1 || b.body[off + 4] != 9) {
	fclose(f);
	return "IDB if_tsresol value is not 9 (nanoseconds)";
    }
    off += 4 + 4;	/* 1-byte value padded to 4 */
    if (get_u16(&b.body[off]) != 0 || get_u16(&b.body[off + 2]) != 0) {
	fclose(f);
	return "IDB missing opt_endofopt after if_tsresol";
    }
    off += 4;
    if (off != b.body_len) {
	fclose(f);
	return REASON("IDB has %zu trailing byte(s) past opt_endofopt",
		      b.body_len - off);
    }

    fclose(f);
    unlink(path);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 2. EPB padding for a captured length that is not a multiple of 4      */
/*----------------------------------------------------------------------*/

static const char *
case_epb_padding(void)
{
    char                 path[256];
    struct capture_frame fr;
    FILE                *f;
    struct block         b;
    const char          *why;
    int                  rc;

    test_path(path, sizeof(path), "epb-padding.pcapng");
    frame_init(&fr, 7, 7);	/* 7 bytes: not a multiple of 4 */

    if ((why = write_one(path, 2000, &fr, NULL)) != NULL)
	return why;

    if ((why = open_past_headers(path, &f, &b)) != NULL)
	return why;

    rc = read_block(f, &b, &why);
    fclose(f);
    unlink(path);
    if (rc != 1)
	return rc == 0 ? "EPB missing" : REASON("EPB: %s", why);

    if (b.type != 6)
	return REASON("EPB block_type 0x%08x", b.type);
    if (get_u32(&b.body[12]) != 7)
	return REASON("EPB captured_len %u, want 7", get_u32(&b.body[12]));
    if (get_u32(&b.body[16]) != 7)
	return REASON("EPB original_len %u, want 7", get_u32(&b.body[16]));

    /* body layout: interface_id(4) ts_high(4) ts_low(4) captured_len(4)
     * original_len(4) = 20, then 7 bytes of packet data padded to 8,
     * then the options (the UWBS comment alone: no metadata). */
    if (memcmp(&b.body[20], fr.data, 7) != 0)
	return "EPB packet data does not match the frame";
    if (b.body[20 + 7] != 0)
	return "EPB padding byte is not zero";
    {
	struct opts o;

	if ((why = walk_options(&b, fr.length, &o)) != NULL)
	    return why;
	if (o.n != 1)
	    return REASON("EPB carries %zu comments, want 1", o.n);
	if ((why = check_uwbs_comment(&o, &fr)) != NULL)
	    return why;
    }

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 3. A truncated frame: original_len > captured_len                     */
/*----------------------------------------------------------------------*/

static const char *
case_epb_truncated(void)
{
    char                 path[256];
    struct capture_frame fr;
    FILE                *f;
    struct block         b;
    const char          *why;
    int                  rc;

    test_path(path, sizeof(path), "epb-truncated.pcapng");
    frame_init(&fr, 20, 200);	/* driver reported 200, only 20 kept */
    fr.flags = CAPTURE_F_TRUNCATED;

    if ((why = write_one(path, 2000, &fr, NULL)) != NULL)
	return why;

    if ((why = open_past_headers(path, &f, &b)) != NULL)
	return why;
    rc = read_block(f, &b, &why);
    fclose(f);
    unlink(path);
    if (rc != 1)
	return rc == 0 ? "EPB missing" : REASON("EPB: %s", why);

    if (get_u32(&b.body[12]) != 20)
	return REASON("EPB captured_len %u, want 20", get_u32(&b.body[12]));
    if (get_u32(&b.body[16]) != 200)
	return REASON("EPB original_len %u, want 200", get_u32(&b.body[16]));
    if (get_u32(&b.body[16]) <= get_u32(&b.body[12]))
	return "EPB original_len is not larger than captured_len";

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 4. Metadata: a comment option present, and absent                     */
/*----------------------------------------------------------------------*/

/* Formats the same line pcapng.c's format_meta_comment() specifies, so
 * the comparison below is against a string built independently rather
 * than against pcapng.c's own function.
 */
static size_t
expected_comment(char *buf, size_t bufsz, const struct capture_meta *m)
{
    char signal[24], firstpath[24], drift[48], carrier[32];

    if (m->power_signal == CAPTURE_POWER_NONE)
	snprintf(signal, sizeof(signal), "n/a");
    else
	snprintf(signal, sizeof(signal), "%.3fdBm", m->power_signal / 1000.0);

    if (m->power_firstpath == CAPTURE_POWER_NONE)
	snprintf(firstpath, sizeof(firstpath), "n/a");
    else
	snprintf(firstpath, sizeof(firstpath), "%.3fdBm",
		 m->power_firstpath / 1000.0);

    /* The transmitter's offset, so the chip's RXTOFS negated. */
    if (m->clock_interval == 0)
	snprintf(drift, sizeof(drift), "n/a");
    else
	snprintf(drift, sizeof(drift), "%.3f",
		 -1e6 * (double)m->clock_offset / (double)m->clock_interval);

    if (m->carrier_drift == CAPTURE_DRIFT_NONE)
	snprintf(carrier, sizeof(carrier), "n/a");
    else
	snprintf(carrier, sizeof(carrier), "%.3f", m->carrier_drift / 1e6);

    snprintf(buf, bufsz,
	     "rx_time=%" PRIu64 " signal=%s firstpath=%s drift_ppm=%s"
	     " carrier_ppm=%s fp=%u noise=%u/%u",
	     m->rx_time, signal, firstpath, drift, carrier,
	     (unsigned)m->first_path,
	     (unsigned)m->std_noise, (unsigned)m->max_noise);
    return strlen(buf);
}

static const char *
check_metadata_file(const char *path, const struct capture_frame *fr,
		     int want_comment)
{
    FILE        *f;
    struct block b;
    struct opts  o;
    const char  *why;
    int          rc;

    if ((why = open_past_headers(path, &f, &b)) != NULL)
	return why;
    rc = read_block(f, &b, &why);
    fclose(f);
    unlink(path);
    if (rc != 1)
	return rc == 0 ? "EPB missing" : REASON("EPB: %s", why);

    if ((why = walk_options(&b, fr->length, &o)) != NULL)
	return why;

    if (!want_comment) {
	if (o.n != 1)
	    return REASON("EPB carries %zu comments although"
			  " CAPTURE_F_METADATA is clear, want only the"
			  " UWBS one", o.n);
	return check_uwbs_comment(&o, fr);
    }

    if (o.n != 2)
	return REASON("EPB carries %zu comments, want 2", o.n);
    {
	char     expected[192];
	size_t   elen = expected_comment(expected, sizeof(expected), &fr->meta);

	if (o.len[0] != elen)
	    return REASON("EPB comment length %zu, want %zu", o.len[0], elen);
	if (memcmp(o.txt[0], expected, elen) != 0)
	    return REASON("EPB comment '%.*s' != '%s'", (int)o.len[0],
			  (const char *)o.txt[0], expected);
    }

    return check_uwbs_comment(&o, fr);
}

static const char *
case_epb_with_metadata(void)
{
    const char          *why;
    char                 path[256];
    struct capture_frame fr;

    test_path(path, sizeof(path), "epb-meta.pcapng");
    frame_init(&fr, 10, 10);
    fr.flags = CAPTURE_F_METADATA;
    fr.meta.rx_time         = UINT64_C(123456789012);
    fr.meta.clock_offset    = -1500;
    fr.meta.carrier_integrator = -1745;
    fr.meta.carrier_drift      = 1000098;	/* 1.000 ppm */
    fr.meta.clock_interval  = 3000000;
    fr.meta.power_signal    = -88250;
    fr.meta.power_firstpath = -90100;
    fr.meta.first_path      = 42;
    fr.meta.std_noise       = 10;
    fr.meta.max_noise       = 20;

    if ((why = write_one(path, 2000, &fr, NULL)) != NULL)
	return why;

    return check_metadata_file(path, &fr, 1);
}

static const char *
case_epb_without_metadata(void)
{
    const char          *why;
    char                 path[256];
    struct capture_frame fr;

    test_path(path, sizeof(path), "epb-nometa.pcapng");
    frame_init(&fr, 10, 10);
    fr.flags = 0;	/* CAPTURE_F_METADATA clear: meta was never read */

    if ((why = write_one(path, 2000, &fr, NULL)) != NULL)
	return why;

    return check_metadata_file(path, &fr, 0);
}


/*----------------------------------------------------------------------*/
/* 4b. A frame that failed its CRC					 */
/*----------------------------------------------------------------------*/

/* Written alone, read back: epb_flags present exactly once with bit 24
 * (and nothing else) set, the readable comment starting "fcs=bad", the
 * UWBS comment last with the flag in its header, and the option walk
 * landing on opt_endofopt at the end of the body (which proves the
 * option's padding and the block's total length). With metadata the
 * readable comment is "fcs=bad " and then the metadata line.
 */
static const char *
bad_fcs_one(int with_meta)
{
    char                 path[256];
    struct capture_frame fr;
    FILE                *f;
    struct block         b;
    struct opts          o;
    const char          *why;
    int                  rc;
    char                 expected[224];
    size_t               elen;

    test_path(path, sizeof(path), "epb-badfcs.pcapng");
    frame_init(&fr, 13, 13);	/* not a multiple of 4: padding as well */
    fr.flags = CAPTURE_F_BAD_FCS;
    if (with_meta) {
	fr.flags |= CAPTURE_F_METADATA;
	fr.meta.rx_time         = 42;
	fr.meta.power_signal    = -75000;
	fr.meta.power_firstpath = -77500;
	fr.meta.clock_offset    = 100;
	fr.meta.clock_interval  = 1000000;
    }

    if ((why = write_one(path, 2000, &fr, NULL)) != NULL)
	return why;
    if ((why = open_past_headers(path, &f, &b)) != NULL)
	return why;
    rc = read_block(f, &b, &why);
    fclose(f);
    unlink(path);
    if (rc != 1)
	return rc == 0 ? "EPB missing" : REASON("EPB: %s", why);
    if ((why = walk_options(&b, fr.length, &o)) != NULL)
	return why;

    if (!o.has_flags)
	return "a bad-FCS frame carries no epb_flags option";
    if (o.flags != (UINT32_C(1) << 24))
	return REASON("epb_flags 0x%08" PRIx32 ", want 0x01000000", o.flags);

    if (o.n != 2)
	return REASON("EPB carries %zu comments, want 2", o.n);
    elen = snprintf(expected, sizeof(expected), "fcs=bad");
    if (with_meta) {
	expected[elen++] = ' ';
	elen += expected_comment(expected + elen, sizeof(expected) - elen,
				 &fr.meta);
    }
    if (o.len[0] != elen || memcmp(o.txt[0], expected, elen) != 0)
	return REASON("EPB comment '%.*s' != '%.*s'", (int)o.len[0],
		      (const char *)o.txt[0], (int)elen, expected);

    return check_uwbs_comment(&o, &fr);
}

static const char *
case_epb_bad_fcs(void)
{
    const char          *why;
    char                 path[256];
    struct capture_frame fr;
    FILE                *f;
    struct block         b;
    struct opts          o;
    int                  rc;

    if ((why = bad_fcs_one(0)) != NULL)
	return REASON("without metadata: %s", why);
    if ((why = bad_fcs_one(1)) != NULL)
	return REASON("with metadata: %s", why);

    /* A good frame has neither the option nor the comment. */
    test_path(path, sizeof(path), "epb-goodfcs.pcapng");
    frame_init(&fr, 13, 13);
    if ((why = write_one(path, 2000, &fr, NULL)) != NULL)
	return why;
    if ((why = open_past_headers(path, &f, &b)) != NULL)
	return why;
    rc = read_block(f, &b, &why);
    fclose(f);
    unlink(path);
    if (rc != 1)
	return rc == 0 ? "EPB missing" : REASON("EPB: %s", why);
    if ((why = walk_options(&b, fr.length, &o)) != NULL)
	return why;
    if (o.has_flags)
	return "a good frame carries an epb_flags option";
    if (o.n != 1)
	return REASON("a good frame carries %zu comments, want 1", o.n);

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 5. The two comment sentinels                                          */
/*----------------------------------------------------------------------*/

static const char *
case_comment_sentinels(void)
{
    const char          *why;
    char                 path[256];
    struct capture_frame fr;
    const char          *err;
    char                 expected[192];

    test_path(path, sizeof(path), "epb-sentinels.pcapng");
    frame_init(&fr, 4, 4);
    fr.flags = CAPTURE_F_METADATA;
    fr.meta.rx_time         = 1;
    fr.meta.clock_offset    = 5;
    fr.meta.clock_interval  = 0;			/* -> drift_ppm=n/a */
    fr.meta.carrier_drift   = 2009000;		/* -> carrier_ppm=2.009 */
    fr.meta.power_signal    = CAPTURE_POWER_NONE;	/* -> signal=n/a */
    fr.meta.power_firstpath = CAPTURE_POWER_NONE;	/* -> firstpath=n/a */
    fr.meta.first_path      = 1;
    fr.meta.std_noise       = 2;
    fr.meta.max_noise       = 3;

    if ((why = write_one(path, 2000, &fr, NULL)) != NULL)
	return why;

    err = check_metadata_file(path, &fr, 1);
    if (err != NULL)
	return err;

    expected_comment(expected, sizeof(expected), &fr.meta);
    if (strstr(expected, "signal=n/a") == NULL)
	return "sentinel fixture: signal=n/a not in the expected string";
    if (strstr(expected, "firstpath=n/a") == NULL)
	return "sentinel fixture: firstpath=n/a not in the expected string";
    if (strstr(expected, "drift_ppm=n/a") == NULL)
	return "sentinel fixture: drift_ppm=n/a not in the expected string";
    if (strstr(expected, "carrier_ppm=2.009") == NULL)
	return "sentinel fixture: carrier_ppm=2.009 not in the expected string";

    return NULL;
}

/* A carrier drift of CAPTURE_DRIFT_NONE (the driver's NAN: a frame
 * reported with both buffers held) prints "carrier_ppm=n/a", not the
 * sentinel divided as a reading. */
static const char *
case_comment_drift_none(void)
{
    const char          *why;
    char                 path[256];
    struct capture_frame fr;
    const char          *err;
    char                 expected[192];

    test_path(path, sizeof(path), "epb-drift-none.pcapng");
    frame_init(&fr, 4, 4);
    fr.flags = CAPTURE_F_METADATA;
    fr.meta.rx_time         = 1;
    fr.meta.clock_interval  = 0x1000;
    fr.meta.carrier_drift   = CAPTURE_DRIFT_NONE;   /* -> carrier_ppm=n/a */
    fr.meta.power_signal    = CAPTURE_POWER_NONE;
    fr.meta.power_firstpath = CAPTURE_POWER_NONE;

    if ((why = write_one(path, 2000, &fr, NULL)) != NULL)
	return why;
    err = check_metadata_file(path, &fr, 1);
    if (err != NULL)
	return err;
    expected_comment(expected, sizeof(expected), &fr.meta);
    if (strstr(expected, "carrier_ppm=n/a") == NULL)
	return "drift fixture: carrier_ppm=n/a not in the expected string";
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 6. The EPB timestamp: one 64-bit nanosecond count, not two 32-bit     */
/*    halves of their own                                                */
/*----------------------------------------------------------------------*/

/* frame->wall is a struct timespec (seconds, nanoseconds); the EPB wants
 * one 64-bit count of nanoseconds since the epoch, split into its high
 * and low 32 bits at bytes 4..7 and 8..11 of the body (after
 * interface_id). This is the one field in the whole writer where "split
 * into two 32-bit fields" and "two fields that already happen to be
 * 32-bit and 32-bit-ish" (seconds, nanoseconds) are easy to conflate, so
 * it gets its own case rather than riding along inside another one:
 * every other case here only ever reads captured_len onward (byte 12+)
 * and would not notice ts_high and ts_low being wrong, missing, or
 * swapped.
 *
 * frame_init()'s fixture (tv_sec = 1700000000, tv_nsec = 123456789)
 * multiplies out to a count whose top 32 bits are non-zero, which is
 * what makes a swap, a half dropped, or the two source fields written
 * as-is instead of combined all visibly wrong here rather than
 * accidentally right.
 */
static const char *
case_epb_timestamp(void)
{
    char                 path[256];
    struct capture_frame fr;
    FILE                *f;
    struct block         b;
    const char          *why;
    int                  rc;
    uint64_t             want, got;

    test_path(path, sizeof(path), "epb-timestamp.pcapng");
    frame_init(&fr, 8, 8);

    if ((why = write_one(path, 2000, &fr, NULL)) != NULL)
	return why;

    if ((why = open_past_headers(path, &f, &b)) != NULL)
	return why;
    rc = read_block(f, &b, &why);
    fclose(f);
    unlink(path);
    if (rc != 1)
	return rc == 0 ? "EPB missing" : REASON("EPB: %s", why);

    want = (uint64_t)fr.wall.tv_sec * UINT64_C(1000000000)
	   + (uint64_t)fr.wall.tv_nsec;
    if ((want >> 32) == 0)
	return "test fixture bug: frame_init()'s timestamp has a zero"
	       " high half, which cannot exercise a swap";

    /* body layout: interface_id(4) ts_high(4) ts_low(4) ...; ts_high is
     * bytes 4..7, ts_low bytes 8..11. */
    got = ((uint64_t)get_u32(&b.body[4]) << 32) | get_u32(&b.body[8]);
    if (got != want)
	return REASON("EPB timestamp %" PRIu64 " ns, want %" PRIu64 " ns",
		      got, want);

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 6b. The timestamp of a frame with metadata: the chip's time, anchored  */
/*     to the host clock                                                  */
/*----------------------------------------------------------------------*/

/* 1 ms of chip time: the counter ticks 128 * 499.2 MHz = 63 897 600 000
 * times a second, so a millisecond is 63 897 600 units, and converts to
 * a whole 1 000 000 ns. */
#define MS_UNITS	UINT64_C(63897600)
#define MS_NS		INT64_C(1000000)
#define RX_WRAP		(UINT64_C(1) << 40)
#define FAST_N		100500
#define T0_NS		(INT64_C(1700000000) * INT64_C(1000000000))

/* One frame to write: its chip stamp (NULL-free: @p meta says whether
 * it has one) and its host clock in ns. */
struct ts_in {
    int      meta;
    uint64_t rx;
    int64_t  wall_ns;
};

/* Write @p n frames to one file, in order, and read the EPB timestamps
 * back into @p out. NULL when it all worked, else what failed. */
static const char *
write_stamps(const char *name, const struct ts_in *in, size_t n,
	     uint64_t *out)
{
    char                 path[256];
    struct capture_frame fr;
    FILE                *f;
    struct block         b;
    const char          *why;
    size_t               i;
    int                  rc;

    test_path(path, sizeof(path), name);
    if ((rc = pcapng_open(path, 2000)) != 0)
	return REASON("pcapng_open: %d", rc);
    for (i = 0; i < n; i++) {
	frame_init(&fr, 8, 8);
	fr.wall.tv_sec  = (time_t)(in[i].wall_ns / INT64_C(1000000000));
	fr.wall.tv_nsec = (long)(in[i].wall_ns % INT64_C(1000000000));
	if (in[i].meta) {
	    fr.flags |= CAPTURE_F_METADATA;
	    fr.meta.rx_time = in[i].rx;
	    fr.meta.power_signal = CAPTURE_POWER_NONE;
	    fr.meta.power_firstpath = CAPTURE_POWER_NONE;
	}
	if ((rc = pcapng_write(&fr, NULL)) != 0) {
	    (void)pcapng_close();
	    unlink(path);
	    return REASON("pcapng_write: %d", rc);
	}
    }
    if ((rc = pcapng_close()) != 0)
	return REASON("pcapng_close: %d", rc);

    if ((why = open_past_headers(path, &f, &b)) != NULL)
	return why;
    for (i = 0; i < n; i++) {
	rc = read_block(f, &b, &why);
	if (rc != 1) {
	    fclose(f);
	    unlink(path);
	    return rc == 0 ? "EPB missing" : REASON("EPB: %s", why);
	}
	out[i] = ((uint64_t)get_u32(&b.body[4]) << 32) | get_u32(&b.body[8]);
    }
    fclose(f);
    unlink(path);
    return NULL;
}

static const char *
case_chip_timestamps(void)
{
    uint64_t            t[16];
    const char         *why;
    size_t              i;
    static struct ts_in chain[2000];

    /* Jitter: chip stamps 1 ms apart, host clocks 1 ms +- 300 us. */
    {
	const struct ts_in in[] = {
	    { 1, 1000,                 T0_NS },
	    { 1, 1000 + MS_UNITS,      T0_NS + MS_NS + 300000 },
	    { 1, 1000 + 2 * MS_UNITS,  T0_NS + 2 * MS_NS - 300000 },
	};

	if ((why = write_stamps("ts-jitter.pcapng", in, 3, t)) != NULL)
	    return why;
	if (t[0] != (uint64_t)T0_NS)
	    return REASON("anchor frame %" PRIu64 ", want its wall", t[0]);
	if (t[1] - t[0] != (uint64_t)MS_NS ||
	    t[2] - t[1] != (uint64_t)MS_NS)
	    return REASON("deltas %" PRIu64 " and %" PRIu64 " ns, want"
			  " exactly 1000000", t[1] - t[0], t[2] - t[1]);
    }

    /* Wrap: the 40-bit counter wraps between two frames 100 ms apart. */
    {
	const struct ts_in in[] = {
	    { 1, RX_WRAP - 10 * MS_UNITS, T0_NS },
	    { 1, 90 * MS_UNITS,           T0_NS + 100 * MS_NS + 50000 },
	};

	if ((why = write_stamps("ts-wrap.pcapng", in, 2, t)) != NULL)
	    return why;
	if (t[1] - t[0] != (uint64_t)(100 * MS_NS))
	    return REASON("across the wrap %" PRIu64 " ns, want 100000000",
			  t[1] - t[0]);
    }

    /* A gap over 1 s re-anchors: the second frame keeps its wall, where
     * its chip time would have given another (1495 ms after the first). */
    {
	const struct ts_in in[] = {
	    { 1, 5 * MS_UNITS,            T0_NS },
	    { 1, 10 * MS_UNITS,           T0_NS + 1500 * MS_NS },
	};

	if ((why = write_stamps("ts-gap.pcapng", in, 2, t)) != NULL)
	    return why;
	if (t[1] != (uint64_t)(T0_NS + 1500 * MS_NS))
	    return REASON("after a 1.5 s gap %" PRIu64 ", want its wall",
			  t[1]);
    }

    /* A drift beyond 2 ms re-anchors; one inside it does not. */
    {
	const struct ts_in in[] = {
	    { 1, 0,                       T0_NS },
	    { 1, 100 * MS_UNITS,          T0_NS + 100 * MS_NS + 1900000 },
	    { 1, 200 * MS_UNITS,          T0_NS + 200 * MS_NS + 2100000 },
	    { 1, 300 * MS_UNITS,          T0_NS + 300 * MS_NS + 2100000 },
	};

	if ((why = write_stamps("ts-drift.pcapng", in, 4, t)) != NULL)
	    return why;
	if (t[1] != (uint64_t)(T0_NS + 100 * MS_NS))
	    return REASON("1.9 ms off: %" PRIu64 ", want the chip's time",
			  t[1]);
	if (t[2] != (uint64_t)(T0_NS + 200 * MS_NS + 2100000))
	    return REASON("2.1 ms off: %" PRIu64 ", want the wall", t[2]);
	if (t[3] - t[2] != (uint64_t)(100 * MS_NS))
	    return REASON("after the re-anchor %" PRIu64 " ns, want"
			  " 100000000", t[3] - t[2]);
    }

    /* No metadata: the wall, and the anchor is dropped. The frame after
     * it anchors afresh on its own wall. */
    {
	const struct ts_in in[] = {
	    { 1, 0,                       T0_NS },
	    { 0, 0,                       T0_NS + 10 * MS_NS + 77 },
	    { 1, 20 * MS_UNITS,           T0_NS + 20 * MS_NS + 500000 },
	};

	if ((why = write_stamps("ts-nometa.pcapng", in, 3, t)) != NULL)
	    return why;
	if (t[1] != (uint64_t)(T0_NS + 10 * MS_NS + 77))
	    return REASON("without metadata %" PRIu64 ", want the wall",
			  t[1]);
	if (t[2] != (uint64_t)(T0_NS + 20 * MS_NS + 500000))
	    return REASON("after one without metadata %" PRIu64 ", want its"
			  " wall", t[2]);
    }

    /* A long chain, 5 ms apart, 20 ppm of crystal drift and 300 us of
     * jitter on the host clock: each timestamp stays within 2 ms of its
     * wall, and the chain crosses the wrap of the counter (10 s of chip
     * time per 2000 frames, from 8 s before the wrap). */
    for (i = 0; i < 2000; i++) {
	uint64_t units = RX_WRAP - 8000 * MS_UNITS + i * 5 * MS_UNITS;
	int64_t  ideal = (int64_t)i * 5 * MS_NS;

	chain[i].meta    = 1;
	chain[i].rx      = units & (RX_WRAP - 1u);
	chain[i].wall_ns = T0_NS + ideal + ideal / 50000
			   + ((int64_t)(i % 3) - 1) * 300000;
    }
    {
	static uint64_t tc[2000];
	int64_t         d;

	if ((why = write_stamps("ts-chain.pcapng", chain, 2000, tc)) != NULL)
	    return why;
	for (i = 0; i < 2000; i++) {
	    d = (int64_t)tc[i] - chain[i].wall_ns;
	    if (d > 2 * MS_NS || d < -2 * MS_NS)
		return REASON("frame %zu is %" PRId64 " ns from its wall",
			      i, d);
	}
	if (tc[1999] - tc[1] < (uint64_t)(1998 * 5 * MS_NS) - 1000 ||
	    tc[1999] - tc[1] > (uint64_t)(1998 * 5 * MS_NS) + 1000)
	    return REASON("chain span %" PRIu64 " ns, want 9990000000 from"
			  " the chip", tc[1999] - tc[1]);
    }

    /* A chip crystal 20 ppm faster than the host's, frames 1 ms apart:
     * the chip time gains 20 ns a frame on the wall, so after 100 000
     * frames it is 2 ms ahead and the bound forces a re-anchor, which
     * steps back. No timestamp is earlier than, or equal to, the one
     * before it. */
    {
	static struct ts_in fast[FAST_N];
	static uint64_t     tf[FAST_N];

	for (i = 0; i < FAST_N; i++) {
	    fast[i].meta    = 1;
	    fast[i].rx      = (i * (MS_UNITS + 1278)) & (RX_WRAP - 1u);
	    fast[i].wall_ns = T0_NS + (int64_t)i * MS_NS;
	}
	if ((why = write_stamps("ts-fast.pcapng", fast, FAST_N, tf)) != NULL)
	    return why;
	for (i = 1; i < FAST_N; i++) {
	    if (tf[i] <= tf[i - 1])
		return REASON("frame %zu at %" PRIu64 " ns is not after the"
			      " one before, %" PRIu64, i, tf[i], tf[i - 1]);
	}
    }
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 8. The note: a dissector's line, appended to the packet comment       */
/*----------------------------------------------------------------------*/

/* pcapng_write()'s second argument is where a dissector's one-line
 * reading of the frame goes. Three things have to hold and none of them
 * is obvious from the other cases: a note joins the radio metadata after
 * a bar rather than replacing it; a note on a frame with no metadata is a
 * readable comment all by itself, where it otherwise has only the UWBS
 * one; and a note too long for the buffer must leave the option's
 * length agreeing with what was actually written, because snprintf()
 * reports what it WOULD have written and counting that would run the
 * option past the end of the comment.
 */

/* Read the readable comment out of a file's single EPB, checking the
 * UWBS comment that ends the options on the way. Returns the readable
 * comment's length through @p len_out and points @p txt_out at its bytes
 * inside @p b; a frame with neither metadata nor a note has none, and
 * reports length 0 and a NULL @p txt_out. */
static const char *
read_epb_comment(const char *path, const struct capture_frame *fr,
		 struct block *b, const uint8_t **txt_out, size_t *len_out)
{
    FILE       *f;
    const char *why;
    struct opts o;
    int         rc;

    if ((why = open_past_headers(path, &f, b)) != NULL)
	return why;
    rc = read_block(f, b, &why);
    fclose(f);
    unlink(path);
    if (rc != 1)
	return rc == 0 ? "EPB missing" : REASON("EPB: %s", why);

    if ((why = walk_options(b, fr->length, &o)) != NULL)
	return why;
    if ((why = check_uwbs_comment(&o, fr)) != NULL)
	return why;

    *txt_out = NULL;
    *len_out = 0;
    if (o.n == 2) {
	*txt_out = o.txt[0];
	*len_out = o.len[0];
    } else if (o.n != 1) {
	return REASON("EPB carries %zu comments, want 1 or 2", o.n);
    }
    return NULL;
}

static const char *
case_epb_note(void)
{
    const char          *why;
    char                 path[256];
    struct capture_frame fr;
    struct block         b;
    const uint8_t       *txt;
    size_t               len;
    const char          *err;

    /* (a) metadata AND a note: the radio half, a bar, then the note. */
    test_path(path, sizeof(path), "epb-note-both.pcapng");
    frame_init(&fr, 4, 4);
    fr.flags = CAPTURE_F_METADATA;

    if ((why = write_one(path, 2000, &fr, "spank ftmbc round=3")) != NULL)
	return why;

    err = read_epb_comment(path, &fr, &b, &txt, &len);
    if (err != NULL)
	return err;
    if (len == 0)
	return "metadata plus a note produced no comment at all";
    {
	char     expected[256];
	size_t   elen = expected_comment(expected, sizeof(expected), &fr.meta);
	int      n    = snprintf(expected + elen, sizeof(expected) - elen,
				 " | spank ftmbc round=3");
	size_t   want = elen + (size_t)n;

	if (len != want)
	    return REASON("comment length %zu, want %zu", len, want);
	if (memcmp(txt, expected, want) != 0)
	    return REASON("comment '%.*s' != '%s'", (int)len,
			  (const char *)txt, expected);
    }

    /* (b) a note on a frame with NO metadata: the note alone as the
     * readable comment, where case 5 proved there is none without one. */
    test_path(path, sizeof(path), "epb-note-only.pcapng");
    frame_init(&fr, 4, 4);
    fr.flags = 0;

    if ((why = write_one(path, 2000, &fr, "bare note")) != NULL)
	return why;

    err = read_epb_comment(path, &fr, &b, &txt, &len);
    if (err != NULL)
	return err;
    if (len != strlen("bare note"))
	return REASON("note-only comment length %zu, want %zu",
		      len, strlen("bare note"));
    if (memcmp(txt, "bare note", len) != 0)
	return REASON("note-only comment '%.*s' != 'bare note'",
		      (int)len, (const char *)txt);

    /* (c) an empty note is not a note: no readable comment, as for NULL. */
    test_path(path, sizeof(path), "epb-note-empty.pcapng");
    frame_init(&fr, 4, 4);
    fr.flags = 0;

    if ((why = write_one(path, 2000, &fr, "")) != NULL)
	return why;

    err = read_epb_comment(path, &fr, &b, &txt, &len);
    if (err != NULL)
	return err;
    /* txt, not len: a zero-length readable comment and none at all both
     * give len 0, and they are not the same block. read_epb_comment()
     * leaves txt NULL only for the second: the UWBS comment alone. */
    if (txt != NULL)
	return REASON("an empty note produced a comment (%zu bytes)", len);

    /* (d) a note far longer than the comment buffer: whatever survives,
     * the option's length must describe bytes that are really there, and
     * the block must still walk (read_epb_comment() re-reads the block's
     * two total-length words, so a length past the end is caught there).
     */
    {
	char huge[1024];

	memset(huge, 'z', sizeof(huge) - 1);
	huge[sizeof(huge) - 1] = '\0';

	test_path(path, sizeof(path), "epb-note-huge.pcapng");
	frame_init(&fr, 4, 4);
	fr.flags = CAPTURE_F_METADATA;

	if ((why = write_one(path, 2000, &fr, huge)) != NULL)
	    return why;

	err = read_epb_comment(path, &fr, &b, &txt, &len);
	if (err != NULL)
	    return err;
	if (len == 0)
	    return "an overlong note produced no comment at all";
	if ((size_t)(txt - b.body) + len > b.body_len)
	    return REASON("comment option length %zu runs past the block"
			  " body (%zu bytes)", len, b.body_len);
	if (memchr(txt, '\0', len) != NULL)
	    return "comment option covers bytes past the string's end";
    }

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 7. A three-packet file, for tcpdump -r to read outside this program   */
/*----------------------------------------------------------------------*/

static const char *
case_three_packets(void)
{
    char                 path[256];
    struct capture_frame fr;
    FILE                *f;
    struct block         b;
    const char          *why;
    int                  rc, i;

    test_path(path, sizeof(path), "three.pcapng");

    rc = pcapng_open(path, 2000);
    if (rc != 0)
	return REASON("pcapng_open: %d", rc);

    frame_init(&fr, 30, 30);
    rc = pcapng_write(&fr, NULL);
    if (rc != 0)
	return REASON("pcapng_write #1: %d", rc);

    frame_init(&fr, 15, 15);
    fr.flags = CAPTURE_F_METADATA;
    fr.meta.rx_time         = 42;
    fr.meta.power_signal    = -75000;
    fr.meta.power_firstpath = -77500;
    fr.meta.clock_offset    = 100;
    fr.meta.clock_interval  = 1000000;
    rc = pcapng_write(&fr, NULL);
    if (rc != 0)
	return REASON("pcapng_write #2: %d", rc);

    /* the third is a frame that failed its CRC, so the file tcpdump -r
     * reads carries an epb_flags option too */
    frame_init(&fr, 127, 127);
    fr.flags = CAPTURE_F_BAD_FCS;
    rc = pcapng_write(&fr, NULL);
    if (rc != 0)
	return REASON("pcapng_write #3: %d", rc);

    rc = pcapng_close();
    if (rc != 0)
	return REASON("pcapng_close: %d", rc);

    if ((why = open_past_headers(path, &f, &b)) != NULL)
	return why;
    for (i = 0; i < 3; i++) {
	rc = read_block(f, &b, &why);
	if (rc != 1) {
	    fclose(f);
	    return rc == 0 ? REASON("EPB #%d missing", i + 1)
			    : REASON("EPB #%d: %s", i + 1, why);
	}
	if (b.type != 6) {
	    fclose(f);
	    return REASON("EPB #%d block_type 0x%08x", i + 1, b.type);
	}
    }
    rc = read_block(f, &b, &why);
    fclose(f);
    if (rc != 0)
	return "more than three packets in the three-packet file";

    /* Left on disk on purpose: gate 2 (tcpdump -r) is not this program's
     * to run on itself, and the printed path is what the caller needs
     * to run it. */
    printf("pcapng: three-packet file left at %s\n", path);

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 8. A pipe gets each block as it is written, not at close              */
/*----------------------------------------------------------------------*/

/* Everything readable on @p fd right now, which must be non-blocking:
 * the count of bytes read before the pipe ran dry or reached its end,
 * or -1 on a read error. */
static long
drain(int fd)
{
    uint8_t buf[4096];
    long    total = 0;
    ssize_t n;

    while ((n = read(fd, buf, sizeof(buf))) > 0)
	total += n;
    if (n < 0 && errno != EAGAIN)
	return -1;
    return total;
}

/* One frame written to @p path ("-" for stdout): how many bytes @p rfd
 * could read once pcapng_write() returned, into @p *before. The file is
 * closed again before this returns. NULL, or what failed. */
static const char *
pipe_write_one(const char *path, int rfd, long *before)
{
    struct capture_frame fr;
    int                  rc;

    if ((rc = pcapng_open(path, 2000)) != 0)
	return REASON("pcapng_open(%s): %d", path, rc);
    frame_init(&fr, 30, 30);
    if ((rc = pcapng_write(&fr, NULL)) != 0) {
	(void)pcapng_close();
	return REASON("pcapng_write(%s): %d", path, rc);
    }
    *before = drain(rfd);
    if ((rc = pcapng_close()) != 0)
	return REASON("pcapng_close(%s): %d", path, rc);
    return NULL;
}

/* A live reader of a pipe (wireshark -k -i -) sees nothing a writer
 * leaves in stdio's buffer, so every block must be in the pipe once
 * pcapng_write() returns, with nothing left over for close to deliver.
 * stdout is made a pipe under its FILE, as `-w - | wireshark` makes it,
 * so the FILE keeps the full buffering it chose for the run's log. */
static const char *
case_pipe_at_once(void)
{
    char        path[256];
    int         p[2], saved, rfd;
    long        before = -1, after;
    const char *why;

    if (fflush(stdout) != 0 || pipe(p) != 0)
	return "cannot set up a pipe";
    if (fcntl(p[0], F_SETFL, O_NONBLOCK) != 0 || (saved = dup(1)) < 0)
	return "cannot set up a pipe";
    if (dup2(p[1], 1) < 0)
	return "cannot put the pipe under stdout";
    close(p[1]);
    why = pipe_write_one("-", p[0], &before);
    (void)fflush(stdout);
    dup2(saved, 1);
    close(saved);
    after = drain(p[0]);
    close(p[0]);
    if (why != NULL)
	return why;
    if (before <= 0 || after != 0)
	return REASON("stdout pipe: %ld bytes after the write, %ld more"
		      " only at close", before, after);

    test_path(path, sizeof(path), "fifo");
    unlink(path);
    if (mkfifo(path, 0600) != 0)
	return REASON("mkfifo(%s) failed", path);
    rfd = open(path, O_RDONLY | O_NONBLOCK);
    if (rfd < 0) {
	unlink(path);
	return REASON("open(%s) failed", path);
    }
    before = -1;
    why = pipe_write_one(path, rfd, &before);
    after = drain(rfd);
    close(rfd);
    unlink(path);
    if (why != NULL)
	return why;
    if (before <= 0 || after != 0)
	return REASON("named pipe: %ld bytes after the write, %ld more"
		      " only at close", before, after);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* Plumbing                                                             */
/*----------------------------------------------------------------------*/

int
main(void)
{
    step("SHB and IDB, field by field",              case_shb_idb());
    step("EPB padding on a non-multiple-of-4 frame", case_epb_padding());
    step("EPB truncated: original_len > captured_len",
					     case_epb_truncated());
    step("EPB with metadata: one opt_comment",       case_epb_with_metadata());
    step("EPB without metadata: the UWBS comment only",case_epb_without_metadata());
    step("EPB of a bad-FCS frame: epb_flags bit 24 and fcs=bad",
					       case_epb_bad_fcs());
    step("comment sentinels: n/a for power and drift",
					     case_comment_sentinels());
    step("comment sentinel: n/a for an unknown carrier drift",
	 case_comment_drift_none());
    step("EPB timestamp: one 64-bit ns count, not two 32-bit halves",
					     case_epb_timestamp());
    step("EPB timestamp of a frame with metadata: the chip's time",
					     case_chip_timestamps());
    step("EPB note: a dissector line joins the comment",
					     case_epb_note());
    step("three-packet file for tcpdump -r",         case_three_packets());
    step("a block written to a pipe reaches it at once",
					     case_pipe_at_once());

    return failures == 0 ? 0 : 1;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
