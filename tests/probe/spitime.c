/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The spitime role (<dw1000/probe/spitime.h>) against port/emulation.
 *
 *  - THE LINES. A run emits its SPITIME banner, then one SPIOP line per
 *    operation, in the role's order, each with every sample kept, its
 *    median no less than its minimum, its P99 no less than its median,
 *    its maximum no less than its P99.
 *
 *  - THE OCTETS. Built with DW1000_PROBE_SPITIME_TEST_HOOK and the
 *    port's _dw1000_spi_send() and _dw1000_spi_recv() wrapped (the
 *    linker's --wrap), every transfer inside a timed call is counted,
 *    header and data: every sample of an operation puts on the bus the
 *    octets its line says. Single buffered, after one received frame,
 *    the line's octets are the table probe/DESIGN.md gives.
 *
 *  - THE BUFFERING. The same, double buffered, and with no frame
 *    received since the reset: the octets the driver's samples replace
 *    are not on the bus, and the hook still agrees with every line.
 *
 *  - THE CLOCKS. The empty line comes first, 0 octets. With the chip's
 *    clock the banner says `clock=chip clock_hz=-`, the octets are the
 *    same, and every sample, seen raw and net through the role's sample
 *    hook, is its raw time less the empty line's median, floored at 0;
 *    with the host's the same.
 *
 *  - THE COUNT. 0 and DW1000_PROBE_SPITIME_COUNT_MAX + 1 are refused,
 *    and so is a clock that is neither, nothing emitted.
 *
 *  - THE DIAGNOSTIC RUN. Every line carries the six metric keys after
 *    raw_p99_ns, `-` but in a diagnostic run (params.counters). This
 *    host has no counters: the banner says counters=0, and instructions
 *    and cycles are `-`. Built with DW1000_WITH_PROFILING_SPI, the bus
 *    time is a number on every line, no more than the line's time (the
 *    median plus the empty median), 0 for `empty`; and every timed call's
 *    transfers, as the driver's span saw them, are its accesses as the
 *    count saw them.
 *
 * The medium is a thread in this process, the stub of the other probe
 * tests' kind: it answers every send at once and delivers the frames the
 * test asks for, one per receiver start. The whole run is under
 * alarm(60).
 */

#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <unistd.h>

#include "dw1000/probe/spitime.h"

#include "dw1000/dw1000.h"
#include "dw1000/dw1000_send.h"
#include "dw1000/emulation.h"
#include "dw1000/osal.h"
#include "dw1000/probe/callbacks.h"
#include "dw1000/probe/osal.h"
#include "dw1000/probe/record.h"
#include "rsvc.h"

#define CHECK_REASON_MAX 512
#include "../common/check.h"
#include "../emulation/stub.h"

#if !DW1000_PROBE_SPITIME_TEST_HOOK
#error "the spitime test counts the octets through the role's hook"
#endif

#define ANTD       16436
#define COUNT      20
#define LINES_MAX  64
#define OPS_MAX    48

/* The operations, in the role's order, and their octets single
 * buffered after a frame received (probe/DESIGN.md). */
/* An operation the role counts live only (the event pass, irqmask): its
 * octets are the driver's count, '-' without it. */
#define LIVE UINT32_MAX

static const struct {
    const char *name;
    uint32_t    bytes;      /* LIVE: none from the source               */
    bool        pass;       /* on the host clock only, with frames      */
    bool        view;       /* a part of the pass: not the hook's octets */
    bool        raw;        /* a difference of two spans: net is raw    */
} want_ops[] = {
    { .name = "empty", .bytes = 0 },
    { .name = "finfo", .bytes = 5 },
    { .name = "rxread12", .bytes = 13 },
    { .name = "rxread36", .bytes = 37 },
    { .name = "rxread127", .bytes = 128 },
    { .name = "txwrite12", .bytes = 13 },
    { .name = "txwrite36", .bytes = 37 },
    { .name = "txwrite127", .bytes = 128 },
    { .name = "rxstamp", .bytes = 6 },
    { .name = "status", .bytes = 5 },
    { .name = "fctrl", .bytes = 5 },
    { .name = "txstart", .bytes = 2 },
    { .name = "dxstart", .bytes = 33 },
#if DW1000_WITH_EXTENDED_SEND
    /* DW1000_WITH_PROFILING reads SYS_TIME once more for the latency */
    { .name = "dxstamp", .bytes = 75 + (DW1000_WITH_PROFILING ? 6 : 0) },
    { .name = "dxstamp10", .bytes = 76 + (DW1000_WITH_PROFILING ? 6 : 0) },
#endif
    { .name = "rxstart", .bytes = 8 },
    { .name = "rxstart_nosync", .bytes = 3 },
    { .name = "drift", .bytes = 10 },
    { .name = "power", .bytes = 25 },
    { .name = "tempvbat", .bytes = 22 },
    { .name = "rxframe", .bytes = 115 },
    { .name = "txframe", .bytes = 44 },
    { .name = "irqmask", .bytes = LIVE },
    { .name = "txdone", .bytes = LIVE, .pass = true },
    { .name = "rxpass", .bytes = LIVE, .pass = true },
    { .name = "rxdriver", .bytes = LIVE,
      .pass = true, .view = true, .raw = true },
    { .name = "rxcb", .bytes = LIVE, .pass = true, .view = true },
    { .name = "rxpass_min", .bytes = LIVE, .pass = true },
    { .name = "rxdriver_min", .bytes = LIVE,
      .pass = true, .view = true, .raw = true },
    { .name = "rxcb_min", .bytes = LIVE, .pass = true, .view = true },
    { .name = "eof2cb_rx", .bytes = LIVE, .raw = true },
    { .name = "eof2cb_tx", .bytes = LIVE, .raw = true },
    { .name = "turnaround", .bytes = LIVE, .pass = true, .raw = true },
};
#define NOPS (sizeof(want_ops) / sizeof(want_ops[0]))

/* Frames enough for a whole run: one per receiver start. */
#define FRAMES 100000u


/*----------------------------------------------------------------------*/
/* The octets on the bus                                                */
/*----------------------------------------------------------------------*/

void __real__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __real__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void _dw1000_probe_spitime_hook(const char *op, bool begin);
void _dw1000_probe_spitime_sample(const char *op, uint32_t raw_ns,
				  uint32_t net_ns);
void _dw1000_probe_spitime_span(const char *op, uint32_t transfers,
				uint32_t accesses);

static bool     in_sample;
static uint32_t on_bus;
static uint32_t on_bus_acc;     /* accesses, as the transfers count them */

/* Per operation: the samples the hook saw, the octets and accesses of the
 * first, and whether a later one differed. */
struct hooked {
    const char *name;
    uint32_t    samples;
    uint32_t    bytes;
    uint32_t    accesses;
    bool        varied;
};
static struct hooked hooked[OPS_MAX];
static unsigned nhooked;

void
__wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    if (in_sample) {
	on_bus += (uint32_t)(hdrlen + datalen);
	on_bus_acc++;
    }
    __real__dw1000_spi_send(spi, hdr, hdrlen, data, datalen);
}

void
__wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    if (in_sample) {
	on_bus += (uint32_t)(hdrlen + datalen);
	on_bus_acc++;
    }
    __real__dw1000_spi_recv(spi, hdr, hdrlen, data, datalen);
}

void
_dw1000_probe_spitime_hook(const char *op, bool begin)
{
    unsigned i;

    if (begin) {
	on_bus     = 0;
	on_bus_acc = 0;
	in_sample  = true;
	return;
    }
    in_sample = false;
    for (i = 0; i < nhooked; i++)
	if (strcmp(hooked[i].name, op) == 0)
	    break;
    if (i == nhooked) {
	if (nhooked == OPS_MAX)
	    return;
	hooked[nhooked++] = (struct hooked){ .name = op, .bytes = on_bus,
					     .accesses = on_bus_acc };
    }
    if (hooked[i].samples != 0 &&
	(hooked[i].bytes != on_bus || hooked[i].accesses != on_bus_acc))
	hooked[i].varied = true;
    hooked[i].samples++;
}

/* Every sample kept, before and after the empty median is taken off. */
struct sample {
    const char *op;
    uint32_t    raw, net;
};
static struct sample samples[OPS_MAX * COUNT];
static unsigned      nsamples;

void
_dw1000_probe_spitime_sample(const char *op, uint32_t raw_ns, uint32_t net_ns)
{
    if (nsamples < sizeof(samples) / sizeof(samples[0]))
	samples[nsamples++] = (struct sample){ op, raw_ns, net_ns };
}

/* Every timed call of a diagnostic run, with the SPI span and the count:
 * how many, and the first whose span disagreed with its count. */
static unsigned spans, spans_bad;
static char     span_bad[128];

void
_dw1000_probe_spitime_span(const char *op, uint32_t transfers,
			   uint32_t accesses)
{
    spans++;
    if (transfers != accesses && spans_bad++ == 0)
	snprintf(span_bad, sizeof(span_bad), "%s: %" PRIu32 " transfers in"
		 " the span, %" PRIu32 " accesses counted", op, transfers,
		 accesses);
}


/*----------------------------------------------------------------------*/
/* The stub medium                                                      */
/*----------------------------------------------------------------------*/

struct stub {
    int             fd;
    pthread_mutex_t lock;
    unsigned        sent;       /* frames on the air                  */
    unsigned        deliver;    /* frames left, one per receiver start */
    unsigned        skip;       /* receiver starts to pass over first  */
    unsigned        bad_every;  /* every this many frames, a bad CRC
                                   (0: every frame good)              */
    unsigned        delivered;  /* frames delivered                    */
    bool            future;     /* stamp a frame's RMARKER 9 ms ahead  */
    unsigned        mute_every; /* every this many sends, no completion
                                   (0: every send completes)          */
};

static struct stub stub;

static void
stub_tx(struct stub *s, const struct sockaddr_un *peer, socklen_t peerlen,
	uint64_t id, const struct dw1000_driver_iopkt *in)
{
    struct dw1000_driver_iopkt out;

    pthread_mutex_lock(&s->lock);
    s->sent++;
    const bool mute = s->mute_every != 0 && s->sent % s->mute_every == 0;
    pthread_mutex_unlock(&s->lock);
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);
    if (mute)
	return;

    memset(&out, 0, sizeof(out));
    out.drvid             = in->drvid;
    out.type              = DW1000_RSVC_TX_DONE;
    /* The send's RMARKER a millisecond back, as for a frame received */
    out.tx_done.timestamp = (DW1000_CLOCK_ROUNDUP(dw1000_emulation_clock())
			     - DW1000_USEC_TO_CLOCK(1000)
			     + in->tx.antenna_delay) &
			    ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    out.tx_done.seq       = in->tx.seq;
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &out,
	      offsetof(struct dw1000_driver_iopkt, tx_done.seq) +
	      sizeof(out.tx_done.seq));
}

static void
stub_rx_config(struct stub *s, const struct sockaddr_un *peer,
	       socklen_t peerlen, uint64_t id)
{
    struct dw1000_driver_iopkt out;
    bool deliver;

    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

    pthread_mutex_lock(&s->lock);
    if (s->skip > 0) {
	s->skip--;
	deliver = false;
    } else {
	deliver = s->deliver > 0;
	if (deliver)
	    s->deliver--;
    }
    pthread_mutex_unlock(&s->lock);
    if (!deliver)
	return;

    /* A 36-octet frame, CRC included, once the receiver is up. */
    dw1000_sleep(1000);
    memset(&out, 0, sizeof(out));
    out.type         = DW1000_RSVC_RX;
    /* The RMARKER a millisecond back: the role's end-of-frame latency
     * then reads about that, less the frame's air after it. */
    pthread_mutex_lock(&s->lock);
    const bool future = s->future;
    pthread_mutex_unlock(&s->lock);
    out.rx.timestamp = (DW1000_CLOCK_ROUNDUP(dw1000_emulation_clock()) +
			(future ? DW1000_USEC_TO_CLOCK(9000)
				: -DW1000_USEC_TO_CLOCK(1000))) &
		       ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    for (size_t i = 0; i < DW1000_PROBE_SPITIME_FRAME_LEN - 2; i++)
	out.rx.frame[i] = (uint8_t)(0xA0 + i);
    uint16_t crc = crc16_ccitt(out.rx.frame,
			       DW1000_PROBE_SPITIME_FRAME_LEN - 2);
    pthread_mutex_lock(&s->lock);
    s->delivered++;
    if (s->bad_every != 0 && s->delivered % s->bad_every == 0)
	crc ^= 0xffff;
    pthread_mutex_unlock(&s->lock);
    out.rx.frame[DW1000_PROBE_SPITIME_FRAME_LEN - 2] = (uint8_t)crc;
    out.rx.frame[DW1000_PROBE_SPITIME_FRAME_LEN - 1] = (uint8_t)(crc >> 8);
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0, RSVC_HDR_FLG_INTERRUPT,
	      &out, offsetof(struct dw1000_driver_iopkt, rx.frame) +
	      DW1000_PROBE_SPITIME_FRAME_LEN);
}

static void *
stub_medium(void *args)
{
    struct stub *s = args;

    for (;;) {
	uint8_t buf[sizeof(struct rsvc_inhdr) + RSVC_DATA_MAXLEN];
	struct sockaddr_un peer;
	socklen_t peerlen = sizeof(peer);
	struct rsvc_inhdr hdr;
	struct dw1000_driver_iopkt in;
	ssize_t n;

	n = recvfrom(s->fd, buf, sizeof(buf), 0,
		     (struct sockaddr *)&peer, &peerlen);
	if (n < (ssize_t)sizeof(hdr))
	    break;
	memcpy(&hdr, buf, sizeof(hdr));

	if (hdr.type == RSVC_CLOSE) {
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	    break;
	}
	if (hdr.type != RSVC_UWB_IO) {
	    /* Every request is answered: silence is a five-second stall. */
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	    continue;
	}

	const size_t paylen = (size_t)n - sizeof(hdr);
	memset(&in, 0, sizeof(in));
	memcpy(&in, buf + sizeof(hdr), paylen < sizeof(in) ? paylen : sizeof(in));
	if (in.type == DW1000_RSVC_TX)
	    stub_tx(s, &peer, peerlen, hdr.id, &in);
	else if (in.type == DW1000_RSVC_RX_CONFIG)
	    stub_rx_config(s, &peer, peerlen, hdr.id);
	else
	    stub_send(s->fd, &peer, peerlen, RSVC_UWB_IO, hdr.id, -1, 0,
		      NULL, 0);
    }
    return NULL;
}


/*----------------------------------------------------------------------*/
/* The lines                                                            */
/*----------------------------------------------------------------------*/

static char     lines[LINES_MAX][DW1000_PROBE_RECORD_MAX];
static unsigned nlines;

static void
collect(const char *line)
{
    if (nlines < LINES_MAX)
	snprintf(lines[nlines++], sizeof(lines[0]), "%s", line);
}

/* The value of " key=" in @p line, as a number; false when absent or not
 * a number. */
static bool
field_u64(const char *line, const char *key, uint64_t *v)
{
    char pat[32];
    const char *p;
    char *end;

    snprintf(pat, sizeof(pat), " %s=", key);
    if ((p = strstr(line, pat)) == NULL)
	return false;
    p += strlen(pat);
    *v = strtoull(p, &end, 10);
    return end != p && (*end == ' ' || *end == '\0');
}


/*----------------------------------------------------------------------*/
/* The steps                                                            */
/*----------------------------------------------------------------------*/

static dw1000_t dw;
static struct dw1000_emulation *emulation;

static struct dw1000_probe_spitime_params params = {
    .count = COUNT, .app = "test", .frame_wait_us = 300000,
    .opt = "-O2", .governor = "test",
};

static struct dw1000_probe_spitime_result result;

/* A run, its lines collected and printed, the hook's counts fresh. */
static void
run(void)
{
    nlines    = 0;
    nhooked   = 0;
    nsamples  = 0;
    spans     = 0;
    spans_bad = 0;
    result    = dw1000_probe_spitime_run(&dw, &params, "node", collect);
    for (unsigned i = 0; i < nlines; i++)
	printf("%s\n", lines[i]);
}

static const char *check_net(void);
static const char *check_eof(void);
static uint64_t line_field(const char *op, const char *key);

/* Whether the last run has a line for want_ops[@p i]: the pass
 * operations take the host clock only. */
static bool
op_ran(unsigned i)
{
    return !(want_ops[i].pass &&
	     params.clock == DW1000_PROBE_SPITIME_CLOCK_CHIP);
}

/* How many operations the last run timed. */
static unsigned
ops_ran(void)
{
    unsigned n = 0;

    for (unsigned i = 0; i < NOPS; i++)
	n += op_ran(i);
    return n;
}

/* The counted octets and accesses on line @p l: with
 * DW1000_WITH_SPI_COUNT, src=bus and no mismatch, and but for a part of
 * the pass (@p view) the accesses the bus saw; the model equal to the
 * octets, or '-' for an operation the model does not follow (@p live).
 * Without the count, src=source, nothing counted, and a live
 * operation's octets '-'. */
static const char *
check_counted(const char *l, const struct hooked *h, bool live, bool view)
{
#if DW1000_WITH_SPI_COUNT
    uint64_t acc, model, mm, bytes;

    if (strstr(l, " src=bus ") == NULL || !field_u64(l, "accesses", &acc) ||
	!field_u64(l, "mismatch", &mm) || !field_u64(l, "bytes", &bytes) ||
	(live ? strstr(l, " model=- ") == NULL
	      : !field_u64(l, "model", &model)))
	return REASON("counted fields: %s", l);
    if ((!view && acc != h->accesses) || (!live && model != bytes) ||
	mm != 0)
	return REASON("%s: %" PRIu64 " accesses (bus %" PRIu32 "), %"
		      PRIu64 " octets, %" PRIu64 " mismatched: %s",
		      h->name, acc, h->accesses, bytes, mm, l);
#else
    (void)h;
    (void)view;
    if (strstr(l, " accesses=- src=source model=- mismatch=- ") == NULL ||
	(live && strstr(l, " bytes=- ") == NULL))
	return REASON("computed fields: %s", l);
#endif
    return NULL;
}

/* Whether the last run's lines carry the bus time: a diagnostic run of a
 * build with the SPI span. */
static bool
bus_timed(void)
{
    return params.counters && DW1000_WITH_PROFILING_SPI;
}

/* The six metric keys of line @p l, in their place after raw_p99_ns and
 * before node: instructions and cycles `-` (no counters on this host),
 * the bus time `-` unless bus_timed(), and then a number no more than
 * the line's time, @p med plus the empty median, and 0 for @p empty. */
static const char *
check_extras(const char *l, bool empty, uint64_t med)
{
    static const char *const keys[] = {
	"instr_median", "instr_p99", "cycles_median", "cycles_p99",
	"bus_median_ns", "bus_p99_ns",
    };
    const char *at = strstr(l, " raw_p99_ns=");
    uint64_t bus[2] = { 0, 0 };

    for (unsigned k = 0; k < 6; k++) {
	char pat[32];
	const char *p;

	snprintf(pat, sizeof(pat), " %s=", keys[k]);
	if (at == NULL || (p = strstr(l, pat)) == NULL || p < at)
	    return REASON("%s missing or out of place: %s", keys[k], l);
	at = p;
	if (k >= 4 && bus_timed()) {
	    if (!field_u64(l, keys[k], &bus[k - 4]))
		return REASON("%s not a number: %s", keys[k], l);
	} else if (strncmp(p + strlen(pat), "- ", 2) != 0) {
	    return REASON("%s not '-': %s", keys[k], l);
	}
    }
    if (strstr(at, " node=") == NULL)
	return REASON("metrics after node: %s", l);
    if (!bus_timed())
	return NULL;
    const uint64_t empty_med = line_field("empty", "median_ns");
    if (empty ? bus[0] != 0 || bus[1] != 0 : bus[0] > med + empty_med)
	return REASON("bus %" PRIu64 "/%" PRIu64 " ns against a median of %"
		      PRIu64 " + %" PRIu64 " ns: %s", bus[0], bus[1], med,
		      empty_med, l);
    return NULL;
}

/* Every timed call's transfers, as the driver's span saw them, its
 * accesses as the count did: with the span and the count, in a
 * diagnostic run, one check per call the hook saw. */
static const char *
check_spans(void)
{
#if DW1000_WITH_PROFILING_SPI && DW1000_WITH_SPI_COUNT
    unsigned calls = 0;

    for (unsigned i = 0; i < nhooked; i++)
	calls += hooked[i].samples;
    if (!params.counters)
	return spans == 0 ? NULL : REASON("%u spans in a headline run", spans);
    if (spans != calls || spans_bad != 0)
	return REASON("%u spans for %u calls, %u apart%s%s", spans, calls,
		      spans_bad, spans_bad ? ": " : "", span_bad);
#endif
    return NULL;
}

/* The lines of the last run against the hook: every operation that ran,
 * in order, every sample kept and on the bus as its line says. */
static const char *
check_run(void)
{
    char head[DW1000_PROBE_RECORD_MAX];
    const char *why;
    const unsigned nops = ops_ran();

    if (result.failed || result.ops != nops ||
	result.kept != nops * COUNT || result.dropped != 0)
	return REASON("failed %d, %" PRIu32 " ops, %" PRIu32 " kept, %"
		      PRIu32 " dropped", (int)result.failed, result.ops,
		      result.kept, result.dropped);
    if (nlines != nops + 1)
	return REASON("%u lines, want %u", nlines, nops + 1);
    const bool chip = params.clock == DW1000_PROBE_SPITIME_CLOCK_CHIP;
    /* This host has no counters: counters=0, asked for or not. */
    snprintf(head, sizeof(head), "SPITIME count=%d clock=%s clock_hz=%s "
	     "clock_kind=elapsed frame=%d opt=-O2 sched=- governor=test"
	     " counters=0 driver=",
	     COUNT, chip ? "chip" : "host", chip ? "-" : "1000000000",
	     result.framed ? 1 : 0);
    if (strncmp(lines[0], head, strlen(head)) != 0 ||
	strstr(lines[0], " app=test firmware=- node=node role=spitime"
	       " run=-") == NULL)
	return REASON("banner: %s", lines[0]);
    if (nhooked != nops)
	return REASON("the hook saw %u operations, want %u", nhooked, nops);

    for (unsigned i = 0, k = 0; i < NOPS; i++) {
	if (!op_ran(i))
	    continue;

	const char *l = lines[k + 1];
	const struct hooked *h = &hooked[k++];
	const bool live = want_ops[i].bytes == LIVE;
	char op[48];
	uint64_t bytes = 0, count, med, p99, min, max, rmed, rp99;

	snprintf(op, sizeof(op), "SPIOP op=%s path=0 paths=1 ",
		 want_ops[i].name);
	if (strncmp(l, op, strlen(op)) != 0 ||
	    strstr(l, " node=node role=spitime run=-") == NULL ||
	    (!field_u64(l, "bytes", &bytes) &&
	     (DW1000_WITH_SPI_COUNT || !live)) ||
	    !field_u64(l, "count", &count) ||
	    !field_u64(l, "median_ns", &med) || !field_u64(l, "p99_ns", &p99) ||
	    !field_u64(l, "min_ns", &min) || !field_u64(l, "max_ns", &max) ||
	    !field_u64(l, "raw_median_ns", &rmed) ||
	    !field_u64(l, "raw_p99_ns", &rp99) ||
	    strstr(l, " outcome=ok ") == NULL ||
	    strstr(l, " refused=0 ") == NULL)
	    return REASON("line %u: %s", k, l);
	if (count != COUNT || min > med || med > p99 || p99 > max ||
	    rmed < med || rp99 < p99)
	    return REASON("count or order: %s", l);
	/* The hook sees the whole call, a pass's view a part of it; and a
	 * live operation's octets only with the count. */
	if (strcmp(h->name, want_ops[i].name) != 0 ||
	    h->samples != COUNT || h->varied ||
	    (!want_ops[i].view && (DW1000_WITH_SPI_COUNT || !live) &&
	     h->bytes != bytes))
	    return REASON("%s: the hook saw %s, %" PRIu32 " samples of %"
			  PRIu32 " octets%s; the line says %" PRIu64,
			  want_ops[i].name, h->name, h->samples, h->bytes,
			  h->varied ? ", varying" : "", bytes);
	if ((why = check_counted(l, h, live, want_ops[i].view)) != NULL)
	    return why;
	if ((why = check_extras(l, strcmp(want_ops[i].name, "empty") == 0,
				med)) != NULL)
	    return why;
    }
    if ((why = check_spans()) != NULL)
	return why;
    if ((why = check_eof()) != NULL)
	return why;
    if (result.mismatched != 0)
	return REASON("%" PRIu32 " samples mismatched", result.mismatched);
    return check_net();
}

/* The stub stamps a frame's RMARKER, received or sent, 1 ms back: the
 * end-of-frame latencies read at least that less the air after the
 * RMARKER (the 36-octet frame's PHY header and data), never less, and
 * well under a second. */
static const char *
check_eof(void)
{
    const char *ops[] = { "eof2cb_rx", "eof2cb_tx" };
    const uint64_t air = dw1000_tx_get_frame_airtime(&dw,
			     DW1000_PROBE_SPITIME_FRAME_LEN) -
			 dw1000_tx_get_preamble_airtime(&dw);
    const uint64_t floor_ns = 1000000 - air * 10000 / 638976;

    for (unsigned k = 0; k < 2; k++) {
	const uint64_t min = line_field(ops[k], "min_ns");
	const uint64_t med = line_field(ops[k], "median_ns");

	if (min + 1 < floor_ns || med > 100000000)
	    return REASON("%s: min %" PRIu64 " ns, median %" PRIu64
			  " ns, want at least %" PRIu64, ops[k], min, med,
			  floor_ns);
    }
    return NULL;
}

/* The value of @p key on the line of @p op; 0 when absent. */
static uint64_t
line_field(const char *op, const char *key)
{
    char pat[48];
    uint64_t v = 0;

    snprintf(pat, sizeof(pat), "SPIOP op=%s ", op);
    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], pat, strlen(pat)) == 0 &&
	    field_u64(lines[i], key, &v))
	    return v;
    return 0;
}

/* Whether @p op is a difference of two spans, net the same as raw. */
static bool
op_raw(const char *op)
{
    for (unsigned i = 0; i < NOPS; i++)
	if (strcmp(want_ops[i].name, op) == 0)
	    return want_ops[i].raw;
    return false;
}

/* Every sample kept against its raw time: net of the empty line's
 * median, floored at 0, but for `empty`'s own and a difference of two
 * spans, with either clock. */
static const char *
check_net(void)
{
    const uint64_t empty = line_field("empty", "median_ns");

    if (nsamples != ops_ran() * COUNT)
	return REASON("%u samples seen, want %u", nsamples, ops_ran() * COUNT);
    for (unsigned i = 0; i < nsamples; i++) {
	const struct sample *x = &samples[i];
	const uint64_t off = strcmp(x->op, "empty") != 0 && !op_raw(x->op)
			     ? empty : 0;
	const uint64_t want = x->raw > off ? x->raw - off : 0;

	if (x->net != want)
	    return REASON("%s: raw %" PRIu32 " ns, net %" PRIu32 ", want %"
			  PRIu64 " (empty median %" PRIu64 ")", x->op, x->raw,
			  x->net, want, empty);
    }
    return NULL;
}

/* The line's octets of @p op. */
static uint64_t
line_bytes(const char *op)
{
    char pat[48];
    uint64_t b = 0;

    snprintf(pat, sizeof(pat), "SPIOP op=%s ", op);
    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], pat, strlen(pat)) == 0 &&
	    field_u64(lines[i], "bytes", &b))
	    return b;
    return 0;
}

/* @p n frames from the stub, one per receiver start, from the run's
 * first, the one the role makes before its operations, on: each with a
 * preamble count that leaves a power estimate (a plan of zeros leaves
 * none). The role, not the test, receives them: one before the
 * operations, and one per reception pass. */
static const char *
receive_frames(unsigned n)
{
    const struct dw1000_emulation_rx_plan plan = {
	.diag = { .rxpacc = 120, .rxpacc_nosat = 110, .fp_index = 740,
		  .fp_ampl1 = 9000, .fp_ampl2 = 8000, .fp_ampl3 = 7000,
		  .std_noise = 40, .cir_pwr = 1500 },
    };

    dw1000_emulation_rx_default(emulation, &plan);
    pthread_mutex_lock(&stub.lock);
    stub.deliver = n;
    stub.skip    = 0;
    pthread_mutex_unlock(&stub.lock);
    return NULL;
}

/* Whether the banner says @p framed. */
static const char *
banner_frame(bool framed)
{
    const char *want = framed ? " frame=1 " : " frame=0 ";

    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], "SPITIME ", 8) == 0)
	    return strstr(lines[i], want) != NULL && result.framed == framed
		? NULL : REASON("banner, want%s: %s", want, lines[i]);
    return "no SPITIME banner";
}

static const char *
step_count_refused(void)
{
    struct dw1000_probe_spitime_params p = params;

    for (int k = 0; k < 3; k++) {
	p.count = k == 0 ? 0 : k == 1 ? DW1000_PROBE_SPITIME_COUNT_MAX + 1 : 1;
	p.clock = k == 2 ? (enum dw1000_probe_spitime_clock)7
			 : DW1000_PROBE_SPITIME_CLOCK_HOST;
	nlines = 0;
	const struct dw1000_probe_spitime_result r =
	    dw1000_probe_spitime_run(&dw, &p, "node", collect);
	if (!r.failed || nlines != 0)
	    return REASON("count %" PRIu32 " clock %d taken, %u lines",
			  p.count, (int)p.clock, nlines);
    }
    return NULL;
}

/* No frame since the reset: the power estimate stops at its count. */
/* The reception pass, counted: rx_ok's part and the driver's add up
 * to the whole, with either read-out, and the minimal read-out is the
 * frame, its RMARKER time and @p rearm, the re-arm rx_ok makes single
 * buffered. */
#define B_RX_START 8u
static const char *
check_views(uint32_t rearm)
{
#if DW1000_WITH_SPI_COUNT
    const char *sfx[] = { "", "_min" };

    for (unsigned k = 0; k < 2; k++) {
	char pass[24], drv[24], cb[24];

	snprintf(pass, sizeof(pass), "rxpass%s", sfx[k]);
	snprintf(drv, sizeof(drv), "rxdriver%s", sfx[k]);
	snprintf(cb, sizeof(cb), "rxcb%s", sfx[k]);
	if (line_bytes(drv) + line_bytes(cb) != line_bytes(pass))
	    return REASON("%s %" PRIu64 " + %s %" PRIu64 " != %s %" PRIu64,
			  drv, line_bytes(drv), cb, line_bytes(cb), pass,
			  line_bytes(pass));
    }
    if (line_bytes("rxcb_min") != 37 + 6 + rearm)
	return REASON("rxcb_min %" PRIu64 ", want %" PRIu32,
		      line_bytes("rxcb_min"), 37 + 6 + rearm);
#else
    (void)rearm;
#endif
    return NULL;
}

static const char *
step_no_frame(void)
{
    const char *why;

    /* No frame before power and rxframe: the stub passes over the
     * frame wait's start and rxstart's and rxstart_nosync's, then
     * feeds the reception passes. */
    receive_frames(FRAMES);
    pthread_mutex_lock(&stub.lock);
    stub.skip = 1 + 2 * COUNT;
    pthread_mutex_unlock(&stub.lock);
    run();
    if ((why = check_run()) != NULL || (why = banner_frame(false)) != NULL)
	return why;
    if (line_bytes("power") != 9 || line_bytes("rxframe") != 99)
	return REASON("power %" PRIu64 ", rxframe %" PRIu64 ", want 9, 99",
		      line_bytes("power"), line_bytes("rxframe"));
    return NULL;
}

/* After a frame, single buffered: the table, and the immediate sends
 * the only frames on the air. */
static const char *
step_table(void)
{
    const char *why;
    unsigned sent;

    if ((why = receive_frames(FRAMES)) != NULL)
	return why;
    pthread_mutex_lock(&stub.lock);
    stub.sent = 0;
    pthread_mutex_unlock(&stub.lock);
    run();
    if ((why = check_run()) != NULL || (why = banner_frame(true)) != NULL)
	return why;
    for (unsigned i = 0; i < NOPS; i++)
	if (want_ops[i].bytes != LIVE &&
	    line_bytes(want_ops[i].name) != want_ops[i].bytes)
	    return REASON("%s: %" PRIu64 " octets, want %" PRIu32,
			  want_ops[i].name, line_bytes(want_ops[i].name),
			  want_ops[i].bytes);
    pthread_mutex_lock(&stub.lock);
    sent = stub.sent;
    pthread_mutex_unlock(&stub.lock);
    if (sent != 4 * COUNT)
	return REASON("%u frames on the air, want %d (txstart, txframe, "
		      "txdone, eof2cb_tx)", sent, 4 * COUNT);
    if ((why = check_views(B_RX_START)) != NULL)
	return why;
    return NULL;
}

/* The chip's clock, single buffered after a frame: the same lines and
 * octets, the banner saying so, every sample net of the empty median. */
static const char *
step_chip(void)
{
    const char *why;

    if ((why = receive_frames(FRAMES)) != NULL)
	return why;
    params.clock = DW1000_PROBE_SPITIME_CLOCK_CHIP;
    run();
    why = check_run();
    if (why == NULL)
	why = banner_frame(true);
    params.clock = DW1000_PROBE_SPITIME_CLOCK_HOST;
    if (why != NULL)
	return why;
    for (unsigned i = 0; i < NOPS; i++)
	if (want_ops[i].bytes != LIVE &&
	    line_bytes(want_ops[i].name) != want_ops[i].bytes)
	    return REASON("%s: %" PRIu64 " octets, want %" PRIu32,
			  want_ops[i].name, line_bytes(want_ops[i].name),
			  want_ops[i].bytes);
    return NULL;
}

/* Every other send left without its completion: txstart and txframe each
 * take two paths, the completed sends (outcome=ok) and the ones taken back
 * (outcome=unfinished), one line each, the most taken first, their counts
 * the run's. */
static const char *
step_unfinished(void)
{
    const char *why = NULL;
    const char *ops[] = { "txstart", "txframe" };

    if ((why = receive_frames(FRAMES)) != NULL)
	return why;
    pthread_mutex_lock(&stub.lock);
    stub.mute_every = 2;
    stub.sent       = 0;
    pthread_mutex_unlock(&stub.lock);
    /* A muted send's pass waits for nothing: 20 ms, not the 1 s default */
    params.event_wait_us = 20000;
    run();
    params.event_wait_us = 0;
    pthread_mutex_lock(&stub.lock);
    stub.mute_every = 0;
    pthread_mutex_unlock(&stub.lock);

    for (unsigned k = 0; k < 2 && why == NULL; k++) {
	char     pat[48];
	uint64_t total = 0, last = UINT64_MAX;
	unsigned seen = 0, ok = 0, unfinished = 0;

	snprintf(pat, sizeof(pat), "SPIOP op=%s path=", ops[k]);
	for (unsigned i = 0; i < nlines; i++) {
	    uint64_t path, count;

	    if (strncmp(lines[i], pat, strlen(pat)) != 0)
		continue;
	    if (!field_u64(lines[i], "path", &path) || path != seen ||
		strstr(lines[i], " paths=2 ") == NULL ||
		!field_u64(lines[i], "count", &count) || count > last)
		return REASON("line: %s", lines[i]);
	    ok         += strstr(lines[i], " outcome=ok ") != NULL;
	    unfinished += strstr(lines[i], " outcome=unfinished ") != NULL;
	    total      += count;
	    last        = count;
	    seen++;
	}
	if (seen != 2 || ok != 1 || unfinished != 1 || total != COUNT)
	    why = REASON("%s: %u lines, %u ok, %u unfinished, %" PRIu64
			 " samples", ops[k], seen, ok, unfinished, total);
    }
    return why;
}

/* A diagnostic run, single buffered after a frame: the same lines, the
 * banner's counters=0, and the metrics check_extras() and check_spans()
 * want. */
static const char *
step_diagnostic(void)
{
    const char *why;

    if ((why = receive_frames(FRAMES)) != NULL)
	return why;
    params.counters = true;
    run();
    why = check_run();
    if (why == NULL)
	why = banner_frame(true);
    params.counters = false;
    return why;
}

/* Every other frame with a bad CRC: the passes that took an error rather
 * than a frame are a path of their own, outcome=other, and keep the
 * pass's time on the run's clock: an eof2cb_rx line of them reads what a
 * reception pass of the same kind does, not a 64th of it. */
static const char *
step_badcrc(void)
{
    const char *why = NULL;
    char pass_o[48], eof_o[48];
    uint64_t pass_raw = 0, eof_raw = 0;

    receive_frames(FRAMES);
    pthread_mutex_lock(&stub.lock);
    stub.bad_every = 2;
    stub.delivered = 0;
    pthread_mutex_unlock(&stub.lock);
    run();
    pthread_mutex_lock(&stub.lock);
    stub.bad_every = 0;
    pthread_mutex_unlock(&stub.lock);

    snprintf(pass_o, sizeof(pass_o), "SPIOP op=rxpass_min path=");
    snprintf(eof_o, sizeof(eof_o), "SPIOP op=eof2cb_rx path=");
    for (unsigned i = 0; i < nlines; i++) {
	const bool other = strstr(lines[i], " outcome=other ") != NULL;

	if (other && strncmp(lines[i], pass_o, strlen(pass_o)) == 0)
	    (void)field_u64(lines[i], "raw_median_ns", &pass_raw);
	if (other && strncmp(lines[i], eof_o, strlen(eof_o)) == 0)
	    (void)field_u64(lines[i], "raw_median_ns", &eof_raw);
    }
    if (pass_raw == 0 || eof_raw == 0)
	why = REASON("no outcome=other line: rxpass_min %" PRIu64
		     ", eof2cb_rx %" PRIu64, pass_raw, eof_raw);
    else if (eof_raw * 8 < pass_raw)
	why = REASON("eof2cb_rx outcome=other reads %" PRIu64 " ns, an"
		     " error pass %" PRIu64 " ns", eof_raw, pass_raw);
    return why;
}

/* Frames stamped ahead of the chip's clock: an end-of-frame latency that
 * does not hold is outcome other and keeps its pass's time, never 0. */
static const char *
step_future(void)
{
    const char *pat = "SPIOP op=eof2cb_rx path=";
    uint64_t med = 0;

    receive_frames(FRAMES);
    pthread_mutex_lock(&stub.lock);
    stub.future = true;
    pthread_mutex_unlock(&stub.lock);
    run();
    pthread_mutex_lock(&stub.lock);
    stub.future = false;
    pthread_mutex_unlock(&stub.lock);
    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], pat, strlen(pat)) == 0 &&
	    strstr(lines[i], " outcome=other ") != NULL)
	    (void)field_u64(lines[i], "raw_median_ns", &med);
    return med != 0 ? NULL
		    : REASON("eof2cb_rx: no outcome=other line, or one at 0 ns");
}

/* No sender: each reception pass gives up after three waits for nothing,
 * its samples all refused, and the run ends at once. */
static const char *
step_nosender(void)
{
    const char *rx_ops[] = {
	"rxpass", "rxdriver", "rxcb", "rxpass_min", "rxdriver_min",
	"rxcb_min", "eof2cb_rx", "turnaround",
    };
    const unsigned nrx = sizeof(rx_ops) / sizeof(rx_ops[0]);

    receive_frames(0);
    params.event_wait_us = 20000;
    run();
    params.event_wait_us = 0;
    if (result.gave_up != nrx)
	return REASON("%" PRIu32 " operations given up, want %u",
		      result.gave_up, nrx);
    for (unsigned k = 0; k < nrx; k++) {
	char pat[48];

	snprintf(pat, sizeof(pat), "SPIOP op=%s path=- paths=0 ", rx_ops[k]);
	bool seen = false;
	for (unsigned i = 0; i < nlines; i++)
	    if (strncmp(lines[i], pat, strlen(pat)) == 0) {
		seen = strstr(lines[i], " count=0 refused=20 ") != NULL;
		break;
	    }
	if (!seen)
	    return REASON("%s: no all-refused line", rx_ops[k]);
    }
    return NULL;
}

static const char *
step_dblbuff(void)
{
    const char *why;

    if ((why = receive_frames(FRAMES)) != NULL)
	return why;
    run();
    if ((why = check_run()) != NULL || (why = banner_frame(true)) != NULL)
	return why;
    /* Double buffered, the count is RX_FINFO of the host side buffer:
     * the whole estimate, 21, and the read-out, 102, as after a frame */
    if (line_bytes("power") != 21 || line_bytes("rxframe") != 102)
	return REASON("power %" PRIu64 ", rxframe %" PRIu64 ", want 21, 102",
		      line_bytes("power"), line_bytes("rxframe"));
    /* Double buffered, the driver has the receiver up: rx_ok does not */
    return check_views(0);
}


/*----------------------------------------------------------------------*/
/* Bring-up                                                             */
/*----------------------------------------------------------------------*/

static void
line_cb(int line, void *args)
{
    (void)args;
    if (line == DW1000_IOLINE_IRQ)
	dw1000_wake();
}

static bool
stub_start(const char *path, pthread_t *thread)
{
    struct sockaddr_un addr;

    memset(&stub, 0, sizeof(stub));
    pthread_mutex_init(&stub.lock, NULL);
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    if (strlen(path) >= sizeof(addr.sun_path))
	return false;
    memcpy(addr.sun_path, path, strlen(path));
    if ((stub.fd = socket(AF_UNIX, SOCK_DGRAM, 0)) < 0 ||
	bind(stub.fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
	return false;
    return pthread_create(thread, NULL, stub_medium, &stub) == 0;
}

int
main(void)
{
    char dir[128];
    char sockpath[sizeof(((struct sockaddr_un *)0)->sun_path)];
    pthread_t stub_thread;
    rsvc_t   *rsvc;
    struct stat st;

    static struct dw1000_ioline ioline_irq   = { .line = DW1000_IOLINE_IRQ };
    static struct dw1000_ioline ioline_reset = { .line = DW1000_IOLINE_RESET };
    static dw1000_spi_driver_t  spi;
    static dw1000_config_t config = {
	.spi              = &spi,
	.irq              = &ioline_irq,
	.reset            = &ioline_reset,
	.lde_loading      = 1,
	.dblbuff          = 0,
	.rxauto           = 0,
	.tx_antenna_delay = ANTD,
	.rx_antenna_delay = ANTD,
	.cb.tx_done       = dw1000_probe_cb_tx_done,
	.cb.rx_ok         = dw1000_probe_cb_rx_ok,
	.cb.rx_error      = dw1000_probe_cb_rx_error,
	.cb.rx_timeout    = dw1000_probe_cb_rx_timeout,
    };
    struct dw1000_radio radio = {
	.channel  = 5,
	.prf      = DW1000_PRF_64MHZ,
	.rx_pac   = DW1000_PAC8,
	.tx_plen  = DW1000_PLEN_128,
	.tx_pcode = 10,
	.rx_pcode = 10,
	.bitrate  = DW1000_BITRATE_6800KBPS,
	.tx_power = DW1000_TX_POWER_AUTO,
    };

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, on_alarm);
    alarm(60);

    if (!make_socket_dir("spitime", dir, sizeof(dir), sockpath,
			 sizeof(sockpath)) ||
	!stub_start(sockpath, &stub_thread) ||
	(rsvc = rsvc_open(sockpath, (char *)"spitime", NULL)) == NULL) {
	fprintf(stderr, "spitime: cannot start the medium: %s\n",
		strerror(errno));
	return 1;
    }
    emulation = dw1000_emulation_create(rsvc, line_cb, NULL);
    ioline_irq.emulation   = emulation;
    ioline_reset.emulation = emulation;
    spi.emulation          = emulation;

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0 || dw1000_configure(&dw, &radio) != 0) {
	fprintf(stderr, "spitime: the chip does not come up\n");
	return 1;
    }

    step("count 0, above the most, an unknown clock refused, nothing emitted",
	 step_count_refused());
    step("single buffered, no frame yet: every operation, its octets on"
	 " the bus", step_no_frame());
    step("single buffered, after a frame: the table", step_table());
    step("the chip's clock: the table, every sample net of the empty median",
	 step_chip());
    step("a send left without its completion: a path of its own",
	 step_unfinished());
    step("frames with a bad CRC: outcome other, the pass's time",
	 step_badcrc());
    step("no sender: the passes give up, the run ends",
	 step_nosender());
    step("frames stamped ahead: the latency is other, the pass's time",
	 step_future());
    step("a diagnostic run: counters=0 on this host, the bus time"
	 " with the SPI span", step_diagnostic());

    config.dblbuff = 1;
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0 || dw1000_configure(&dw, &radio) != 0) {
	fprintf(stderr, "spitime: the chip does not come up double"
		" buffered\n");
	return 1;
    }
    step("double buffered, after two frames: its octets on the bus, the"
	 " whole power estimate and read-out",
	 step_dblbuff());

    dw1000_txrx_off(&dw);
    dw1000_emulation_stop(emulation);
    rsvc_close(rsvc);
    pthread_join(stub_thread, NULL);
    dw1000_emulation_destroy(emulation);
    close(stub.fd);
    unlink(sockpath);
    step("cleanup", (rmdir(dir) == 0 && stat(dir, &st) < 0 && errno == ENOENT)
		    ? NULL : REASON("%s is still there", dir));

    return failures == 0 ? 0 : 1;
}

// Local Variables:
// mode: c
// c-basic-offset: 4
// End:
