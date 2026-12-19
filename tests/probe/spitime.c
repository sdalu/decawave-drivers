/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The spitime role (<dw1000/probe/spitime.h>) against port/emulation,
 * its two sets: spitime calls and spitime events.
 *
 *  - THE LINES. A run emits its SPITIME banner, then one SPIOP line per
 *    operation of its set, empty first, in the role's order, each with every sample kept, its
 *    median no less than its minimum, its P99 no less than its median,
 *    its maximum no less than its P99. An operation whose samples put
 *    different octets on the bus (frames with a bad CRC) has a line per
 *    path, ranked 0 up from the most taken, each line's figures those
 *    of its own samples.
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
 *  - THE CLOCK. The empty line comes first, 0 octets. Every sample,
 *    seen raw and net through the role's sample hook, is its raw time
 *    less the empty line's median, floored at 0.
 *
 *  - THE COUNT. 0 and DW1000_PROBE_SPITIME_COUNT_MAX + 1 are refused,
 *    nothing emitted.
 *
 *  - THE RE-ARM STAMP. The events, double buffered, with the driver's
 *    re-arm stamp on: one REARM line last, every frame of rxpass in it;
 *    none for the calls.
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
#include "dw1000/probe/run.h"
#include "rsvc.h"

#define CHECK_REASON_MAX 512
#include "../common/check.h"
#include "repro.h"
#include "../emulation/stub.h"

#if !DW1000_PROBE_SPITIME_TEST_HOOK
#error "the spitime test counts the octets through the role's hook"
#endif
#if !DW1000_WITH_SPI_COUNT
#error "the spitime role needs DW1000_WITH_SPI_COUNT=1"
#endif

#define ANTD       16436
#define COUNT      20
#define LINES_MAX  64
#define OPS_MAX    48

/* The operations, in the role's order, and their octets single
 * buffered after a frame received (probe/DESIGN.md): the pin on the
 * driver's count. LIVE: an operation whose octets the table does not
 * pin (the event pass). */
#define LIVE UINT32_MAX

static const struct {
    const char *name;
    const char *call;       /* call=: the public call(s) timed         */
    uint32_t    bytes;      /* LIVE: not pinned                         */
    bool        raw;        /* a difference of two spans: net is raw    */
    bool        events;     /* spitime events'; empty is both sets'     */
} want_ops[] = {
    { .name = "empty",
      .call = "-", .bytes = 0 },
    { .name = "finfo",
      .call = "dw1000_rx_get_frame_info", .bytes = 5 },
    { .name = "rxread36",
      .call = "dw1000_rx_read_frame_data", .bytes = 37 },
    { .name = "rxread127",
      .call = "dw1000_rx_read_frame_data", .bytes = 128 },
    { .name = "txwrite36",
      .call = "dw1000_tx_write_frame_data", .bytes = 37 },
    { .name = "txwrite127",
      .call = "dw1000_tx_write_frame_data", .bytes = 128 },
    { .name = "rxstamp",
      .call = "dw1000_rx_get_rmarker_time", .bytes = 6 },
    { .name = "status",
      .call = "dw1000_pending_interrupt", .bytes = 5 },
    { .name = "fctrl",
      .call = "dw1000_tx_fctrl", .bytes = 5 },
    { .name = "txstart",
      .call = "dw1000_tx_start", .bytes = 2 },
    { .name = "dxstart",
      .call = "dw1000_txrx_set_time+dw1000_tx_start", .bytes = 33 },
#if DW1000_WITH_EXTENDED_SEND
    /* DW1000_WITH_PROFILING reads SYS_TIME once more for the latency */
    { .name = "dxstamp10", .call = "dw1000_tx_extended_send",
      .bytes = 76 + (DW1000_WITH_PROFILING ? 6 : 0) },
#endif
    { .name = "rxstart",
      .call = "dw1000_rx_start", .bytes = 8 },
    { .name = "rxstart_nosync",
      .call = "dw1000_rx_start", .bytes = 3 },
    { .name = "drift",
      .call = "dw1000_rx_get_clock_drift", .bytes = 10 },
    { .name = "power",
      .call = "dw1000_rx_get_power_estimate", .bytes = 25 },
    { .name = "tempvbat",
      .call = "dw1000_read_temp_vbat", .bytes = 27 },
    { .name = "rxframe",
      .call = "dw1000_rx_read_frame_data+dw1000_rx_get_rmarker_time+dw1000_rx_get_power_estimate+dw1000_rx_get_time_tracking+dw1000_rx_get_carrier_drift+dw1000_rx_get_diagnostics", .bytes = 115 },
    { .name = "txframe",
      .call = "dw1000_tx_send", .bytes = 44 },
    { .name = "txdone", .events = true,
      .call = "dw1000_process_events", .bytes = LIVE },
    { .name = "rxpass", .events = true,
      .call = "dw1000_process_events", .bytes = LIVE },
    { .name = "rxpass_min", .events = true,
      .call = "dw1000_process_events", .bytes = LIVE },
    { .name = "eof2cb_rx", .events = true,
      .call = "dw1000_process_events", .bytes = LIVE, .raw = true },
    { .name = "eof2cb_tx", .events = true,
      .call = "dw1000_process_events", .bytes = LIVE, .raw = true },
    { .name = "turnaround", .events = true,
      .call = "dw1000_rx_read_frame_data+dw1000_rx_get_rmarker_time+dw1000_tx_extended_send", .bytes = LIVE, .raw = true },
};
#define NOPS (sizeof(want_ops) / sizeof(want_ops[0]))

/* Whether want_ops[@p i] runs in the set of @p events: empty in both. */
static bool
in_set(unsigned i, bool events)
{
    return i == 0 || want_ops[i].events == events;
}

/* The operations of a set, empty included. */
static unsigned
nops_of(bool events)
{
    unsigned n = 0;

    for (unsigned i = 0; i < NOPS; i++)
	n += in_set(i, events);
    return n;
}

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

static bool     in_sample;
static uint32_t on_bus;
static uint32_t on_bus_acc;     /* accesses, as the transfers count them */
static uint32_t last_bus;       /* on_bus and on_bus_acc at the last end */
static uint32_t last_acc;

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
    last_bus  = on_bus;
    last_acc  = on_bus_acc;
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

/* Every sample kept, before and after the empty median is taken off,
 * with the octets and accesses of its timed call as the bus saw them. */
struct sample {
    const char *op;
    uint32_t    raw, net;
    uint32_t    bytes, accesses;
};
static struct sample samples[OPS_MAX * COUNT];
static unsigned      nsamples;

void
_dw1000_probe_spitime_sample(const char *op, uint32_t raw_ns, uint32_t net_ns)
{
    if (nsamples < sizeof(samples) / sizeof(samples[0]))
	samples[nsamples++] = (struct sample){ op, raw_ns, net_ns,
					       last_bus, last_acc };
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

/* A role's END line, its last, kept apart from the measurement's lines;
 * the reproducibility step reads it. */
static char     end_line[DW1000_PROBE_RECORD_MAX];
static unsigned end_lines;

static void
collect(const char *line)
{
    if (strncmp(line, "END ", 4) == 0) {
	snprintf(end_line, sizeof(end_line), "%s", line);
	end_lines++;
	return;
    }
    if (nlines < LINES_MAX)
	snprintf(lines[nlines++], sizeof(lines[0]), "%s", line);
}

/* The SETUP and PARAMS lines a role writes straight to dw1000_emit(),
 * taken by the linker (-Wl,--wrap=dw1000_emit, tests/tests-probe.sh):
 * the last SETUP kept, the PARAMS lines joined until a step clears
 * them; every line passed on. */
void __real_dw1000_emit(const char *line);
void __wrap_dw1000_emit(const char *line);

static char setup_line[DW1000_PROBE_RECORD_MAX];
static char params_line[REPRO_PARAMS_MAX];

void
__wrap_dw1000_emit(const char *line)
{
    if (strncmp(line, "SETUP ", 6) == 0)
	snprintf(setup_line, sizeof(setup_line), "%s", line);
    if (strncmp(line, "PARAMS ", 7) == 0)
	repro_params_append(params_line, sizeof(params_line), line);
    __real_dw1000_emit(line);
}

static void
repro_clear(void)
{
    setup_line[0] = params_line[0] = end_line[0] = '\0';
    end_lines = 0;
    nlines    = 0;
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

/* A run of the calls, or of the events, its lines collected and
 * printed, the hook's counts fresh. */
static void
run(bool events)
{
    nlines    = 0;
    nhooked   = 0;
    nsamples  = 0;
    params.events = events;
    result    = dw1000_probe_spitime_run(&dw, &params, "node", collect);
    for (unsigned i = 0; i < nlines; i++)
	printf("%s\n", lines[i]);
}

static const char *check_net(void);
static const char *check_eof(void);
static uint64_t line_field(const char *op, const char *key);

/* The counted accesses on line @p l: the accesses the bus saw. */
static const char *
check_counted(const char *l, const struct hooked *h)
{
    uint64_t acc;

    if (!field_u64(l, "accesses", &acc))
	return REASON("counted fields: %s", l);
    if (acc != h->accesses)
	return REASON("%s: %" PRIu64 " accesses (bus %" PRIu32 "): %s",
		      h->name, acc, h->accesses, l);
    return NULL;
}

/* The lines of the last run, of the calls or of the events, against
 * the hook: every operation of its set, in order, every sample kept and
 * on the bus as its line says. */
static const char *
check_run(void)
{
    char head[DW1000_PROBE_RECORD_MAX];
    const char *why;
    const bool events = params.events;
    const unsigned nops = nops_of(events);

    if (result.failed || result.ops != nops ||
	result.kept != nops * COUNT || result.dropped != 0)
	return REASON("failed %d, %" PRIu32 " ops, %" PRIu32 " kept, %"
		      PRIu32 " dropped", (int)result.failed, result.ops,
		      result.kept, result.dropped);
    if (nlines != nops + 1)
	return REASON("%u lines, want %u", nlines, nops + 1);
    snprintf(head, sizeof(head), "SPITIME count=%d clock=host"
	     " clock_hz=1000000000 clock_kind=elapsed frame=%d opt=-O2"
	     " sched=- governor=test driver=", COUNT, result.framed ? 1 : 0);
    if (strncmp(lines[0], head, strlen(head)) != 0 ||
	strstr(lines[0], " app=test firmware=- node=node role=spitime"
	       " run=-") == NULL)
	return REASON("banner: %s", lines[0]);
    if (nhooked != nops)
	return REASON("the hook saw %u operations, want %u", nhooked, nops);

    for (unsigned i = 0, k = 0; i < NOPS; i++) {
	if (!in_set(i, events))
	    continue;
	const char *l = lines[k + 1];
	const struct hooked *h = &hooked[k];
	char op[256];

	k++;
	uint64_t bytes = 0, count, med, p99, min, max;

	snprintf(op, sizeof(op), "SPIOP op=%s call=%s path=0 paths=1 ",
		 want_ops[i].name, want_ops[i].call);
	if (strncmp(l, op, strlen(op)) != 0 ||
	    strstr(l, " node=node role=spitime run=-") == NULL ||
	    !field_u64(l, "bytes", &bytes) ||
	    !field_u64(l, "count", &count) ||
	    !field_u64(l, "median_ns", &med) || !field_u64(l, "p99_ns", &p99) ||
	    !field_u64(l, "min_ns", &min) || !field_u64(l, "max_ns", &max) ||
	    strstr(l, " raw_") != NULL ||
	    strstr(l, " unfinished=0 other=0 aired=0 ") == NULL ||
	    strstr(l, " refused=0 ") == NULL)
	    return REASON("line %u: %s", k, l);
	if (count != COUNT || min > med || med > p99 || p99 > max)
	    return REASON("count or order: %s", l);
	if (strcmp(h->name, want_ops[i].name) != 0 ||
	    h->samples != COUNT || h->varied ||
	    h->bytes != bytes)
	    return REASON("%s: the hook saw %s, %" PRIu32 " samples of %"
			  PRIu32 " octets%s; the line says %" PRIu64,
			  want_ops[i].name, h->name, h->samples, h->bytes,
			  h->varied ? ", varying" : "", bytes);
	if ((why = check_counted(l, h)) != NULL)
	    return why;
    }
    if (events && (why = check_eof()) != NULL)
	return why;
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
 * spans. */
static const char *
check_net(void)
{
    const uint64_t empty = line_field("empty", "median_ns");

    if (nsamples != nops_of(params.events) * COUNT)
	return REASON("%u samples seen, want %u", nsamples,
		      nops_of(params.events) * COUNT);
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

/* The value of " key=" in @p line as a word, in @p w; false when absent. */
static bool
field_word(const char *line, const char *key, char *w, size_t size)
{
    char pat[32];
    const char *p;
    size_t n;

    snprintf(pat, sizeof(pat), " %s=", key);
    if ((p = strstr(line, pat)) == NULL)
	return false;
    p += strlen(pat);
    n  = strcspn(p, " ");
    if (n == 0 || n >= size)
	return false;
    memcpy(w, p, n);
    w[n] = '\0';
    return true;
}

/* An operation's lines, one per path: ranked 0 up in their order, the
 * most taken first, their counts and refused= adding up to COUNT; and
 * each line's count, median, P99, minimum and maximum those of the
 * samples whose timed call put its bytes= and accesses= on the bus. */
static const char *
check_paths(void)
{
    char op[32] = "";
    uint64_t next = 0, total = 0, prev = 0;

    for (unsigned i = 0; i < nlines; i++) {
	const char *l = lines[i];
	char name[32];
	uint64_t path, npaths, count, refused, bytes, acc;
	uint64_t med, p99, min, max;
	uint32_t net[COUNT];
	unsigned n = 0;

	if (strncmp(l, "SPIOP ", 6) != 0)
	    continue;
	if (!field_word(l, "op", name, sizeof(name)) ||
	    !field_u64(l, "paths", &npaths) ||
	    !field_u64(l, "count", &count) ||
	    !field_u64(l, "refused", &refused))
	    return REASON("line fields: %s", l);
	if (!field_u64(l, "path", &path)) {
	    /* No sample kept: the operation's only line */
	    if (npaths != 0 || count != 0 || refused != COUNT)
		return REASON("%s: no path, not all refused: %s", name, l);
	    continue;
	}
	if (strcmp(name, op) != 0) {
	    if (op[0] != '\0' && next != 0)
		return REASON("%s: %" PRIu64 " lines of %" PRIu64, op,
			      next, npaths);
	    snprintf(op, sizeof(op), "%s", name);
	    next = total = 0;
	}
	if (path != next)
	    return REASON("%s: path=%" PRIu64 ", want %" PRIu64 ": %s",
			  name, path, next, l);
	if (path != 0 && count > prev)
	    return REASON("%s: path %" PRIu64 " takes %" PRIu64
			  ", more than the path before (%" PRIu64 ")",
			  name, path, count, prev);
	prev   = count;
	total += count;
	if (++next == npaths) {
	    if (total + refused != COUNT)
		return REASON("%s: %" PRIu64 " kept and %" PRIu64
			      " refused, want %u", name, total, refused,
			      (unsigned)COUNT);
	    next = 0;
	}

	if (!field_u64(l, "bytes", &bytes) ||
	    !field_u64(l, "accesses", &acc) ||
	    !field_u64(l, "median_ns", &med) ||
	    !field_u64(l, "p99_ns", &p99) ||
	    !field_u64(l, "min_ns", &min) ||
	    !field_u64(l, "max_ns", &max))
	    return REASON("line figures: %s", l);
	for (unsigned k = 0; k < nsamples; k++) {
	    const struct sample *x = &samples[k];

	    if (strcmp(x->op, name) != 0 || x->bytes != bytes ||
		x->accesses != acc)
		continue;
	    if (n == COUNT)
		return REASON("%s: more than %u samples", name,
			      (unsigned)COUNT);
	    /* Sorted as they come */
	    unsigned j = n++;
	    for (; j > 0 && net[j - 1] > x->net; j--)
		net[j] = net[j - 1];
	    net[j] = x->net;
	}
	if (n != count)
	    return REASON("%s: count=%" PRIu64 ", %u samples of %" PRIu64
			  " octets: %s", name, count, n, bytes, l);
	/* Nearest rank, as the role's */
	const unsigned m = (n + 1) / 2, q = (n * 99 + 99) / 100;
	if (med != net[m - 1] || p99 != net[q - 1] || min != net[0] ||
	    max != net[n - 1])
	    return REASON("%s: median/p99/min/max %" PRIu64 "/%" PRIu64
			  "/%" PRIu64 "/%" PRIu64 ", its samples' %" PRIu32
			  "/%" PRIu32 "/%" PRIu32 "/%" PRIu32 ": %s", name,
			  med, p99, min, max, net[m - 1], net[q - 1], net[0],
			  net[n - 1], l);
    }
    if (op[0] != '\0' && next != 0)
	return REASON("%s: lines missing", op);
    return NULL;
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

    for (int k = 0; k < 2; k++) {
	p.count = k == 0 ? 0 : DW1000_PROBE_SPITIME_COUNT_MAX + 1;
	nlines = 0;
	const struct dw1000_probe_spitime_result r =
	    dw1000_probe_spitime_run(&dw, &p, "node", collect);
	if (!r.failed || nlines != 0)
	    return REASON("count %" PRIu32 " taken, %u lines", p.count,
			  nlines);
    }
    return NULL;
}

/* No frame since the reset: the power estimate stops at its count. */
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
    run(false);
    if ((why = check_run()) != NULL || (why = banner_frame(false)) != NULL)
	return why;
    if (line_bytes("power") != 9 || line_bytes("rxframe") != 99)
	return REASON("power %" PRIu64 ", rxframe %" PRIu64 ", want 9, 99",
		      line_bytes("power"), line_bytes("rxframe"));
    run(true);
    return check_run();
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
    for (int events = 0; events < 2; events++) {
	pthread_mutex_lock(&stub.lock);
	stub.sent = 0;
	pthread_mutex_unlock(&stub.lock);
	run(events);
	if ((why = check_run()) != NULL || (why = banner_frame(true)) != NULL)
	    return why;
	for (unsigned i = 0; i < NOPS; i++)
	    if (in_set(i, events) && want_ops[i].bytes != LIVE &&
		line_bytes(want_ops[i].name) != want_ops[i].bytes)
		return REASON("%s: %" PRIu64 " octets, want %" PRIu32,
			      want_ops[i].name, line_bytes(want_ops[i].name),
			      want_ops[i].bytes);
	pthread_mutex_lock(&stub.lock);
	sent = stub.sent;
	pthread_mutex_unlock(&stub.lock);
	if (sent != 2 * COUNT)
	    return REASON("%u frames on the air, want %d (%s)", sent,
			  2 * COUNT, events ? "txdone, eof2cb_tx"
					    : "txstart, txframe");
    }
    return NULL;
}

/* Every other send left without its completion: txstart and txframe each
 * keep one line, every sample on it, the sends taken back counted in
 * unfinished=. */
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
    run(false);
    params.event_wait_us = 0;
    pthread_mutex_lock(&stub.lock);
    stub.mute_every = 0;
    pthread_mutex_unlock(&stub.lock);

    for (unsigned k = 0; k < 2 && why == NULL; k++) {
	char     pat[48];
	unsigned seen = 0;

	snprintf(pat, sizeof(pat), "SPIOP op=%s ", ops[k]);
	for (unsigned i = 0; i < nlines; i++) {
	    uint64_t count, unfinished;

	    if (strncmp(lines[i], pat, strlen(pat)) != 0)
		continue;
	    seen++;
	    if (strstr(lines[i], " path=0 paths=1 ") == NULL ||
		!field_u64(lines[i], "count", &count) || count != COUNT ||
		!field_u64(lines[i], "unfinished", &unfinished) ||
		unfinished != COUNT / 2)
		return REASON("line: %s", lines[i]);
	}
	if (seen != 1)
	    why = REASON("%s: %u lines", ops[k], seen);
    }
    return why;
}

/* Every other frame with a bad CRC: the passes that took an error rather
 * than a frame are counted in other=, on a path of their own (an error
 * pass reads other octets), and keep the pass's time on the host clock: an eof2cb_rx line of them reads what a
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
    run(true);
    pthread_mutex_lock(&stub.lock);
    stub.bad_every = 0;
    pthread_mutex_unlock(&stub.lock);

    snprintf(pass_o, sizeof(pass_o), "SPIOP op=rxpass_min ");
    snprintf(eof_o, sizeof(eof_o), "SPIOP op=eof2cb_rx ");
    for (unsigned i = 0; i < nlines; i++) {
	uint64_t n = 0;
	const bool other = field_u64(lines[i], "other", &n) && n != 0;

	if (other && strncmp(lines[i], pass_o, strlen(pass_o)) == 0)
	    (void)field_u64(lines[i], "median_ns", &pass_raw);
	if (other && strncmp(lines[i], eof_o, strlen(eof_o)) == 0)
	    (void)field_u64(lines[i], "median_ns", &eof_raw);
    }
    unsigned multi = 0;
    for (unsigned i = 0; i < nlines; i++)
	multi += strstr(lines[i], " path=1 ") != NULL;
    if ((why = check_paths()) != NULL)
	return why;
    if (multi == 0)
	return "no operation took two paths";
    if (pass_raw == 0 || eof_raw == 0)
	why = REASON("no other= line: rxpass_min %" PRIu64
		     ", eof2cb_rx %" PRIu64, pass_raw, eof_raw);
    else if (eof_raw * 8 < pass_raw)
	why = REASON("eof2cb_rx other= reads %" PRIu64 " ns, an"
		     " error pass %" PRIu64 " ns", eof_raw, pass_raw);
    return why;
}

/* Frames stamped ahead of the chip's clock: an end-of-frame latency that
 * does not hold is counted in other= and keeps its pass's time, never 0. */
static const char *
step_future(void)
{
    const char *pat = "SPIOP op=eof2cb_rx ";
    uint64_t med = 0, n = 0;

    receive_frames(FRAMES);
    pthread_mutex_lock(&stub.lock);
    stub.future = true;
    pthread_mutex_unlock(&stub.lock);
    run(true);
    pthread_mutex_lock(&stub.lock);
    stub.future = false;
    pthread_mutex_unlock(&stub.lock);
    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], pat, strlen(pat)) == 0 &&
	    field_u64(lines[i], "other", &n) && n != 0)
	    (void)field_u64(lines[i], "median_ns", &med);
    return med != 0 ? NULL
		    : REASON("eof2cb_rx: no other= line, or one at 0 ns");
}

/* No sender: each reception pass gives up after three waits for nothing,
 * its samples all refused, and the run ends at once. */
static const char *
step_nosender(void)
{
    const char *rx_ops[] = {
	"rxpass", "rxpass_min", "eof2cb_rx", "turnaround",
    };
    const unsigned nrx = sizeof(rx_ops) / sizeof(rx_ops[0]);

    receive_frames(0);
    params.event_wait_us = 20000;
    run(true);
    params.event_wait_us = 0;
    if (result.gave_up != nrx)
	return REASON("%" PRIu32 " operations given up, want %u",
		      result.gave_up, nrx);
    for (unsigned k = 0; k < nrx; k++) {
	char pat[48];

	snprintf(pat, sizeof(pat), "SPIOP op=%s ", rx_ops[k]);
	bool seen = false;
	for (unsigned i = 0; i < nlines; i++)
	    if (strncmp(lines[i], pat, strlen(pat)) == 0) {
		seen = strstr(lines[i], " path=- paths=0 ") != NULL &&
		       strstr(lines[i], " count=0 refused=20 ") != NULL;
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
    run(false);
    if ((why = check_run()) != NULL || (why = banner_frame(true)) != NULL)
	return why;
    /* Double buffered, the count is RX_FINFO of the host side buffer:
     * the whole estimate, 21, and the read-out, 102, as after a frame */
    if (line_bytes("power") != 21 || line_bytes("rxframe") != 102)
	return REASON("power %" PRIu64 ", rxframe %" PRIu64 ", want 21, 102",
		      line_bytes("power"), line_bytes("rxframe"));
    run(true);
    return check_run();
}

static dw1000_config_t config;

/* The events with the driver's re-arm stamp on, double buffered, where
 * the event pass re-enables the receiver: one REARM line, last, holding
 * every frame of rxpass, the one pass that takes the probe's full
 * read-out, stamped (n) or with a stamp before its end (other); the
 * calls, and a run without the stamp, none. The times themselves are
 * the bench's: the stub stamps its frames on a clock of its own. */
static const char *
step_rearm(void)
{
    unsigned n, other, min, med, max;
    const char *last;

    receive_frames(FRAMES);
    run(false);
    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], "REARM ", 6) == 0)
	    return REASON("a REARM line, no stamp: %s", lines[i]);
    config.rx_rearm_stamp = 1;
    run(false);
    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], "REARM ", 6) == 0) {
	    config.rx_rearm_stamp = 0;
	    return REASON("a REARM line, the calls: %s", lines[i]);
	}
    run(true);
    config.rx_rearm_stamp = 0;
    last = nlines ? lines[nlines - 1] : "";
    if (sscanf(last, "REARM n=%u min_us=%u median_us=%u p99_us=%*u"
	       " max_us=%u over=%*u other=%u", &n, &min, &med, &max,
	       &other) != 5 ||
	strstr(last, " node=node role=spitime run=-") == NULL)
	return REASON("the last line is not REARM: %s", last);
    if (n + other < COUNT || max < med || med < min)
	return REASON("REARM, at least %d frames: %s", COUNT, last);
    return NULL;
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

/* A run's log reproduces it: the role run with values that are not the
 * defaults, given to the role alone, its PARAMS line says each of them,
 * its SETUP line the build, one END line closes it (tests/probe/repro.h). */
static const char *
repro_side(bool events)
{
    struct dw1000_probe_spitime_params p = params;
    static const char *const calls[] = {
	"side=calls", "count=3", "frame_wait_us=1000", "event_wait_us=20000",
	"channel=5", "bitrate=6800", "prf=64", "preamble=128", "pac=8",
	"tx_code=10", "rx_code=10", "sfd=standard", "tx_antd=16436",
	"rx_antd=16436", "tx_power_req_db=7.5", "dblbuff=0", "rxauto=0",
	"rearm_stamp=0", "rt=1", NULL,
    };
    static const char *const ev[] = {
	"side=events", "count=3", "frame_wait_us=1000", "event_wait_us=20000",
	"channel=5", "bitrate=6800", "prf=64", "preamble=128", "pac=8",
	"tx_code=10", "rx_code=10", "sfd=standard", "tx_antd=16436",
	"rx_antd=16436", "tx_power_req_db=7.5", "dblbuff=0", "rxauto=0",
	"rearm_stamp=0", "rt=1", NULL,
    };

    receive_frames(0);
    (void)repro_begin(DW1000_PROBE_ROLE_SPITIME, ANTD);
    p.count         = 3;
    p.frame_wait_us = 1000;
    p.event_wait_us = 20000;
    p.events        = events;
    repro_clear();
    const struct dw1000_probe_spitime_result r =
	dw1000_probe_spitime_run(&dw, &p, "node", collect);
    if (r.failed)
	return "refused";
    if (strstr(end_line, "END framed=") != end_line ||
	!repro_has(end_line, events ? "gave_up=4" : "gave_up=0"))
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines,
		       "node", "spitime", events ? ev : calls);
}

/* A run's log reproduces it: the role run with values that are not the
 * defaults, given to the role alone, its PARAMS line says each of them,
 * its SETUP line the build, one END line closes it (tests/probe/repro.h);
 * the calls, then the events. */
static const char *
step_repro(void)
{
    const char *why = repro_side(false);

    return why != NULL ? why : repro_side(true);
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
    config = (dw1000_config_t){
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

    step("count 0, above the most refused, nothing emitted",
	 step_count_refused());
    step("single buffered, no frame yet: every operation of the calls and"
	 " of the events, its octets on the bus", step_no_frame());
    step("single buffered, after a frame: the table, the calls and the"
	 " events", step_table());
    step("calls: a send left without its completion: counted unfinished",
	 step_unfinished());
    step("events: frames with a bad CRC: counted other, the pass's time",
	 step_badcrc());
    step("events, no sender: the passes give up, the run ends",
	 step_nosender());
    step("events: frames stamped ahead: the latency is other, the pass's"
	 " time",
	 step_future());
    step("reproducible from its log: spitime calls, spitime events",
	 step_repro());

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
    step("events with the re-arm stamp: one REARM line, every rxpass frame"
	 " in it", step_rearm());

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
