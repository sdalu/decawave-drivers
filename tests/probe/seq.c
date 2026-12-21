/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The seq role (<dw1000/probe/seq.h>) against port/emulation.
 *
 *  - THE CYCLE. A seq send run of a few cycles, every kind of frame in
 *    them, puts on the air exactly the frames of the cycle, in its order,
 *    each numbered, in its cycle and at its place; the X send taken back
 *    by TRXOFF never reaches the air, nor does the C send, taken back
 *    and never re-armed. Its SEQTX lines say the same, C's with no
 *    stamp, status cancelled, its instant and its off time, and
 *    a delayed frame's TX_STAMP is its programmed instant on the 512-tick
 *    grid plus the antenna delay. The L frame's line holds its listen
 *    and its off time, each at least what the run was given.
 *
 *  - THE RECEIVER STATE. With rxon the receiver is started after every
 *    send, and every frame carries the time it was off before it;
 *    without it, and with no V or L frame, it is never started, and no
 *    frame has an off time. The L frame alone starts it once a cycle.
 *
 *  - THE RECEIVER. The frames the sender put on the air, delivered to a
 *    seq receive run, each give one SEQRX line with the stamp the medium
 *    gave it, the carrier integrator and the timing tracking (RXTOFS,
 *    negative, so sign-extended, and RXTTCKI) the model wrote for it;
 *    one of them delivered with its CRC damaged is no line, and the END
 *    line counts it under rej_fce.
 *
 * The medium is a thread in this process, the stub of the other probe
 * tests' kind, so one model plays the sender, then the receiver. It
 * stamps each arrival from the sender's own TX_STAMP, on a receiver
 * clock 5 ppm fast that wraps its 40 bits half-way through the run: the
 * emulation's clock has no receiver-state effect, so the advance the
 * analyser finds must be 0 for every condition. The two logs are written
 * to the directory given as the one argument, for
 * tests/probe/seq-check.rb, run by tests/tests-probe.sh.
 *
 * The whole run is under alarm(20).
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

#include "dw1000/probe/seq.h"

#include "dw1000/dw1000.h"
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
#include "dieread.h"
#include "../emulation/stub.h"

#define CLOCK_MASK   ((1ull << DW1000_TIME_CLOCK_BITS) - 1)
#define ANTD         16436
#define FRAMES_MAX   128
#define LINES_MAX    512

/* The receiver's clock against the sender's, parts per million. */
#define RX_PPM       5

/* DRX_CAR_INT for that offset: positive for a receiver clock faster than
 * the sender's, 5 ppm over 0.5731e-3 ppm a step (UM table 35, channel 5,
 * 6.8 Mb/s). */
#define RX_CARINT    8725

/* RX_TTCKO.RXTOFS for every frame, negative so that the line shows the
 * driver's sign extension of its 19 bits; RX_TTCKI is the model's
 * constant. */
#define RX_TOFS      (-205)
#define RX_TTCKI     4096

/* The cycle the run sends, every kind in it. */
static const char cycle_kinds[] = "IDIXIDIYIWICILIDIDIWIWIVII";

/* The lead of each D of a cycle, by its place: the short, the long,
 * then the swept ones (params()). */
static const struct { unsigned index; uint32_t lead_us; } d_leads[] = {
    { 1, 2000 }, { 5, 17000 }, { 15, 7000 }, { 17, 12000 },
};

/* The L frame's history (params()). */
#define LISTEN_US    400u
#define IDLE_US      100u
#define CYCLES 3

/* The frames of one cycle that go on the air: all but C. */
static unsigned
per_air(void)
{
    unsigned n = 0;

    for (const char *k = cycle_kinds; *k != '\0'; k++)
	n += *k != 'C';
    return n;
}

/* The place in the run's lines of the @p i-th frame on the air. */
static unsigned
air_line(unsigned i)
{
    const unsigned per = sizeof(cycle_kinds) - 1;
    unsigned k = i % per_air(), at = 0;

    for (;; at++)
	if (cycle_kinds[at] != 'C' && k-- == 0)
	    break;
    return (i / per_air()) * per + at;
}


/*----------------------------------------------------------------------*/
/* The stub medium                                                      */
/*----------------------------------------------------------------------*/

struct onair {
    uint8_t  data[DW1000_FRAME_MAXSIZE];
    size_t   len;               /* FCS included */
    uint64_t rx;                /* the stamp a replay gives it */
};

struct stub {
    int      fd;
    pthread_mutex_t lock;

    struct onair frames[FRAMES_MAX];
    unsigned     nframes;       /* frames sent, recorded */
    unsigned     rx_configs;    /* receiver starts */

    bool         replay;        /* deliver frames[] on receiver starts */
    unsigned     delivered;
};

static void
stub_tx(struct stub *s, const struct sockaddr_un *peer, socklen_t peerlen,
	uint64_t id, const struct dw1000_driver_iopkt *in, size_t paylen)
{
    struct dw1000_driver_iopkt out;
    const size_t head = offsetof(struct dw1000_driver_iopkt, tx.frame);
    const size_t len  = paylen > head ? paylen - head : 0;

    pthread_mutex_lock(&s->lock);
    if (s->nframes < FRAMES_MAX) {
	struct onair *f = &s->frames[s->nframes++];

	f->len = len < sizeof(f->data) ? len : sizeof(f->data);
	memcpy(f->data, in->tx.frame, f->len);
    }
    pthread_mutex_unlock(&s->lock);
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

    /* An immediate send's stamp; a delayed one's the model sets itself
     * from DX_TIME. */
    memset(&out, 0, sizeof(out));
    out.drvid             = in->drvid;
    out.type              = DW1000_RSVC_TX_DONE;
    out.tx_done.timestamp = (DW1000_CLOCK_ROUNDUP(dw1000_emulation_clock())
			     + in->tx.antenna_delay) & CLOCK_MASK;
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
    struct onair f;
    bool deliver;

    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);

    pthread_mutex_lock(&s->lock);
    s->rx_configs++;
    deliver = s->replay && s->delivered < s->nframes;
    if (deliver)
	f = s->frames[s->delivered++];
    pthread_mutex_unlock(&s->lock);
    if (!deliver)
	return;

    /* The receiver is up once its start is answered. */
    dw1000_sleep(1000);
    memset(&out, 0, sizeof(out));
    out.type         = DW1000_RSVC_RX;
    out.rx.timestamp = f.rx;
    memcpy(out.rx.frame, f.data, f.len);
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0, RSVC_HDR_FLG_INTERRUPT,
	      &out, offsetof(struct dw1000_driver_iopkt, rx.frame) + f.len);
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
	    stub_tx(s, &peer, peerlen, hdr.id, &in, paylen);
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

/* A role's END line, its last, kept apart from the measurement's lines
 * (and so from the logs the analyser reads); the reproducibility steps
 * read it. */
static char     end_line[DW1000_PROBE_RECORD_MAX];
static unsigned end_lines;

/* SEQTX lines collected since the step cleared the count: the frame the
 * next TRXOFF goes before (__wrap__dw1000_txrx_off()). */
static unsigned seqtx_lines;

static void
collect(const char *line)
{
    if (strncmp(line, "SEQTX ", 6) == 0)
	seqtx_lines++;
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

/* The lines starting with @p tag, in order, at most @p max. */
static unsigned
tagged(const char *tag, const char **out, unsigned max)
{
    const size_t n = strlen(tag);
    unsigned k = 0;

    for (unsigned i = 0; i < nlines && k < max; i++)
	if (strncmp(lines[i], tag, n) == 0 && lines[i][n] == ' ')
	    out[k++] = lines[i];
    return k;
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

/* The value of " key=" in @p line, as a signed number; false when absent
 * or not a number. */
static bool
field_i64(const char *line, const char *key, int64_t *v)
{
    char pat[32];
    const char *p;
    char *end;

    snprintf(pat, sizeof(pat), " %s=", key);
    if ((p = strstr(line, pat)) == NULL)
	return false;
    p += strlen(pat);
    *v = strtoll(p, &end, 10);
    return end != p && (*end == ' ' || *end == '\0');
}

static char
field_kind(const char *line)
{
    const char *p = strstr(line, " kind=");

    return p != NULL ? p[6] : '\0';
}

static bool
write_lines(const char *dir, const char *name)
{
    char path[512];
    FILE *f;

    snprintf(path, sizeof(path), "%s/%s", dir, name);
    if ((f = fopen(path, "w")) == NULL)
	return false;
    for (unsigned i = 0; i < nlines; i++)
	fprintf(f, "%s\n", lines[i]);
    return fclose(f) == 0;
}


/*----------------------------------------------------------------------*/
/* The steps                                                            */
/*----------------------------------------------------------------------*/

static dw1000_t dw;
static struct dw1000_emulation *g_emulation;  /* the model, for its plans */

static struct dw1000_probe_seq_params
params(uint32_t cycles, bool rxon, bool everything)
{
    struct dw1000_probe_seq_params p = DW1000_PROBE_SEQ_PARAMS_DEFAULT;

    p.cycles = cycles;
    p.rxon   = rxon;
    p.app    = "test";
    if (everything) {
	p.idleoff       = true;
	p.cancel        = true;
	p.dsweeps       = 2;
	p.dsweep_us[0]  = 7000;
	p.dsweep_us[1]  = 12000;
	p.sweeps        = 2;
	p.sweep_us[0]   = 300;
	p.sweep_us[1]   = 1000;
	p.onsweeps      = 1;
	p.onsweep_us[0] = 500;
	p.listen.listen_us = LISTEN_US;
	p.listen.idle_us   = IDLE_US;
    }
    return p;
}

static void
stub_reset(struct stub *s)
{
    pthread_mutex_lock(&s->lock);
    s->nframes    = 0;
    s->rx_configs = 0;
    s->replay     = false;
    s->delivered  = 0;
    pthread_mutex_unlock(&s->lock);
}

/* What the @p a-th frame on the air carries, against what its place
 * says. */
static const char *
frame_check(const struct onair *f, unsigned a)
{
    const unsigned per = sizeof(cycle_kinds) - 1;
    const unsigned i   = air_line(a);
    const uint8_t *d = f->data;
    uint32_t seq, cycle;

    if (f->len != DW1000_PROBE_SEQ_FRAME_LEN + DW1000_CRC_LENGTH ||
	memcmp(d, "adv", 3) != 0)
	return REASON("frame %u: not the role's (%zu octets)", a, f->len);
    seq   = (uint32_t)d[4] | (uint32_t)d[5] << 8 | (uint32_t)d[6] << 16 |
	    (uint32_t)d[7] << 24;
    cycle = (uint32_t)d[8] | (uint32_t)d[9] << 8 | (uint32_t)d[10] << 16 |
	    (uint32_t)d[11] << 24;
    if (d[3] != cycle_kinds[i % per] || seq != i + 1 || cycle != i / per ||
	d[12] != i % per)
	return REASON("frame %u: %c seq %" PRIu32 " cycle %" PRIu32
		      " index %u, want %c %u %u %u", i, d[3], seq, cycle,
		      d[12], cycle_kinds[i % per], i + 1, i / per, i % per);
    return NULL;
}

/* An SEQTX line of an rxon run against its place, an off time in it, and
 * a delayed frame's stamp against its instant; C's with no stamp, its
 * instant and its off time; L's listen and off time at least the
 * run's. */
static const char *
line_check(const char *l, unsigned i)
{
    const unsigned per = sizeof(cycle_kinds) - 1;
    uint64_t seq, cycle, index, tx, dx, off, lead;

    if (field_kind(l) != cycle_kinds[i % per] ||
	!field_u64(l, "seq", &seq) || seq != i + 1 ||
	!field_u64(l, "cycle", &cycle) || cycle != i / per ||
	!field_u64(l, "index", &index) || index != i % per ||
	!field_u64(l, "off_us", &off))
	return REASON("line %u: %s", i, l);
    if (cycle_kinds[i % per] == 'C') {
	if (strstr(l, " status=cancelled ") == NULL ||
	    strstr(l, " tx=- ") == NULL || !field_u64(l, "dx", &dx))
	    return REASON("line %u: C not cancelled: %s", i, l);
	return NULL;
    }
    if (strstr(l, " status=ok ") == NULL || !field_u64(l, "tx", &tx))
	return REASON("line %u: %s", i, l);
    if (cycle_kinds[i % per] == 'L') {
	uint64_t on;

	if (!field_u64(l, "lead_us", &lead) || lead != LISTEN_US ||
	    !field_u64(l, "on_us", &on) || on < LISTEN_US || off < IDLE_US)
	    return REASON("line %u: L not after %u us on, %u us off: %s", i,
			  LISTEN_US, IDLE_US, l);
    }
    if (strchr("DXY", cycle_kinds[i % per]) != NULL &&
	(!field_u64(l, "dx", &dx) ||
	 tx != (((dx & ~(uint64_t)0x1FF) + ANTD) & CLOCK_MASK)))
	return REASON("line %u: TX_STAMP is not dx on the grid plus the "
		      "antenna delay: %s", i, l);
    for (size_t k = 0; k < sizeof(d_leads) / sizeof(d_leads[0]); k++)
	if (d_leads[k].index == i % per &&
	    (cycle_kinds[i % per] != 'D' || !field_u64(l, "lead_us", &lead) ||
	     lead != d_leads[k].lead_us))
	    return REASON("line %u: not D at %" PRIu32 " us: %s", i,
			  d_leads[k].lead_us, l);
    return NULL;
}

static struct stub stub;

/* How long the receiver had listened at the last TRXOFF before frame k,
 * in microseconds, as the model saw it, for the frames of a step that
 * sets listen_watch: _dw1000_txrx_off(), which the inline
 * dw1000_txrx_off() calls, taken by the linker (-Wl,--wrap=
 * _dw1000_txrx_off, tests/tests-probe.sh). UINT32_MAX where the
 * receiver was down. */
static bool     listen_watch;
static uint32_t listened_us[FRAMES_MAX];

void __real__dw1000_txrx_off(dw1000_t *dw, uint32_t clear);
void __wrap__dw1000_txrx_off(dw1000_t *dw, uint32_t clear);

void
__wrap__dw1000_txrx_off(dw1000_t *dw, uint32_t clear)
{
    uint64_t on, off;

    if (listen_watch && seqtx_lines < FRAMES_MAX) {
	const bool up = dw1000_emulation_rx_state(g_emulation, &on, &off);

	listened_us[seqtx_lines] = up && on != UINT64_MAX
	    ? (uint32_t)(on * 1000000u / DW1000_TIME_CLOCK_HZ) : UINT32_MAX;
    }
    __real__dw1000_txrx_off(dw, clear);
}

/* Under rxon a cycle's first frame follows a receiver that listened a
 * gap, as every other frame does: the die read before it takes the
 * receiver down, starts it again and waits a gap. */
static const char *
step_rxon_first_listened(void)
{
    const unsigned per = sizeof(cycle_kinds) - 1;
    const struct dw1000_probe_seq_params p = params(CYCLES, true, true);

    stub_reset(&stub);
    nlines = 0;
    seqtx_lines = 0;
    for (unsigned k = 0; k < FRAMES_MAX; k++)
	listened_us[k] = UINT32_MAX;
    listen_watch = true;
    const struct dw1000_probe_seq_send_result r =
	dw1000_probe_seq_send_run(&dw, &p, "sender", collect);
    listen_watch = false;

    if (r.failed)
	return REASON("refused, %d", (int)r.refusal);
    for (unsigned c = 1; c < CYCLES; c++)
	if (listened_us[c * per] == UINT32_MAX ||
	    listened_us[c * per] < p.gap_us)
	    return REASON("cycle %u's first frame after %" PRIu32 " us of "
			  "listening, wanted the gap, %" PRIu32 " us", c,
			  listened_us[c * per], p.gap_us);
    return NULL;
}

static const char *
step_cycle(void)
{
    const unsigned want = CYCLES * (sizeof(cycle_kinds) - 1);
    const unsigned air  = CYCLES * per_air();
    const struct dw1000_probe_seq_params p = params(CYCLES, true, true);
    const char *tx[FRAMES_MAX];
    const char *why;

    stub_reset(&stub);
    nlines = 0;
    const struct dw1000_probe_seq_send_result r =
	dw1000_probe_seq_send_run(&dw, &p, "sender", collect);

    if (r.failed)
	return REASON("refused, %d", (int)r.refusal);
    if (r.frames != want || r.sent != air || r.cancelled != want - air ||
	r.aired != 0)
	return REASON("%" PRIu32 " frames, %" PRIu32 " sent, %" PRIu32
		      " cancelled, want %u, %u, %u", r.frames, r.sent,
		      r.cancelled, want, air, want - air);
    if (stub.nframes != air)
	return REASON("%u frames on the air, want %u", stub.nframes, air);
    for (unsigned i = 0; i < air; i++)
	if ((why = frame_check(&stub.frames[i], i)) != NULL)
	    return why;
    if (tagged("SEQTX", tx, FRAMES_MAX) != want)
	return REASON("%u SEQTX lines, want %u",
		      tagged("SEQTX", tx, FRAMES_MAX), want);
    for (unsigned i = 0; i < want; i++)
	if ((why = line_check(tx[i], i)) != NULL)
	    return why;
    if (stub.rx_configs < air)
	return REASON("rxon: %u receiver starts for %u frames",
		      stub.rx_configs, want);
    return NULL;
}

/* The receiver never on, and V and L, which turn it on, left out; then
 * L alone, which turns it on once a cycle. */
static const char *
step_never_on(void)
{
    struct dw1000_probe_seq_params p = params(1, false, true);
    const char *tx[FRAMES_MAX];

    p.onsweeps = 0;
    p.listen.listen_us = 0;
    p.listen.idle_us   = 0;
    stub_reset(&stub);
    nlines = 0;
    const struct dw1000_probe_seq_send_result r =
	dw1000_probe_seq_send_run(&dw, &p, "sender", collect);
    const unsigned n = tagged("SEQTX", tx, FRAMES_MAX);
    if (r.failed || r.sent + r.cancelled != n || r.sent == 0 ||
	r.cancelled != 1)
	return REASON("%" PRIu32 " sent, %" PRIu32 " cancelled, %u lines",
		      r.sent, r.cancelled, n);
    if (stub.rx_configs != 0)
	return REASON("%u receiver starts, want none", stub.rx_configs);
    for (unsigned i = 0; i < n; i++)
	if (strstr(tx[i], " off_us=- ") == NULL)
	    return REASON("an off time with the receiver never on: %s", tx[i]);

    p = params(2, false, false);
    p.listen.listen_us = LISTEN_US;
    stub_reset(&stub);
    nlines = 0;
    const struct dw1000_probe_seq_send_result l =
	dw1000_probe_seq_send_run(&dw, &p, "sender", collect);
    const unsigned m = tagged("SEQTX", tx, FRAMES_MAX);
    if (l.failed || l.sent != m || m != 2 * 10)
	return REASON("L alone: %" PRIu32 " sent, %u lines, want 20",
		      l.sent, m);
    if (stub.rx_configs != 2)
	return REASON("L alone: %u receiver starts, want 2", stub.rx_configs);
    for (unsigned i = 0; i < m; i++)
	if ((field_kind(tx[i]) == 'L') == (strstr(tx[i], " off_us=- ") != NULL))
	    return REASON("L alone: an off time where L is not: %s", tx[i]);
    return NULL;
}

/* The arrivals, from the sender's TX_STAMP: a receiver clock RX_PPM fast,
 * wrapping its 40 bits half-way through the run. */
static bool
stamp_arrivals(const char **tx, unsigned n)
{
    uint64_t t0 = 0, last = 0;

    /* The receiver's clock from the first frame on, its rate's. */
    for (unsigned i = 0; i < n; i++) {
	uint64_t ts, seq;

	if (!field_u64(tx[i], "tx", &ts) || !field_u64(tx[i], "seq", &seq) ||
	    seq <= last)
	    return false;
	last = seq;
	if (i == 0)
	    t0 = ts;
	const uint64_t d = (ts - t0) & CLOCK_MASK;
	stub.frames[i].rx = d + (d * RX_PPM + 500000) / 1000000;
    }
    /* Set so that the middle frame lands 1000 ticks short of the wrap. */
    const uint64_t r0 = (CLOCK_MASK + 1) - stub.frames[n / 2].rx - 1000;
    for (unsigned i = 0; i < n; i++)
	stub.frames[i].rx = (stub.frames[i].rx + r0) & CLOCK_MASK;
    return true;
}

static const char *
step_receive(const char *dir)
{
    static char txlines[FRAMES_MAX][DW1000_PROBE_RECORD_MAX];
    const char *tx[FRAMES_MAX];
    const char *rx[FRAMES_MAX];
    const struct dw1000_probe_seq_params p = params(CYCLES, true, true);
    unsigned n;

    /* The sender's run, again: its lines and its frames. */
    stub_reset(&stub);
    nlines = 0;
    (void)dw1000_probe_seq_send_run(&dw, &p, "sender", collect);
    if (dir != NULL && !write_lines(dir, "tx.log"))
	return REASON("cannot write %s/tx.log", dir);
    /* The lines of the frames on the air: C's stays in tx.log only. */
    const unsigned all = tagged("SEQTX", tx, FRAMES_MAX);
    n = 0;
    for (unsigned i = 0; i < all; i++)
	if (strstr(tx[i], " status=cancelled ") == NULL)
	    snprintf(txlines[n++], sizeof(txlines[0]), "%s", tx[i]);
    if (n != stub.nframes || n == 0 || n == all)
	return REASON("%u lines on the air of %u for %u frames", n, all,
		      stub.nframes);
    for (unsigned i = 0; i < n; i++)
	tx[i] = txlines[i];
    if (!stamp_arrivals(tx, n))
	return "an SEQTX line without its stamp or out of order";

    pthread_mutex_lock(&stub.lock);
    stub.replay = true;
    pthread_mutex_unlock(&stub.lock);
    dw1000_emulation_rx_default(g_emulation,
	&(struct dw1000_emulation_rx_plan){
	    .carrier_integrator = RX_CARINT,
	    .diag               = { .rxtofs = RX_TOFS } });
    nlines = 0;
    const struct dw1000_probe_seq_receive_result r =
	dw1000_probe_seq_receive_run(&dw, 2, &p, "receiver", collect);
    dw1000_emulation_rx_default(g_emulation, NULL);
    if (dir != NULL && !write_lines(dir, "rx.log"))
	return REASON("cannot write %s/rx.log", dir);

    if (r.failed || r.received != n || r.foreign != 0 || r.overrun != 0)
	return REASON("%" PRIu32 " received, %" PRIu32 " foreign, %" PRIu32
		      " overrun, want %u", r.received, r.foreign, r.overrun, n);
    if (tagged("SEQRX", rx, FRAMES_MAX) != n)
	return "an SEQRX line short";
    for (unsigned i = 0; i < n; i++) {
	uint64_t seq, want, ts, ttcki;
	int64_t  ci, tofs;

	if (!field_u64(rx[i], "seq", &seq) ||
	    !field_u64(tx[i], "seq", &want) || seq != want ||
	    field_kind(rx[i]) != field_kind(tx[i]) ||
	    !field_u64(rx[i], "rx", &ts) || ts != stub.frames[i].rx ||
	    !field_i64(rx[i], "carint", &ci) || ci != RX_CARINT ||
	    !field_i64(rx[i], "rxtofs", &tofs) || tofs != RX_TOFS ||
	    !field_u64(rx[i], "rxttcki", &ttcki) || ttcki != RX_TTCKI)
	    return REASON("line %u: %s", i, rx[i]);
    }
    return NULL;
}

/* The frames of the last sender run, replayed with the first one's CRC
 * damaged: that one no line, the chip's rejection counted under rej_fce
 * and no other reason, every other frame received. */
static const char *
step_receive_rejected(void)
{
    const struct dw1000_probe_seq_params p = params(CYCLES, true, true);
    const char *rx[FRAMES_MAX];
    unsigned n;

    pthread_mutex_lock(&stub.lock);
    n = stub.nframes;
    stub.delivered = 0;
    stub.replay    = true;
    if (n > 0)
	stub.frames[0].data[stub.frames[0].len - 1] ^= 0xff;
    pthread_mutex_unlock(&stub.lock);
    if (n == 0)
	return "no frames to replay";
    nlines = 0;
    end_line[0] = '\0';
    const struct dw1000_probe_seq_receive_result r =
	dw1000_probe_seq_receive_run(&dw, 2, &p, "receiver", collect);
    if (r.failed || r.received != n - 1 || r.foreign != 0 ||
	r.rejected != 1 || r.rejected_by[DW1000_PROBE_REJECT_FCE] != 1)
	return REASON("%" PRIu32 " received, %" PRIu32 " rejected, %" PRIu32
		      " by its CRC, want %u, 1, 1", r.received, r.rejected,
		      r.rejected_by[DW1000_PROBE_REJECT_FCE], n - 1);
    if (tagged("SEQRX", rx, FRAMES_MAX) != n - 1)
	return "a SEQRX line for the damaged frame";
    if (strstr(end_line, " rejected=1 rej_sfdto=0 rej_phe=0 rej_rfsl=0"
			 " rej_fce=1 rej_lde=0 rej_filtered=0 rej_cut=0 ")
	== NULL)
	return REASON("END: %s", end_line);
    return NULL;
}

/* --len: every frame on the air that PSDU length, the role's fields
 * first and zeros after them; the SETUP line says len=; a length out of
 * 14 to 127 refused before anything is sent. */
static const char *
step_len(void)
{
    struct dw1000_probe_seq_params p = params(1, false, false);
    const char *tx[FRAMES_MAX];
    static const uint8_t zeros[DW1000_PROBE_LEN_MAX];

    p.len = DW1000_PROBE_LEN_MAX;
    stub_reset(&stub);
    repro_clear();
    const struct dw1000_probe_seq_send_result r =
	dw1000_probe_seq_send_run(&dw, &p, "sender", collect);
    const unsigned n = tagged("SEQTX", tx, FRAMES_MAX);
    if (r.failed || r.sent != n || n == 0 || stub.nframes != n)
	return REASON("%" PRIu32 " sent, %u lines, %u on the air", r.sent, n,
		      stub.nframes);
    for (unsigned i = 0; i < stub.nframes; i++) {
	const struct onair *f = &stub.frames[i];

	if (f->len != DW1000_PROBE_LEN_MAX || memcmp(f->data, "adv", 3) != 0 ||
	    memcmp(f->data + DW1000_PROBE_SEQ_FRAME_LEN, zeros,
		   DW1000_PROBE_LEN_MAX - DW1000_CRC_LENGTH -
		   DW1000_PROBE_SEQ_FRAME_LEN) != 0)
	    return REASON("frame %u: %zu octets, not the role's padded to %u",
			  i, f->len, DW1000_PROBE_LEN_MAX);
    }
    if (strstr(setup_line, " len=127 ") == NULL)
	return REASON("SETUP: %s", setup_line);

    p.len = DW1000_PROBE_LEN_MIN - 1;
    nlines = 0;
    const struct dw1000_probe_seq_send_result bad =
	dw1000_probe_seq_send_run(&dw, &p, "sender", collect);
    if (!bad.failed || bad.refusal != DW1000_PROBE_SEQ_REFUSED_PARAMS ||
	nlines != 0)
	return REASON("len 13: failed=%d refusal=%d, %u lines",
		      (int)bad.failed, (int)bad.refusal, nlines);
    return NULL;
}

#if DW1000_WITH_TEST_FORCE
/* --force: the blocks held from before SETUP to after END, the SEQ
 * banner and END with the registers as read back then, PARAMS with the
 * names; given back after the run, and a run without them reads `-`. */
static const char *
step_force(void)
{
    struct dw1000_probe_seq_params p = params(1, false, false);
    const char *seq[1];
    uint8_t     pm;
    uint32_t    rf;

    p.force = DW1000_PROBE_SEQ_FORCE_SYS | DW1000_PROBE_SEQ_FORCE_LDO;
    stub_reset(&stub);
    repro_clear();
    nlines = 0;
    const struct dw1000_probe_seq_send_result r =
	dw1000_probe_seq_send_run(&dw, &p, "sender", collect);
    if (r.failed || r.sent == 0)
	return REASON("failed=%d refusal=%d sent=%" PRIu32, (int)r.failed,
		      (int)r.refusal, r.sent);
    if (tagged("SEQ", seq, 1) != 1 ||
	strstr(seq[0], " force=sys,ldo pmsc_ctrl0=0x02 rf_conf=0x001f0000 ")
	== NULL)
	return REASON("SEQ: %s", tagged("SEQ", seq, 1) ? seq[0] : "none");
    if (strstr(end_line, " pmsc_ctrl0=0x02 rf_conf=0x001f0000 ") == NULL)
	return REASON("END: %s", end_line);
    if (strstr(params_line, " force=sys,ldo ") == NULL)
	return REASON("PARAMS: %s", params_line);
    dw1000_test_force_read(&dw, &pm, &rf);
    if ((pm & 0x0f) != 0 || (rf & 0x001fe000) != 0)
	return REASON("after the run: PMSC_CTRL0 0x%02x, RF_CONF 0x%08" PRIx32,
		      pm, rf);

    p.force = 0;
    stub_reset(&stub);
    repro_clear();
    nlines = 0;
    (void)dw1000_probe_seq_send_run(&dw, &p, "sender", collect);
    if (tagged("SEQ", seq, 1) != 1 ||
	strstr(seq[0], " force=- pmsc_ctrl0=- rf_conf=- ") == NULL)
	return REASON("SEQ, none forced: %s",
		      tagged("SEQ", seq, 1) ? seq[0] : "none");
    if (strstr(end_line, " pmsc_ctrl0=- rf_conf=- ") == NULL)
	return REASON("END, none forced: %s", end_line);

    p.force = 0x10;
    nlines = 0;
    const struct dw1000_probe_seq_send_result bad =
	dw1000_probe_seq_send_run(&dw, &p, "sender", collect);
    if (!bad.failed || bad.refusal != DW1000_PROBE_SEQ_REFUSED_PARAMS ||
	nlines != 0)
	return REASON("force 0x10: failed=%d refusal=%d, %u lines",
		      (int)bad.failed, (int)bad.refusal, nlines);
    return NULL;
}
#endif

/* The frames a cycle sends, as the validation counts them, against the
 * cycle the run sends; and the cycles refused where its frame numbers
 * would wrap. */
static const char *
step_cycle_frames(void)
{
    struct dw1000_probe_seq_params p = params(1, true, true);
    const uint32_t per = dw1000_probe_seq_cycle_frames(&p);

    if (per != sizeof(cycle_kinds) - 1)
	return REASON("%" PRIu32 " frames a cycle, the cycle sends %zu",
		      per, sizeof(cycle_kinds) - 1);
    p.cycles = UINT32_MAX / per;
    if (!dw1000_probe_seq_params_valid(&p, NULL))
	return REASON("%" PRIu32 " cycles refused", p.cycles);
    p.cycles++;
    if (dw1000_probe_seq_params_valid(&p, NULL))
	return REASON("%" PRIu32 " cycles of %" PRIu32 " frames taken",
		      p.cycles, per);
    return NULL;
}

/* A swept D within the preamble airtime (about 138 us at the bench's
 * preamble 128, 6.8 Mb/s) is refused before anything is emitted, as
 * the two leads are: the chip would refuse it as late every cycle. */
static const char *
step_dsweep_airtime(void)
{
    struct dw1000_probe_seq_params p = params(1, true, false);

    p.dsweeps      = 2;
    p.dsweep_us[0] = 7000;
    p.dsweep_us[1] = 100;
    nlines = 0;
    const struct dw1000_probe_seq_send_result r =
	dw1000_probe_seq_send_run(&dw, &p, "sender", collect);

    if (!r.failed || r.refusal != DW1000_PROBE_SEQ_REFUSED_LEAD)
	return REASON("a 100 us swept D was not refused (%d)",
		      (int)r.refusal);
    if (nlines != 0)
	return REASON("%u lines emitted by a refused run", nlines);
    return NULL;
}

/* The parser the shells share. */
static const char *
step_parse_ms(void)
{
    uint32_t v[4];

    if (dw1000_probe_seq_parse_ms("16,2", v, 4) != 2 ||
	v[0] != 16000 || v[1] != 2000)
	return "16,2";
    if (dw1000_probe_seq_parse_ms("0.1,0.25,5", v, 4) != 3 ||
	v[0] != 100 || v[1] != 250 || v[2] != 5000)
	return "0.1,0.25,5";
    if (dw1000_probe_seq_parse_ms("", v, 4) != 0 ||
	dw1000_probe_seq_parse_ms("1,", v, 4) != 0 ||
	dw1000_probe_seq_parse_ms("0", v, 4) != 0 ||
	dw1000_probe_seq_parse_ms("0.0001", v, 4) != 0 ||
	dw1000_probe_seq_parse_ms("41", v, 4) != 0 ||
	dw1000_probe_seq_parse_ms("1,2,3", v, 2) != 0 ||
	dw1000_probe_seq_parse_ms(".5", v, 4) != 0)
	return "a value refused was taken";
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

/* A run's log reproduces it: each side run with values that are not the
 * defaults, given to the role alone, its PARAMS line says each of them,
 * its SETUP line the build, one END line closes it (tests/probe/repro.h). */
#define REPRO_COMMON                                                    \
    "channel=5", "bitrate=6800", "prf=64", "preamble=128", "pac=8",     \
    "tx_code=10", "rx_code=10", "sfd=standard", "tx_antd=16436",        \
    "rx_antd=16436", "tx_power_req_db=7.5", "dblbuff=0", "rxauto=0",    \
    "rearm_stamp=0", "rt=1"

static const char *
step_repro_send(void)
{
    struct dw1000_probe_seq_params p = params(1, true, true);
    static const char *const want[] = {
	"cycles=1", "first_us=17000", "fired_us=2000",
	"gap_us=5000", "rxon=1", "idleoff=1", "cancel=1", "listen_us=400",
	"listen_idle_us=100", "dsweep_us=7000,12000", "sweep_us=300,1000",
	"onsweep_us=500", REPRO_COMMON, NULL,
    };

    (void)repro_begin(DW1000_PROBE_ROLE_SEQ_SEND, ANTD);
    p.gap_us = 5000;
    stub_reset(&stub);
    repro_clear();
    const struct dw1000_probe_seq_send_result r =
	dw1000_probe_seq_send_run(&dw, &p, "sender", collect);
    if (r.failed)
	return REASON("refused, %d", (int)r.refusal);
    if (strstr(end_line, "END frames=") != end_line)
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines,
		       "sender", "seq end=send", want);
}

static const char *
step_repro_receive(void)
{
    const struct dw1000_probe_seq_params p = params(0, false, false);
    static const char *const want[] = {
	"seconds=1", REPRO_COMMON, NULL,
    };

    (void)repro_begin(DW1000_PROBE_ROLE_SEQ_RECEIVE, ANTD);
    stub_reset(&stub);
    repro_clear();
    const struct dw1000_probe_seq_receive_result r =
	dw1000_probe_seq_receive_run(&dw, 1, &p, "receiver", collect);
    if (r.failed)
	return "the receiver did not start";
    if (strstr(end_line, "END failed=0 elapsed_s=") != end_line ||
	strstr(end_line, " rejected=0 rej_sfdto=0 rej_phe=0 rej_rfsl=0"
			 " rej_fce=0 rej_lde=0 rej_filtered=0 rej_cut=0"
			 " overrun=0 ") == NULL)
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines,
		       "receiver", "seq end=receive", want);
}

int
main(int argc, char *argv[])
{
    char dir[128];
    char sockpath[sizeof(((struct sockaddr_un *)0)->sun_path)];
    pthread_t stub_thread;
    rsvc_t   *rsvc;
    struct dw1000_emulation *emulation;
    struct stat st;
    const char *out = argc > 1 ? argv[1] : NULL;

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
    alarm(20);

    if (!make_socket_dir("seq", dir, sizeof(dir), sockpath,
			 sizeof(sockpath)) ||
	!stub_start(sockpath, &stub_thread) ||
	(rsvc = rsvc_open(sockpath, (char *)"seq", NULL)) == NULL) {
	fprintf(stderr, "seq: cannot start the medium: %s\n",
		strerror(errno));
	return 1;
    }
    emulation = dw1000_emulation_create(rsvc, line_cb, NULL);
    g_emulation = emulation;
    die_watch_emulation = emulation;
    ioline_irq.emulation   = emulation;
    ioline_reset.emulation = emulation;
    spi.emulation          = emulation;

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0 || dw1000_configure(&dw, &radio) != 0) {
	fprintf(stderr, "seq: the chip does not come up\n");
	return 1;
    }

    step("the parser of the leads and sweeps", step_parse_ms());
    step("sender: every cycle's frames, in order", step_cycle());
    step("sender: the receiver never on", step_never_on());
    step("sender: rxon, a cycle's first frame after a gap listening",
	 step_rxon_first_listened());
    step("sender: the frames of a cycle, and the cycles that wrap",
	 step_cycle_frames());
    step("sender: a swept D within the airtime refused",
	 step_dsweep_airtime());
    step("sender: --len pads every frame", step_len());
#if DW1000_WITH_TEST_FORCE
    step("sender: --force holds the blocks for the run", step_force());
#endif
    step("receiver: one SEQRX line per frame, its stamp, carint and "
	 "tracking",
	 step_receive(out));
    step("receiver: a frame the chip rejects counted by its reason",
	 step_receive_rejected());
    step("reproducible from its log: seq send", step_repro_send());
    step("reproducible from its log: seq receive",
	 step_repro_receive());

    dw1000_txrx_off(&dw);
    dw1000_emulation_stop(emulation);
    rsvc_close(rsvc);
    pthread_join(stub_thread, NULL);
    dw1000_emulation_destroy(emulation);
    close(stub.fd);
    unlink(sockpath);
    step("every die value read with the chip idle, 1 ms after the receiver"
	 " stopped", die_watch_verdict(&die_watch_all, 1, reason,
				       sizeof(reason)));
    step("cleanup", (rmdir(dir) == 0 && stat(dir, &st) < 0 && errno == ENOENT)
		    ? NULL : REASON("%s is still there", dir));

    return failures == 0 ? 0 : 1;
}

// Local Variables:
// mode: c
// c-basic-offset: 4
// End:
