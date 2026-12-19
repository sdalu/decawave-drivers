/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The check role (<dw1000/probe/check.h>) and the rxclear role
 * (<dw1000/probe/rxclear.h>) against port/emulation.
 *
 *  - THE PASS. A sound node passes nine checks, spi_tx skipping without
 *    --air: one line each, six for speeds, then
 *    `CHECK result=ok checks=10 ok=9 skipped=1`. The reset line reads DEV_ID 0xffffffff
 *    held and 0xdeca0130 released. The DEV_ID reads are made at the
 *    speed their line names, counted on the bus through the port's speed
 *    switch and transfers, wrapped by the linker. Nothing is sent. The
 *    chip is left as it was found: SYS_MASK, SYS_CFG, and with no reset
 *    line EUI, DX_TIME and USR_SFD.
 *
 *  - THE RADIO. spi_rx reads with the receiver on and passes; with --air
 *    spi_tx sends, each send completed, and passes, the medium counting
 *    as many frames as its line. A fault armed only while the receiver
 *    is on fails spi_rx alone, the idle checks passing; one armed only
 *    while the transmitter is on fails spi_tx alone.
 *
 *  - THE FAULTS. The model's SPI fault hook damages reads: DEV_ID read
 *    all ones, all zeros or with a bit stuck fails spi_read and speeds,
 *    each counted by its kind; a bit stuck on EUI fails spi_write, on
 *    USR_SFD spi_long, each naming the first wrong octet. A chip that
 *    answers with its reset held fails reset.
 *
 *  - THE IRQ LINE. The check reads the line through the port's
 *    _dw1000_ioline_get(), the model's IRQS: irq passes. Held stuck low
 *    or high by the model's test hook it fails; with no IRQ line
 *    configured, or CPLOCK cleared, it skips. With SYS_MASK read back
 *    all ones, the mask is still restored: from the driver's copy.
 *
 *  - THE COUNT. 0 and DW1000_PROBE_CHECK_READS_MAX + 1 reads are
 *    refused, nothing emitted.
 *
 *  - RXCLEAR. Double buffered, RXAUTR clear, a sender on the air: every
 *    part runs, and the parts the bench has measured read as it did.
 *    Single buffered it skips (reason=single); with no sender it skips
 *    after the first trial's wait (reason=no-frames). A sender whose
 *    frames come further apart than a wait lands no clear trial, and
 *    every part is still written.
 *
 *  - THE SENSORS REFUSED. Every SAR read refused: a temperature run
 *    writes no TEMP line, and its settle rule gives up on the clock.
 *
 * The medium is a thread in this process that answers every request,
 * counts the sends and reports each complete STUB_AIR_US after it. The
 * whole run is under alarm(60).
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
#include <time.h>
#include <unistd.h>

#include "dw1000/probe/check.h"
#include "dw1000/probe/rxclear.h"
#include "dw1000/probe/solo.h"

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

#if !defined(DW1000_EMULATION_TEST_HOOKS)
#error "the check test damages reads through the model's test hooks"
#endif

#define COUNT      1000u
#define TENTH      (COUNT / 10)
#define LINES_MAX  32

/* A send's time on the stub's air, before its completion: the reads
 * spi_tx makes after the send fall in it. */
#define STUB_AIR_US 2000u

/* spi_tx's frames for COUNT reads, DW1000_PROBE_CHECK_TX_READS a frame */
#define TX_FRAMES  ((COUNT + DW1000_PROBE_CHECK_TX_READS - 1) /	\
		    DW1000_PROBE_CHECK_TX_READS)

static dw1000_t                 dw;
static struct dw1000_emulation *emulation;


/*----------------------------------------------------------------------*/
/* The bus: the speed, and the DEV_ID reads made at each                */
/*----------------------------------------------------------------------*/

void __real__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __real__dw1000_spi_low_speed(dw1000_spi_driver_t *spi);
void __wrap__dw1000_spi_low_speed(dw1000_spi_driver_t *spi);
void __real__dw1000_spi_high_speed(dw1000_spi_driver_t *spi);
void __wrap__dw1000_spi_high_speed(dw1000_spi_driver_t *spi);

static bool     high_speed;
static uint32_t id_reads[2];    /* DEV_ID reads, [0] low, [1] high */

void
__wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    if ((hdr[0] & 0x3F) == DW1000_REG_DEV_ID)
	id_reads[high_speed ? 1 : 0]++;
    __real__dw1000_spi_recv(spi, hdr, hdrlen, data, datalen);
}

void
__wrap__dw1000_spi_low_speed(dw1000_spi_driver_t *spi)
{
    high_speed = false;
    __real__dw1000_spi_low_speed(spi);
}

void
__wrap__dw1000_spi_high_speed(dw1000_spi_driver_t *spi)
{
    high_speed = true;
    __real__dw1000_spi_high_speed(spi);
}


/*----------------------------------------------------------------------*/
/* The stub medium: every request answered, the sends counted, each     */
/* completed                                                            */
/*----------------------------------------------------------------------*/

struct stub {
    int             fd;
    pthread_mutex_t lock;
    unsigned        sent;
    bool            sending;    /* a frame for every receiver enable   */
    bool            sparse;     /* with sending, a frame only when
                                   STUB_SPARSE_US have passed since the
                                   last one                            */
    uint64_t        last_us;    /* the last frame sent while sparse, 0
                                   for none yet                        */
    unsigned        delivered;  /* frames handed to the node so far    */
};

static struct stub stub;

/* A sparse sender's gap, past DW1000_PROBE_RXCLEAR_WAIT_US */
#define STUB_SPARSE_US 60000u

static uint64_t
stub_now_us(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

/* The send @p in complete, STUB_AIR_US after it reached the medium. */
static void
stub_tx_done(struct stub *s, const struct sockaddr_un *peer,
	     socklen_t peerlen, const struct dw1000_driver_iopkt *in)
{
    struct dw1000_driver_iopkt out;

    dw1000_sleep(STUB_AIR_US);
    memset(&out, 0, sizeof(out));
    out.drvid             = in->drvid;
    out.type              = DW1000_RSVC_TX_DONE;
    out.tx_done.timestamp = (DW1000_CLOCK_ROUNDUP(dw1000_emulation_clock())
			     + in->tx.antenna_delay) &
			    ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    out.tx_done.seq       = in->tx.seq;
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &out,
	      offsetof(struct dw1000_driver_iopkt, tx_done.seq) +
	      sizeof(out.tx_done.seq));
}

/* A sender on the air, when the step asks for one: a 12-octet frame and
 * its FCS for every receiver enable the node writes (RX_CONFIG: a host
 * RXENAB, not one RXAUTR makes), raising the interrupt line, stamped now.
 * rxclear's trials enable once per frame they wait for. */
static void
stub_rx(struct stub *s, const struct sockaddr_un *peer, socklen_t peerlen)
{
    static const uint8_t frame[12] = {
	'P', 'R', 'O', 'B', 'E', 'R', 'X', 'F', 'R', 'A', 'M', 'E',
    };
    struct dw1000_driver_iopkt out;
    const uint16_t fcs = crc16_ccitt(frame, sizeof(frame));

    memset(&out, 0, sizeof(out));
    out.drvid        = 0;
    out.type         = DW1000_RSVC_RX;
    out.rx.timestamp = DW1000_CLOCK_ROUNDUP(dw1000_emulation_clock()) &
		       ((1ull << DW1000_TIME_CLOCK_BITS) - 1);
    memcpy(out.rx.frame, frame, sizeof(frame));
    out.rx.frame[sizeof(frame)]     = (uint8_t)(fcs & 0xff);
    out.rx.frame[sizeof(frame) + 1] = (uint8_t)(fcs >> 8);
    pthread_mutex_lock(&s->lock);
    s->delivered++;
    pthread_mutex_unlock(&s->lock);
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0, RSVC_HDR_FLG_INTERRUPT,
	      &out, offsetof(struct dw1000_driver_iopkt, rx.frame) +
	      sizeof(frame) + 2);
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
	stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	if (hdr.type == RSVC_CLOSE)
	    break;
	if (hdr.type != RSVC_UWB_IO)
	    continue;

	const size_t paylen = (size_t)n - sizeof(hdr);
	memset(&in, 0, sizeof(in));
	memcpy(&in, buf + sizeof(hdr), paylen < sizeof(in) ? paylen
							   : sizeof(in));
	if (in.type == DW1000_RSVC_TX) {
	    pthread_mutex_lock(&s->lock);
	    s->sent++;
	    pthread_mutex_unlock(&s->lock);
	    stub_tx_done(s, &peer, peerlen, &in);
	} else if (in.type == DW1000_RSVC_RX_CONFIG) {
	    pthread_mutex_lock(&s->lock);
	    bool sending = s->sending;
	    if (sending && s->sparse) {
		const uint64_t now = stub_now_us();

		sending = s->last_us == 0 ||
			  now - s->last_us >= STUB_SPARSE_US;
		if (sending)
		    s->last_us = now;
	    }
	    pthread_mutex_unlock(&s->lock);
	    if (sending)
		stub_rx(s, &peer, peerlen);
	}
    }
    return NULL;
}

static unsigned
stub_sent(void)
{
    pthread_mutex_lock(&stub.lock);
    const unsigned n = stub.sent;
    pthread_mutex_unlock(&stub.lock);
    return n;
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

static struct dw1000_probe_check_result result;

/* A run of @p count reads, spi_tx sending with @p tx, its lines collected and
 * printed, the bus counts fresh. */
static void
run_tx(uint32_t count, bool tx)
{
    const struct dw1000_probe_check_params p = { .reads = count, .air = tx };

    nlines      = 0;
    id_reads[0] = id_reads[1] = 0;
    result = dw1000_probe_check_run(&dw, &p, "node", collect);
    for (unsigned i = 0; i < nlines; i++)
	printf("%s\n", lines[i]);
}

static void
run(uint32_t count)
{
    run_tx(count, false);
}

/* The line that starts with @p head (`CHECK check=spi_read speed=high`
 * and a space), or NULL. */
static const char *
line_of(const char *head)
{
    char pat[96];

    snprintf(pat, sizeof(pat), "CHECK %s ", head);
    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], pat, strlen(pat)) == 0)
	    return lines[i];
    return NULL;
}

/* Whether the line of @p head holds every " key=value" of @p want, a
 * space-separated list. */
static const char *
want_line(const char *head, const char *want)
{
    const char *l = line_of(head);
    char        copy[256];

    if (l == NULL)
	return REASON("no line '%s'", head);
    snprintf(copy, sizeof(copy), "%s", want);
    for (char *kv = strtok(copy, " "); kv != NULL; kv = strtok(NULL, " ")) {
	char pat[96];

	snprintf(pat, sizeof(pat), " %s ", kv);
	if (strstr(l, pat) == NULL)
	    return REASON("'%s' lacks %s: %s", head, kv, l);
    }
    if (strstr(l, " node=node role=check run=-") == NULL)
	return REASON("'%s': origin: %s", head, l);
    return NULL;
}

/* The summary line, and the result as the role returned it. */
static const char *
want_summary(const char *word, uint32_t ok, uint32_t failed,
	     uint32_t skipped)
{
    char want[128];

    snprintf(want, sizeof(want), "CHECK result=%s checks=10 ok=%" PRIu32
	     " failed=%" PRIu32 " skipped=%" PRIu32
	     " node=node role=check run=-", word, ok, failed, skipped);
    if (nlines == 0 || strcmp(lines[nlines - 1], want) != 0)
	return REASON("summary: '%s', want '%s'",
		      nlines ? lines[nlines - 1] : "", want);
    if (result.refused || result.checks != 10 || result.ok != ok ||
	result.failed != failed || result.skipped != skipped)
	return REASON("result: %" PRIu32 " checks, %" PRIu32 " ok, %" PRIu32
		      " failed, %" PRIu32 " skipped", result.checks,
		      result.ok, result.failed, result.skipped);
    return NULL;
}

static struct dw1000_probe_rxclear_result rxresult;

/* An rxclear run, its lines collected and printed. */
static void
run_rxclear(void)
{
    nlines   = 0;
    rxresult = dw1000_probe_rxclear_run(&dw, "node", collect);
    for (unsigned i = 0; i < nlines; i++)
	printf("%s\n", lines[i]);
}

/* The RXCLEAR line that starts with @p head and a space, or NULL. */
static const char *
rx_line_of(const char *head)
{
    char pat[96];

    snprintf(pat, sizeof(pat), "RXCLEAR %s ", head);
    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], pat, strlen(pat)) == 0)
	    return lines[i];
    return NULL;
}

/* An rxclear run that measured nothing: its one line, exactly, and its
 * END line. */
static const char *
want_rxclear_skip(const char *line, const char *word)
{
    char want[DW1000_PROBE_RECORD_MAX];

    if (nlines != 1 || strcmp(lines[0], line) != 0)
	return REASON("%u lines, the first '%s', want '%s'", nlines,
		      nlines ? lines[0] : "", line);
    snprintf(want, sizeof(want), "END result=skip reason=%s parts=0"
	     " landed=0 node=node role=rxclear run=-", word);
    if (strcmp(end_line, want) != 0)
	return REASON("END '%s', want '%s'", end_line, want);
    if (rxresult.skip == DW1000_PROBE_RXCLEAR_SKIP_NONE ||
	strcmp(dw1000_probe_rxclear_skip_name(rxresult.skip), word) != 0)
	return REASON("skip %d, want %s", (int)rxresult.skip, word);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* The steps                                                            */
/*----------------------------------------------------------------------*/

static dw1000_config_t config;

/* Every check passes, in order, at the speeds its lines name; nothing on
 * the air; SYS_MASK, SYS_CFG and CHAN_CTRL (the radio) as they were. */
static const char *
step_pass(void)
{
    static const char *const order[] = {
	"check=reset", "check=spi_read", "check=spi_write",
	"check=spi_long", "check=speeds part=spi_read speed=low",
	"check=speeds part=spi_write speed=low",
	"check=speeds part=spi_long speed=low",
	"check=speeds part=spi_read speed=high",
	"check=speeds part=spi_write speed=high",
	"check=speeds part=spi_long speed=high",
	"check=spi_rx speed=high", "check=spi_tx", "check=irq", "check=clock", "check=tempvbat", "result=ok",
    };
    const unsigned sent = stub_sent();
    const uint32_t mask = _dw1000_reg_read32(&dw, DW1000_REG_SYS_MASK, 0);
    const uint32_t cfg  = _dw1000_reg_read32(&dw, DW1000_REG_SYS_CFG, 0);
    const uint32_t chan = _dw1000_reg_read32(&dw, DW1000_REG_CHAN_CTRL, 0);
    const char    *why;

    run(COUNT);
    if (nlines != sizeof(order) / sizeof(order[0]))
	return REASON("%u lines, want %zu", nlines,
		      sizeof(order) / sizeof(order[0]));
    for (unsigned i = 0; i < nlines; i++) {
	char pat[96];

	snprintf(pat, sizeof(pat), "CHECK %s ", order[i]);
	const char *word = strcmp(order[i], "check=spi_tx") == 0
			 ? " result=skip " : " result=ok ";

	if (strncmp(lines[i], pat, strlen(pat)) != 0 ||
	    (i + 1 < nlines && strstr(lines[i], word) == NULL))
	    return REASON("line %u, want '%s ...%s': %s", i, order[i], word,
			  lines[i]);
    }
    if ((why = want_line("check=reset", "held=0xffffffff"
			 " released=0xdeca0130 init=ok")) != NULL ||
	(why = want_line("check=spi_read speed=high",
			 "count=1000 bad=0 ones=0 zeros=0 other=0")) != NULL ||
	(why = want_line("check=spi_write speed=high",
			 "writes=212 bad=0 first=- restored=1")) != NULL ||
	(why = want_line("check=spi_long speed=high",
			 "writes=658 bad=0 first=- restored=1")) != NULL ||
	(why = want_line("check=speeds part=spi_read speed=low",
			 "count=100 bad=0")) != NULL ||
	(why = want_line("check=spi_rx speed=high", "count=1000 bad=0 ones=0"
			 " zeros=0 other=0 rearms=0 frames=0")) != NULL ||
	(why = want_line("check=spi_tx", "count=- bad=- frames=- lost=-"
			 " reason=no-air result=skip")) != NULL ||
	(why = want_line("check=irq", "pin=yes cplock=1 high=1 low=0"))
	    != NULL ||
	(why = want_summary("ok", 9, 0, 1)) != NULL)
	return why;
    /* The reset's two reads and dw1000_initialise()'s at the low speed;
     * spi_read's and spi_rx's at the high one */
    if (id_reads[0] != TENTH + 3 || id_reads[1] != 2 * COUNT + TENTH)
	return REASON("DEV_ID reads: %" PRIu32 " low, %" PRIu32 " high, want"
		      " %u and %u", id_reads[0], id_reads[1], TENTH + 3,
		      2 * COUNT + TENTH);
    if (!high_speed)
	return "the bus is left at the low speed";
    if (stub_sent() != sent)
	return REASON("%u frames sent", stub_sent() - sent);
    if (_dw1000_reg_read32(&dw, DW1000_REG_SYS_MASK, 0) != mask ||
	_dw1000_reg_read32(&dw, DW1000_REG_SYS_CFG, 0) != cfg ||
	_dw1000_reg_read32(&dw, DW1000_REG_CHAN_CTRL, 0) != chan)
	return "SYS_MASK, SYS_CFG or CHAN_CTRL not as they were";
    return NULL;
}

/* The clock and the sensors in their bounds: what the pass rests on. */
static const char *
step_clock_tempvbat(void)
{
    const char *l = line_of("check=clock");
    const char *t = line_of("check=tempvbat");
    long ppm;
    int  temp;
    unsigned vbat;

    if (l == NULL || t == NULL)
	return "no clock or tempvbat line";
    long limit, host_us;
    unsigned long bracket;
    const char *p = strstr(l, " ppm=");
    const char *h = strstr(l, " host_us=");
    if (p == NULL || h == NULL ||
	sscanf(p, " ppm=%ld limit_ppm=%ld bracket_us=%lu", &ppm, &limit,
	       &bracket) != 3 ||
	sscanf(h, " host_us=%ld", &host_us) != 1 ||
	ppm < -limit || ppm > limit)
	return REASON("clock: %s", l);
    /* The limit: the bound, widened by the dating's share over the
     * window, rounded up; the window the long one, 100 ms. */
    const long want = DW1000_PROBE_CHECK_CLOCK_PPM_MAX +
		      (long)((2.0 * (double)bracket * 1e6) / (double)host_us
			     + 1.0);
    if (host_us < 100000 || limit < DW1000_PROBE_CHECK_CLOCK_PPM_MAX ||
	limit > want)
	return REASON("clock: limit_ppm %ld, host_us %ld, want a window of"
		      " 100 ms and at most %ld", limit, host_us, want);
    p = strstr(t, " temp_cdeg=");
    if (p == NULL ||
	sscanf(p, " temp_cdeg=%d vbat_mv=%u", &temp, &vbat) != 2 ||
	temp < DW1000_PROBE_CHECK_TEMP_MIN_CDEG ||
	temp > DW1000_PROBE_CHECK_TEMP_MAX_CDEG ||
	vbat < DW1000_PROBE_CHECK_VBAT_MIN_MV ||
	vbat > DW1000_PROBE_CHECK_VBAT_MAX_MV)
	return REASON("tempvbat: %s", t);
    return NULL;
}

/* Every SAR read refused (TC_SARL read as zeros, which
 * dw1000_read_temp_vbat() refuses, its outputs untouched): a temperature
 * run emits no TEMP line, and its settle rule, fed nothing, gives up on
 * the clock at its give-up time, no window closed. */
static const char *
step_sar_refused(void)
{
    static const struct dw1000_probe_settle_params settle = {
	.interval_ms = 100, .window_s = 1, .windows = 2,
	.threshold_cdeg = 20, .give_up_s = 3,
    };
    const struct dw1000_emulation_spi_fault f = {
	.reg = DW1000_REG_TX_CAL, .clear = 0xff,
    };
    struct dw1000_probe_temperature_result r, s;
    unsigned temp_lines = 0;

    dw1000_emulation_spi_fault(emulation, &f);
    repro_clear();
    r = dw1000_probe_temperature_run(&dw, 1, 100, "node", collect);
    for (unsigned i = 0; i < nlines; i++)
	if (strncmp(lines[i], "TEMP ", 5) == 0)
	    temp_lines++;
    repro_clear();
    s = dw1000_probe_temperature_settle_run(&dw, &settle, "node", collect);
    dw1000_emulation_spi_fault(emulation, NULL);

    if (r.samples != 0 || temp_lines != 0)
	return REASON("samples=%" PRIu32 ", %u TEMP lines, want none",
		      r.samples, temp_lines);
    if (s.settle != DW1000_PROBE_SETTLE_GAVE_UP || nlines == 0 ||
	strstr(lines[nlines - 1], "SETTLE window=0 ") != lines[nlines - 1] ||
	strstr(lines[nlines - 1], " state=gave-up ") == NULL)
	return REASON("want the rule given up on the clock, no window closed:"
		      " %s", nlines > 0 ? lines[nlines - 1] : "no line");
    return NULL;
}

/* No reset line: reset skips, and the registers the checks write keep
 * the values the test gave them. */
static const char *
step_no_reset(void)
{
    uint8_t eui[DW1000_LEN_EUI], dx[DW1000_LEN_DX_TIME];
    uint8_t sfd[DW1000_LEN_USR_SFD], back[DW1000_LEN_USR_SFD];
    const char *why;

    for (size_t i = 0; i < sizeof(sfd); i++)
	sfd[i] = (uint8_t)(0x30 + i);
    memcpy(eui, sfd, sizeof(eui));
    memcpy(dx, sfd + 8, sizeof(dx));
    _dw1000_reg_write(&dw, DW1000_REG_EUI, 0, eui, sizeof(eui));
    _dw1000_reg_write(&dw, DW1000_REG_DX_TIME, 0, dx, sizeof(dx));
    _dw1000_reg_write(&dw, DW1000_REG_USR_SFD, 0, sfd, sizeof(sfd));

    run(COUNT);
    if ((why = want_line("check=reset", "held=- released=- init=-"))
	    != NULL ||
	strstr(line_of("check=reset"), " result=skip ") == NULL ||
	(why = want_summary("ok", 8, 0, 2)) != NULL)
	return why != NULL ? why : "reset: no result=skip";
    _dw1000_reg_read(&dw, DW1000_REG_EUI, 0, back, sizeof(eui));
    if (memcmp(back, eui, sizeof(eui)) != 0)
	return "EUI not restored";
    _dw1000_reg_read(&dw, DW1000_REG_DX_TIME, 0, back, sizeof(dx));
    if (memcmp(back, dx, sizeof(dx)) != 0)
	return "DX_TIME not restored";
    _dw1000_reg_read(&dw, DW1000_REG_USR_SFD, 0, back, sizeof(sfd));
    if (memcmp(back, sfd, sizeof(sfd)) != 0)
	return "USR_SFD not restored";
    if (id_reads[0] != TENTH || id_reads[1] != 2 * COUNT + TENTH)
	return REASON("DEV_ID reads: %" PRIu32 " low, %" PRIu32 " high",
		      id_reads[0], id_reads[1]);
    return NULL;
}

/* One read of DEV_ID in a hundred damaged as @p f says: spi_read and
 * speeds fail, ten and one and one counted under @p kind. */
static const char *
step_dev_id(struct dw1000_emulation_spi_fault f, const char *kind)
{
    char want[96];
    const char *why;

    f.reg   = DW1000_REG_DEV_ID;
    f.every = 100;
    dw1000_emulation_spi_fault(emulation, &f);
    run(COUNT);
    dw1000_emulation_spi_fault(emulation, NULL);

    snprintf(want, sizeof(want), "count=1000 bad=10 %s=10 result=fail",
	     kind);
    if ((why = want_line("check=spi_read speed=high", want)) != NULL)
	return why;
    snprintf(want, sizeof(want), "count=100 bad=1 %s=1 result=fail", kind);
    if ((why = want_line("check=speeds part=spi_read speed=low", want))
	    != NULL ||
	(why = want_line("check=speeds part=spi_read speed=high", want))
	    != NULL ||
	(why = want_line("check=spi_write speed=high", "bad=0 result=ok"))
	    != NULL)
	return why;
    snprintf(want, sizeof(want), "count=1000 bad=10 %s=10 result=fail",
	     kind);
    if ((why = want_line("check=spi_rx speed=high", want)) != NULL)
	return why;
    return want_summary("fail", 5, 3, 2);
}

/* A bit stuck in every read of @p reg: the check of @p head and speeds
 * fail, the first wrong octet named. */
static const char *
step_stuck(int reg, uint8_t set, uint8_t clear, const char *head,
	   const char *first)
{
    const struct dw1000_emulation_spi_fault f = {
	.reg = reg, .set = set, .clear = clear,
    };
    char want[96];
    const char *why;

    dw1000_emulation_spi_fault(emulation, &f);
    run(COUNT);
    dw1000_emulation_spi_fault(emulation, NULL);

    snprintf(want, sizeof(want), "first=%s result=fail", first);
    if ((why = want_line(head, want)) != NULL ||
	(why = want_line("check=spi_read speed=high", "bad=0 result=ok"))
	    != NULL)
	return why;
    return want_summary("fail", 6, 2, 2);
}

/* The model answering with RSTn held: reset fails, the chip comes up. */
static const char *
step_reset_unwired(void)
{
    const char *why;

    dw1000_emulation_reset_ignore_hold(emulation, true);
    run(COUNT);
    dw1000_emulation_reset_ignore_hold(emulation, false);
    if ((why = want_line("check=reset", "held=0xdeca0130"
			 " released=0xdeca0130 init=ok result=fail")) != NULL)
	return why;
    return want_summary("fail", 8, 1, 1);
}

/* rxclear single buffered: one line, nothing measured. */
static const char *
step_rxclear_single(void)
{
    const uint8_t dblbuff = config.dblbuff;

    config.dblbuff = 0;
    run_rxclear();
    config.dblbuff = dblbuff;
    return want_rxclear_skip("RXCLEAR trials=- landed=- lost=- kept=- w1=-"
			     " w2=- w3=- reason=single result=skip node=node"
			     " role=rxclear run=-", "single");
}

/* rxclear double buffered with RXAUTR clear and no sender: the first
 * trial's frame never comes, and the run skips after its wait rather
 * than measure nothing. */
static const char *
step_rxclear_no_sender(void)
{
    const uint8_t dblbuff = config.dblbuff, rxauto = config.rxauto;

    config.dblbuff = 1;
    config.rxauto  = 0;
    run_rxclear();
    config.dblbuff = dblbuff;
    config.rxauto  = rxauto;
    return want_rxclear_skip("RXCLEAR trials=10 landed=0 lost=- kept=- w1=-"
			     " w2=- w3=- reason=no-frames result=skip"
			     " node=node role=rxclear run=-", "no-frames");
}

/* rxclear with a sender whose frames come STUB_SPARSE_US apart, longer
 * than a wait (DW1000_PROBE_RXCLEAR_WAIT_US): the first trial sights
 * it, no clear trial lands, and the run still writes every part, full
 * and narrow at landed=0, rather than skip as if no sender were there. */
static const char *
step_rxclear_sparse(void)
{
    const uint8_t dblbuff = config.dblbuff, rxauto = config.rxauto;

    config.dblbuff = 1;
    config.rxauto  = 0;
    run(COUNT);                 /* its reset brings the node up so */
    pthread_mutex_lock(&stub.lock);
    stub.sending   = true;
    stub.sparse    = true;
    stub.last_us   = 0;
    pthread_mutex_unlock(&stub.lock);
    run_rxclear();
    pthread_mutex_lock(&stub.lock);
    stub.sending   = false;
    stub.sparse    = false;
    pthread_mutex_unlock(&stub.lock);
    config.dblbuff = dblbuff;
    config.rxauto  = rxauto;

    if (rxresult.skip != DW1000_PROBE_RXCLEAR_SKIP_NONE ||
	rxresult.parts != DW1000_PROBE_RXCLEAR_PARTS ||
	nlines != DW1000_PROBE_RXCLEAR_PARTS)
	return REASON("skip %d, %" PRIu32 " parts, %u lines: %s",
		      (int)rxresult.skip, rxresult.parts, nlines, end_line);
    if (strstr(end_line, "END result=ok reason=- parts=7 landed=") !=
	end_line)
	return REASON("END: %s", end_line);
    for (const char *const *p = (const char *const[]){ "part=full",
						       "part=narrow", NULL };
	 *p != NULL; p++) {
	const char *l = rx_line_of(*p);

	if (l == NULL || strstr(l, " landed=0 ") == NULL)
	    return REASON("%s: %s", *p, l != NULL ? l : "no line");
    }
    return NULL;
}

/* rxclear with a sender, double buffered and RXAUTR clear (a check run's
 * reset brings the node up so): every part runs, and the parts the bench
 * has measured read as it did on A2 and a Pi (DW1000.md, "With both
 * buffers held, a status clear of the swinging bits wipes the newer
 * frame's", and the release and off measurements): the full clear loses
 * C every trial, the narrow one keeps it, the host back on a released
 * buffer finds IRQS up, not when that buffer was cleared with the
 * receiver off first, and still up after a full status clear; an off
 * with both buffers held leaves them held, the next frame an overrun and
 * every trial after it stuck. */
static const char *
step_rxclear_with_sender(void)
{
    const uint8_t dblbuff = config.dblbuff, rxauto = config.rxauto;

    config.dblbuff = 1;
    config.rxauto  = 0;
    pthread_mutex_lock(&stub.lock);
    stub.sending   = true;
    pthread_mutex_unlock(&stub.lock);
    run(COUNT);
    run_rxclear();
    pthread_mutex_lock(&stub.lock);
    stub.sending   = false;
    pthread_mutex_unlock(&stub.lock);
    config.dblbuff = dblbuff;
    config.rxauto  = rxauto;

    if (rxresult.skip != DW1000_PROBE_RXCLEAR_SKIP_NONE ||
	rxresult.parts != DW1000_PROBE_RXCLEAR_PARTS ||
	nlines != DW1000_PROBE_RXCLEAR_PARTS)
	return REASON("skip %d, %" PRIu32 " parts, %u lines",
		      (int)rxresult.skip, rxresult.parts, nlines);
    if (strstr(end_line, "END result=ok reason=- parts=7 landed=") !=
	end_line)
	return REASON("END: %s", end_line);

    /* Proportions, not counts: a trial whose frame misses its 50 ms
     * wait (a loaded host) is left out of its part, not failed. */
    const struct { const char *part, *key, *want; } eq[] = {
	{ "full",          "lost",       "landed" },
	{ "narrow",        "kept",       "landed" },
	{ "release",       "irqs",       "landed" },
	{ "release",       "pin",        "landed" },
	{ "release_rxoff", "irqs",       "zero"   },
	{ "release_rxoff", "pin",        "zero"   },
	{ "clear_up",      "irqs",       "landed" },
	{ "clear_up",      "after_irqs", "landed" },
	{ "clear_up",      "after_pin",  "landed" },
	{ "off",           "overrun",    "landed" },
    };
    for (size_t i = 0; i < sizeof(eq) / sizeof(eq[0]); i++) {
	char        head[64];
	unsigned    landed, v;
	const char *l, *k;
	char        key[32];

	snprintf(head, sizeof(head), "part=%s", eq[i].part);
	if ((l = rx_line_of(head)) == NULL)
	    return REASON("no '%s' line", head);
	if (strstr(l, " result=ok node=node role=rxclear run=-") == NULL)
	    return REASON("'%s': its tail: %s", head, l);
	snprintf(key, sizeof(key), " %s=", eq[i].key);
	if ((k = strstr(l, " landed=")) == NULL ||
	    sscanf(k, " landed=%u", &landed) != 1 || landed == 0)
	    return REASON("'%s': nothing landed: %s", head, l);
	if ((k = strstr(l, key)) == NULL ||
	    sscanf(k + strlen(key), "%u", &v) != 1)
	    return REASON("'%s': no%s: %s", head, key, l);
	if (v != (strcmp(eq[i].want, "zero") == 0 ? 0 : landed))
	    return REASON("'%s':%s%u, want %s (landed %u): %s", head, key, v,
			  eq[i].want, landed, l);
    }
    /* decode: every trial whose frame came is counted, as a time or as
     * one before the frame's end; the times are the bench's, the model
     * handing a frame over with no air time. */
    {
	const char *l = rx_line_of("part=decode");
	unsigned    landed = 0, other = 0;
	const char *k;

	if (l == NULL || (k = strstr(l, " landed=")) == NULL ||
	    sscanf(k, " landed=%u other=%u", &landed, &other) != 2 ||
	    landed + other == 0)
	    return REASON("decode: nothing counted: %s", l ? l : "no line");
    }
    /* The off leaves both buffers held: one trial lands, the rest stuck. */
    {
	const char *l = rx_line_of("part=off");

	if (l == NULL || strstr(l, " landed=1 overrun=1 free=0 ") == NULL)
	    return REASON("off: %s", l ? l : "no line");
    }
    return NULL;
}

/* The irq line as the run found it. */
static const char *
step_irq_run(const char *want, uint32_t ok, uint32_t failed,
	     uint32_t skipped)
{
    const char *why;

    run(COUNT);
    if ((why = want_line("check=irq", want)) != NULL)
	return why;
    return want_summary(failed ? "fail" : "ok", ok, failed, skipped);
}

/* The line held at @p level by the model, its pin stuck. */
static const char *
step_irq(int level, const char *want, uint32_t ok, uint32_t failed,
	 uint32_t skipped)
{
    dw1000_emulation_irq_stuck(emulation, level);
    const char *why = step_irq_run(want, ok, failed, skipped);
    dw1000_emulation_irq_stuck(emulation, -1);
    return why;
}

/* No IRQ line configured: _dw1000_ioline_get() says -1, irq skips. */
static const char *
step_irq_no_line(void)
{
    const dw1000_ioline_t irq = config.irq;

    config.irq = DW1000_IOLINE_NONE;
    const char *why = step_irq_run("pin=no cplock=- high=- low=-"
				   " result=skip", 7, 0, 3);
    config.irq = irq;
    return why;
}

/* SYS_MASK read back all ones: the check writes back the driver's copy,
 * which a damaged read cannot change. */
static const char *
step_irq_mask_copy(void)
{
    const struct dw1000_emulation_spi_fault f = {
	.reg = DW1000_REG_SYS_MASK, .set = 0xff,
    };
    const char *why;

    dw1000_emulation_spi_fault(emulation, &f);
    why = step_irq_run("pin=yes cplock=1 high=1 low=0 result=ok", 8, 0, 2);
    dw1000_emulation_spi_fault(emulation, NULL);
    if (why != NULL)
	return why;
    const uint32_t mask = _dw1000_reg_read32(&dw, DW1000_REG_SYS_MASK, 0);
    if (mask != dw1000_interrupt_get_mask(&dw))
	return REASON("SYS_MASK 0x%08" PRIx32 ", the driver's copy 0x%08"
		      PRIx32, mask, dw1000_interrupt_get_mask(&dw));
    return NULL;
}

/* CPLOCK cleared (write one to clear): nothing to unmask, irq skips. */
static const char *
step_irq_no_cplock(void)
{
    _dw1000_reg_write32(&dw, DW1000_REG_SYS_STATUS, 0,
			DW1000_FLG_SYS_STATUS_CPLOCK);
    if (_dw1000_reg_read32(&dw, DW1000_REG_SYS_STATUS, 0) &
	DW1000_FLG_SYS_STATUS_CPLOCK)
	return "the model keeps CPLOCK set";
    return step_irq_run("pin=yes cplock=0 high=- low=- result=skip", 7, 0, 3);
}

static const char *
step_count_refused(void)
{
    const uint32_t counts[] = { 0, DW1000_PROBE_CHECK_READS_MAX + 1 };

    for (unsigned k = 0; k < 2; k++) {
	const struct dw1000_probe_check_params p = { .reads = counts[k] };

	nlines = 0;
	const struct dw1000_probe_check_result r =
	    dw1000_probe_check_run(&dw, &p, "node", collect);
	if (!r.refused || r.checks != 0 || nlines != 0)
	    return REASON("count %" PRIu32 " taken, %u lines", counts[k],
			  nlines);
    }
    return NULL;
}

/* --air: spi_tx sends TX_FRAMES frames, each completed, and passes; the
 * medium counts them; the receiver's check passes beside it. */
static const char *
step_tx(void)
{
    const unsigned sent = stub_sent();
    char           want[128];
    const char    *why;

    run_tx(COUNT, true);
    snprintf(want, sizeof(want), "count=1000 bad=0 ones=0 zeros=0 other=0"
	     " frames=%u lost=0 result=ok", TX_FRAMES);
    if ((why = want_line("check=spi_tx speed=high", want)) != NULL ||
	(why = want_line("check=spi_rx speed=high", "bad=0 result=ok"))
	    != NULL ||
	(why = want_summary("ok", 9, 0, 1)) != NULL)
	return why;
    if (stub_sent() - sent != TX_FRAMES)
	return REASON("%u frames sent, want %u", stub_sent() - sent,
		      TX_FRAMES);
    return NULL;
}

/* Every DEV_ID read all ones, the chip unidentified after reset: reset,
 * spi_read and speeds fail, spi_write and spi_long still run and pass,
 * and the five checks that need an initialised chip skip with
 * reason=no-init rather than restate the failure. */
static const char *
step_not_identified(void)
{
    const struct dw1000_emulation_spi_fault f = {
	.reg = DW1000_REG_DEV_ID, .set = 0xff,
    };
    static const char *const skipped[] = {
	"check=spi_rx", "check=spi_tx", "check=irq", "check=clock",
	"check=tempvbat",
    };
    const char *why;

    dw1000_emulation_spi_fault(emulation, &f);
    run(COUNT);
    dw1000_emulation_spi_fault(emulation, NULL);

    /* The chip brought back up for the steps after, which run with no
     * reset line: a clean run's reset identifies it again. The faulty
     * run's lines are kept for the checks below. */
    static char    kept[LINES_MAX][DW1000_PROBE_RECORD_MAX];
    const unsigned kept_n = nlines;
    const struct dw1000_probe_check_result kept_result = result;

    memcpy(kept, lines, sizeof(lines));
    run(COUNT);
    if (result.failed != 0)
	return "the chip did not come back up once DEV_ID read sound";
    memcpy(lines, kept, sizeof(lines));
    nlines = kept_n;
    result = kept_result;

    if ((why = want_line("check=reset", "released=0xffffffff init=fail"
			 " result=fail")) != NULL ||
	(why = want_line("check=spi_read speed=high", "result=fail"))
	    != NULL ||
	(why = want_line("check=spi_write speed=high", "bad=0 first=-"
			 " restored=1 result=ok")) != NULL ||
	(why = want_line("check=spi_long speed=high", "bad=0 first=-"
			 " restored=1 result=ok")) != NULL)
	return why;
    for (size_t i = 0; i < sizeof(skipped) / sizeof(skipped[0]); i++)
	if ((why = want_line(skipped[i], "reason=no-init result=skip"))
	    != NULL)
	    return why;
    return want_summary("fail", 2, 3, 5);
}

/* --air with TX_TIME read all ones, as a silent bus reads it: the
 * completions still come (the model sends and reports each one), but no
 * TX_STAMP shows a frame that left, so every send is lost and spi_tx
 * fails though every DEV_ID read is good. A completion counted on its
 * own would read lost=0. */
static const char *
step_tx_unstamped(void)
{
    const struct dw1000_emulation_spi_fault f = {
	.reg = DW1000_REG_TX_TIME, .set = 0xff,
    };
    char        want[128];
    const char *why;

    dw1000_emulation_spi_fault(emulation, &f);
    run_tx(COUNT, true);
    dw1000_emulation_spi_fault(emulation, NULL);

    snprintf(want, sizeof(want), "count=1000 bad=0 ones=0 zeros=0 other=0"
	     " frames=%u lost=%u result=fail", TX_FRAMES, TX_FRAMES);
    if ((why = want_line("check=spi_tx speed=high", want)) != NULL)
	return why;
    return want_summary("fail", 8, 1, 1);
}

/* DEV_ID read all ones while the model is in @p when, and only then,
 * with --air: the check of @p head fails, every bad read all ones, and
 * every other bus check passes, @p other_head's among them. */
static const char *
step_radio_fault(enum dw1000_emulation_spi_fault_when when,
		 const char *head, const char *other_head)
{
    const struct dw1000_emulation_spi_fault f = {
	.reg = DW1000_REG_DEV_ID, .set = 0xff, .when = when,
    };
    const char *why;

    dw1000_emulation_spi_fault(emulation, &f);
    run_tx(COUNT, true);
    dw1000_emulation_spi_fault(emulation, NULL);

    if ((why = want_line(head, "zeros=0 other=0 result=fail")) != NULL ||
	(why = want_line(other_head, "bad=0 result=ok")) != NULL ||
	(why = want_line("check=spi_read speed=high", "bad=0 result=ok"))
	    != NULL ||
	(why = want_line("check=speeds part=spi_read speed=low",
			 "bad=0 result=ok")) != NULL ||
	(why = want_line("check=speeds part=spi_read speed=high",
			 "bad=0 result=ok")) != NULL)
	return why;
    /* Every bad read of the failing check reads all ones */
    const char *l = line_of(head);
    unsigned    bad, ones;
    const char *p = strstr(l, " bad=");
    if (p == NULL || sscanf(p, " bad=%u ones=%u", &bad, &ones) != 2 ||
	bad == 0 || ones != bad)
	return REASON("'%s': bad and ones: %s", head, l);
    return want_summary("fail", 8, 1, 1);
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
 * defaults, its own given to the role alone, `force` the application's,
 * its PARAMS line says each of them, its SETUP line the build, one END
 * line closes it (tests/probe/repro.h). */
static const char *
step_repro(void)
{
    struct dw1000_probe_params *rp = repro_begin(DW1000_PROBE_ROLE_CHECK,
                                                 16436);
    static const char *const want[] = {
	"reads=20", "air=1", "force=1",
	"channel=5", "bitrate=6800", "prf=64", "preamble=128", "pac=8",
	"tx_code=10", "rx_code=10", "sfd=standard", "tx_antd=16436",
	"rx_antd=16436", "tx_power_req_db=7.5", "rearm_stamp=0", "rt=1",
	NULL,
    };

    const struct dw1000_probe_check_params sp = { .reads = 20, .air = true };

    rp->force = true;
    repro_clear();
    id_reads[0] = id_reads[1] = 0;
    const struct dw1000_probe_check_result r =
	dw1000_probe_check_run(&dw, &sp, "node", collect);
    if (r.refused)
	return "refused";
    if (strstr(end_line, "END result=") != end_line ||
	!repro_has(end_line, "checks=10"))
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines,
		       "node", "check", want);
}

/* rxclear's log reproduces it: its PARAMS line has the radio and the
 * driver's switches, no key of its own; one END line closes it. */
static const char *
step_repro_rxclear(void)
{
    static const char *const want[] = {
	"channel=5", "bitrate=6800", "prf=64", "preamble=128", "pac=8",
	"tx_code=10", "rx_code=10", "sfd=standard", "tx_antd=16436",
	"rx_antd=16436", "tx_power_req_db=7.5", "dblbuff=0", "rxauto=0",
	"rearm_stamp=0", "rt=1", NULL,
    };
    const uint8_t dblbuff = config.dblbuff;

    (void)repro_begin(DW1000_PROBE_ROLE_RXCLEAR, 16436);
    repro_clear();
    config.dblbuff = 0;
    rxresult = dw1000_probe_rxclear_run(&dw, "node", collect);
    config.dblbuff = dblbuff;
    if (strstr(end_line, "END result=skip reason=single ") != end_line)
	return REASON("END: %s", end_line);
    return repro_check(setup_line, params_line, end_line, end_lines,
		       "node", "rxclear", want);
}

static void
steps(dw1000_ioline_t reset)
{
    const struct dw1000_emulation_spi_fault ones  = { .set = 0xff };
    const struct dw1000_emulation_spi_fault zeros = { .clear = 0xff };
    const struct dw1000_emulation_spi_fault stuck = { .set = 0x01 };

    step("a sound node: every check, at its speed, nothing sent, the chip"
	 " as found", step_pass());
    step("the clock and the sensors in their bounds", step_clock_tempvbat());
    step("every SAR read refused: no TEMP line, the settle rule gives up",
	 step_sar_refused());
    step("rxclear with a sender: every part, as the bench measured",
	 step_rxclear_with_sender());
    step("rxclear with a sender sparser than its wait: every part",
	 step_rxclear_sparse());
    step("the reset line answered while held: reset fails",
	 step_reset_unwired());
    step("count 0, above the most: refused, nothing emitted",
	 step_count_refused());
    step("DEV_ID read all ones: the bus checks run, the radio's skip",
	 step_not_identified());
    step("reproducible from its log: check", step_repro());
    step("reproducible from its log: rxclear", step_repro_rxclear());

    /* No reset line from here: the reset would not damage reads, and the
     * registers the test sets would not survive it */
    config.reset = DW1000_IOLINE_NONE;
    step("no reset line: reset skips, the registers restored",
	 step_no_reset());
    step("DEV_ID read all ones: counted ones", step_dev_id(ones, "ones"));
    step("DEV_ID read all zeros: counted zeros", step_dev_id(zeros, "zeros"));
    step("DEV_ID read with a bit stuck: counted other",
	 step_dev_id(stuck, "other"));
    step("EUI read with bit 0 stuck at 1: spi_write fails",
	 step_stuck(DW1000_REG_EUI, 0x01, 0, "check=spi_write speed=high",
		    "0x01:0:0xaa:0xab"));
    step("USR_SFD read with bit 7 stuck at 0: spi_long fails",
	 step_stuck(DW1000_REG_USR_SFD, 0, 0x80, "check=spi_long speed=high",
		    "0x21:0:0xaa:0x2a"));
    step("SYS_MASK read all ones: put back from the driver's copy",
	 step_irq_mask_copy());
    step("--air: spi_tx sends, every send complete, and passes", step_tx());
    step("--air, TX_TIME read all ones: every send lost, spi_tx fails",
	 step_tx_unstamped());
    step("DEV_ID read all ones only while receiving: spi_rx alone fails",
	 step_radio_fault(DW1000_EMULATION_SPI_FAULT_RX,
			  "check=spi_rx speed=high",
			  "check=spi_tx speed=high"));
    step("DEV_ID read all ones only while transmitting: spi_tx alone fails",
	 step_radio_fault(DW1000_EMULATION_SPI_FAULT_TX,
			  "check=spi_tx speed=high",
			  "check=spi_rx speed=high"));
    step("the line stuck low: irq fails",
	 step_irq(0, "pin=yes cplock=1 high=0 low=0 result=fail", 7, 1, 2));
    step("the line stuck high: irq fails",
	 step_irq(1, "pin=yes cplock=1 high=1 low=1 result=fail", 7, 1, 2));
    step("no IRQ line: irq skips", step_irq_no_line());
    step("rxclear with no sender skips", step_rxclear_no_sender());
    step("rxclear single buffered skips", step_rxclear_single());
    step("CPLOCK clear: irq skips", step_irq_no_cplock());
    config.reset = reset;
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
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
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

    if (!make_socket_dir("check", dir, sizeof(dir), sockpath,
			 sizeof(sockpath)) ||
	!stub_start(sockpath, &stub_thread) ||
	(rsvc = rsvc_open(sockpath, (char *)"check", NULL)) == NULL) {
	fprintf(stderr, "check: cannot start the medium: %s\n",
		strerror(errno));
	return 1;
    }
    emulation = dw1000_emulation_create(rsvc, line_cb, NULL);
    die_watch_emulation = emulation;
    ioline_irq.emulation   = emulation;
    ioline_reset.emulation = emulation;
    spi.emulation          = emulation;

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0 || dw1000_configure(&dw, &radio) != 0) {
	fprintf(stderr, "check: the chip does not come up\n");
	return 1;
    }

    steps(&ioline_reset);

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
