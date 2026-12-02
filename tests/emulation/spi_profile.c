/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * DW1000_WITH_PROFILING_SPI: which path each SPI transfer counts in.
 *
 * One node on the air in a sim (fixture.h), single buffered, its rx_ok
 * reading the frame and its stamp. The link wraps the port's two
 * transfer functions (tests/tests-emulation.sh), so this file counts
 * every transfer itself and compares with what the driver booked:
 *
 *   send       dw1000_tx_extended_send()           tx, all of it
 *   pass       the completion's pass               other_passes
 *   rx_start   outside both paths                  nothing
 *   pass       the frame's pass                    rx: driver + rx_ok
 *   pass       a frame whose rx_ok sends           rx without the send,
 *                                                  tx with it
 *
 * The counts are also pinned (TX_ACCESSES, RX_DRIVER, RX_CALLBACK): a
 * change to what the driver reads or writes for a frame shows here, and
 * is a change to the figure the profile exists to measure.
 *
 * Built with -DDW1000_WITH_PROFILING_SPI=1 only. The whole run is under
 * alarm(20).
 */

#include <inttypes.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "dw1000/dw1000.h"
#include "dw1000/dw1000_send.h"
#include "dw1000/emulation.h"
#include "dw1000/osal.h"

#include "../common/check.h"
#include "fixture.h"
#include "stub.h"

#if !DW1000_WITH_PROFILING_SPI
#error "spi_profile.c is built with DW1000_WITH_PROFILING_SPI=1"
#endif


/*----------------------------------------------------------------------*/
/* Every transfer, counted here                                         */
/*----------------------------------------------------------------------*/

/* The port's own functions, reached through the link's --wrap. Only the
 * main thread runs the driver here, the sim's included. */
void __real__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __real__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);
void __wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			     size_t hdrlen, uint8_t *data, size_t datalen);

static uint32_t transfers;

void
__wrap__dw1000_spi_send(dw1000_spi_driver_t *spi, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    transfers++;
    __real__dw1000_spi_send(spi, hdr, hdrlen, data, datalen);
}

void
__wrap__dw1000_spi_recv(dw1000_spi_driver_t *spi, uint8_t *hdr,
			size_t hdrlen, uint8_t *data, size_t datalen)
{
    transfers++;
    __real__dw1000_spi_recv(spi, hdr, hdrlen, data, datalen);
}


/*----------------------------------------------------------------------*/
/* The node                                                             */
/*----------------------------------------------------------------------*/

#define PAYLOAD_LEN     20
#define FRAME_LEN       (PAYLOAD_LEN + DW1000_CRC_LENGTH)

/* What the driver does on SPI for each, pinned */
/* What the driver does on SPI for each, pinned:
 *
 *   send       TX_BUFFER, TX_FCTRL, SYS_CTRL (TXSTRT)             3
 *   pass       SYS_STATUS read, RX_FINFO, SYS_STATUS clear        3
 *   rx_ok      RX_BUFFER, RX_TIME (this file's callback)          2
 *   re-arm     rx_keep_on's receiver enable at the end of a pass  RX_REARM
 */
#define TX_ACCESSES     3
#define RX_DRIVER       3
#define RX_CALLBACK     2
#define RX_REARM        2

static uint8_t payload[PAYLOAD_LEN] = {
    0x41, 0x88, 0x00, 0xcf, 0xbc, 0x01, 0x00, 0x02, 0x00, 0x2a,
    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99,
};

/* What rx_ok saw, and whether it sends */
static struct {
    unsigned frames;
    bool     send;          /* rx_ok sends the payload back           */
    int      send_rc;
    uint32_t transfers;     /* made inside rx_ok, the send's included */
    uint32_t send_transfers;/* made inside that send                  */
} cb;

static void
cb_rx_ok(dw1000_t *dw, uint32_t status, size_t length, bool ranging)
{
    uint8_t        data[PAYLOAD_LEN];
    const uint32_t start = transfers;

    (void)status;
    (void)ranging;
    cb.frames++;
    dw1000_rx_read_frame_data(dw, data, length < sizeof(data)
					? length : sizeof(data), 0);
    (void)dw1000_rx_get_rmarker_time(dw);
    if (cb.send) {
	const uint32_t s = transfers;
	cb.send_rc = dw1000_tx_extended_send(dw, payload, PAYLOAD_LEN,
					     DW1000_TX_IMMEDIATE);
	cb.send_transfers = transfers - s;
    }
    cb.transfers = transfers - start;
}

/* Registered so the completion raises the interrupt (MTXFRS) */
static void
cb_tx_done(dw1000_t *dw, uint32_t status)
{
    (void)dw;
    (void)status;
}

static bool irq;

static void
line_cb(int line, void *args)
{
    (void)args;
    if (line == DW1000_IOLINE_IRQ)
	irq = true;
}

/* Run the sim; one event pass if an interrupt came, counted. Whether
 * one came. */
static bool
pass(struct fx *f, dw1000_t *dw, uint32_t *n)
{
    irq = false;
    fx_quiet(f);
    if (!irq)
	return false;

    const uint32_t start = transfers;
    dw1000_process_events(dw);
    *n = transfers - start;
    return true;
}

static struct dw1000_radio radio = {   /* dw1000_configure() takes no const */
    .channel  = 5,
    .prf      = DW1000_PRF_64MHZ,
    .rx_pac   = DW1000_PAC8,
    .tx_plen  = DW1000_PLEN_128,
    .tx_pcode = 10,
    .rx_pcode = 10,
    .bitrate  = DW1000_BITRATE_6800KBPS,
    .tx_power = DW1000_TX_POWER_AUTO,
    .proprietary.sfd = 0,
};

static struct dw1000_ioline irq_line, reset_line;
static dw1000_spi_driver_t  spi;
static dw1000_config_t      config;
static dw1000_t             dw;


/*----------------------------------------------------------------------*/
/* Steps                                                                */
/*----------------------------------------------------------------------*/

/* A path's figures, for a failure's reason */
static const char *
path_is(const char *name, const dw1000_spi_path_t *p, uint32_t frames,
	uint64_t count, uint64_t cb_count)
{
    if ((p->frames != frames) || (p->count != count) ||
	(p->cb_count != cb_count))
	return REASON("%s: %" PRIu32 " frames, %" PRIu64 " accesses (%"
		      PRIu64 " in rx_ok), want %" PRIu32 ", %" PRIu64
		      " (%" PRIu64 ")", name, p->frames, p->count,
		      p->cb_count, frames, count, cb_count);
    if ((frames != 0) && (p->time == 0))
	return REASON("%s: %" PRIu32 " frames in 0 ns", name, frames);
    if ((frames != 0) && ((p->psdu_min != FRAME_LEN) ||
			  (p->psdu_max != FRAME_LEN)))
	return REASON("%s: psdu %" PRIu32 "-%" PRIu32 ", want %d", name,
		      p->psdu_min, p->psdu_max, FRAME_LEN);
    return NULL;
}

/* One send: every transfer of the call, and nothing else */
static const char *
step_send(struct fx *f)
{
    dw1000_spi_profile_t p;
    uint32_t             start = transfers;

    (void)f;
    dw1000_spi_profile_reset(&dw);
    if (dw1000_tx_extended_send(&dw, payload, PAYLOAD_LEN,
				DW1000_TX_IMMEDIATE) != 0)
	return "the send did not start";
    const uint32_t made = transfers - start;

    dw1000_spi_profile_get(&dw, &p);
    if (made != TX_ACCESSES)
	return REASON("the send made %" PRIu32 " transfers, pinned at %d",
		      made, TX_ACCESSES);
    const char *why = path_is("tx", &p.tx, 1, made, 0);
    if (why != NULL)
	return why;
    if ((p.tx.count_min != made) || (p.tx.count_max != made))
	return REASON("tx accesses %" PRIu32 "-%" PRIu32 ", want %" PRIu32,
		      p.tx.count_min, p.tx.count_max, made);
    if ((p.rx.frames != 0) || (p.other_passes != 0) ||
	(p.refused_sends != 0))
	return "the send counted outside the tx path";
    return NULL;
}

/* The completion's pass reports no frame: counted in neither path */
static const char *
step_completion_pass(struct fx *f)
{
    dw1000_spi_profile_t before, after;
    uint32_t             made;

    dw1000_spi_profile_get(&dw, &before);
    if (!pass(f, &dw, &made))
	return "no interrupt for the completion";
    dw1000_spi_profile_get(&dw, &after);
    if (after.other_passes != before.other_passes + 1)
	return REASON("other passes %" PRIu32 " after the completion,"
		      " want %" PRIu32, after.other_passes,
		      before.other_passes + 1);
    if ((after.rx.frames != 0) || (after.tx.count != before.tx.count))
	return "the completion's pass counted in a path";
    return NULL;
}

/* A receiver enable outside any path counts nothing; the frame's pass
 * is one rx sample, driver and callback apart */
static const char *
step_receive(struct fx *f)
{
    dw1000_spi_profile_t before, mid, p;
    uint32_t             made;

    dw1000_spi_profile_get(&dw, &before);
    const uint32_t start = transfers;
    if (dw1000_rx_start(&dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    dw1000_spi_profile_get(&dw, &mid);
    if (transfers == start)
	return "dw1000_rx_start made no transfer: nothing tested";
    if (memcmp(&before, &mid, sizeof(before)) != 0)
	return "dw1000_rx_start, outside both paths, was counted";

    cb.frames = 0;
    if (!pass(f, &dw, &made) || (cb.frames != 1))
	return "no frame through rx_ok";
    dw1000_spi_profile_get(&dw, &p);

    if (cb.transfers != RX_CALLBACK)
	return REASON("rx_ok made %" PRIu32 " transfers, pinned at %d",
		      cb.transfers, RX_CALLBACK);
    if (made - cb.transfers != RX_DRIVER)
	return REASON("the pass made %" PRIu32 " transfers outside rx_ok,"
		      " pinned at %d", made - cb.transfers, RX_DRIVER);
    const char *why = path_is("rx", &p.rx, 1, made, cb.transfers);
    if (why != NULL)
	return why;
    if ((p.rx.cb_time == 0) || (p.rx.cb_time >= p.rx.time))
	return REASON("rx_ok's %" PRIu64 " ns of %" PRIu64 " ns",
		      p.rx.cb_time, p.rx.time);
    if (p.other_passes != before.other_passes)
	return "the frame's pass counted as another";
    return NULL;
}

/* rx_ok sends: the send is one tx sample, and the pass's rx sample
 * holds every other transfer of the pass, each counted once */
static const char *
step_send_inside_rx_ok(struct fx *f)
{
    dw1000_spi_profile_t before, p;
    uint32_t             made;

    dw1000_spi_profile_get(&dw, &before);
    if (dw1000_rx_start(&dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";

    cb.frames = 0;
    cb.send   = true;
    const bool got = pass(f, &dw, &made);
    cb.send   = false;
    if (!got || (cb.frames != 1))
	return "no frame through rx_ok";
    if (cb.send_rc != 0)
	return REASON("the send from rx_ok returned %d", cb.send_rc);
    dw1000_spi_profile_get(&dw, &p);

    const uint32_t in_cb = cb.transfers - cb.send_transfers;
    if (cb.send_transfers != TX_ACCESSES)
	return REASON("the send from rx_ok made %" PRIu32 " transfers,"
		      " pinned at %d", cb.send_transfers, TX_ACCESSES);
    if (in_cb != RX_CALLBACK)
	return REASON("rx_ok made %" PRIu32 " transfers besides the send,"
		      " pinned at %d", in_cb, RX_CALLBACK);
    const char *why = path_is("tx", &p.tx, before.tx.frames + 1,
			      before.tx.count + cb.send_transfers, 0);
    if (why != NULL)
	return why;
    why = path_is("rx", &p.rx, before.rx.frames + 1,
		  before.rx.count + made - cb.send_transfers,
		  before.rx.cb_count + in_cb);
    if (why != NULL)
	return why;

    /* The send's completion, for the steps after */
    if (!pass(f, &dw, &made))
	return "no interrupt for the send's completion";
    return NULL;
}

/* Under rx_keep_on the pass ends by enabling the receiver again: those
 * transfers are the frame's, in the driver part */
static const char *
step_receive_keep_on(struct fx *f)
{
    dw1000_spi_profile_t before, p;
    uint32_t             made;

    dw1000_spi_profile_get(&dw, &before);
    config.rx_keep_on = 1;
    if (dw1000_rx_start(&dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";
    /* The re-arm is answered with nothing */
    fx_lock(f)->silent = true;
    fx_unlock(f);

    cb.frames = 0;
    const bool got = pass(f, &dw, &made);
    config.rx_keep_on = 0;
    dw1000_txrx_off(&dw);
    fx_lock(f)->silent = false;
    fx_unlock(f);
    if (!got || (cb.frames != 1))
	return "no frame through rx_ok";
    dw1000_spi_profile_get(&dw, &p);

    if (made - cb.transfers != RX_DRIVER + RX_REARM)
	return REASON("the pass made %" PRIu32 " transfers outside rx_ok,"
		      " pinned at %d + %d", made - cb.transfers, RX_DRIVER,
		      RX_REARM);
    return path_is("rx", &p.rx, before.rx.frames + 1,
		   before.rx.count + made, before.rx.cb_count + cb.transfers);
}

/* A send refused on its arguments is no tx sample, and is counted */
static const char *
step_refused_send(void)
{
    static uint8_t       big[DW1000_FRAME_MAXSIZE + 1];
    dw1000_spi_profile_t before, p;

    dw1000_spi_profile_get(&dw, &before);
    if (dw1000_tx_extended_send(&dw, big, sizeof(big),
				DW1000_TX_IMMEDIATE) == 0)
	return "a frame past the maximum was sent";
    dw1000_spi_profile_get(&dw, &p);
    if (p.refused_sends != before.refused_sends + 1)
	return REASON("refused sends %" PRIu32 ", want %" PRIu32,
		      p.refused_sends, before.refused_sends + 1);
    if (memcmp(&p.tx, &before.tx, sizeof(p.tx)) != 0)
	return "the refused send was sampled";
    return NULL;
}

/* The reset zeroes every figure, the minimums to UINT32_MAX */
static const char *
step_reset(void)
{
    dw1000_spi_profile_t p, want = { 0 };

    want.rx.count_min = want.rx.psdu_min = UINT32_MAX;
    want.tx.count_min = want.tx.psdu_min = UINT32_MAX;

    dw1000_spi_profile_get(&dw, &p);
    if ((p.rx.frames == 0) || (p.tx.frames == 0) || (p.other_passes == 0))
	return "nothing to reset: the steps before counted nothing";
    dw1000_spi_profile_reset(&dw);
    dw1000_spi_profile_get(&dw, &p);
    if (memcmp(&p, &want, sizeof(p)) != 0)
	return "a figure survived the reset";
    return NULL;
}

/* The line, from a profile made by hand: every figure and rounding */
static const char *
step_format(void)
{
    static const char want_empty[] =
	"SPI rx: N=0; tx: N=0; other passes 0, refused sends 0";
    static const char want[] =
	"SPI rx: N=4, psdu 12-22 B, accesses 6-9,"
	" time p50/p95/max 17/25/25 us (over 2097 us: 0),"
	" total 21+8=29 acc, 61+16=77 us;"
	" tx: N=2, psdu 22-127 B, accesses 5-5,"
	" time p50/p95/max 9/3001/3001 us (over 2097 us: 1),"
	" total 10 acc, 3009 us;"
	" other passes 7, refused sends 1";
    dw1000_spi_profile_t p = { 0 };
    char                 line[512];
    int                  n;

    p.rx.count_min = p.rx.psdu_min = UINT32_MAX;
    p.tx.count_min = p.tx.psdu_min = UINT32_MAX;
    n = dw1000_spi_profile_format(line, sizeof(line), &p);
    if ((n != (int)sizeof(want_empty) - 1) || strcmp(line, want_empty))
	return REASON("empty: \"%s\"", line);

    /* rx: buckets of 8.192 us; 2 frames in bucket 1, 1 in 2, 1 in 3.
     * p50 is rank 2: bucket 1's upper edge, 16.384 us, up to 17. p95 is
     * rank 4: bucket 3's edge, 32.768 us, capped at the max 24.6, up to
     * 25. Sums to the nearest: 77.000 us, of which rx_ok 16.499 (16)
     * and the driver 60.501 (61). */
    p.rx = (dw1000_spi_path_t){
	.frames = 4, .count_min = 6, .count_max = 9,
	.psdu_min = 12, .psdu_max = 22, .time_max = 24600,
	.count = 29, .time = 77000, .cb_count = 8, .cb_time = 16499,
    };
    p.rx.bucket[1] = 2;
    p.rx.bucket[2] = 1;
    p.rx.bucket[3] = 1;
    /* tx: one frame in bucket 0, one past the last. p50 is rank 1:
     * bucket 0's edge, 8.192 us, up to 9. p95 is rank 2, in the
     * overflow: the max, 3000.001 us, up to 3001. */
    p.tx = (dw1000_spi_path_t){
	.frames = 2, .count_min = 5, .count_max = 5,
	.psdu_min = 22, .psdu_max = 127, .time_max = 3000001,
	.count = 10, .time = 3008700, .overflow = 1,
    };
    p.tx.bucket[0] = 1;
    p.other_passes  = 7;
    p.refused_sends = 1;

    n = dw1000_spi_profile_format(line, sizeof(line), &p);
    if ((n != (int)sizeof(want) - 1) || strcmp(line, want))
	return REASON("\"%s\"", line);

    /* snprintf's contract: cut to the buffer, the full length back */
    char small[16];
    n = dw1000_spi_profile_format(small, sizeof(small), &p);
    if ((n != (int)sizeof(want) - 1) ||
	strncmp(small, want, sizeof(small) - 1) ||
	(small[sizeof(small) - 1] != '\0'))
	return REASON("cut: \"%s\", %d", small, n);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* Main                                                                 */
/*----------------------------------------------------------------------*/

int
main(void)
{
    struct fx *f;

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, on_alarm);
    alarm(20);

    f = fx_create_sim(0x0000010000000ull, line_cb, NULL);
    irq_line   = (struct dw1000_ioline){ .line = DW1000_IOLINE_IRQ,
					 .emulation = fx_emulation(f) };
    reset_line = (struct dw1000_ioline){ .line = DW1000_IOLINE_RESET,
					 .emulation = fx_emulation(f) };
    spi        = (dw1000_spi_driver_t){ .emulation = fx_emulation(f) };
    config     = (dw1000_config_t){
	.spi              = &spi,
	.irq              = &irq_line,
	.reset            = &reset_line,
	.wakeup           = NULL,
	.lde_loading      = 1,
	.dblbuff          = 0,
	.rxauto           = 0,
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
	.cb.rx_ok         = cb_rx_ok,
	.cb.tx_done       = cb_tx_done,
    };

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if ((dw1000_initialise(&dw) != 0) ||
	(dw1000_configure(&dw, &radio) != 0)) {
	fprintf(stderr, "spi_profile: the node did not start\n");
	return 1;
    }

    step("send: one tx sample",                step_send(f));
    step("completion pass: other passes",      step_completion_pass(f));
    step("receive: one rx sample, rx_ok apart", step_receive(f));
    step("send inside rx_ok: tx only",         step_send_inside_rx_ok(f));
    step("receive, rx_keep_on: the re-arm in the pass",
					       step_receive_keep_on(f));
    step("refused send: counted, not sampled", step_refused_send());
    step("reset zeroes",                       step_reset());
    step("line",                               step_format());

    dw1000_txrx_off(&dw);
    fx_quiet(f);
    fx_destroy(f);
    return failures == 0 ? 0 : 1;
}

// Local Variables:
// mode: c
// c-basic-offset: 4
// End:
