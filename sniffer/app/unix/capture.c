/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Frames are held in a ring, not in a single slot, and not sent from the
 * callback that receives them.
 *
 * The design is probe/src/exchange.c's, which arrived at it the hard way
 * (commit "probe/exchange: hold received frames in a ring, not one slot"):
 * a monotonic count of frames captured, the slot being that count modulo
 * the ring depth, and a producer that never refuses. What the sniffer
 * needs it for is not probe's reason (probe had gaps between waits in
 * which a peer's answer was discarded), but the same shape solves it.
 *
 * Here the reason is that forwarding costs far more than receiving. Under
 * double buffering the driver re-enables the receiver before calling
 * rx_ok and toggles the host side buffer pointer the moment rx_ok
 * returns, so everything the frame is wanted for has to be read out
 * inside that callback (dw1000.h's dblbuff note spells out the two
 * obligations). eth_send() is a blocking sendmsg(2) on a raw AF_PACKET
 * socket and pcapng_write() is a write(2) to a file or a pipe: doing
 * either in there would hold the callback open across the kernel while
 * the next frame is already landing in the other buffer. So the callback
 * does the things it must do now, the read-outs, and the output happens
 * afterwards, outside it.
 *
 * "The read-outs", plural: the payload is not the only thing in the
 * swinging set. RX_TIME, RX_FQUAL, RX_TTCKI and RX_TTCKO swing with the
 * buffer pointer too, so the arrival timestamp, the power estimates and
 * the transmitter's clock drift are readable here or nowhere. Left
 * unread, they would make a sniffer that could say what a frame
 * contained and nothing about how it arrived. capture_ops::read_meta is
 * that read-out, for all of them (the probe reads two of these values
 * the same way), and it is a separate call so that a run that wants the
 * highest frame rate can leave it out and spend no SPI time on it.
 *
 * The ring is shared by two threads, and this file is the only place
 * that knows it. capture_put() runs on the reader thread, inside the
 * rx_ok callback that dw1000_process_events() calls, at the real-time
 * priority bitters_reduced_latency() gave the process.
 * capture_get() runs on the forwarding thread, at normal priority,
 * which spends its time in the dissectors, write(2) and sendmsg(2).
 * The two are decoupled by the ring alone: the reader never waits for
 * the forwarder to free a slot, and a forwarder that falls more than
 * the ring's depth behind loses the oldest frames, counted as overrun,
 * instead of holding the reader back until the chip overruns.
 *
 * One mutex, rx_lock, guards the sequence counters, the stats, the chip
 * loss count, the forwarder's published counts, the finished flag and
 * the read-out failure; one condition variable, rx_cond,
 * is what the forwarder sleeps on. A mutex rather than atomics for the
 * reason probe/src/exchange.c gives: the state is several words that
 * have to move together. The mutex inherits priority, so a forwarder
 * holding it is run at the reader's priority until it lets go, and the
 * reader's wait is one frame's copy and no longer.
 *
 * The read-out from the chip, which is the slow part of capture_put(),
 * happens without the lock, into a slot the forwarder cannot be reading.
 * The invariant that makes that safe: the forwarder copies only frames
 * whose sequence is in [oldest, rx_frame_seq), where oldest counts the
 * claimed slot (rx_claimed) as already written over, and it copies them
 * under the lock. The slot being filled is frame rx_frame_seq's, which
 * is outside that range, and it is the slot of frame
 * rx_frame_seq - RX_RING, which the claim has just put outside it too.
 *
 * Nothing in this file touches the chip, or any header that does. That is
 * deliberate and it is new: the read-out goes through capture_ops, so the
 * ring, its overrun accounting and its truncation can be compiled and
 * run with no chip and no bitters, which is what tests/sniffer/capture.c
 * does and what there was previously no way to do.
 */

#include <errno.h>
#include <pthread.h>
#include <string.h>
#include <time.h>

#include "capture.h"

/* Sixteen entries, at DW1000_FRAME_MAXSIZE + the per-frame record each:
 * about 2.5 kB in standard mode. Deeper than probe's four because the two
 * are absorbing different things: probe covers the one or two frames a
 * two-node exchange makes in a gap, whereas this covers however many
 * frames arrive while the forwarder is inside a dissector, write(2) or
 * sendmsg(2), with no upper bound on the traffic and every frame on the
 * channel wanted.
 *
 * Not a tuned number, but a measured one: capture_stats() reports both
 * whether it was exceeded (overrun) and how close a run came to
 * exceeding it (high_water), so a bench run says whether it is enough. */
#define RX_RING CAPTURE_RING_DEPTH

static const struct capture_ops *rx_ops;	/* set before the threads */

static struct capture_frame rx_ring[RX_RING];

static pthread_once_t  rx_once = PTHREAD_ONCE_INIT;
static int             rx_once_rc;		/* creating the two below */
static pthread_mutex_t rx_lock;
static pthread_cond_t  rx_cond;			/* a frame, or finished    */

/* All guarded by rx_lock. */
static uint64_t             rx_frame_seq;	/* frames published        */
static bool                 rx_claimed;		/* slot rx_frame_seq taken */
static uint64_t             rx_read_upto;	/* frames consumed         */
static bool                 rx_finished;	/* no more puts            */
static bool                 rx_gone;		/* no more gets            */
static bool                 rx_failed;		/* a read_meta returned -1 */
static struct capture_stats stats;

/* The lock inherits priority because its two holders run at different
 * ones: without it, a forwarder preempted by any normal task while it
 * holds the lock would keep the real-time reader waiting. The condition
 * variable runs on CLOCK_MONOTONIC so a wall clock step cannot stretch
 * or cut capture_wait()'s timeout. */
static void
_sync_create(void)
{
    pthread_mutexattr_t ma;
    pthread_condattr_t  ca;
    int                 err;

    if ((err = pthread_mutexattr_init(&ma)) != 0)
	goto out;
    err = pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT);
    if (err == 0)
	err = pthread_mutex_init(&rx_lock, &ma);
    pthread_mutexattr_destroy(&ma);
    if (err != 0)
	goto out;

    if ((err = pthread_condattr_init(&ca)) != 0)
	goto out_mutex;
    err = pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    if (err == 0)
	err = pthread_cond_init(&rx_cond, &ca);
    pthread_condattr_destroy(&ca);
    if (err == 0)
	goto out;

out_mutex:
    pthread_mutex_destroy(&rx_lock);
out:
    rx_once_rc = -err;
}

int
capture_init(const struct capture_ops *ops)
{
    int err = pthread_once(&rx_once, _sync_create);
    if (err != 0)
	return -err;
    if (rx_once_rc < 0)
	return rx_once_rc;

    rx_ops = ops;

    pthread_mutex_lock(&rx_lock);
    rx_frame_seq = 0;
    rx_claimed   = false;
    rx_read_upto = 0;
    rx_finished  = false;
    rx_gone      = false;
    rx_failed    = false;
    memset(&stats, 0, sizeof(stats));
    pthread_mutex_unlock(&rx_lock);

    return 0;
}

#ifdef CAPTURE_TEST
/* The ring's counters are 64 bits so that the front and oldest sums in
 * _book_overrun() cannot wrap in any run; a test cannot capture 2^32
 * frames, so it starts the counters near the 32-bit edge instead. */
void
capture_test_start_at(uint64_t n)
{
    pthread_mutex_lock(&rx_lock);
    rx_frame_seq = n;
    rx_read_upto = n;
    pthread_mutex_unlock(&rx_lock);
}
#endif

void
capture_note_chip_loss(void)
{
    pthread_mutex_lock(&rx_lock);
    stats.lost_chip++;
    pthread_mutex_unlock(&rx_lock);
}

/* The one read-out, for the good frame and the bad one alike: the two
 * callbacks differ in the flags they start from and in the counter they
 * move, and in nothing the ring or the chip can see. */
/* Anything the producer has already written over, or has claimed and is
 * writing over now, is gone: the ring is RX_RING deep, so a consumer
 * further behind than that has lost the oldest entries, and this is the
 * only way a frame received by this program is lost. Booked here, under
 * the lock, by the producer as it claims a slot, so the account says
 * what the ring has lost even while the consumer is stuck in a write
 * and takes nothing; capture_get() calls it too, where it finds nothing
 * left to book. Called with rx_lock held. */
static void
_book_overrun(void)
{
    uint64_t front  = rx_frame_seq + (rx_claimed ? 1 : 0);
    uint64_t oldest = front > RX_RING ? front - RX_RING : 0;

    if (rx_read_upto < oldest) {
	stats.overrun += oldest - rx_read_upto;
	rx_read_upto   = oldest;
    }
}

static void
_put(size_t length, uint32_t flags)
{
    /* The claim: the slot this frame goes into, and the chip loss count
     * it carries, sampled here so it says what the chip had lost by the
     * time this frame was taken and not by the time it is forwarded.
     * From here until the publish below the forwarder treats the slot as
     * written over (see the invariant at the top of this file). */
    pthread_mutex_lock(&rx_lock);
    if (rx_gone) {
	/* Nobody will take it: not a ring loss, and not stored. */
	stats.captured_after_stop++;
	pthread_mutex_unlock(&rx_lock);
	return;
    }
    uint64_t seq       = rx_frame_seq;
    uint64_t lost_chip = stats.lost_chip;
    rx_claimed = true;
    _book_overrun();
    pthread_mutex_unlock(&rx_lock);

    struct capture_frame *slot = &rx_ring[seq % RX_RING];

    /* First, before any SPI traffic. This is the host's idea of when the
     * frame arrived, and it is what a pcapng timestamp is made of, so it
     * is taken at the top of the callback rather than after the read-out
     * has spent some tens of microseconds on the bus. The chip's own
     * instant, which is the one to use between two frames of the same
     * capture, comes from read_meta() below. */
    clock_gettime(CLOCK_REALTIME, &slot->wall);

    slot->flags     = flags;
    slot->reported  = length;
    slot->seq       = (uint32_t)seq;	/* the low 32 bits of the count */
    slot->lost_chip = lost_chip;

    /* The reported length is not trusted into a fixed slot. In standard
     * mode the chip cannot report more than DW1000_FRAME_MAXSIZE, so this
     * is a guard rather than an expected path, but it is the guard that
     * keeps a build with proprietary long frames turned on from writing
     * 1023 bytes into a 127 byte slot. It is flagged as well as counted:
     * the counter says a run truncated something, the flag says which
     * frame, and a receiver handed only the short length could otherwise
     * not tell a short frame from a mangled one. */
    size_t copy_len = length;
    if (copy_len > sizeof(slot->data)) {
	copy_len     = sizeof(slot->data);
	slot->flags |= CAPTURE_F_TRUNCATED;
    }

    /* The read-outs themselves: this is the part that cannot be deferred,
     * for the payload and for the metadata alike. read_meta is NULL when
     * the metadata read-out is turned off, and then the frame simply goes
     * out without CAPTURE_F_METADATA rather than with a zeroed block,
     * which a consumer could not tell from a real reading of zero. A
     * read-out that fails is the same: no reading rather than a false
     * one, and the failure is recorded at the publish below. */
    rx_ops->read_frame_data(slot->data, copy_len, 0);
    slot->length = copy_len;

    bool failed = false;
    if (rx_ops->read_meta != NULL) {
	if (rx_ops->read_meta(&slot->meta) == 0)
	    slot->flags |= CAPTURE_F_METADATA;
	else
	    failed = true;
    }

    /* The publish: the count that indexes the slot advances only once
     * the slot is whole, and under the lock, so the forwarder's copy
     * sees every byte written above. */
    pthread_mutex_lock(&rx_lock);
    rx_frame_seq++;
    rx_claimed = false;
    if (failed)
	rx_failed = true;
    if (slot->flags & CAPTURE_F_BAD_FCS)
	stats.captured_bad++;
    else
	stats.captured++;
    if (slot->flags & CAPTURE_F_TRUNCATED)
	stats.truncated++;

    /* How full the ring got, which is the measurement the ring depth
     * never had. Taken here because this is the only place the depth
     * grows. Capped at the depth: a forwarder further behind than that
     * has already lost the difference, which overrun counts. */
    uint64_t depth = rx_frame_seq - rx_read_upto;
    if (depth > RX_RING)
	depth = RX_RING;
    if (depth > stats.high_water)
	stats.high_water = depth;

    pthread_cond_signal(&rx_cond);
    pthread_mutex_unlock(&rx_lock);
}

void
capture_put(size_t length, bool ranging)
{
    _put(length, ranging ? CAPTURE_F_RANGING : 0);
}

void
capture_put_bad(size_t length)
{
    _put(length, CAPTURE_F_BAD_FCS);
}

bool
capture_failed(void)
{
    pthread_mutex_lock(&rx_lock);
    bool failed = rx_failed;
    pthread_mutex_unlock(&rx_lock);

    return failed;
}

bool
capture_get(struct capture_frame *out)
{
    pthread_mutex_lock(&rx_lock);

    if (rx_read_upto == rx_frame_seq) {
	pthread_mutex_unlock(&rx_lock);
	return false;
    }

    _book_overrun();

    /* Oldest first, one per call, so a burst leaves in arrival order
     * instead of collapsing to its last member. Copied out rather than
     * handed over by pointer: the caller is about to spend a syscall on
     * it, which is long enough for the slot to be wanted again.
     *
     * Field by field, with only the bytes the frame actually has, rather
     * than one struct assignment: this copy is what the producer may be
     * waiting on, and in a build with proprietary long frames the slot is
     * 1 kB and almost all of it is usually unused. */
    const struct capture_frame *slot = &rx_ring[rx_read_upto % RX_RING];

    memcpy(out->data, slot->data, slot->length);
    out->length    = slot->length;
    out->reported  = slot->reported;
    out->seq       = slot->seq;
    out->flags     = slot->flags;
    out->lost_chip = slot->lost_chip;
    out->wall      = slot->wall;
    if (slot->flags & CAPTURE_F_METADATA)
	out->meta = slot->meta;

    rx_read_upto++;
    stats.consumed++;
    out->lost_ring = stats.overrun;

    pthread_mutex_unlock(&rx_lock);
    return true;
}

int
capture_wait(int timeout_ms)
{
    struct timespec deadline;

    clock_gettime(CLOCK_MONOTONIC, &deadline);
    deadline.tv_sec  += timeout_ms / 1000;
    deadline.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (deadline.tv_nsec >= 1000000000L) {
	deadline.tv_sec++;
	deadline.tv_nsec -= 1000000000L;
    }

    int err = 0;

    pthread_mutex_lock(&rx_lock);
    while ((rx_read_upto == rx_frame_seq) && !rx_finished && (err == 0))
	err = pthread_cond_timedwait(&rx_cond, &rx_lock, &deadline);

    /* A frame wins over a timeout or a finish that came with it: the
     * forwarder empties the ring before it believes it is over. */
    int rc = (rx_read_upto != rx_frame_seq) ? 0
	   : rx_finished                    ? -ESHUTDOWN
	   :                                  -err;
    pthread_mutex_unlock(&rx_lock);

    return rc;
}

void
capture_finish(void)
{
    pthread_mutex_lock(&rx_lock);
    rx_finished = true;
    pthread_cond_broadcast(&rx_cond);
    pthread_mutex_unlock(&rx_lock);
}

void
capture_consumer_gone(void)
{
    pthread_mutex_lock(&rx_lock);
    rx_gone = true;
    pthread_mutex_unlock(&rx_lock);
}

void
capture_forwarded(const struct capture_forwarded *fwd)
{
    pthread_mutex_lock(&rx_lock);
    stats.fwd = *fwd;
    pthread_mutex_unlock(&rx_lock);
}

struct capture_stats
capture_stats(void)
{
    pthread_mutex_lock(&rx_lock);
    struct capture_stats snap = stats;
    pthread_mutex_unlock(&rx_lock);

    return snap;
}

void
capture_to_dissect(struct dissect_frame *out, const struct capture_frame *in)
{
    out->data        = in->data;
    out->length      = in->length;
    out->reported    = in->reported;
    out->seq         = in->seq;

    /* Translated a flag at a time rather than copied across as an
     * integer, for the reason wire.c gives for doing the same: the two
     * sets happen to agree today, and a copy would keep working until
     * one of them gained a flag the other does not have. */
    out->flags = 0;
    if (in->flags & CAPTURE_F_TRUNCATED) out->flags |= DISSECT_F_TRUNCATED;
    if (in->flags & CAPTURE_F_METADATA ) out->flags |= DISSECT_F_METADATA;
    if (in->flags & CAPTURE_F_RANGING  ) out->flags |= DISSECT_F_RANGING;
    if (in->flags & CAPTURE_F_BAD_FCS  ) out->flags |= DISSECT_F_BAD_FCS;

    /* Every radio field is zeroed first, so that a frame without
     * DISSECT_F_METADATA carries zeros and never what the slot held. */
    out->rx_time            = 0;
    out->clock_offset       = 0;
    out->clock_interval     = 0;
    out->carrier_integrator = 0;
    out->carrier_drift      = 0;
    out->power_signal       = 0;
    out->power_firstpath    = 0;
    out->first_path         = 0;
    out->std_noise          = 0;
    out->max_noise          = 0;

    if (in->flags & CAPTURE_F_METADATA) {
	out->rx_time            = in->meta.rx_time;
	out->clock_offset       = in->meta.clock_offset;
	out->clock_interval     = in->meta.clock_interval;
	out->carrier_integrator = in->meta.carrier_integrator;
	out->carrier_drift      = in->meta.carrier_drift;
	out->power_signal       = in->meta.power_signal;
	out->power_firstpath    = in->meta.power_firstpath;
	out->first_path         = in->meta.first_path;
	out->std_noise          = in->meta.std_noise;
	out->max_noise          = in->meta.max_noise;
    }
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
