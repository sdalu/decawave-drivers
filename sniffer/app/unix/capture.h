/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_SNIFFER_CAPTURE_H
#define DW1000_SNIFFER_CAPTURE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <time.h>
#include <dw1000/dw1000.h>

#include "dissect.h"

/**
 * @name Per-frame flags
 *
 * @p CAPTURE_F_TRUNCATED says the driver reported more than a slot
 * holds, so @p length is short of @p reported; @p CAPTURE_F_METADATA
 * says @p meta was filled in (it is not when the metadata read-out is
 * turned off); @p CAPTURE_F_RANGING is the chip's ranging bit for the
 * frame; @p CAPTURE_F_BAD_FCS says the frame failed its CRC: the bytes
 * are as the chip kept them, FCS included, and none of them can be
 * trusted. A bad frame never carries @p CAPTURE_F_RANGING: the ranging
 * bit comes with the good-frame report and a bad one has none.
 * @{
 */
#define CAPTURE_F_TRUNCATED	(1u << 0)
#define CAPTURE_F_METADATA	(1u << 1)
#define CAPTURE_F_RANGING	(1u << 2)
#define CAPTURE_F_BAD_FCS	(1u << 3)
/** @} */

/**
 * What the chip knew about a frame besides its bytes.
 *
 * Every field here comes out of a register that swings with the double
 * buffer pointer (@p RX_TIME, @p RX_FQUAL, @p RX_TTCKI, @p RX_TTCKO; see
 * hw/drivers/dw1000/README.md, "Double buffered receive"), so it is read
 * in the rx_ok callback beside the payload or not at all. This is the
 * half of a capture that is lost otherwise: a sniffer that
 * reports only the bytes cannot say when a frame arrived, how strong it
 * was, or how far the transmitter's clock had drifted.
 *
 * The two powers are kept in milli-dBm rather than as a double so that
 * @p wire.c has nothing to convert and nothing to decide: the estimates
 * carry about a tenth of a dB of meaning, and @p CAPTURE_POWER_NONE
 * distinguishes "no usable estimate" (which the driver reports as
 * -INFINITY, for a preamble accumulation count of 0) from a genuine
 * reading, which a float cannot do on the wire without the receiver
 * knowing our NaN conventions.
 */
#define CAPTURE_POWER_NONE	INT32_MIN

/**
 * No carrier drift for the frame: the driver reports NAN for it when the
 * frame came with both receive buffers held, its carrier integrator lost
 * to the newer frame (dw1000_rx_get_carrier_drift()), and with rxauto
 * double buffered. A reading is clamped away from it, as for the powers.
 */
#define CAPTURE_DRIFT_NONE	INT32_MIN

struct capture_meta {
    uint64_t rx_time;		/**< RMARKER, 40-bit chip clock          */
    int32_t  clock_offset;	/**< RX_TTCKO's RXTOFS: positive when THIS
				     receiver's clock runs fast          */
    uint32_t clock_interval;	/**< RX_TTCKI, 0 when unavailable        */
    int32_t  power_signal;	/**< milli-dBm, or CAPTURE_POWER_NONE    */
    int32_t  power_firstpath;	/**< milli-dBm, or CAPTURE_POWER_NONE    */
    uint16_t first_path;	/**< dw1000_rxinfo_t::first_path         */
    uint16_t std_noise;		/**< dw1000_rxinfo_t::std_noise          */
    uint16_t max_noise;		/**< dw1000_rxinfo_t::max_noise          */
    int32_t  carrier_integrator;/**< DRX_CAR_INT, raw: positive when THIS
				     receiver's clock runs fast          */
    int32_t  carrier_drift;	/**< dw1000_rx_get_carrier_drift(), in
				     parts per 10^12: positive when the
				     TRANSMITTER's clock runs fast; or
				     CAPTURE_DRIFT_NONE                  */
};

/**
 * One frame, as it was taken off the chip.
 *
 * @p length is what is held in @p data, @p reported is what the driver
 * said: a frame longer than a slot is truncated to fit, flagged, and
 * counted, and sending @p reported out of a buffer that does not hold it
 * would read past the end. Both are on the wire, because a receiver that
 * is handed only the short one cannot tell a short frame from a mangled
 * one.
 *
 * The CRC is included, as it is in the driver's own report (see
 * @p dw1000_rx_get_frame_info(); @p DW1000_CRC_LENGTH is what to
 * subtract for the payload alone): a sniffer forwards the frame whole,
 * so nothing is subtracted here, and that is also why the pcapng link
 * type is the with-FCS one.
 *
 * @p lost_chip is the number of frames the chip has lost to a receive
 * overrun, cumulative, as it stood when this frame was captured. It is
 * sampled at capture time, not at forwarding time, so two frames carry
 * different values exactly when the chip lost frames between them: a
 * receiver sees which frame a chip loss preceded, instead of one figure
 * repeated across a whole batch.
 *
 * @p lost_ring is the number of frames the ring has lost by wrapping
 * over them unread, cumulative, as it stood when this frame was taken
 * out of the ring. It is stamped by capture_get(), because that is where
 * the ring's loss is accounted: two frames carry different values exactly
 * when the ring lost frames between them, the same reading as
 * @p lost_chip.
 *
 * @p wall is the host clock at the start of the receive callback, not
 * the chip's: it carries the jitter of the callback's start, and says
 * when the host got the frame, not when it arrived. @p meta.rx_time is the chip's own arrival instant, exact to
 * about 15.65 ps but only 40 bits wide (it wraps every 17.2 s) and
 * knowing no calendar: it is the one to use between two frames of the
 * same capture, and pcapng.c derives its packet timestamps from it,
 * anchored to @p wall.
 */
struct capture_frame {
    uint8_t  data[DW1000_FRAME_MAXSIZE];
    size_t   length;		/**< bytes held in @p data               */
    size_t   reported;		/**< bytes the driver reported           */
    uint32_t seq;		/**< 0-based, monotonic; the low 32 bits
				     of the ring's count, so it wraps
				     at 2^32, here and on the wire        */
    uint32_t flags;		/**< CAPTURE_F_*                         */
    uint64_t      lost_chip;	/**< chip losses before it, cumulative   */
    uint64_t      lost_ring;	/**< ring losses before it, cumulative   */
    struct timespec wall;	/**< CLOCK_REALTIME, callback start     */
    struct capture_meta meta;	/**< valid iff CAPTURE_F_METADATA        */
};

/** How many sinks capture_forwarded() can carry; main.c has three. */
#define CAPTURE_SINKS_MAX	4

/** One sink's figures, as the forwarder last published them. */
struct capture_sink_stats {
    uint64_t      written;	/**< frames the sink accepted           */
    uint64_t      dropped;	/**< frames it let pass (a busy link)   */
    bool          failed;	/**< it failed and was closed           */
};

/**
 * What the forwarder did with the frames, published by it through
 * capture_forwarded() after every frame so that the reader can print
 * the whole account while the forwarder is blocked in an output. Kept
 * here, under the ring's lock, because that is the one lock both
 * threads already share.
 */
struct capture_forwarded {
    uint64_t      delivered;	/**< accepted by every open sink        */
    size_t        nsinks;	/**< entries used in @p sink            */
    struct capture_sink_stats sink[CAPTURE_SINKS_MAX]; /**< in sink order */
    struct dissect_stats      dissect; /**< dissect_stats(), copied     */
};

/**
 * What the ring did, for the report on the way out and on --stats.
 *
 * @p overrun is the only way a frame this program received is lost here,
 * exactly as it is in probe/src/exchange.c: the producer never refuses a
 * frame, so a consumer that falls more than the ring's depth behind
 * loses the oldest entries. The producer books the loss as it writes
 * over them, so the count is current even while the consumer is stuck
 * in a write and takes nothing. The consumer is the forwarding thread, so this counts frames the outputs and the
 * dissectors were too slow to take.
 *
 * @p lost_chip is the chip's count, kept here because capture_put()
 * stamps it on each frame; the reasons behind it are uwb_dw1000.c's.
 *
 * @p high_water is the deepest the ring was ever seen to be, at most the
 * ring's depth: a run whose mark stays low has room to spare, and one
 * whose mark reaches the depth has a dissector or an output too slow for
 * the traffic, which @p overrun then confirms.
 */
struct capture_stats {
    uint64_t      captured;	/**< good frames read off the chip      */
    uint64_t      captured_bad;	/**< frames read off the chip that failed
				     their CRC, counted apart: not in
				     @p captured                          */
    uint64_t      consumed;	/**< frames handed to the consumer      */
    uint64_t      overrun;	/**< frames overwritten before that     */
    uint64_t      truncated;	/**< frames longer than a slot          */
    uint64_t      high_water;	/**< deepest the ring has been          */
    uint64_t      lost_chip;	/**< chip overruns noted so far         */
    uint64_t      captured_after_stop; /**< frames put after the consumer
				     left: not stored, not an overrun   */
    struct capture_forwarded fwd; /**< the forwarder's last publish     */
};

/** The ring's depth, which high_water is measured against. */
#define CAPTURE_RING_DEPTH	16u

/**
 * How the ring reaches the chip.
 *
 * The one reason this is a pair of function pointers rather than direct
 * calls into uwb.h: the ring, its overrun accounting and its truncation
 * are the only real logic in this program, they are provable with no
 * chip, and a direct call to uwb_read_frame_data() drags in bitters and
 * the Linux GPIO and SPI character devices, which is why there was no
 * test. tests/sniffer/capture.c supplies its own pair instead, the same
 * way tests/probe/format.c proves the probe's format with no radio.
 *
 * @p read_meta may be NULL, which is how the metadata read-out is turned
 * off: without it the frames carry no @p CAPTURE_F_METADATA and the
 * callback spends no SPI time on registers nobody asked for.
 *
 * @p read_meta returns 0 when @p meta holds this frame's reading, and -1
 * when the read-out met a state the driver's contract rules out, after
 * logging which. On -1 the frame is stored without
 * @p CAPTURE_F_METADATA, as with no read_meta (no reading rather than a
 * false one), and capture_failed() turns true.
 */
struct capture_ops {
    void (*read_frame_data)(uint8_t *data, size_t length, size_t offset);
    int  (*read_meta)(struct capture_meta *meta);
};

/**
 * Point the ring at the chip, and reset it.
 *
 * MUST be called before the receiver is armed and before the consumer
 * thread is created: @p ops is set without the lock, and is read by the
 * producer alone. @p ops is kept by reference and must outlive the ring;
 * @p ops->read_frame_data must not be NULL.
 *
 * The first call also creates the ring's lock and condition variable,
 * which is the only way this can fail.
 *
 * @param[in] ops	how to reach the chip, and whether to read metadata
 * @return		0, or a negative errno value from creating the lock
 */
int capture_init(const struct capture_ops *ops);

/**
 * Take the reported frame off the chip and into the ring.
 *
 * MUST be called from the rx_ok callback and MUST NOT be deferred: under
 * double buffering the driver toggles the host side buffer pointer as
 * soon as that callback returns, and every register this reads swings
 * with it. This is the whole reason the ring exists: the read-out
 * happens now, the forwarding happens later.
 *
 * Never fails, and never waits for the consumer: a full ring drops its
 * oldest entry. It takes the ring's lock twice, to claim a slot and to
 * publish it, and the read-out from the chip happens between the two,
 * without the lock. The consumer holds the lock only to copy one frame
 * out, and the lock inherits priority, so the wait for it is bounded by
 * one copy.
 *
 * @param[in] length	frame length as the driver reported it
 * @param[in] ranging	the frame's ranging bit
 */
void capture_put(size_t length, bool ranging);

/**
 * Take a frame that failed its CRC off the chip and into the ring.
 *
 * The sibling of capture_put() for the driver's rx_bad_frame callback,
 * with the same contract: MUST be called from inside that callback, reads
 * the payload and the metadata there and nowhere else, never fails and
 * never waits. The frame carries @p CAPTURE_F_BAD_FCS, is counted in
 * @p capture_stats::captured_bad and not in @p captured, and has no
 * ranging bit.
 *
 * @param[in] length	frame length as the driver reported it, FCS counted
 */
void capture_put_bad(size_t length);

/**
 * Whether a metadata read-out has returned -1 since capture_init().
 *
 * Sticky: one failed read-out keeps it true until capture_init()
 * clears it. Read under the ring's lock, so it is safe from either
 * thread; the reader's loop checks it and ends the run on it.
 */
bool capture_failed(void);

/**
 * Record that the chip lost a frame to a receive overrun (RXOVRR).
 *
 * Called from the receive-error callback each time the overrun bit is
 * set. The count it keeps is stamped on every frame capture_put() takes
 * afterwards, so a frame carries the losses that happened before it.
 * capture_init() resets it.
 */
void capture_note_chip_loss(void);

/**
 * Take the oldest frame not yet consumed.
 *
 * Never blocks beyond the ring's lock. Accounts the ring's overrun
 * first, and stamps the cumulative count on @p out->lost_ring.
 *
 * @param[out] out	the frame, copied out of the ring
 * @return true		a frame was copied into @p out
 * @return false	the ring is empty
 */
bool capture_get(struct capture_frame *out);

/**
 * Wait until the ring holds a frame, or the producer has finished.
 *
 * For the consumer thread. A frame published before the call returns at
 * once.
 *
 * @param[in] timeout_ms	how long to wait, in milliseconds
 * @return 0		a frame is waiting for capture_get()
 * @return -ETIMEDOUT	nothing arrived within @p timeout_ms
 * @return -ESHUTDOWN	capture_finish() was called and the ring is empty:
 *			nothing more will arrive
 */
int capture_wait(int timeout_ms);

#ifdef CAPTURE_TEST
/**
 * Test only: start the ring's sequence counters at @p n, on an empty
 * ring, so a test reaches the 32-bit edge without capturing 2^32
 * frames. Call it after capture_init().
 */
void capture_test_start_at(uint64_t n);
#endif

/**
 * Say the producer has stopped: no capture_put() follows.
 *
 * Wakes the consumer, which then empties the ring and sees -ESHUTDOWN
 * from capture_wait(). capture_init() clears it.
 */
void capture_finish(void);

/**
 * Say the consumer has stopped taking frames: no capture_get() follows.
 *
 * From here capture_put() stores nothing and counts the frame in
 * @p capture_stats::captured_after_stop, and no overrun is booked, since
 * nothing is lost by a ring nobody reads. capture_init() clears it.
 */
void capture_consumer_gone(void);

/**
 * Publish the forwarder's counts, for capture_stats() to hand out.
 *
 * Called by the forwarder after each frame; replaces what was published
 * before. capture_init() zeroes it.
 *
 * @param[in] fwd	the counts as they stand
 */
void capture_forwarded(const struct capture_forwarded *fwd);

/**
 * The counters, the forwarder's last publish included, copied under the
 * ring's lock, so the snapshot is
 * consistent with itself and safe to take from either thread.
 */
struct capture_stats capture_stats(void);

/**
 * Flatten a captured frame into the shape a dissector sees.
 *
 * The conversion lives here, next to the struct it reads, rather than in
 * main.c where its only caller is: this is the one place the two
 * representations meet, and putting it here is what lets
 * tests/sniffer/capture.c check the mapping. dissect.h explains why the
 * flat form exists at all (in short: @p capture_frame's size depends on
 * a driver compile-time option, so it must not cross a plugin boundary).
 *
 * @p out->data points into @p in, so @p in must outlive @p out.
 *
 * A frame captured with the metadata read-out carries DISSECT_F_METADATA
 * and the readings; one captured without it carries neither, and every
 * radio field is 0 rather than whatever the slot held, so that a
 * dissector cannot mistake stale bytes for a reading.
 *
 * @param[out] out	the flat form
 * @param[in]  in	the captured frame
 */
void capture_to_dissect(struct dissect_frame *out,
			const struct capture_frame *in);

#endif

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
