/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_SNIFFER_FORWARD_H
#define DW1000_SNIFFER_FORWARD_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>

#include "capture.h"

/** What a sink's write() returns for a frame it let pass without failing
 *  (the ethernet link's busy drops): not written, not a failure. */
#define FORWARD_SINK_DROPPED	1

/**
 * Where a frame goes: the pcapng file, the ethernet link, the -v line.
 *
 * Each sink is built by main.c, which owns the headers that need Linux
 * and bitters; forward.c sees only this struct, so the policy of what
 * reaches the sinks can be run on any host.
 */
struct forward_sink {
    const char *name;	/**< for the account, e.g. "pcapng"            */
    bool        output;	/**< false for the -v line, which cannot fail
			     *   and does not keep a run alive           */
    void *ctx;		/**< opaque, handed back to both functions   */

    /**
     * Deliver one frame. Never NULL.
     *
     * @param[in] ctx	this sink's context
     * @param[in] frame	the captured frame
     * @param[in] note	the dissector's line for it, or NULL
     * @return		0 when written, FORWARD_SINK_DROPPED when the
     *			sink dropped the frame and stays open (counted
     *			in @c dropped), or negative if the sink failed
     *			(it has already said why). A failure is final:
     *			forward_frame() closes the sink and never calls
     *			it again.
     */
    int (*write)(void *ctx, const struct capture_frame *frame,
		 const char *note);

    /**
     * Release the sink. NULL when there is nothing to release.
     *
     * @return		0, or negative if closing failed (the sink has
     *			already said why)
     */
    int (*close)(void *ctx);

    /* State kept by forward.c; main.c leaves it zeroed. */
    bool          failed;	/**< a write failed; the sink is closed      */
    bool          closed;	/**< close() has run                         */
    bool          close_failed;	/**< close() returned negative          */
    uint64_t      written;	/**< frames this sink accepted               */
    uint64_t      dropped;	/**< frames write() returned
				     *   FORWARD_SINK_DROPPED for                */
};

/** What became of one frame. */
enum forward_result {
    FORWARD_FILTERED,		/**< the dissect filter dropped it          */
    FORWARD_DELIVERED,		/**< every open sink accepted it            */
    FORWARD_DROPPED,		/**< no sink failed, but an open output
				     *   dropped it                            */
    FORWARD_NOT_DELIVERED,	/**< at least one sink failed on it         */
};

/** What forward_frame() needs to know of the command line. */
struct forward_opts {
    bool filter;	/**< --dissect-filter: drop what the selected one refuses */
    bool want_line;	/**< some sink uses the dissector's line            */
};

/**
 * Run one frame through the dissectors and hand it to every open sink.
 *
 * With @p opts->filter set (which needs dissect_filter_select() to have
 * named a dissector), a frame that dissect_accept() refuses reaches no
 * sink. Otherwise every sink that
 * has not failed is called, in array order, and a failing sink does not
 * stop the ones after it. A sink that fails is marked failed and closed
 * at once, and is never written again, so a dead output costs one
 * failure and not one per frame. The dissector's line is looked up only
 * when @p opts->want_line is set and a dissector is registered.
 *
 * A sink that returns FORWARD_SINK_DROPPED stays open; the frame is
 * counted in its dropped and not in its written.
 *
 * @return	FORWARD_FILTERED, FORWARD_DELIVERED (every open sink wrote
 *		it), FORWARD_DROPPED (no sink failed, an open output
 *		dropped it), or FORWARD_NOT_DELIVERED when a sink failed
 *		on this frame
 */
enum forward_result
forward_frame(const struct forward_opts *opts,
	      struct forward_sink *sinks, size_t nsinks,
	      const struct capture_frame *frame);

/**
 * How many output sinks (not the -v line) have not failed.
 */
size_t forward_outputs_open(const struct forward_sink *sinks, size_t nsinks);

/**
 * Close every sink not already closed, in array order, whatever one of
 * them returns.
 *
 * @return		0, or -1 when any close failed, this one's or an
 *			earlier one made when the sink failed
 */
int forward_close(struct forward_sink *sinks, size_t nsinks);

/** Why forward_run() returned. */
enum forward_end {
    FORWARD_END_DRAINED,	/**< capture_finish(), and the ring is empty  */
    FORWARD_END_COUNT,		/**< @p count frames were delivered
				     *   (dropped ones do not count)            */
    FORWARD_END_NO_OUTPUT,	/**< every output sink has failed            */
    FORWARD_END_ABANDONED,	/**< @p abandon was set; the rest stays in
				     the ring                                */
};

/**
 * The forwarding thread's whole life: take frames out of the ring as
 * they arrive and run each through forward_frame(), until there is
 * nothing more to do.
 *
 * It ends one of four ways. When the producer has called
 * capture_finish(), it forwards everything still in the ring and returns
 * FORWARD_END_DRAINED: that is how a signal ends a run, and a @p stop
 * already set by the signal does not cut the drain short. When @p count
 * is not 0 and that many frames were delivered, or when no output sink
 * is left open, it calls capture_consumer_gone() and sets @p stop, so the producer leaves its loop at its
 * next wake-up, and returns at once, leaving the rest in the ring.
 * When @p abandon is set (the second signal: the drain is given up) it
 * returns FORWARD_END_ABANDONED before taking another frame, whatever is
 * left in the ring and whether or not capture_finish() was called; the
 * frame in hand is finished first, however long its sinks take.
 *
 * After every frame it publishes its counts through capture_forwarded():
 * frames delivered, each sink's written, dropped and failed,
 * and the dissectors' stats. That publish is the only place they are
 * read from, during the run and after it.
 *
 * Reaches neither the chip nor bitters: only capture.c's consumer half,
 * the dissectors and the sinks. Blocks in capture_wait() and in the
 * sinks.
 *
 * @param[in]     opts		as for forward_frame()
 * @param[in,out] sinks		as for forward_frame()
 * @param[in]     nsinks	how many there are, at most
 *				CAPTURE_SINKS_MAX
 * @param[in]     count		--count: delivered frames to stop at, 0
 *				for no limit
 * @param[out]    stop		set when this side ends the run
 * @param[in]     abandon	set by the caller to give up the drain
 * @return			why it returned
 */
enum forward_end
forward_run(const struct forward_opts *opts,
	    struct forward_sink *sinks, size_t nsinks,
	    unsigned long count, atomic_bool *stop,
	    const volatile atomic_bool *abandon);

#endif

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
