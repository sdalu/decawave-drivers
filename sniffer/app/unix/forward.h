/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SNIFFER_FORWARD_H
#define SNIFFER_FORWARD_H

#include <stdbool.h>
#include <stddef.h>

#include "capture.h"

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
     * @param[in] lost_ring	frames the ring overwrote so far
     * @param[in] lost_chip	frames the chip overran so far
     * @return		0, or negative if the frame was not delivered
     *			(the sink has already said why). A failure is
     *			final: forward_frame() closes the sink and never
     *			calls it again.
     */
    int (*write)(void *ctx, const struct capture_frame *frame,
		 const char *note,
		 unsigned long lost_ring, unsigned long lost_chip);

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
    unsigned long written;	/**< frames this sink accepted               */
};

/** What became of one frame. */
enum forward_result {
    FORWARD_FILTERED,		/**< the dissect filter dropped it          */
    FORWARD_DELIVERED,		/**< every open sink accepted it            */
    FORWARD_NOT_DELIVERED,	/**< at least one sink failed on it         */
};

/** What forward_frame() needs to know of the command line. */
struct forward_opts {
    bool filter;	/**< --dissect-filter: drop what no dissector accepts */
    bool want_line;	/**< some sink uses the dissector's line            */
};

/**
 * Run one frame through the dissectors and hand it to every open sink.
 *
 * With dissectors registered and @p opts->filter set, a frame that
 * dissect_accept() refuses reaches no sink. Otherwise every sink that
 * has not failed is called, in array order, and a failing sink does not
 * stop the ones after it. A sink that fails is marked failed and closed
 * at once, and is never written again, so a dead output costs one
 * failure and not one per frame. The dissector's line is looked up only
 * when @p opts->want_line is set and a dissector is registered.
 *
 * @return	FORWARD_FILTERED, FORWARD_DELIVERED, or
 *		FORWARD_NOT_DELIVERED when a sink failed on this frame
 */
enum forward_result
forward_frame(const struct forward_opts *opts,
	      struct forward_sink *sinks, size_t nsinks,
	      const struct capture_frame *frame,
	      unsigned long lost_ring, unsigned long lost_chip);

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

#endif

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
