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
     *			(the sink has already said why)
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
};

/** What forward_frame() needs to know of the command line. */
struct forward_opts {
    bool filter;	/**< --dissect-filter: drop what no dissector accepts */
    bool want_line;	/**< some sink uses the dissector's line            */
};

/**
 * Run one frame through the dissectors and hand it to every sink.
 *
 * With dissectors registered and @p opts->filter set, a frame that
 * dissect_accept() refuses reaches no sink. Otherwise every sink is
 * called, in array order, and a failing sink does not stop the ones
 * after it. The dissector's line is looked up only when
 * @p opts->want_line is set and a dissector is registered.
 *
 * @param[out] passed	whether the frame went past the filter, which is
 *			what --count counts
 * @return		0, or -1 when any sink failed
 */
int forward_frame(const struct forward_opts *opts,
		  const struct forward_sink *sinks, size_t nsinks,
		  const struct capture_frame *frame,
		  unsigned long lost_ring, unsigned long lost_chip,
		  bool *passed);

/**
 * Close every sink, in array order, whatever one of them returns.
 *
 * @return		0, or -1 when any close failed
 */
int forward_close(const struct forward_sink *sinks, size_t nsinks);

#endif

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
