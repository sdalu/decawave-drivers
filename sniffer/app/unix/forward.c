/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <assert.h>
#include <errno.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>

#include "forward.h"
#include "dissect.h"

/* How much room a dissector gets for its one line. It shares the pcapng
 * packet comment with the radio metadata, which takes most of
 * pcapng.c's 224 bytes, so this is deliberately the smaller half: a
 * dissector's job here is one line, not a decode tree. */
#define DISSECT_LINE_MAX	128

/* How long forward_run() sleeps in capture_wait() before looking again.
 * Every real wake-up is a frame or capture_finish() signalling the
 * condition variable; this bounds only how long a lost wake-up could
 * go unnoticed, the role POLL_TIMEOUT_MS plays for the reader. */
#define FORWARD_WAIT_MS		1000

/* Marks a sink failed and releases it. The sink's own write has already
 * said why it failed, so nothing is reported here. */
static void
_fail(struct forward_sink *s)
{
    s->failed = true;
    if (!s->closed) {
	s->closed = true;
	if ((s->close != NULL) && (s->close(s->ctx) < 0))
	    s->close_failed = true;
    }
}

enum forward_result
forward_frame(const struct forward_opts *opts,
	      struct forward_sink *sinks, size_t nsinks,
	      const struct capture_frame *frame)
{
    enum forward_result res  = FORWARD_DELIVERED;
    const char         *note = NULL;
    char                line[DISSECT_LINE_MAX];

    /* The dissectors, and the only place they run: on the forwarding
     * loop's thread, never in the receive callback. A dissector is
     * exactly the unbounded work the ring exists to keep out of rx_ok,
     * and a slow one shows up here as the ring's high-water mark
     * climbing toward its depth, which is the number that says whether
     * it is affordable.
     *
     * accept() first, so a frame nothing wants costs neither a describe()
     * nor a syscall. describe() only when a line has somewhere to go.
     */
    if (dissect_count() > 0) {
	struct dissect_frame df;

	capture_to_dissect(&df, frame);

	if (opts->filter && !dissect_accept(&df))
	    return FORWARD_FILTERED;

	if (opts->want_line &&
	    (dissect_describe(&df, line, sizeof(line)) > 0))
	    note = line;
    }

    for (size_t i = 0; i < nsinks; i++) {
	struct forward_sink *s = &sinks[i];

	if (s->failed)
	    continue;
	int rc = s->write(s->ctx, frame, note);

	if (rc < 0) {
	    _fail(s);
	    res = FORWARD_NOT_DELIVERED;
	} else if (rc == FORWARD_SINK_DROPPED) {
	    s->dropped++;
	    if (s->output && (res == FORWARD_DELIVERED))
		res = FORWARD_DROPPED;
	} else {
	    s->written++;
	}
    }

    return res;
}

size_t
forward_outputs_open(const struct forward_sink *sinks, size_t nsinks)
{
    size_t n = 0;

    for (size_t i = 0; i < nsinks; i++) {
	if (sinks[i].output && !sinks[i].failed)
	    n++;
    }
    return n;
}

int
forward_close(struct forward_sink *sinks, size_t nsinks)
{
    int rc = 0;

    for (size_t i = 0; i < nsinks; i++) {
	struct forward_sink *s = &sinks[i];

	if (!s->closed) {
	    s->closed = true;
	    if ((s->close != NULL) && (s->close(s->ctx) < 0))
		s->close_failed = true;
	}
	if (s->close_failed)
	    rc = -1;
    }

    return rc;
}

/* The counts as they stand, into capture.c, where the reader can take
 * them while this thread is blocked in a sink. */
static void
_publish(struct capture_forwarded *fw,
	 const struct forward_sink *sinks, size_t nsinks)
{
    fw->nsinks = nsinks;
    for (size_t i = 0; i < nsinks; i++) {
	fw->sink[i].written = sinks[i].written;
	fw->sink[i].dropped = sinks[i].dropped;
	fw->sink[i].failed  = sinks[i].failed;
    }
    fw->dissect = *dissect_stats();

    capture_forwarded(fw);
}

enum forward_end
forward_run(const struct forward_opts *opts,
	    struct forward_sink *sinks, size_t nsinks,
	    unsigned long count, atomic_bool *stop,
	    const volatile atomic_bool *abandon)
{
    struct capture_frame     frame;
    struct capture_forwarded fw = { 0 };

    /* A caller contract, not input: main.c's sink table is fixed. */
    assert(nsinks <= CAPTURE_SINKS_MAX);

    /* Once before any frame, so a run that forwards nothing still
     * accounts for every sink, at zero. */
    _publish(&fw, sinks, nsinks);

    for (;;) {
	if (atomic_load(abandon))
	    return FORWARD_END_ABANDONED;

	int rc = capture_wait(FORWARD_WAIT_MS);
	if (rc == -ESHUTDOWN)
	    return FORWARD_END_DRAINED;
	if (rc < 0)
	    continue;			/* a timeout: wait again */

	for (;;) {
	    /* Before each frame, so the second signal costs at most the
	     * one in hand. */
	    if (atomic_load(abandon))
		return FORWARD_END_ABANDONED;
	    if (!capture_get(&frame))
		break;

	    switch (forward_frame(opts, sinks, nsinks, &frame)) {
	    case FORWARD_FILTERED:		/* counted by dissect.c */
		break;
	    case FORWARD_DELIVERED:
		fw.delivered++;
		break;
	    case FORWARD_DROPPED:
	    case FORWARD_NOT_DELIVERED:
		break;
	    }
	    _publish(&fw, sinks, nsinks);

	    /* The account is the run's product, so a run with nowhere
	     * left to send frames ends here, cleanly, rather than
	     * capturing for nobody. */
	    if (forward_outputs_open(sinks, nsinks) == 0) {
		capture_consumer_gone();
		atomic_store(stop, true);
		return FORWARD_END_NO_OUTPUT;
	    }

	    if ((count > 0) && (fw.delivered >= count)) {
		capture_consumer_gone();
		atomic_store(stop, true);
		return FORWARD_END_COUNT;
	    }
	}
    }
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
