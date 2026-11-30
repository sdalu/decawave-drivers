/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The sniffer's forwarding policy (sniffer/app/unix/forward.c), against
 * fake sinks that record what they were handed, and the real dissector
 * registry. Written against what forward.h says, not against its body.
 *
 * Covers:
 *  - with no dissector registered every sink is called, in array order,
 *    with no line, and the frame counts as passed, even with the filter
 *    on;
 *  - a frame the filter refuses reaches no sink and is not passed, and
 *    the same frame goes through when the filter is off;
 *  - a dissector's line reaches every sink when a line is wanted, and
 *    not at all when none is (describe() is then not even called);
 *  - a sink that fails makes forward_frame() return -1 while the sinks
 *    after it are still called, and the frame still counts as passed;
 *  - the loss counts reach each sink unchanged;
 *  - forward_close() closes every sink that has a close, returns -1 when
 *    one fails and still closes the rest.
 *
 * One line per case; a failing case says why on its own line. Run by
 * tests/tests-sniffer.sh.
 */

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "forward.h"
#include "dissect.h"

#include "../common/check.h"


/*----------------------------------------------------------------------*/
/* Fixtures								*/
/*----------------------------------------------------------------------*/

#define NSINKS 3

struct rec {
    int           calls;
    int           order;		/* position in the global call order */
    int           result;	/* what write() returns              */
    char          note[64];
    bool          had_note;
    unsigned long ring, chip;
    int           closed;
    int           close_result;
};

static struct rec recs[NSINKS];
static int        order;	/* calls made so far, all sinks */

static int
_write(void *ctx, const struct capture_frame *f, const char *note,
       unsigned long ring, unsigned long chip)
{
    struct rec *r = ctx;

    (void)f;
    r->calls++;
    r->order = ++order;
    r->had_note = (note != NULL);
    snprintf(r->note, sizeof(r->note), "%s", note != NULL ? note : "");
    r->ring = ring;
    r->chip = chip;
    return r->result;
}

static int
_close(void *ctx)
{
    struct rec *r = ctx;

    r->closed++;
    return r->close_result;
}

static struct forward_sink sinks[NSINKS];

static void
_reset(void)
{
    memset(recs, 0, sizeof(recs));
    order = 0;
    for (int i = 0; i < NSINKS; i++) {
	sinks[i].ctx   = &recs[i];
	sinks[i].write = _write;
	sinks[i].close = _close;
    }
}

static int accept_calls, describe_calls;

/* Accepts a frame whose first byte is 1, claims every frame. */
static bool
_accept(const struct dissect_frame *f)
{
    accept_calls++;
    return (f->length > 0) && (f->data[0] == 1);
}

static size_t
_describe(const struct dissect_frame *f, char *out, size_t outsz)
{
    describe_calls++;
    return (size_t)snprintf(out, outsz, "D len=%zu", f->length);
}

static const struct dissector dis = {
    .abi      = DISSECT_ABI,
    .name     = "fwd-test",
    .version  = "0",
    .accept   = _accept,
    .describe = _describe,
};

static struct capture_frame
_frame(uint8_t first)
{
    struct capture_frame f;

    memset(&f, 0, sizeof(f));
    f.data[0] = first;
    f.length = f.reported = 4;
    return f;
}

static const char *
_all_called(int want)
{
    for (int i = 0; i < NSINKS; i++)
	if (recs[i].calls != want)
	    return REASON("sink %d called %d times, wanted %d",
			  i, recs[i].calls, want);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* Cases								*/
/*----------------------------------------------------------------------*/

static const char *
no_dissectors(void)
{
    struct forward_opts o = { .filter = true, .want_line = true };
    struct capture_frame f = _frame(9);
    bool passed = false;
    const char *why;
    int rc;

    _reset();
    rc = forward_frame(&o, sinks, NSINKS, &f, 0, 0, &passed);
    if (rc != 0)
	return REASON("returned %d, wanted 0", rc);
    if (!passed)
	return "not passed with no dissector registered";
    if ((why = _all_called(1)) != NULL)
	return why;
    for (int i = 0; i < NSINKS; i++) {
	if (recs[i].had_note)
	    return REASON("sink %d got a line with no dissector", i);
	if (recs[i].order != i + 1)
	    return REASON("sink %d ran at position %d", i, recs[i].order);
    }
    return NULL;
}

static const char *
filter_drops(void)
{
    struct forward_opts o = { .filter = true, .want_line = true };
    struct capture_frame f = _frame(2);
    bool passed = true;
    int rc;

    _reset();
    accept_calls = describe_calls = 0;
    rc = forward_frame(&o, sinks, NSINKS, &f, 0, 0, &passed);
    if (rc != 0)
	return REASON("returned %d, wanted 0", rc);
    if (passed)
	return "a refused frame is reported as passed";
    if (_all_called(0) != NULL)
	return "a sink was called for a refused frame";
    if (accept_calls != 1)
	return REASON("accept() ran %d times", accept_calls);
    if (describe_calls != 0)
	return "describe() ran for a refused frame";
    return NULL;
}

static const char *
filter_off_passes(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(2);
    bool passed = false;
    const char *why;

    _reset();
    accept_calls = describe_calls = 0;
    forward_frame(&o, sinks, NSINKS, &f, 0, 0, &passed);
    if (!passed)
	return "not passed with the filter off";
    if ((why = _all_called(1)) != NULL)
	return why;
    if (accept_calls != 0)
	return "accept() ran with the filter off";
    return NULL;
}

static const char *
accepted_frame_passes(void)
{
    struct forward_opts o = { .filter = true, .want_line = false };
    struct capture_frame f = _frame(1);
    bool passed = false;

    _reset();
    forward_frame(&o, sinks, NSINKS, &f, 0, 0, &passed);
    if (!passed)
	return "an accepted frame is not passed";
    return _all_called(1);
}

static const char *
line_reaches_sinks(void)
{
    struct forward_opts o = { .filter = false, .want_line = true };
    struct capture_frame f = _frame(1);
    bool passed = false;

    _reset();
    forward_frame(&o, sinks, NSINKS, &f, 0, 0, &passed);
    for (int i = 0; i < NSINKS; i++) {
	if (!recs[i].had_note)
	    return REASON("sink %d got no line", i);
	if (strcmp(recs[i].note, "D len=4") != 0)
	    return REASON("sink %d got \"%s\"", i, recs[i].note);
    }
    return NULL;
}

static const char *
no_line_unless_wanted(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(1);
    bool passed = false;

    _reset();
    describe_calls = 0;
    forward_frame(&o, sinks, NSINKS, &f, 0, 0, &passed);
    if (describe_calls != 0)
	return "describe() ran though no line was wanted";
    for (int i = 0; i < NSINKS; i++)
	if (recs[i].had_note)
	    return REASON("sink %d got a line nobody asked for", i);
    return NULL;
}

static const char *
failing_sink(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(1);
    bool passed = false;
    int rc;

    _reset();
    recs[0].result = -5;
    rc = forward_frame(&o, sinks, NSINKS, &f, 0, 0, &passed);
    if (rc != -1)
	return REASON("returned %d, wanted -1", rc);
    if (!passed)
	return "a failing sink made the frame not count as passed";
    return _all_called(1);
}

static const char *
loss_counts(void)
{
    struct forward_opts o = { .filter = false, .want_line = false };
    struct capture_frame f = _frame(1);
    bool passed = false;

    _reset();
    forward_frame(&o, sinks, NSINKS, &f, 7, 11, &passed);
    for (int i = 0; i < NSINKS; i++)
	if ((recs[i].ring != 7) || (recs[i].chip != 11))
	    return REASON("sink %d got ring %lu chip %lu",
			  i, recs[i].ring, recs[i].chip);
    return NULL;
}

static const char *
close_all(void)
{
    int rc;

    _reset();
    sinks[2].close = NULL;
    recs[0].close_result = -1;
    rc = forward_close(sinks, NSINKS);
    if (rc != -1)
	return REASON("returned %d with a failing close, wanted -1", rc);
    if ((recs[0].closed != 1) || (recs[1].closed != 1))
	return "a sink was not closed after an earlier one failed";

    _reset();
    rc = forward_close(sinks, NSINKS);
    if (rc != 0)
	return REASON("returned %d, wanted 0", rc);
    if ((recs[0].closed != 1) || (recs[2].closed != 1))
	return "not every sink was closed";
    return NULL;
}


int
main(void)
{
    /* Before any dissector exists. */
    step("no dissectors: every sink is called, in order",
	 no_dissectors());

    if (dissect_register(&dis) < 0) {
	printf("FAIL: the test dissector did not register\n");
	return 1;
    }

    step("the filter drops a frame: no sink, not passed", filter_drops());
    step("filter off: the same frame goes through", filter_off_passes());
    step("filter on, frame accepted: passed", accepted_frame_passes());
    step("a dissector line reaches every sink", line_reaches_sinks());
    step("no line is made when none is wanted", no_line_unless_wanted());
    step("a failing sink: -1, the others still called", failing_sink());
    step("the loss counts reach each sink", loss_counts());
    step("forward_close() closes all, reports a failure", close_all());

    dissect_close_all();
    return failures != 0;
}
