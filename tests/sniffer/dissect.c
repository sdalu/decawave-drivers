/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The dissector registry and the shared-object loader, with no chip, no
 * radio and no Linux.
 *
 * dissect.c was written to be reachable from here: the interface in
 * dissect.h carries no driver type (it says why: struct capture_frame's
 * size depends on a driver compile-time option and must not cross a
 * plugin boundary), and dlopen(3) is POSIX. So the whole of both routes
 * can be exercised on whatever host the tree is checked out on, which
 * matters most for the refusals: getting an ABI check or a missing-symbol
 * report wrong is the sort of thing that otherwise surfaces on a Pi, with
 * somebody's plugin, at a bench.
 *
 * Covers, in the registry:
 *  - a well-formed dissector registers, and its name and version come
 *    back out;
 *  - an ABI that is not DISSECT_ABI is refused, and the count does not
 *    move;
 *  - so are a dissector with no name, and one with neither accept() nor
 *    describe() (which could do nothing, so registering it would put a
 *    working-looking name in --list-dissectors);
 *  - so are two compiled-in dissectors with one name, and two loaded ones;
 *  - the table's limit is enforced: the ninth is refused, the first eight
 *    are not disturbed;
 *  - describe(): the first dissector to claim a frame wins (in the
 *    listing order below) and the rest are not consulted, a frame nobody
 *    claims yields 0 and leaves the output string empty, and both
 *    outcomes move the right counter;
 *  - the filter: selecting an unknown name gives -ENOENT and a
 *    describe-only dissector -ENOTSUP, only the selected dissector's
 *    accept() is ever called (a compiled-in one that accepts everything
 *    beside a loaded one that refuses, selected either way), each refusal
 *    moves dropped once, and close_all() clears the selection;
 *  - the listing order: loaded first, then compiled-in; a loaded
 *    dissector that describes and accepts what it claims is asked before
 *    the compiled-in one that takes everything, which gets the rest;
 *  - shadowing: a loaded dissector named like a compiled-in one is handed
 *    it in open() (NULL when there is none), the registry consults the
 *    shadowed one for nothing (not accept, not describe, not the name the
 *    filter resolves), the loaded one defers to it through the pointer,
 *    and the listing puts the shadowed one last, marked;
 *  - open_all() passes NULL args to a dissector registered in-process,
 *    and reports a dissector whose open() refuses;
 *  - close_all() calls every close() and empties the table.
 *
 * And in the loader:
 *  - a bare library name is refused rather than searched for on the
 *    library path (this program runs privileged on a Pi);
 *  - so is a path that does not exist;
 *  - so is a shared object that loads but exports no uwb_dissector, one
 *    exporting only uwb_dissector_v1, and one whose dissector is of abi 2
 *    (refused with both numbers in the message);
 *  - a real shared object loads, its describe() runs, its open() is
 *    handed the args from PATH:args, and close_all() unloads it.
 *
 * The loader cases need five shared objects, which tests/tests-sniffer.sh
 * builds and passes as argv[1]. Run without that argument, they are
 * skipped and say so, so that a host which cannot build a shared object
 * still gets the registry checked.
 *
 * Several cases here make dissect.c report a refusal on stderr. Those
 * lines are expected output, not noise from a failure;
 * tests/tests-sniffer.sh keeps them out of sight unless a case fails.
 *
 * One line per case; a failing case says why on its own line. Run by
 * tests/tests-sniffer.sh.
 */

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "dissect.h"

#include "../common/check.h"


/*----------------------------------------------------------------------*/
/* Fixtures                                                              */
/*----------------------------------------------------------------------*/

/* Which hooks ran, so that a case can check that the one that should not
 * have been called was not. */
static int  called_describe_a, called_describe_b;
static int  called_accept_a, called_accept_b;
static int  called_close_a, called_close_b;
static char open_args_a[64];

static size_t
_describe_a(const struct dissect_frame *f, char *out, size_t outsz)
{
    called_describe_a++;
    /* Claims a frame whose first byte is 1, and nothing else. */
    if ((f->length == 0) || (f->data[0] != 1))
	return 0;
    return (size_t)snprintf(out, outsz, "A seq=%u", (unsigned)f->seq);
}

static size_t
_describe_b(const struct dissect_frame *f, char *out, size_t outsz)
{
    called_describe_b++;
    if ((f->length == 0) || (f->data[0] != 2))
	return 0;
    return (size_t)snprintf(out, outsz, "B seq=%u", (unsigned)f->seq);
}

static bool
_accept_a(const struct dissect_frame *f)
{
    called_accept_a++;
    return (f->length > 0) && (f->data[0] == 1);
}

static bool
_accept_b(const struct dissect_frame *f)
{
    called_accept_b++;
    return (f->length > 0) && (f->data[0] == 2);
}

static int
_open_a(const char *args, const struct dissector *shadowed)
{
    (void)shadowed;
    snprintf(open_args_a, sizeof(open_args_a), "%s",
	     (args != NULL) ? args : "(null)");
    return 0;
}

static int
_open_refuses(const char *args, const struct dissector *shadowed)
{
    (void)args;
    (void)shadowed;
    return -1;
}

static void _close_a(void) { called_close_a++; }
static void _close_b(void) { called_close_b++; }

static const struct dissector dis_a = {
    .abi = DISSECT_ABI, .name = "A", .version = "1",
    .open = _open_a, .accept = _accept_a, .describe = _describe_a,
    .close = _close_a,
};

static const struct dissector dis_b = {
    .abi = DISSECT_ABI, .name = "B", .version = "2",
    .open = NULL, .accept = _accept_b, .describe = _describe_b,
    .close = _close_b,
};

/* describe only, no accept: the shape that makes --dissect-filter a
 * no-op rather than a blackout. */
static const struct dissector dis_describe_only = {
    .abi = DISSECT_ABI, .name = "describe-only", .version = "1",
    .describe = _describe_a,
};

static const struct dissector dis_bad_abi = {
    .abi = DISSECT_ABI + 1u, .name = "wrong-abi", .describe = _describe_a,
};

static const struct dissector dis_no_name = {
    .abi = DISSECT_ABI, .name = NULL, .describe = _describe_a,
};

static const struct dissector dis_empty_name = {
    .abi = DISSECT_ABI, .name = "", .describe = _describe_a,
};

static const struct dissector dis_no_hooks = {
    .abi = DISSECT_ABI, .name = "inert", .version = "1",
};

static const struct dissector dis_open_refuses = {
    .abi = DISSECT_ABI, .name = "refuses", .describe = _describe_a,
    .open = _open_refuses,
};

/* A frame whose first byte selects which fixture claims it. */
static void
frame_init(struct dissect_frame *f, const uint8_t *data, size_t len)
{
    memset(f, 0, sizeof(*f));
    f->data            = data;
    f->length          = len;
    f->reported        = len;
    f->seq             = 7;
}

/* dissect_load(@p path) with stderr redirected into @p msg, so that a
 * case can check what the refusal says; returns dissect_load()'s value. */
static int
capture_stderr(char *msg, size_t msgsz, const char *path)
{
    char  name[] = "dissect-stderr-XXXXXX";
    int   saved, fd, rc;
    ssize_t n;

    msg[0] = '\0';
    fd = mkstemp(name);
    if (fd < 0)
	return dissect_load(path);
    fflush(stderr);
    saved = dup(STDERR_FILENO);
    dup2(fd, STDERR_FILENO);

    rc = dissect_load(path);

    fflush(stderr);
    dup2(saved, STDERR_FILENO);
    close(saved);
    lseek(fd, 0, SEEK_SET);
    n = read(fd, msg, msgsz - 1);
    msg[(n > 0) ? n : 0] = '\0';
    close(fd);
    unlink(name);
    return rc;
}

static void
reset(void)
{
    dissect_close_all();
    called_describe_a = called_describe_b = 0;
    called_accept_a   = called_accept_b   = 0;
    called_close_a    = called_close_b    = 0;
    open_args_a[0]    = '\0';
}


/*----------------------------------------------------------------------*/
/* 1. Registration, and what it refuses                                  */
/*----------------------------------------------------------------------*/

static const char *
case_register(void)
{
    reset();

    if (dissect_count() != 0)
	return REASON("after close_all, count is %u, want 0", dissect_count());

    if (dissect_register(&dis_a) != 0)
	return "a well-formed dissector was refused";
    if (dissect_count() != 1)
	return REASON("count %u after one register, want 1", dissect_count());
    if ((dissect_name(0) == NULL) || (strcmp(dissect_name(0), "A") != 0))
	return REASON("name(0) is '%s', want 'A'",
		      dissect_name(0) ? dissect_name(0) : "(null)");
    if ((dissect_version(0) == NULL) ||
	(strcmp(dissect_version(0), "1") != 0))
	return "version(0) is not '1'";

    /* Out of range, rather than off the end of the table. */
    if (dissect_name(1) != NULL)
	return "name(1) is not NULL with one dissector registered";
    if (dissect_name(99) != NULL)
	return "name(99) is not NULL";

    if (dissect_register(NULL) >= 0)
	return "a NULL dissector was accepted";
    if (dissect_count() != 1)
	return "a refused registration changed the count";

    return NULL;
}

static const char *
case_register_refusals(void)
{
    reset();

    if (dissect_register(&dis_bad_abi) >= 0)
	return "a dissector with the wrong ABI was accepted";
    if (dissect_count() != 0)
	return "a wrong-ABI dissector was counted";

    if (dissect_register(&dis_no_name) >= 0)
	return "a dissector with a NULL name was accepted";
    if (dissect_register(&dis_empty_name) >= 0)
	return "a dissector with an empty name was accepted";

    if (dissect_register(&dis_no_hooks) >= 0)
	return "a dissector with neither accept() nor describe() was accepted";

    if (dissect_count() != 0)
	return REASON("count %u after four refusals, want 0",
		      dissect_count());

    /* One name, one compiled-in dissector. */
    if (dissect_register(&dis_a) != 0)
	return "a well-formed dissector was refused";
    if (dissect_register(&dis_a) >= 0)
	return "a second compiled-in dissector named 'A' was accepted";
    if (dissect_count() != 1)
	return REASON("count %u after a duplicate name, want 1",
		      dissect_count());

    return NULL;
}

static const char *
case_table_full(void)
{
    /* Eight distinct structs, because dissect_register() keeps the
     * pointer: registering one struct eight times would not fill a table
     * that holds pointers to different things in the real program. */
    static struct dissector many[9];
    static char             names[9][8];
    unsigned i;

    reset();

    for (i = 0; i < 9; i++) {
	many[i].abi      = DISSECT_ABI;
	snprintf(names[i], sizeof(names[i]), "many%u", i);
	many[i].name     = names[i];
	many[i].version  = "1";
	many[i].describe = _describe_a;
    }

    for (i = 0; i < 8; i++) {
	if (dissect_register(&many[i]) != 0)
	    return REASON("dissector %u of 8 was refused", i + 1);
    }
    if (dissect_count() != 8)
	return REASON("count %u after eight, want 8", dissect_count());

    if (dissect_register(&many[8]) >= 0)
	return "a ninth dissector was accepted";
    if (dissect_count() != 8)
	return REASON("count %u after the ninth was refused, want 8",
		      dissect_count());

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 2. describe(): first to claim wins                                    */
/*----------------------------------------------------------------------*/

static const char *
case_describe(void)
{
    const uint8_t          for_b[] = { 2, 0, 0 };
    const uint8_t          for_none[] = { 9, 9, 9 };
    struct dissect_frame   f;
    char                   out[64];
    size_t                 n;
    struct dissect_stats   before;

    reset();
    if ((dissect_register(&dis_a) != 0) || (dissect_register(&dis_b) != 0))
	return "registering the two fixtures failed";

    before = *dissect_stats();

    /* A claims nothing here, B claims it: both are asked, in order. */
    frame_init(&f, for_b, sizeof(for_b));
    n = dissect_describe(&f, out, sizeof(out));
    if (n == 0)
	return "B did not claim a frame it should have";
    if (strcmp(out, "B seq=7") != 0)
	return REASON("describe wrote '%s', want 'B seq=7'", out);
    if (n != strlen("B seq=7"))
	return REASON("describe returned %zu, want %zu", n,
		      strlen("B seq=7"));
    if (called_describe_a != 1)
	return REASON("A's describe ran %d times, want 1", called_describe_a);
    if (dissect_stats()->described != before.described + 1)
	return "a claimed frame did not move the described counter";

    /* A claims it, so B must not be asked at all. */
    called_describe_a = called_describe_b = 0;
    {
	const uint8_t for_a[] = { 1, 0, 0 };

	frame_init(&f, for_a, sizeof(for_a));
	n = dissect_describe(&f, out, sizeof(out));
	if ((n == 0) || (strcmp(out, "A seq=7") != 0))
	    return REASON("describe wrote '%s', want 'A seq=7'", out);
	if (called_describe_b != 0)
	    return "B's describe ran although A had already claimed the frame";
    }

    /* Nobody claims it: 0, an empty string, and the other counter. */
    before = *dissect_stats();
    frame_init(&f, for_none, sizeof(for_none));
    snprintf(out, sizeof(out), "not cleared");
    n = dissect_describe(&f, out, sizeof(out));
    if (n != 0)
	return REASON("describe returned %zu for an unclaimed frame", n);
    if (out[0] != '\0')
	return REASON("describe left '%s' in the buffer, want it empty", out);
    if (dissect_stats()->unrecognised != before.unrecognised + 1)
	return "an unclaimed frame did not move the unrecognised counter";

    /* No room, and no dissectors consulted. */
    called_describe_a = 0;
    if (dissect_describe(&f, out, 0) != 0)
	return "describe with outsz 0 did not return 0";
    if (dissect_describe(&f, NULL, sizeof(out)) != 0)
	return "describe with a NULL buffer did not return 0";

    return NULL;
}


/* Accepts and describes every frame, as the compiled-in IEEE 802.15.4
 * dissector does for every frame it can parse. */
static int called_all_accept, called_all_describe;

static bool
_accept_all(const struct dissect_frame *f)
{
    (void)f;
    called_all_accept++;
    return true;
}

static size_t
_describe_all(const struct dissect_frame *f, char *out, size_t outsz)
{
    (void)f;
    called_all_describe++;
    return (size_t)snprintf(out, outsz, "compiled-in");
}

static const struct dissector dis_all = {
    .abi = DISSECT_ABI, .name = "everything", .version = "1",
    .accept = _accept_all, .describe = _describe_all,
};

/*----------------------------------------------------------------------*/
/* 3. The filter: one named dissector decides                            */
/*----------------------------------------------------------------------*/

static const char *
case_select(void)
{
    const uint8_t        for_a[]  = { 1, 0, 0 };
    const uint8_t        none[]   = { 9, 9, 9 };
    struct dissect_frame f;
    struct dissect_stats before;
    struct dissect_info  info;

    reset();
    if ((dissect_register(&dis_a) != 0) || (dissect_register(&dis_b) != 0) ||
	(dissect_register(&dis_describe_only) != 0))
	return "registering the fixtures failed";

    if (dissect_filter_select("no-such-name") != -ENOENT)
	return "selecting an unknown name did not give -ENOENT";
    if (dissect_filter_select("describe-only") != -ENOTSUP)
	return "selecting a dissector with no accept() did not give -ENOTSUP";
    if (dissect_filter_select("A") != 0)
	return "selecting 'A' failed";

    /* Only A is asked: B is registered, and accepts what A refuses. */
    frame_init(&f, for_a, sizeof(for_a));
    before = *dissect_stats();
    if (!dissect_accept(&f))
	return "a frame the selected dissector accepts was dropped";
    if (dissect_stats()->dropped != before.dropped)
	return "an accepted frame moved the dropped counter";

    frame_init(&f, (const uint8_t[]){ 2, 0, 0 }, 3);
    if (dissect_accept(&f))
	return "a frame only B accepts was forwarded with A selected";
    if (dissect_stats()->dropped != before.dropped + 1)
	return "a refused frame did not move dropped by one";
    frame_init(&f, none, sizeof(none));
    if (dissect_accept(&f))
	return "a frame nobody accepts was forwarded";
    if (dissect_stats()->dropped != before.dropped + 2)
	return "the second refusal did not move dropped by one more";
    if (called_accept_b != 0)
	return "B's accept ran although A was selected";

    /* The listing marks the one selected. */
    if (!dissect_info(0, &info) || !info.filter ||
	(strcmp(info.name, "A") != 0))
	return "the listing does not mark 'A' as the filter";
    if (!dissect_info(1, &info) || info.filter)
	return "the listing marks a dissector that is not the filter";

    /* Cleared with the table. */
    dissect_close_all();
    if (dissect_register(&dis_a) != 0)
	return "registering 'A' again failed";
    if (!dissect_info(0, &info) || info.filter)
	return "close_all did not clear the selection";

    return NULL;
}

/* A loaded dissector that refuses what the compiled-in one accepts, and
 * the selection either way round. */
static const char *
case_select_loaded(const char *dir)
{
    const uint8_t        mine[]  = { 0x41, 1, 2, 3 };
    const uint8_t        other[] = { 0x55, 1, 2, 3 };
    struct dissect_frame f;
    struct dissect_stats before;
    char                 path[512];

    reset();
    called_all_accept = called_all_describe = 0;
    if (dissect_register(&dis_all) != 0)
	return "registering the compiled-in fixture failed";
    snprintf(path, sizeof(path), "%s/dissect_plugin_ok.so", dir);
    if (dissect_load(path) != 0)
	return REASON("loading %s failed", path);

    if (dissect_filter_select("plugin-ok") != 0)
	return "selecting the loaded dissector failed";
    before = *dissect_stats();
    frame_init(&f, other, sizeof(other));
    if (dissect_accept(&f))
	return "a frame the selected loaded dissector refuses was forwarded";
    if (dissect_stats()->dropped != before.dropped + 1)
	return "the refusal did not move dropped by one";
    if (called_all_accept != 0)
	return "the compiled-in accept ran although another was selected";
    frame_init(&f, mine, sizeof(mine));
    if (!dissect_accept(&f))
	return "a frame the selected loaded dissector accepts was dropped";
    if (called_all_accept != 0)
	return "the compiled-in accept ran although another was selected";

    /* The other way round: the loaded accept would refuse this frame. */
    if (dissect_filter_select("everything") != 0)
	return "selecting the compiled-in dissector failed";
    before = *dissect_stats();
    frame_init(&f, other, sizeof(other));
    if (!dissect_accept(&f))
	return "a frame the selected compiled-in dissector accepts was dropped";
    if (called_all_accept != 1)
	return "the selected compiled-in accept did not run";
    if (dissect_stats()->dropped != before.dropped)
	return "an accepted frame moved the dropped counter";

    reset();
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 4. open_all() and close_all()                                         */
/*----------------------------------------------------------------------*/

static const char *
case_open_close(void)
{
    reset();

    if ((dissect_register(&dis_a) != 0) || (dissect_register(&dis_b) != 0))
	return "registering the two fixtures failed";

    if (dissect_open_all() != 0)
	return "open_all refused with two openable dissectors";
    /* A dissector registered in process has no PATH:args to be given, so
     * it must see NULL rather than an empty string or a stale pointer. */
    if (strcmp(open_args_a, "(null)") != 0)
	return REASON("open() saw args '%s', want NULL", open_args_a);

    if (dissect_close_all(), (dissect_count() != 0))
	return REASON("count %u after close_all, want 0", dissect_count());
    if ((called_close_a != 1) || (called_close_b != 1))
	return REASON("close ran %d/%d times, want 1/1",
		      called_close_a, called_close_b);

    /* A refusing open() is reported, and the others still run. */
    reset();
    if ((dissect_register(&dis_open_refuses) != 0) ||
	(dissect_register(&dis_a) != 0))
	return "registering the refusing fixture failed";
    if (dissect_open_all() >= 0)
	return "open_all did not report a dissector whose open() refused";
    if (strcmp(open_args_a, "(null)") != 0)
	return "a later dissector's open() was skipped after an earlier"
	       " refusal";

    /* close_all on an empty table is not an error. */
    reset();
    dissect_close_all();
    if (dissect_count() != 0)
	return "count is not 0 after close_all on an empty table";

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 4b. Loaded dissectors describe before compiled-in ones                 */
/*----------------------------------------------------------------------*/

static const char *
case_order(const char *dir)
{
    const uint8_t        mine[]  = { 0x41, 1, 2, 3 };
    const uint8_t        other[] = { 0x55, 1, 2, 3 };
    struct dissect_frame f;
    char                 path[512];
    char                 out[64];

    reset();
    called_all_accept = called_all_describe = 0;

    /* The compiled-in one registers first, as it does in the program. */
    if (dissect_register(&dis_all) != 0)
	return "registering the compiled-in fixture failed";
    snprintf(path, sizeof(path), "%s/dissect_plugin_ok.so", dir);
    if (dissect_load(path) != 0)
	return REASON("loading %s failed", path);

    if ((dissect_name(0) == NULL) || (strcmp(dissect_name(0), "plugin-ok") != 0))
	return "the loaded dissector is not listed first";
    if ((dissect_name(1) == NULL) || (strcmp(dissect_name(1), "everything") != 0))
	return "the compiled-in dissector is not listed second";
    if ((dissect_version(0) == NULL) ||
	(strcmp(dissect_version(0), "fixture") != 0))
	return "version(0) does not follow the consultation order";

    /* A frame the loaded one takes: it describes it, and the compiled-in
     * dissector is never asked. */
    frame_init(&f, mine, sizeof(mine));
    if (dissect_describe(&f, out, sizeof(out)) == 0)
	return "nothing described a frame the loaded dissector claims";
    if (strcmp(out, "plugin-ok len=4 seq=7") != 0)
	return REASON("described as '%s', want the loaded dissector's text",
		      out);
    if (called_all_describe != 0)
	return "the compiled-in describe ran although the loaded one claimed"
	       " the frame";

    /* Any other frame falls through to the compiled-in one. */
    frame_init(&f, other, sizeof(other));
    if ((dissect_describe(&f, out, sizeof(out)) == 0) ||
	(strcmp(out, "compiled-in") != 0))
	return REASON("described as '%s', want 'compiled-in'", out);
    if (called_all_describe != 1)
	return "the compiled-in describe did not run";

    reset();
    return NULL;
}


/*----------------------------------------------------------------------*/
/* 5. The loader's refusals                                              */
/*----------------------------------------------------------------------*/

static const char *
case_load_refusals(const char *dir)
{
    char path[512];

    reset();

    /* A name with no slash is a library name, which dlopen(3) would look
     * for on the library path. Refused: this program runs privileged on
     * a Pi, and a bare name is an invitation to load whatever a search
     * path turns up first. */
    if (dissect_load("libc.so") >= 0)
	return "a bare library name was loaded";
    if (dissect_load("dissect_plugin_ok.so") >= 0)
	return "a bare object name was loaded";
    if (dissect_count() != 0)
	return "a refused load was counted";

    if (dissect_load(NULL) >= 0)
	return "a NULL spec was accepted";
    if (dissect_load("") >= 0)
	return "an empty spec was accepted";

    snprintf(path, sizeof(path), "%s/there-is-no-such-plugin.so", dir);
    if (dissect_load(path) >= 0)
	return "a path that does not exist was loaded";

    /* Loads as a shared object, is not a dissector. */
    snprintf(path, sizeof(path), "%s/dissect_plugin_nosym.so", dir);
    if (dissect_load(path) >= 0)
	return "an object exporting no uwb_dissector was accepted";
    if (dissect_count() != 0)
	return "an object with no entry point was counted";

    /* Exports only the name an earlier interface used: not a dissector. */
    snprintf(path, sizeof(path), "%s/dissect_plugin_v1sym.so", dir);
    if (dissect_load(path) >= 0)
	return "an object exporting only uwb_dissector_v1 was accepted";
    if (dissect_count() != 0)
	return "an object with only the old entry point was counted";

    /* Right entry point, dissector of abi 2: refused, and the message
     * names both numbers (read back from stderr, where dissect.c says it). */
    snprintf(path, sizeof(path), "%s/dissect_plugin_abi2.so", dir);
    {
	char  msg[256];
	char  want[64];
	int   rc;

	rc = capture_stderr(msg, sizeof(msg), path);
	if (rc >= 0)
	    return "a dissector of abi 2 was accepted";
	snprintf(want, sizeof(want), "ABI 2, this sniffer speaks %u",
		 (unsigned)DISSECT_ABI);
	if (strstr(msg, want) == NULL)
	    return REASON("the abi refusal said '%s', want '%s' in it",
			  msg, want);
    }
    if (dissect_count() != 0)
	return "a dissector of abi 2 was counted";

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 6. Loading a real shared object, args and all                         */
/*----------------------------------------------------------------------*/

static const char *
case_load(const char *dir)
{
    const uint8_t        claimed[] = { 0x41, 1, 2, 3 };
    const uint8_t        other[]   = { 0x55, 1, 2, 3 };
    struct dissect_frame f;
    char                 path[512];
    char                 out[64];
    size_t               n;

    reset();

    snprintf(path, sizeof(path), "%s/dissect_plugin_ok.so", dir);
    if (dissect_load(path) != 0)
	return REASON("loading %s failed", path);
    if (dissect_count() != 1)
	return REASON("count %u after one load, want 1", dissect_count());
    if ((dissect_name(0) == NULL) ||
	(strcmp(dissect_name(0), "plugin-ok") != 0))
	return REASON("loaded dissector is named '%s', want 'plugin-ok'",
		      dissect_name(0) ? dissect_name(0) : "(null)");

    if (dissect_open_all() != 0)
	return "the loaded plugin's open() refused";

    /* Its describe() really runs, across the dlopen boundary. */
    frame_init(&f, claimed, sizeof(claimed));
    n = dissect_describe(&f, out, sizeof(out));
    if (n == 0)
	return "the loaded plugin did not claim a frame it should have";
    if (strcmp(out, "plugin-ok len=4 seq=7") != 0)
	return REASON("plugin wrote '%s'", out);

    frame_init(&f, other, sizeof(other));
    if (dissect_describe(&f, out, sizeof(out)) != 0)
	return "the loaded plugin claimed a frame it should not have";

    /* PATH:args reaches the plugin. Loaded a second time, with args, so
     * that the same object is proven to take them. */
    reset();
    snprintf(path, sizeof(path), "%s/dissect_plugin_ok.so:hello=1",
	     dir);
    if (dissect_load(path) != 0)
	return REASON("loading with args failed: %s", path);
    if (dissect_open_all() != 0)
	return "the loaded plugin's open() refused when given args";

    /* And unloading it is clean: nothing in the table, and a second
     * close_all() does not touch a handle it has already dropped. */
    dissect_close_all();
    if (dissect_count() != 0)
	return "count is not 0 after unloading the plugin";
    dissect_close_all();

    return NULL;
}


/* PATH:args with args of n bytes: the longest the entry holds is
 * accepted, one byte more is refused whole, not cut. */
static const char *
case_load_args_limit(const char *dir)
{
    char path[1024];
    char args[160];
    int  rc;

    reset();
    snprintf(path, sizeof(path), "%s/dissect_plugin_ok.so:", dir);
    const size_t plen = strlen(path);

    memset(args, 'x', sizeof(args));
    memcpy(path + plen, args, DISSECT_ARGS_MAX);
    path[plen + DISSECT_ARGS_MAX] = '\0';
    if ((rc = dissect_load(path)) != 0)
	return REASON("args of %d bytes refused: %d", DISSECT_ARGS_MAX, rc);
    if (dissect_count() != 1)
	return "a load with the longest args was not counted";

    reset();
    memcpy(path + plen, args, DISSECT_ARGS_MAX + 4);
    path[plen + DISSECT_ARGS_MAX + 4] = '\0';
    if ((rc = dissect_load(path)) != -E2BIG)
	return REASON("args of %d bytes: %d, want -E2BIG (%d)",
		      DISSECT_ARGS_MAX + 4, rc, -E2BIG);
    if (dissect_count() != 0)
	return "a load refused for its args was counted";

    return NULL;
}


/*----------------------------------------------------------------------*/
/* 7. Shadowing, and deferring to the shadowed dissector                 */
/*----------------------------------------------------------------------*/

/* A compiled-in dissector named "defer", the namesake of the fixture
 * dissect_plugin_defer.so. It counts what the registry asks of it and
 * says what it was asked, so the text shows whether the plugin reached
 * it through the pointer open() handed over. */
static int called_ci_accept, called_ci_describe, ci_opened;

static int
_open_ci(const char *args, const struct dissector *shadowed)
{
    (void)args;
    (void)shadowed;
    ci_opened = 1;
    return 0;
}

static bool
_accept_ci(const struct dissect_frame *f)
{
    (void)f;
    called_ci_accept++;
    return true;
}

static size_t
_describe_ci(const struct dissect_frame *f, char *out, size_t outsz)
{
    called_ci_describe++;
    if (f->length == 0)
	return (size_t)snprintf(out, outsz, "opened=%d", ci_opened);
    return (size_t)snprintf(out, outsz, "ci-describe");
}

static const struct dissector dis_ci = {
    .abi = DISSECT_ABI, .name = "defer", .version = "ci",
    .open = _open_ci, .accept = _accept_ci, .describe = _describe_ci,
};

static const char *
case_shadow(const char *dir)
{
    const uint8_t        normal[]   = { 0x41, 1, 2, 3 };
    const uint8_t        declined[] = { 0x7f, 1, 2, 3 };
    struct dissect_frame f;
    struct dissect_info  info;
    char                 path[512];
    char                 out[128];

    snprintf(path, sizeof(path), "%s/dissect_plugin_defer.so", dir);

    /* No namesake: open() is handed NULL. */
    reset();
    if (dissect_load(path) != 0)
	return REASON("loading %s failed", path);
    if (dissect_open_all() != 0)
	return "open_all refused the defer fixture";
    frame_init(&f, normal, sizeof(normal));
    if ((dissect_describe(&f, out, sizeof(out)) == 0) ||
	(strcmp(out, "defer(none)") != 0))
	return REASON("with no namesake the fixture said '%s'", out);

    /* A namesake: shadowed, handed over, opened first. */
    reset();
    called_ci_accept = called_ci_describe = ci_opened = 0;
    if (dissect_register(&dis_ci) != 0)
	return "registering the compiled-in namesake failed";
    if (dissect_load(path) != 0)
	return REASON("loading %s failed", path);
    if (dissect_count() != 2)
	return REASON("count %u with a shadowed one, want 2", dissect_count());

    if (!dissect_info(0, &info) || !info.loaded || (info.shadowed_by != NULL))
	return "the loaded 'defer' is not listed first, unmarked";
    if (!dissect_info(1, &info) || info.loaded ||
	(info.shadowed_by == NULL) || (strcmp(info.shadowed_by, "defer") != 0))
	return "the shadowed compiled-in 'defer' is not listed last, marked";

    /* Selected by name: the loaded one, and the shadowed one's own
     * accept never runs, not even to decide a frame the loaded one
     * declines. */
    if (dissect_filter_select("defer") != 0)
	return "selecting 'defer' failed";
    if (!dissect_info(0, &info) || !info.filter)
	return "the name 'defer' did not resolve to the loaded dissector";
    if (dissect_info(1, &info) && info.filter)
	return "the shadowed dissector was selected";

    if (dissect_open_all() != 0)
	return "open_all refused with a shadowed pair";
    if (!ci_opened)
	return "the shadowed dissector was not opened";
    called_ci_accept = called_ci_describe = 0;

    frame_init(&f, declined, sizeof(declined));
    if (dissect_accept(&f))
	return "a frame the loaded dissector declines was forwarded";
    if (called_ci_accept != 0)
	return "the registry consulted the shadowed accept";
    if (dissect_describe(&f, out, sizeof(out)) != 0)
	return "the shadowed dissector described a frame the loaded one"
	       " declined";
    if (called_ci_describe != 0)
	return "the registry consulted the shadowed describe";

    /* Deferring: the loaded one reaches the shadowed one through the
     * pointer it was handed, which was open already when it was. */
    frame_init(&f, normal, sizeof(normal));
    if (!dissect_accept(&f))
	return "the deferred accept did not carry the shadowed answer";
    if (called_ci_accept != 1)
	return REASON("the shadowed accept ran %d times, want 1",
		      called_ci_accept);
    if (dissect_describe(&f, out, sizeof(out)) == 0)
	return "the deferred describe produced nothing";
    if (strcmp(out, "defer(defer): ci-describe [open saw: opened=1]") != 0)
	return REASON("described as '%s'", out);
    if (called_ci_describe != 1)
	return REASON("the shadowed describe ran %d times, want 1",
		      called_ci_describe);

    reset();
    return NULL;
}

static const char *
case_same_name_loaded(const char *dir)
{
    char path[512];
    char msg[256];

    reset();
    snprintf(path, sizeof(path), "%s/dissect_plugin_ok.so", dir);
    if (dissect_load(path) != 0)
	return REASON("loading %s failed", path);
    if (capture_stderr(msg, sizeof(msg), path) >= 0)
	return "a second loaded dissector of the same name was accepted";
    if (strstr(msg, "plugin-ok") == NULL)
	return REASON("the refusal does not name the dissector: %s", msg);
    if (dissect_count() != 1)
	return REASON("count %u after the refused load, want 1",
		      dissect_count());

    reset();
    return NULL;
}


int
main(int argc, char **argv)
{
    const char *dir = (argc > 1) ? argv[1] : NULL;

    step("register: a well-formed dissector, and its name",
					     case_register());
    step("register: bad ABI, no name, no hooks all refused",
					     case_register_refusals());
    step("register: the table's limit is enforced",
					     case_table_full());
    step("describe: first to claim wins, and the counters move",
					     case_describe());
    step("filter: one named dissector, its refusals counted",
					     case_select());
    step("open_all and close_all",           case_open_close());

    if (dir != NULL) {
	step("load: bare names, missing files and non-dissectors refused",
					     case_load_refusals(dir));
	step("load: a real shared object, its args and its unloading",
					     case_load(dir));
	step("load: args past the entry's room are refused, not cut",
					     case_load_args_limit(dir));
	step("order: loaded dissectors describe before compiled-in",
					     case_order(dir));
	step("filter: a loaded and a compiled-in dissector, either selected",
					     case_select_loaded(dir));
	step("shadowing: handed over, consulted for nothing, deferred to",
					     case_shadow(dir));
	step("load: a second loaded dissector of one name is refused",
					     case_same_name_loaded(dir));
    } else {
	printf("skip: the loader cases (no fixture directory given)\n");
    }

    return failures == 0 ? 0 : 1;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
