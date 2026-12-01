/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The dissector registry, and the loader for the shared-object route.
 *
 * Both routes end in the same place: a fixed table of pointers to
 * `struct dissector`, walked by the forwarding loop. What differs is who
 * fills it. A tree named by `DISSECTORS=` at build time provides one
 * function that calls dissect_register() (main.c calls it through the
 * SNIFFER_DISSECT_INIT macro build.sh defines), and `--dissector=PATH`
 * dlopen()s an object and asks it for the same struct.
 *
 * This file touches neither the chip nor Linux: dlopen(3) is POSIX and
 * the interface in dissect.h carries no driver type, deliberately (the
 * header says why). So it joins capture.c, wire.c and pcapng.c in the
 * part of this program that tests/tests-sniffer.sh can build and run on
 * any host, which is where the loader most wants to be tested: getting
 * an ABI refusal wrong is the kind of mistake that otherwise surfaces
 * only on a Pi, with a plugin, at a bench.
 *
 * Everything here runs on the forwarding loop's thread. Nothing in it is
 * reachable from the receive callback, and that is not an accident: a
 * dissector is exactly the sort of unbounded work that must not sit
 * inside rx_ok while the next frame lands in the other buffer. capture.c
 * carries the full version of that argument.
 */

#include <dlfcn.h>
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <errno.h>

#include "dissect.h"

/* Eight is not a measured number: it is "more than anyone has wanted",
 * and a fixed table so that registration cannot fail for want of memory
 * at a moment when there is nothing useful to do about it. A ninth
 * dissector is refused with a message rather than silently dropped. */
#define DISSECT_MAX	8u

struct entry {
    const struct dissector *d;
    void                   *handle;	/* dlopen handle, NULL if linked in */
    const char             *args;	/* from PATH:args, NULL if none     */
    char                    argbuf[DISSECT_ARGS_MAX + 1];
};

static struct entry        table[DISSECT_MAX];
static unsigned            count;
static struct dissect_stats stats;
static const struct entry *selected;	/* --dissect-filter's one, or NULL */

static bool
_loaded(const struct entry *e)
{
    return e->handle != NULL;
}

/* The loaded entry that shadows compiled-in entry @p e, or NULL. */
static const struct entry *
_shadowing(const struct entry *e)
{
    if (_loaded(e))
	return NULL;
    for (unsigned i = 0; i < count; i++) {
	if (_loaded(&table[i]) && (strcmp(table[i].d->name, e->d->name) == 0))
	    return &table[i];
    }
    return NULL;
}

/* The compiled-in entry that loaded entry @p e shadows, or NULL. */
static const struct entry *
_shadowed(const struct entry *e)
{
    if (!_loaded(e))
	return NULL;
    for (unsigned i = 0; i < count; i++) {
	if (!_loaded(&table[i]) && (strcmp(table[i].d->name, e->d->name) == 0))
	    return &table[i];
    }
    return NULL;
}

/* The listing order: dissectors loaded with --dissector (those holding a
 * dlopen handle) first, then the compiled-in ones, those a loaded one
 * shadows last, each group in registration order. A specialist named on
 * the command line is the operator's intent, so it is asked before the
 * compiled-in generalist (which describes every frame it can parse). The
 * table itself stays in registration order. Entry @p k of the order, or
 * NULL. */
static const struct entry *
_consulted(unsigned k)
{
    for (int pass = 0; pass < 3; pass++) {
	for (unsigned i = 0; i < count; i++) {
	    const struct entry *e = &table[i];

	    if (pass == 0) {
		if (!_loaded(e))
		    continue;
	    } else if (_loaded(e) || ((_shadowing(e) != NULL) != (pass == 2))) {
		continue;
	    }
	    if (k-- == 0)
		return e;
	}
    }
    return NULL;
}

/* Reported through this file rather than config.h's WARN, so that
 * dissect.c stays free of everything in config.h (which reaches bitters,
 * and so Linux). The test links this file without config.h at all. */
static void
_warn(const char *fmt, ...)
{
    va_list ap;

    fputs("dissect: ", stderr);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}

/* The one place an entry is added, for both routes. @p loaded says which
 * route, and so which names it may not repeat. Returns the slot used, or
 * negative. */
static int
_add(const struct dissector *d, bool loaded)
{
    if (d == NULL)
	return -EINVAL;

    /* The one version check, for both routes: a dissector built against
     * another revision of dissect.h is the failure this number exists to
     * catch, and "refused" with both numbers is the only report that
     * tells the author what to do about it. */
    if (d->abi != DISSECT_ABI) {
	_warn("refusing '%s': ABI %u, this sniffer speaks %u",
	      d->name ? d->name : "(unnamed)",
	      (unsigned)d->abi, (unsigned)DISSECT_ABI);
	return -EPROTO;
    }

    if ((d->name == NULL) || (d->name[0] == '\0')) {
	_warn("refusing a dissector with no name");
	return -EINVAL;
    }

    /* A dissector with neither hook cannot do anything. Registering it
     * would put a name in --list-dissectors that never runs, which reads
     * as "installed and working". */
    if ((d->accept == NULL) && (d->describe == NULL)) {
	_warn("refusing '%s': it has neither accept() nor describe()",
	      d->name);
	return -EINVAL;
    }

    /* A name stands for one dissector per route: --dissect-filter names
     * it, and a loaded one shadowing a compiled-in one is the only
     * sharing there is. */
    for (unsigned i = 0; i < count; i++) {
	if ((_loaded(&table[i]) == loaded) &&
	    (strcmp(table[i].d->name, d->name) == 0)) {
	    _warn("refusing '%s': a %s dissector of that name is already"
		  " registered", d->name, loaded ? "loaded" : "compiled-in");
	    return -EEXIST;
	}
    }

    if (count >= DISSECT_MAX) {
	_warn("refusing '%s': already holding %u dissectors",
	      d->name, DISSECT_MAX);
	return -ENOSPC;
    }

    table[count].d      = d;
    table[count].handle = NULL;
    table[count].args   = NULL;

    return (int)count++;
}

int
dissect_register(const struct dissector *d)
{
    int rc = _add(d, false);

    return (rc < 0) ? rc : 0;
}

int
dissect_load(const char *spec)
{
    char              path[512];
    const char       *args = NULL;
    const char       *colon;
    void             *handle;
    dissect_plugin_fn entry;
    const struct dissector *d;
    int               slot;

    if ((spec == NULL) || (spec[0] == '\0'))
	return -EINVAL;

    if (count >= DISSECT_MAX) {
	_warn("cannot load '%s': already holding %u dissectors",
	      spec, DISSECT_MAX);
	return -ENOSPC;
    }

    /* PATH:args, split at the LAST colon, and only when that colon
     * follows the file's extension (a '.' in the last component before
     * it), so that a path with a colon in a directory or file name
     * still works when no args are given: "/mnt/a:b/x.so" is all path,
     * "/mnt/a:b/x.so:k=v" is that path and "k=v". Args holding a colon
     * of their own are not supported. */
    colon = strrchr(spec, ':');
    if (colon != NULL) {
	const char *base = colon;

	while ((base > spec) && (base[-1] != '/'))
	    base--;
	if (memchr(base, '.', (size_t)(colon - base)) == NULL)
	    colon = NULL;
    }
    if (colon != NULL) {
	size_t plen = (size_t)(colon - spec);
	if (plen >= sizeof(path)) {
	    _warn("cannot load: path longer than %zu bytes", sizeof(path) - 1);
	    return -ENAMETOOLONG;
	}
	memcpy(path, spec, plen);
	path[plen] = '\0';
	args = colon + 1;
	/* Refused rather than cut: a types= list that lost its tail
	 * would make the plugin filter differently than asked. */
	if (strlen(args) > DISSECT_ARGS_MAX) {
	    _warn("cannot load '%s': arguments longer than %u bytes",
		  path, (unsigned)DISSECT_ARGS_MAX);
	    return -E2BIG;
	}
    } else {
	if (strlen(spec) >= sizeof(path)) {
	    _warn("cannot load: path longer than %zu bytes", sizeof(path) - 1);
	    return -ENAMETOOLONG;
	}
	strcpy(path, spec);
    }

    /* A name with no slash in it is not a path: dlopen(3) searches the
     * library path for it. That is surprising when you have just built
     * ./thing.so and asked for "thing.so", and it is worse than
     * surprising here, because this program runs privileged on a Pi
     * (SCHED_FIFO and mlockall both need it), so a bare name is an
     * invitation to load whatever a search path turns up first. Refused,
     * with the fix in the message.
     */
    if (strchr(path, '/') == NULL) {
	_warn("'%s' is a library name, not a path: dlopen(3) would search"
	      " the library path for it. Give a path, as in ./%s", path, path);
	return -EINVAL;
    }

    /* RTLD_NOW so that an unresolved symbol is a load failure here,
     * before the receiver is armed, rather than a crash on the first
     * frame. RTLD_LOCAL because nothing else should see the plugin's
     * symbols: the interface is one way, the sniffer calls the dissector,
     * which is also why the executable is not linked -rdynamic. */
    handle = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    if (handle == NULL) {
	/* -ENOEXEC for every "this file is not a usable dissector" case
	 * below as well. The errno value only tells main.c that the load
	 * failed; dlerror()'s text above is the actual diagnosis, and
	 * ELIBACC, which says this more precisely, is a Linux extension
	 * and would cost this file its portability for a number nobody
	 * reads. */
	_warn("cannot load '%s': %s", path, dlerror());
	return -ENOEXEC;
    }

    /* Cleared first: dlerror() is sticky, and a NULL from dlsym() is a
     * legitimate value for a symbol, so the error string is the only way
     * to tell "absent" from "present and null". */
    (void)dlerror();
    entry = (dissect_plugin_fn)(uintptr_t)dlsym(handle, DISSECT_PLUGIN_SYMBOL);
    if (entry == NULL) {
	_warn("'%s' exports no %s: not a dissector for this sniffer",
	      path, DISSECT_PLUGIN_SYMBOL);
	dlclose(handle);
	return -ENOEXEC;
    }

    d = entry();
    if (d == NULL) {
	_warn("'%s': %s returned nothing", path, DISSECT_PLUGIN_SYMBOL);
	dlclose(handle);
	return -ENOEXEC;
    }

    slot = _add(d, true);
    if (slot < 0) {
	dlclose(handle);
	return -EPROTO;
    }

    /* The handle goes on the entry _add() just made, so that
     * dissect_close_all() unloads exactly what was loaded. Copied rather
     * than pointed at: `spec` is argv memory in the program but need not
     * be in a test. */
    table[slot].handle = handle;
    if (args != NULL) {
	memcpy(table[slot].argbuf, args, strlen(args) + 1);
	table[slot].args = table[slot].argbuf;
    }

    return 0;
}

int
dissect_open_all(void)
{
    int rc = 0;

    /* Compiled-in first, then loaded: a loaded dissector is handed the
     * compiled-in one it shadows, which must be open by then. Registration
     * order within each group. */
    for (int pass = 0; pass < 2; pass++) {
	for (unsigned i = 0; i < count; i++) {
	    const struct entry *e = &table[i];
	    const struct entry *sh;

	    if (_loaded(e) != (pass == 1))
		continue;
	    if (e->d->open == NULL)
		continue;
	    sh = _shadowed(e);
	    if (e->d->open(e->args, (sh != NULL) ? sh->d : NULL) < 0) {
		_warn("'%s' refused to open", e->d->name);
		rc = -1;
	    }
	}
    }

    return rc;
}

void
dissect_close_all(void)
{
    /* The loaded ones first, so that a compiled-in dissector handed to
     * one of them in open() outlives that one's close(). */
    for (int pass = 0; pass < 2; pass++) {
	for (unsigned i = 0; i < count; i++) {
	    if ((_loaded(&table[i]) == (pass == 0)) &&
		(table[i].d->close != NULL))
		table[i].d->close();
	}
    }

    /* Unloaded in a second pass, after every close() has run: a dlclose()
     * in the first pass would unmap one plugin's code while a later
     * entry's close() had not been called yet, and the table holds
     * pointers into both. */
    for (unsigned i = 0; i < count; i++) {
	if (table[i].handle != NULL)
	    dlclose(table[i].handle);
    }

    memset(table, 0, sizeof(table));
    count = 0;
    selected = NULL;
}

int
dissect_filter_select(const char *name)
{
    if ((name == NULL) || (name[0] == '\0'))
	return -EINVAL;

    for (unsigned i = 0; i < count; i++) {
	const struct entry *e = &table[i];

	/* A shadowed dissector is not reachable by name: the name stands
	 * for the loaded one. */
	if ((_shadowing(e) != NULL) || (strcmp(e->d->name, name) != 0))
	    continue;
	if (e->d->accept == NULL)
	    return -ENOTSUP;
	selected = e;
	return 0;
    }

    return -ENOENT;
}

unsigned
dissect_count(void)
{
    return count;
}

const char *
dissect_name(unsigned i)
{
    const struct entry *e = _consulted(i);

    return (e != NULL) ? e->d->name : NULL;
}

const char *
dissect_version(unsigned i)
{
    const struct entry *e = _consulted(i);

    if (e == NULL)
	return NULL;
    return e->d->version ? e->d->version : "";
}

bool
dissect_info(unsigned i, struct dissect_info *out)
{
    const struct entry *e = _consulted(i);
    const struct entry *by;

    if (e == NULL)
	return false;
    by = _shadowing(e);
    *out = (struct dissect_info){
	.name        = e->d->name,
	.version     = e->d->version ? e->d->version : "",
	.loaded      = _loaded(e),
	.accept      = (e->d->accept != NULL),
	.describe    = (e->d->describe != NULL),
	.filter      = (e == selected),
	.shadowed_by = (by != NULL) ? by->d->name : NULL,
    };
    return true;
}

bool
dissect_accept(const struct dissect_frame *frame)
{
    /* A caller contract, not input: forward.c asks only when the filter
     * is on, and main.c turns it on only with a selection made. */
    assert(selected != NULL);
    if (selected == NULL)
	return true;

    if (selected->d->accept(frame))
	return true;

    stats.dropped++;
    return false;
}

size_t
dissect_describe(const struct dissect_frame *frame, char *out, size_t outsz)
{
    if ((out == NULL) || (outsz == 0))
	return 0;

    out[0] = '\0';

    /* First to claim it wins, in the listing order, and the rest are
     * not called. Frames are one protocol at a time and this runs once
     * per frame forwarded, so gathering every dissector's opinion would
     * cost real time to produce a line nobody asked for. A shadowed
     * dissector is not asked: only the dissector shadowing it may. */
    for (unsigned k = 0; k < count; k++) {
	const struct entry *e = _consulted(k);
	size_t n;

	if ((e->d->describe == NULL) || (_shadowing(e) != NULL))
	    continue;

	n = e->d->describe(frame, out, outsz);
	if (n > 0) {
	    stats.described++;
	    return n;
	}
    }

    stats.unrecognised++;
    out[0] = '\0';
    return 0;
}

const struct dissect_stats *
dissect_stats(void)
{
    return &stats;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
