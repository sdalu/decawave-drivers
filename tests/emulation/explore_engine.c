/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The explorer's engine: see explore.h for what it walks.
 *
 * Every prefix is a process. To take one more symbol the process forks;
 * the child runs the symbol, settles, checks, and goes on from there, so
 * a branch costs one fork and one symbol, whatever its depth. A child
 * that fails prints its sequence and exits 1; one killed by a signal (a
 * model's EMU_FATAL aborts) is a crash, printed by its parent.
 *
 *   expand(prefix):
 *     for each host call h offered:
 *       child h            runs h, counts each input's gaps (shared)
 *       for each input m, k in 1..count[m]:
 *         child h@m#k      runs h, m landed in its kth gap
 *     for each input m offered at rest:
 *       child ~m
 *
 * The gaps of h@m#k are those of h up to the landing: the plain run and
 * the landing run are the same process image doing the same thing until
 * then, so the count the plain child found is exact.
 *
 * Depth by depth (iterative deepening): the first depth that fails
 * gives the shortest failing sequences. The digests met so far live in
 * a table shared by every process of one depth's walk, each with the
 * shallowest depth it was met at; a state met again no shallower is not
 * walked again. The walk is sequential (a parent waits for each child),
 * so it is the same on every run.
 */

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

#include "explore.h"

/* The table of states met is shared, and fork(2) pays for every page
 * of it: small for the gate's slice, larger past it. */
#define XP_TABLE_BITS_SMALL	17
#define XP_TABLE_BITS_LARGE	22

struct xp_slot {
    uint64_t key;			/* 0: empty */
    uint8_t  depth;
};

struct xp_shared {
    unsigned	   counts[XP_DEPTH_MAX][XP_INPUT_MAX];
    unsigned long  states, pruned, sampled_out, failures, crashes, known;
    uint64_t       known_said[16];	/* known bugs printed, by name */
    unsigned long  used;
};

static struct xp_slot *table;
static uint32_t        table_size;

static const struct xp_alphabet *A;
static const struct xp_bound    *B;
static struct xp_shared         *sh;
static const char               *label;

/* The host call under way, and what lands in it. */
static bool	in_call;
static bool	in_landing;
static bool	counting;
static unsigned	counts[XP_INPUT_MAX];
static uint8_t	land_m = XP_NONE;
static unsigned	land_k, land_seen;
static bool	landed;
static bool	replaying;


/*-- Gaps --------------------------------------------------------------*/

bool
xp_in_call(void)
{
    return in_call;
}

void
xp_gap(void)
{
    if (!in_call || in_landing)
	return;
    if (counting)
	for (unsigned m = 0; m < A->n_input; m++)
	    if (A->input_offered(m, true))
		counts[m]++;
    if ((land_m != XP_NONE) && !landed && A->input_offered(land_m, true) &&
	(++land_seen == land_k)) {
	in_landing = true;
	A->input_run(land_m, true);
	in_landing = false;
	landed     = true;
	if (replaying)
	    printf("  landed %s in gap %u\n", A->input_name(land_m), land_k);
    }
}

/* One symbol, then what is due now. Whether a landing asked for found
 * its gap. */
static bool
apply(const struct xp_sym *s, bool count)
{
    if (s->host != XP_NONE) {
	memset(counts, 0, sizeof(counts));
	counting  = count;
	land_m    = s->input;
	land_k    = s->gap;
	land_seen = 0;
	landed    = false;
	in_call   = true;
	A->host_run(s->host);
	in_call   = false;
	counting  = false;
	if ((s->input != XP_NONE) && !landed)
	    return false;
	land_m = XP_NONE;
    } else {
	A->input_run(s->input, false);
    }
    A->settle();
    return true;
}


/*-- Text --------------------------------------------------------------*/

void
xp_format(const struct xp_alphabet *a, const struct xp_sym *path,
	  unsigned n, char *buf, size_t len)
{
    size_t at = 0;

    buf[0] = '\0';
    for (unsigned i = 0; (i < n) && (at < len); i++) {
	const struct xp_sym *s = &path[i];
	int w;

	if (s->host == XP_NONE)
	    w = snprintf(buf + at, len - at, "%s~%s", i ? "," : "",
			 a->input_name(s->input));
	else if (s->input == XP_NONE)
	    w = snprintf(buf + at, len - at, "%s%s", i ? "," : "",
			 a->host_name(s->host));
	else
	    w = snprintf(buf + at, len - at, "%s%s@%s#%u", i ? "," : "",
			 a->host_name(s->host), a->input_name(s->input),
			 s->gap);
	if (w < 0)
	    break;
	at += (size_t)w;
    }
}

static int
lookup(const char *name, size_t len, unsigned n, const char *(*fn)(unsigned))
{
    for (unsigned i = 0; i < n; i++)
	if ((strlen(fn(i)) == len) && (strncmp(fn(i), name, len) == 0))
	    return (int)i;
    return -1;
}

static int
parse(const struct xp_alphabet *a, const char *seq, struct xp_sym *path,
      unsigned *n)
{
    const char *p = seq;

    *n = 0;
    while (*p != '\0') {
	const char   *end = strchr(p, ',');
	size_t        len = (end != NULL) ? (size_t)(end - p) : strlen(p);
	struct xp_sym s   = { XP_NONE, XP_NONE, 0 };
	const char   *at  = memchr(p, '@', len);
	int           i;

	if (*n >= XP_DEPTH_MAX)
	    return -1;
	if (*p == '~') {
	    if ((i = lookup(p + 1, len - 1, a->n_input, a->input_name)) < 0)
		return -1;
	    s.input = (uint8_t)i;
	} else if (at == NULL) {
	    if ((i = lookup(p, len, a->n_host, a->host_name)) < 0)
		return -1;
	    s.host = (uint8_t)i;
	} else {
	    const char *hash = memchr(at, '#', len - (size_t)(at - p));
	    if ((hash == NULL) ||
		((i = lookup(p, (size_t)(at - p), a->n_host,
			     a->host_name)) < 0))
		return -1;
	    s.host = (uint8_t)i;
	    if ((i = lookup(at + 1, (size_t)(hash - at - 1), a->n_input,
			    a->input_name)) < 0)
		return -1;
	    s.input = (uint8_t)i;
	    s.gap   = (uint16_t)strtoul(hash + 1, NULL, 10);
	    if (s.gap == 0)
		return -1;
	}
	path[(*n)++] = s;
	p += len;
	if (*p == ',')
	    p++;
    }
    return 0;
}


/*-- The table of states met -------------------------------------------*/

/* Whether @p key was met at a depth no deeper than @p depth; records it
 * at @p depth otherwise. A full table records nothing more. */
static bool
met(uint64_t key, unsigned depth)
{
    if (key == 0)
	key = 1;
    for (uint32_t i = (uint32_t)key & (table_size - 1), probes = 0;
	 probes < 64; i = (i + 1) & (table_size - 1), probes++) {
	struct xp_slot *s = &table[i];
	if (s->key == key) {
	    if (s->depth <= depth)
		return true;
	    s->depth = (uint8_t)depth;
	    return false;
	}
	if (s->key == 0) {
	    if (sh->used * 4 < (unsigned long)table_size * 3) {
		s->key   = key;
		s->depth = (uint8_t)depth;
		sh->used++;
	    }
	    return false;
	}
    }
    return false;
}

static uint64_t
mix(uint64_t h, uint64_t v)
{
    h ^= v;
    h *= 0x100000001b3ull;
    h ^= h >> 29;
    return h;
}

/* Whether a landing symbol is in the sample. */
static bool
kept(const struct xp_sym *path, unsigned n, const struct xp_sym *s)
{
    uint64_t h = 0xcbf29ce484222325ull ^ B->seed;

    if ((B->den <= 1) || (s->host == XP_NONE) || (s->input == XP_NONE))
	return true;
    for (unsigned i = 0; i < n; i++)
	h = mix(h, ((uint64_t)path[i].host << 24) |
		   ((uint64_t)path[i].input << 16) | path[i].gap);
    h = mix(h, ((uint64_t)s->host << 24) | ((uint64_t)s->input << 16) |
	       s->gap);
    h = mix(h, h >> 17);
    return (h % B->den) < B->num;
}


/*-- The walk ----------------------------------------------------------*/

static int expand(struct xp_sym *path, unsigned n);

static void
report(const struct xp_sym *path, unsigned n, const char *kind,
       const char *why)
{
    char seq[1024];

    xp_format(A, path, n, seq, sizeof(seq));
    printf("%s: explore %s: %s, after %s\n", kind, label, why, seq);
    fflush(stdout);
}

/* A known bug's first branch in this walk, printed once. */
static void
said(const struct xp_sym *path, unsigned n, const char *what)
{
    uint64_t h = 0xcbf29ce484222325ull;

    for (const char *p = what; *p != '\0'; p++)
	h = mix(h, (uint8_t)*p);
    for (unsigned i = 0; i < 16; i++) {
	if (sh->known_said[i] == h)
	    return;
	if (sh->known_said[i] == 0) {
	    sh->known_said[i] = h;
	    report(path, n, "known", what);
	    return;
	}
    }
}

/* The child's whole life: the last symbol of @p path, its checks, and
 * the walk below it. */
static void
child(struct xp_sym *path, unsigned n)
{
    const struct xp_sym *s     = &path[n - 1];
    const bool           plain = (s->host != XP_NONE) &&
				 (s->input == XP_NONE);
    const char          *why;

    alarm(10);                       /* a driver spinning: SIGALRM, a crash */
    if (!apply(s, plain))
	_exit(3);                    /* the count promised a gap */
    alarm(0);
    if (plain)
	memcpy(sh->counts[n - 1], counts, sizeof(counts));
    sh->states++;

    why = A->check();
    if ((A->known != NULL) && (A->known() != NULL)) {
	said(path, n, A->known());
	sh->known++;
	_exit(0);
    }
    if (why != NULL) {
	sh->failures++;
	report(path, n, "FAIL", why);
	_exit(1);
    }
    if (n == B->depth) {
	why = A->final();
	if ((A->known != NULL) && (A->known() != NULL)) {
	    said(path, n, A->known());
	    sh->known++;
	    _exit(0);
	}
	if (why != NULL) {
	    sh->failures++;
	    report(path, n, "FAIL", why);
	    _exit(1);
	}
	_exit(0);
    }
    if (met(A->digest(), n)) {
	sh->pruned++;
	_exit(0);
    }
    _exit(expand(path, n));
}

static int
branch(struct xp_sym *path, unsigned n, struct xp_sym s)
{
    int   status;
    pid_t pid;

    path[n] = s;
    fflush(NULL);
    if ((pid = fork()) < 0) {
	perror("explore: fork");
	exit(2);
    }
    if (pid == 0)
	child(path, n + 1);
    while (waitpid(pid, &status, 0) < 0)
	if (errno != EINTR) {
	    perror("explore: waitpid");
	    exit(2);
	}
    if (WIFSIGNALED(status)) {
	char why[64];

	sh->crashes++;
	snprintf(why, sizeof(why), "signal %d (replay it to see the model's"
		 " message)", WTERMSIG(status));
	report(path, n + 1, "CRASH", why);
	return 1;
    }
    if (WEXITSTATUS(status) == 3) {
	report(path, n + 1, "CRASH", "the landing found no such gap");
	sh->crashes++;
	return 1;
    }
    return WEXITSTATUS(status) != 0;
}

static bool
enough(void)
{
    return (B->max_failures != 0) &&
	   (sh->failures + sh->crashes >= B->max_failures);
}

static int
expand(struct xp_sym *path, unsigned n)
{
    int rc = 0;

    for (unsigned h = 0; (h < A->n_host) && !enough(); h++) {
	unsigned c[XP_INPUT_MAX];

	if (!A->host_offered(h))
	    continue;
	memset(sh->counts[n], 0, sizeof(sh->counts[n]));
	rc |= branch(path, n, (struct xp_sym){ (uint8_t)h, XP_NONE, 0 });
	memcpy(c, sh->counts[n], sizeof(c));
	for (unsigned m = 0; m < A->n_input; m++)
	    for (unsigned k = 1; (k <= c[m]) && !enough(); k++) {
		struct xp_sym s = { (uint8_t)h, (uint8_t)m, (uint16_t)k };
		if (!kept(path, n, &s)) {
		    sh->sampled_out++;
		    continue;
		}
		rc |= branch(path, n, s);
	    }
    }
    for (unsigned m = 0; (m < A->n_input) && !enough(); m++)
	if (A->input_offered(m, false))
	    rc |= branch(path, n, (struct xp_sym){ XP_NONE, (uint8_t)m, 0 });
    return rc;
}

int
xp_explore(const struct xp_alphabet *a, const char *name,
	   const struct xp_bound *b, struct xp_result *r)
{
    struct xp_sym path[XP_DEPTH_MAX];
    struct xp_bound bound = *b;
    int rc = 0;

    if ((b->depth == 0) || (b->depth > XP_DEPTH_MAX) ||
	(a->n_input > XP_INPUT_MAX)) {
	fprintf(stderr, "explore: depth %u or %u inputs out of range\n",
		b->depth, a->n_input);
	return -1;
    }
    if (sh == NULL) {
	table_size = 1u << ((b->depth <= 4) ? XP_TABLE_BITS_SMALL
					    : XP_TABLE_BITS_LARGE);
	sh    = mmap(NULL, sizeof(*sh), PROT_READ | PROT_WRITE,
		     MAP_SHARED | MAP_ANON, -1, 0);
	table = mmap(NULL, table_size * sizeof(*table),
		     PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANON, -1, 0);
	if ((sh == MAP_FAILED) || (table == MAP_FAILED)) {
	    perror("explore: mmap");
	    exit(2);
	}
    }
    A     = a;
    B     = &bound;
    label = name;
    memset(r, 0, sizeof(*r));

    for (unsigned d = 1; d <= b->depth; d++) {
	memset(sh, 0, sizeof(*sh));
	memset(table, 0, table_size * sizeof(*table));
	bound.depth = d;
	rc = expand(path, 0);
	r->states      += sh->states;
	r->pruned      += sh->pruned;
	r->sampled_out += sh->sampled_out;
	r->failures    += sh->failures;
	r->crashes     += sh->crashes;
	r->known       += sh->known;
	r->depth        = d;
	if (rc != 0)
	    break;
    }
    return rc;
}

int
xp_replay(const struct xp_alphabet *a, const char *seq)
{
    struct xp_sym path[XP_DEPTH_MAX];
    unsigned      n;
    int           rc = 0;

    A         = a;
    replaying = true;
    if (parse(a, seq, path, &n) != 0) {
	fprintf(stderr, "explore: cannot parse the sequence \"%s\"\n", seq);
	replaying = false;
	return -1;
    }
    for (unsigned i = 0; i < n; i++) {
	char        one[128];
	const char *why;

	xp_format(a, &path[i], 1, one, sizeof(one));
	printf("step %u: %s\n", i + 1, one);
	if (!apply(&path[i], false)) {
	    printf("  no such gap\n");
	    replaying = false;
	    return -1;
	}
	if ((why = a->check()) != NULL) {
	    printf("  FAIL: %s\n", why);
	    rc = 1;
	}
	if ((a->known != NULL) && (a->known() != NULL))
	    printf("  known: %s\n", a->known());
    }
    {
	const char *why = a->final();
	if ((a->known != NULL) && (a->known() != NULL))
	    printf("  known: %s\n", a->known());
	if (why != NULL) {
	    printf("at the end: FAIL: %s\n", why);
	    rc = 1;
	} else {
	    printf("at the end: ok\n");
	}
    }
    replaying = false;
    return rc;
}
