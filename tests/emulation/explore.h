/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The explorer's engine (explore_engine.c): a bounded depth-first walk
 * over every sequence of symbols, each prefix kept as a process and
 * each branch run in a fork(2) of it, so that no state need be rebuilt
 * or copied. The alphabet, the checks and the state digest are the
 * caller's (explore.c), handed over in a struct xp_alphabet.
 *
 * A symbol is one of:
 *
 *   host h                a host call, nothing landed in it
 *   host h, input m @ k   the call, input m landed in its kth gap where
 *                         m applies (an SPI access ends, the model's
 *                         lock released: the gap and read hooks)
 *   input m               input m between two calls, at rest
 *
 * After each symbol: settle, then check; at the bound, the final check.
 * A state digest already met at a depth no deeper is not walked again.
 */

#ifndef DW1000_TESTS_EMULATION_EXPLORE_H
#define DW1000_TESTS_EMULATION_EXPLORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define XP_NONE			0xff	/* no host call, or no input */
#define XP_DEPTH_MAX		16
#define XP_INPUT_MAX		16

struct xp_sym {
    uint8_t  host;
    uint8_t  input;
    uint16_t gap;			/* the kth gap, 1 on; 0: none */
};

struct xp_alphabet {
    unsigned	  n_host;
    unsigned	  n_input;
    const char	*(*host_name)(unsigned h);
    const char	*(*input_name)(unsigned m);
    /* Whether the symbol may be taken now: a host call between calls,
     * an input at rest or in a gap. */
    bool	 (*host_offered)(unsigned h);
    bool	 (*input_offered)(unsigned m, bool in_gap);
    /* The symbol itself. host_run's SPI accesses call xp_gap(). */
    void	 (*host_run)(unsigned h);
    void	 (*input_run)(unsigned m, bool in_gap);
    /* After every symbol, before the checks: run what is due now. */
    void	 (*settle)(void);
    /* NULL, or what was broken: after every symbol, and at the bound
     * (after its own drain). */
    const char	*(*check)(void);
    const char	*(*final)(void);
    /* A digest of everything the future depends on. */
    uint64_t	 (*digest)(void);
    /* NULL, or the known bug whose signature fired: the branch is
     * counted as expected, not checked or walked further. */
    const char	*(*known)(void);
};

/* How a run is bounded. */
struct xp_bound {
    unsigned	depth;			/* symbols per sequence */
    unsigned	max_failures;		/* stop after this many */
    /* Landings kept: a landing symbol below the first symbol is kept
     * when a hash of the path, the symbol and the seed, modulo `den`,
     * is under `num`; den 0 or 1 keeps them all. */
    uint64_t	seed;
    unsigned	num, den;
};

struct xp_result {
    unsigned long states;		/* symbols run and checked */
    unsigned long pruned;		/* states met before */
    unsigned long sampled_out;		/* landings the sample left out */
    unsigned long known;		/* branches a known bug ended */
    unsigned long failures;
    unsigned long crashes;		/* a branch ending on a signal */
    unsigned	  depth;		/* of the shortest failure, or the bound */
};

/** Called by the caller's gap and read hooks inside a host call. */
void xp_gap(void);

/** Whether a host call is running (its gaps count). */
bool xp_in_call(void);

/**
 * Walk every sequence of 1 to @p b->depth symbols, depth by depth, so
 * that the first failures found are the shortest. Prints one line per
 * failure with its sequence (xp_format()).
 * @return 0 if nothing failed
 */
int xp_explore(const struct xp_alphabet *a, const char *label,
	       const struct xp_bound *b, struct xp_result *r);

/**
 * Run one sequence in this process, as printed by a failure, saying
 * after each symbol what the checks found.
 * @return 0 if nothing failed, -1 if @p seq does not parse or a
 *         landing found no such gap
 */
int xp_replay(const struct xp_alphabet *a, const char *seq);

/** A sequence as text, a replay string: `name`, `name@input#k`,
 *  `~input`, comma separated. */
void xp_format(const struct xp_alphabet *a, const struct xp_sym *path,
	       unsigned n, char *buf, size_t len);

#endif
