/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_SNIFFER_DISSECT_H
#define DW1000_SNIFFER_DISSECT_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/*
 * The dissector interface: what a frame looks like to code that did not
 * come with this program.
 *
 * Two things can supply a dissector. A tree named by `DISSECTORS=` at
 * build time is compiled and linked straight in (build.sh reads its
 * manifest the way it already reads the driver's and bitters'), and a
 * shared object named by `--dissector=PATH` is loaded at start-up. The
 * interface below is the same either way; only how the registration
 * happens differs.
 *
 * NOTHING IN THIS HEADER MAY MENTION A DRIVER TYPE. That is not tidiness,
 * it is the whole reason the interface looks like this. `struct
 * capture_frame` embeds `uint8_t data[DW1000_FRAME_MAXSIZE]`, which is
 * 127 bytes or 1023 depending on DW1000_WITH_PROPRIETARY_LONG_FRAME, so
 * handing one across a dlopen boundary would mean a plugin built with a
 * different option set reading a struct of a different shape, with no
 * symptom until the numbers came out wrong. The root README refuses to
 * ship the driver as a shared library for exactly this reason. So a
 * dissector sees a flat struct of fixed-width fields, a pointer and a
 * length, and can be compiled in complete ignorance of the driver's
 * options.
 *
 * A dissector may not change anything. The frame is const, and nothing
 * here lets one alter what is forwarded or what is written; the most it
 * can do is say "do not forward this one" through accept(). A capture
 * tool whose plugins can rewrite the capture is not a capture tool.
 */

/**
 * Bumped when anything below changes shape. This is the one version
 * check: `struct dissector.abi` is compared with it for a compiled-in
 * dissector and for a shared object alike, and a mismatch refuses the
 * dissector with both numbers in the message. It lives in the struct
 * rather than in the entry point's name or the frame's size so that a
 * single mechanism covers both routes and one message tells the author
 * what to do: rebuild against this header.
 */
#define DISSECT_ABI		3

/** @name Per-frame flags, the subset of capture.h's that a dissector needs
 * @{ */
#define DISSECT_F_TRUNCATED	(1u << 0)
/** The radio fields below are readings. Clear: they are all 0 and a
 *  dissector must not read them. Mirrors capture.h's CAPTURE_F_METADATA. */
#define DISSECT_F_METADATA	(1u << 1)
#define DISSECT_F_RANGING	(1u << 2)
/** The frame failed its CRC: the bytes are as the chip kept them, FCS
 *  included, and none of them can be trusted. Mirrors capture.h's
 *  CAPTURE_F_BAD_FCS. A flag bit in an existing field, so DISSECT_ABI
 *  stays; a dissector that ignores it takes a bad frame for a good one. */
#define DISSECT_F_BAD_FCS	(1u << 3)
/** @} */

/**
 * The sentinels that remain, each one a value inside a reading (valid
 * only with DISSECT_F_METADATA set). "No metadata" is the flag's
 * business and has no sentinel: a clock_offset or first_path of 0 is a
 * genuine reading, which is why a zero cannot also mean "not read".
 *
 * DISSECT_POWER_NONE: the radio produced no usable power estimate for
 * this frame (one taken off a zero preamble count, say). Same value as
 * capture.h's CAPTURE_POWER_NONE, restated so that a plugin needs no
 * driver header to test for it.
 *
 * DISSECT_DRIFT_NONE: no carrier drift, because there was no clock
 * interval to measure it over. Same value as capture.h's
 * CAPTURE_DRIFT_NONE, restated for the same reason.
 */
#define DISSECT_POWER_NONE	INT32_MIN
#define DISSECT_DRIFT_NONE	INT32_MIN

/**
 * One captured frame, as a dissector sees it.
 *
 * @p data is @p length bytes and no more. @p reported is what the driver
 * said the frame was, which is larger exactly when the capture had to
 * truncate it (@p DISSECT_F_TRUNCATED): a dissector that walks a
 * variable-length payload MUST bound itself by @p length, and should not
 * report a clean parse of a frame carrying that flag. The CRC is
 * included in both, as it is everywhere else in this program.
 *
 * The radio fields are the radio's account of the frame and are valid
 * only when @p flags has DISSECT_F_METADATA; otherwise every one is 0.
 * Signs and units are capture.h's capture_meta.
 */
struct dissect_frame {
    const uint8_t  *data;
    size_t          length;
    size_t          reported;
    uint32_t        seq;
    uint32_t        flags;

    uint64_t        rx_time;
    int32_t         clock_offset;
    uint32_t        clock_interval;
    int32_t         carrier_integrator;
    int32_t         carrier_drift;	/* or DISSECT_DRIFT_NONE */
    int32_t         power_signal;	/* or DISSECT_POWER_NONE */
    int32_t         power_firstpath;	/* or DISSECT_POWER_NONE */
    uint16_t        first_path;
    uint16_t        std_noise;
    uint16_t        max_noise;
};

/**
 * What a dissector is.
 *
 * @p abi must be @p DISSECT_ABI or the dissector is refused with a
 * message naming both numbers. @p name is what `--list-dissectors`
 * prints and must not be NULL. Every function pointer is optional except
 * that a dissector with neither @p accept nor @p describe does nothing
 * and is refused, since silently registering a dissector that cannot act
 * is worse than saying so.
 *
 * All of these run on the forwarding loop's thread, never in the receive
 * callback, and never concurrently with each other.
 *
 * A name identifies a dissector: two compiled-in ones, or two loaded
 * ones, with one name are refused. A loaded dissector whose name equals
 * a compiled-in one's SHADOWS it: the registry consults the compiled-in
 * one for nothing (not accept(), not describe(), not `--dissect-filter`
 * name resolution), and the loaded one is the dissector that name
 * stands for. The shadowed one is still opened and closed by the
 * registry, and the loaded one receives it in open() so that it can
 * defer to it.
 */
struct dissector {
    uint32_t    abi;
    const char *name;
    const char *version;

    /**
     * Called once before the receiver is armed. @p args is whatever
     * followed a colon in `--dissector=PATH:args`, or NULL.
     *
     * @p shadowed is the compiled-in dissector this one shadows (a loaded
     * dissector of the same name), already opened, or NULL when there is
     * none. It stays valid until this dissector's close() has returned:
     * the registry opens it first and closes it last. This dissector may
     * call shadowed->accept and shadowed->describe (each may be NULL)
     * from its own hooks, on the forwarding thread, to defer to it. The
     * executable exports no symbols, so a pointer handed over here is
     * the only way a plugin reaches it.
     *
     * @return 0 to accept, negative to refuse registration
     */
    int  (*open)(const char *args, const struct dissector *shadowed);

    /**
     * Should this frame be forwarded? Only consulted when this dissector
     * was named by `--dissect-filter=NAME`, and then it alone decides;
     * without that option every frame is forwarded and this is never
     * called.
     */
    bool (*accept)(const struct dissect_frame *frame);

    /**
     * One line of human-readable text about the frame, for `-v` and for
     * the pcapng packet comment. Write at most @p outsz bytes including
     * the terminator.
     * @return the length written, or 0 to say "this is not my frame"
     */
    size_t (*describe)(const struct dissect_frame *frame,
		       char *out, size_t outsz);

    /** Called once on the way out, after the loop has stopped. */
    void (*close)(void);
};

/**
 * The symbol a `--dissector=PATH` shared object must export.
 *
 * The name carries no version: the interface version is the returned
 * struct's @p abi, checked against DISSECT_ABI (see there).
 */
#define DISSECT_PLUGIN_SYMBOL	"uwb_dissector"
typedef const struct dissector *(*dissect_plugin_fn)(void);

/**
 * Put this on the entry point's definition.
 *
 * A plugin wants to be built with -fvisibility=hidden, so that the one
 * symbol it exports is the entry point and two plugins cannot collide
 * over a helper they happen to have named alike. That switch hides the
 * entry point too unless it is marked, and a plugin whose entry point is
 * hidden loads without error and is then refused for "exporting no
 * uwb_dissector", which is a confusing way to find out. So the macro
 * lives here rather than in each plugin's author's memory.
 */
#if defined(__GNUC__) || defined(__clang__)
#define DISSECT_EXPORT	__attribute__((visibility("default")))
#else
#define DISSECT_EXPORT
#endif

/**
 * What the dissectors did, for the reception account.
 */
struct dissect_stats {
    uint64_t      described;	/**< frames some dissector recognised   */
    uint64_t      unrecognised;	/**< frames no dissector claimed        */
    uint64_t      dropped;	/**< frames the selected accept() refused */
};


/**
 * Register a compiled-in dissector. The compile-time route's entry
 * point: a tree named by `DISSECTORS=` exports one function that calls
 * this once per dissector it provides.
 *
 * @p d is kept by reference and must outlive the program.
 *
 * @return 0 registered, negative refused (bad ABI, no hooks, table full,
 *         or the name is already registered by another compiled-in one)
 */
int dissect_register(const struct dissector *d);

/** The longest PATH:args args dissect_load() keeps, in bytes. */
#define DISSECT_ARGS_MAX	127u

/**
 * Load a dissector from a shared object. It shadows the compiled-in
 * dissector of the same name, if there is one (see struct dissector).
 *
 * @param[in] spec	PATH, or PATH:args
 * @return 0 loaded, negative on failure (the reason is reported; a name
 *         another loaded dissector already holds is a failure, and so
 *         are args longer than DISSECT_ARGS_MAX, as -E2BIG)
 */
int dissect_load(const char *spec);

/**
 * Run every registered dissector's open(). MUST be called once, after
 * all registration and before the receiver is armed. The compiled-in
 * ones open first, so that a shadowed one is open before the loaded
 * dissector that receives it.
 *
 * @return 0 if all opened, negative if any refused
 */
int dissect_open_all(void);

/** Run every registered dissector's close() (the loaded ones first, so a
 *  shadowed one outlives the dissector holding it), unload what was
 *  dlopen'd, and clear the filter selection. */
void dissect_close_all(void);

/**
 * Name the one dissector that decides under `--dissect-filter`. Call it
 * after all registration and loading. A shadowed compiled-in dissector
 * cannot be named: its name stands for the loaded one.
 *
 * @return 0 selected, -ENOENT no dissector has that name, -ENOTSUP it
 *         has no accept() hook and cannot filter
 */
int dissect_filter_select(const char *name);

/**
 * How many dissectors are registered (shadowed ones included), and the
 * name and version of one. @p i indexes the listing order: those loaded
 * with `--dissector` first, then the compiled-in ones, shadowed ones
 * last, each group in registration order. open() runs on the compiled-in
 * ones first and close() on the loaded ones first, each in registration
 * order.
 */
unsigned dissect_count(void);
const char *dissect_name(unsigned i);
const char *dissect_version(unsigned i);

/** What `--list-dissectors` prints about one dissector. */
struct dissect_info {
    const char *name;
    const char *version;	/**< never NULL */
    bool        loaded;		/**< from --dissector, else compiled in */
    bool        accept;		/**< has an accept() hook               */
    bool        describe;	/**< has a describe() hook              */
    bool        filter;		/**< the one --dissect-filter selected  */
    const char *shadowed_by;	/**< name of the loaded dissector that
				 *   shadows it, else NULL              */
};

/** Fill @p out for entry @p i of the listing order.
 *  @return false when @p i is out of range */
bool dissect_info(unsigned i, struct dissect_info *out);

/**
 * Should this frame be forwarded? Asks the dissector
 * dissect_filter_select() chose, and no other; a frame it refuses is
 * counted in dropped. Only called with a selection made, which is when
 * forward.c's `opts->filter` is true.
 */
bool dissect_accept(const struct dissect_frame *frame);

/**
 * First dissector that claims the frame writes its line into @p out, in
 * the listing order, shadowed ones left out.
 *
 * @return the length written, or 0 if nothing claimed it
 */
size_t dissect_describe(const struct dissect_frame *frame,
			char *out, size_t outsz);

/** The counters, for reporting. Never NULL. */
const struct dissect_stats *dissect_stats(void);

#endif

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
