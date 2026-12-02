/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The medium the emulation tests share, in two forms.
 *
 *  fx       a node on the air: the fixture is its medium, in process.
 *           A send completes and a receiver hears inline, inside the
 *           driver call that asked. The node runs live
 *           (fx_create_live(), dw1000_emulation_create_air()), a delay
 *           going through the fixture's courier thread, or in a sim
 *           (fx_create_sim(), dw1000_emulation_sim_node()), a delay
 *           being a dw1000_emulation_sim_at() call and the line callback
 *           running inside fx_quiet() and the sim's run_until. The live
 *           form serves the two lead steps that need chip time inside
 *           one driver call (tx_lead_measure, tx_late_no_retry in the
 *           profiling builds).
 *  fx_wire  a medium server on a socket, for what only the wire has:
 *           malformed datagrams, the connection's own life. Its nodes
 *           are dw1000_emulation_create() on rsvc_open(fx_wire_path()).
 *
 * The default policy of both:
 *
 *   TX         the frame is kept, then completed with TX_STAMP
 *              ROUNDUP(now) + TX_ANTD, the stamp the model asserts on
 *   RX_CONFIG  the frame kept is handed back, stamped now
 *
 * A burst (fx_policy.burst) is served on the air only.
 *
 * Every stamp is fx_now(), the model's clock: dw1000_emulation_clock()
 * live, the sim's own on the sim.
 * No lock of the fixture is held while it calls into a node.
 */

#ifndef DW1000_TESTS_EMULATION_FIXTURE_H
#define DW1000_TESTS_EMULATION_FIXTURE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dw1000/dw1000.h"
#include "dw1000/emulation.h"
#include "dw1000/emulation_sim.h"

struct fx;
struct fx_wire;

/* What the air does, set by a step between fx_lock() and fx_unlock(). */
struct fx_policy {
    bool     deliver;           /* RX_CONFIG hands the frame kept back */
    bool     silent;            /* RX_CONFIG hands nothing back */
    bool     answer_tx;         /* a send is answered with its own frame
                                 * right after its completion */
    bool     hold_tx_done;      /* the next send's completion is held
                                 * until the send after it, and sent
                                 * just ahead of that one's own */
    bool     hold_for_step;     /* the next send's completion is held
                                 * until fx_release_held(); the fixture
                                 * clears either hold as it takes one,
                                 * inside the send */
    unsigned corrupt_nth;       /* the nth delivery damages the last byte
                                 * of the frame kept, for good; 0: none */
    uint64_t tx_done_delay;     /* ticks from the send to its completion */
    uint64_t rx_frame_delay;    /* ticks from RX_CONFIG to the frame */
    unsigned burst;             /* the next RX_CONFIG first hands this
                                 * many fx_burst_frame()s back, numbered
                                 * on from fx_counts.sent; then 0 */
    int      corrupt;           /* the index in that burst whose last
                                 * byte is damaged, -1 for none; then -1 */
};

/* What the wire does, set between fx_wire_lock() and fx_wire_unlock(). */
struct fx_wire_policy {
    bool     deliver;           /* RX_CONFIG loops the last TX frame back */
    bool     swallow;           /* RX_CONFIG is left unanswered */
    bool     malformed;         /* RX_CONFIG is answered with datagrams no
                                 * medium may send, and no frame */
    bool     shutdown;          /* RSVC_CLOSE ends the server */
    unsigned reply_late_ms;     /* RX_CONFIG is answered this late */
    unsigned rx_frame_delay_ms; /* the frame follows the answer this late;
                                 * the server, single-threaded, answers
                                 * nothing else meanwhile */
};

/* What the medium saw, a copy taken under its lock. */
struct fx_counts {
    unsigned tx;                /* sends */
    unsigned rx_config;         /* receiver enables */
    unsigned delivered;         /* frames handed back on RX_CONFIG */
    unsigned held_sent;         /* held completions released */
    unsigned sent;              /* burst frames asked for, counted at
                                 * the RX_CONFIG: the next one's number */
    unsigned landed;            /* burst frames handed to the node */
    uint64_t tx_seen_at;        /* fx_now() at the last send */
    uint64_t tx_done_time;      /* TX_STAMP of the last completion, or
                                 * of the send held, taken at the send */
    uint64_t rx_time;           /* RX_STAMP of the last frame, burst
                                 * frames included */
    uint64_t last_rx_stamp;     /* the same */
    uint8_t  frame[DW1000_FRAME_MAXSIZE]; /* the frame kept, FCS included */
    size_t   framelen;
    bool     ranging;
};

/**
 * A node on the air, with the default policy (deliver set, corrupt -1)
 * and its courier thread. Fatal on failure. For the two lead steps that
 * need chip time inside one driver call (tx_lead_measure,
 * tx_late_no_retry in the profiling builds).
 *
 * @param line_cb	the node's line callback (dw1000_emulation_create())
 * @param args		opaque argument for @p line_cb
 */
struct fx *fx_create_live(void (*line_cb)(int line, void *args), void *args);

/**
 * A node on the air in a sim of its own whose clock starts at @p start
 * (dw1000_emulation_sim_create()), with the default policy. Every call
 * on it is made on the creating thread. Fatal on failure.
 *
 * @param line_cb	the node's line callback, called inside the sim's
 *			run_until (fx_quiet())
 * @param args		opaque argument for @p line_cb
 */
struct fx *fx_create_sim(uint64_t start,
                         void (*line_cb)(int line, void *args), void *args);

/** Stop and free the node, then the courier or the sim; pending
 *  deliveries go. */
void fx_destroy(struct fx *f);

/** The node, for the driver's lines and SPI. */
struct dw1000_emulation *fx_emulation(struct fx *f);

/** The sim the node runs in; NULL on live. */
struct dw1000_emulation_sim *fx_sim(struct fx *f);

/**
 * On the sim, everything due now: the deliveries, the deadlines and the
 * line callbacks they raise, until none is left at this instant
 * (dw1000_emulation_sim_run_until() at now). Fatal on live.
 */
void fx_quiet(struct fx *f);

/** The policy, locked; fx_unlock() releases it. Never held across a
 *  driver call: the air takes the lock from inside one. */
struct fx_policy *fx_lock(struct fx *f);
void fx_unlock(struct fx *f);

/** What the air saw. */
struct fx_counts fx_counts(struct fx *f);

/* A burst frame's length, FCS included. */
#define FX_BURST_FRAME_LEN      22

/**
 * Burst frame number @p id, as the air sends it undamaged: its first
 * byte is @p id's low byte, the next 19 are 0xA5, the last two a good
 * FCS.
 *
 * @param frame		FX_BURST_FRAME_LEN bytes, written
 * @return FX_BURST_FRAME_LEN
 */
size_t fx_burst_frame(uint8_t *frame, unsigned id);

/** The model's clock, the one every stamp is taken on. */
uint64_t fx_now(struct fx *f);

/**
 * Run @p fn(f, @p arg) @p ticks from now, with no lock held: live on the
 * courier thread, on the sim as a dw1000_emulation_sim_at() call; inline
 * when @p ticks is 0. Calls due at the same time run in the order they
 * were made.
 */
void fx_after(struct fx *f, uint64_t ticks,
              void (*fn)(struct fx *f, void *arg), void *arg);

/** A frame arrives @p after ticks from now, stamped fx_now() then. The
 *  frame is copied. */
void fx_deliver(struct fx *f, uint64_t after,
                const uint8_t *frame, size_t len, bool ranging);

/** The send @p seq completes @p after ticks from now, its TX_STAMP
 *  ROUNDUP(fx_now()) + @p antd then. */
void fx_complete(struct fx *f, uint64_t after, uint32_t seq, uint16_t antd);

/**
 * The completion held (hold_tx_done, hold_for_step), now, with the stamp
 * taken at its send, then its send's own frame if answer_tx was set at
 * that send. A hold not taken yet is cancelled. Whether one was held.
 */
bool fx_release_held(struct fx *f);

/**
 * A medium server on a socket in a fresh directory named for @p name
 * (make_socket_dir()), answering OPEN, SEED_GET, CLOSE, and UWB_IO by
 * its policy (deliver set). NULL on failure.
 */
struct fx_wire *fx_wire_start(const char *name);

/** The socket path, for rsvc_open(). */
const char *fx_wire_path(const struct fx_wire *w);

struct fx_wire_policy *fx_wire_lock(struct fx_wire *w);
void fx_wire_unlock(struct fx_wire *w);

/** What the wire saw. */
struct fx_counts fx_wire_counts(struct fx_wire *w);

/** @p frame (FCS included) is the answer to the next RX_CONFIG, ahead of
 *  the policy's; copied. */
void fx_wire_queue_rx(struct fx_wire *w, const uint8_t *frame, size_t len);

/** An RX interrupt with @p frame to the node that opened last, now, or
 *  dropped when its socket is full. */
void fx_wire_send_rx(struct fx_wire *w, const uint8_t *frame, size_t len);

/** The server goes away as an exiting process's does: its socket shut
 *  down and closed, its path removed. A node still connected then fails
 *  its sends. fx_wire_stop() still frees @p w. */
void fx_wire_vanish(struct fx_wire *w);

/** Stop the server, close its socket, remove its directory (a warning
 *  when it cannot), free @p w. */
void fx_wire_stop(struct fx_wire *w);

#endif
