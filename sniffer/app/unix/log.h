/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef DW1000_SNIFFER_LOG_H
#define DW1000_SNIFFER_LOG_H

#include <stdbool.h>

/*
 * stderr through a logger thread, so that no thread that calls log_line()
 * ever waits on stderr.
 *
 *   reader  ──┐                                      ┌─ stderr
 *   forwarder ┼─ log_line() ─▶ [ LOG_RING_LINES ] ─▶ logger
 *   logger  ──┘   (never waits: full = dropped)       (write(2), blocks)
 *
 * Between log_start() and log_stop() a line is copied into the ring and
 * the logger writes it; a full ring drops the line and counts it, and
 * the logger writes "N log line(s) dropped" where the lost lines would
 * have been. Before log_start() and after log_stop(), log_line() writes
 * stderr directly.
 */

/* Lines the ring holds: one second of the reader's loss warnings, a
 * --stats account and the abandon account, with room to spare. */
#define LOG_RING_LINES	64

/* Bytes of one line, its newline and terminator included. A longer line
 * is cut and ends in LOG_TRUNC_MARK. */
#define LOG_LINE_MAX	256

#define LOG_TRUNC_MARK	"[...]"

/**
 * Start the logger thread, at SCHED_OTHER (a failure to lower its
 * priority is logged and survived). Called with the signals the reader
 * handles blocked, like the forwarder, so that they reach the reader.
 *
 * @return 0, or a negative errno value (-EBUSY when a logger is
 *         already running or a log_stop() gave up on one)
 */
int log_start(void);

/**
 * Format one line (no trailing newline: one is added) and queue it, or
 * write it to stderr directly when no logger runs. Never waits for room
 * in the ring. Thread-safe; preserves errno.
 */
void log_line(const char *fmt, ...)
    __attribute__((format(printf, 1, 2)));

/**
 * Ask the logger to write what is queued, and join it.
 *
 * @param timeout_ms how long to wait for the logger to finish
 *
 * @return true when the logger finished and was joined; false when it
 *         did not within @p timeout_ms (it is left blocked, detached)
 */
bool log_stop(unsigned timeout_ms);

/**
 * Lines dropped since the process started, because the ring was full.
 */
unsigned long log_dropped(void);

#endif
