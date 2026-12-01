/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The logger: the one thread that writes stderr while the reader and the
 * forwarder run.
 *
 * The reader runs the chip at real-time priority and must never wait on
 * stderr: a pipe nobody reads or a terminal under Ctrl-S would stop it
 * draining the chip. So log_line() only copies a line into a ring slot,
 * under log_lock, and returns; a full ring drops the line and counts it.
 * The logger writes each slot with write(2), outside the lock, and frees
 * the slot only once it is written: the ring's capacity is exactly
 * LOG_RING_LINES whatever the logger is doing.
 *
 * Where lines were dropped, the logger writes "N log line(s) dropped" in
 * their place: the count rides on the next line queued after them
 * (slot.dropped_before), or is written on its own once the ring is
 * empty.
 *
 * Portable: no chip, no bitters, no Linux. tests/sniffer/log.c runs it.
 */

#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "log.h"

static_assert(sizeof(LOG_TRUNC_MARK) < LOG_LINE_MAX - 1,
	      "the truncation marker fits in a line");

struct log_slot {
    char          text[LOG_LINE_MAX];	/* newline-terminated      */
    size_t        len;			/* bytes of text to write  */
    unsigned long dropped_before;	/* lines lost just before  */
};

enum log_state {
    LOG_DIRECT,		/* no logger: log_line() writes stderr     */
    LOG_RUNNING,	/* lines are queued                        */
    LOG_STOPPING,	/* still queued; the logger ends when empty */
};

static pthread_once_t  log_once = PTHREAD_ONCE_INIT;
static int             log_once_rc;		/* creating the three below */
static pthread_mutex_t log_lock;
static pthread_cond_t  log_cond;		/* a line, or a stop        */
static pthread_cond_t  log_done_cond;		/* the logger has ended     */

static pthread_t       log_thread;		/* log_start() and stop only */

/* All guarded by log_lock. */
static struct log_slot  log_ring[LOG_RING_LINES];
static unsigned long    log_head;		/* lines queued             */
static unsigned long    log_tail;		/* lines written            */
static unsigned long    log_pending;		/* dropped, not yet noticed */
static unsigned long    log_total_dropped;
static enum log_state   log_state = LOG_DIRECT;
static bool             log_done;		/* the logger has ended     */
static bool             log_wedged;		/* log_stop() gave up on it */

/* The lock inherits priority because the real-time reader takes it: a
 * logger preempted while holding it would otherwise keep the reader
 * waiting. The lock is held for a memcpy of one line at most. The
 * condition variables run on CLOCK_MONOTONIC so a wall clock step cannot
 * stretch log_stop()'s timeout. */
static void
_sync_create(void)
{
    pthread_mutexattr_t ma;
    pthread_condattr_t  ca;
    int                 err;

    if ((err = pthread_mutexattr_init(&ma)) != 0)
	goto out;
    err = pthread_mutexattr_setprotocol(&ma, PTHREAD_PRIO_INHERIT);
    if (err == 0)
	err = pthread_mutex_init(&log_lock, &ma);
    pthread_mutexattr_destroy(&ma);
    if (err != 0)
	goto out;

    if ((err = pthread_condattr_init(&ca)) != 0)
	goto out_mutex;
    err = pthread_condattr_setclock(&ca, CLOCK_MONOTONIC);
    if (err == 0)
	err = pthread_cond_init(&log_cond, &ca);
    if (err == 0) {
	err = pthread_cond_init(&log_done_cond, &ca);
	if (err != 0)
	    pthread_cond_destroy(&log_cond);
    }
    pthread_condattr_destroy(&ca);
    if (err == 0)
	goto out;

out_mutex:
    pthread_mutex_destroy(&log_lock);
out:
    log_once_rc = -err;
}

static int
_sync_init(void)
{
    int err = pthread_once(&log_once, _sync_create);

    return (err != 0) ? -err : log_once_rc;
}

/* The whole of @p len bytes to stderr, or as much as it takes. A failure
 * other than EINTR gives the line up: there is nowhere left to say so. */
static void
_write_all(const char *buf, size_t len)
{
    while (len > 0) {
	ssize_t n = write(STDERR_FILENO, buf, len);

	if (n < 0) {
	    if (errno == EINTR)
		continue;
	    return;
	}
	buf += n;
	len -= (size_t)n;
    }
}

static void
_write_dropped(unsigned long n)
{
    char buf[64];
    int  len = snprintf(buf, sizeof(buf), "%lu log line(s) dropped\n", n);

    if ((len > 0) && ((size_t)len < sizeof(buf)))
	_write_all(buf, (size_t)len);
}

/* One line into @p buf (LOG_LINE_MAX bytes), newline and terminator
 * added, cut with LOG_TRUNC_MARK when too long. Returns its length. */
static size_t
_format(char *buf, const char *fmt, va_list ap)
{
    const size_t room = LOG_LINE_MAX - 1;	/* the newline's byte kept */
    int          n    = vsnprintf(buf, room, fmt, ap);
    size_t       len;

    if (n < 0) {
	len = (size_t)snprintf(buf, room, "(log: unformattable line)");
    } else if ((size_t)n >= room) {
	len = room - 1;
	memcpy(buf + len - (sizeof(LOG_TRUNC_MARK) - 1), LOG_TRUNC_MARK,
	       sizeof(LOG_TRUNC_MARK) - 1);
    } else {
	len = (size_t)n;
    }
    buf[len++] = '\n';
    buf[len]   = '\0';
    return len;
}

/* The logger thread: writes the ring in order, outside the lock. */
static void *
_logger(void *arg)
{
    struct sched_param sp = { .sched_priority = 0 };

    (void)arg;

    int err = pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    if (err != 0)
	log_line("logger: unable to leave real-time scheduling (%s)",
		 strerror(err));

    pthread_mutex_lock(&log_lock);
    for (;;) {
	while ((log_tail == log_head) && (log_pending == 0) &&
	       (log_state == LOG_RUNNING))
	    pthread_cond_wait(&log_cond, &log_lock);

	if (log_tail != log_head) {
	    /* The slot stays taken until it is written, so no producer
	     * touches it while the lock is released. */
	    struct log_slot    *s       = &log_ring[log_tail % LOG_RING_LINES];
	    const unsigned long dropped = s->dropped_before;

	    pthread_mutex_unlock(&log_lock);
	    if (dropped > 0)
		_write_dropped(dropped);
	    _write_all(s->text, s->len);
	    pthread_mutex_lock(&log_lock);
	    log_tail++;
	    continue;
	}

	if (log_pending > 0) {
	    const unsigned long dropped = log_pending;

	    log_pending = 0;
	    pthread_mutex_unlock(&log_lock);
	    _write_dropped(dropped);
	    pthread_mutex_lock(&log_lock);
	    continue;
	}

	break;			/* asked to stop, and nothing left */
    }
    log_done = true;
    pthread_cond_broadcast(&log_done_cond);
    pthread_mutex_unlock(&log_lock);

    return NULL;
}

int
log_start(void)
{
    int err = _sync_init();
    if (err < 0)
	return err;

    pthread_mutex_lock(&log_lock);
    if ((log_state != LOG_DIRECT) || log_wedged) {
	pthread_mutex_unlock(&log_lock);
	return -EBUSY;
    }
    log_head    = 0;
    log_tail    = 0;
    log_pending = 0;
    log_done    = false;
    log_state   = LOG_RUNNING;
    pthread_mutex_unlock(&log_lock);

    err = pthread_create(&log_thread, NULL, _logger, NULL);
    if (err != 0) {
	pthread_mutex_lock(&log_lock);
	log_state = LOG_DIRECT;
	pthread_mutex_unlock(&log_lock);
	return -err;
    }
    return 0;
}

void
log_line(const char *fmt, ...)
{
    const int saved_errno = errno;
    char      buf[LOG_LINE_MAX];
    va_list   ap;

    va_start(ap, fmt);
    const size_t len = _format(buf, fmt, ap);
    va_end(ap);

    if (_sync_init() < 0) {
	_write_all(buf, len);
	errno = saved_errno;
	return;
    }

    pthread_mutex_lock(&log_lock);
    if ((log_state == LOG_DIRECT) || log_done) {
	pthread_mutex_unlock(&log_lock);
	_write_all(buf, len);
    } else if (log_head - log_tail >= LOG_RING_LINES) {
	log_pending++;
	log_total_dropped++;
	pthread_mutex_unlock(&log_lock);
    } else {
	struct log_slot *s = &log_ring[log_head % LOG_RING_LINES];

	memcpy(s->text, buf, len + 1);
	s->len            = len;
	s->dropped_before = log_pending;
	log_pending       = 0;
	log_head++;
	pthread_cond_signal(&log_cond);
	pthread_mutex_unlock(&log_lock);
    }
    errno = saved_errno;
}

bool
log_stop(unsigned timeout_ms)
{
    struct timespec deadline;

    if (_sync_init() < 0)
	return true;			/* no logger was ever started */

    clock_gettime(CLOCK_MONOTONIC, &deadline);
    deadline.tv_sec  += timeout_ms / 1000;
    deadline.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (deadline.tv_nsec >= 1000000000L) {
	deadline.tv_sec  += 1;
	deadline.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&log_lock);
    if (log_state != LOG_RUNNING) {
	pthread_mutex_unlock(&log_lock);
	return true;
    }
    log_state = LOG_STOPPING;
    pthread_cond_signal(&log_cond);
    while (!log_done) {
	if (pthread_cond_timedwait(&log_done_cond, &log_lock,
				   &deadline) == ETIMEDOUT)
	    break;
    }
    const bool finished = log_done;

    /* From here log_line() writes stderr itself. A logger that did not
     * finish keeps writing what it holds, and is never restarted. */
    log_state = LOG_DIRECT;
    if (!finished)
	log_wedged = true;
    pthread_mutex_unlock(&log_lock);

    if (finished)
	pthread_join(log_thread, NULL);
    else
	pthread_detach(log_thread);
    return finished;
}

unsigned long
log_dropped(void)
{
    unsigned long n;

    if (_sync_init() < 0)
	return 0;

    pthread_mutex_lock(&log_lock);
    n = log_total_dropped;
    pthread_mutex_unlock(&log_lock);
    return n;
}
