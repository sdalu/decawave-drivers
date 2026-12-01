/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The logger (sniffer/app/unix/log.c) against a stderr that does not
 * drain: fd 2 is a pipe this test reads only when it chooses to, filled
 * until a direct write would block. Written against what log.h says, and
 * meant to be run under ThreadSanitizer as well as without it.
 *
 * Covers:
 *  - before log_start(), log_line() writes stderr directly, and a line
 *    longer than LOG_LINE_MAX is cut and ends in LOG_TRUNC_MARK;
 *  - with stderr blocked, LOG_RING_LINES + EXCESS calls to log_line()
 *    all return within BOUND_MS, and log_dropped() grows by EXCESS;
 *  - once the pipe is read, the logger writes the queued lines in order,
 *    then "EXCESS log line(s) dropped";
 *  - log_stop() on a drained stderr finishes; on a blocked one it
 *    returns false, after its timeout and within STOP_SLACK_MS of it.
 *
 * Each case runs under a WATCHDOG_S alarm: a call that blocks fails the
 * case rather than hanging the suite. Built with -DTEST_LOG_FPRINTF, the
 * blocked case calls fprintf(stderr) instead of log_line(): that is the
 * hazard the logger removes, and the watchdog fails it.
 *
 * The test's own lines go to stdout, since stderr is the pipe. One line
 * per case. Run by tests/tests-sniffer.sh.
 */

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "log.h"

#include "../common/check.h"

#define EXCESS		10
#define BOUND_MS	500	/* every log_line() of the flood, together */
#define STOP_MS		200	/* log_stop()'s timeout on a blocked pipe  */
#define STOP_SLACK_MS	800
#define SETTLE_MS	200	/* for the logger to start, and say so     */
#define DRAIN_MS	3000	/* for the logger to write what it holds   */
#define WATCHDOG_S	5

static int pipe_rd;		/* the read end; fd 2 is the write end */

static const char *volatile current = "setup";

static void
_on_alarm(int sig)
{
    static const char msg1[] = "FAIL: ";
    static const char msg2[] = " (blocked: the watchdog fired)\n";
    const char       *what   = current;

    (void)sig;
    (void)!write(STDOUT_FILENO, msg1, sizeof(msg1) - 1);
    (void)!write(STDOUT_FILENO, what, strlen(what));
    (void)!write(STDOUT_FILENO, msg2, sizeof(msg2) - 1);
    _exit(1);
}

static long
_ms_since(const struct timespec *t0)
{
    struct timespec t1;

    clock_gettime(CLOCK_MONOTONIC, &t1);
    return (long)(t1.tv_sec - t0->tv_sec) * 1000L +
	   (t1.tv_nsec - t0->tv_nsec) / 1000000L;
}

static void
_sleep_ms(long ms)
{
    const struct timespec nap = { .tv_sec  = ms / 1000,
				  .tv_nsec = (ms % 1000) * 1000000L };
    nanosleep(&nap, NULL);
}

static void
_set_nonblock(int fd, bool on)
{
    int fl = fcntl(fd, F_GETFL);

    fcntl(fd, F_SETFL, on ? (fl | O_NONBLOCK) : (fl & ~O_NONBLOCK));
}

/* Fill stderr's pipe until not one more byte fits, then leave it
 * blocking. Returns whether a direct write would now block. */
static bool
_fill(void)
{
    static char chunk[4096];

    memset(chunk, '.', sizeof(chunk));
    _set_nonblock(STDERR_FILENO, true);
    while (write(STDERR_FILENO, chunk, sizeof(chunk)) > 0)
	;
    while (write(STDERR_FILENO, chunk, 1) > 0)
	;
    const bool full = (write(STDERR_FILENO, chunk, 1) < 0) &&
		      ((errno == EAGAIN) || (errno == EWOULDBLOCK));
    _set_nonblock(STDERR_FILENO, false);
    return full;
}

/* Read what the pipe holds into @p buf, the filler dropped, until
 * @p until appears or @p ms pass. Returns the bytes kept. */
static size_t
_read_pipe(char *buf, size_t size, const char *until, long ms)
{
    struct timespec t0;
    size_t          len = 0;

    clock_gettime(CLOCK_MONOTONIC, &t0);
    buf[0] = '\0';
    while (_ms_since(&t0) < ms) {
	struct pollfd pfd = { .fd = pipe_rd, .events = POLLIN };
	char          tmp[4096];

	if (poll(&pfd, 1, 50) <= 0) {
	    if ((until == NULL) || (strstr(buf, until) != NULL))
		break;
	    continue;
	}
	const ssize_t n = read(pipe_rd, tmp, sizeof(tmp));
	if (n <= 0)
	    break;
	for (ssize_t i = 0; i < n; i++) {
	    if ((tmp[i] == '.') && (len == 0))
		continue;			/* the filler */
	    if (len + 1 < size)
		buf[len++] = tmp[i];
	}
	buf[len] = '\0';
    }
    return len;
}

static const char *
direct_before_start(void)
{
    static char long_arg[LOG_LINE_MAX * 2];
    char        buf[2 * LOG_LINE_MAX];

    log_line("direct %d", 1);
    _read_pipe(buf, sizeof(buf), "\n", 1000);
    if (strcmp(buf, "direct 1\n") != 0)
	return REASON("read '%s'", buf);

    memset(long_arg, 'a', sizeof(long_arg) - 1);
    log_line("%s", long_arg);
    const size_t len = _read_pipe(buf, sizeof(buf), "\n", 1000);
    const char   want[] = LOG_TRUNC_MARK "\n";
    if (len != LOG_LINE_MAX - 1)
	return REASON("a long line of %zu bytes, want %d", len,
		      LOG_LINE_MAX - 1);
    if (strcmp(buf + len - (sizeof(want) - 1), want) != 0)
	return "a long line does not end in the marker";
    return NULL;
}

/* Start the logger and read away anything it says on its own. */
static const char *
start_quiet(void)
{
    char buf[1024];
    int  err = log_start();

    if (err < 0)
	return REASON("log_start: %s", strerror(-err));
    _sleep_ms(SETTLE_MS);
    _read_pipe(buf, sizeof(buf), NULL, 100);
    return NULL;
}

static const char *
flood_blocked(void)
{
    const char *why = start_quiet();
    if (why != NULL)
	return why;
    if (!_fill())
	return "the pipe never filled";

    const unsigned long before = log_dropped();
    struct timespec     t0;

    clock_gettime(CLOCK_MONOTONIC, &t0);
    for (int i = 0; i < LOG_RING_LINES + EXCESS; i++) {
#ifdef TEST_LOG_FPRINTF
	fprintf(stderr, "line %d\n", i);
#else
	log_line("line %d", i);
#endif
    }
    const long ms = _ms_since(&t0);

    if (ms > BOUND_MS)
	return REASON("%d lines took %ld ms", LOG_RING_LINES + EXCESS, ms);
    if (log_dropped() - before != EXCESS)
	return REASON("dropped %lu, want %d", log_dropped() - before, EXCESS);
    return NULL;
}

static const char *
drain_in_order(void)
{
    static char buf[LOG_RING_LINES * 16 + 256];
    char        notice[64];
    char        want[32];
    const char *p = buf;

    snprintf(notice, sizeof(notice), "%d log line(s) dropped\n", EXCESS);
    _read_pipe(buf, sizeof(buf), notice, DRAIN_MS);

    for (int i = 0; i < LOG_RING_LINES; i++) {
	snprintf(want, sizeof(want), "line %d\n", i);
	if (strncmp(p, want, strlen(want)) != 0)
	    return REASON("line %d missing or out of order", i);
	p += strlen(want);
    }
    if (strcmp(p, notice) != 0)
	return REASON("after the lines: '%s'", p);
    return NULL;
}

static const char *
stop_drained(void)
{
    if (!log_stop(1000))
	return "log_stop gave up on a drained stderr";
    return NULL;
}

static const char *
stop_blocked(void)
{
    const char *why = start_quiet();
    if (why != NULL)
	return why;
    if (!_fill())
	return "the pipe never filled";

    log_line("held");

    struct timespec t0;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    const bool finished = log_stop(STOP_MS);
    const long ms       = _ms_since(&t0);

    if (finished)
	return "log_stop finished on a blocked stderr";
    if ((ms < STOP_MS - 10) || (ms > STOP_MS + STOP_SLACK_MS))
	return REASON("log_stop(%d) took %ld ms", STOP_MS, ms);
    return NULL;
}

static void
run(const char *what, const char *(*fn)(void))
{
    current = what;
    alarm(WATCHDOG_S);
    step(what, fn());
    alarm(0);
}

int
main(void)
{
    int fds[2];

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, _on_alarm);

    if ((pipe(fds) < 0) || (dup2(fds[1], STDERR_FILENO) < 0)) {
	perror("pipe");
	return 1;
    }
    close(fds[1]);
    pipe_rd = fds[0];

    run("before log_start: direct, a long line cut with the marker",
	direct_before_start);
    run("blocked stderr: log_line never waits, the excess counted",
	flood_blocked);
    run("stderr read: the lines in order, then the dropped notice",
	drain_in_order);
    run("log_stop on a drained stderr finishes", stop_drained);
    run("log_stop on a blocked stderr gives up within its bound",
	stop_blocked);

    return failures == 0 ? 0 : 1;
}
