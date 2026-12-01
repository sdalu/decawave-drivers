/*
 * Copyright (c) 2024-2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Client for the remote service (rsvc) protocol: a datagram unix socket
 * to a server, with a reader thread.
 *
 * A call writes its request and blocks on a semaphore until the reader
 * thread matches a reply by sequence id, so several threads may call at
 * once. A frame the server sends unprompted carries the interrupt flag
 * and is handed to the handler registered for its service type.
 */

#if defined(__linux__)
#define _GNU_SOURCE
#endif

#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <errno.h>
#include <inttypes.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/uio.h>
#include <stddef.h>
#include <assert.h>
#include <poll.h>
#include <pthread.h>
#if defined(__FreeBSD__)
#include <pthread_np.h>
#endif
#include <semaphore.h>
#include <time.h>
#include <sys/queue.h>

#include "rsvc.h"

#if defined(__FreeBSD__)
#define THREAD_NAMELEN MAXCOMLEN
#elif defined(__linux__)
#define THREAD_NAMELEN 15
#else
#error "can't infer pthread name length"
#endif

#define RSVC_HDR_FLG_INCLUDE_NICKNAME		0x01
#define RSVC_HDR_FLG_INTERRUPT			0x02

/* How long a call waits for its reply, when the caller sets nothing.
 *
 * Five seconds is not a latency budget. A reply crosses a local socket
 * in microseconds, and a run that waits even a hundredth of this has
 * already lost whatever timing it had; this is the point at which "the
 * server is not going to answer" becomes a safer conclusion than going
 * on waiting. Long is the safe direction to err: a bound tight enough
 * to expire on a merely slow server would turn working runs into broken
 * ones, while one that is too generous only delays a diagnosis.
 */
#ifndef RSVC_REPLY_TIMEOUT_MS
#define RSVC_REPLY_TIMEOUT_MS			5000
#endif

#ifdef RSVC_WITH_DEBUG
#  define RSVC_DEBUG(fmt, ...) fprintf(stderr, "[RSVC] "fmt"\n", ##__VA_ARGS__)
#else
#  define RSVC_DEBUG(fmt, ...) do { } while (0)
#endif

#ifdef RSVC_WITH_DEBUG_LOCK
#ifndef RSVC_WITH_DEBUG
#error RSVC_WITH_DEBUG must be defined if RSVC_WITH_DEBUG_LOCK is used
#endif
#define RSVC_LOCK(rsvc)							\
    do {								\
	char tname[THREAD_NAMELEN+1] = "?failed?";			\
	pthread_getname_np(pthread_self(), tname, THREAD_NAMELEN);	\
	RSVC_DEBUG("rsvc lock (thread=%s, func=%s)",			\
		   tname[0] ? tname : "?unnamed?", __func__);		\
	rsvc_lock(rsvc);						\
    } while(0)

#define RSVC_UNLOCK(rsvc)						\
    do {								\
	char tname[THREAD_NAMELEN+1] = "?failed?";			\
	pthread_getname_np(pthread_self(), tname, THREAD_NAMELEN);	\
	RSVC_DEBUG("rsvc unlock (thread=%s, func=%s)",			\
		   tname[0] ? tname : "?unnamed?", __func__);		\
	rsvc_unlock(rsvc);						\
    } while(0)
#else
#define RSVC_LOCK(rsvc)   rsvc_lock(rsvc)
#define RSVC_UNLOCK(rsvc) rsvc_unlock(rsvc)
#endif


/*
 * Helper for setting error variable content
 */
#define RSVC_ERROR_SET(var, code)		\
    do {					\
	if (var)				\
	    *(var) = RSVC_ERR_##code;		\
    } while(0)


/*
 * Registered interrupt-like handlers.
 *
 * A flat table, scanned linearly: one handler is registered today (the
 * UWB channel), the lookup happens once per unsolicited frame, and a
 * tree here would only buy an unportable header.
 */
#define RSVC_INTERRUPTS_MAX	8

typedef struct rsvc_interrupt_descriptor {
    bool                         used;
    uint32_t                     type;
    rsvc_interrupt_handler_t     handler;
    void *                       args;
} rsvc_interrupt_descriptor_t;


/*
 * Structure for listing in-progress remote service operations
 */
typedef struct rsvc_inprogress {
    sem_t 	  sem;		// semaphore for blocking on reply
    uint16_t	  type;		// type of service requested
    uint64_t 	  id;		// id to match reply to request
    int8_t	  status;	// status of request (sucess, failure, ...)
    void 	 *data;		// buffer where to write reply data
    size_t 	 *datalen;	// size of the buffer
    TAILQ_ENTRY(rsvc_inprogress) entries; // chain of current in progress
} rsvc_inprogress_t;


/*
 * Context for the remote service
 */
struct rsvc {
    unsigned reply_timeout_ms;		// bound on waiting for a reply;
					//  0 waits for ever. See
					//  rsvc_set_reply_timeout().
    uint8_t connected   : 1;		// status of the connection to the
    uint8_t running     : 1;		//  remote service, intermediate states
    uint8_t initialized : 1;		//  are: connected, running, initialized
    int wake[2];			// self-pipe: rsvc_close() writes to
					//  wake[1] and closes it, the reader
					//  polls wake[0] beside fd and leaves
					//  its loop when it turns readable

    bool handler_active;		// the reader is inside a handler,
    uint16_t handler_type;		//  of this type; guarded by mutex
    pthread_cond_t handler_done;	// signalled when the handler returns
    
    uint64_t seq_id;			// id of the last request sent

    char *nickname;			// node nickname
    
    pthread_mutex_t mutex;		// mutex for driver access
    pthread_t thread;			// listening thread
    
    int fd;				// connection file descriptor
    struct sockaddr_un clt_addr;	// client address (our)
    struct sockaddr_un srv_addr;	// server address

    TAILQ_HEAD(, rsvc_inprogress) inprogress; // pending in-progress op.
    struct rsvc_interrupt_descriptor	// registered interrupts
                       interrupts[RSVC_INTERRUPTS_MAX];
};
 


/*
 * Header for input/output packet
 */
struct rsvc_inhdr {
    uint16_t type;			// type of service requested 
    uint64_t id;			// id of remote call 
    uint8_t  flags;
} __attribute__((packed));

struct rsvc_outhdr {
    uint16_t type;			// type of service requested
    uint64_t id;			// id of remote call
    int8_t   status;			// status of operation
    uint8_t  flags;
} __attribute__((packed));


/*
 * Structure for received data
 */
struct rsvc_data {
    uint8_t data[RSVC_DATA_MAXLEN];	// buffer to max data len
}  __attribute__((packed));



/*
 * Helpers for locking/unlocking context
 */
static inline void
rsvc_lock(rsvc_t *rsvc) {
    int rc = pthread_mutex_lock(&rsvc->mutex);
    assert(rc == 0);
}

static inline void
rsvc_unlock(rsvc_t *rsvc) {
    int rc = pthread_mutex_unlock(&rsvc->mutex);
    assert(rc == 0);
}


/*
 * Wait on @p sem until the CLOCK_MONOTONIC instant @p deadline: a step of
 * the wall clock must neither cut a reply wait short nor stretch it.
 */
static int
rsvc_sem_wait_until(sem_t *sem, const struct timespec *deadline)
{
#if defined(__FreeBSD__)
    return sem_clockwait_np(sem, CLOCK_MONOTONIC, TIMER_ABSTIME,
			    deadline, NULL);
#elif defined(__GLIBC__)
    return sem_clockwait(sem, CLOCK_MONOTONIC, deadline);
#else
#error "no semaphore wait against CLOCK_MONOTONIC on this platform"
#endif
}


/* Caller holds the rsvc lock. */
static rsvc_interrupt_descriptor_t *
rsvc_interrupt_lookup(rsvc_t *rsvc, uint32_t type)
{
    for (size_t i = 0 ; i < RSVC_INTERRUPTS_MAX ; i++) {
	rsvc_interrupt_descriptor_t *idesc = &rsvc->interrupts[i];
	if (idesc->used && (idesc->type == type))
	    return idesc;
    }
    return NULL;
}


bool
rsvc_register(rsvc_t *rsvc,
	uint16_t type, rsvc_interrupt_handler_t handler, void *args) {
    bool ok = false;

    RSVC_LOCK(rsvc);

    if (rsvc_interrupt_lookup(rsvc, type) != NULL) {
	RSVC_DEBUG("register: handler already registered (0x%04x)", type);
    } else {
	for (size_t i = 0 ; i < RSVC_INTERRUPTS_MAX ; i++) {
	    rsvc_interrupt_descriptor_t *idesc = &rsvc->interrupts[i];
	    if (idesc->used)
		continue;
	    idesc->used    = true;
	    idesc->type    = type;
	    idesc->handler = handler;
	    idesc->args    = args;
	    ok = true;
	    break;
	}
	if (!ok)
	    RSVC_DEBUG("register: no free handler slot (0x%04x)", type);
    }

    RSVC_UNLOCK(rsvc);

    return ok;
}


void
rsvc_set_reply_timeout(rsvc_t *rsvc, unsigned ms)
{
    rsvc->reply_timeout_ms = ms;
}


bool
rsvc_unregister(rsvc_t *rsvc, uint16_t type)
{
    /* After rsvc_close() there is no reader and the lock is destroyed;
     * the table is then single-threaded and already empty.
     */
    if (!rsvc->running) {
	rsvc_interrupt_descriptor_t *idesc = rsvc_interrupt_lookup(rsvc, type);

	if (idesc != NULL)
	    idesc->used = false;
	return idesc != NULL;
    }

    RSVC_LOCK(rsvc);

    rsvc_interrupt_descriptor_t *idesc = rsvc_interrupt_lookup(rsvc, type);

    if (idesc != NULL)
	idesc->used = false;

    /* A handler already dispatched is still running on the reader, with
     * the arguments it was registered with: wait for it, so that the
     * caller may free them on return. A handler unregistering itself is
     * that very call and would wait for itself.
     */
    if (rsvc->running && !pthread_equal(pthread_self(), rsvc->thread)) {
	while (rsvc->handler_active && (rsvc->handler_type == type))
	    pthread_cond_wait(&rsvc->handler_done, &rsvc->mutex);
    }

    RSVC_UNLOCK(rsvc);

    return idesc != NULL;
}



/**
 * Loop waiting for incomming packet,
 * and dispatching them to the waiting thread
 */
void *
rsvc_loop(void *args)
{
#if defined(__FreeBSD__)
    pthread_setname_np(pthread_self(), "rsvc");
#endif
    
    rsvc_t *rsvc = args;

    struct rsvc_outhdr hdr;  // packet header
    struct rsvc_data   data; // packet data
    
    struct iovec iov[2] = {
        { .iov_base = &hdr,  .iov_len = sizeof(hdr)  },
	{ .iov_base = &data, .iov_len = sizeof(data) },
    };
    
    while(1) {
	rsvc_inprogress_t *inprogress;
	ssize_t size, datasize;

	/* Wait on the socket and on the wake pipe together: a blocking
	 * recvmsg() would notice neither a flag nor a closed descriptor.
	 */
	RSVC_DEBUG("loop: waiting for packet (poll)");
	struct pollfd pfd[2] = {
	    { .fd = rsvc->fd,      .events = POLLIN },
	    { .fd = rsvc->wake[0], .events = POLLIN },
	};
	if (poll(pfd, 2, -1) < 0) {
	    if (errno == EINTR)
		continue;
	    RSVC_DEBUG("loop: poll failed (%s)", strerror(errno));
	    break;
	}

	/* Asked to stop: rsvc_close() wrote to the pipe and closed its
	 * write end, so it reads as readable or as hung up. Checked first,
	 * so that a stop is not held back by a stream of datagrams.
	 */
	if (pfd[1].revents != 0) {
	    RSVC_DEBUG("loop: asked to stop");
	    break;
	}
	if (pfd[0].revents == 0)
	    continue;

	// Read packet; poll() said it is there, so this does not block
	struct msghdr msg = { .msg_iov = iov, .msg_iovlen = 2 };
	size = recvmsg(rsvc->fd, &msg, MSG_DONTWAIT);
	if ((size < 0) && ((errno == EINTR) || (errno == EAGAIN) ||
			   (errno == EWOULDBLOCK)))
	    continue;

	/* The connection is gone. That is not a programming error to
	 * abort on: the server is another process, and a simulation ends
	 * by taking it down while its nodes are still running. Leave the
	 * loop; rsvc_close() will join us.
	 */
	if (size < 0) {
	    RSVC_DEBUG("loop: read failed (%s), connection gone",
		       strerror(errno));
	    break;
	}

	/* Too short to carry a header. A server sending nonsense is a
	 * server bug, but it is the server's, and dropping the datagram
	 * says so without taking this process down with it.
	 */
	datasize = size - (ssize_t)sizeof(hdr);
	if (datasize < 0) {
	    RSVC_DEBUG("loop: runt datagram (%zd bytes), dropped", size);
	    continue;
	}

	/* Longer than the buffer: the tail is gone and what is left would
	 * be decoded as if it were the whole datagram, so it is dropped
	 * instead.
	 */
	if (msg.msg_flags & MSG_TRUNC) {
	    fprintf(stderr, "[RSVC] datagram longer than the receive buffer"
		    " (type 0x%04x), dropped\n", hdr.type);
	    continue;
	}

	// Interruption-like ?
	if (hdr.flags & RSVC_HDR_FLG_INTERRUPT) {
	    RSVC_DEBUG("loop: processing interrupt-like handler"
		       " (0x%04x)", hdr.type);
	    RSVC_LOCK(rsvc);
	    rsvc_interrupt_descriptor_t *idesc =
		rsvc_interrupt_lookup(rsvc, hdr.type);
	    rsvc_interrupt_handler_t handler = NULL;
	    void *handler_args = NULL;
	    if (idesc != NULL) {
		handler      = idesc->handler;
		handler_args = idesc->args;
		rsvc->handler_active = true;
		rsvc->handler_type   = hdr.type;
	    }
	    RSVC_UNLOCK(rsvc);
	    // A type nobody registered: nobody is waiting for it, drop it
	    if (handler == NULL) {
		RSVC_DEBUG("loop: interrupt 0x%04x has no handler, dropped",
			   hdr.type);
		continue;
	    }

	    /* Called without the lock: a handler may call back into the
	     * connection. rsvc_unregister() waits on handler_active.
	     */
	    handler(rsvc, hdr.type, &data, datasize, handler_args);

	    RSVC_LOCK(rsvc);
	    rsvc->handler_active = false;
	    pthread_cond_broadcast(&rsvc->handler_done);
	    RSVC_UNLOCK(rsvc);

	// Reply to one of our request?
	} else {
	    RSVC_DEBUG("loop: processing in-progress operation"
		       " (%" PRIu64 ")", hdr.id);
	    // Lookup for an in progress operation
	    RSVC_LOCK(rsvc);
	    for (inprogress = TAILQ_FIRST(&rsvc->inprogress) ;
		 inprogress ;
		 inprogress = TAILQ_NEXT(inprogress, entries)) {
		if (inprogress->id == hdr.id) {
		    TAILQ_REMOVE(&rsvc->inprogress, inprogress, entries);
		    break;
		}
	    }
	    RSVC_UNLOCK(rsvc);
	    
	    // No waiter: the call timed out before its reply came
	    if (inprogress == NULL) {
		RSVC_DEBUG("loop: reply %" PRIu64 " has no waiter, dropped",
			   hdr.id);
		continue;
	    }

	    // Sanity check
	    assert((inprogress->datalen != NULL) || (inprogress->data == NULL));

	    // Transfer information to the in-progress structure
	    inprogress->status = hdr.status;

	    if (inprogress->data) {
		if (*inprogress->datalen > (size_t)datasize)
		    *inprogress->datalen = datasize;
		memcpy(inprogress->data, &data, *inprogress->datalen);
	    }
	    
	    // Unlock waiting thread
	    sem_post(&inprogress->sem);
	}

	RSVC_DEBUG("loop: remote service data processed");
    }

    return NULL;
}



int
rsvc_call_extended(rsvc_t *rsvc, uint16_t type,
	  void *in, size_t inlen, void *out, size_t *outlen, uint8_t flags) {

    ssize_t size;
    int rc;
    
    // Sanity check
    assert((outlen != NULL) || (out == NULL));
    
    /* Prepare query/reply structures
     */
    struct rsvc_inhdr hdr = {
        .type  = type,
	.flags = flags,
    };

    bool   nick_included = flags & RSVC_HDR_FLG_INCLUDE_NICKNAME;
    char  *nickname      = nick_included ? rsvc->nickname : NULL;
    size_t nicklen       = nick_included ? strlen(nickname) + 1 : 0;
    
    struct iovec iov[3] = {
        { .iov_base = &hdr,     .iov_len = sizeof(hdr) },
	{ .iov_base = nickname, .iov_len = nicklen     },
	{ .iov_base = in,       .iov_len = inlen       },
    };

    /* Register and initialize in-progress structure
     */
    struct rsvc_inprogress inprogress = {
	.type    = type,
	.data    = out,
	.datalen = outlen,
    };

    rc = sem_init(&inprogress.sem, 0, 0);
    assert(rc == 0);
    RSVC_LOCK(rsvc);
    // From 1: id 0 is the server's, on the frames it sends unprompted
    hdr.id = inprogress.id = ++rsvc->seq_id;
    TAILQ_INSERT_TAIL(&rsvc->inprogress, &inprogress, entries);
    RSVC_UNLOCK(rsvc);
    
    /* Perform query
     */
 send_again:
    size = writev(rsvc->fd, iov, 3); // atomic for datagram socket
    if ((size < 0) && (errno == EINTR)) 
	goto send_again;

    /* The send failed, which in practice means the server's socket is
     * no longer there: a simulation shutting down unlinks it while its
     * nodes are still transmitting, so this is the ordinary end of every
     * run and not a fault to abort on. It used to be an assert, and the
     * abort came *after* the run's work was done, which made it look
     * like a crash and hid nothing useful.
     *
     * The in-progress entry has to come off the list here: rsvc_loop()
     * takes it off when a reply matches, and no reply is ever coming for
     * a request that did not leave.
     */
    if (size < 0) {
	RSVC_DEBUG("call: send failed (%s)", strerror(errno));

	RSVC_LOCK(rsvc);
	TAILQ_REMOVE(&rsvc->inprogress, &inprogress, entries);
	RSVC_UNLOCK(rsvc);

	sem_destroy(&inprogress.sem);
	return RSVC_ERR_IO;
    }

    /* Waiting for the reply, but not for ever.
     *
     * The server is another program. One that does not recognise a
     * service type, or that has stopped, leaves this thread blocked
     * with nothing to wake it, and because a node's whole job happens
     * on these calls, that is a hang rather than an error.
     *
     * The deadline is absolute so that an EINTR resumes the same wait
     * rather than restarting it, which is what a relative timeout would
     * do and would make a stream of signals defeat the bound entirely.
     */
    if (rsvc->reply_timeout_ms == 0) {
    wait_forever:
	if (sem_wait(&inprogress.sem) < 0) {
	    assert(errno == EINTR);
	    goto wait_forever;
	}
    } else {
	struct timespec deadline;
	bool            expired = false;

	clock_gettime(CLOCK_MONOTONIC, &deadline);
	deadline.tv_sec  += rsvc->reply_timeout_ms / 1000;
	deadline.tv_nsec += (long)(rsvc->reply_timeout_ms % 1000) * 1000000L;
	if (deadline.tv_nsec >= 1000000000L) {
	    deadline.tv_nsec -= 1000000000L;
	    deadline.tv_sec  += 1;
	}

	while (rsvc_sem_wait_until(&inprogress.sem, &deadline) < 0) {
	    if (errno == EINTR)
		continue;
	    assert(errno == ETIMEDOUT);
	    expired = true;
	    break;
	}

	if (expired) {
	    /* The wait ran out, but possibly at the very moment the
	     * reader was claiming this request, so who owns the entry has
	     * to be settled before anything is torn down. The list is
	     * that answer, and it is only meaningful under the lock:
	     *
	     *  - still on it: the reader has not reached it, never will
	     *    now, and it is ours to remove and report.
	     *  - gone from it: the reader took it, under this same lock,
	     *    and is on its way to sem_post(). It holds a pointer to
	     *    `inprogress`, which lives on this stack, so returning
	     *    here would pull the semaphore out from under it. Wait
	     *    for the post, which is a few instructions away, and
	     *    treat the call as the success it turned out to be.
	     */
	    bool ours = false;
	    rsvc_inprogress_t *ip;

	    RSVC_LOCK(rsvc);
	    TAILQ_FOREACH(ip, &rsvc->inprogress, entries) {
		if (ip == &inprogress) {
		    TAILQ_REMOVE(&rsvc->inprogress, &inprogress, entries);
		    ours = true;
		    break;
		}
	    }
	    RSVC_UNLOCK(rsvc);

	    if (ours) {
		RSVC_DEBUG("call: no reply to type 0x%04x within %u ms",
			   type, rsvc->reply_timeout_ms);
		sem_destroy(&inprogress.sem);
		return RSVC_ERR_TIMEOUT;
	    }

	claim_again:
	    if (sem_wait(&inprogress.sem) < 0) {
		assert(errno == EINTR);
		goto claim_again;
	    }
	}
    }

    /* Process reply
     */
    /* Not removed from the list here: rsvc_loop() already took it out
     * when it matched the reply, and it had to: leaving it in would
     * let a second datagram with the same id match a waiter that has
     * gone. Removing it a second time writes through the entry's stale
     * links, which on a list of one is very nearly harmless and on a
     * list of two corrupts it. That only shows up once two requests can
     * be outstanding at once, which is now ordinary: the model's
     * deadline thread issues a TX or an RX_CONFIG of its own while the
     * host thread is in a call.
     */

    // Properly destroy semaphore
    //  (before stack allocated data is removed)
    rc = sem_destroy(&inprogress.sem);
    assert(rc == 0);

    return inprogress.status;
}



rsvc_t *
rsvc_open(char *socket_path, char *nickname, int *err)
{
    if (strlen(nickname) > RSVC_NICKNAME_MAXLEN) {
	RSVC_DEBUG("open: nickname too long");
	RSVC_ERROR_SET(err, DATA_TOO_BIG);
	return NULL;
    }

    rsvc_t *rsvc = calloc(1, sizeof(*rsvc));
    if (rsvc == NULL)
	goto failed;
    TAILQ_INIT(&rsvc->inprogress);
    rsvc->fd = -1;
    rsvc->wake[0] = rsvc->wake[1] = -1;
    rsvc->nickname = nickname;
    rsvc->reply_timeout_ms = RSVC_REPLY_TIMEOUT_MS;
    
    
    /* Configure UNIX socket connection
     */
    int r = -1;

    // Server address
    memset(&rsvc->srv_addr, 0, sizeof(rsvc->srv_addr));
    rsvc->srv_addr.sun_family = AF_UNIX;
    r = snprintf(rsvc->srv_addr.sun_path, sizeof(rsvc->srv_addr.sun_path),
		 "%s", socket_path);
    if ((r <= 0) || ((size_t)r >= sizeof(rsvc->srv_addr.sun_path))) {
	RSVC_DEBUG("open: socket path too long (max=%zu)",
		   sizeof(rsvc->srv_addr.sun_path));
	RSVC_ERROR_SET(err, SOCKET_PATH);
	goto failed;
    }

    /* Client address (necessary for bidirectional datagram).
     *
     * The process id alone is not enough to name it. Two connections
     * from one process (a test that builds a model per configuration,
     * or anything simulating two nodes in one program) would derive
     * the same path, and the second bind() would fail on the first
     * one's socket. Worse, the failure path below unlinks that path, so
     * the second open would take the first connection's socket with it
     * and leave a live rsvc talking to a name that no longer exists.
     *
     * A per-connection counter alongside the pid, which only has to be
     * unique within the process.
     */
    static unsigned long clt_seq;
    static pthread_mutex_t clt_seq_lock = PTHREAD_MUTEX_INITIALIZER;
    unsigned long seq;

    pthread_mutex_lock(&clt_seq_lock);
    seq = clt_seq++;
    pthread_mutex_unlock(&clt_seq_lock);

    memset(&rsvc->clt_addr, 0, sizeof(rsvc->clt_addr));
    rsvc->clt_addr.sun_family = AF_UNIX;
    r = snprintf(rsvc->clt_addr.sun_path, sizeof(rsvc->clt_addr.sun_path),
	     "%s.%ld.%lu", socket_path, (long)getpid(), seq);
    if ((r <= 0) || ((size_t)r >= sizeof(rsvc->srv_addr.sun_path))) {
	RSVC_DEBUG("open: socket path too long (max=%zu)",
		   sizeof(rsvc->srv_addr.sun_path));
	RSVC_ERROR_SET(err, SOCKET_PATH);
	goto failed;
    }

    if (((rsvc->fd = socket(AF_UNIX, SOCK_DGRAM, 0))    < 0) ||
	(bind(rsvc->fd,    (struct sockaddr*)&rsvc->clt_addr,
	                  sizeof(rsvc->clt_addr))       < 0) ||
	(connect(rsvc->fd, (struct sockaddr*)&rsvc->srv_addr,
		          sizeof(rsvc->srv_addr))       < 0)) {
	unlink(rsvc->clt_addr.sun_path);
	RSVC_DEBUG("open: socket/bind/connect failed");
	RSVC_ERROR_SET(err, SOCKET);
	goto failed;
    }

    // Mark as connected
    rsvc->connected = 1;

    // The pipe rsvc_close() wakes the reader through
    if (pipe(rsvc->wake) < 0) {
	rsvc->wake[0] = rsvc->wake[1] = -1;
	RSVC_DEBUG("open: creating wake pipe failed");
	RSVC_ERROR_SET(err, THREAD);
	goto failed;
    }

    
    /* Register internal management function and start thread
     */
    if (pthread_mutex_init(&rsvc->mutex, NULL) != 0) {
	RSVC_DEBUG("open: creating mutex failed");
	RSVC_ERROR_SET(err, THREAD);
	goto failed;
    }

    if (pthread_cond_init(&rsvc->handler_done, NULL) != 0) {
	pthread_mutex_destroy(&rsvc->mutex);
	RSVC_DEBUG("open: creating condition variable failed");
	RSVC_ERROR_SET(err, THREAD);
	goto failed;
    }

    if (pthread_create(&rsvc->thread, NULL, rsvc_loop, rsvc) != 0) {
	pthread_cond_destroy(&rsvc->handler_done);
	pthread_mutex_destroy(&rsvc->mutex);
	RSVC_DEBUG("open: creating thread failed");
	RSVC_ERROR_SET(err, THREAD);
	goto failed;
    }

    // Mark as running
    rsvc->running = 1;


    /* Register ourself to the server with an initialisation call
     */
    // Perform init call
    if (rsvc_call_extended(rsvc, RSVC_OPEN, NULL, 0, NULL, NULL,
			   RSVC_HDR_FLG_INCLUDE_NICKNAME) < 0) {
	RSVC_DEBUG("open: init remote call failed");
	RSVC_ERROR_SET(err, IO);
	goto failed;
    }

    // Mark as initialized
    rsvc->initialized = 1;


    /* Job's done
     */
    return rsvc;

    
    /* Failed
     */
 failed:
    if (rsvc) {
	rsvc_close(rsvc);
	free(rsvc);
    }
    return NULL;
}



void
rsvc_close(rsvc_t *rsvc)
{
    // Notify
    if (rsvc->initialized) {
	rsvc_call_extended(rsvc, RSVC_CLOSE, NULL, 0, NULL, NULL, 0);
	rsvc->initialized = 0;
    }

    /* Stop the reader, and wait for it.
     *
     * The reader is asked to stop and joined rather than cancelled: it
     * may be inside a registered handler, and a handler that holds a
     * lock of its own (the emulation model holds one across every
     * register access) would never release it if cancelled there, nor
     * would a cancelled fprintf() leave the stream usable. The mutex
     * may not be destroyed while a thread can still hold it, and the
     * caller starts freeing what a handler reads as soon as this
     * returns, so the join is what makes both safe.
     *
     * The reader polls the wake pipe beside the socket. A byte written
     * to it makes it readable; closing its write end then makes it hang
     * up, which POSIX poll() reports too, so the reader wakes even if
     * the write could not be made.
     */
    if (rsvc->running) {
	ssize_t n;
	do {
	    n = write(rsvc->wake[1], "", 1);
	} while ((n < 0) && (errno == EINTR));
	if (n < 0)
	    fprintf(stderr, "[RSVC] waking the reader: write: %s\n",
		    strerror(errno));
	if (close(rsvc->wake[1]) < 0)
	    fprintf(stderr, "[RSVC] waking the reader: close: %s\n",
		    strerror(errno));
	rsvc->wake[1] = -1;

	pthread_join(rsvc->thread, NULL);
	pthread_cond_destroy(&rsvc->handler_done);
	pthread_mutex_destroy(&rsvc->mutex);
	rsvc->running = 0;
    }

    /* After the join: the reader was the only other user of the fd and
     * of the pipe.
     */
    if (rsvc->fd >= 0) {
	close(rsvc->fd);
	rsvc->fd = -1;
    }
    for (size_t i = 0 ; i < 2 ; i++) {
	if (rsvc->wake[i] >= 0) {
	    close(rsvc->wake[i]);
	    rsvc->wake[i] = -1;
	}
    }

    if (rsvc->connected) {
	unlink(rsvc->clt_addr.sun_path);
	rsvc->connected = 0;
    }

    // Drop the registered handlers
    for (size_t i = 0 ; i < RSVC_INTERRUPTS_MAX ; i++)
	rsvc->interrupts[i].used = false;
}

void
_rsvc_cleanup(rsvc_t *rsvc)
{
    if (rsvc != NULL)
	unlink(rsvc->clt_addr.sun_path);
}


// Local Variables:
// mode: c
// c-basic-offset: 4
// End:
