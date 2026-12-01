/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma team, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The plumbing every test that brings its own medium shares: the emulation
 * tests (smoke, timing, dblbuff) and the probe's exchange test. Each test
 * keeps its own struct stub and its own server loop, which answer the
 * node the way that test needs; what is here is the same for all of them:
 * a reply on the medium's socket, the frame check sequence a chip
 * appends, and a private directory for the socket.
 *
 * Static inline: a test is one translation unit, and a test that uses
 * none of it is not warned for it.
 */

#ifndef DW1000_TESTS_EMULATION_STUB_H
#define DW1000_TESTS_EMULATION_STUB_H

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include "rsvc.h"

/* The wire protocol (port/emulation/README.md), copied rather than
 * included: <rsvc.h> exports the client API, while the framing a server
 * has to speak is described in port/emulation/README.md and written in
 * rsvc.c, which is not a header. A medium server is entitled to nothing
 * but the document, so a test standing in for one takes nothing else
 * either, and a change to the framing that skips the document breaks
 * these tests, which is the point. */
struct rsvc_inhdr {                     /* node -> server, 11 bytes */
    uint16_t type;
    uint64_t id;
    uint8_t  flags;
} __attribute__((packed));

struct rsvc_outhdr {                    /* server -> node, 12 bytes */
    uint16_t type;
    uint64_t id;
    int8_t   status;
    uint8_t  flags;
} __attribute__((packed));

#define RSVC_HDR_FLG_INCLUDE_NICKNAME   0x01
#define RSVC_HDR_FLG_INTERRUPT          0x02

/* One datagram from the medium on socket @p fd back to whoever sent the
 * request: the header and, if any, @p datalen bytes of payload. A reply
 * and an interrupt differ only by the id (0 for an interrupt) and the
 * flag. */
static inline void
stub_send(int fd, const struct sockaddr_un *peer, socklen_t peerlen,
	  uint16_t type, uint64_t id, int8_t status, uint8_t flags,
	  const void *data, size_t datalen)
{
    uint8_t buf[sizeof(struct rsvc_outhdr) + RSVC_DATA_MAXLEN];
    struct rsvc_outhdr hdr = {
	.type   = type,
	.id     = id,
	.status = status,
	.flags  = flags,
    };

    if (datalen > RSVC_DATA_MAXLEN) {
	fprintf(stderr, "stub: reply payload too big (%zu)\n", datalen);
	return;
    }

    memcpy(buf, &hdr, sizeof(hdr));
    if (datalen > 0)
	memcpy(buf + sizeof(hdr), data, datalen);

    if (sendto(fd, buf, sizeof(hdr) + datalen, 0,
	       (const struct sockaddr *)peer, peerlen) < 0)
	fprintf(stderr, "stub: sendto: %s\n", strerror(errno));
}

/* The CRC-16/CCITT the chip appends as a frame's FCS: the routine the
 * model uses to append one on transmit and check one on receive
 * (e_crc16_ccitt(), static in its osal.c), recomputed here so that a test
 * checks the bytes on the wire against the 802.15.4 FCS, not the port
 * agreeing with itself. A frame a test injects was never transmitted by
 * anything, so it has to carry one: without it the model reports a
 * receive error and the frame never reaches a callback. */
static inline uint16_t
crc16_ccitt(const uint8_t *src, size_t len)
{
    uint16_t seed = 0x0000;
    for (; len > 0; len--) {
	uint8_t e, f;

	e = seed ^ *src++;
	f = e ^ (e << 4);
	seed = (seed >> 8) ^ ((uint16_t)f << 8) ^
	       ((uint16_t)f << 3) ^ ((uint16_t)f >> 4);
    }
    return seed;
}

/* A fresh directory dw1000-@p name.XXXXXX under $TMPDIR (else /tmp), and
 * the path of the medium's socket in it: a directory of its own, so that
 * two runs at once cannot collide and the cleanup is one rmdir that fails
 * loudly if anything was left behind. */
static inline bool
make_socket_dir(const char *name, char *dir, size_t dirlen,
		char *sock, size_t socklen)
{
    const char *tmp = getenv("TMPDIR");

    if (tmp == NULL || tmp[0] == '\0')
	tmp = "/tmp";

    if ((size_t)snprintf(dir, dirlen, "%s/dw1000-%s.XXXXXX", tmp, name)
	>= dirlen)
	return false;
    if (mkdtemp(dir) == NULL)
	return false;
    if ((size_t)snprintf(sock, socklen, "%s/medium", dir) >= socklen)
	return false;

    return true;
}


/* The test outlived its alarm: say so the way every other failure is
 * said, on stdout, and leave with status 2. Neither printf() nor exit()
 * may be called from a signal handler. */
static inline void
on_alarm(int sig)
{
    static const char msg[] = "FAIL: timeout\n";

    (void)sig;
    if (write(STDOUT_FILENO, msg, sizeof(msg) - 1) < 0) { /* nothing to do */ }
    _exit(2);
}

#endif
