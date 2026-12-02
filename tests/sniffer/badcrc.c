/*
 * Copyright (c) 2026
 * Stephane D'Alu, Inria Chroma / Inria Agora, INSA Lyon, CITI Lab.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * A frame that fails its CRC reaches the sniffer's ring, against the
 * emulated chip: the driver, port/emulation and a medium thread that
 * delivers two frames, one good and one whose FCS has its last byte
 * inverted, as tests/emulation/smoke.c makes its damaged one.
 *
 * The driver's two callbacks call the ring's two producers exactly as
 * sniffer/app/unix/main.c's do (rx_ok: capture_put(), rx_bad_frame:
 * capture_put_bad()), and the ring reads the chip through a capture_ops
 * pair that goes through the driver. uwb_dw1000.c's own pair cannot be
 * linked here (it wants bitters and the Pi's GPIO and SPI devices), so
 * this test has its own thin one: dw1000_rx_read_frame_data() for the
 * bytes, and the arrival stamp, dw1000_rx_get_rmarker_time(), for the
 * metadata. The stamp is enough to show the metadata is read inside the
 * callback, which is what matters here; the rest of the metadata is
 * uwb_dw1000.c's and is syntax-checked, not run, on this host.
 *
 * Checked:
 *  - both frames reach the ring, in the order they were sent;
 *  - the good one carries no CAPTURE_F_BAD_FCS, and has the payload as
 *    sent and its own stamp;
 *  - the bad one carries CAPTURE_F_BAD_FCS and no ranging bit, its bytes
 *    are as sent (FCS included, the damaged last byte too) and its stamp
 *    is its own, so it was read inside the callback;
 *  - capture_stats(): captured 1, captured_bad 1;
 *  - the driver's rx_error ran for the bad frame as well (the chip error
 *    account is the application's, and is not replaced by this).
 */

#include <errno.h>
#include <inttypes.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "dw1000/dw1000.h"
#include "dw1000/emulation.h"
#include "dw1000/osal.h"
#include "rsvc.h"

#include "capture.h"

#include "../common/check.h"
#include "../emulation/stub.h"


/*----------------------------------------------------------------------*/
/* The medium: two frames, one per reception armed			*/
/*----------------------------------------------------------------------*/

#define PAYLOAD_LEN	20
#define FRAME_LEN	(PAYLOAD_LEN + DW1000_CRC_LENGTH)
#define NFRAMES		2
#define IRQ_TIMEOUT_MS	2000

#define STUB_CLOCK_START	0x0000010000000ull
#define STUB_CLOCK_STEP		63897600ull
#define STUB_SEED		0x5EEDF00Du

static const uint8_t payload[PAYLOAD_LEN] = {
    0x41, 0x88, 0x00, 0xcf, 0xbc, 0x01, 0x00, 0x02, 0x00, 0x2a,
    0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99,
};

struct stub {
    int      fd;
    char     path[sizeof(((struct sockaddr_un *)0)->sun_path)];

    /* What the medium sends, fixed before it starts: frame 0 is good,
     * frame 1 has the last byte of its FCS inverted. The stamps are the
     * ones it reports with each, so a test can tell whose reading it
     * got. Only the medium thread moves delivered, and the main thread
     * reads nothing else of it. */
    uint8_t  frame[NFRAMES][FRAME_LEN];
    uint64_t stamp[NFRAMES];
    unsigned delivered;
};

static void
stub_frames(struct stub *s)
{
    uint16_t fcs = crc16_ccitt(payload, PAYLOAD_LEN);

    for (unsigned i = 0; i < NFRAMES; i++) {
	memcpy(s->frame[i], payload, PAYLOAD_LEN);
	s->frame[i][PAYLOAD_LEN]     = (uint8_t)(fcs & 0xff);
	s->frame[i][PAYLOAD_LEN + 1] = (uint8_t)(fcs >> 8);
	s->stamp[i] = STUB_CLOCK_START + (i + 1) * STUB_CLOCK_STEP;
    }
    s->frame[1][FRAME_LEN - 1] ^= 0xFF;
}

/* RX_CONFIG: acknowledge, then deliver the next frame, if any is left. */
static void
stub_uwb_io(struct stub *s, const struct sockaddr_un *peer, socklen_t peerlen,
	    uint64_t id, const uint8_t *data, size_t paylen)
{
    struct dw1000_driver_iopkt in, out;

    memset(&in, 0, sizeof(in));
    memcpy(&in, data, paylen < sizeof(in) ? paylen : sizeof(in));

    if (in.type != DW1000_RSVC_RX_CONFIG) {
	fprintf(stderr, "stub: unexpected UWB packet type 0x%02x\n", in.type);
	stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, -1, 0, NULL, 0);
	return;
    }

    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, id, 0, 0, NULL, 0);
    if (s->delivered >= NFRAMES)
	return;

    memset(&out, 0, sizeof(out));
    out.type         = DW1000_RSVC_RX;
    out.rx.timestamp = s->stamp[s->delivered];
    memcpy(out.rx.frame, s->frame[s->delivered], FRAME_LEN);
    s->delivered++;
    stub_send(s->fd, peer, peerlen, RSVC_UWB_IO, 0, 0,
	      RSVC_HDR_FLG_INTERRUPT, &out,
	      offsetof(struct dw1000_driver_iopkt, rx.frame) + FRAME_LEN);
}

static void *
stub_medium(void *args)
{
    struct stub *s = args;
    bool running = true;

    while (running) {
	uint8_t buf[sizeof(struct rsvc_inhdr) +
		    RSVC_NICKNAME_MAXLEN + 1 + RSVC_DATA_MAXLEN];
	struct sockaddr_un peer;
	socklen_t peerlen = sizeof(peer);
	struct rsvc_inhdr hdr;
	uint8_t *data;
	size_t   paylen;
	ssize_t  n;

	n = recvfrom(s->fd, buf, sizeof(buf), 0,
		     (struct sockaddr *)&peer, &peerlen);
	if (n < 0) {
	    if (errno == EINTR)
		continue;
	    fprintf(stderr, "stub: recvfrom: %s\n", strerror(errno));
	    break;
	}
	if ((size_t)n < sizeof(hdr))
	    continue;

	memcpy(&hdr, buf, sizeof(hdr));
	data   = buf + sizeof(hdr);
	paylen = (size_t)n - sizeof(hdr);

	if (hdr.flags & RSVC_HDR_FLG_INCLUDE_NICKNAME) {
	    size_t nicklen = strnlen((char *)data, paylen);
	    if (nicklen < paylen)
		nicklen++;
	    data   += nicklen;
	    paylen -= nicklen;
	}

	switch (hdr.type) {
	case RSVC_OPEN:
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	    break;

	case RSVC_SEED_GET: {
	    uint32_t seed = STUB_SEED;
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0,
		      &seed, sizeof(seed));
	    break;
	}

	case RSVC_UWB_IO:
	    if (paylen < DW1000_DRIVER_PKT_HDRLEN) {
		stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, -1, 0,
			  NULL, 0);
		break;
	    }
	    stub_uwb_io(s, &peer, peerlen, hdr.id, data, paylen);
	    break;

	case RSVC_CLOSE:
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, 0, 0, NULL, 0);
	    running = false;
	    break;

	default:
	    stub_send(s->fd, &peer, peerlen, hdr.type, hdr.id, -1, 0, NULL, 0);
	    break;
	}
    }

    return NULL;
}


/*----------------------------------------------------------------------*/
/* The node: the driver's callbacks, as main.c wires them		*/
/*----------------------------------------------------------------------*/

static dw1000_t dw;

static struct {
    pthread_mutex_t lock;
    pthread_cond_t  wake;
    bool            irq;
    unsigned        rx_error;
    uint32_t        rx_error_status;
} evt = {
    .lock = PTHREAD_MUTEX_INITIALIZER,
    .wake = PTHREAD_COND_INITIALIZER,
};

/* The ring's way to the chip, through the driver. */
static void
read_frame_data(uint8_t *data, size_t length, size_t offset)
{
    dw1000_rx_read_frame_data(&dw, data, length, offset);
}

static int
read_meta(struct capture_meta *meta)
{
    memset(meta, 0, sizeof(*meta));
    meta->rx_time = dw1000_rx_get_rmarker_time(&dw);
    return 0;
}

static const struct capture_ops ops = {
    .read_frame_data = read_frame_data,
    .read_meta       = read_meta,
};

/* What main.c's _rx_ok() and _rx_bad_frame() do. */
static void
cb_rx_ok(dw1000_t *d, uint32_t status, size_t length, bool ranging)
{
    (void)d;
    (void)status;
    capture_put(length, ranging);
}

static void
cb_rx_bad_frame(dw1000_t *d, uint32_t status, size_t length)
{
    (void)d;
    (void)status;
    capture_put_bad(length);
}

static void
cb_rx_error(dw1000_t *d, uint32_t status)
{
    (void)d;
    evt.rx_error++;
    evt.rx_error_status = status;
}

/* The model calls this from its reader thread: it only says so. */
static void
line_cb(int line, void *args)
{
    (void)args;

    if (line != DW1000_IOLINE_IRQ)
	return;

    pthread_mutex_lock(&evt.lock);
    evt.irq = true;
    pthread_cond_signal(&evt.wake);
    pthread_mutex_unlock(&evt.lock);
}

/* Arm the receiver, wait for the interrupt, process the events (which
 * runs the callbacks). NULL, or what went wrong. */
static const char *
receive_one(void)
{
    struct timespec deadline;
    bool got;

    pthread_mutex_lock(&evt.lock);
    evt.irq = false;
    pthread_mutex_unlock(&evt.lock);

    if (dw1000_rx_start(&dw, DW1000_RX_IMMEDIATE) != 0)
	return "dw1000_rx_start did not start the reception";

    clock_gettime(CLOCK_REALTIME, &deadline);
    deadline.tv_sec += IRQ_TIMEOUT_MS / 1000;

    pthread_mutex_lock(&evt.lock);
    while (!evt.irq) {
	if (pthread_cond_timedwait(&evt.wake, &evt.lock, &deadline) != 0)
	    break;
    }
    got = evt.irq;
    evt.irq = false;
    pthread_mutex_unlock(&evt.lock);

    if (!got)
	return "no interrupt for the reception";
    dw1000_process_events(&dw);
    return NULL;
}


/*----------------------------------------------------------------------*/
/* The step								*/
/*----------------------------------------------------------------------*/

static const char *
step_good_then_bad(struct stub *s)
{
    struct capture_frame f;
    struct capture_stats st;
    const char *why;

    if (capture_init(&ops) != 0)
	return "capture_init failed";

    if ((why = receive_one()) != NULL)
	return REASON("good frame: %s", why);
    if ((why = receive_one()) != NULL)
	return REASON("bad frame: %s", why);

    st = capture_stats();
    if (st.captured != 1 || st.captured_bad != 1)
	return REASON("captured %" PRIu64 ", captured_bad %" PRIu64 ", want 1 and 1",
		      st.captured, st.captured_bad);

    /* The good one first */
    if (!capture_get(&f))
	return "the good frame never reached the ring";
    if (f.seq != 0)
	return REASON("the first frame is seq %u, want 0", f.seq);
    if (f.flags & CAPTURE_F_BAD_FCS)
	return "the good frame is flagged CAPTURE_F_BAD_FCS";
    if (!(f.flags & CAPTURE_F_METADATA))
	return "the good frame has no metadata";
    if (f.length != FRAME_LEN || f.reported != FRAME_LEN)
	return REASON("good frame length %zu/%zu, want %d",
		      f.length, f.reported, FRAME_LEN);
    if (memcmp(f.data, s->frame[0], FRAME_LEN) != 0)
	return "the good frame's bytes are not the ones sent";
    if (f.meta.rx_time != s->stamp[0])
	return REASON("good frame's rx_time 0x%010" PRIx64 ", sent 0x%010"
		      PRIx64, f.meta.rx_time, s->stamp[0]);

    /* Then the bad one */
    if (!capture_get(&f))
	return "the bad frame never reached the ring";
    if (f.seq != 1)
	return REASON("the second frame is seq %u, want 1", f.seq);
    if (!(f.flags & CAPTURE_F_BAD_FCS))
	return "the bad frame is not flagged CAPTURE_F_BAD_FCS";
    if (f.flags & CAPTURE_F_RANGING)
	return "the bad frame carries the ranging bit";
    if (!(f.flags & CAPTURE_F_METADATA))
	return "the bad frame has no metadata";
    if (f.length != FRAME_LEN || f.reported != FRAME_LEN)
	return REASON("bad frame length %zu/%zu, want %d",
		      f.length, f.reported, FRAME_LEN);
    if (memcmp(f.data, s->frame[1], FRAME_LEN) != 0)
	return "the bad frame's bytes are not the ones sent, FCS included";
    if (memcmp(f.data, payload, PAYLOAD_LEN) != 0)
	return "the bad frame's payload is not the one sent";
    if (f.data[FRAME_LEN - 1] == s->frame[0][FRAME_LEN - 1])
	return "the bad frame's FCS is the good one";
    if (f.meta.rx_time != s->stamp[1])
	return REASON("bad frame's rx_time 0x%010" PRIx64 ", sent 0x%010"
		      PRIx64, f.meta.rx_time, s->stamp[1]);

    if (capture_get(&f))
	return "a third frame is in the ring";

    if (evt.rx_error != 1 ||
	!(evt.rx_error_status & DW1000_FLG_SYS_STATUS_RXFCE))
	return REASON("rx_error ran %u times, status 0x%08" PRIx32
		      "; want once, with RXFCE", evt.rx_error,
		      evt.rx_error_status);

    return NULL;
}


/*----------------------------------------------------------------------*/
/* Plumbing								*/
/*----------------------------------------------------------------------*/

static bool
stub_start(struct stub *s, const char *path, pthread_t *thread)
{
    struct sockaddr_un addr;

    memset(s, 0, sizeof(*s));
    s->fd = -1;
    stub_frames(s);

    if ((size_t)snprintf(s->path, sizeof(s->path), "%s", path) >=
	sizeof(s->path))
	return false;

    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    memcpy(addr.sun_path, s->path, strlen(s->path));

    if ((s->fd = socket(AF_UNIX, SOCK_DGRAM, 0)) < 0)
	return false;
    if (bind(s->fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
	return false;

    return pthread_create(thread, NULL, stub_medium, s) == 0;
}

int
main(void)
{
    char dir[128];
    char sockpath[sizeof(((struct sockaddr_un *)0)->sun_path)];
    struct stub  stub;
    pthread_t    stub_thread;
    rsvc_t      *rsvc;
    struct dw1000_emulation *emulation;
    uint32_t     seed;
    size_t       seedlen = sizeof(seed);
    struct stat  st;

    static struct dw1000_ioline ioline_irq   = { .line = DW1000_IOLINE_IRQ };
    static struct dw1000_ioline ioline_reset = { .line = DW1000_IOLINE_RESET };
    static dw1000_spi_driver_t spi;

    /* Single buffered, no automatic re-enable: the model emulates
     * neither, and the test arms each reception itself. The three
     * callbacks are the ones the sniffer registers. */
    static dw1000_config_t config = {
	.spi              = &spi,
	.irq              = &ioline_irq,
	.reset            = &ioline_reset,
	.wakeup           = NULL,
	.leds             = 0,
	.lde_loading      = 1,
	.dblbuff          = 0,
	.rxauto           = 0,
	.tx_antenna_delay = 16436,
	.rx_antenna_delay = 16436,
	.cb.rx_ok         = cb_rx_ok,
	.cb.rx_bad_frame  = cb_rx_bad_frame,
	.cb.rx_error      = cb_rx_error,
    };

    struct dw1000_radio radio = {
	.channel  = 5,
	.prf      = DW1000_PRF_64MHZ,
	.rx_pac   = DW1000_PAC8,
	.tx_plen  = DW1000_PLEN_128,
	.tx_pcode = 10,
	.rx_pcode = 10,
	.bitrate  = DW1000_BITRATE_6800KBPS,
	.tx_power = DW1000_TX_POWER_AUTO,
	.proprietary.sfd = 0,
    };

    setvbuf(stdout, NULL, _IOLBF, 0);
    signal(SIGALRM, on_alarm);
    alarm(20);

    if (!make_socket_dir("badcrc", dir, sizeof(dir), sockpath,
			 sizeof(sockpath))) {
	fprintf(stderr, "badcrc: cannot make a socket directory\n");
	return 1;
    }
    if (!stub_start(&stub, sockpath, &stub_thread)) {
	fprintf(stderr, "badcrc: cannot start the stub medium: %s\n",
		strerror(errno));
	return 1;
    }
    if ((rsvc = rsvc_open(sockpath, (char *)"badcrc", NULL)) == NULL) {
	fprintf(stderr, "badcrc: rsvc_open failed\n");
	return 1;
    }

    emulation = dw1000_emulation_create(rsvc, line_cb, NULL);
    ioline_irq.emulation   = emulation;
    ioline_reset.emulation = emulation;
    spi.emulation          = emulation;

    if (rsvc_o(rsvc, RSVC_SEED_GET, &seed, &seedlen) < 0) {
	fprintf(stderr, "badcrc: RSVC_SEED_GET failed\n");
	return 1;
    }

    dw1000_init(&dw, &config);
    dw1000_hardreset(&dw);
    if (dw1000_initialise(&dw) != 0) {
	fprintf(stderr, "badcrc: dw1000_initialise failed\n");
	return 1;
    }
    if (dw1000_configure(&dw, &radio) != 0) {
	fprintf(stderr, "badcrc: dw1000_configure failed\n");
	return 1;
    }

    step("a good frame and a bad-FCS frame reach the ring, in order",
	 step_good_then_bad(&stub));

    dw1000_txrx_off(&dw);
    rsvc_close(rsvc);
    pthread_join(stub_thread, NULL);
    dw1000_emulation_stop(emulation);
    dw1000_emulation_destroy(emulation);
    rsvc_free(rsvc);
    close(stub.fd);

    unlink(sockpath);
    step("cleanup", (rmdir(dir) == 0 && stat(dir, &st) < 0 && errno == ENOENT)
		    ? NULL
		    : REASON("the socket directory %s is still there", dir));

    return failures == 0 ? 0 : 1;
}

/*
 * Local Variables:
 * c-basic-offset: 4
 * End:
 */
