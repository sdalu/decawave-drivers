# Design of the UWB sniffer

Why the sniffer is shaped the way it is: the ring, the wire format, where
the metadata is read, which files are portable and which are not, and
what is deliberately left out. For building and running it, read
[`README.md`](README.md). The code this describes lives beside this
file, in `app/unix/`.

Code is pointed at by the name of a function or a rule rather than by a
line number: a line number into a file this document does not own goes
stale when that file changes, with nobody touching this one.

## Why a ring, not a slot

Frames are held in a ring (`capture.c`, sixteen entries) rather than in
one slot, put there by the callback that received them and taken out by
a second thread that forwards them.

The design is `probe/src/exchange.c`'s: a monotonic count of frames
captured, the slot being that count modulo the ring's depth, and a
producer that never refuses. The sniffer's reason for wanting it is not
probe's (probe has gaps between waits in which a peer's answer could be
discarded); it is
that forwarding costs far more than receiving, and costs an amount
nobody bounds. `eth_send()` is a blocking `sendmsg(2)`,
`pcapng_write()` a `write(2)` to a file or a pipe whose reader may
stall, and a dissector runs whatever code its author wrote. Neither
can be allowed to delay the next read-out off the chip.

So the program runs two threads on the frames, and the ring is what lies
between them; a third, the logger, owns stderr ("stderr goes through a
logger thread", below). The rejected alternative, one thread that
forwards each frame as it reads it, stalls the radio for as long as the
slowest output; with the ring, a slow output is absorbed by the ring
instead.

| Thread | Priority | Runs | Touches |
| --- | --- | --- | --- |
| reader (the main thread) | `SCHED_FIFO`, from `bitters_reduced_latency()` | `poll(2)` on the interrupt, `drain_events()`, the `rx_ok`, `rx_bad_frame` and `rx_error` callbacks, `capture_put()`, `capture_put_bad()` | the chip, bitters, the ring's producer half |
| forwarder (`_forwarder()` in `main.c`, around `forward_run()` in `forward.c`) | `SCHED_OTHER`, set by itself at its start | `capture_wait()`, `capture_get()`, `forward_frame()`: the dissectors and the sinks | the ring's consumer half, the dissectors, the outputs; never the driver or bitters |
| logger (`_logger()` in `log.c`) | `SCHED_OTHER`, set by itself at its start | `write(2)` of each queued line | the log ring's consumer half, stderr |

The forwarder is created after all the setup, with the process already
real-time and its memory locked, so it starts at the reader's priority
and lowers itself first thing; a failure to lower is a warning, not a
reason to stop. bitters' own GPIO IRQ thread stays unused: the reader
polls the interrupt's file descriptor itself.

The ring's synchronisation lives in `capture.c` and nowhere else. One
mutex guards the sequence counters, the stats, the chip loss count and
the counts the forwarder publishes (see the receive loop below);
one condition variable is what the forwarder sleeps on, signalled by
each frame published and by `capture_finish()`. `capture_put()` takes
the mutex twice, to claim a slot and to publish it, and does the
read-out from the chip between the two, without it. That is safe
because of one invariant, stated where it is enforced: the forwarder
copies only frames whose sequence is between the oldest still whole
and the newest published, and the oldest counts the claimed slot as
already written over. The slot being filled is therefore never one the
forwarder may copy. `capture_get()` copies a frame out under the mutex,
and `capture_stats()` hands back a snapshot copied under it, never a
pointer into live state.

The producer never waits for the consumer. A full ring drops its oldest
entry and counts it; it does not hold the callback until the forwarder
catches up, which would turn a slow output back into a chip overrun.
The only wait the reader can meet is the mutex, held by the forwarder
for one frame's copy at most, and the mutex inherits priority, so a
forwarder preempted while holding it is run at the reader's priority
until it lets go.

How a capture count picks a slot, and what an overrun does to it
(`_put()` and `_book_overrun()` in `capture.c`):

```text
 n = frames published (rx_frame_seq); frame n lives in slot n mod 16

 slot     0    1    2    3    4          14   15
       ┌────┬────┬────┬────┬────┬─────┬────┬────┐
 frame │ 16 │ 17 │ 18 │  3 │  4 │ ... │ 14 │ 15 │
       └────┴────┴────┴────┴────┴─────┴────┴────┘
                         ▴
                         │  consumer: rx_read_upto = 3, oldest unconsumed
                         │  producer: rx_frame_seq = 19, 19 mod 16 = 3

 capture_put() of frame 19 claims slot 3 under the lock, and
 _book_overrun() finds oldest = 20 - 16 = 4, past rx_read_upto:
 overrun += 1, rx_read_upto = 4. The read-out then fills slot 3
 without the lock; the next capture_get() takes frame 4.
```

The ring's sequence counters and every count in `capture_stats()` are
64 bits, so the arithmetic that books an overrun cannot wrap on a 32-bit
host. The wire header keeps its 32-bit fields: `seq` takes the low 32
bits of the count, and the two loss counts saturate at 32 bits.

The depth of sixteen is measured rather than guessed. `capture_stats()`
reports `high_water`, the deepest the ring was ever seen to be (at most
sixteen), alongside `overrun`, the count of frames the ring lost by
wrapping over them unread. A run whose mark stays low has room to
spare. A run whose mark reaches sixteen has a dissector or an output too
slow for the traffic, and `overrun` then says how many frames that
cost. Sixteen is chosen to absorb a stall on the forwarding side, not
tuned to a measured worst case, and is deeper than probe's four because
the two rings absorb different things: probe covers the one or two
frames a two-node exchange makes in a gap, this covers however many
frames arrive while the forwarder is inside a dissector, `sendmsg(2)` or
`write(2)`, with every frame on the channel wanted.

## Why the read-out is in the callback, and the output is not

Under double buffering (the default; `--no-dblbuff` falls back to
single buffering) the driver re-enables the receiver in the good-frame
path *before* calling `rx_ok`, and toggles the host-side buffer pointer
the moment `rx_ok` returns. Two obligations follow, and they are the
whole shape of `capture_put()`: the callback must not re-enable the
receiver itself, since the driver already has; and everything the frame
is wanted for must be read out before the callback returns, because
`RX_BUFFER` swings with the pointer, and so, in double-buffered mode, do
`RX_TIME`, `RX_FQUAL`, `RX_TTCKI` and `RX_TTCKO`.

"Everything the frame is wanted for" means the payload and also the
metadata below, which is why `capture_ops::read_meta`
exists as a second, separate read-out rather than being folded into
`read_frame_data()`: a run that wants the highest frame rate can leave
it out (`--no-metadata`) and spend no time on registers nobody asked
for.

The output is the opposite case: `eth_send()` and `pcapng_write()` are
blocking calls into the kernel, and doing either inside `rx_ok` would
hold the callback open across that call while the next frame is already
landing in the other buffer. So the callback does only the read-outs and
returns; the forwarding thread takes frames out of the ring, outside the
callback and on a thread of its own, where a blocking call costs the
forwarding path time and nothing else.

```text
        DW1000, double buffered receiver
                  │
                  │  rx_ok(status, length, ranging)
                  ▾
        ┌───────────────────┐
        │   capture_put()   │
        └───────────────────┘  reader thread, inside the callback;
                                   never waits for the forwarder
                  │
                  ▾
        ┌───────────────────┐
        │    rx_ring[16]    │
        └───────────────────┘  capture.c
                  │
                  │  capture_wait(), capture_get(), oldest first
                  ▾
        ┌───────────────────┐
        │ forward_run()     │
        └─────────┬─────────┘  forwarder thread, normal priority
                  │  forward_frame(), forward.c
                  │
            ┌─────┴──────┐
            ▾            ▾
      wire_encode() pcapng_write()
            │            │
            ▾            ▾
       eth_send()   file / stdout
```

## The wire format, and why it looks like that

An ethernet payload that is the captured frame and nothing else loses
four things. A frame shorter than 46 bytes cannot be
recovered at all, because the NIC pads to `ETH_ZLEN` and nothing says
where the frame actually stopped, which on 802.15.4-shaped traffic is
most of the short frames. A frame the ring had to truncate goes out
looking whole. There is nowhere to put what the chip knew about the
frame. And nothing numbers the frames, so a receiver cannot see the gap
an overrun left.

So captured frames carry a fixed 32-byte header ahead of them,
little endian, with the magic `UWBS`, a version byte (`WIRE_VERSION`,
3), and an optional 40-byte metadata block after it (the header comment
of `wire.h` is the offset, size and field table, flag bits included;
`wire_encode()` in `wire.c` is the encoder, one field at a time). Two
choices in it are deliberate rather than obvious.

It is written byte by byte, never by writing a packed struct straight
into the buffer. A struct can say one thing on the sender and another
on the receiver:
padding, alignment and byte order are all the compiler's to choose, and
a wire format is exactly what must not depend on them.

The two power estimates are milli-dBm integers, not the doubles the
driver itself reports them as. A receiver on the other end would have
to share this program's NaN and infinity conventions to make sense of a
float; an integer sentinel (`CAPTURE_POWER_NONE`, distinguishing "no
usable estimate" from a genuine reading of zero) needs no such
agreement.

The flags word carries one bit for a frame that failed its CRC. A
receiver that did not know the bit would take such a frame for a good
one, so the bit belongs to the version: a reader of version 3 knows it,
and refuses any other version rather than showing a bad frame as good.

Nothing about this format is a one-way door. The magic is what lets a
receiver tell this stream from other traffic, and the version byte is
what lets a field be added later without the magic having to change. A
receiver reads one version and refuses any other: `uwbs.lua` shows the
magic, the version and the header length of a header it does not read,
raises an expert warning naming both versions, and decodes nothing else.
There is no reader for an older version, and no raw mode that sends the
frame without the header: before 1.0 the one current format is the only
one.

## Where the metadata is read, and why

Per-frame metadata (the RMARKER arrival timestamp, the two power
estimates, the transmitter's clock offset and interval, the carrier
integrator raw and converted, the first-path index and the two noise
figures) is read inside the `rx_ok` callback,
through `capture_ops::read_meta`, and carried alongside the frame in
`struct capture_meta`.

It has to be read there or not at all. `RX_TIME`, `RX_FQUAL`,
`RX_TTCKI` and `RX_TTCKO` all swing with the double buffer pointer,
which the driver toggles the moment the callback returns
(`hw/drivers/dw1000/README.md`, "Double buffered receive"; the same
note is in `capture.h` and in `app/unix/uwb_dw1000.c`'s `_read_meta()`).
Without it the sniffer could say what a frame contained and nothing
about how it arrived. It is on by default, and its cost is in
`README.md`; `--no-metadata` buys that back for a run that wants the
highest frame rate instead, and the frame then carries no
`CAPTURE_F_METADATA` rather than a block of zeroes a consumer could
mistake for a reading. A read-out that returns -1, having met a state
the driver's contract rules out, ends the same way: the frame carries
no `CAPTURE_F_METADATA`, and `capture_failed()` turns true and stays
true until `capture_init()` (`capture.h`).

Two things this program could report and deliberately does not.
`dw1000_rx_power_correction()` is not applied before reporting: it maps
the raw estimate onto UM §4.7 fig 22's curve, and applying it here
would leave a consumer with no way back to what the chip actually said.
Reporting is this program's job; the curve is the consumer's to apply.
The carrier integrator is not even in the swinging set: double
buffered, only the driver's sample of it is this frame's, and with
`RXAUTR` set the chip clears it before anything can read it.

So `RXAUTR` is always off (`.rxauto = 0` in `uwb_dw1000.c`, as in
`probe/app/unix/main.c`), with no option, and the driver keeps the
receiver on (`rx_keep_on`). With `RXAUTR` on, the chip re-enables the
receiver before the host sees a failed reception, so frames are lost
that no counter shows, and the integrator reads 0. With it off, every
frame not received is a counted receive error: measured, the gaps in the
sequence numbers equal the `RXRFSL` count. `DW1000.md` holds
both chip facts ("RXAUTR loses frames the host never sees fail", "RXAUTR
clears the carrier integrator before a host can read it"). With it off
the driver converts the integrator, except for a frame reported with
both receive buffers held, whose integrator the newer frame overwrote:
the driver then gives NAN. `_read_meta` (`uwb_dw1000.c`) records that
frame's drift as unknown, `CAPTURE_DRIFT_NONE` (`WIRE_DRIFT_NONE` on
the wire, INT32_MIN, as for the powers), and the run goes on. The
driver's other values for that frame are unknown too: an integrator
and a `max_noise` of 0, both powers `CAPTURE_POWER_NONE`. It is sent
converted as well as raw because the conversion needs the channel and
the bitrate, which a reader of the capture does not have.

And the clock drift is not reported as the ratio
`dw1000_rx_get_clock_drift()` returns: that is a double whose zero
means both "no drift" and "no reading yet" (`RX_TTCKI` reads 0 before
the first frame is demodulated), so the offset and the interval are
carried separately instead, and dividing is left to whoever reads the
capture.

## Eight portable files, three Pi-only ones

`capture.c` reaches the chip only through `struct capture_ops`, a pair
of function pointers, rather than calling `uwb_read_frame_data()`
directly. That seam is what makes `capture.c`, `wire.c`, `pcapng.c`,
`dissect.c` and `forward.c` buildable and testable with no chip and no
Linux: none of the five calls into the driver, into bitters, or onto an
`AF_PACKET` socket. They do reach `<dw1000/dw1000.h>`, by way of
`capture.h`, for `DW1000_FRAME_MAXSIZE` and nothing else, which is why
`tests/tests-sniffer.sh` passes the driver's include directory and the
emulation port's while linking no driver source file into the tests of those five. `drain.h`,
the receive loop's bounded drain, is a header and is portable for the
same reason. `log.c`, the logger thread, needs nothing but POSIX
threads. `eth_addr.c` is the seventh (below). `cmdline.c` is the eighth:
it needs only `libpopt`, so `tests/tests-sniffer.sh` builds it where
that is installed and says so where it is not.

The tests, one per concern: `tests/sniffer/capture.c` drives the ring
and the wire encoder with its own fake `capture_ops` pair;
`tests/sniffer/ring.c` runs the ring across two threads, a producer with
a fake chip against a slow and a fast consumer, and is the one worth
building with `-fsanitize=thread`; `tests/sniffer/pcapng.c` drives the
pcapng writer with frames built by hand; `tests/sniffer/dissect.c`
drives the dissector registry and loads the shared objects it builds for
the purpose; `tests/sniffer/forward.c` drives the forwarding policy and
the forwarding thread's loop with fake sinks that record their calls;
`tests/sniffer/log.c` drives the logger against a stderr that is a pipe
it fills, and is worth building with `-fsanitize=thread` too;
`tests/sniffer/drain.c` drives the bounded drain against stubs for the
chip; `tests/sniffer/badcrc.c` links the driver and the emulation port and
runs the ring against the emulated chip; `tests/sniffer/ieee802154.c`
drives the reference dissector's header parse on hand-built frames;
`tests/sniffer/cmdline.c` drives the real option parser;
`tests/sniffer/eth_addr.c` drives `eth_parse_addr()`. Each is run by `tests/tests-sniffer.sh`, itself run by `make tests`'s
`tests-sniffer` target (the `tests` and `tests-sniffer` rules in the
`Makefile`). The sniffer's logic (the ring, its overrun accounting, its
truncation, the wire encoding, the pcapng block layout) is reachable
from tests; `tests/tests-emulation.sh` buys the driver the same thing,
and `tests/probe/format.c` the probe's line format, for the same reason.

`eth_addr.c` holds `eth_parse_addr()`, apart from `eth.c` so that
`tests/sniffer/eth_addr.c` can build it: it accepts six two-digit hex
fields separated by `:` and nothing else.

The other three translation units (`main.c`, `eth.c`,
`app/unix/uwb_dw1000.c`) build only on Linux, and only make sense on a
Pi: `eth.c` wants `AF_PACKET` and Linux's `struct ifreq`, and
`app/unix/uwb_dw1000.c` and `main.c` want bitters and the Linux GPIO and
SPI character devices. `sh sniffer/app/unix/build.sh -n` shows the real
compiler invocation; only a Raspberry Pi can run it for real.

`forward.c` holds the forwarding policy and is portable for the same
reason: it sees the outputs only as `struct forward_sink`, a context
pointer with a `write` and a `close` function. `main.c` builds the sinks
(the `-v` line, the pcapng file, the ethernet link, in that order, each
only when the command line asks for it) and hands the array to
`forward_frame()`, which runs the dissectors, drops a frame the filter
refuses before any sink sees it, passes the dissector's line to each sink,
and calls every sink even when an earlier one failed. The `-v` line is a
sink, not a callback, so that `forward.c` names nothing of `main.c`'s
reporting. The options it needs (filter on or off, whether a line is
wanted) arrive in a `struct forward_opts`, never from the global config.

## When an output fails

The reception account is the run's product, so a dead output ends the
run cleanly instead of killing it. `SIGPIPE` is ignored, which turns a
closed pipe into `EPIPE` from `write(2)`, reported by the sink. The
policy lives in `forward.c` so the host tests reach it: each sink is open
or failed; on a sink's first write failure `forward_frame()` marks it
failed and closes it, and a failed sink is never written again, so a dead
output costs one warning and not one per frame. `forward_frame()` returns
one of four outcomes, `FORWARD_FILTERED`, `FORWARD_DELIVERED` (every
sink open at the call wrote it), `FORWARD_DROPPED` (no sink failed, but an
open output dropped it) or `FORWARD_NOT_DELIVERED` (a sink failed on it),
and `--count` counts delivered frames only, so a count means frames that
reached their outputs. A sink's `write` returns 0 for written,
`FORWARD_SINK_DROPPED` for a frame it let pass without failing, and a
negative value for a failure; `forward.c` keeps each sink's written and
dropped counts. The `-v` line is a sink flagged
as not an output: it cannot fail and does not keep a run alive.
`forward_outputs_open()` says how many outputs are left, and
`forward_run()` ends the run, with one warning, when it reaches zero. The ethernet sink
treats `ENOBUFS`, `EAGAIN` and `EINTR` as a busy link, not a failure: the
frame is dropped (`FORWARD_SINK_DROPPED`), counted for that sink and not
as delivered, and the sink stays open.
After the account is printed, `main()` returns `EXIT_ERROR` when any
sink failed or `forward_close()` failed, so a script can tell a capture
that lost an output from a clean one.

## Two loss accounts, kept separate

A run reports two counts of lost frames, not one, because they are
fixed by different things.

| Count | Kept in | What it means |
| --- | --- | --- |
| ring overrun | `capture_stats().overrun` | the forwarder (dissectors and outputs) fell behind the radio by more than the ring holds: the ring wrapped over frames not yet taken |
| chip overrun (`RXOVRR`) | `capture_stats().lost_chip`, and `uwb_rx_errors()->overrun` | the reader fell behind the *chip*: both buffers were still held when a third frame arrived, so the chip dropped it |
| the rest of the receive errors (`phy`, `fcs`, `sync`, `lde`, `sfd_timeout`, `rejected`) | `uwb_rx_errors()` | a frame never decoded at all; a link problem, not a host-speed one. `fcs` is the exception: that frame was decoded and is in the ring too (below), and `rx_error` counts it as well |
| `unexplained` | `uwb_rx_errors()->unexplained` | a status word matching none of the bits above; a run where this is not zero is a run to go and look at the driver for |

Where along a frame's path each count of the account is taken:

```text
 air
  │  never decoded: chip error phy, sync, lde, sfd-timeout, rejected
  ▾
 DW1000, two receive buffers
  │  both held when a third frame lands: chip error overrun (RXOVRR),
  │  and lost_chip, stamped on the next frame captured
  │  CRC failed: chip error fcs, and the frame goes on, flagged
  ▾
 reader: capture_put(), capture_put_bad()
  │  captured, or captured bad
  │  after --count or no output left: captured after the stop, not stored
  ▾
 ring, 16 slots
  │  a put over an unconsumed slot: ring loss (overrun), booked here
  ▾
 forwarder: capture_get()
  │  taken from the ring
  ▾
 dissect filter, with --dissect-filter only
  │  refused: filter dropped
  ▾
 sinks, in order: -v line, pcapng, ethernet
  │  ethernet ENOBUFS, EAGAIN or EINTR: dropped (link busy)
  │  a write that fails: that output FAILED, closed
  ▾
 delivered: every open output wrote it
```

The two overruns measure two different threads. A
ring loss is the forwarder too slow to *forward*: a dissector, the
pcapng reader or the ethernet link. A chip overrun is the reader too
slow to *read out*, which a slow output cannot cause, since the
reader never waits for one. A sniffer that folded them into one count
would be asking to be trusted about the frames it did not report
without saying why they went missing.

Both counts ride on each frame, stamped where they are accounted. The
chip's is stamped at capture time: `_rx_error()` calls
`capture_note_chip_loss()` when `RXOVRR` is set, and `capture_put()`
stamps the running total on the frame (`capture_frame.lost_chip`). The
ring's is booked by the producer as it writes over an unread frame, so
the account is current while the forwarder is stuck in a write, and
stamped at get time: `capture_get()` stamps the running total on the
frame it hands back (`capture_frame.lost_ring`). Either field steps between two frames
exactly where frames were lost between them, so a receiver sees which
frame a loss preceded. `wire_encode()` and the sinks read both from the
frame; nothing on the forwarding side reads a counter of its own.

Classifying the receive-error status word (`app/unix/uwb_dw1000.c`'s
`_rx_error()`) is what makes the second half of this table possible at
all.

## pcapng, not classic pcap

`-w FILE` (`-w -` for stdout) writes captured frames locally as pcapng
instead of, or as well as, sending them over ethernet. The ethernet
frame is one no dissector understands; pcapng is what wireshark and `tcpdump -r` read with no
plugin needed.

pcapng, not classic pcap, because classic pcap has no per-packet option
space, and the metadata above would have had nowhere to go. In pcapng
it rides in each Enhanced Packet Block's `opt_comment` (option code 1),
which wireshark shows as the packet's comment (`pcapng.c`'s
`format_meta_comment()` is the one line it formats).

That line is rounded and partial, so every packet carries a second
`opt_comment`, last: `uwbs:` and the UWBS header `wire_encode()` writes,
as lowercase hex (`PCAPNG_UWBS_PREFIX` in `pcapng.h`). It is written for
every frame, with metadata or without, because the header's own flag says
which. The rejected alternative, a binary custom option (code 2989),
needs an IANA Private Enterprise Number and a tool that knows it, and
tools drop what they do not know; every tool keeps a comment. The
readable comment stays first, so the link type and what wireshark shows
are unchanged. And the header is one format decoded one way: the ethernet
stream and a saved file share the layout of `wire.h` and one encoder.

The link type this writer declares is 195
(`LINKTYPE_IEEE802_15_4_WITH_FCS`), not 230 (the `_NOFCS` variant),
because the frame the driver reports, and this program forwards, includes
the CRC: nothing here strips it, matching `capture.h`'s note that a
sniffer forwards the frame whole. `if_tsresol` is written as 9
(`write_idb()` in `pcapng.c`), because the timestamps this writer gives
every packet
are nanoseconds and pcapng's own default resolution is microseconds;
leaving it unstated would silently understate the precision actually
written.

The packet timestamp is the chip's `rx_time`, not the host's read-out
instant (`frame_timestamp()` in `pcapng.c`). The host clock
(`frame->wall`, `CLOCK_REALTIME` at the start of the receive callback)
carries the scheduling jitter of that start, while the
chip's stamp is exact to 1/(128 * 499.2 MHz), about 15.65 ps; the gaps
between frames are what a reader of the file measures. The chip's
counter is 40 bits (it wraps every 17.2 s) and has no calendar, so the
timestamp is an anchor frame's host time plus the chip time since it,
unwrapped by taking the number of wraps that lands closest to the host
clock's own delta. The anchor is renewed on a frame that

- comes more than 1 s after the previous frame by the host clock: with
  several wraps possible the closest one is no longer a safe pick, so a
  gap that long is where the wrap count becomes ambiguous;
- derives a time more than 2 ms from its own host time: the receiver
  chip's clock and this host's clock differ by a few tens of ppm, which is 2 ms
  after about a minute or two, and a stepped host clock shows the same
  way, so the bound keeps the file near the real time while the
  intervals inside one anchor stay the chip's;
- falls more than 1e14 ns from the anchor: a bound on the conversion's
  64-bit arithmetic, not on the clocks.

A renewal can move the time backwards (a chip clock faster than this
host's runs ahead of the host clock until the 2 ms bound is hit),
so a timestamp not after the previous one in the file is written as the
previous plus 1 ns, and the anchor is kept as computed: no packet is
stamped earlier than the one before it.

A frame without metadata has no chip time: it takes the host time and
drops the anchor, since the next frame cannot be placed against it. Units
become nanoseconds as `units * 625 / 39936` (the exact ratio, rounded to
nearest), integer throughout: the product stays far below 2^63 for any
span the bounds allow, where `units * 1e9 / 63897600000` would overflow
at 2^33 units (0.13 s of chip time).

Because `-w` gives the capture somewhere to go, `<dst_macaddr>` is
optional rather than required (`cmdline.c`'s destination check, and the
`dst_valid` flag `main.c` reads before opening a socket at all). So
`uwb-sniffer -w - | wireshark -k -i -` runs on one host and opens no
ethernet socket.

The writer emits exactly the three block types the pcapng
specification (IETF draft-ietf-opsawg-pcapng) describes
(Section Header, Interface Description, Enhanced Packet), in the host's
own byte order, and nothing else; `pcapng.c`'s own header comment names
this explicitly, and it is what keeps the second half of `tests-sniffer`
provable with no chip. A file, and one packet's options in the order
`write_epb()` writes them:

```text
 file:  SHB | IDB | EPB | EPB | EPB | ...

 SHB   byte-order magic, version 1.0, section length unknown
       shb_userappl (4): "uwb-sniffer <version>"
 IDB   link type 195, snaplen DW1000_FRAME_MAXSIZE
       if_tsresol (9): 9, nanoseconds
 EPB   interface 0, timestamp (ns), captured len, original len, frame
       options, in this order:
         epb_flags (2): bit 24, CRC error    a bad-FCS frame only
         opt_comment (1): the readable line  when it has any part
         opt_comment (1): "uwbs:" + hex      every frame
         opt_endofopt (0)
```

## stdout carries capture data, and nothing else

Every informational line this program prints (`-v`'s per-frame line,
the reception account, every warning, the boot-time `raspi-gpio` hint,
the tcpdump hint) goes to stderr, never stdout; `config.h`'s `INFO` and
`WARN` macros are both defined that way. That would be harmless if the
only thing this program produced were ethernet frames; it is not
harmless with `-w -`, where stdout *is* the pcapng stream, and one line
of English in the middle of it makes the file unreadable from that byte
on. This is the convention `tcpdump(1)` has always followed, for the
same reason. The one exception is `-V`'s version line, which is printed
and the process exits before any capture file is opened, so it can
never land inside one.

## stderr goes through a logger thread

The reader must never wait on stderr. A pipe nobody reads, or a
terminal under Ctrl-S, blocks a `write(2)` to stderr. If the reader
blocked there (on a loss warning, a `--stats` account, or behind the
forwarder's `-v` line holding the stdio lock), it would stop draining
the chip, which then overruns, and a second Ctrl-C would never reach
`_exit()`.

So while the threads run, one thread writes stderr: the logger
(`log.c`). `INFO` and `WARN` call `log_line()`, which formats the line
into a stack buffer, copies it into a ring slot under `log_lock`, and
returns. It never waits for room.

```text
 reader ────┐
 forwarder ─┼─▶ log_line() ─▶ ring of LOG_RING_LINES ─▶ logger ─▶ stderr
 logger ────┘   full: drop    slots of LOG_LINE_MAX     write(2),
                and count                               may block
```

| Case | What happens |
|---|---|
| ring full | the line is dropped and counted (`log_dropped()`) |
| lines dropped | the logger writes `N log line(s) dropped` where they would have been |
| line longer than `LOG_LINE_MAX` | cut, ending in `[...]` (`LOG_TRUNC_MARK`) |
| before `log_start()`, after `log_stop()` | `log_line()` writes stderr directly |
| `DIE` | `log_stop(LOG_DIE_MS)`, 1 s for the queued lines, then writes stderr directly and exits with `EXIT_ERROR` |

`log_lock` inherits priority, as the ring's lock does, and is held for
one line's copy. The logger frees a slot only once it is written, so
the ring holds `LOG_RING_LINES` lines whatever the logger is doing. It
runs at `SCHED_OTHER`, like the forwarder; failing to lower its
priority is a warning. It is created with `SIGINT` and `SIGTERM`
blocked, just before the forwarder, so that signals still reach the
reader.

The stop, in `main()`:

| End | Sequence |
|---|---|
| finished | join the forwarder, the account, close the outputs, `log_stop(5000)`, exit |
| abandoned | the account through `log_line()`, `log_stop(1000)`, `_exit()` whatever it returned |

`log_stop()` asks the logger to write what it holds and joins it, and
gives up at its timeout, leaving the logger detached. On the abandon
path that bounds the exit at one second: a stderr that is itself stalled
loses the account rather than holding the process.

## The receive loop: bounded draining and a clean stop

The reader's loop (`loop()` in `main.c`) waits in `poll(2)` and, on
every wake-up, calls `drain_events()` (`drain.h`). It forwards nothing:
the frames its callbacks put in the ring leave on the forwarding
thread.

`dw1000_process_events()` takes one snapshot of the status register and
handles at most one frame from it, returning whether it did
(`dw1000_process_events()` in `hw/drivers/dw1000/src/dw1000_txrx.c`).
With two frames sitting in the two buffers, one call leaves one of them
waiting, so it is called until it returns false, bounded at `DRAIN_MAX`
(16) iterations. Bounded, not a bare `while`, because the condition
being waited on is a bit in a register on the other end of an SPI bus:
a status bit nothing here knows how to clear would turn an unbounded
loop into a program that never returns to `poll(2)`. Sixteen is the
ring's own depth, so one wake-up never puts more frames in the ring
than it holds.

The `poll(2)` timeout is one second (`POLL_TIMEOUT_MS`), the same
figure and the same reasoning as `probe/app/unix/main.c`'s
`PROBE_EVENT_WAIT_TIMEOUT_US`. It is not how a wake-up is expected to
arrive; every real one arrives on the interrupt's file descriptor. It
bounds how long a missed edge could go unnoticed, and how long the
reader takes to see a stop the forwarder asked for.

One flag, `stop_requested`, ends the run, whoever asks. It is a C11
`atomic_bool`, checked at compile time to be lock-free, because it is
written from a signal handler and read and written by two threads: a
`volatile sig_atomic_t` is atomic against a handler only, not between
threads, and the handler cannot take the ring's mutex. There are two
ways a run ends:

- `SIGINT` or `SIGTERM`. `_on_signal()` sets the flag; it is installed
  without `SA_RESTART`, and the forwarder is created with both signals
  blocked, so the signal lands on the reader and its `poll(2)` returns
  `EINTR`. The reader leaves its loop, the receiver is left as it is,
  and `capture_finish()` tells the forwarder nothing more is coming. The
  forwarder forwards everything still in the ring, sees `-ESHUTDOWN`
  from `capture_wait()`, and returns.
- `--count N` reached, or no output left. The forwarder sets the flag
  and returns at once, leaving whatever is in the ring. The reader sees
  the flag at its next wake-up, within the poll timeout.

How a run ends, by event (`main()`, `_abandon()` and `loop()` in
`main.c`, `forward_run()` in `forward.c`):

```text
 event              reader (main thread)          forwarder
 -----------------  ----------------------------  ------------------------
 1st SIGINT/TERM    stop_requested set; poll(2)   forwards what the ring
                    returns EINTR; leaves loop(); holds, then -ESHUTDOWN
                    capture_finish(); waits in    from capture_wait():
                    50 ms steps                   forwarder_done, returns
 forwarder done     join, account, close the
                    outputs, log_stop(5000), exit
 2nd SIGINT/TERM    abandon_requested: account,   returns before its next
                    "abandoned: N frame(s) left   frame, ring left as is
                    in the ring", log_stop(1000),
                    _exit()
 3rd and later      nothing
 --count reached,   sees stop_requested at its    capture_consumer_gone(),
 or no output left  next wake-up, within 1 s;     sets stop_requested,
                    then as after the 1st signal  returns at once
```

Either way `main()` waits for the forwarder before printing the final
account and closing the outputs. It sleeps in 50 ms steps until the
forwarder has set `forwarder_done` as its last act, then joins it.
`SIGPIPE` stays ignored for the whole process.

A second `SIGINT` or `SIGTERM` gives up the drain, because the drain
lasts as long as the slowest output and a reader that stopped reading
would make it endless. `_on_signal()` counts the signals in an atomic
and sets `abandon_requested` on the second. The forwarder checks that
flag before each frame and returns `FORWARD_END_ABANDONED`, leaving the
ring as it is. The main thread's wait ends on the flag too, and then
`_abandon()` prints the account from one `capture_stats()` snapshot,
the left-in-the-ring count (captured and bad, less consumed and
overrun), gives the logger one second to write it, and ends with
`_exit()`. It does not join, since the
forwarder may be blocked in a write, and it does not call `exit()`,
which would flush the stdio streams and wait for the lock the forwarder
holds mid-write. The sinks are not closed, so a pcapng file may end in
a cut block; the exit status is `EXIT_ERROR` when an output had failed
by the forwarder's last publish. The wait and `_exit()` are in `main.c`,
which the suite does not run; `tests/sniffer/forward.c` covers the
forwarder's end.

The account is printed by the reader, periodically under `--stats N`
and once at the end, and both read the same thing: one
`capture_stats()` snapshot, plus `uwb_rx_errors()`, which only the
reader writes and reads. The forwarder publishes its own counts into
that snapshot through `capture_forwarded()` after every frame (frames
delivered, each output's written, dropped and failed, and
the dissectors' stats), under the ring's mutex. So a forwarder blocked
in an output still has its account printed, by the thread that is not
blocked, and the periodic line and the total cannot disagree. Losses
are warned about when a count moves rather than on every frame, so a
burst of losses does not itself cost the reader time.

When `forward_run()` ends on `--count` or on no output left, it calls
`capture_consumer_gone()` before it sets the stop flag. From then
`capture_put()` stores nothing and counts the frame in
`captured_after_stop`, and no overrun is booked: the reader keeps
putting until its next wake-up sees the flag, and a ring nobody reads
loses nothing.

## Frame filtering: off, and no switch to turn it on

`main.c` disables hardware frame filtering explicitly
(`uwb_rx_set_frame_filtering(0)`) rather than relying on the chip's own
reset state. It is the one setting
that, if it were ever on, would make this program silently deaf to
every frame not addressed to it: a sniffer that reports nothing and no
error, which is the worst failure a capture tool can have.

There is no `--filter` flag. Hardware filtering matches against the PAN id and the addresses in
`PANADR` and `EUI` (UM §5.2.1), and this program never writes either,
so a flag's only possible effect would be to make the sniffer deaf.

## The build: optimised by default

`build.sh` compiles at `-O2 -g`, not `-g -O0`. Between the SPI read-out inside `rx_ok` and the `sendmsg(2)`
or `write(2)` that follows it there is nothing else running, and how
much of the radio's frame rate the host keeps up with is the one number
this program is judged on; shipping it unoptimised spends that for
nothing. `-g` stays, because a sniffer that stops sniffing on a bench is
debugged where it stands; `OPTFLAGS` overrides both for a build to step
through.

## Dissectors: two routes, one interface

A dissector is code from outside this program that is shown each captured
frame and may do two things with it: write one line about it (for `-v` and
for the pcapng packet comment) and say whether it should be forwarded at
all. It may do nothing else. The frame is `const`, there is no hook that
alters what is written or sent, and a capture tool whose plugins can
rewrite the capture is not a capture tool.

Two routes supply one, and the interface (`dissect.h`) is the same either
way:

| Route | Selected by | Good for |
| --- | --- | --- |
| compiled in | `DISSECTORS=<tree>` at build time | the dissector you always want, in the repository that owns the protocol |
| loaded | `--dissector=PATH[:args]` at start-up | iterating without rebuilding, and shipping one binary |

`DISSECTORS=` names a tree that exports `make -s sources`, exactly as the
driver and bitters already do for `build.sh`; it sets `DISSECT_SOURCES`
and `DISSECT_INIT`, the *name* of the function that calls
`dissect_register()`. `build.sh` passes that name through as
`-DSNIFFER_DISSECT_INIT=`, and `main.c` declares it `extern` and calls it
under `#ifdef`. So neither `build.sh` nor `main.c` knows a protocol, and
the tree that owns the frame layout is the tree that lists its own files.
`sniffer/dissectors/ieee802154` is a worked example and the interface's
reference.

### Why the interface mentions no driver type

This is the constraint the whole of `dissect.h` is shaped by.
`struct capture_frame` embeds `uint8_t data[DW1000_FRAME_MAXSIZE]`, which
is 127 bytes or 1023 depending on `DW1000_WITH_PROPRIETARY_LONG_FRAME`.
Hand one of those across a `dlopen` boundary and a plugin built with a
different option set reads a struct of a different shape, with no symptom
until the numbers come out wrong. The root `README.md` refuses to ship the
driver as a shared library for exactly this reason, and a dissector
interface carrying a driver type would have walked into it.

So a dissector sees `struct dissect_frame`: a pointer, a length, and
fixed-width fields. `capture_to_dissect()` in `capture.c` is the one place
the two representations meet, which is why it is there rather than in
`forward.c` where its only caller is, and why `tests/sniffer/capture.c`
checks the mapping. It carries both lengths, because a dissector walking a
variable-length payload must bound itself by what arrived and not by what
the driver said arrived. The radio fields are guarded by one flag,
`DISSECT_F_METADATA`, set exactly when the capture ran with the metadata
read-out; without it every radio field is 0. A flag rather than a
sentinel per field because 0 is also a real reading (a clock offset of
0, a first path of 0), so a zero cannot say "not read", and a dissector
that tests one flag cannot mistake a stale slot for a measurement. The
sentinel that remains, `DISSECT_POWER_NONE`, says something inside a
reading: no usable power estimate.

### Why the registration call is in a file of its own

`dissect_register()` lives in the sniffer. `dissect.c` loads plugins with
`RTLD_NOW`, and the executable exports nothing (the interface is one way,
so there is no `-rdynamic`). A shared object that calls
`dissect_register()` therefore does not load at all:

```text
Undefined symbol "dissect_register"
```

which is a puzzling way to discover an architectural rule. The example
keeps that one call in `register.c`, which `DISSECT_SOURCES` includes and
`make plugin` leaves out; the dissector itself references nothing in the
sniffer and builds both ways unchanged. `register.c`'s own comment is the
place this is written down for whoever copies it.

One decision in the loader: a `--dissector=` argument with no `/` in it is
refused rather than passed to `dlopen(3)`, which would search the library
path for it. This program runs privileged on a Pi, so a bare name is an
invitation to load whatever a search path turns up first.

### One version check, and why it is the struct's

`struct dissector.abi` is compared with `DISSECT_ABI` in
`dissect_register()` and the loader, which both routes pass through, so one check covers
a compiled-in dissector and a shared object, and its message names both
numbers. The entry point's name (`uwb_dissector`) and the frame struct
carry no version of their own: a second mechanism would be a second place
for the two to disagree, and a plugin built against another header is rebuilt
rather than detected by the length of a struct it reads. A shared object
exporting only `uwb_dissector_v1` is refused as not a dissector.

### Why loaded dissectors describe first

`dissect_describe()` takes the first dissector that claims a frame. The
compiled-in IEEE 802.15.4 dissector describes every frame it can parse,
so in registration order it would always win and a specialist loaded with
`--dissector` would have no effect. Dissectors with a `dlopen` handle are
therefore asked before compiled-in ones, each group in registration
order: a specialist named on the command line is the operator's intent,
and the generalist still gets every frame the specialist declines. The
order is applied in `dissect.c` when consulting, not by reordering
registration, and `--list-dissectors` prints it, shadowed dissectors
last.

### Why one named dissector filters

`--dissect-filter=NAME` makes one dissector decide, and the others are
not asked. The three alternatives each fail in a way a capture tool
cannot afford. Forward a frame if ANY `accept()` takes it: the
compiled-in 802.15.4 dissector accepts every frame it can parse, so a
specialist could never drop a frame beside it. Let the loaded dissectors
decide and the compiled-in ones not: the rule changes meaning with how a
dissector was supplied, and a build with only compiled-in dissectors
would have nobody to ask. A tri-state `accept()` (accept, refuse, no
opinion): every plugin must then state an opinion on every frame, a
plugin that predates it reads as refusing everything, and the combining
rule between several opinions has to be invented. Naming the dissector
costs the operator one word and leaves nothing to combine. A name that
is unknown, or belongs to a dissector with no `accept()`, ends the run
before the capture starts rather than filtering nothing, and a second
`--dissect-filter` is refused for the same reason.

### Why a loaded dissector shadows a compiled-in one, and is handed it

A name stands for one dissector, so that `--dissect-filter=NAME` is
unambiguous: two dissectors of one route with the same name are refused.
A loaded dissector may take the name of a compiled-in one, which is how
an operator replaces the generalist with an improved build of it: the
compiled-in one is then consulted for nothing, and only the loaded one
can reach it. It is handed over in `open()` instead of being offered
through a host callback, because the executable exports no symbols (it is
not linked `-rdynamic`, and a plugin referencing one would fail to
load with `RTLD_NOW`), so a pointer in an argument is the only thing a
plugin can be given. That keeps the interface one way: the sniffer calls
the dissector, and the dissector may call the one it was handed. The
shadowed dissector is opened before the loaded one and closed after it,
so the pointer is valid for the loaded dissector's whole life.

### Where a dissector runs, and what it costs

In `forward_frame()`, on the forwarding thread, at normal priority, and
nowhere else. Never in the receive callback: a dissector is exactly the
unbounded work the ring exists to keep out of `rx_ok` while the next
frame lands in the other buffer, and on its own thread it cannot delay
the reader at all. `accept()` runs first, so a frame nothing wants costs
neither a `describe()` nor a syscall, and `describe()` runs only when
its line has somewhere to go.

A slow dissector is therefore measurable rather than mysterious: it
shows up as the ring's high-water mark climbing toward sixteen, and then
as the ring's overrun count moving, while the chip's count stays where
it was. That is the number to decide by, and it is the reason
`--dissect-filter` is off by default. Filtering trades dissector time
for the `sendmsg(2)` it avoids, and which way that trade goes depends
on the traffic; the counters are how a bench answers it rather than a
guess written here.

The account counts what the filter dropped once, in `dissect_stats()`,
and prints it with the filter's name and route; the forwarder keeps no
count of its own.

## The wireshark dissector, and what it is not

`sniffer/wireshark/uwbs.lua` is a wireshark dissector for the *ethernet*
output: it reads the `UWBS` header, exposes every field as something to
filter and sort on, and hands the frame to wireshark's own 802.15.4
dissector. The pcapng output needs nothing of the sort, because link type
195 is already understood; this closes the gap on the other path, whose
payload would otherwise reach wireshark as bytes nothing understood.

It reads the payload's own protocol no further than 802.15.4, and
deliberately. A Lua dissector for a protocol whose layout is defined in C
somewhere else is a second copy of that layout in a second language,
which is a copy that drifts. `DISSECTORS=` exists so that the dissector
for such a protocol can `#include` the definition instead.

### How it is tested without wireshark

In two layers, because they need different things installed.

`tests/check-wireshark.sh` needs nothing at all. It reads `wire.h`'s
table and the Lua's `tvb()` calls with awk and checks that every offset
the script reads is a documented field and every documented field is
read. That catches the drift that actually happens, a field added to the
header and not to the script.

`tests/check-lua.sh` needs a Lua interpreter, and skips cleanly without
one. It parses the script with every `luac` it can find, then runs it:
`tests/lua/wsstub.lua` fakes the part of wireshark's Lua API the script
uses, `tests/lua/emit.c` encodes a header with the real `wire_encode()`
and prints both the bytes and the values that went into them, and
`tests/lua/uwbs_test.lua` feeds the bytes to the dissector and compares
field by field. So what is compared is the C encoder against the Lua
decoder, with nothing transcribed from `wire.h` twice; a test with a
hand-typed header would have agreed with itself.

What makes that worth the code is the endianness. The stub honours
wireshark's distinction between `tree:add()` (big endian) and
`tree:add_le()` (little endian), so reading a field the wrong way round
on a little-endian wire format fails here rather than silently in the
field. Nothing else in the harness catches a whole class of bug the way
that one detail does.

### Lua 5.4 is the minimum, deliberately

The script uses the bitwise operators, so it needs Lua 5.3 or later, and
the line is drawn at 5.4 because that is what wireshark 4.4 and later
build against. Supporting 5.2 is possible (a single-bit test is
`(v % (m + m)) >= m` in arithmetic) and is left out on purpose: it costs a helper and a paragraph
explaining why the helper exists, to keep a promise nothing here runs
against and so nothing here checks. A version claim no test covers is
worse than no claim.

The cost is worth stating plainly, because the failure is not graceful.
A wireshark built against Lua 5.2 does not misread the script, it fails
to parse it, and the error it reports names the operator rather than the
version. The script's header comment says so, so that whoever reads
`')' expected near '&'` finds the answer next to it.

`tests/check-lua.sh` enforces the same minimum, and asks each candidate
its version rather than trusting its name: an unversioned `lua` that
turns out to be 5.2 is passed over rather than reported as a failure,
since an old interpreter on the machine the tree happens to sit on says
nothing about the sniffer. A version named explicitly through `LUA=` or
`LUAC=` is different, and one below the minimum is an error there,
because it was asked for.

Neither layer is the real thing. The stub was written from the same
documentation the dissector was, so a misunderstanding shared by both
passes here and fails in wireshark: testing against a mock proves the
mock agrees. What is still owed is opening a capture in wireshark once by
hand.

Where Lua lives differs by system, so nothing is hardcoded: `LUA` and
`LUAC` override the search, whose defaults cover both Linux's `lua5.4`
naming and FreeBSD's `lua54`. No Lua include directory is wanted
anywhere, because the harness is Lua rather than a C program linked
against liblua; writing the stub twice, once against the Lua C API, would
buy no coverage.

## Frames that failed their CRC

A frame whose data failed its CRC (`RXFCE`) is captured, flagged, and
counted apart. The driver hands it over through the optional
`rx_bad_frame` callback, which runs before the error path resets the
receiver, so the chip still holds the frame as it received it.

Why the read-out is in that callback and not later: it is the same
reason as for a good frame. The buffer, the stamp and the diagnostics
swing with the double buffer pointer and the error path resets the
receiver, so `uwb_dw1000.c`'s `_rx_bad_frame()` calls
`capture_put_bad()` there, which reads the payload and the metadata
through the same `capture_ops` as `capture_put()` does and publishes the
slot the same way. The two producers share one function in `capture.c`;
they differ in the flag they start from and in the counter they move.
`rx_error` runs afterwards as for any receive error and still counts the
failure under `fcs`, so the chip error account is unchanged by this.

Why always on: a sniffer that drops what it could not verify cannot say
what was on the air. A dropped bad frame would look like a lost one; a
flagged one tells corruption from loss. A bad frame is the evidence of a
marginal link. A consumer that does not want them filters on the flag
(`uwbs.bad_fcs`, `DISSECT_F_BAD_FCS`) rather than the capture deciding
for it. The cost is
one `RX_FINFO` read in the driver per failing frame, and the ring's slot
for it.

How a bad frame shows in each output is in `README.md`. In the capture
it is `CAPTURE_F_BAD_FCS`, and `DISSECT_F_BAD_FCS` for dissectors is a
flag bit in an existing field, so `DISSECT_ABI` does not move. It
carries no ranging bit, because the status word of a failed pass has
none. Its length is `RXFLEN` with the FCS counted, as for a good
frame, and a corrupted frame's length can itself be wrong, so the
truncation guard applies to it like to any other.

The count is `capture_stats().captured_bad`, kept apart from `captured`
so that `captured` still means frames that can be believed. Both are
printed by the reception account. The bad frames are in the ring, so they
share its overrun accounting and `seq` numbering with the good ones.

How it is tested: `tests/sniffer/badcrc.c` runs the driver on the
emulated chip with the sniffer's two producers registered as its
callbacks, delivers a good frame and one whose last FCS byte is
inverted, and reads both out of the ring. The pcapng, wire and Lua tests
check the flag in each output. `uwb_dw1000.c` itself needs a Pi and is
only syntax-checked on a development host; the test uses its own thin
read-out through the driver for the payload and the arrival stamp.

## Deliberately out of scope

**This program never transmits.** `build.sh` takes
`DW1000_SOURCES_CORE` without `_SEND`:
`hw/drivers/dw1000/src/dw1000.c` never calls into
`hw/drivers/dw1000/src/dw1000_send.c`, so the send half of the driver
is simply not in the binary. That is the receive-only case
`dw1000.cmake` documents.

**It does not itself know any protocol.** Every path through this
program (`capture.c`, `wire.c`, `pcapng.c`, `eth.c`) treats a frame's
bytes as an opaque blob to copy, count and forward. Dissection happens
only through the interface above, in code that came from somewhere else,
and the full decode is still the receiving wireshark's job, which is most
of why the pcapng path exists.

**It is not a ranging instrument.** It carries no exchange protocol, no
two-way timing, and no distance computation; `probe/` is the instrument
built for that, and its own design document explains why that is kept
separate from the production stack as well.

**No legacy before 1.0.** One spelling per option, no raw mode, one wire
version read by `uwbs.lua`. An option that takes one value is refused
when given twice (`_once()` in `cmdline.c`), because popt keeps the last
value without a word. Proprietary long frames stay disabled
(`DW1000_WITH_PROPRIETARY_LONG_FRAME=0` in `build.sh`), so a ring slot is
127 bytes.
