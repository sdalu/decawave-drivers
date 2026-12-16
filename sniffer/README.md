# UWB sniffer

Capture UWB frames off a DW1000 and forward each one, whole, either
inside an ethernet frame to another host or as a local pcapng file, so
that wireshark or tcpdump can look at it. The radio is configured from
the command line, the receiver runs with no timeout and the driver keeps
it on after every frame, and nothing is transmitted: this is a listener.

It is an application and nothing else: no library part, no port layer,
and no entry in `dw1000.cmake`, for the same reason `probe/app/unix` has
none: nothing else consumes it. What it does consume is the driver
(receive half only) and [bitters][bitters] for the Raspberry Pi's GPIO
and SPI.

Why it is shaped this way is [`DESIGN.md`](DESIGN.md).

[bitters]: https://gitlab.inria.fr/dalu/bitters

## Usage

```text
uwb-sniffer [OPTIONS]* [<dst_macaddr>]
```

The options, as `cmdline.c` declares them:

| Option                    | Value                 | Default                                  |
| ------------------------- | --------------------- | ---------------------------------------- |
| `-P`, `--prototype`       | ethertype             | 9999 (0x270F)                            |
| `-i`, `--interface`       | interface name        | the first wired interface up, not loopback |
| `-c`, `--channel`         | channel               | 5                                        |
| `-b`, `--bitrate`         | kbps                  | 6800                                     |
| `-p`, `--prf`             | MHz                   | 64                                       |
| `--preamble`              | symbols               | 128                                      |
| `--pac`                   | symbols               | 8                                        |
| `--code`                  | preamble code, both ways | 10                                    |
| `--tx-code`, `--rx-code`  | preamble code, one way | 10                                      |
| `--sfd`                   | `decawave` or `standard` | `standard`                            |
| `--antenna-delay`         | device ticks, both ways | 16475                                  |
| `--tx-antenna-delay`, `--rx-antenna-delay` | device ticks, one way | 16475                 |
| `-w`, `--write`           | FILE, `-` for stdout  | none                                     |
| `--no-metadata`           |                       | metadata read                            |
| `--dblbuff`, `--no-dblbuff` |                     | `--dblbuff`                              |
| `--count`                 | N frames, at least 1  | no limit                                 |
| `--stats`                 | N seconds             | 0, no periodic account                   |
| `--dissector`             | `PATH[:args]`, repeatable, at most 8 | none                      |
| `--dissect-filter`        | NAME, once            | none                                     |
| `--list-dissectors`       |                       |                                          |
| `--no-dissect`            |                       |                                          |
| `-v`, `--verbose`         |                       |                                          |
| `-V`, `--version`         |                       |                                          |

The radio options are the probe's, with the same names, values and
units (`probe/README.md`), so a radio set up for a probe run is given to
the sniffer as it stands, antenna delays in ticks included. `make check`
holds the two to each other. An antenna delay is 0 to 65535 ticks; one
left unset keeps the driver configuration's own (16475). The radio is
checked by `dw1000_radio_is_valid()`, so a bit rate and preamble length
with no UM 2.12 Table 32 row are refused at start-up: 64 symbols at 6.8
Mbps, 128 to 1024 at 850 kbps and 6.8 Mbps, and above 1024 at 110 kbps
are the covered pairs.

`--sfd=decawave` is how to hear nodes that use the Decawave SFD; with it
the receiver hears only the Decawave sequence. `build.sh` compiles it in
(`DW1000_WITH_PROPRIETARY_SFD=1`).

`<dst_macaddr>` is written `00:1a:2b:3c:4d:5e`, six two-digit hex fields
and no other form. Give it to send frames over ethernet, `-w` to write
pcapng, or both. At least one of the two is required, except with
`--list-dissectors`.

Every radio value is checked before the chip is touched, and a bad one
ends the program with the reason. The accepted values are the driver's,
in `<dw1000/dw1000_validate.h>`, and `cmdline.c` calls straight into it.
`-V` prints the driver release this was built against and exits.

`-P` must be 0 or in 0x05DD..0xFFFF: a receiving stack reads a value at
or below 0x05DC as a length, not a type.

An option that takes a value is refused when given twice, except
`--dissector`, which is repeatable. An option popt does not know, a value
it cannot read and an option missing its value end the run with the
offender named. A text value (`-i`, `--sfd`, `-w`, `--dissector`,
`--dissect-filter`) that starts with `-` is refused, since popt would
take the next option for it: `--dissect-filter -w out` names `-w` as
the filter. `-` alone is a value (`-w -`); a file whose name starts
with `-` is written `./-name`.

`-v` prints a line per frame, on the forwarding thread:

```text
rx seq=12 len=21/21 ranging rx_time=317732323353 signal=-79.4dBm | ...
```

`BAD-FCS` and `TRUNCATED` appear after the lengths when they apply; the
`rx_time` and `signal` fields need the metadata read-out; the part after
`|` is a dissector's line, when one described the frame.

Everything a person reads (`-v`'s lines, the reception account, every
warning, the boot-time `raspi-gpio` hint and the tcpdump hint) goes to
stderr. Stdout carries only the pcapng stream under `-w -`, or `-V`'s
version line. So `uwb-sniffer -w - | wireshark -k -i -` works.

While the capture runs, a logger thread writes stderr, so a stderr
nobody reads (a pipe left unread, a terminal under Ctrl-S) never holds
the capture back. Past 64 lines waiting, lines are dropped, and a line
`N log line(s) dropped` takes their place once stderr moves again. A
fatal error gives the logger up to 1 s to write what it holds, then
prints its own line.

### Exit status

| Status | When                                                                 |
| ------ | -------------------------------------------------------------------- |
| 0      | the run ended and no output failed; `-V`; `--list-dissectors`        |
| 1      | usage: no `<dst_macaddr>` and no `-w`, or more than one address      |
| 2      | a refused option or value, a setup failure, or an output that failed during the run or on closing |

## Output: ethernet, pcapng, or both

Each captured frame carries a 32-byte header ahead of it on the wire,
little endian, starting with the magic `UWBS` and a version byte (3): a
sequence number that a receiver can use to see a gap, the driver's own
reported length (so a frame the ring had to truncate does not look like
a whole one), and the two loss counts below. A receiver checks the
magic and the version byte, and refuses a version it does not read.
`wire.h` is the header's byte-for-byte layout.

Frames that failed their CRC are captured too, always: there is no option
to leave them out. Such a frame is flagged, not dropped: its bytes are as
the chip kept them, FCS included, and none of them can be trusted. The
header's flags carry a bad-FCS bit (bit 3); in Wireshark `uwbs.bad_fcs`
shows it, the frame raises the expert warning "FCS failed at the
sniffer", and the Info column says `(FCS failed)`. In a pcapng file the
packet's first comment begins `fcs=bad`, and the packet carries the
`epb_flags` option with bit 24 set (link-layer-dependent error, CRC
error, as draft-ietf-opsawg-pcapng-06 section 4.3.1 defines it). How a
reader displays that bit has not been checked. A bad frame has no
ranging bit. With `-v` the line says `BAD-FCS`.

`-w FILE` (or `-w -` for stdout) writes the same captured frames as a
pcapng file, link type 195 (IEEE 802.15.4 with FCS), instead of, or as
well as, sending them over ethernet: wireshark or `tcpdump -r` read it
with no plugin. A run that only writes pcapng opens no ethernet socket.

Every frame also carries what the chip knew about it beyond its bytes:
the arrival timestamp, the two power estimates, the transmitter's clock
offset two ways (the time tracking's offset and interval, and the
carrier integrator, raw and converted), the first-path index and the
two noise figures. This costs about ten register reads a frame, on by
default; `--no-metadata` turns it off for a run that wants the highest
frame rate instead. On the wire it is the header's optional 40 bytes
after the first 32.

A pcapng packet carries up to two comments. The first is for reading:

```text
rx_time=317732323353 signal=-79.399dBm firstpath=-84.551dBm drift_ppm=2.763 carrier_ppm=2.009 fp=47684 noise=40/934
```

The radio fields are there only with the metadata read-out. The comment
begins `fcs=bad` on a frame that failed its CRC, and ends with ` | ` and
a dissector's line when one described the frame. A frame with none of
the three has no first comment. The second comment, on every packet, is the text `uwbs:`
followed by the whole `UWBS` header the ethernet output sends, as
lowercase hex, laid out as `wire.h` describes: a saved file keeps
everything the ethernet stream carries. To decode one, strip the prefix
and convert back, for example `printf %s HEX | xxd -r -p` for the hex
digits `HEX`.

The packet's time in the pcapng file, in nanoseconds, is the chip's
receive timestamp anchored to the host clock, and it never goes
backwards: the time between two frames is the chip's, exact to about
15.65 ps. A frame captured with `--no-metadata` has the host clock's
time. `DESIGN.md` ("pcapng, not classic pcap") gives the anchoring
rules.

`drift_ppm` and `carrier_ppm` are both the transmitter's clock against
this receiver's, positive when the transmitter runs fast. The two raw
fields on the wire, `clock_offset` (`RXTOFS`) and `carrier_integrator`
(`DRX_CAR_INT`), are the other way round, as the chip reports them:
positive when this receiver's clock runs fast (`wire.h`).

A field of the first comment reads `n/a` when it has no reading:
`signal` and `firstpath` when the chip gave no usable power estimate,
`drift_ppm` when the time tracking interval (`RX_TTCKI`) is 0,
`carrier_ppm` when the driver had no carrier drift for the frame (one
reported with both receive buffers held; `WIRE_DRIFT_NONE` on the wire,
the integrator then 0). On the `-v` line, `signal=n/a`
means the same as in the comment.

The chip's receiver re-enable (RXAUTR) is always off, with no option;
the driver keeps the receiver on (`rx_keep_on`) once it has taken each
frame's readings. Every frame lost on the air is then a counted receive
error. The receiver is down for the host's reaction time after every
frame, and a frame that starts in that window is missed.

`--count N` stops the run after N frames have been delivered (past the
dissect filter and accepted by every output still open); `--stats N`
prints the reception account below every N seconds without stopping.

When the reader of an output goes away (wireshark closed on the end of
`-w - | wireshark -k -i -`, the file's disk full), the program does not
die on `SIGPIPE`: that output is reported once, closed, and not written
again, and the other outputs go on. When no output is left the run
ends with the warning `every output has failed: ending the run`, and
prints the reception account. A busy ethernet link (`ENOBUFS`, `EAGAIN`
or `EINTR` from the send) is not a failure: those frames are dropped,
counted in the account, and not counted by `--count`. The first such
drop prints `ethernet link busy (REASON): dropping frames (counted)`,
once per run, `REASON` being the error's text.

Ctrl-C (or a `TERM`) stops the reader rather than killing the program;
the forwarder then sends what the ring still holds, and the run prints
its reception account on stderr, one line per figure, each prefixed
`total:` (or `stats:` under `--stats`):

| Line                                                        | Printed                         |
| ----------------------------------------------------------- | ------------------------------- |
| `captured G good and B bad (FCS failed), taken from the ring T, ring high-water H/16` | always   |
| `delivered N`                                               | always                          |
| `filter 'NAME' (ROUTE): dropped N`                          | with `--dissect-filter`         |
| `NAME: N written`                                           | per output                      |
| `ethernet: N dropped (link busy)`                           | when not 0                      |
| `captured after the stop N`                                 | when not 0                      |
| `lost N to the ring (forwarding fell behind), truncated N`  | when either is not 0            |
| `dissected N, unrecognised N`                               | when a dissector is registered  |
| `chip errors N (overrun N, phy N, fcs N, sync N, lde N, sfd-timeout N, rejected N, unexplained N)` | when not 0 |

`ROUTE` is `loaded` or `compiled-in`. `NAME` is `pcapng` or
`ethernet`, and `, FAILED` is appended to the line of an output that
failed. One failed reception can set
several of the chip's error causes, and each is counted: the counts
in parentheses can sum to more than `chip errors N`.

"Taken from the ring" includes the frames the filter dropped and those no
output delivered; `delivered` counts the rest. The ring loss and the chip
overrun are counted apart: a ring loss means the forwarder fell behind,
a chip overrun means the reader fell behind the radio. `DESIGN.md`, "Two
loss accounts, kept separate", draws the frame's path with the point
where each line of the account is counted. While the run goes on, the reader warns
`lost N frame(s): forwarding fell behind the radio` or `lost N frame(s):
the chip overran (both buffers held)` when a count moves, at most once a
second for each. A run that ends on `--count`, or because no output is
left, keeps receiving until the reader sees the stop; those frames are
stored nowhere and counted as `captured after the stop`, not as ring
loss.

A second Ctrl-C (or `TERM`) abandons the drain: the forwarder stops at
the next frame, the run prints the same account without waiting for it,
adds a line `abandoned: N frame(s) left in the ring`, and exits at once,
with the same status as a run that finished. The account is given one
second to reach stderr; a stderr that is itself stalled loses it rather
than holding the exit. Use it when the first one hangs because the
reader of a pipe or the link is slow or has stopped reading. The frames
still in the ring are not sent, and a pcapng file may end in a cut block
when the forwarder was in the middle of writing one; the first Ctrl-C
keeps the file whole. A third signal changes nothing.

Frame filtering is always off, and there is no flag to turn it on
(`DESIGN.md`, "Frame filtering").

## Dissectors

A dissector turns a frame's bytes into one line of text, and can say
whether a frame should be forwarded at all. It affects three things: the
`-v` line, the pcapng packet comment, and (only with
`--dissect-filter=NAME`, and only the one named) whether the frame goes
out. It cannot change what is captured or written. A line is asked for
only under `-v` or `-w`.

Two ways to supply one. Compiled in, from a tree named at build time:

```sh
DISSECTORS=$PWD/sniffer/dissectors/ieee802154 \
    sh sniffer/app/unix/build.sh
```

or loaded at start-up, from a shared object:

```sh
make -C sniffer/dissectors/ieee802154 plugin
uwb-sniffer --dissector=./sniffer/dissectors/ieee802154/ieee802154.so \
    -w capture.pcapng
```

`--dissector` may be given up to 8 times, and takes arguments after a
colon: `--dissector=./ieee802154.so:types=data,ack`. The split is at
the last colon, and only when a `.` precedes it in the last path
component: `/mnt/a:b/x.so` is all path, `/mnt/a:b/x.so:k=v` is that
path and `k=v`. Arguments holding a colon are not supported. The path must
contain a `/`; a bare name is refused rather than looked for on the
library path. The arguments are at most 127 bytes; longer ones are
refused, not cut. `--no-dissect` registers no dissector at all.
`--list-dissectors` prints what is registered and exits without touching
the radio. Each line gives the dissector's name, its version, its route
(`loaded` or `compiled-in`), its hooks (`accept`, `describe`) and, where
they apply, a mark: `filter` on the one `--dissect-filter` selected (so
give both to see which), `shadowed by NAME` on a compiled-in dissector a
loaded one replaces.

A shared object exports one function, `uwb_dissector`, returning its
`struct dissector`; the struct's `abi` must equal `DISSECT_ABI` (3) in
`dissect.h` or the dissector is refused with both numbers. A plugin
built against another header is rebuilt, not accommodated.

A dissector with neither `accept()` nor `describe()` is refused:
`dissect: refusing 'NAME': it has neither accept() nor describe()`.
A `--dissector` that is refused, or fails to load, ends the run before
the radio is configured. A dissector whose `open()` fails ends the run
before the capture starts, with `dissect: 'NAME' refused to open` and
`a dissector refused to open`.

A name identifies one dissector per route: two compiled-in dissectors,
or two loaded ones, with the same name are refused. A loaded dissector
whose name equals a compiled-in one's *shadows* it. The sniffer then
consults the compiled-in one for nothing (not `accept()`, not
`describe()`, and `--dissect-filter=NAME` names the loaded one), and it
is reachable only through the loaded one.

For the line, dissectors loaded with `--dissector` are asked before
compiled-in ones; within each group the order is registration order, and
`--list-dissectors` prints them in that order, shadowed ones last. The
first dissector that claims the frame writes the line.

A plugin that shadows a compiled-in dissector is handed it:
`open(args, shadowed)` receives the compiled-in `struct dissector` it
shadows, already opened, or `NULL` when there is none. The plugin may call
`shadowed->accept` and `shadowed->describe` (each may be `NULL`) from its
own hooks, on the forwarding thread, to defer to the dissector it
replaces for the frames it does not handle itself. The pointer stays valid
until the plugin's own `close()`. A dissector with nothing to defer to
ignores the argument.

A frame's radio fields (receive time, clock offset, carrier, powers,
first-path and noise figures) are readings only when the frame has
`DISSECT_F_METADATA`, which is set exactly when the capture ran with the
metadata read-out. Without it they are all 0 and a dissector must not
read them. `DISSECT_POWER_NONE` remains as a value inside a reading: no
usable power estimate. So does `DISSECT_DRIFT_NONE`: no carrier drift. `clock_interval` is 0 when there is no interval to
measure a drift over.

A frame that failed its CRC has `DISSECT_F_BAD_FCS`. It reaches the
dissector filter and `describe()` like any other frame, so a dissector
that does not look at the flag takes a bad frame for a good one; one that
parses addresses out of it is reading bytes that cannot be trusted.

`sniffer/dissectors/ieee802154` is a worked example, useful in its own
right (every frame here is 802.15.4-shaped) and the reference for
writing another: it parses the 802.15.4-2003 and -2006 headers (frame
versions 0 and 1) and takes any other version, and any frame that
failed its FCS, for a frame it cannot account for; it registers both
ways from one source file, uses all three hooks (`open`, `accept`,
`describe`), and its `Makefile` documents the interface a dissector tree
must present. A dissector for a protocol *inside* the frame belongs in
that protocol's own repository (`DESIGN.md` says why).

`--dissect-filter=NAME` is off by default, and takes one name, once: the
dissector `NAME` alone decides which frames are forwarded, and no other
`accept()` is called. The name must be one `--list-dissectors` shows, and
that dissector must have an `accept()` hook; otherwise the sniffer stops
before the capture starts, as it does under `--no-dissect`, which leaves
no name to give. At start-up the sniffer prints `only the frames the
ROUTE dissector 'NAME' accepts are forwarded`. The reception account
counts what the filter dropped, `filter 'NAME' (ROUTE): dropped N`; the
ring's high-water mark says what the filter costs. `ROUTE` is `loaded`
or `compiled-in`.

## Reading the ethernet output in wireshark

The pcapng output needs nothing: link type 195 is IEEE 802.15.4 with FCS
and wireshark dissects it already. The ethernet output is the one that
would otherwise arrive as bytes nothing understood, and
[`wireshark/uwbs.lua`](wireshark/uwbs.lua) is for that: it reads the
`UWBS` header, makes every field filterable (`uwbs.lost_ring > 0`,
`uwbs.power_signal < -90000`, `uwbs.truncated`), and hands the frame
itself to wireshark's 802.15.4 dissector. It reads header version 3
only.

```sh
cp sniffer/wireshark/uwbs.lua ~/.local/lib/wireshark/plugins/
```

then Ctrl-Shift-L in wireshark to reload, and

```sh
tcpdump -i eth1 -w - ether proto 0x270f | wireshark -k -i -
```

It binds to ethertype 9999, which is `--prototype`'s default; a capture
made with another value wants that number set in Preferences > Protocols
> UWBS.
Changing it there moves the binding at once: the old ethertype is released
and the new one bound, with no reload.

`make tests` (its `tests-sniffer` target) does test it, in two layers.
`tests/check-wireshark.sh` needs nothing installed and checks that the
script reads the header at the offsets `wire.h` documents.
`tests/check-lua.sh` parses it with every `luac` it finds and then runs
it against a header the real `wire.c` encoded, skipping cleanly where no
Lua is installed. `LUA=` and `LUAC=` override which interpreter is used,
the defaults covering both `lua5.4` (Linux) and `lua54` (FreeBSD)
naming:

```sh
LUA=lua55 LUAC=luac55 sh tests/check-lua.sh
```

**The script needs Lua 5.4 or later, and so wireshark 4.4 or later.** It
uses the bitwise operators, which arrived in Lua 5.3; a wireshark built
against 5.2 does not merely misread it, it fails to parse it, and the
error names the operator rather than the version. A complaint about
`')' expected near '&'` means exactly that.

What neither test layer can prove is that wireshark agrees with the
harness about its own API, so it is still worth opening a capture in
wireshark once by hand.

## How it receives

The radio runs double buffered by default; `--no-dblbuff` runs it single
buffered without a rebuild, which leaves the chip deaf for the whole
read-out of every frame. The driver's guide
([`../hw/drivers/dw1000/README.md`](../hw/drivers/dw1000/README.md),
"Double buffered receive") states what double buffering asks of the
host.

Three threads run while the capture does:

```text
            poll(2), drain        capture_put()
  DW1000 ---------------> reader ---------------> ring, 16 slots
                          SCHED_FIFO                   |
                                                       | capture_get()
                                                       v
                                                   forwarder
                                                   SCHED_OTHER
                                                       |
                                  dissectors, then the sinks in order:
                                  -v line, pcapng, ethernet

  reader, forwarder --log_line()--> log ring, 64 lines --> logger --> stderr
                                                           SCHED_OTHER
```

The reader's callback copies each frame, and its readings, into a ring
slot and returns. The forwarder takes frames out of the ring, oldest
first, and runs the dissectors and the outputs. The reader never waits
for the forwarder: when the forwarder falls more than 16 frames behind,
the oldest entries are overwritten and counted. An overrun on the *chip*
(both buffers held and a third frame arriving) is counted apart, through
the driver's `rx_error` callback.

Whether the ring's depth of 16 is enough for a given run is read off the
account (`--stats N`, or when the run ends): the high-water mark out of
16 alongside the ring loss. A mark that stays low has room to spare; a
mark that reaches 16 means a dissector or an output is too slow for the
traffic, and the ring loss then says how many frames that cost.

## Example

```sh
uwb-sniffer -i eth1 -P 6666                                 \
    -c 5 -b 6800 -p 64                                      \
    --code=10 --preamble=128 --pac=8                         \
    dc:4a:3e:06:6f:7b
```

On the receiving host, filtering on the type and on the Pi's own address
(the program prints the tcpdump line to use, with its real address
filled in, once the interface is up):

```sh
tcpdump ether proto 6666 and ether src aa:bb:cc:dd:ee:ff
```

That captures the ethernet frames, header and payload alike; tcpdump
does not decode the `UWBS` header. For that, load `uwbs.lua` into
wireshark (above), or capture locally instead and hand the file straight
to wireshark, with no ethernet destination and no socket opened:

```sh
uwb-sniffer -c 5 -b 6800 -p 64 -w - | wireshark -k -i -
```

## Wiring

On a Raspberry Pi, connect the DecaWave module to these pins:

| RPI | DWM1000 | Meaning           |
| --- | ------- | ----------------- |
| 14  | GND     | Ground            |
| 15  | IRQ     | DWM1000 interrupt |
| 16  | WAKEUP  | DWM1000 wakeup    |
| 17  | 3V3     | Power 3.3V        |
| 18  | RESET   | DWM1000 reset     |
| 19  | MOSI    | SPI MOSI          |
| 21  | MISO    | SPI MISO          |
| 23  | SCLK    | SPI clock         |
| 24  | CS      | SPI chip select   |

The reset pin wants no pull: the chip drives RSTn high itself. The
sniffer requests it open-drain with no pull, which needs bitters 1.3.4
or later (an older one is a build error). The wakeup pin wants a
pull-up held across boot, which the Pi does not do by itself;
`uwb_init()` prints the `raspi-gpio set` line (`pu`) to put in a
boot-time script.

This is the one pin map in use, shared with `probe/app/unix/config.h`
and with the production Linux application, so a Pi that already runs
either of those runs this with nothing rewired. It lives in
`app/unix/config.h`, and the SPI settings and the three GPIO
configurations are identical too.

## Building

```sh
sh sniffer/app/unix/build.sh                  # -> build/uwb-sniffer
```

The script reads the file list out of each tree's own manifest rather
than naming sources itself (`make -s sources` here and in bitters),
so neither list can go stale. `-n` prints the compiler command and
compiles nothing; `-o` names the executable.

It needs bitters 1.3.4 or later, and looks for it at
`$HOME/Repos/bitters` unless `BITTERS=` says otherwise:

```sh
BITTERS=/elsewhere/bitters sh sniffer/app/unix/build.sh -o /tmp/sniffer
```

`DISSECTORS=` compiles a tree of dissectors in; it is read through the
same `make -s sources` interface, and
`sniffer/dissectors/ieee802154/Makefile` documents what such a tree must
export. Without it, no dissector is compiled in and the code that would
have called one is not compiled either.

`libpopt` (headers included) is the one other dependency, used by
`cmdline.c`. The target is Linux: bitters reaches the GPIO and SPI character
devices directly, so this does not build on anything else, and it is the
Pi that it is meant for.

`dissect.c` calls `dlopen(3)`, so the link takes `-ldl`. That is part of
libc on glibc 2.34 and later and on the BSDs, where the flag is harmless.

Only the receive half of the driver is compiled in
(`DW1000_SOURCES_CORE`, not `_SEND`, plus `DW1000_SOURCES_VALIDATE`):
`hw/drivers/dw1000/src/dw1000.c` never calls into
`hw/drivers/dw1000/src/dw1000_send.c`, and a sniffer never transmits.
That is the receive-only case `dw1000.cmake` documents.

`build.sh` builds without the driver's proprietary long frames
(`DW1000_WITH_PROPRIETARY_LONG_FRAME=0`), so the largest frame the
receiver takes is 127 bytes: a longer frame is not received. The
capture ring's slots are sized to that limit.

The build is optimised (`-O2 -g`); `OPTFLAGS='-O0 -g' sh
sniffer/app/unix/build.sh` overrides it for a build to step through.
