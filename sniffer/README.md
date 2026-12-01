# UWB sniffer

Capture UWB frames off a DW1000 and forward each one, whole, either
inside an ethernet frame to another host or as a local pcapng file, so
that wireshark or tcpdump can look at it. The radio is configured from
the command line, the receiver runs with no timeout and re-arms after
every frame, and nothing is transmitted: this is a listener.

It is an application and nothing else: no library part, no port layer,
and no entry in `dw1000.cmake`, for the same reason `probe/app/unix` has
none: nothing else consumes it. What it does consume is the driver
(receive half only) and [bitters][bitters] for the Raspberry Pi's GPIO
and SPI.

[bitters]: https://gitlab.inria.fr/dalu/bitters

## Usage

```text
Usage: uwb-sniffer [OPTIONS]* [<dst_macaddr>]
  -P, --prototype=INT        ethernet prototype (default: 9999)
  -i, --interface=STRING     ethernet interface (default: first valid)
  -c, --channel=INT          channel (default: 5)
  -b, --bitrate=INT          bitrate, in kbps (default: 6800)
  -p, --prf=INT              pulse repetition frequency, in MHz (default: 64)
      --preamble=INT         preamble length, in symbols (default: 128)
      --pac=INT              preamble acquisition chunk, in symbols (default: 8)
      --code=INT             preamble code, both ways (default: 10)
      --tx-code=INT          TX preamble code
      --rx-code=INT          RX preamble code
      --sfd=STRING           decawave or standard (default: standard)
      --antenna-delay=LONG   antenna delay, both ways, in device ticks
                             (default: 16475)
      --tx-antenna-delay=LONG  antenna TX delay, in device ticks
      --rx-antenna-delay=LONG  antenna RX delay, in device ticks
  -w, --write=STRING         write pcapng to FILE (- for stdout)
      --no-metadata          do not read timestamp/power per frame
      --dblbuff              double buffered receive (default)
      --no-dblbuff           single buffered receive
      --count=LONG           stop after N frames (default: no limit)
      --stats=INT            report counters every N seconds (default: off)
      --dissector=STRING     load a dissector from FILE[:args] (repeatable)
      --dissect-filter=NAME  forward only the frames the dissector NAME accepts
      --list-dissectors      print the dissectors and exit
      --no-dissect           ignore every dissector
  -v, --verbose              verbose mode
  -V, --version              show version information
```

The radio options are the probe's, with the same names, values and
units (`probe/README.md`), so a radio set up for a probe run is given to
the sniffer as it stands, antenna delays in ticks included. `make check`
holds the two to each other.
`--sfd=decawave` (compiled in by `build.sh`, which defines
`DW1000_WITH_PROPRIETARY_SFD`; the default stays the standard SFD)
is how to hear nodes that use the Decawave SFD:
with it on, the receiver hears only the Decawave sequence.

`<dst_macaddr>` is written `00:1a:2b:3c:4d:5e`, six two-digit hex fields
and no other form, and is optional: give it to send frames over ethernet, `-w`
to write pcapng, or both. At least one of the two is required, since a
run with neither would capture and then discard every frame.

Every radio value is checked before the chip is touched, and a bad one
ends the program with the reason rather than being quietly clamped. The
accepted values are the driver's, in `<dw1000/dw1000_validate.h>`, and
`cmdline.c` calls straight into it: nothing here keeps a second copy of
the rules, so it cannot accept preamble codes the driver rejects. An
antenna delay left unset takes the driver's own; `-V` reports the
driver release this was built against, since that is the version this
program has.

`-P` (long form --prototype) must be 0 or in 0x05DD..0xFFFF: anything at or below
0x05DC would be read as a length by a receiving stack rather than as a
type, which is why the default is 9999 (0x270F) and not something
smaller.

`-v` prints a line per frame, with a dissector's reading of it appended
when one is loaded. Without it the program is quiet once
running, which is what you want at any real frame rate. That print
happens on the forwarding thread, not inside the receive callback,
where it would cost the radio time on every frame.

Everything a person reads (`-v`'s lines, the reception account, every
warning, the boot-time `raspi-gpio` hint and the tcpdump hint) goes to
stderr, never stdout. Stdout carries only the pcapng stream when `-w -`
is given, or `-V`'s version line, which prints and exits before any
capture is opened. That is what makes
`uwb-sniffer -w - <dst_macaddr> | wireshark -k -i -` work: nothing this
program prints for a person can land in the middle of the file.

Once the capture runs, stderr is written by a thread of its own, so a
stderr nobody reads (a pipe left unread, a terminal under Ctrl-S) never
holds the capture back. It costs lines instead: past 64 lines waiting,
`-v` lines, warnings and account lines are dropped, and a line
`N log line(s) dropped` takes their place once stderr moves again.

## Output: ethernet, pcapng, or both

Each captured frame carries a 32-byte header ahead of it on the wire,
little endian, starting with the magic `UWBS` and a version byte: a
sequence number that a receiver can use to see a gap, the driver's own
reported length (so a frame the ring had to truncate does not look like
a whole one), and the two loss counts below. A receiver checks the
magic and the version byte, and refuses a version it does not read.
`wire.h` is the header's byte-for-byte layout.

Frames that failed their CRC are captured too, always: there is no option
to leave them out. Such a frame is flagged, not dropped: its bytes are as
the chip kept them, FCS included, and none of them can be trusted. The
header's flags carry a bad-FCS bit (bit 3); in Wireshark `uwbs.bad_fcs`
shows it (filter on `uwbs.bad_fcs`), the frame raises the expert warning
"FCS failed at the sniffer", and the Info column says `(FCS failed)`. In
a pcapng file the packet's first comment begins `fcs=bad`, and the packet
carries the `epb_flags` option with bit 24 set (link-layer-dependent
error, CRC error, as draft-ietf-opsawg-pcapng-06 section 4.3.1 defines
it). How a reader displays that bit has not been checked.
A bad frame has no ranging bit. With `-v` the line says `BAD-FCS`.

`-w FILE` (or `-w -` for stdout) writes the same captured frames as a
pcapng file instead of, or as well as, sending them over ethernet:
wireshark or `tcpdump -r` read it with no dissector needed, unlike the
ethernet-wrapped output. `<dst_macaddr>` becomes optional once `-w` is
given: a run that only writes pcapng opens no ethernet socket at all.

Every frame also carries what the chip knew about it beyond its bytes:
the arrival timestamp, the two power estimates, the transmitter's clock
offset two ways (the time tracking's offset and interval, and the
carrier integrator, raw and converted), the first-path index and the
two noise figures. This costs about a dozen register reads a frame, on
by default; --no-metadata turns it off for a run that wants the highest
frame rate instead. On the wire it is the header's optional 40 bytes
after the first 32; in a pcapng file it is the packet's first comment,
which wireshark shows alongside the frame, for example:

```text
rx_time=317732323353 signal=-79.399dBm firstpath=-84.551dBm drift_ppm=2.763 carrier_ppm=2.009 fp=47684 noise=40/934
```

The packet's time in the pcapng file, in nanoseconds, is the chip's
arrival time anchored to the host clock: the time between two frames is
the chip's, exact to about 15.65 ps, where the host clock's reading of
each frame carries the jitter of the read. The absolute time is the host
clock's, re-taken at the first frame, after a gap of more than 1 s
between frames, and whenever the chip's time has moved more than 2 ms
away from it; a frame captured with `--no-metadata` has the host clock's
time and no chip time to anchor.

That line is for reading: it rounds the clock offsets to ppm and leaves
out the carrier integrator, the capture sequence number, the flags and
both loss counts. Every packet therefore carries a second comment, last,
holding the whole `UWBS` header the ethernet output sends, so a saved
file keeps everything the ethernet stream carries (a frame captured with
`--no-metadata` has this comment only). It is the text `uwbs:` followed
by the header bytes as lowercase hex, laid out as `wire.h` describes. To
decode one, strip the prefix and convert back, for example
`printf %s HEX | xxd -r -p` for the hex digits `HEX`.

`drift_ppm` and `carrier_ppm` are both the transmitter's clock against
this receiver's, positive when the transmitter runs fast; the raw
`RXTOFS` on the wire is the other way round, as the chip reports it
(`wire.h`). The carrier figure needs no option. The sniffer leaves the chip's
receiver re-enable (RXAUTR) off and the driver re-enables the receiver
once it has taken the frame's readings. With RXAUTR the chip re-enables
before the host sees a failed reception, so frames are lost uncounted
and the carrier integrator reads 0; without it every lost frame shows as
a counted error and the carrier figure is available. The receiver is
down for the host's reaction time after every frame, and a frame that
starts in that window is missed.

--count N stops the run after N frames have been delivered (past the
dissect filter and accepted by every output still open); --stats N
prints the reception account below every N seconds without stopping.
Both are unset (no limit, no periodic report) unless given.

--count must be at least 1: 0 and negative values are refused. An option
that takes a value (all but `--dissector`) is refused when given twice.

When the reader of an output goes away (wireshark closed on the end of
`-w - | wireshark -k -i -`, the file's disk full), the program does not
die on `SIGPIPE`: that output is reported once, closed, and not written
again, and the other outputs go on. When no output is left the run
ends with a warning saying so, and prints the reception account, which
lists per output the frames written and whether it failed. A busy
ethernet link (a full queue or an interrupted send) is not a failure:
those frames are dropped, counted in the account, and not counted by
--count. The exit status is
2 when any output failed during the run or closing one failed, and 0
otherwise.

Ctrl-C (or a `TERM`) stops the reader rather than killing the program
outright; the forwarder then sends what the ring still holds, and the
run prints its reception account on the way out:
how many frames were captured (good and bad-FCS counted apart) and
taken from the ring (which includes those the filter dropped and those
no output delivered; `delivered` counts the rest), how deep the ring ever
got, how many were lost to the ring falling behind or to the chip
overrunning, and how many receive errors the chip reported, broken
down by cause. Those two loss counts are kept apart because they are
fixed by different things: a ring loss means the host fell behind its
own forwarding, a chip overrun means the host fell behind the radio
itself. A run that ends on `--count`, or because no output is left,
keeps receiving until the reader sees the stop; those frames are stored
nowhere and are reported apart as `captured after the stop N`, not as
ring loss.

A second Ctrl-C (or `TERM`) abandons the drain: the forwarder stops at
the next frame, the run prints the same account without waiting for it,
adds a line `abandoned: N frame(s) left in the ring`, and exits at once,
with the same status as a run that finished. The account is given one
second to reach stderr; a stderr that is itself stalled loses it rather
than holding the exit. Use it when the first one
hangs because the reader of a pipe or the link is slow or has stopped
reading. The frames still in the ring are not sent, and a pcapng file
may end in a cut block when the forwarder was in the middle of writing
one; the first Ctrl-C keeps the file whole. A third signal changes
nothing.

Frame filtering is always off. There is no flag to turn it on: this
program never writes the PAN id or the addresses hardware filtering
matches against, so the only effect a filter switch could have is to
make the sniffer deaf to everything, silently.

## Dissectors

A dissector turns a frame's bytes into one line of text, and can say
whether a frame should be forwarded at all. It affects three things: the
`-v` line, the pcapng packet comment, and (only with
`--dissect-filter=NAME`, and only the one named) whether the frame goes
out. It cannot change what is
captured or written.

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

`--dissector` may be given more than once, and takes arguments after a
colon: `--dissector=./ieee802154.so:types=data,ack`. The path must
contain a `/`; a bare name is refused rather than looked for on the
library path, since this program normally runs privileged.
The arguments are at most 127 bytes; longer ones are refused, not cut.
`--list-dissectors` prints what is registered and exits without touching
the radio. Each line gives the dissector's name, its version, its route
(`loaded` or `compiled-in`), its hooks (`accept`, `describe`) and, where
they apply, a mark: `filter` on the one `--dissect-filter` selected (so
give both to see which), `shadowed by NAME` on a compiled-in dissector a
loaded one replaces.

A shared object exports one function, `uwb_dissector`, returning its
`struct dissector`; the struct's `abi` must equal `DISSECT_ABI` in
`dissect.h` or the dissector is refused with both numbers. A plugin
built against another header is rebuilt, not accommodated.

A name identifies one dissector per route: two compiled-in dissectors,
or two loaded ones, with the same name are refused. A loaded dissector
whose name equals a compiled-in one's *shadows* it. The sniffer then
consults the compiled-in one for nothing (not `accept()`, not
`describe()`, and `--dissect-filter=NAME` names the loaded one), and it
is reachable only through the loaded one.

For the line, dissectors loaded with `--dissector` are asked before
compiled-in ones; within each group the order is registration order, and
`--list-dissectors` prints them in that order, shadowed ones last. So a
specialist named on the command line takes the frames it claims, and the
compiled-in dissector gets the rest.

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
read them. `DISSECT_POWER_NONE` and `DISSECT_DRIFT_NONE` remain as values
inside a reading: no usable power estimate, no clock interval to measure
a drift over.

A frame that failed its CRC has `DISSECT_F_BAD_FCS`. It reaches the
dissector filter and `describe()` like any other frame, so a dissector
that does not look at the flag takes a bad frame for a good one; one that
parses addresses out of it is reading bytes that cannot be trusted.

`sniffer/dissectors/ieee802154` is a worked example, useful in its own
right (every frame here is 802.15.4-shaped) and the reference for
writing another: it parses the 802.15.4-2003 and -2006 headers (frame
versions 0 and 1) and takes any other version, and any frame that
failed its FCS, for a frame it cannot account for; it registers both
ways from one source file, uses all three hooks, and its `Makefile`
documents the interface a dissector tree must present. A dissector
for a protocol *inside* the frame belongs in
that protocol's own repository, so that it includes the layout's real
definition instead of keeping a second copy; `sniffer/DESIGN.md` says
why the interface is shaped to allow that.

`--dissect-filter=NAME` is off by default, and takes one name, once: the
dissector `NAME` alone decides which frames are forwarded, and no other
`accept()` is called. The name must be one `--list-dissectors` shows, and
that dissector must have an `accept()` hook; otherwise the sniffer stops
before the capture starts, as it does for `--no-dissect`, which leaves no
name to give. Dropping a frame before the `sendmsg(2)` that would have
carried it is the one thing a dissector can do that wireshark on the far
side cannot, but whether it pays depends on the traffic: it spends
dissector time to save a syscall. The reception account is how to decide,
not this paragraph: it counts what the filter dropped in a line of its
own, `filter 'NAME' (loaded): dropped N`.

## Reading the ethernet output in wireshark

The pcapng output needs nothing: link type 195 is IEEE 802.15.4 with FCS
and wireshark dissects it already. The ethernet output is the one that
would otherwise arrive as bytes nothing understood, and
[`wireshark/uwbs.lua`](wireshark/uwbs.lua) is for that: it reads the
`UWBS` header, makes every field filterable (`uwbs.lost_ring > 0`,
`uwbs.power_signal < -90000`, `uwbs.truncated`), and hands the frame
itself to wireshark's 802.15.4 dissector.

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

The radio runs double buffered by default, and frames are forwarded from
a ring rather than from the callback that received them. Both are
lessons taken from `probe`, which arrived at them the hard way; the
driver's own guide
([`../hw/drivers/dw1000/README.md`](../hw/drivers/dw1000/README.md),
"Double buffered receive") is where they are written down.
--no-dblbuff falls back to single buffering without a rebuild, which
costs the chip being deaf for the whole read-out of every frame; nothing
else about how a frame is handled changes with it.

`dblbuff` means the driver re-enables the receiver in the good-frame
path *before* it calls back, so the next frame lands in the other buffer
while this one is read out, and it toggles the host side buffer pointer
as soon as the callback returns. Two things follow. The callback must
not re-enable the receiver, so the receiver is armed exactly once,
before the loop. And everything the frame is wanted for must be read out
before the callback returns, because `RX_BUFFER` swings with the
pointer.

That second obligation is what the ring is for. `eth_send()` is a
blocking `sendmsg(2)` and the pcapng output a `write(2)`; doing either
inside the callback would hold the callback open across the kernel while
the next frame is already arriving. So the program runs two threads.
The reader, at the real-time priority the program asks for at start-up,
waits on the chip's interrupt, and its callback copies each frame into a
ring slot and returns. The forwarder, at normal priority, takes frames
out of the ring and runs the dissectors and the outputs. The ring is
the only thing they share, behind one lock in `capture.c`, and the
reader never waits for the forwarder to make room: a slow output costs
ring entries, not the chip's attention.

A frame that reached the host can still be lost, in one place: if the
forwarder falls more than the ring's depth (16) behind the radio, the
oldest entries are overwritten. That is counted, and the reader says so
on stderr when the count moves: `lost N frame(s): forwarding fell behind
the radio`. An overrun on the *chip* (both buffers held and a third
frame arriving) loses frames too, but earlier and for a different
reason, so it is counted and reported separately: the driver recovers it
and reports it through the `rx_error` callback, which re-arms nothing
because the driver keeps the receiver on itself. That callback is not optional under double buffering, as
`dw1000_initialise()` refuses `dblbuff` without one.

Whether the ring's depth of 16 is enough for a given run is measured,
not guessed: the reception account (`--stats N`, or when the run ends)
reports the high-water mark out of 16 alongside the overrun count. A
mark that stays low has room to spare; a mark that reaches 16 means a
dissector or an output is too slow for the traffic, and the overrun
count then says how many frames that cost.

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

That captures the ethernet frames, header and payload alike; nothing on
the receiving host understands the `UWBS` header or the 802.15.4 frame
inside it, since no dissector exists for either. For that, capture
locally instead and hand the file straight to wireshark, with no
ethernet destination and no socket opened:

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

The build is optimised (`-O2 -g`) rather than debug (`-g -O0`), because
how much of the radio's frame rate the host keeps up with is the one
number this program is judged on.
`OPTFLAGS='-O0 -g' sh sniffer/app/unix/build.sh` overrides it for a
build to step through.
