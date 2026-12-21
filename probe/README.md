# Probe

An instrument, not a protocol. It runs one two-way-ranging exchange
between two nodes, writes down every timestamp the chip reported and
what those timestamps make of the distance, and exits. Or it runs one
node alone (transmitting, listening, or idle) and writes down what its
die temperature does meanwhile. Where a ranging
stack decides what to do about a measurement, this only records it, so
that when a stack disagrees with the bench there is something to compare
against that has no opinion.

This file is the *how*. [`DESIGN.md`](DESIGN.md) is the *why*: what the
exchange looks like, what each timestamp means, and why the pieces are
split the way they are.

## The roles

Each role answers one question. A variant of a question is an option of
its role, not a role of its own (`twr --listen`, `seq --listen`,
`--len`, `temperature --settle`).

```text
probe
├── one node alone
│   ├── check: can this node be measured?
│   ├── temperature: what does the die do, the radio stopped?
│   ├── rx: what does a listening receiver take, and the die?
│   ├── tx: a plain traffic source, one frame a slot
│   ├── dsend: what delayed-send lead can this host afford?
│   └── spitime calls: what does each driver call cost?
├── one node, a tx sender on the air
│   ├── rxclear: what does a status clear do to a held frame?
│   └── spitime events: what does a frame or a completion cost?
├── two nodes, one log each
│   ├── twr init, twr resp: the distance, every timestamp
│   └── seq send, seq receive: a frame after a given history
└── read-backs: info, config, power
```

| Role             | Its options                                                                   | Its lines                               |
| :--------------- | :---------------------------------------------------------------------------- | :-------------------------------------- |
| `check`          | `--air`, `--force`                                                            | `CHECK`                                 |
| `temperature`    | `--settle`, `--settle-*`, `--rxoff`                                           | `TEMP`, `SETTLE`, `RXOFF`               |
| `rx`             | `--settle`, `--settle-*`, `--rxauto`                                          | `TEMP`, `SETTLE`                        |
| `tx`             | `--gap`, `--len`, `--jitter`                                                  | `TEMP`                                  |
| `dsend`          | `--lead`, `--gap`, `--io`, `--cpu`                                            | `TEMP`                                  |
| `spitime calls`  | none of its own                                                               | `SPITIME`, `SPIOP`                      |
| `spitime events` | `--rearm-stamp`                                                               | `SPITIME`, `SPIOP`, `REARM`             |
| `rxclear`        | none of its own                                                               | `RXCLEAR`                               |
| `twr init`       | `--ss`, `--warmup`, `--settle`, `--settle-*`, `--cir`, `--len`, `--gap`, `--listen=poll:…`, `--rxauto`, `--rearm-stamp` | `SETTLE`, `TWR`, `CIR`, `STATS` |
| `twr resp`       | `--ss`, `--cir`, `--len`, `--reply-lead`, `--reply-wait`, `--listen=report:…`, `--rxauto`, `--rearm-stamp` | `READY`, `TWRR`, `CIR`, `STATS` |
| `seq send`       | `--leads`, `--gap`, `--rxon`, `--idleoff`, `--cancel`, `--len`, `--listen`, `--dsweep`, `--sweep`, `--onsweep`, `--force` | `SEQ`, `TEMP`, `SEQTX` |
| `seq receive`    | `--rxauto`, `--rearm-stamp`                                                   | `SEQ`, `SEQRX`                          |

Every role also takes the radio options and writes `SETUP`, `PARAMS`
and `END` ([A run's log reproduces it](#a-runs-log-reproduces-it)).
`--rxauto` stands for the pair `--rxauto`, `--no-rxauto`, and
`--settle-*` for the four `--settle-` values. `--help` is the full list.

## What is here

```text
probe/
  DESIGN.md              the reasoning
  include/dw1000/probe/  the API
                         record.h     the record, the line formats, the
                                      status values
                         role.h       the role names
                         settle.h     the settle rule and its parameters
                         radio.h      the radio options, their checks and
                                      the SETUP line
                         exchange.h   twr init, twr resp and their
                                      parameters
                         solo.h       tx, rx, temperature, the read-backs
                         seq.h        the seq role, its sender and its
                                      receiver
                         listen.h     a radio history before a frame,
                                      the --listen option's
                         spitime.h    the spitime role
                         check.h      the check role
                         rxclear.h    the rxclear role
                         run.h        a run's values (struct
                                      dw1000_probe_params), its PARAMS
                                      and END lines
                         args.h       the words of a run into those
                                      values: the grammar, one table
                         callbacks.h  the four radio callbacks, with the
                                      receiver re-arm
                         osal.h       what a host supplies
  src/                   role.c, record.c, settle.c, fmt.h, random.h
                                      (no <dw1000/dw1000.h>)
                         fmt.h        the `-` rule for a string field
                                      (private)
                         random.h     the generator of the tx jitter and
                                      the stress (private)
                         radio.c      the radio options' spelling and
                                      checks, and the SETUP line
                         exchange.c   the two-node exchange
                         capture.c    the event pass, the radio
                                      callbacks, the capture ring, the
                                      counts and the CIR read
                         capture.h    the ring and the counts (private)
                         solo.c       tx, rx, temperature, and the
                                      read-backs
                         stress.c     the dsend role's preemption stress
                         stress.h     its entry points (private)
                         seq.c        the seq role
                         spitime.c    the spitime role
                         check.c      the check role
                         rxclear.c    the rxclear role
                         run.c        the run's values and lines
                         args.c       the grammar's two tables, the
                                      parser and the usage text
  tools/seq-analyse.rb   the seq role's analysis, on the host
  port/{posix,zephyr}/osal/src/osal.c
  app/unix/              the Raspberry Pi application, and build.sh
```

The split is the point. `record.c`, `role.c`, `settle.c`, `fmt.h` and
`random.h` are free of `<dw1000/dw1000.h>`, so the line format and the
settle rule can be proved with no chip, no driver and no radio at all,
which is what `make tests` does. `radio.c`, `exchange.c`, `capture.c`,
`solo.c`, `stress.c`, `seq.c`, `spitime.c`, `check.c`,
`rxclear.c`, `run.c`
and `args.c` are not free of it: they drive the chip, or take its
configuration. The
probe's OSAL implements `include/dw1000/probe/osal.h` and nothing
else: sleep, wait and wake, threads and pinning, and the line sink.

The probe's state (the capture ring, the counts, the stress) is
file-static: one chip instance per process.

The same `src/` is what a Zephyr application builds, over
`port/zephyr`'s probe OSAL: not a second implementation. Every role and
every read-back lives here, so two applications differ only in how a
value reaches the role; see [Two platforms, one instrument](#two-platforms-one-instrument).

## Running it

Build for a Raspberry Pi with a DW1000 attached:

```sh
sh probe/app/unix/build.sh                    # -> build/probe
BITTERS=/elsewhere/bitters sh probe/app/unix/build.sh -o /tmp/probe
OPT=-O0 sh probe/app/unix/build.sh             # for a debugger
```

The build is optimised, `-O2`, unless `OPT` says otherwise.

`-n` prints the compiler command without compiling. It needs
[bitters][bitters] 1.3.4 or later (default `$HOME/Repos/bitters`; an
older one is a build error, since the reset line asks for no pull) and
Linux, since
bitters reaches the GPIO and SPI character devices directly.

```text
usage: probe [options] <role> <arguments> [options]
  options anywhere, -- ends them; a duration takes its unit: us, ms or s

roles:
  twr init <own_addr> <peer_addr> <count>
                        the exchange's initiator: it records (TWR lines)
  twr resp <own_addr> <count>
                        the exchange's responder: it answers whoever polls it
  tx <count>            send frames, one a slot: a plain traffic source
  rx [<duration>]       listen, counting the frames received and rejected
  temperature [<duration>]
                        the radio stopped, sample the die
  seq send <cycles>     how does a frame sent after a given radio history look
                        to another chip? cycles of frames, each after its own
                        (SEQTX lines)
  seq receive <duration>
                        the stamps of the sender's frames (SEQRX lines), the
                        rejected counted by reason
  spitime calls <count>
                        time each driver call, no partner (SPIOP lines)
  spitime events <count>
                        time the event pass and the turnaround, a sender on
                        the air (SPIOP lines)
  check [<reads>]       can this node be measured? one CHECK line a check, the
                        verdict the exit status; sends nothing without --air
  rxclear               what a status clear does to a frame, both buffers
                        held, a sender on the air (RXCLEAR lines)
  dsend <count>         what delayed-send lead can this host afford under a
                        chosen load? every frame a delayed send; the END line
                        says
  info                  read-back: chip and lot id, OTP references, radio,
                        power
  config                read-back: the radio configuration off the chip
  power                 read-back: the applied transmit power off the chip

arguments:
  <own_addr>            twr init, twr resp: this node's address, in hex
                        (0xc939); 0x0001 to 0xffff
  <peer_addr>           twr init: the responder's address, not own_addr;
                        0x0001 to 0xffff
  <count>               twr init: the exchanges counted, after the warm-up; 1
                        to 9223372036854775807
  <count>               twr resp: the most POLLs to answer, the initiator's
                        warm-up included; it stops when the initiator does; 1
                        to 9223372036854775807
  <count>               tx, dsend: the frames to send; 1 to
                        9223372036854775807
  <duration>            rx: how long to listen; none with --settle; 1s to
                        4294967s
  <duration>            temperature: how long to sample; 0s, or none, one
                        reading; none with --settle; 0s to 4294967s; default
                        0s
  <cycles>              seq send: the cycles to send; 1 to 536870911
  <duration>            seq receive: how long to listen; 1s to 4294967s
  <count>               spitime calls, spitime events: the samples of each
                        operation; 1 to 100000
  <reads>               check: the DEV_ID reads of spi_read, spi_rx and
                        spi_tx; speeds makes a tenth at each speed; 1 to
                        10000000; default 10000

options:
  --channel=N           every role: 1 2 3 4 5 7; default 5
  --bitrate=KBPS        every role: 110 850 6800; default 6800
  --prf=MHZ             every role: 16 64; default 64
  --preamble=SYMBOLS    every role: the preamble's length; default 128
  --pac=SYMBOLS         every role: 8 16 32 64; default 8
  --code=N              every role: the preamble code, both ways; default 10
  --tx-code=N           every role: the preamble code, sending
  --rx-code=N           every role: the preamble code, receiving
  --sfd=decawave|standard
                        every role: the SFD; no default, required on the air
  --antenna-delay=TICKS
                        every role: both ways, device ticks; the platform's by
                        default
  --tx-antenna-delay=TICKS
                        every role: sending, device ticks
  --rx-antenna-delay=TICKS
                        every role: receiving, device ticks
  --power=DB|auto       every role: the transmit power, dB; 0 to 30.5 on the
                        0.5 dB grid, or auto; default auto
  --dblbuff             every role: double-buffered receive
  --no-dblbuff          every role: single-buffered receive
  --rxauto              twr init, twr resp, rx, seq receive: the chip
                        re-enables the receiver itself (RXAUTR)
  --no-rxauto           twr init, twr resp, rx, seq receive: the driver
                        re-enables it
  --rearm-stamp         twr init, twr resp, seq receive, spitime events: the
                        driver dates each re-enable, one SPI access more a
                        frame; spitime events prints them on a REARM line
  --ss                  twr init, twr resp: single-sided, three frames; both
                        ends must agree
  --warmup=N            twr init: the exchanges run first and not counted;
                        after --settle's; 0 to 100000; default 5
  --cir                 twr init, twr resp: a CIR line for each frame of an
                        exchange this node receives; slows the replies
  --len=OCTETS          twr init, twr resp: each frame this node sends padded
                        to this PSDU length, CRC included, when shorter; none
                        by default; 14 to 127
  --gap=DURATION        twr init: between two exchanges, from the end of one;
                        covers the CIR lines' write at both ends; 1us to
                        2357999us; default 20ms
  --reply-lead=DURATION
                        twr resp: RESPONSE a delayed send, its RMARKER this
                        long after the POLL's RX timestamp; 2ms to 18ms,
                        narrowed by the frame's airtime
  --reply-wait=DURATION
                        twr resp: RESPONSE sent at once, once the host has
                        waited this long from taking the POLL; 2ms to 18ms,
                        narrowed by the frame's airtime
  --listen=FRAME:LISTEN[,IDLE]
                        twr init: before the frame this node sends, poll
                        alone: the receiver on LISTEN, then off, the radio
                        idle IDLE (from 0us, 0us when left out), then the POLL
                        at the gap's end; LISTEN and IDLE together at most
                        --gap less 100us; 1us to 4294967295us
  --listen=FRAME:LISTEN[,IDLE]
                        twr resp: before the frame this node sends, report
                        alone: the receiver on LISTEN, then off, the radio
                        idle IDLE (from 0us, 0us when left out), then the
                        REPORT at its time; LISTEN and IDLE together at most
                        the report delay less 100us; 1us to 1900us
  --gap=DURATION        tx: between two frames' slots, on an absolute
                        schedule; 0us to 4294967295us; default 10ms
  --len=OCTETS          tx: each frame padded to this PSDU length, CRC
                        included; 10 octets by default; 14 to 127
  --jitter=DURATION     tx: each frame a random 0 to this less 1 us late in
                        its slot; 1us to 4294967295us
  --gap=DURATION        dsend: between two frames' slots, on an absolute
                        schedule; required; 0us to 4294967295us
  --lead=DURATION       dsend: each frame a delayed send this long after the
                        read that dates it; above the preamble's airtime;
                        required; 1us to 40ms
  --io[=keep|rearm]     dsend: listen between the sends, kept up by the driver
                        (keep, alone) or re-armed by the callbacks; default
                        none
  --cpu=BUSY/PERIOD     dsend: a thread above the sender, on its processor,
                        busy BUSY of every PERIOD; 1us to 1s
  --settle              rx: listen until the die settles, not for <duration>
  --settle              temperature: sample, the radio stopped, until the die
                        settles, not for <duration>
  --rxoff=N             temperature: N times: the receiver on, then off and
                        the die read after each of 0, 50us, 200us, 1ms, 20ms
                        and 200ms (RXOFF lines), not sampled; 1 to 100000
  --settle              twr init: first, exchanges not counted until both dies
                        settle (SETTLE lines, die=init and die=resp), then the
                        warm-up
  --settle-window=DURATION
                        rx, temperature: a window's length, whole seconds;
                        implies --settle; 1s to 4294967295s; default 30s
  --settle-window=DURATION
                        twr init: a window's length, whole seconds; implies
                        --settle; 1s to 4294967295s; default 30s
  --settle-windows=N    rx, temperature: the windows whose means must agree;
                        implies --settle; 2 to 16; default 4
  --settle-windows=N    twr init: the windows whose means must agree; implies
                        --settle; 2 to 16; default 4
  --settle-threshold=DEG
                        rx, temperature: their spread below this, degrees, two
                        decimals at most; implies --settle; 0.01 to 655.35;
                        default 0.2
  --settle-threshold=DEG
                        twr init: their spread below this, degrees, two
                        decimals at most; implies --settle; 0.01 to 655.35;
                        default 0.2
  --settle-give-up=DURATION
                        rx, temperature: stop trying after this long, whole
                        seconds; implies --settle; 1s to 4294967295s; default
                        900s
  --settle-give-up=DURATION
                        twr init: stop trying after this long, whole seconds;
                        implies --settle; 1s to 4294967295s; default 900s
  --leads=LONG,SHORT    seq send: the long and the short lead; the short at
                        least 1ms and below the long; 1us to 40ms; default
                        17ms,2ms
  --gap=DURATION        seq send: after each frame's completion, before the
                        next frame; 1us to 40ms; default 10ms
  --rxon                seq send: the receiver on between the sends
  --idleoff             seq send: the Y and W frames too
  --cancel              seq send: the C send too, armed and taken back
  --len=OCTETS          seq send: every frame padded to this PSDU length, CRC
                        included, when shorter (19 octets by default); 14 to
                        127
  --listen=LISTEN[,IDLE]
                        seq send: the L frame too: the receiver on LISTEN,
                        then off, the radio idle IDLE (from 0us, 0us when left
                        out), then the frame at once; 1us to 40ms
  --dsweep=DURATION,...
                        seq send: a D frame at each lead; 1us to 40ms
  --sweep=DURATION,...  seq send: a W frame after each idle time; 1us to 40ms
  --force=BLOCK,...     seq send: hold these blocks on for the run, the idle
                        included: the system clock (sys), the receive clock
                        (rx), the PLLs (pll), the regulators (ldo)
  --onsweep=DURATION,...
                        seq send: a V frame after each time the receiver is
                        on; 1us to 40ms
  --air                 check: spi_tx sends a frame every 32 reads: frames on
                        the air
  --force               check: run on past a failed bring-up, to diagnose it

this host's options, every role:
  --node=NAME           the origin node= every line carries;
                        default: this host's name
  --run=ID              the run's id, run= on every line; default:
                        UTC time to the second and the node,
                        20261215T143201-rpi-a
  --rt                  the probe's threads SCHED_FIFO, below the
                        kernel's interrupt threads, its memory
                        locked; wants root
  --help                this, and exit
  --version             the probe's driver and bitters, and exit
  (--dblbuff is this host's default, --no-rxauto too; the
  antenna delays default to 16475 ticks each way)
```

Rules across options and values narrow some of the ranges above:

| What                         | The rule                                                        |
| :--------------------------- | :-------------------------------------------------------------- |
| `twr init --gap`             | four times the gap plus the longest attempt (two send settles of 50ms, two frame timeouts, the REPORT pause) below the responder's 10s POLL wait, so that 3 POLLs lost in a row do not end its run: 2357999us at most, 2355999us with `--ss --cir` |
| `--reply-lead`, `--reply-wait` | 2ms to 18ms (the host's setup to the frame timeout less it); once the radio is up, narrower by the frame's airtime at each end; the two exclude each other |
| `seq send <cycles>`          | at most 4294967295 over the frames a cycle sends: 536870911 for the 8-frame cycle, fewer with each option that adds frames |
| `--dsweep`, `--sweep`, `--onsweep` | eight values at most                                      |
| `--force`                    | `sys`, `rx`, `pll`, `ldo`, each once, joined by `,`; refused by a probe whose driver lacks `DW1000_WITH_TEST_FORCE` |
| `--io`                       | `none`, `keep` or `rearm`; `--io` alone is `keep`; without the option, `none` |
| `--cpu`                      | BUSY below PERIOD                                               |
| `--settle-*`                 | `--settle-window` times `--settle-windows` at most `--settle-give-up` |
| `--node`, `--run`            | 1 to 63 octets, no whitespace                                   |

With `--rxauto` double buffered, the receive and first-path power
fields of the lines (`init_rx`, `init_fp`, `resp_rx`, `resp_fp`) print
`-` (unknown), as `carint` does: the driver reports both powers as
`-INFINITY`, which the probe drops.

`--rxauto`'s "after each frame" is not the single-buffered case: there
`RXAUTR` re-enables the receiver after a failed reception only, and the
probe re-enables it after a good frame.

`--help` prints the text above and `--version` the driver and bitters
releases. The text is made from the table the parser reads
(`probe/src/args.c`, `<dw1000/probe/args.h>`), the library's, for any
shell to call: one row per option, its roles, its range and its
default. An option goes anywhere, before the role, between its
arguments or after them; `--` ends the options. An option a role does
not take is refused, not ignored, and so is one given twice; each
refusal is one line naming the role, the option and what it takes:

```text
probe: tx: --gap=10: a duration takes its unit, us, ms or s, 0us to 4294967295us
probe: tx: --rxauto does not apply (only to twr init, twr resp, rx, seq receive)
```

| Value    | Typed as                         | Read as                                    |
| :------- | :------------------------------- | :----------------------------------------- |
| duration | `10ms`, `1.5ms`, `300us`, `60s`  | a number and its unit, `us`, `ms` or `s`; a whole number of microseconds, of seconds where the field holds seconds (`rx 60s`, `--settle-window=30s`); a bare number is refused |
| count    | `30`                             | a whole number; every role's count is its positional argument |
| address  | `0xc939`                         | hex only: `0x` then 1 to 4 hex digits, `0x0001` to `0xffff` |
| list     | `--sweep=100us,0.2ms`            | durations joined by `,`, eight at most     |
| pair     | `--leads=17ms,2ms`, `--cpu=300us/1ms` | two durations                         |
| listen   | `--listen=report:400us,100us`, `--listen=400us` | a frame (twr), a listen and the idle after it, the idle 0us when left out |

The PARAMS keys keep their unit in their names (`gap_us`, `seconds`,
`settle_window_s`), whatever unit the command was typed in.
`--gap` is one name for four values, each its role's: between two
exchanges (twr init), between two frames' slots (tx, and dsend, which
requires it), after each frame (seq send). The radio options are the sniffer's
too, spelt and valued the same (`make check` holds the two together),
so a radio set up for a probe run is given to the sniffer unchanged.
`build.sh` compiles the Decawave SFD in, and a run uses it only when
given `--sfd=decawave`. The SFD has no default: a command that sends or
listens (every role but `temperature`, `check` without `--air` and the
read-backs `info`, `config`, `power`) is refused without `--sfd`, before
the chip is touched, because the two SFDs do not hear each other. The radio is validated by the
driver's own rules before the chip is touched, so a preamble code that
does not suit the PRF, say, is a usage error that names the reason. So
is a bit rate and preamble length with no UM 2.12 Table 32 row: 64
symbols at 6.8 Mbps, 128 to 1024 at 850 kbps and 6.8 Mbps, and above 1024
at 110 kbps are the covered pairs. The command is refused before the chip
is touched, with the words "the driver refuses this combination: a
preamble code must suit the PRF (1..8 at 16 MHz, 9..24 at 64 MHz, UM
10.5), and the preamble length the bit rate (64 at 6.8M, 128 to 1024 at
850k and 6.8M, above 1024 at 110k, UM table 32)". An
antenna delay is calibrated on one channel: on another, give the run
its own. `info`, `config` and `power` bring
the radio up, print what the chip holds and exit: the chip and lot id
with the OTP calibration references, the radio configuration read back,
and the applied transmit power. A role run prints the configuration
and the power first, so every run's log says what the radio was.

Start the responder first; it waits, so the order matters. Its count
is a ceiling: it stops when the initiator does, or after that many
POLLs, the initiator's warm-up included (five by default), so give it
at least the initiator's count plus the warm-up, and under the
initiator's `--settle` room for the settle phase too.

```sh
# on the responder
probe --node=rpi-d --sfd=standard twr resp 0xd000 1000

# on the initiator: it records
probe --node=rpi-c --sfd=standard twr init 0xc000 0xd000 30
```

The responder answers a POLL at once by default (`immediate`). Two
options give it a reply time instead, the same in both, so that two
runs differ in how RESPONSE is timed and in nothing else:

| Mode        | Option            | RESPONSE leaves                                   |
| :---------- | :---------------- | :------------------------------------------------ |
| `immediate` | none              | as soon as the host gets to it                    |
| `lead`      | `--reply-lead=T`  | at DX_TIME = POLL's RX timestamp + T (a delayed send) |
| `wait`      | `--reply-wait=T`  | at once, after the host waits T from the rx_ok that took the POLL |

```text
t_rp                   rx_ok (host)
│◄── POLL tail, IRQ ──►│
│◄─────────────── T ────────────────►│ lead: RESPONSE RMARKER
                       │◄─────────────── T ────────────────►│ wait: its send starts
```

`lead` is exact on the chip: `t_sr` is `t_rp` plus T on the 512-tick
grid, plus the antenna delay. `wait` is timed on the host, from the
rx_ok's host time (no SPI read is added), so its reply time is at
least T, more by the POLL's tail after its RMARKER, the interrupt
latency and the send. T is refused below one frame's airtime plus the
host's setup (2ms, `DW1000_PROBE_TWR_REPLY_SETUP_US`) and above the
frame timeout less both, so that RESPONSE still lands inside the wait
the initiator gives it; the airtime part is checked once the radio is
up. A `lead` start the chip finds already past is refused as too late:
no RESPONSE, the initiator's record `no-response`, the TWRR line
`sent=none`, and the count printed at the end. The initiator takes no
option: REPORT carries the mode and T, and its `TWR` line prints them.
FINAL, the initiator's, is not affected.

`--listen=FRAME:LISTEN[,IDLE]` puts a radio history before one frame
this node sends: the receiver up for LISTEN (no timeout), then taken
down by one `TRXOFF` and the radio idle for IDLE, then the frame
written and sent at its time. IDLE left out is 0us: the send's own idle
then takes the receiver down just before it writes the frame, so the
chip sends it straight after listening, as the double buffered path
does. It separates a sender's idle state from the acquisition of its
frame (`DW1000.md`, "A long frame sent more than about 100 µs after a
TRXOFF loses its data"), and measures how long an idle before a long
frame stays clean. Each end takes the frame it sends whose time the
exchange leaves free: the initiator its POLL (`--listen=poll:…`),
inside `--gap`; the responder its REPORT (`--listen=report:…`), inside
the 2 ms pause (4 ms single-sided under `--cir`; the limit stays the
2 ms one's). The frame keeps its time: the window is scheduled back
from it, and ends where the frame's writes begin:

```text
        initiator                                     responder
            │                                             │
  ┬         │ the last exchange's end                     │
  │         │                                             │
  │ --gap   │ ▓▓▓ LISTEN: the receiver on                 │
  │         │ ░░░ IDLE: TRXOFF, the radio idle            │
  │         │ the POLL written, sent                      │
  ┴         │ ── POLL ──────────────────────────────────▸ │  t_sp t_rp
            │ ◂────────────────────────────── RESPONSE ── │  t_sr t_rr
            │ ── FINAL ─────────────────────────────────▸ │  t_sf t_rf  ┬
            │                 LISTEN: the receiver on ▓▓▓ │             │
            │            IDLE: TRXOFF, the radio idle ░░░ │             │ 2 ms
            │                    the REPORT written, sent │             │
            │ ◂──────────────────────────────── REPORT ── │             ┴
```

| FRAME | End | The frame's time | LISTEN + IDLE at most |
| :-- | :-- | :-- | :-- |
| `report` | twr resp | the pause after the exchange, 2ms (4ms with `--ss --cir`) | 2ms less 100us: 1900us |
| `poll` | twr init | the end of `--gap`, the gap holding the two; the first POLL after them | `--gap` less 100us: 19900us at the default |
| `response` | twr resp | refused: it answers the POLL the receiver just took, after the reply time the exchange measures | |
| `final` | twr init | refused: it answers the RESPONSE, after the initiator's reply time | |

The 100us is the host's time to take the receiver down and write the
frame after the window (`DW1000_PROBE_TWR_LISTEN_MARGIN_US`). A value
past the range is refused naming it, as is the frame the other end
sends. A frame the receiver takes in the window is not expected: it is
dropped and counted in the STATS line's `drop_unwatched`. Without the
option nothing is written. Under `--cir` a POLL whose gap the CIR
lines' write left too short for the listen goes after it, late.

Settling a node needs no peer, since its receiver being on is what heats
it; a transmitter heats the far end instead. `temperature --settle` is
the other side, the radio stopped: it samples until the die has settled
idle, the baseline a run starts from:

```sh
probe --node=rpi-d --sfd=standard --settle rx                 # until settled, or 15 min
probe --node=rpi-c --sfd=standard --gap=10ms tx 3000          # 30 s of frames
probe --node=rpi-d --settle temperature        # settled idle, or 15 min
```

How soon after the receiver stops does a die read hold? `temperature
--rxoff=N` answers it: N repetitions, each a cycle per delay (0, 50 us,
200 us, 1 ms, 20 ms, then 200 ms, the reference). A cycle starts the
receiver, keeps it on 20 ms, reads the die with it on (a read the
driver refuses, so its keys print `-`), takes it down (the event pass,
then `TRXOFF`) and reads again once the delay has passed:

```text
rx start ─ 20 ms on ─ read ─ pass ─ TRXOFF ─ delay ─ read
                      (on)                          (off)
```

Each off read thus follows the same history. A delay below 2 ms is
waited on the clock, a longer one asleep, and every read says the time
the host measured, so the line shows how near each delay a host came.
It is the one role that reads sooner than 1 ms after the stop, on
purpose: every other die value is read with the chip idle, at least
1 ms after the receiver stopped (see Output, `TEMP`).

```sh
probe --node=rpi-d --rxoff=100 temperature     # 100 RXOFF lines, ~35 s
```

A ranging pair settles with its own exchanges: `twr init --settle`
runs exchanges, uncounted and not recorded, until both dies have
settled under the same rule (`--settle-*`, 4 windows of 30 s within
0.2 °C, giving up at 15 min), then its warm-up and its counted
exchanges. Its own die's series is its reading of each exchange, taken
1 ms after its receiver stopped; the responder's is the one each REPORT
brings, read after the exchange before.
Each die is sampled once a second, the first exchange after each
second taking its reading, and a die whose reading an exchange did not
bring is sampled on the next. A die with no reading at all (nobody
answering) gives up by the clock. Each closed window is a `SETTLE`
line naming its die, `die=init` or `die=resp`, `elapsed=` from the
phase's start; `END` says each die's verdict and how many exchanges
the phase took. The warm-up and the counted exchanges follow whatever
the verdict, the warm-up after the phase, and the `STATS` line counts
the frames of those alone. The POLL of every uncounted exchange, the
phase's and the warm-up's, says so (a flag octet after its header), and
for such an exchange neither end writes a line, `TWRR` or `CIR`: the
responder serves it as any other and counts it in its END's
`uncounted=`; the initiator counts them in its own `END`'s
`uncounted=`, with how many were answered in full and how many heard
no RESPONSE (below, the responder's `END`). Its count must cover the phase all the same: at one
exchange a 20 ms gap and an attempt apart, 15 minutes of them is tens
of thousands.

```sh
probe --node=rpi-d --sfd=standard twr resp 0xd000 100000
probe --node=rpi-c --sfd=standard --settle twr init 0xc000 0xd000 1000
```

### Delayed sends: `dsend`

`dsend` answers one question: what delayed-send lead can this host
afford under a chosen load? Every frame is a delayed send carrying its
timestamp, `--lead` after the read that dates it, on `tx`'s schedule,
one every `--gap`; both are required. It measures how long each first
attempt took, from the read that dated it to the `SYS_TIME` read after
the start was accepted (or, refused, after the `TRXOFF` that cancels
it), and how many the chip refused as too late. The load it runs under is chosen, the
same on a Pi and on a board:

```sh
probe --node=rpi-c --sfd=standard --lead=300us --gap=2ms dsend 5000   # baseline
```

- **baseline**, neither option: the receiver off, nothing else running.
- **+io**, `--io`: the receiver on for the whole run, with a peer
  flooding it through its own `tx` role, so that its frames arrive as
  interrupts and read-outs while this node sends. `--io=keep`, which
  `--io` alone means, has the driver keep it up (`rx_keep_on`, set for this run
  alone and only by `dsend`; no other role sets it), back after every
  frame heard and every completion.
  `--io=rearm` does what the stacks do instead: no keep-on, the
  probe's callbacks starting the receiver again after a
  completion, an error or a timeout, so that the probe measures their
  way of listening.
- **+cpu**, `--cpu=BUSY/PERIOD`: a thread above the sender's priority,
  on its processor, busy BUSY us of every PERIOD us on average, BUSY
  below PERIOD; it
  preempts the send anywhere, its timed part included, as a busy stack
  does. The idle time between two busy spells is jittered, half to one
  and a half times its mean: a strict period would lock to the sends'
  schedule and only ever delay when they start. On a
  POSIX host (the Pi) it is `SCHED_FIFO`, with the sender pinned beside
  it, which wants root: without it the run is refused before it sends.
  A stress that would land at or above the kernel's threaded interrupt
  handlers (`SCHED_FIFO` 50) is refused too.
- **rt**, `--rt`, which every role takes: not a load but a change of
  instrument, so it is off unless asked for, and every run says which
  it had: `rt=` on its `PARAMS` line, as asked, and `sched=` on its
  `SETUP` line, as the kernel has it (`fifo/48` under `--rt`, `fifo/49`
  under a plain `chrt -f 49`, `other` for an ordinary thread). The
  probe's threads, the sender (which runs every
  role, and takes the chip's events itself) and bitters' GPIO thread, run
  `SCHED_FIFO` 48 with the memory locked;
  `--cpu`'s stress, one level above, is then at 49. Without it the
  sender is an ordinary thread, as a stack's is, and a stall of the host
  between the wake and the send shows in the frames behind their slot.

A sender on a schedule is deaf for the same part of each of its
periods, and a strict flood lands there for the whole run or never: the
count heard under `--io` then comes in one of two values, chosen by how
the two runs happened to start (`DW1000.md`, "A node sending on a
schedule is deaf to the peer frames that land on its own sends").
`--jitter=J` on the flood, a plain `tx`, sends each frame a random
0us to J less 1us late in its slot, drawn afresh for every frame: the rate
stays the one asked, the phase no longer holds, and every run hears
about the same share. J is at most the gap less the frame's airtime
(`dw1000_tx_get_frame_airtime()`, 177 us at the default radio), so that
a frame late in its slot never overlaps the next one early in its own,
which the driver would refuse. `--jitter` is `tx`'s: `dsend` keeps its
frames on their slots.

```sh
probe --node=rpi-d --sfd=standard --gap=1ms tx 60000                          # the flood
probe --node=rpi-d --sfd=standard --gap=1ms --jitter=800us tx 60000           # without a phase
probe --node=rpi-c --sfd=standard --lead=300us --gap=2ms --io dsend 5000      # +io
probe --node=rpi-c --sfd=standard --lead=300us --gap=2ms --io --cpu=300us/1ms dsend 5000
```

The run's answer is its last line, `END`: `tx`'s counts, then what it
heard under `--io`, the stress periods missed, and the driver's
delayed-send counters and latency histogram, as keys:

```text
END failed=0 attempted=5000 started=S busy=B refused=R completed=C consumed=T consumed_in_send=X behind=K behind_slack_us=G behind_max_us=M late=L received=H stress_missed=P sends=N late_first=F late_retry=Y lat_n=n lat_over=k lat_p50_us=a lat_p95_us=b lat_p99_us=c lat_max_us=d txstrt_p50_us=- txstrt_p95_us=- txstrt_p99_us=- txstrt_max_us=- node=rpi-c role=dsend run=-
```

Every attempt is counted once, by what the send returned: S started
(0), L late (`DW1000_TX_ERR_TOO_LATE`: the chip refused the programmed
time, its retry too), B busy (`DW1000_TX_ERR_BUSY`: an earlier frame
still on the air or armed), R refused (any other error). N is the
first attempts the driver handed the chip, F those it refused as late,
Y the retries it refused too.

C counts the completions the driver reported, T those taken over before
they were reported (`dw1000_tx_get_consumed()`): the previous frame went
out, and no `tx_done` came for it. C and T together are the frames that
went out, so S less both is completions that never came. X is the
part of T a send took over, T less X the part a receiver start took
over (the `--io=rearm` callbacks re-arm one). P counts with `--cpu`, H
with `--io`, and both are 0 without.

`lat_` is the driver's latency histogram (`dw1000_tx_latency_t`): n the
first attempts sampled, k those past its last bucket (1050 us), and
p50, p95, p99 and the maximum, each bucket's upper edge, 4.1 us coarse,
rounded up to the microsecond and never above the maximum, which is
exact: the rule of `dw1000_tx_latency_format()`. `txstrt_` is the same
to the read after TXSTRT, under `DW1000_WITH_PROFILING_TXSTRT`. Each is
`-` with no sample, or in a build without the histogram. A `--gap` not
above the lead and the frame's airtime is a frame still waiting when
the next is due, and the driver can then refuse the next as busy. The Pi
application is built with `DW1000_WITH_PROFILING` for this. It costs one
`SYS_TIME` read more in a delayed send through the driver's send
(`dsend`, `spitime`) and in a delayed start the chip refuses as too
late (`seq send`, `twr resp` under `--reply-lead`).

`behind=`, which every `tx` and `dsend` run counts, dates each frame as
it comes to its send with the bus held. G is the gap less the lead (0
for `tx`) and the frame's airtime, 0 when they exceed the gap: a frame
later than that after its slot can still be pending when the next comes
to its own slot on time, and the send's return says whether the next
was refused as busy. So a busy send with K at 0 is not a stall of this
host, and one with K above 0 may be. The `lat_` keys cannot tell: they
time a send only from its `SYS_TIME` read on. Under `--jitter` the
next frame may come early in its own slot, so a frame less late than G
can be caught as well, and K is a lower bound.

One slot of a `dsend` run, not to scale. G is a fixed threshold: the
gap less the lead and the frame's whole airtime. Under `tx --jitter`,
slot i itself moves by the frame's draw.

```text
slot i                                                          slot i+1
  │◂ behind ▸│◂─────────── lead ───────────▸│                         │
──┼──────────┼──────────────────────────────┼─────────────────────────┼──▸
         SYS_TIME read                   RMARKER
  │◂─────── G ───────▸│◂──────────────── lead + airtime ─────────────▸│
  │◂─────────────────────────────── gap ─────────────────────────────▸│
```

On the Pi, the environment variable `PROBE_TXTEST=N` replaces the role
with the rawest transmit there is: N frames (100 when N is not a
positive number), 200 ms apart, each written, started and polled until
it is out or its airtime and 5 ms more have gone, bypassing the
exchange, the receiver and the event pass. It prints one closing line,
`TXTEST: S/N started, D saw TXFRS`, and no `SETUP`, `PARAMS` or `END`. A listener
that hears these and not the exchange points at the exchange; one that
hears neither points at bring-up.

[bitters]: https://gitlab.inria.fr/dalu/bitters

## Reading the output

**Every line ends in its trailer, `*N:CRC`.** N counts the run's
lines from 1 at its `SETUP`, in the order they reach the console; CRC
is the CRC-32 (IEEE 802.3, zlib's `crc32()`) of every octet before the
`*`, in eight lower-case hex digits. No `*` appears anywhere else in a
line: split on the last one, check the CRC, and check that N follows the
line before. A line the console mangled fails its CRC; one it lost
leaves a gap in N.

```text
END attempted=20 ok=20 node=D3 role=twr end=init run=D3-D4-1*437:3be2bb57
└──────────────────────── the line ────────────────────────┘└*N┘ └─CRC──┘
```

The examples below leave the trailer out. A word holding a `*` is
refused when the command is parsed, whatever it is: the command goes on
`PARAMS` and a node or run name on every line.

**The reset line is checked first.** The Unix probe brings the chip up
with `dw1000_hardreset_check()` and prints one line, after its start-up
banner and before any record:

```text
reset: held DEV_ID=0x… released DEV_ID=0x…
```

`held` is DEV_ID read while RSTn is held low, which must not be the
chip's answer; `released` is DEV_ID read after the release, which must
be `0xDECA0130`. The probe stops with an error in three cases: no reset
line is configured, before the `reset:` line (`no reset line
configured`); the chip answered while RSTn was held (`the reset line
does not reach the DW1000`); the chip did not identify after the
release (`DW1000 not identified after reset`).

```text
         │◂─── 1 ms ────▸│◂─────────────── 8 ms ───────────────▸│
     ────┐               ┌───────────────────────────────────────
RSTn     └───────────────┘
                        ▴                                       ▴
                 DEV_ID read                          DEV_ID read
        must not be 0xDECA0130                 must be 0xDECA0130
```

**The initiator emits the records, not the responder.** It is the end
that ends up holding all six timestamps: it has its own three, and the
responder's arrive in the REPORT, the last frame, sent from responder
to initiator. A `TWR` line per counted exchange, then one `STATS` line:

```text
TWR seq=0 t_sp=… t_rp=… t_sr=… t_rr=… t_sf=… t_rf=…
    sym_mm=927.9 asym_mm=949.1 … exchange=ds ss_mm=1402.3
    init_ttck_ppm=-1.712 init_rxtofs=57 init_rxttcki=33292288
    init_carint_ppm=-1.684 init_ivl_ppm=-1.702
    resp_rxpacc=… … resp_cir_pwr=… init_rxpacc=… … init_cir_pwr=…
    resp_max_noise=… init_max_noise=… resp_die_pmsc=… init_die_pmsc=…
    xseq=2 reply=immediate reply_us=- status=ok node=rpi-c role=twr end=init run=-
STATS tx_power_db=7.5 … ok=30 of=30 rx_frames=70 drop_unwatched=0 … rx_rejected=0 …
      init_poll_ivl_ppm=-1.698 init_poll_pairs=29 node=rpi-c role=twr end=init run=-
END attempted=30 ok=30 node=rpi-c role=twr end=init run=-
```

`reply=` is how the responder timed its RESPONSE, `immediate`, `lead`
or `wait`, and `reply_us=` its reply time, `-` for `immediate`; both
come in REPORT, and are `-` when it did not arrive.

The responder prints `READY` before it listens, with its own
`reply=` and `reply_us=`, one `TWRR` line per
counted POLL it heard (none for a POLL that says its exchange is
uncounted: the initiator's settle phase and warm-up), and its own
`STATS` line at the end, `of=` being the POLLs it heard (END's
`polled=`, the uncounted ones included) and `ok=` the
exchanges whose REPORT left (END's `answered=`), then its `END` line (`polled= answered= report_failed=
reply_late= uncounted= response_failed= no_final= uncounted_answered=`). The initiator's `ok=` is the count of its records with
`status=ok`.

Every POLL the responder heard has one outcome on its `END` line, and
the five add up to `polled=`:

| Key                | The POLL's exchange                                   |
| :----------------- | :---------------------------------------------------- |
| `answered`         | the REPORT left                                       |
| `report_failed`    | the REPORT send was not confirmed                     |
| `reply_late`       | a `lead` RESPONSE the chip refused as too late        |
| `response_failed`  | the RESPONSE did not leave                            |
| `no_final`         | the RESPONSE left, no FINAL came (four-frame only)    |

`uncounted=` counts the POLLs that said their exchange is uncounted
(the initiator's settle phase and warm-up), whatever their outcome, and
`uncounted_answered=` those of them whose REPORT left. So the counted
exchanges' loss is `polled - uncounted - (answered -
uncounted_answered)`, and the uncounted ones' `uncounted -
uncounted_answered`. The initiator writes no record for an uncounted
exchange either: its `END` counts them, `uncounted=` (the settle phase's
and the warm-up's), `uncounted_ok=` the records with `status=ok`, and
`uncounted_no_response=` those with `status=no-response`. A responder's
`no_final=` the initiator's `uncounted_no_response=` matches is a
RESPONSE the initiator did not hear; one it does not match is a FINAL
the responder did not hear.

`STATS` also accounts for what the receiver took. `rx_frames=` counts
the frames delivered, and the `drop_` keys say why each one not waited
for was set aside. A frame a wait examined is blamed on the first
check it fails, in this order:

| Key            | The frame                                            |
| :------------- | :--------------------------------------------------- |
| `drop_foreign` | no probe mark (`dwp`): another program's traffic     |
| `drop_short`   | the probe's, too short for a header                  |
| `drop_type`    | the probe's, another kind of frame than awaited      |
| `drop_dst`     | the probe's, addressed to another node               |
| `drop_src`     | the probe's, from another node than awaited          |
| `drop_seq`     | the probe's, of another exchange                     |
| `drop_short`   | the probe's, too short for the awaited payload       |

`drop_unwatched` is a frame no wait examined, `drop_overrun` one
overwritten before it was read. `rx_rejected=` counts the receptions the chip
rejected (a bad header or CRC, an SFD timeout, a lost Reed-Solomon
sync), which never reach `rx_frames`. So a lost REPORT shows as one more rejection when it
arrived unreadable, and as nothing at all when it never arrived.
The `rej_` keys split `rx_rejected` by the first reason the chip gave,
in the order a frame meets the checks, and sum to it:

| Key            | Status bit | The frame                                  |
|----------------|------------|--------------------------------------------|
| `rej_sfdto`    | RXSFDTO    | a preamble, but no SFD after it            |
| `rej_phe`      | RXPHE      | a PHY header that failed its check         |
| `rej_rfsl`     | RXRFSL     | a payload the Reed-Solomon decoder lost    |
| `rej_fce`      | RXFCE      | a payload that failed its CRC              |
| `rej_lde`      | LDEERR     | no leading edge found, so no timestamp     |
| `rej_filtered` | AFFREJ     | refused by frame filtering                 |
| `rej_cut`      | none       | good, but its timestamp run was cut short  |

Every line ends with its provenance, in one order: `node=` (the
`--node` name), `role=`, `end=` for the roles with two ends
(`role=twr end=init`, `role=twr end=resp`, `role=seq end=send`,
`role=seq end=receive`; no other role prints `end=`), then `run=`, the run's id: `--run`, or by default the
UTC time to the second and the node (`20261215T143201-rpi-a`), so that
the two ends' logs of one run join by hand.

The `TWRR` line says what the responder made of an exchange, so that a
loss can be given a direction, which the initiator's record alone
cannot do:

```text
TWRR xseq=2 heard=pf sent=rt final_rxpacc=… … final_cir_pwr=… final_max_noise=… reply=lead reply_us=8000 node=rpi-d role=twr end=resp run=-
```

`heard` is `p` for the POLL alone and `pf` when the FINAL came too
(single-sided, `p` always); `sent` is `none` for nothing, `r` for the
RESPONSE and `rt` for the RESPONSE and the REPORT. The nine `final_`
values are the FINAL's receive diagnostics and `LDE_THRESH`, as the
`resp_` and `init_` ones of the `TWR` line, and `-` when no FINAL was heard. `reply=` and
`reply_us=` are this responder's reply timing, as on the `TWR` line.
Each node logs
what it heard under the exchange number, and the two logs are joined
afterwards on `xseq`, which needs both of them:

| Lost                | Seen as                                              |
| :------------------ | :--------------------------------------------------- |
| the POLL            | an initiator record with `t_sp`, no `TWRR` of its `xseq` |
| the RESPONSE        | `sent` contains `r` and `status=no-response`         |
| the FINAL           | `t_sf` present and `heard=p` (double-sided)          |
| the REPORT          | `sent=rt` and `status=no-report`                     |

Three distance estimates, all in millimetres, and they do not agree to
the millimetre, which is the useful part:

| Field     | What it is                                         |
| :-------- | :------------------------------------------------- |
| `sym_mm`  | symmetric double-sided; assumes reply delays match |
| `asym_mm` | asymmetric double-sided; does not, and is tightest |
| `ss_mm`   | single-sided, from four instants; drift-sensitive  |

And the responder's clock offset, in ppm, positive when the responder's
clock runs fast, three ways: twice as the initiator's receiver tracked
it on the RESPONSE, and once from timestamps alone:

| Field             | What it is                                      |
| :---------------- | :---------------------------------------------- |
| `init_ttck_ppm`   | from the timing tracking, `RXTOFS` over `RXTTCKI` |
| `init_carint_ppm` | from the carrier integrator, `DRX_CAR_INT`      |
| `init_ivl_ppm`    | from the interval POLL to FINAL, below          |

The second is the finer by a factor of thirty to fifty
(`hw/drivers/dw1000/DESIGN.md` compares them), and it needs the
chip's automatic receiver re-enable off when double buffered: with it
on, the chip clears the integrator first and the field prints `-`. The
Pi application has it off (`--no-rxauto`, its default). Either corrects the
single-sided estimate the way a ranging stack would, with `e` the
offset as a ratio: `(round1 - reply1 × (1 - e)) / 2`, where
`round1 = t_rr - t_sp` and `reply1 = t_sr - t_rp`. On a four-frame
exchange `asym_mm` is the reference to judge that against, being
insensitive to the offset in the first place, and the two come from the
same instants. The numbers in the example line above are illustrative.

The third is the interval method over one exchange, from the POLL
and the FINAL, both sent by the initiator and received by the
responder:

```text
init_ivl_ppm = ((t_rf - t_rp) / (t_sf - t_sp) - 1) × 10^6
```

The responder's interval over the initiator's, each a 40-bit
difference taken with the counter's wrap; it is `-` when one of the
four instants is missing. The initiator's receiver is on from the end
of the POLL until the RESPONSE arrives. Single buffered, it is off from
then until the FINAL goes out (the reply delay); double buffered, the
driver puts it back up after the RESPONSE and the FINAL's send takes it
down. The chip's clock runs at a different
rate in each state (`DW1000.md`), so the interval mixes both.

The `STATS` line of the initiator carries the same method across the
run: `init_poll_ivl_ppm` is the responder's POLL-to-POLL RX intervals
over the initiator's TX intervals of the same POLLs, each side summed
over every pair of consecutive counted exchanges that both carry
`t_sp` and `t_rp`, less one; `init_poll_pairs` is how many pairs went
in. Two POLLs 8 s apart or more, by host time, are no pair: the 40-bit
counter wraps every 17.2 s. The responder's `STATS` prints `-` and
`0`, holding one end's stamps only.

Beside `init_ttck_ppm` on the `TWR` line, the two registers it is
computed from, raw, as the initiator read them on the RESPONSE:

| Field          | Register  | UM     | Value                                   |
| :------------- | :-------- | :----- | :-------------------------------------- |
| `init_rxtofs`  | `RXTOFS`  | 7.2.22 | signed, 19 bits sign-extended; positive when the initiator's clock runs fast |
| `init_rxttcki` | `RXTTCKI` | 7.2.21 | unsigned, the interval `RXTOFS` was counted over |

Neither has a unit of its own; their ratio is the offset, with the
opposite sign: `init_ttck_ppm = -init_rxtofs / init_rxttcki × 10^6`,
rounded to the thousandth. Both are present whenever the RESPONSE
was; `init_rxttcki=0` is the case where `init_ttck_ppm` prints `-`.

And each side's receive diagnostics, the raw register values the
driver's `dw1000_rx_get_diagnostics()` reads, eight per side: `resp_`
for the responder's reception of the POLL, `init_` for the initiator's
of the RESPONSE. Integers as the chip reported them, unscaled; the
User Manual section gives each one's units:

| Field (`resp_`, `init_`) | Register             | UM     |
| :----------------------- | :------------------- | :----- |
| `rxpacc`                 | `RX_FINFO.RXPACC`    | 7.2.18 |
| `rxpacc_nosat`           | `DRX_RXPACC_NOSAT`   |        |
| `fp_index`               | `RX_TIME.FP_INDEX`   | 7.2.23 |
| `fp_ampl1`               | `RX_TIME.FP_AMPL1`   | 7.2.23 |
| `fp_ampl2`               | `RX_FQUAL.FP_AMPL2`  | 7.2.20 |
| `fp_ampl3`               | `RX_FQUAL.FP_AMPL3`  | 7.2.20 |
| `std_noise`              | `RX_FQUAL.STD_NOISE` | 7.2.20 |
| `cir_pwr`                | `RX_FQUAL.CIR_PWR`   | 7.2.20 |

`rxpacc` is before the SFD adjustment the power estimate applies, so
`X_rx` and `X_fp` can be recomputed from the six they rest on. After
the sixteen, `resp_max_noise` and `init_max_noise` are `LDE_THRESH`
(UM 7.2.47.1) on the same two frames, raw: the driver's `max_noise`
(`dw1000_rx_get_lde_threshold()`). Like `rxpacc_nosat` it is outside
the double buffered swinging set, the driver's sample for the frame,
0 when the driver reports it lost.

`resp_die_pmsc` and `init_die_pmsc` are the chip's `PMSC_STATE`
(`SYS_STATE` bits 16..20: 1 IDLE, 2 TX WAIT, 3 RX WAIT, 4 TX, 5 RX)
read just before each end's temperature and voltage read, and present
exactly when that read is. Each end reads with the chip idle, at least
1 ms after its receiver stopped, the receiver taken down first if it
was up, so both read 1: a read with the receiver on, or just after it
stops, is not one of the die or the supply (voltage reads hundreds of
millivolts low, `DW1000.md`), and the driver refuses one with the
receiver up. The initiator reads once its attempt is over, inside the
gap, a failed attempt included. The responder reads 1 ms after its
REPORT went and sends the value in the next exchange's REPORT: its
`resp_temp`, `resp_vbat` and `resp_die_pmsc` are one exchange old, and
the first record of a run has none. The responder's state travels in
REPORT's presence word, bits 8 to 12, under bit 6; a REPORT without bit
6 (a probe older than the field) prints `resp_die_pmsc=-` and its
temperature and voltage as usual.

`xseq` is the exchange number the frames carried, 32 bits: `seq`
counts the recorded exchanges, `xseq` every one, the settle phase's and
the warm-up's included, so with two warm-up exchanges `seq=0` is
`xseq=2`. Both ends must run a probe with the same frame header.

### A run's log reproduces it

Every role writes three lines besides its measurements, so that its log
alone says what ran, how and with what result:

```text
┌───────────────────────────────────────────────────────────────────────────┐
│         a run's log: every line closes on node= role= [end=] run=         │
├──────────────────┬─────────────────────────────────────┬──────────────────┤
│ Line             │ Holds                               │ Goes out         │
├──────────────────┼─────────────────────────────────────┼──────────────────┤
│ SETUP            │ the radio off the chip, build, host │ at the start     │
│ PARAMS           │ every value the role ran with       │ at the start     │
│ PARAMS cmd_part= │ the command, 160 octets a line      │ at the start     │
│ …                │ the role's own lines                │ the run's buffer │
│ END              │ the role's results, by key          │ the buffer, last │
└──────────────────┴─────────────────────────────────────┴──────────────────┘
```

`SETUP` and `PARAMS` (its `cmd_part` lines included) go straight to
the line sink before anything is in flight, and so do the responder's
`READY` and the `CIR` lines, written between exchanges; the role's other
lines and `END` go through the run's buffer, `END` last
(`include/dw1000/probe/run.h`).

Every role's first line is `SETUP`, the radio the run had, read back
off the chip (`pac` apart, which the chip holds only as a tuned word, so
it comes from the driver's applied configuration), so that runs at
different settings stay apart in a capture:

```text
SETUP channel=5 bitrate=6800 prf=64 preamble=128 pac=8 tx_code=10 rx_code=10 sfd=decawave tx_antd=16475 rx_antd=16475 tx_power_db=7.5 dblbuff=0 rxauto=0 send=immediate cir=0 driver=1.9.1+3.g2c31e29 app=probe-unix bitters=1.3.6 firmware=- host=Linux-6.6.31+rpt-rpi-v8 sched=fifo/48 governor=performance node=rpi-d role=twr end=resp run=b12
```

Then which code ran where: `driver=` is the driver's release and the
`git describe` of the tree it was built from; `app=` the application,
`bitters=` the version of the bitters library a Pi's application runs
on (`bitters_version()`, the library linked), `firmware=` a board's
commit, which stands on a board for what it runs on, `host=` a host's kernel, `sched=` its
scheduling as the kernel has it (`fifo/48`, `rr/10`, `other`), and
`governor=` a Pi's CPU frequency governor; `-` where the platform has
none. `tx_power_db=` is `off` when the chip's output is disabled, on
`SETUP` and `STATS` alike; `tx_power_req_db=` is `auto` when no
`--power` was given.

Right after it comes `PARAMS`: every value the role ran with, the
defaults filled in, units in the key names; then the command, its argv
rebuilt word by word, the program included, a word quoted for a POSIX
shell when it needs it (1023 octets at most on the Pi; a longer one is
refused, exit 1), on `PARAMS cmd_part=I/N` lines of its own, 160 octets of it a line,
each part between single quotes (a quote inside it written `'\''`):
a POSIX shell reading each value gets its part back, and the parts
joined in order give the command:

```text
PARAMS count=30 warmup=5 ss=0 cir=0 len=0 own_addr=0xc939 peer_addr=0x0b0b gap_us=20000 listen=- listen_us=- listen_idle_us=- frame_timeout_us=20000 report_delay_us=2000 report_delay_cir_us=4000 settle=0 settle_window_s=- settle_windows=- settle_threshold_cdeg=- settle_give_up_s=- channel=5 bitrate=6800 prf=64 preamble=128 pac=8 tx_code=10 rx_code=10 sfd=standard tx_antd=16475 rx_antd=16475 tx_power_req_db=auto dblbuff=1 rxauto=0 rearm_stamp=0 rt=1 node=rpi-c role=twr end=init run=b12
PARAMS cmd_part=1/1 cmd='probe --node=rpi-c --run=b12 --rt --sfd=standard twr init 0xc939 0x0b0b 30' node=rpi-c role=twr end=init run=b12
```

Each role's own keys come first, then the ones every role has:

| Role | Its own keys |
|---|---|
| `twr init` | `count warmup ss cir len own_addr peer_addr gap_us listen listen_us listen_idle_us frame_timeout_us report_delay_us report_delay_cir_us settle settle_window_s settle_windows settle_threshold_cdeg settle_give_up_s` |
| `twr resp` | `count ss cir len own_addr reply reply_us listen listen_us listen_idle_us frame_timeout_us first_poll_timeout_us poll_timeout_us report_delay_us report_delay_cir_us` |
| `tx` | `count gap_us jitter_us len interval_ms` |
| `dsend` | `count gap_us lead_us io cpu_busy_us cpu_period_us interval_ms` |
| `rx` | `seconds settle interval_ms settle_window_s settle_windows settle_threshold_cdeg settle_give_up_s` |
| `temperature` | `seconds settle interval_ms settle_window_s settle_windows settle_threshold_cdeg settle_give_up_s rxoff` |
| `seq send` | `cycles first_us fired_us gap_us rxon idleoff cancel len listen_us listen_idle_us dsweep_us sweep_us onsweep_us force` |
| `seq receive` | `seconds` |
| `spitime calls` | `side=calls count frame_wait_us event_wait_us` |
| `spitime events` | `side=events count frame_wait_us event_wait_us` |
| `check` | `reads air force` |
| `rxclear` | none |
| every role | `channel bitrate prf preamble pac tx_code rx_code sfd tx_antd rx_antd tx_power_req_db dblbuff rxauto rearm_stamp rt` |

A switch is 0 or 1; `reply_us` is `-` for `immediate`, the `settle_`
keys `-` without `--settle`, `rxoff` `-` without `--rxoff`, `listen` the
frame of twr's `--listen`
and it and the `listen_` keys `-` without the option, an empty sweep
`-`. The radio keys are the
radio as asked, `SETUP`'s as the chip holds it. The values are the ones
the role was called with, not echoed from argv.

Every role's last line is `END`, what the run amounted to, the role's
results as keys:

| Role | `END` keys |
|---|---|
| `twr init` | `attempted ok settle_init settle_resp settle_exchanges uncounted uncounted_ok uncounted_no_response` |
| `twr resp` | `polled answered report_failed reply_late uncounted response_failed no_final uncounted_answered` |
| `tx` | `failed attempted started busy refused completed consumed consumed_in_send behind behind_slack_us behind_max_us` |
| `dsend` | `tx`'s, then `late received stress_missed sends late_first late_retry lat_n lat_over lat_p50_us lat_p95_us lat_p99_us lat_max_us txstrt_p50_us txstrt_p95_us txstrt_p99_us txstrt_max_us` |
| `rx` | `failed elapsed_s received rejected overruns settle` |
| `temperature` | `samples settle rxoff` |
| `seq send` | `frames sent late refused lost cancelled aired` |
| `seq receive` | `failed elapsed_s received foreign rejected rej_sfdto rej_phe rej_rfsl rej_fce rej_lde rej_filtered rej_cut overrun` |
| `spitime` | `framed ops kept dropped gave_up` |
| `check` | `result checks ok failed skipped` |
| `rxclear` | `result reason parts landed` |

On `rx`, `seq receive` and `dsend --io`, `failed=1` is a run whose
receiver did not start after its `SETUP` line. `check`'s `failed=` is
the count of checks that failed. A run refused before `SETUP` writes no
line and says why on stderr: a command the parser or the radio check
refuses exits 1, one refused once the chip is up (a `--jitter` past the
gap less the airtime, a failed bring-up) exits 2. The shell prints no
summary of its own.

After the radio, the line says what the run read with: `dblbuff` and
`rxauto` from the driver's configuration, `send` (`immediate` or
`delayed`, or `-` for a role that sends nothing) and `cir` (0 or 1)
from the role, which knows them and the chip does not. `send` is one
value a role, not each frame's: the two-way exchanges and `tx` print
`immediate`, `dsend` and `seq send` `delayed`, `spitime` `immediate`
(its delayed sends are taken back before their instant), `rx`,
`temperature` and `seq receive` `-`. `twr resp` prints `immediate`
under `--reply-lead` too, where `reply=` says how RESPONSE went, and
`seq send` prints `delayed` though its I frames go at once, which each
`SEQTX` line's `kind=` says. `cir` is 1 for a two-way run given
`--cir`, 0 everywhere else. A run given `--len` (twr, tx, seq send)
adds `len=` after `cir=`, the padded length in octets; a run without
it has no `len=` key.

The roles a node runs alone emit `TEMP` lines instead: `elapsed_s=`,
the die in hundredths of a degree (`temp_cdeg=`), the supply in
millivolts (`vbat_mv=`), at the start, once a second and at the end. Under `--settle`, `rx` and `temperature` emit a
`SETTLE` line per window in place of the once-a-second lines, closing on
`state=settled` or `state=gave-up`; the first and the last `TEMP`
lines stay. `temperature`'s `samples=` counts its `TEMP` lines, a
`SETTLE` line being no sample. A reading the driver refuses is no line and feeds no
window; a settle run gives up at its give-up time by the clock all the
same. Every reading is taken with the chip idle, at least 1 ms after
the receiver stopped. `rx`, and `dsend` under `--io`, take the receiver
down for each read and start it again, so a line made after the read
shows it listening; `dsend --io` reads after a send alone, and only
when the read, its millisecond and 400 us more end before the next
slot, so a gap under 1.4 ms samples at its start and end only. `tx`,
`dsend` and `temperature` read with the radio stopped.

`temperature --rxoff` emits no `TEMP` line: one `RXOFF` line a
repetition, `rep=` from 1, then four keys for each read, `on` (the
first cycle's read with the receiver on, which the driver refuses:
`-`), `off0`, `off50`, `off200`,
`off1000`, `off20000` (named by the delay in microseconds) and `ref`
(200 ms):

| Key | Value |
|---|---|
| `<read>_us` | the host's time from the receiver's start (`on`) or stop to the read |
| `<read>_pmsc` | `PMSC_STATE` read just before: 1 IDLE, 3 RX_WAIT, 5 RX |
| `<read>_temp_cdeg` | the die, hundredths of a degree |
| `<read>_vbat_mv` | the supply, millivolts |

A read the driver refused is `-` in all four. `END`'s `rxoff=` counts
the lines (`-` without the option), `samples=` is 0. A receiver that
does not start ends the run, its repetition not written.

```text
RXOFF rep=1 on_us=20012 on_pmsc=5 on_temp_cdeg=2731 on_vbat_mv=2876 off0_us=31 off0_pmsc=1 off0_temp_cdeg=2512 off0_vbat_mv=3301 … ref_us=200100 ref_pmsc=1 ref_temp_cdeg=2490 ref_vbat_mv=3312 node=rpi-d role=temperature run=-
```

The `TEMP` lines of `rx` also carry the run's progress, by key, before
the origin:

| Key | Value |
|---|---|
| `rx_frames` | frames received since the run began |
| `rx_rejected` | frames the chip rejected since then |
| `rx_overruns` | receive overruns since then |
| `state` | the driver's state: `idle`, `rx`, `rx_w4r`, `tx`, `tx_w4r` |
| `sys_state` | `SYS_STATE`'s low 32 bits, read at the line, in hex |
| `sys_status` | `SYS_STATUS`'s low 32 bits, read at the line, in hex |

A receiver that stops shows the counts flat from one line to the next;
`state` says whether the driver still believes it is receiving, and
`PMSC_STATE` (`sys_state` bits 16..20: 5 RX, 3 RX_WAIT, 1 IDLE) whether
the chip is; `sys_status` holds the event flags and the two buffer
pointers (`HSRBP` bit 30, `ICRBP` bit 31) that say how it stopped. A
settle run:

```text
TEMP elapsed_s=0.0 temp_cdeg=3012 vbat_mv=3298 rx_frames=0 rx_rejected=0 rx_overruns=0 state=rx sys_state=… sys_status=… node=rpi-d role=rx run=-
SETTLE window=1 elapsed=30.0 mean=3105 spread=- threshold=20 state=unsettled node=rpi-d role=rx run=-
…
SETTLE window=9 elapsed=270.0 mean=3388 spread=14 threshold=20 state=settled node=rpi-d role=rx run=-
TEMP elapsed_s=270.1 temp_cdeg=3378 vbat_mv=3297 rx_frames=0 rx_rejected=0 rx_overruns=0 state=rx sys_state=… sys_status=… node=rpi-d role=rx run=-
END failed=0 elapsed_s=270.1 received=0 rejected=0 overruns=0 settle=settled node=rpi-d role=rx run=-
```

`spread` is the largest minus the smallest of the last
`--settle-windows` window means (4 by default), and the die is settled when it is below the threshold. `twr init --settle`'s
`SETTLE` lines carry `die=init` or `die=resp` before the origin, one
per die per window. Why
means and not readings, and why the spread and not each step, is in
[`DESIGN.md`](DESIGN.md) and `include/dw1000/probe/settle.h`. Each role
ends with its `END` line. For `tx`, a send not started is `busy=` (the
previous frame still pending) or `refused=` (for `dsend`, `late=` too),
and `behind=` the frames behind their slot. For `rx`, `received=` and `rejected=` separate
corrupt frames from no frames, and `overruns=` counts the times both
buffers were held and frames were lost: the chip overruns only when
`RXAUTR` re-enables the receiver, off by default on the Unix shell, so
it counts only under `--rxauto`.

`status` names the first link that failed in the chain POLL, RESPONSE,
FINAL, REPORT, the instants, the arithmetic, so that an attempt that
does not resolve still says what was missing rather than dropping the
exchange silently. `ok` means no link failed; `no-<thing>` is a frame
or an instant that did not leave or arrive; `bad-<thing>` is arithmetic
that failed on instants that were all there. In the order of
precedence, the first that applies being the status:

- `no-poll`: the POLL could not be sent (no transmit completion, `t_sp`
  absent);
- `no-response`: the POLL went and no RESPONSE came by the deadline;
- `no-final`: the RESPONSE came and the FINAL could not be sent (`t_sf`
  absent);
- `no-report`: the FINAL went (single-sided: the RESPONSE came) and no
  REPORT, which leaves no distance at all, every estimate needing the
  responder's instants;
- `no-t-rf`: double-sided, and the REPORT carried no `t_rf`, the
  responder having run single-sided facing a double-sided initiator; set
  whatever `ss_mm` is, which is judged on its own and printed when it
  could be computed;
- `bad-distance`: every instant the exchange needs is there and a
  distance it yields is not: one past 32 bits of tenths of a millimetre,
  or `sym_mm` and `asym_mm` with four intervals summing to zero or a
  product too large for 64 bits;
- `ok`: none of the above, every distance the exchange yields is
  printed (`ss_mm` single-sided, all three double-sided).

The status never says which values a record carries: the `-` marks do,
`ok` apart, which promises every distance the exchange yields.
`resp_temp`, `resp_vbat` and `resp_die_pmsc` are absent in a run's
first record, and when the responder's die read was refused. The
`drop_*` counters
on the `STATS` line separate "not heard" from "heard and rejected", and
`drop_overrun` is the only way a frame this program received is lost;
see the ring in `src/capture.c`.

### The CIR lines

With `--cir`, a two-way run logs the channel impulse response of every
frame of a counted exchange the node receives: the initiator its
RESPONSE and REPORT, the responder the POLL and the FINAL. An uncounted
exchange's (the settle phase's, the warm-up's) are read all the same,
so that its timing is a counted one's, and dropped.
The CIR is collected for analysis and never sent over the air; each
node logs what it received, and the two logs are joined afterwards on
`xseq`, like the `TWRR` lines:

```text
CIR xseq=7 frame=response fp_index=… rxpacc=… len=4064 data=… node=rpi-c role=twr end=init run=-
```

`frame` is `poll`, `response`, `final` or `report`; `fp_index` and
`rxpacc` are that frame's `RX_TIME.FP_INDEX` and `RX_FINFO.RXPACC`, raw,
which place the first path among the taps; `len` is the octets the CIR
holds, 4064, the whole accumulator (`ACC_MEM`, UM 7.2.38: 16-bit real
then 16-bit imaginary per tap); `data` is those octets in
base64 (RFC 4648, with its padding), about 5.4 KB a line, not meant to
be read by eye. A node keeps two CIRs an exchange, which is what it
receives; a frame past them (a stale one of another exchange, accepted
before the wait looked at its number) is still a line, `len=0 data=-`,
a lost CIR. Up to eight frames an exchange keep their `xseq`, `frame`,
`fp_index` and `rxpacc`; past eight, the line has
`xseq=- frame=- fp_index=- rxpacc=-` too.

The cost is in the exchange. The accumulator reads as zeros while the
receiver is on ([`../DW1000.md`](../DW1000.md)), so the read happens in
`rx_ok` with the receiver off, double buffered turning it off and back
on, and a read of the whole accumulator is about 1.7 ms of SPI on a Pi
at 20 MHz. The frame's RX timestamp and host time are taken before the
read. An `immediate` reply grows by the read, and the timing the
distance estimates rest on moves with it. A `lead` or `wait` reply is
still timed from the frame, so the read takes from its margin instead,
and a `lead` start it leaves past is refused as late. A CIR run is not
comparable with a run without: the `SETUP` line's `cir=` tells the two
apart. Under `immediate`, the responder's read of the POLL, below,
lengthens `reply1`; the initiator's of the RESPONSE lengthens `reply2`
the same way, in a four-frame exchange.

```text
the responder, double buffered
    POLL                                                RESPONSE
    t_rp                                                  t_sr
──────┼───────────┼───────────────────────────┼─────────────┼────────▸
            receiver off                 receiver on
                  │◂─ read ACC_MEM, ~1.7 ms ─▸│
      │◂─────────── reply1, longer by the read ────────────▸│
```

The lines are written between exchanges, never inside one, so `--gap` on the
initiator has to cover the write at both ends, the responder writing
its own before it listens for the next POLL; a gap too short shows as
`no-response` records. `--cir` needs the driver's accumulator read,
which `build.sh` compiles in; a build without it refuses `--cir`.
A single-sided CIR run pauses 4 ms before REPORT instead of 2 ms, at
both ends, so the initiator's CIR read is done before the REPORT comes;
both ends must be given `--cir` for the two pauses to agree.

### Padded frames

With `--len=BYTES`, a two-way run pads each frame it sends to BYTES
octets on the air (the PSDU, CRC included) when the frame is shorter,
so that the length the far receiver demodulates is a setting of the
run. A frame already BYTES long or longer goes out as it is. The pad
is zeros after the frame's own fields; a receiver checks only that a
frame is long enough for what it reads, so it takes a padded frame
like any other and never reads the pad.

| Frame    | Sent by   | Unpadded | Padded by            |
| :------- | :-------- | -------: | :------------------- |
| POLL     | initiator | 14       | the initiator's `--len` |
| RESPONSE | responder | 14       | the responder's `--len` |
| FINAL    | initiator | 14       | the initiator's `--len` (double-sided only) |
| REPORT   | responder | 62       | the responder's `--len` |

Each end pads what it sends, by its own option: the responder does not
copy the POLL's length. The exchange completes whatever each end is
given, so the two values are not checked against each other; give both
ends the same one, or the frames of an exchange differ in length. The
RESPONSE, on which the initiator reads `init_ttck_ppm` and
`init_carint_ppm`, is the responder's to pad.

The range is 14 to 127. 14 is the shortest frame either exchange sends
(POLL, RESPONSE and FINAL: a 12-octet header and the CRC), so a smaller
value would pad nothing; 127 is a standard frame, the most a chip takes
without the proprietary long-frame mode. REPORT is 62 (the header, a
48-octet payload, the CRC), so a value below 62 pads RESPONSE and leaves
REPORT at 62, and a value above pads both:

| `--len`     | POLL, FINAL (initiator) | RESPONSE, REPORT (responder) |
| ----------: | ----------------------: | ---------------------------: |
| 0 (default) |                  14, 14 |                       14, 62 |
|          20 |                  20, 20 |                       20, 62 |
|          61 |                  61, 61 |                       61, 62 |
|          62 |                  62, 62 |                       62, 62 |
|         100 |                100, 100 |                     100, 100 |

A RESPONSE of chosen length is what sizes the frame sent right after a
reception, the one the long-frame loss (`DW1000.md`, "A long frame sent
more than about 100 µs after a TRXOFF loses its data") is measured
against: sweep the responder's `--len` from 14 to 62 and the REPORT stays the same
while the RESPONSE grows. A value outside the range is refused before
the chip is touched. Without the option every frame goes at its own
length, as the table above says, and the `SETUP` line has no
`len=`; with it, `len=` follows `cir=`.

`--len` means the same for `tx` and `seq send`, one value for every
frame the role sends: tx's frame is 10 octets (eight and the CRC), a
seq frame 19 (its 17 octets of fields and the CRC), each padded with
zeros after its own octets to the length given, the same 14 to 127.
`tx --len` moves its airtime, and the largest `--jitter` with it.

## The seq role

How does a frame sent after a given radio history look to another
chip: its stamp, and does it decode? The sender sends cycles of
frames, each after its own history; the receiver stamps them and
counts what its chip rejected. The cycle and the method are in
[`DESIGN.md`](DESIGN.md#the-seq-role). Two nodes: start the
receiver first, for longer than the sender's cycles take (about 0.12 s
a cycle at the defaults, 0.2 s with `--idleoff` and a few sweeps), then the
sender. Each writes its log; the analysis runs on the host.

```sh
probe --node=rpi-d --sfd=standard seq receive 60s > rx.log
probe --node=rpi-b --sfd=standard --rxon --idleoff seq send 150 > tx.log
probe/tools/seq-analyse.rb tx.log rx.log
```

`--listen=LISTEN[,IDLE]` adds the L frame to the cycle: the receiver on
for LISTEN, then off and the radio idle for IDLE (0us when left out),
then the frame written and sent at once. It is the history of a frame
sent after a reception, the one twr's `--listen` puts before a frame
of the exchange, here with no cap but 40ms each; the receiver's `rej_`
counts say whether the frames after it decode. With `--len` every
frame of the cycle is `--len` octets or its own 19, whichever is more,
padded after its fields (14 to 18 leave the frames as they are), so
that the question is asked of a long frame:

```sh
probe --node=rpi-d --sfd=standard seq receive 60s > rx.log
probe --node=rpi-b --sfd=standard --listen=400us,200us --len=127 seq send 150 > tx.log
```

One cycle, in send order, each frame after the `--gap` (10 ms) that
follows the completion of the one before; an option adds its row:

```text
I D I X I D I     always: D at the short lead, X, D at the long lead
Y I W I           --idleoff: Y, then W idle the long lead
C I               --cancel
L I               --listen
D I …             --dsweep: one pair a lead
W I …             --sweep: one pair an idle time
V I …             --onsweep: one pair an on time
I                 with the next cycle's first I, a pair with nothing between
```

The L frame's history, without `--rxon` (with it, the receiver is on
through the gaps too):

```text
tx    I                                       L            I
    ──┼───────────────────────────────────────┼────────────┼─▸
      │◂─ 10 ms ──▸│◂── LISTEN ───▸│◂─ IDLE ─▸│◂─ 10 ms ──▸│
rx    ░░░░░░░░░░░░░▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓▓░░░░░░░░░░░░░░░░░░░░░░░░░
                RXENAB             TRXOFF       written, sent
```

`--force=sys,rx,pll,ldo` holds those blocks on from before `SETUP` to
after `END`, the idle included, through the driver's
`dw1000_test_force()` (`hw/drivers/dw1000/README.md`, "Holding blocks
on"): the system clock and the receive clock on the 125 MHz PLL, the
PLLs, the regulators. A run with the receiver-off step unchanged under
a block says the step does not come from it.

The sender's lines: `SETUP`, a `SEQ` banner, then per cycle a
`TEMP` line and one `SEQTX` line per frame, in send order:

```text
SEQ cycles=150 first_us=17000 fired_us=2000 gap_us=10000 rxon=1 idleoff=1 cancel=0 len=0 listen_us=- listen_idle_us=- dsweep_us=- sweep_us=- onsweep_us=- force=- pmsc_ctrl0=- rf_conf=- driver=1.5.0+274.gabcdef0 app=probe-unix firmware=- node=rpi-b role=seq end=send run=-
SEQTX kind=I seq=1 cycle=0 index=0 lead_us=0 tx=487696671796 dx=- off_us=67 on_us=- status=ok node=rpi-b role=seq end=send run=-
SEQTX kind=D seq=2 cycle=0 index=1 lead_us=2000 tx=488475750452 dx=488475734296 off_us=2015 on_us=- status=ok node=rpi-b role=seq end=send run=-
```

| Key       | What it is                                                    |
|-----------|---------------------------------------------------------------|
| `kind`    | `I` `D` `X` `Y` `W` `V` `C` `L`, as `DESIGN.md` tabulates them |
| `seq`     | the frame's number in the run, from 1; the analyser pairs on it |
| `cycle`, `index` | the cycle, from 0, and the frame's place in it, from 0 |
| `lead_us` | D, X, Y: the lead of the send that fired; C: the lead it was armed at; W: the idle time; V: the on time; L: the listen; I: 0 |
| `tx`      | `TX_STAMP`, 40-bit ticks; `-` when the frame did not go       |
| `dx`      | the programmed `DX_TIME` of a delayed frame or of C, else `-` |
| `off_us`  | how long the receiver was off before the frame, below; `-` when it was never on |
| `on_us`   | V, L: the on time the host measured, else `-`                 |
| `status`  | `ok`; `cancelled` (C, never on the air); `aired` (X or C out at its first instant, before the `TRXOFF` that was to take it back; left out of the analysis); `late`, `busy`, `refused` (the start refused); `lost` (no completion) |

The banner says which code made the run: `driver` is the driver's
version with its commit (`DW1000_VERSION_FULL`), `app` the
application's build (`probe-unix` here), `firmware` a firmware's commit
where the application has one, `-` otherwise. `force` names the blocks
`--force` held on (`-` for none); `pmsc_ctrl0` and `rf_conf` are
`PMSC_CTRL0`'s octet 0 and `RF_CONF` as read back once they were
forced, and the sender's `END` carries the same two as read back after
the last frame, before they are given back (`-` without `--force`). The
receiver's banner is
`SEQ seconds=…` with the same three, then one `SEQRX`
line per frame of the role's it heard:

```text
SEQRX kind=I seq=1 cycle=0 index=0 lead_us=0 rx=1071907494644 carint=… rxtofs=… rxttcki=… node=rpi-d role=seq end=receive run=-
```

`rx` is `RX_STAMP`, 40-bit ticks. `carint` is the frame's carrier
recovery integrator, `DRX_CAR_INT` (UM §7.2.40.11), raw from
`dw1000_rx_get_carrier_integrator()`:

| Aspect | `carint`                                                       |
|--------|----------------------------------------------------------------|
| unit   | integrator steps, signed, 21 bits; positive when the receiver's clock runs faster than the sender's |
| scale  | about 5.7e-4 ppm a step on channel 5, 9.3e-4 on channel 2, eight times less at 110 kb/s (`dw1000_rx_get_carrier_drift()` converts it) |
| read   | in `rx_ok`, before the receiver is enabled again              |
| cost   | single buffered, one register read more per frame (`DRX_CAR_INT`, 3 octets); double buffered none, the driver's own sample |
| `-`    | the driver reports it lost: double buffered with `--rxauto` (the chip clears it, `DW1000.md`, "RXAUTR clears the carrier integrator"), or a frame reported with both buffers held |

Run the receiver with `RXAUTR` clear (`--no-rxauto`, the default) for
the integrator. The analyser does not read `carint`.

`rxtofs` and `rxttcki` are the frame's timing tracking, the two
registers of the `TWR` line's `init_rxtofs` and `init_rxttcki`, read
the same way:

| Key       | Register  | UM     | Value |
|-----------|-----------|--------|-------|
| `rxtofs`  | `RXTOFS`  | 7.2.22 | signed, 19 bits sign-extended; positive when the receiver's clock runs fast |
| `rxttcki` | `RXTTCKI` | 7.2.21 | unsigned, the interval `RXTOFS` was counted over; 0 when the chip has none |

Both are read in `rx_ok` with the frame, as every role's read-out
does, at no cost more. The sender's offset is `-rxtofs / rxttcki ×
10^6` ppm, the sign of `init_ttck_ppm`; the analyser reads it
(`track_ppm`, below). Other frames are
counted, not logged; both ends end with their `END` line
(`END frames= sent= …` and `END failed= elapsed_s= received= …`). The
receiver's counts the receptions its chip rejected, `rejected=`, then
the same by the first reason the chip gave, the `STATS` line's seven
`rej_` keys, which sum to it: `rej_sfdto` (no SFD), `rej_phe` (the
PHY header), `rej_rfsl` (the Reed-Solomon decoder lost sync), `rej_fce`
(the CRC), `rej_lde` (the leading edge), `rej_filtered`, `rej_cut` (a
frame whose timestamp was cut). A frame of the cycle that has no
`SEQRX` line was not sent (its `SEQTX` `status=` other than `ok` or
`aired`), was overwritten in the receiver (`overrun=` on its `END`), or
was not heard or rejected.

The analyser reads the two logs (any other line is skipped).
Its output, on the emulation's logs of a run without `--listen`, where
every condition is 0 (with `--listen`, an `L` line more):

```text
frames: sent 69, cancelled 3, received 69, unreceived -, unpaired -, damaged tx - rx -
receiver drift against the sender: +5.000 ppm, median (5 pairs with nothing between; local window 0.5 s)
kind lead_ms pairs out median_ns ci95_ns spread_ns rate_ppm  off_ms rate_off_ppm track_ppm
C     17.000     3   0     -0.01    0.02      0.02   -0.000  15.044       -0.001         -
D      2.000     3   0     +0.00    0.01      0.01   +0.000   2.015       +0.000    +0.000
D      7.000     3   0     +0.01    0.01      0.01   +0.001   7.013       +0.001    +0.000
D     12.000     3   0     +0.01    0.01      0.01   +0.001  12.015       +0.001    +0.000
D     17.000     3   0     +0.00    0.01      0.01   +0.000  17.017       +0.000    +0.000
I      0.000     5   0     +0.00    0.01      0.01        -       -            -         -
V      0.500     3   0     +0.01    0.02      0.01   +0.019   0.113       +0.087    +0.000
W      0.300     3   0     -0.00    0.01      0.02   -0.003   0.458       -0.002    +0.000
W      1.000     3   0     +0.01    0.00      0.00   +0.009   1.148       +0.007    +0.000
W     17.000     3   0     +0.00    0.01      0.01   +0.000  17.257       +0.000    +0.000
X      2.000     3   0     -0.00    0.00      0.00   -0.000  17.066       -0.000    +0.000
Y      2.000     3   0     +0.00    0.01      0.01   +0.000  17.087       +0.000    +0.000
```

One line per condition, kind and lead: the pairs, the outliers (`out`),
the advance's median in ns with the half width of its 95 % confidence
interval (`ci95_ns`) and its spread (1.4826 times the median absolute
deviation), the median over the lead in ppm (`rate_ppm`, the original
method's), then the events' mean off time (`off_ms`) and the median
advance over it (`rate_off_ppm`), and the tracking step (`track_ppm`).
`unreceived` and `unpaired` list the
frame numbers the receiver missed and the events left outside a pair;
`damaged`, the numbers of the lines of each log skipped because they do
not parse (a key that lost its `=`, a stamp no longer a number), which
a console that drops characters produces. A stamp that lost a digit and
is still a number parses, and enters the analysis.
X is listed at the lead it fired with, so its `rate_ppm` is over 2 ms
though its receiver was off about 17 ms; its `rate_off_ppm` is over the
17 ms. A short off time magnifies the stamps' noise: V's 113 us above
turns 0.01 ns into 0.09 ppm.

`track_ppm` is the receiver's timing tracking on the frame that ends
the off time, against the frames around it. Per pair, with each
frame's `track = -rxtofs / rxttcki` (the sender's offset, positive
when its clock runs fast): `step = track_s - (track_a + track_b) / 2`,
s the event and a, b the immediate frames of the pair. Taken against
the pair's own two frames, it leaves out the drift through the run.
Positive is the sender's clock faster on the event, the direction of a
positive advance. The column is the median step over the pairs whose
three frames carry one; `-` for the control, for C (never on the air),
and when none does: `rxttcki=0`, or a log whose `SEQRX` lines have no
`rxtofs`. The emulation writes the same `RXTOFS` on every frame, so
every step above is 0.

Every figure but `off_ms`, a mean, is a median, and the drift each
pair takes is the median of the control pairs within 0.5 s of it (the
run's, when none is that close: a cycle over 1 s). A few pairs per run
are far off: a stamp taken on a wrong edge, or a control gap the
sender's receiver spent off because a frame it heard stopped it, which
gains the whole effect. A mean carries them, and a control pair that
jumped, averaged into the drift, takes a share off every advance. An outlier
lies more than 5 spreads, and at least 1 ns, from the median; it is
counted, not removed. The interval is distribution free, from the
values of rank r = max(1, ⌊n/2 − 0.98 √n⌋ + 1) and n + 1 − r, as many ranks
from either end. A condition with many outliers, or an
interval wider than its spread, is a run to look at before its median
is quoted.

Several receivers can listen to one sender (`seq receive` on each);
their logs follow the sender's, `seq-analyse.rb tx.log rx1.log
rx2.log`. Each is analysed on its own, under its path, then together:
per further receiver and condition, its advance less the first's, pair
by pair over the pairs both made, under
`rx kind lead_ms pairs out median_ns ci95_ns spread_ns` (`rx` the
receiver's place; no `rate_ppm`, `off_ms`, `rate_off_ppm` or `track_ppm`). The advance is the sender's, so the difference is 0
within the stamps' noise; one that is not is on a receiver's side.

The off time is measured by the sender on its own host clock, from the
`TRXOFF` that turned the receiver off for the frame to the start
returning, plus, for a delayed frame, its lead, the wait from the start
to `DX_TIME`; a delayed frame the chip refused (`late`, `busy`,
`refused`) never waited, and its off time ends at the refusal. `DX_TIME` is the instant of the RMARKER, which the
preamble and the SFD precede on the air: a delayed frame's off time
includes their airtime, about 0.14 ms at preamble 128, PRF 64 and
6.8 Mb/s, and an immediate frame's, which ends at the start, does not.
Per kind, with `--rxon`:

| Kind | `off_us` is about                                    |
|------|------------------------------------------------------|
| I    | the write and the start, tens of us                   |
| D    | the lead                                             |
| X    | the long lead less the short, then the short (17 ms) |
| Y    | the same, idle in place of the armed send             |
| C    | the long lead less the short, to the `TRXOFF` (15 ms) |
| W    | the idle time                                        |
| V    | from the `TRXOFF` that ends its on time: tens of us   |
| L    | the idle time, and the frame's writing: tens of us more |

With the receiver never on there is no `TRXOFF` to count from: the
receiver has been off since the run began, so every frame's off time is
the whole run, the same for the events and for the immediate frames
around them. No value would mean anything, so the sender prints `-`,
the analyser prints `-` for `off_ms` and `rate_off_ppm`, and such a run
is read by its advance and `rate_ppm`. V and L are the exceptions:
their receiver is on before them in every run, so they always have one.

## The spitime role

The time of each low-level driver operation, on the node it runs on.
Each sample is the exact driver call (`dw1000_rx_get_frame_info()`,
`dw1000_tx_start()`, ...), timed around it as a stack calls it: its
code, every SPI transfer it makes (reads it adds, such as a
`SYS_STATUS` or `SYS_TIME` read, included) and the port's transfer
setup. It is not the bus time of one register access; `bytes` counts
all the octets the call put on the bus. Two sets, each its own
question:

| Command          | Times                                          | Needs           |
|------------------|------------------------------------------------|-----------------|
| `spitime calls`  | the driver's calls: what one call costs        | one node, no partner |
| `spitime events` | the event pass and the turnaround: what a frame or a completion costs the host | a sender's frames |

The run's radio options apply. What is timed and why is in
[`DESIGN.md`](DESIGN.md#the-spitime-role).

```sh
probe --node=rpi-b --sfd=standard spitime calls 1000 > calls.log
probe --node=rpi-a --sfd=standard --gap=2ms tx 1000000    # the sender, for spitime events
probe --node=rpi-b --sfd=standard spitime events 1000 > events.log
```

The clock is the host's: the port's cycle clock, or `dw1000_now()`.
The `empty` line's median, the clock's own cost, is taken off every
other sample, floored at 0, but those of `eof2cb_rx`, `eof2cb_tx` and
`turnaround`, which stay raw.

For `spitime events`, run a sender on another node for the whole run,
`probe tx` at a short gap. Before its operations either set listens
up to 2 s for one frame, two double buffered, any sender's, and the
banner says whether they came (`frame=`). The chip resets with the
probe, and until a frame the power estimate and `rxframe` stop at a
preamble count of 0, 16 octets short; double buffered the count is the
host side buffer's, which after one frame is the other one. Without
them the run goes on and warns on stderr, exit 0: the calls need no
frame, but with none `power` and `rxframe` time the short path. Read
`frame=` on the banner, and `framed=`, `refused=` and `gave_up=`.

The lines: `SETUP`, a `SPITIME` banner, then per operation of the set,
`empty` first, in a fixed order, one `SPIOP` line per path its samples
took, the most taken first (here `spitime calls`):

```text
SPITIME count=20 clock=host clock_hz=1000000000 clock_kind=elapsed frame=1 opt=-O2 sched=- governor=test driver=1.8.0 app=test firmware=- node=node role=spitime run=-
SPIOP op=empty call=- path=0 paths=1 bytes=0 accesses=0 count=20 refused=0 unfinished=0 other=0 aired=0 floored=0 median_ns=73 p99_ns=96 min_ns=70 max_ns=96 node=node role=spitime run=-
SPIOP op=finfo call=dw1000_rx_get_frame_info path=0 paths=1 bytes=5 accesses=1 count=20 refused=0 unfinished=0 other=0 aired=0 floored=0 median_ns=196 p99_ns=328 min_ns=192 max_ns=328 node=node role=spitime run=-
SPIOP op=rxframe call=dw1000_rx_read_frame_data+dw1000_rx_get_rmarker_time+dw1000_rx_get_power_estimate+dw1000_rx_get_time_tracking+dw1000_rx_get_carrier_drift+dw1000_rx_get_diagnostics path=0 paths=1 bytes=115 accesses=19 count=20 refused=0 unfinished=0 other=0 aired=0 floored=0 median_ns=4459 p99_ns=4518 min_ns=4082 max_ns=4518 node=node role=spitime run=-
```

(From the emulation, `make tests`, 20 samples: not a Pi's times.)

| Key        | What it is                                                  |
|------------|-------------------------------------------------------------|
| `count`    | banner: samples asked per operation; `SPIOP`: samples on the line's path |
| `clock`    | `host`: the samples are timed on the host's clock            |
| `clock_hz` | the host clock's rate: the port's cycle clock, or 1000000 for `dw1000_now()` |
| `clock_kind` | `elapsed`: the clock runs while the core sleeps (the Pi's, the chip's, a Zephyr counter the devicetree chooses); `cpu`: it counts the CPU's own time only (a Cortex-M DWT, stopped in WFI) |
| `frame`    | 1 when the listen before the operations took a frame (two double buffered), else 0 |
| `opt`      | the build's optimisation (`build.sh`'s `OPT`); `-` when unknown |
| `sched`    | `rt` under a real-time policy (`--rt`), `other` not, `-` unknown |
| `governor` | the CPU frequency governor of the CPU the probe runs on; `-` when unknown |
| `op`       | `empty` first: the two clock reads alone, 0 octets; its median is taken off the others |
| `op`       | then the operations, as `DESIGN.md` tabulates them          |
| `call`     | the public driver call or calls the sample times, `+` between several; `dw1000_process_events` for an event pass, but for `turnaround`, the calls `rx_ok` makes; `-` for `empty` |
| `path`, `paths` | the line's rank among the operation's paths, 0 the most taken, and how many there were |
| `bytes`    | octets on the SPI bus per call, SPI headers included; `-` when no sample was kept |
| `accesses` | register accesses per call, as the driver counted them; `-` when no sample was kept |
| `refused`  | the operation's samples whose call was refused (a send busy or too late), not timed |
| `unfinished` | the line's samples of a send whose completion never came, taken back by `TRXOFF`, the call's time kept |
| `other`    | the line's samples of an event pass that reported something else than its event, the pass's time kept |
| `aired`    | the line's samples of a delayed send taken back so near its instant, or after it, that it may have gone on the air (a host stall) |
| `floored`  | the line's samples faster than the `empty` median, whose net time reads 0 |
| `median_ns`, `p99_ns` | net of the `empty` median (raw for `eof2cb_rx`, `eof2cb_tx`, `turnaround`), nearest rank: the ceil(n/2)-th and the ceil(0.99 n)-th sample |
| `min_ns`, `max_ns` | the fastest and the slowest sample, net             |

`driver`, `app` and `firmware` are the seq banner's. A path is a
set of samples with the same octets and accesses: a call that took
another branch of the driver is a line of its own rather than a sample
lost or mixed in. The figures of a line cover every sample on it,
those counted in `unfinished`, `other` and `aired` included. The run
ends with `END framed= ops= kept= dropped= gave_up=`; its `PARAMS` line
says the set, `side=calls` or `side=events`. `bytes` and `accesses` are the driver's own count
(`DW1000_WITH_SPI_COUNT`, which `build.sh` sets): the role needs it.

`spitime events` times the driver's event pass,
`dw1000_process_events()`: `txdone`, the pass that reports a send's
completion; `rxpass`, the pass that reports a frame with the probe's
full read-out, the probe's own figure; and `rxpass_min`, the same with
the minimal read-out a ranging stack makes, the frame and its RMARKER
time: the per-frame driver figure to set beside the driver's SPI
profile. Then the
latencies: `eof2cb_rx` and `eof2cb_tx`, a frame's end on the air to its callback on the chip's clock, and
`turnaround`, `rx_ok`'s start to its reply accepted. `DESIGN.md`'s
table pins none of their octets. A reception pass waits up to 1 s
for each frame: `count` frames each, four times, so at a 10 ms gap
1000 samples take 40 s. Three waits in a row with no event (no
sender) give the operation up, the rest of its samples refused, counted
in `END`'s `gave_up=`: a run without a sender ends in seconds, warns
on stderr and exits 0. A pass that
reported something else than its event is counted in `other`, its
time the pass's own on the host clock.

With `--rearm-stamp`, the driver dates each receiver re-enable its event
pass makes, one SPI access more a frame, and `spitime events` ends on
one `REARM` line, before `END`, when the driver dated any, over the frames the probe's full read-out took (those
of `rxpass`, and of the listen before the operations):

```text
REARM n=N min_us= median_us= p99_us= max_us= over=N other=N node= role=spitime run=
```

From each frame's end on the air (its RMARKER and the air after it) to
the system time the driver read one SPI access after the re-enable, so
a bound from above; `other` the stamps before the frame's end, `over`
those past the histogram's top, 1024 us. The median and the p99 are
nearest rank (the ceil(n/2)-th and the ceil(0.99 n)-th), to the
histogram's bin.

The Pi probe keeps up to 100000 samples per operation (`count`,
`build.sh` sets `DW1000_PROBE_SPITIME_COUNT_MAX`), a build without the
setting 1000: at 1000 the p99 rests on the ten slowest samples,
too few for a scheduler's tail. Repeat whole runs to see their spread.

`bytes` depends on the build and the configuration: double buffering
leaves out the reads the driver samples in its event pass, `rxauto`
adds an idle to each send, `DW1000_WITH_PROFILING` and
`DW1000_WITH_PROFILING_TXSTRT` add a `SYS_TIME` read each. The power
estimate and `rxframe` read 16 octets fewer when the chip holds no
frame's preamble count (`frame=0`: no frame since the reset, or
double buffered fewer than two).

## The check role

Can this node be measured? Its wiring and its bus checked, before any
measurement: one line per check, then the verdict, which is also the
exit status. One node, no partner. Without `--air` no frame is sent,
and the run disturbs no other node's. With `--air`, `spi_tx` puts some
313 frames on the air (10000 reads), which other runs on the channel
hear: give it a channel to itself. Why each check and what it cannot
see is in [`DESIGN.md`](DESIGN.md#the-check-role).

```sh
probe --node=rpi-b check                         # 10000 DEV_ID reads a check
probe --node=rpi-b check 100000
probe --node=rpi-b --sfd=standard check --air   # spi_tx sends: frames on the air
probe --node=rpi-d check --force                 # a chip that fails the bring-up
```

The probe checks the reset line and identifies the chip before any role
("Reading the output"), and stops when either fails. `--force` makes
`check` go on past that, with a warning, so that a node whose bring-up
fails can still be diagnosed: `reset` then fails and the bus checks
run. `reset` brings the chip up again; the five that need an
initialised chip (`spi_rx`, `spi_tx`, `irq`, `clock`, `tempvbat`) run
when that took it (`init=ok`), and skip with `reason=no-init` when it
did not.

The checks, in this order:

| `check`    | Does                                                       | Fails when                                    | Skips when                 |
|------------|------------------------------------------------------------|-----------------------------------------------|----------------------------|
| `reset`    | `dw1000_hardreset_check()`, then the chip brought up again | DEV_ID answers held, or not after the release; the bring-up refused | no reset line |
| `spi_read` | DEV_ID read `<reads>` times at the high speed              | one read is not `0xDECA0130`                  |                            |
| `spi_write`| EUI (8 octets) and DX_TIME (5): save, patterns, restore    | one pattern or the restore reads back otherwise |                          |
| `spi_long` | USR_SFD (41 octets), the same                              | the same                                      |                            |
| `speeds`   | the three above at the low speed, then at the high one, DEV_ID a tenth of `<reads>` | one of the six fails |                   |
| `spi_rx`   | the receiver on, nothing sent: DEV_ID read `<reads>` times at the high speed; what the receiver reports meanwhile taken by the probe's callbacks, the receiver put back up | one read is not `0xDECA0130`; the receiver does not start | the chip not initialised |
| `spi_tx`   | a 12-octet frame (`PROBECHECK` and the CRC) sent, 32 DEV_ID reads while it goes out, its completion waited for; again until `<reads>` reads | one read is not `0xDECA0130`; one send is refused or not complete within its airtime and 10 ms | no `--air`; the chip not initialised |
| `irq`      | SYS_MASK CPLOCK alone: the pin must rise; SYS_MASK 0: fall; then the driver's mask written back | the pin does not, within 10 ms | no pin to read; CPLOCK clear; the chip not initialised |
| `clock`    | SYS_TIME across a 100 ms host sleep                        | off the nominal rate by more than `limit_ppm` | the chip not initialised   |
| `tempvbat` | `dw1000_read_temp_vbat()`, the chip idle 1 ms after the receiver stopped | outside -40..+85 °C or 2.5..3.8 V             | the chip not initialised   |

The patterns, per register: every octet `0x55`, every octet `0xAA`,
then a walking one and a walking zero over every bit: 2 + 2 × 8 × the
length, 212 for EUI and DX_TIME, 658 for USR_SFD. The value saved first
is written back after the last pattern, whatever the patterns found.

`reset` resets the chip, then brings it up as the probe's start does:
`dw1000_init()`, `dw1000_hardreset_check()`, `dw1000_initialise()`,
`dw1000_configure()` with the run's radio. Every other check restores
what it wrote, SYS_MASK included; `spi_rx` leaves the receive timeout
as it is. The chip is left as the run found it, the receiver off and
the bus at the high speed.

The lines: `SETUP`, one `CHECK check=` line per check (six for
`speeds`, `part=` naming the check repeated), and the `CHECK result=`
line, the verdict:

```text
CHECK check=reset held=0xffffffff released=0xdeca0130 init=ok result=ok node=node role=check run=-
CHECK check=spi_read speed=high count=1000 bad=0 ones=0 zeros=0 other=0 result=ok node=node role=check run=-
CHECK check=spi_write speed=high writes=212 bad=0 first=- restored=1 result=ok node=node role=check run=-
CHECK check=spi_long speed=high writes=658 bad=0 first=- restored=1 result=ok node=node role=check run=-
CHECK check=speeds part=spi_read speed=low count=100 bad=0 ones=0 zeros=0 other=0 result=ok node=node role=check run=-
CHECK check=speeds part=spi_write speed=low writes=212 bad=0 first=- restored=1 result=ok node=node role=check run=-
CHECK check=speeds part=spi_long speed=low writes=658 bad=0 first=- restored=1 result=ok node=node role=check run=-
CHECK check=speeds part=spi_read speed=high count=100 bad=0 ones=0 zeros=0 other=0 result=ok node=node role=check run=-
CHECK check=speeds part=spi_write speed=high writes=212 bad=0 first=- restored=1 result=ok node=node role=check run=-
CHECK check=speeds part=spi_long speed=high writes=658 bad=0 first=- restored=1 result=ok node=node role=check run=-
CHECK check=spi_rx speed=high count=1000 bad=0 ones=0 zeros=0 other=0 rearms=0 frames=0 result=ok node=node role=check run=-
CHECK check=spi_tx count=- bad=- ones=- zeros=- other=- frames=- lost=- reason=no-air result=skip node=node role=check run=-
CHECK check=irq pin=yes cplock=1 high=1 low=0 result=ok node=node role=check run=-
CHECK check=clock host_us=100012 chip_us=100010 ppm=-20 limit_ppm=1120 bracket_us=6 result=ok node=node role=check run=-
CHECK check=tempvbat temp_cdeg=2300 vbat_mv=3300 result=ok node=node role=check run=-
CHECK result=ok checks=10 ok=9 failed=0 skipped=1 node=node role=check run=-
```

With `--air`, `spi_tx`'s line instead:

```text
CHECK check=spi_tx speed=high count=1000 bad=0 ones=0 zeros=0 other=0 frames=32 lost=0 result=ok node=node role=check run=-
```

(From the emulation, `make tests`, 1000 reads: not a Pi's.)

| Key          | Line         | What it is                                                  |
|--------------|--------------|-------------------------------------------------------------|
| `check`      | every check  | the check, as in the table above                            |
| `speed`      | bus checks   | `low` or `high`: the bus speed the reads and writes ran at  |
| `result`     | every line   | `ok`, `fail` or `skip`; on the last line, the verdict: `ok` when no check failed |
| `held`       | `reset`      | DEV_ID read with RSTn held low; `-` when skipped            |
| `released`   | `reset`      | DEV_ID read after the release; must be `0xdeca0130`         |
| `init`       | `reset`      | `ok` when `dw1000_initialise()` and `dw1000_configure()` took the chip again, else `fail` |
| `count`      | `spi_read`, `spi_rx`, `spi_tx` | DEV_ID reads made; `-` when skipped or not started |
| `bad`        | bus checks   | `spi_read`, `spi_rx`, `spi_tx`: reads not `0xDECA0130`; `spi_write`, `spi_long`: patterns read back otherwise |
| `ones`, `zeros`, `other` | `spi_read`, `spi_rx`, `spi_tx` | of the bad reads: `0xffffffff` (nothing drives MISO), `0x00000000`, anything else |
| `rearms`     | `spi_rx`     | receiver events taken during the reads (timeouts, rejections, overruns, frames), each followed by the receiver put back up |
| `frames`     | `spi_rx`, `spi_tx` | `spi_rx`: frames received (another node's); `spi_tx`: sends made, one per 32 reads |
| `lost`       | `spi_tx`     | of the sends, those refused, whose completion did not come within the frame's airtime and 10 ms, or whose `TX_STAMP` does not show a frame that left (read all ones, or not past the previous send's) |
| `reason`     | `spi_rx`, `spi_tx`, `irq`, `clock`, `tempvbat` | why the reads were not made: `no-air` (`spi_tx` without `--air`), `rx-start` (the receiver refused to start), `no-init` (reset left the chip unidentified or unconfigured: `spi_rx`, `spi_tx`, `irq`, `clock`, `tempvbat`); only on such a line |
| `writes`     | `spi_write`, `spi_long` | patterns written and read back, the restore not counted |
| `first`      | `spi_write`, `spi_long` | the first wrong octet, `reg:offset:wrote:read`, or `-` |
| `restored`   | `spi_write`, `spi_long` | 1 when every register read back its saved value after the patterns |
| `part`       | `speeds`     | the check repeated, `spi_read`, `spi_write`, `spi_long` |
| `pin`        | `irq`        | `yes` when the port reads the IRQ line, `no` when it cannot or none is configured |
| `cplock`     | `irq`        | SYS_STATUS CPLOCK before the check; `-` with no pin         |
| `high`, `low`| `irq`        | the pin's level after CPLOCK was unmasked, and after SYS_MASK was cleared; `-` when skipped |
| `host_us`, `chip_us` | `clock` | the time between the two SYS_TIME reads, on the host's clock and on the chip's |
| `ppm`        | `clock`      | the chip's rate off its nominal 63.8976 GHz, against the host's clock |
| `limit_ppm`  | `clock`      | the bound on `ppm`: 1000, plus twice `bracket_us` over `host_us`, in ppm, rounded up |
| `bracket_us` | `clock`      | the wider of the two reads' host brackets: the uncertainty of `host_us` |
| `temp_cdeg`, `vbat_mv` | `tempvbat` | the die in 1/100 °C, the supply in mV; `-` when the read was refused |
| `checks`, `ok`, `failed`, `skipped` | last line | the ten checks, by outcome; `spi_tx` without `--air` one skipped |

The bounds of `clock` and `tempvbat` are the probe's sanity bounds, wide
of any working node: not the datasheet's limits. `ppm` includes the
host clock's own error.

`irq` reads the pin through the driver port's `_dw1000_ioline_get()`
on the configured IRQ line: the Pi's through bitters, a Zephyr board's
through `gpio_pin_get_raw()`. With no IRQ line, or a port that cannot
read one (`port/null`, `cf2`, `chibios`, `mynewt`), it skips
(`pin=no`). The run ends with `END result= checks= ok= failed=
skipped=`, the `CHECK result=` line's counts; the exit status is 2 when
one check failed, 0 otherwise: a node a script may measure exits 0.

## The rxclear role

What the event pass's status clear does to a frame that completed after
its receiver enable, both buffers held: a measurement of the chip, not
a verdict. One node, double buffered with `RXAUTR` clear, which
`rxclear` runs with by default (it takes `--dblbuff` and
`--no-dblbuff`, not `--rxauto` or `--no-rxauto`), and a sender on the
air: run `probe tx` on
another node, at a short gap, for the whole run.

```sh
probe --node=rpi-a --sfd=standard --gap=2ms tx 100000      # the sender
probe --node=rpi-b --sfd=standard rxclear
```

Seven parts, 10 trials each, one `RXCLEAR part=` line each:

| `part`          | A trial                                                   |
|-----------------|-----------------------------------------------------------|
| `full`          | frame B lands; the receiver enabled again without reading B; frame C lands (both buffers held, the chip idle); the event pass's clear of every good-frame bit written, the host pointer toggled onto C |
| `narrow`        | the same, the clear leaving out the four bits that swing with the buffer: `RXDFR`, `RXFCG`, `LDEDONE`, `RXFCE` |
| `release`       | B's buffer toggled off with its swinging bits set; C's cleared in full with the receiver off; the host back on B's buffer; `IRQS` and the pin read, `RXFCG` alone unmasked |
| `release_rxoff` | the same, B's buffer cleared in full, receiver off, before the first toggle |
| `clear_up`      | `release`, then a full clear in that state and `IRQS` and the pin read again |
| `decode`        | `SYS_STATUS` polled until `RXDFR`, `SYS_TIME` read at once, against the frame's end on the air |
| `off`           | an off written by hand (`SYS_MASK` 0, `TRXOFF`, a clear of every event, the pointers aligned only when apart with no frame), with both buffers held, without the release of both buffers `dw1000_txrx_off()` makes there; then an enable and a frame D waited for: the chip's answer, not the driver's |

A frame not there within 50 ms leaves its trial out of its part. With
none in the first trial's wait, the run measures nothing; nor does it
single buffered, or with `RXAUTR` set. Such a run writes one line, its
`reason=`, `result=skip`:

```text
RXCLEAR trials=10 landed=0 lost=- kept=- w1=- w2=- w3=- reason=no-frames result=skip node=node role=rxclear run=-
```

| Key          | Line         | What it is                                                  |
|--------------|--------------|-------------------------------------------------------------|
| `part`       | every part   | the part, as in the table above                             |
| `trials`     | every part | trials made per part, 10; `-` when skipped before the first  |
| `landed`     | every part | trials in which both frames landed; `decode`: trials whose frame came and whose time was not before its end |
| `lost`, `kept` | `full`, `narrow` | of them, those whose frame C shows no `RXFCG` once the host is on it (lost to the clear, the stalled receiver's state) and those where it does |
| `w1`, `w2`, `w3` | `full`, `narrow`; `off` `w1`, `w2` only | `full`, `narrow`: the part's first landed trial's `SYS_STATUS` low 32 bits, before the clear, after it, after the toggle; `off`: after the off, and once D came or the wait ended; `-` when none landed |
| `irqs`, `pin` | `release`, `release_rxoff`, `clear_up` | trials in which `SYS_STATUS` `IRQS`, and the IRQ pin within 10 ms, read high back on B's buffer; `pin=-` with no pin the port reads. `release`: B's flags outlived the toggle; `release_rxoff`, B's buffer cleared first: high says the line comes from the chip's live record of C, not from the buffer |
| `w`          | `release`, `release_rxoff`, `clear_up` | the first landed trial's `SYS_STATUS` low 32 bits back on B's buffer, `RXFCG` alone unmasked |
| `after_irqs`, `after_pin`, `w_after` | `clear_up` | after the full clear in that state: trials in which `IRQS`, and the pin after 10 ms, still read high, and the first trial's word; both 0 says a status clear lets the line fall |
| `min_us`, `median_us`, `max_us`, `other` | `decode` | from the frame's end (its RMARKER and the air after it) to `SYS_TIME` read once `RXDFR` was seen: the chip's own delay before the frame is in, to one status read and the `SYS_TIME` read; `other` the trials whose time came out before the end; the median nearest rank, the ceil(n/2)-th |
| `overrun`, `free`, `none` | `off` | trials whose frame D raised `RXOVRR` (both buffers still held after the off), landed (the off released them), or did not come within 50 ms |
| `reason`     | a skip       | `single` (single buffered), `rxauto` (`RXAUTR` set), `no-frames` (no sender) |
| `result`     | every line   | `ok` on a part's line, `skip` on a run that measured nothing |

The run ends with `END result= reason= parts= landed=`: `ok` or `skip`,
the reason or `-`, the `part=` lines written (7, or 0), and the trials
landed over every part. The exit status is 2 when the run measured
nothing, 0 otherwise. Why each part, and what the bench found, is in
[`DESIGN.md`](DESIGN.md#the-rxclear-role).

## Two platforms, one instrument

Every role and every read-back is in `src/`; what differs between
platforms is the application around them. The Pi application registers
the probe's four radio callbacks (`include/dw1000/probe/callbacks.h`)
in the driver's configuration and no callback of its own: the re-arm
and every count a role reports are the probe's.

| Platform          | Built by                                    | Probe OSAL            | Roles                          |
| :---------------- | :------------------------------------------ | :-------------------- | :----------------------------- |
| Raspberry Pi      | `app/unix/build.sh`                         | `port/posix`          | every role, and the read-backs |
| `port/emulation`  | `make tests-probe` (`tests/tests-probe.sh`) | `port/posix`          | every role                     |
| a Zephyr board    | its application, outside this tree          | `port/zephyr`         | the application's choice       |

The Pi application parses its argv with the library's parser
(`include/dw1000/probe/args.h`); every value starts from the defaults on
each invocation, its line buffer grows, and the antenna delays default
to 16475 ticks each way. `PROBE_TXTEST` is the Pi application's alone.
For a board, this tree ships the sources (`dw1000.cmake`:
`DW1000_PROBE_SOURCES`, `DW1000_PROBE_ZEPHYR_SOURCES`) and two
provisions: the parser starts from the params it is given and reports
which rows the words named (`dw1000_probe_args::given`), so that a
caller can keep its own settings; and `dw1000_probe_settle_lines()`
counts a settle run's lines, so that a host buffering a run in fixed
memory can refuse one that would not fit.

## What `make tests` proves

`make tests-probe` runs eight tests, none needing hardware. Every role
is run once more in its test as a reproducibility step: with values
that are not the defaults, its `PARAMS` line must hold each of them,
its `SETUP` line the build identity and one `END` line close it, all
three ending with the run's id; **options** checks the argv side, each
option of a command line on the `PARAMS` line made from it.

- **format**: the line format, the arithmetic behind it and the settle
  rule (a still die, a die dithering a whole LSB between readings, a
  steady climb the rule must refuse), and the CIR line's base64,
  against `port/emulation`, with no radio at all.
- **exchange**: the roles against `port/emulation`. It overrides the
  POLL budgets, because a gate cannot prove a wait terminates by
  waiting out a sixty-second one. It checks:
  - a responder run nobody polls *ends* rather than hanging, its
    `STATS` line saying what it heard and why none of it was used;
  - a responder keeps its run through 1 and 3 POLLs lost in a row at
    the longest gap the rule takes, the next POLL delivered that many
    gaps late, and hears the POLL after a frame the chip rejected
    (`RXPHE`), in the wait for a POLL and in WAIT4RESP's receiver;
    the gap rule takes its bound, refuses 1us more, and moves the
    bound 1us for each 4us of wait;
  - an initiator, against a stand-in responder, resolves a four-frame
    and a single-sided exchange and records the responder's numbers as
    REPORT brought them;
  - the initiator records `no-report` and `no-response` when those
    frames do not come;
  - `twr init --settle` settles both dies before its warm-up, a
    `SETTLE` line per die per window, none of its exchanges recorded or
    in `STATS`, and the responder's die gives up by the clock when
    nobody answers;
  - `--len` puts each end's frames on the medium at the padded length,
    and their own length without it, the far end taking them and the
    initiator's records unchanged but for the stub's clock;
  - the responder's three reply modes complete, single and double
    sided, its `TWRR` line and REPORT carrying the mode;
  - a `lead` RESPONSE's `t_sr` is `t_rp` plus the lead on the 512-tick
    grid plus the antenna delay, and a `wait` one at least the reply
    time after it;
  - a `lead` already past is counted late, a reply time out of range
    refused, and the initiator prints the mode REPORT brought;
  - `tx` is told of every frame it sent;
  - `dsend` sends each frame delayed, zeroes the driver's too-late
    counters first and counts a frame whose retry was refused too;
  - `dsend` counts a send refused as busy apart;
  - `dsend` refuses `--io` without keep-on, with it hears more frames
    than it sends, and hears none without `--io`;
  - `dsend` runs under a stress it stops after, and ends on the
    driver's counters and latency figures;
  - `rx` counts received and rejected frames apart, and `rx --settle`
    ends on the rule's verdict;
  - `temperature` samples as asked, and `temperature --settle` ends on
    the rule's verdict, its SETTLE lines no sample;
  - `temperature --rxoff` writes one RXOFF line a repetition, its on
    read with the receiver listening refused, every off read with it
    idle and after at least its delay;
  - every die value of the roles but `--rxoff` is read with the model's
    receiver down at least 1 ms (`tests/probe/dieread.h`, the read
    wrapped by the linker); the responder's REPORT carries the read
    after the exchange before, none in the first; `dsend --io` samples
    only clear of the next slot; `rx` starts the receiver again after
    each read;
  - one initiator run with every line through `dw1000_emit()`: on the
    console each line ends in `*N:CRC`, N from 1 and continuous across
    `SETUP`, `PARAMS`, `TWR`, `STATS`, `END` and, built with the
    accumulator, `CIR`, every CRC its text's, no other `*`;
  - every `twr` `END` the test writes, single and double buffered, is
    read through the linker's wrap of the END writer: a responder's
    five outcomes add up to `polled=`, an initiator's uncounted counts
    stay within `uncounted=`; a held RESPONSE completion counts
    `response_failed=`, a withheld FINAL `no_final=`, an uncounted POLL
    answered `uncounted_answered=`; the initiator's warm-up and settle
    phase count `uncounted_ok=` answered and `uncounted_no_response=`
    with nobody answering;
  - the radio options take what the driver takes and refuse what it
    refuses, the combination included;
  - the `SETUP` line follows a reconfiguration;
  - built a third time with the accumulator read, CIR mode writes each
    end's two CIR lines an exchange between exchanges, with the content
    the model's accumulator was given, single and double buffered, and
    a third frame as a lost CIR;
  - the default build refuses CIR mode.
- **seq** (the seq role's test, `tests/probe/seq.c`): the
  seq role against `port/emulation`, one model playing the sender, then
  the receiver: that three cycles put on the air every frame of the
  cycle in its order, numbered, the X send taken back never reaching
  the air, with a delayed frame's `TX_STAMP` its `dx` on the 512-tick
  grid plus the antenna delay, and L after at least its listen and its
  idle; that without `--rxon` the receiver is never started but by L,
  and with it a cycle's first frame follows a gap of listening, after
  the die read;
  that the receiver logs every frame with the stamp the medium gave it,
  its carrier integrator and its timing tracking (`RXTOFS` negative,
  so sign-extended), and counts a frame with a damaged CRC under
  `rej_fce`, no line for it; then, where a Ruby is installed,
  `tools/seq-analyse.rb` on the two logs: every frame heard and paired,
  every kind a condition, every advance 0 within 0.05 ns, the
  emulation's clock having no receiver-state effect, and every tracking
  step 0; on logs built in the check, a step of known size and sign,
  and a frame with no tracking or `rxttcki=0` left out, not read as 0.
- **spitime**: the spitime role against `port/emulation`, built with
  its test hook and the port's two SPI transfers wrapped by the
  linker: that in `spitime calls` and in `spitime events` every
  operation of the set has its line, in order, every sample
  kept, median, P99 and maximum in order; that every sample of an
  operation puts on the bus the octets its line says, single and
  double buffered, before and after a frame; that single buffered,
  after a frame, the octets are the table of `DESIGN.md`; that every
  sample, seen raw and net through a second hook, is net of the `empty`
  median, floored at 0, but `eof2cb_rx`, `eof2cb_tx` and
  `turnaround`'s, kept raw; that a count of 0 or above 1000 is refused,
  nothing emitted; and that `spitime events` with the driver's re-arm
  stamp ends on one `REARM` line holding every frame of `rxpass`, and
  `spitime calls` writes none.
- **check**: the check and rxclear roles against `port/emulation`,
  built with the model's test hooks and the port's speed switch and
  SPI read wrapped by the linker. It checks:
  - a sound node passes the checks in order, `spi_tx` skipped, each
    DEV_ID read at the speed its line names, nothing sent, the chip's
    mask, configuration and radio as found;
  - with no reset line, `reset` is skipped and EUI, DX_TIME and
    USR_SFD restored;
  - DEV_ID read all ones, all zeros or with a bit stuck fails
    `spi_read` and `speeds`, each read counted by its kind (and
    `spi_rx`, which reads DEV_ID too);
  - a bit stuck on EUI fails `spi_write`, on USR_SFD `spi_long`, the
    first wrong octet named;
  - a chip answering with its reset held fails `reset`;
  - an IRQ line stuck low or high fails `irq`, and no IRQ line or
    CPLOCK clear skips it, through the emulation port's own line read
    and a model hook that holds the line;
  - with SYS_MASK read back all ones, the mask written back is still
    the driver's;
  - `spi_rx` passes on a sound model, and `spi_tx` skips without
    `--air`, nothing sent;
  - with `--air`, `spi_tx` passes, every send completed by the test's
    medium and counted by it;
  - DEV_ID damaged only while the model receives fails `spi_rx` alone,
    and only while it transmits `spi_tx` alone, `spi_read` and
    `speeds` passing (the model's SPI fault hook, conditioned on its
    state);
  - 0 reads or more than 10000000 are refused, nothing emitted;
  - `rxclear` on a sender's air runs every part, each reading as the
    bench measured, and skips single buffered and with no sender.
- **options**: the grammar. The library's table (`src/args.c`), read
  row by row so that a row added is checked with no line of the test:
  each default leaves the defaults as they were, each option accepted
  by the roles its rows name and refused by every other one, each
  range's ends taken and one past them refused, each duration refused
  bare, in an unknown unit or below a microsecond. Then the Unix
  shell's argv (`parse_args()`, in `app/unix/options.c`) on it: every
  verb and its arguments, the checks across options, a value given
  twice, this host's own options, and each refusal's message and exit
  code.
- **osal**: the probe's POSIX OSAL alone (`port/posix`, which the Pi
  application and the tests both use): the clock, wait and wake, a
  thread at the caller's priority, a `SCHED_FIFO` thread above it
  (given as root, refused otherwise), and pinning, which must leave the
  caller and its thread on one processor and give the set back. Built
  natively, and on FreeBSD also as a Linux binary when `/compat/linux`
  has a compiler, so both of the file's spellings run.
- **console**: the board's console line, the library's `dw1000_emit()`
  over the Zephyr port's `dw1000_console()` (`port/zephyr`,
  `console.c`), on the host, against stand-in Zephyr headers and a
  `printk()` that drops a message whose package is over 2047 octets, as
  the logger does under `CONFIG_LOG_PRINTK`: lines of 0 to 5700 octets
  each come out whole with their trailer and newline, a line under 256
  octets as one message; the CRC-32 against zlib's on known strings; a
  run's lines, long ones crossing the 255-octet pieces, reassembled and
  verified, N from 1 and every CRC; and a changed octet, a cut line and
  a dropped line each found by the verifier.

Neither application is built by `make tests`: the Pi's needs bitters and
Linux, the board's a Zephyr workspace. The tests link `exchange.c`, and
they build with no Zephyr tree in sight; that link is itself the check
that `exchange.c` has no Zephyr coupling.

## Two things to know before trusting a number

**Buffering moves the answer.** Every combination of single and double
buffering at the two ends resolves, and each end's buffering moves
`asym_mm` by about two centimetres, about five with both ends switched
together ([`../DW1000.md`](../DW1000.md) has the measurement). Which mode
is right is not established, so the probe's absolute distances are not
calibrated to better than a few centimetres; compare runs taken in the
same mode.

**An antenna delay holds for one channel.** A run on another channel
needs its own `--antenna-delay` for its absolute distances to mean
anything.
