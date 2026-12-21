# The probe: a measurement-only instrument

What the probe is, why it exists apart from the production stack, and
the contract its record and its exchange keep. The code it describes
lives beside this file: `probe/src/`,
`probe/include/dw1000/probe/`, and the Unix application in
`probe/app/unix/`. For building and running it, read
[`README.md`](README.md).

This document is design and contract. Numbers quoted here are quoted
because a rule rests on them; the driver-side record is
[`../AUDIT.md`](../AUDIT.md).

The Zephyr application's own facts (the CDC-ACM console
wedge, one console attachment per role, the console baud in the board
overlay, stack sizes, immediate logging) are properties of that
application and live with it, not here.

## Why there is an instrument at all

A pair-baseline measurement wants the same numbers from every link:
received signal strength, first-path strength, both dies' temperature,
the distance as measured from each end separately, and the link's
asymmetry. Ruby roles on a Linux host with a DW1000 can produce all of
that. A board running the production stack can produce one number, the
count of exchanges that resolved, because no board speaks the
instrument's exchange.

That gap is what makes counts alone useless as evidence, and three
effects show why:

- **Resolved counts cannot explain themselves.** Two pairs at
  essentially the same distance, with every other radio off, can differ
  by an order of magnitude in exchanges resolved. Nothing in a count
  says whether that is the antenna, the placement or the stack.
- **Transmit power matters enormously at short range**, and not
  monotonically: on a pair at bench distances, completions can fall to
  zero in both directions at the top of the power range while a low
  setting completes most of them. Received power tracks the setting, so
  the effect is real. A board whose transmit power is fixed at build
  time cannot be swept at all.
- **Die temperature is not stationary during a measurement.** Antenna
  delay drifts with it, so a measurement taken on a chip that is still
  warming is not the measurement you wanted. Boards report no
  temperature.

What heats the chip is the **receiver being enabled**, not traffic. A
chip with its receiver on and nothing at all arriving climbs by several
degrees a minute; the same chip with the radio off cools; a transmitter
sending thousands of frames barely moves. The rate is
board-dependent, and by more than a factor of two between board types,
so the two ends of a cross-type pair do not merely settle at different
temperatures; they approach them at different speeds.

Two consequences follow, and they are why the settle rule below is what
it is. A node can settle itself, alone: no peer, no transmitter, no
coordination, each end simply enables its receiver and waits for its own
temperature to stop moving. And receiver-on time is a systematic error
source for every ranging measurement on the bench, not only the probe's.

So the probe exists to make every node answer the same questions, by
running the same instrument everywhere.

## What it is, and what it is not

**It talks only to other probes.** It does not implement the production
ranging protocol and does not interoperate with the production firmware
on air. Because the probe core runs on a Linux host as well as on a
board, this costs nothing: every node can be a probe, so every pair is
a probe pair. The Ruby TWR roles are the independent cross-check, not a
format to imitate.

The consequence is deliberate. The probe measures the *radio path*
(antennas, placement, power, temperature) and not the production
firmware's behaviour on that path. For "is this link any good" that is
the right instrument. For "why does the production stack do badly on
this link" it is the wrong one, and such questions stay with the stacks.

That constraint is what keeps the probe small, and small is the point.
The production stack is the thing under test. Its known defects are of
three kinds: a protocol defect that costs a third of all exchanges
between two nodes; a received-power estimate off by a fraction of a dB;
a stale transmit completion that hands back the previous frame's
timestamp. An
instrument sharing that code cannot tell you whether a bad number is the
link or the stack. A probe implementing one fixed exchange has very
little to be wrong about.

So it carries no ranging protocol, no UAV layer, no host-link library,
no accelerometer, no GUI and no sniffer.

### The independence boundary

The probe shares **the DW1000 driver, and nothing above it.**

- **Shared, and unavoidably so:** the register layout, the timestamp
  path, the receive-power estimate, the transmit power encoding. Any
  instrument for this chip goes through a driver, and writing a second
  one would be a larger thing to be wrong about than the one being
  avoided.
- **Not shared:** the production stack in its entirety. No protocol
  core, no ranging state machine, no ranging history, no OSAL of its
  own, no syslog of its own.

The limitation that follows: **a driver-level defect is invisible
to this instrument.** When the probe and the production stack disagree,
the probe is evidence; when they agree, they may be agreeing on a driver
bug. [`../AUDIT.md`](../AUDIT.md) is where that risk is managed, not
here.

## Where the probe lives

The probe core lives in this repository, beside the driver it
characterises, with one thin shell per platform outside it.

```text
  decawave-drivers/
      probe/                     the core. Chip-generic mechanism.
      probe/port/<os>/osal/      host glue: wait, threads, line sink
      probe/app/unix/            the Linux shell: pin wiring, argv
      hw/drivers/dw1000/         the driver (shared, deliberately)
      port/<os>/                 the driver's own OSAL ports
      docs/                      aps011, aps013, aps014, aps006 …
```

Three reasons, all of them already true of the repository:

1. **The subject matter is already here.** `docs/` holds the
   application notes on sources of error in two-way ranging, on two-way
   ranging itself, on antenna delay calibration and on channel effects.
   That is the probe's entire bibliography, sitting next to an
   `AUDIT.md` that audits the driver against the User Manual.
   Everything the probe measures is chip characterisation, not swarm
   protocol.

2. **The portability is already here.** `dw1000.cmake` declares seven
   OSAL ports, written and in use, and the driver already builds
   standalone against `OSAL=unix`. So a Linux port of the probe costs a
   `main.c`, not a port.

3. **One commit is one instrument.** A measurement is interpretable
   only if you know which driver produced it, and the driver is partly
   what is under suspicion. Co-located, the pairing cannot be forged.

### Why not in the production stack's tree

That tree's lower layers cannot be taken without its core. Its OSAL calls into the core's syslog, its
hardware-abstraction contract includes a core header, and its Zephyr
build wraps everything in one config symbol with the core sources
unconditional. No configuration takes the OSAL without the core.

And this is policy, not accident: that tree's own design document calls
the core indivisible. Detangling it to host an instrument would mean
overturning that, in the tree where the protocol under test is actively
being changed. This repository's Zephyr module is all-or-nothing in the
same way, but here all-or-nothing yields exactly the driver the probe
wants, so the same mechanism has the opposite consequence.

### Naming: `dw1000_probe`, not `probe`

The component is `probe/` as a directory, but everything it exports
carries the driver's prefix: `<dw1000/probe/record.h>` on the include
path, `dw1000_probe_*` for C symbols and types, `DW1000_PROBE_*` for
CMake variables, `CONFIG_DW1000_PROBE` for Kconfig. That mirrors what
the driver's ports already do, and it is not only a convention point.

A bare `probe` collides with the bench's own vocabulary, where *probe*
means the **debug adapter**, the CMSIS-DAP or J-Link. Naming the
instrument `probe` too would produce sentences like "flash the probe
onto the board through the probe". There is no compile-level clash in
Zephyr, which is exactly what makes this worth writing down: the
collision is in comprehension, so nothing would ever have errored.

`.probe` being the universal driver-init verb in Zephyr and Linux idiom
is the second reason a `probe_*` prefix inside a *driver* library reads
wrong.

The board's shell noun stays `probe`: at a board's console there is no
debug adapter to confuse it with, and the ambiguity lives in the
flashing vocabulary, not the console one.

### The split line: mechanism, host, values

This repository is a general library with a licence, version tags and
seven ports. Bench specifics must not leak into it. But a two-way split
of "chip-generic versus bench-specific" is the wrong shape, for two
reasons:

- Most of what a second bench would change is neither code nor format
  but **values**: addresses, radio configuration, antenna delays,
  counts, gaps, timeouts, settle thresholds. Their type, unit, default
  and validation are chip facts; only the value is the bench's.
- The driver's port contract offers a delay, the IO lines, SPI, an
  assert and, where the port has one, a monotonic host clock
  (`dw1000_now()`, declared in `<dw1000/dw1000_time.h>`), and **nothing
  else**: no wait-for-interrupt-or-timeout. The exchange state machine
  needs both. The clock comes from the driver's port, through that one
  header, which is all the probe OSAL includes of the driver: its
  header (`<dw1000/probe/osal.h>`) and its ports' sources stay free of
  `<dw1000/dw1000.h>`. The wait is the probe OSAL's own; without it,
  every consumer would hand-roll it as its own condition variable loop. That is **host glue**, not bench knowledge, and putting
  it in the shells would mean a second lab rewriting plumbing that has
  nothing to do with its bench.
  The probe OSAL's whole surface is a sleep, the wait and its wake,
  threads (start, join) and pinning (pin, unpin), and the line sink
  (`<dw1000/probe/osal.h>`).

So the line is three-way:

> **Mechanism in `probe/`; host glue in `probe/port/<port>/osal/` beside the
> driver's ports; values in the shell.** Every state machine, formula,
> format, buffer and rule is chip-generic. Every value it needs is a
> parameter whose type, unit, default and validation live in `probe/`
> and whose value comes from the shell. What the host must supply to run
> it (a wait, a line sink; the clock is the driver port's) is the probe OSAL's and knows nothing
> about the bench. The shell is what is left: choosing values, wiring
> pins, and naming things for the people who run the bench.

What crosses each boundary:

```text
┌───────────────────────────────────────────────────────────────────────┐
│ the shell: probe/app/unix, the Zephyr application                     │
│ values: addresses, radio, power, counts, gaps, settle                 │
└─────┬───────────────────────────────────────────────────────────┬─────┘
      │ the parameter structs,                 chip bring-up, the │
      │ the emit_line callback                 four callbacks in  │
      ▾                                        the driver config  │
┌───────────────────────────────────────────────────────┐         │
│ probe/: the mechanism                                 │         │
│ the exchange, the formulas, the record, the settle    │         │
│ rule, the four radio callbacks                        │         │
└─────┬─────────────────────────┬───────────────────────┘         │
      │ sleep, wait, wake,      │ dw1000_* calls,                 │
      │ threads, pin, emit      │ dw1000_now()                    │
      ▾                         ▾                                 ▾
┌─────────────────────────┐ ┌───────────────────────────────────────────┐
│ probe/port/<port>/osal/ │ │ hw/drivers/dw1000/: the driver, over its  │
│ the host glue           │ │ own port in port/<os>/                    │
└─────────────────────────┘ └───────────────────────────────────────────┘
```

**`probe/` holds the mechanism**:

- the exchange state machine, the frame layout and the filter on its
  peer field;
- timestamp capture, the six instants and the distance formulas;
- applying the radio configuration and the antenna delays, reading
  transmit power back off the chip, and logging the configuration at
  boot;
- temperature and voltage sampling;
- the record: its field set, units, provenance slots and line
  formatting, `-` for a missing value included;
- the rule that a run's lines are handed to the shell's `emit_line` and
  written only after the run (the buffer itself is the shell's);
- the settle algorithm's windowed means, consecutive-window test and
  give-up;
- the set of roles and the identifiers they print;
- the four radio event callbacks the shell registers, with the receiver
  re-arm they do and the counts they keep (frames, completions,
  rejections and receiver overruns apart);
- the parameter struct's fields, units, defaults and validation;
- the struct of every value a run is given (`struct
  dw1000_probe_params`);
- the three lines that make a log reproduce its run (`SETUP`, `PARAMS`,
  `END`);
- the driver version on `SETUP` and `STATS`.

**`probe/port/<port>/osal/` holds the host glue**, and knows nothing about any
bench: wait for an interrupt or a timeout, a sleep, threads and pinning
(the dsend role's stress runs on them), and the line sink that a record is
written to.

**The shell holds the values**: own and peer address; channel, PRF, PAC,
preamble length, both codes, bitrate, the SFD bit, both antenna delays
and the requested power; the sampling interval and duration; the node
name and the run's id; the exchange count; the settle window length and
count, its threshold and its give-up time; the command surface and the
mapping of verbs to roles; how the parameter struct gets filled; what
only it knows of the run (the command, rebuilt from argv and quoted
for a shell; its build, its host,
its scheduling), handed to the library once with
`dw1000_probe_run_set()`; and the pin and build wiring.

Four rows are worth their own sentence, because the obvious placement is
the wrong one:

- **Formatting is core, not shell.** The line must be byte-identical
  everywhere, and the record is proved under emulation, where no shell
  exists. A formatter in the shells would be written twice and would
  drift.
- **The buffering rule is core; the buffer is the shell's.**
  Buffer-then-dump is a correctness rule of the instrument, not a
  convenience of the console. The roles state it: they hand every line
  of a run to an `emit_line` callback and call `dw1000_emit()`
  themselves only for `SETUP`, `PARAMS`, `READY` and, in CIR mode, the
  `CIR` lines between exchanges (`<dw1000/probe/exchange.h>`). The buffer behind
  `emit_line`, its size and its dump after the run are the shell's, a
  host memory-budget decision: the Pi's grows, a board's holds a fixed
  number of lines and refuses a run it cannot hold. A shell that wrote
  inline from its callback would manufacture exactly the artifact the
  rule exists to prevent, which the contract names and no test catches.
- **The radio callbacks are the probe's, not each application's.**
  `frame_wait()`'s correctness depends on which callback re-arms the
  receiver, so the re-arm contract belongs to the probe
  (`<dw1000/probe/callbacks.h>`, in `capture.c`); the shell only
  registers the four functions in the driver's configuration.
- **The TWR roles take a parameter struct.** `struct
  dw1000_probe_twr_params` has a `DW1000_PROBE_TWR_PARAMS_DEFAULT` and a
  `dw1000_probe_twr_params_valid()`, as the settle rule has its own pair
  and the radio its default and its checks: the shell chooses the
  values, and the probe owns their meaning, units and limits.

This split line is the one judgment call here that no test will catch.
If it is wrong, the symptom is slow: either bench assumptions accumulate
in a general library, or the two shells start duplicating what `probe/`
should have held.

**One chip instance per process.** The probe's state is file-static: the
capture ring and its counts (`capture.c`), the reception account and the
receiver re-arm mark (`exchange.c`), the stress (`stress.c`). A role is
the only thread that runs the event pass, which is why none of it takes
a lock, and a second `dw1000_t` in the same process would share all of
it. Two chips are two processes.

### Devicetree: the probe writes its own overlays

An instrument whose devicetree moves when the thing under test moves is
a bad instrument, so the probe does not share the production
application's board overlays. It writes near-empty ones for a board
whose DW1000 comes from upstream Zephyr's own board definition, and for
a board that needs it, the SPI pinctrl and the `dw1000@0` node, and
nothing of the accelerometer, the LEDs or the button aliases that the
production overlays carry.

**The console speed is the exception the rule has to name.** Where a
board's console runs at other than its Zephyr default, the overlay must
set it, because that is how the bench reaches the board at all: an image
without it boots correctly, runs correctly, and answers in mojibake. The
distinction to carry: board wiring and application plumbing are the
application's own, but anything the bench's side of the wire has to
agree with is shared infrastructure.

## What it does

Each item is something the bench needed and could not get from a board.

1. **One record per exchange attempt, machine-readable.** One line,
   `key=value` pairs, mirroring the Ruby roles' `TWR seq=…` format, so
   that one parser serves both. An attempt that does not resolve still
   emits a line, with a status field and whatever instants did arrive.

2. **Transmit power settable at run time, in dB, with readback of what
   was applied.** The readback is not optional: the chip's "automatic"
   setting resolves to a particular value, so a measurement that
   records the request rather than the result is recording its own
   intention.

3. **Both exchanges**, single- and double-sided, initiator and
   responder, at a fixed exchange count, so that every pair yields the
   same fields. The double-sided one reports all three estimates; the
   single-sided one reports the estimate it can.

4. **One-way roles: transmit-only and receive-only.** They separate
   transmit heating from receive heating, the distinction the settle
   rule rests on (above). They are not optional extras.

5. **Idle temperature sampling**, radio stopped, for baselines and for
   the settle-until-stable phase. Under `--rxoff` it measures instead
   how soon after the receiver stops a die read is one of the die and
   the supply (below, "Temperature is absolute").

6. **The host's share of a delayed send, under a chosen load.** The
   `dsend` role answers one question, what delayed-send lead can this
   host afford: it sends every frame as a delayed send carrying its
   timestamp, the kind of send a stack's ranging frames are, and its
   END line carries the driver's latency figures and too-late counts
   for the run. `tx` stays a plain traffic source, the flood an `--io`
   load hears. The lead a stack can afford is then measured on the host alone, without
   the stack whose timing is in question, under one of three loads that
   add up: a baseline with nothing else running, +io (the receiver on,
   a peer's `tx` flooding it) and +cpu (a thread above the sender,
   busy a set share of every period). The stress is written once in
   `stress.c` over the probe OSAL's threads and pinning
   (`dw1000_thread_start()`, `dw1000_pin()`), so a
   Pi and a board run the same load. Contention for the bus alone is not offered: the
   sender is the one thread that owns the chip, its events included,
   so no other bus user exists to delay a send; preemption (an
   interrupt, a higher priority) is what gets inside it, and the
   stress thread never touches the chip. The sender
   is an ordinary thread unless `--rt` makes it real-time: a stack's
   sender is one, so the default measures the host a stack meets, and
   `--rt`, named by `rt=` and `sched=`, is a second instrument beside it, the
   stress kept one level above the sender and below the kernel's
   interrupt threads. The Pi
   application is built with `DW1000_WITH_PROFILING`, and only this
   role reports its figures. The cost is one `SYS_TIME` read more in a
   delayed send through the driver's send (`dsend`, `spitime`) and in a
   delayed start the chip refuses as too late (`seq send`, `twr resp`
   under `--reply-lead`).

7. **A frame after a given radio history, seen by another chip.** The
   `seq` role: a sender's fixed cycle of frames, each after its own
   history (receiver off or on, idle, a send taken back), and a
   receiver that timestamps them and counts what its chip rejects, so
   that a script on the host can say how far the sender's counter moved
   across each event, and the receiver's counts whether the frame
   decoded. See [The seq role](#the-seq-role).

8. **The time of each driver operation.** The `spitime` role: per
   low-level operation, the time one driver call takes, on the host's
   clock or the chip's, and the octets it puts on the bus. See
   [The spitime role](#the-spitime-role).

9. **A node checked before it is measured.** The `check` role answers
   one question, can this node be measured: the reset line, the SPI bus
   at both speeds, the interrupt line, the chip's clock and its
   sensors, one line each, nothing sent, then a verdict that is also
   the exit status. See [The check role](#the-check-role).

10. **What a status clear does to a frame, both buffers held.** The
   `rxclear` role: the chip's answer to the clears and toggles a
   double-buffered event pass writes, measured on a sender's air, one
   line per part. See [The rxclear role](#the-rxclear-role).

11. **The same core on Zephyr and on Linux.** Not a reimplementation:
   the same `probe/` sources, over `OSAL=zephyr` and `OSAL=unix`. This
   is what makes a board-to-host pair measurable at all. It holds for
   every role and every read-back: all of them are in `probe/src`, and
   a shell only chooses the values it hands them.

## One question a role

Each role answers one question, and its name says which. A variant of
a question is an option of its role, never a role of its own: twr's
and seq's `--listen`, `--len` on twr, tx and seq send, `temperature
--settle`.

| Role                  | Its question                                        |
| :-------------------- | :-------------------------------------------------- |
| `check`               | can this node be measured?                          |
| `rxclear`             | what does a status clear do to a held frame?        |
| `twr init`, `twr resp`| the distance, with every timestamp behind it        |
| `tx`                  | none: a plain traffic source, the others' sender    |
| `rx`                  | what does a listening receiver take, and the die?   |
| `temperature`         | what does the die do, the radio stopped?            |
| `dsend`               | what delayed-send lead can this host afford?        |
| `seq send`, `seq receive` | how does a frame after a given history look to another chip? |
| `spitime calls`       | what does each driver call cost?                    |
| `spitime events`      | what does a frame or a completion cost the host?    |

Where two roles look alike, what separates them:

- **`tx` and `dsend`.** `tx` sends immediately, one frame a slot: the
  sender `rxclear`, `spitime events` and `dsend --io` run beside.
  `dsend` sends every frame delayed, and its `END` line carries the
  driver's delayed-send counters and latency.
- **`rx` and `seq receive`.** `rx` counts frames and logs none; `seq
  receive` writes one `SEQRX` line per frame of the seq sender.
- **`spitime calls` and `spitime events`.** The calls need no partner;
  the event pass needs a sender's frames.
- **`check` and `rxclear`.** `check` is a verdict on the node, its
  exit status 2 when one check failed; `rxclear` measures what the chip
  does, one line per part.

`PROBE_TXTEST` stays in the Pi application, outside the roles: it
polls `TXFRS` with no event pass, which `check --air`, sent through
`dw1000_tx_send()` and the event pass, does not cover.

## The exchange

**Two exchanges, not one.** Single-sided two-way ranging and
double-sided, selected by a parameter, with the record naming which
produced it in `exchange=ss` or `exchange=ds`.

The double-sided estimators are those of the Ruby roles' `twr_init` /
`twr_resp`, the independent cross-check, computed over the same six
instants. The frames that carry those instants are this instrument's
own.

```text
   initiator                                   responder
      │ ── POLL ────────────────────────────────▸ │   t_sp / t_rp
      │ ◂──────────────────────────── RESPONSE ── │   t_sr / t_rr
      │ ── FINAL ───────────────────────────────▸ │   t_sf / t_rf
      │                                           │   (pause)
      │ ◂────────────────────────────── REPORT ── │
      │   carries t_rp, t_sr, t_rf + the responder's sensors
```

Three consequences that are built in, not discovered:

- **Six instants, three of them carried in a frame.** `t_sp`, `t_rr`
  and `t_sf` are the initiator's own; `t_rp`, `t_sr` and `t_rf` are the
  responder's, and travel in REPORT. POLL, RESPONSE and FINAL carry no
  payload. A frame cannot carry its own transmit instant, so the
  instants have to go in a frame of their own, and REPORT is that frame.
- **REPORT is untimed, so it waits.** It takes no timestamp, so the
  responder sends it after a fixed pause (`dw1000_probe_twr_params`'s
  `report_delay_us`, 2 ms) that leaves the initiator all the time it needs to have its
  receiver up, on any platform and in either receive mode. A
  single-sided run with `--cir` at both ends pauses
  `report_delay_cir_us` (4 ms) instead: the initiator reads the
  RESPONSE's CIR before it arms its receiver for REPORT. Every
  combination of single and double buffering at the two ends resolves.
- **Only the initiator emits the record.** It holds both ends' numbers
  because REPORT brought them, and the responder's temperature, voltage,
  receive power and first-path power ride in REPORT beside its instants,
  so reporting *both* dies' readings is a wire-format requirement, not
  two local reads. The responder emits `READY`, a `STATS` line of its
  own, and one `TWRR` line per POLL it heard (what it heard and sent of
  the exchange, the FINAL's receive diagnostics with it), and no
  records: the initiator's record cannot tell a lost POLL from a lost
  RESPONSE, and the two logs joined on `xseq` can.

The price of recording at the initiator: every estimate needs `t_sr`,
which only REPORT brings, so an attempt whose REPORT is lost has no
distance at all.

### Padded frames

`--len` (`dw1000_probe_twr_params`'s `len`) pads every frame shorter
than it to one PSDU length, zeros after the frame's own fields, so that the
length a receiver demodulates is a setting and the clock offset can be
compared across lengths. Three choices keep it out of the way of
everything else:

- **The pad goes after the fields, and only `frame_send()` adds it.**
  The builders and the decoders are those of an unpadded run; a
  receiver already asks a frame only for a minimum length, so a
  padded one passes the same predicate and its pad is never read. A
  capture slot keeps the first 96 octets of a longer frame: what is
  cut is pad.
- **Each end pads by its own setting.** The responder could copy the
  POLL's length instead, but then the length of its RESPONSE would be
  a fact of the air rather than of its configuration, and its `SETUP`
  line could not state it. As it is, each node's `SETUP` line says the
  length of every frame it sent, and the two ends are given the same
  value as they are given the same radio.
- **A frame is padded only when it is shorter.** The shortest length
  is 14, the header-only frames' (POLL, RESPONSE, FINAL); below it
  nothing would be padded, so the parameters are refused. REPORT, 60
  octets, goes out as built for a smaller setting and is padded by a
  larger one: padding is never a cut. A setting from 14 to 59 therefore
  sets the length of the header-only frames and leaves REPORT at 60,
  which is how the RESPONSE sent after a reception is sized without
  moving the REPORT. The longest is 127, a standard frame.

`--len` is one option for every role that sends a frame of its own:
twr, tx and seq send take it with this meaning and this range, each
into its own field (`dw1000_probe_params`'s `len` for tx,
`dw1000_probe_seq_params`'s `len`), so that the long-frame question
(`DW1000.md`, "A long frame sent more than about 100 µs after a
TRXOFF loses its data") is asked the same way of each. dsend does not
take it: its frame carries its timestamp, and its length is not the
question.

### The responder's reply timing

`--reply-lead` and `--reply-wait` (`dw1000_probe_twr_params`'s `reply`
and `reply_us`) give the responder one reply time, POLL's reception to
RESPONSE, reached two ways:

| Mode        | Who times RESPONSE | How                                           |
| :---------- | :----------------- | :-------------------------------------------- |
| `immediate` | nobody             | sent as soon as the host gets to it           |
| `lead`      | the chip           | delayed send, DX_TIME = `t_rp` + `reply_us`   |
| `wait`      | the host           | wait `reply_us` from the rx_ok that took POLL, then send at once |

**Why.** At one reply time the two modes differ in the mechanism only:
a DX_TIME against a host wait. A delayed send is armed from IDLE:
`frame_send()` turns the receiver off to prepare it, and it stays off
until RESPONSE. Single buffered it is off from POLL on, so for the
whole lead. Double buffered the driver has it up again after POLL, and
it goes off only when the responder prepares the send, so it is off for
the lead less the host's time from POLL to that point. The receiver-off
step (`DW1000.md`, "The clock runs at one rate with the receiver on
and another with it off") then lengthens `reply1` by ε times the off
time and shortens both double-sided estimates. Comparing `lead` with `wait`
at one `reply_us` asks that question inside a ranging exchange, with
the rest of the exchange unchanged. What the receiver does during a
`wait` follows the buffering, from the code rather than measured:
double buffered the driver keeps it up after POLL (the comment atop
`frame_wait()`), so it listens until `frame_send()` turns it off for
RESPONSE; single buffered it is off from POLL on, as in `lead`.

Four choices:

- **`wait` is timed on the host clock**, from the rx_ok's `dw1000_now()`
  (`rx_capture`'s `host_at`), not from `t_rp` through `SYS_TIME`: the
  conversion would add an SPI read inside the reply being measured. Its
  reply time is therefore `reply_us` plus the POLL's tail after its
  RMARKER, the interrupt latency and the send, never less.
- **RESPONSE embeds nothing.** No frame of the exchange carries its own
  transmit time (`t_sr` rides in REPORT), so `lead` is a plain delayed
  start, `dw1000_txrx_set_time()` then `DW1000_TX_DELAYED_START`. A start
  the chip refuses as too late (`DW1000_TX_ERR_TOO_LATE`) is a lost
  RESPONSE, counted apart (`reply_late`).
- **The range is refused, not stretched.** The floor is one frame's
  airtime (POLL's tail and RESPONSE's preamble) plus the host's setup,
  `DW1000_PROBE_TWR_REPLY_SETUP_US` (2 ms; a Pi answers in 0.92 ms, a
  board in 1.49 ms). The ceiling is the frame timeout less both: the
  initiator learns the mode only from REPORT, after RESPONSE, so it
  cannot widen its RESPONSE wait; the responder's own `frame_timeout_us`
  stands for the initiator's, which the shell does not change.
  `dw1000_probe_twr_params_valid()` checks the part with no airtime,
  `dw1000_probe_twr_reply_range()` the rest once the radio is up.
- **REPORT carries the mode.** One octet of mode and four of
  `reply_us` after the receive diagnostics, then the POLL's LDE
  threshold. REPORT is 62 octets with them, so 62 is the shortest
  `--len` that gives every frame of the exchange one length. The initiator, which takes no option, prints
  what REPORT said; the responder prints its own on `READY` and on
  every `TWRR` line. FINAL, the initiator's, is not affected.

### A listen before a frame

`--listen=FRAME:LISTEN[,IDLE]` (`dw1000_probe_twr_params`'s
`listen_frame` and `listen`) puts a radio history before one frame an
end sends: the receiver on, a `TRXOFF`, the radio idle, then the
frame. A long frame sent more than about 100 µs after a `TRXOFF` loses
its data (`DW1000.md`, "A long frame sent more than about 100 µs after
a TRXOFF loses its data"). The option makes that measurement inside a
real exchange, where seq's L frame (The seq role) is the same history outside one.

| FRAME | Takes one | Why |
| :-- | :-- | :-- |
| REPORT | yes | sent after a fixed pause nothing measures; the window is inside it |
| POLL | yes | sent at the end of the gap, which the exchange does not measure; the window is inside it |
| RESPONSE | no | answers POLL after the reply time, which the exchange measures |
| FINAL | no | answers RESPONSE after the initiator's reply time, measured too |

The frame keeps its time: the window is scheduled back from it
(`listen_before()`), the same sleeps and writes before REPORT and
before POLL, and the two together are at most the time before the
frame less `DW1000_PROBE_TWR_LISTEN_MARGIN_US` (100 µs, the writes
after the window). A POLL whose gap the CIR lines' write left too
short goes after the window, late, rather than cut it.

The idle keeps the events the chip raised before it, and the history
holds through them: a receive error or timeout reported during the idle
counts but does not restart the receiver (`_dw1000_probe_rx_rearm_hold()`).
A frame the window takes is no wait's: it is counted unwatched at once,
or, when frames from before the window still wait in the ring, marked
there (`struct rx_capture`'s `unwatched`) and counted when a wait
reaches it, never matched.

### The single-sided exchange, and why three estimates

```text
   initiator                                   responder
      │ ── POLL ────────────────────────────────▸ │   t_sp / t_rp
      │ ◂──────────────────────────── RESPONSE ── │   t_sr / t_rr
      │ ◂────────────────────────────── REPORT ── │
      │   carries t_rp, t_sr + the responder's sensors
```

Four instants, one estimate, and three frames: REPORT carries the
responder's two instants as it does in the four-frame exchange. It is worth having for two reasons: it is
less airtime and fewer chances to lose a frame, and it is the
estimator whose error is *most* informative, because what wrecks it is
exactly the thing double-sided ranging exists to cancel.

On the four-frame exchange, each interval is measured on one clock:

```text
             initiator                          responder
                 │                                  │
┌          t_sp  │ ── POLL ───────────────────────▸ │ t_rp  ┐
│ round1         │                                  │       │   reply1
└ ┌        t_rr  │ ◂─────────────────── RESPONSE ── │ t_sr  ┘ ┐
  │ reply2       │                                  │         │ round2
  └        t_sf  │ ── FINAL ──────────────────────▸ │ t_rf    ┘
                 │                                  │
                 │ ◂───────────────────── REPORT ── │
```

The four intervals of an exchange are

```text
   round1 = t_rr - t_sp      reply1 = t_sr - t_rp
   round2 = t_rf - t_sr      reply2 = t_sf - t_rr
```

and `round1` and `reply2` are measured on the **initiator's** clock
while `reply1` and `round2` are measured on the **responder's**. A
crystal offset between the two nodes therefore biases them differently,
and the three estimators absorb that differently:

```text
   single-sided          (round1 - reply1) / 2

   symmetric, "classic"  ((round1 - reply1) + (round2 - reply2)) / 4

                          round1·round2 - reply1·reply2
   asymmetric, Neirynck  -------------------------------
                         round1 + reply1 + round2 + reply2
```

On a true 1032.0 mm link with the responder's crystal 20 ppm fast (an
ordinary part-to-part offset, not a fault):

| Estimator    | Reports       | Error       |
| ------------ | ------------- | ----------- |
| single-sided | **-140.8 mm** | -1172.8 mm  |
| symmetric    | 1172.9 mm     | +140.9 mm   |
| Neirynck     | 1032.2 mm     | **+0.2 mm** |

Single-sided does not merely degrade, it goes negative. That is why the
distance fields are signed, and it is why a **double-sided exchange
emits all three** rather than picking one: `round1` and `reply1` are
present in a four-frame exchange too, so the single-sided estimate comes
free, over *identical* timestamps. Comparing estimators on one exchange
is a different and much better experiment than comparing them across
separate runs, where the link has moved underneath.

So the spread between the three is not noise to be averaged away. It is
a measurement of the clock offset between the pair, which is a property
of that pair.

**Semantic parity, not just format parity.** Matching field names while
computing them differently would be worse than not matching at all: the
mismatch would stop being visible. The probe computes `sym_mm` and
`asym_mm` by the same two formulas over the same six instants as its
reference implementation.

**Addressing is a deliberate departure.** The Ruby exchange carries no
address: it filters on a mark, a type and a sequence byte alone. Taken
verbatim, any probe on the channel would answer any other probe's POLL,
and the requirement not to collide with the production nodes would be
unfulfillable. So the probe adds a peer field to the frame header and
filters on it. Like the departures below, it is stated in the log
rather than discovered from a distance that makes no sense: each end's
`PARAMS` line carries its `own_addr`, the initiator's its `peer_addr`
too. The TWR record carries neither.

**Start ordering.** The responder prints `READY` before listening, and
the initiator is started after it. The initiator then runs a stated
number of warm-up exchanges, unrecorded, before the counted run
begins. A responder that is not yet listening loses the opening
exchanges, the shape of result that makes counts alone untrustworthy
(Why there is an instrument at all).

**A ranging pair settles on its own exchanges.** `twr init --settle`
runs exchanges until both dies settle, rather than leaving the pair to
an `rx --settle` beforehand: the dies then settle under the load they
are measured under, the exchanges' own duty cycle, and the reading of
each die is the one its records carry (the initiator's taken with its
receiver down, the responder's brought by REPORT), so nothing changes
between the settle and the run but the counting. Each die is its own
attempt of the rule (`struct dw1000_probe_settle_pair`, tested without
a chip), because the two dies settle at different speeds, and the
phase ends only when both have a verdict. The exchanges come at their
own pace, so each series is sampled at the rule's interval, the first
exchange past each due time feeding it: a window then spans the time
the rule says, whatever the gap. A responder that never answers leaves
its series empty, which is why the clock can give up for it. The phase
comes before the warm-up, which keeps its meaning, the exchanges that
bring the link to a steady state just before the counted ones; the
STATS frame account restarts after the phase, so it covers what it
covers without `--settle`.

**An uncounted exchange writes no line at either end.** A settle phase
is thousands of exchanges, and a responder cannot tell them from the
counted ones by anything on the air but what the POLL says. So the
initiator's POLL says it: a flags octet after the header, bit 0 for an
exchange it does not count, sent only when a flag is set, so that a
counted POLL is the header alone and a padded one's pad, zeros, reads
as no flag; bits 1 to 7 are reserved, sent 0 and ignored. The warm-up
is flagged too. Neither end then writes a `TWRR` or a `CIR` line for
it: on a board the per-run buffer would fill with the phase's `TWRR`
lines before the counted ones came, and the counted ones are those the
loss is joined on (`xseq`); a `CIR` line is some 5.4 KB. Everything
else stays a counted exchange's: the frames, the REPORT and its die,
the CIR read itself, so that the timing is the same, only its line
dropped. The responder counts what it served so in its END's
`uncounted=`. An uncounted POLL is one octet longer, which at
`--len=14` makes it 15.

**END accounts for every exchange, the uncounted ones too.** With no
line for them, the counts are all a log keeps of thousands of settle
exchanges, and a loss there must still say which frame was lost and on
which side. So each POLL the responder hears has exactly one outcome,
each with its key (`answered`, `report_failed`, `reply_late`,
`response_failed`, `no_final`), and the five add up to `polled`; a
gate checks the sum on every responder `END` the suite writes. The
uncounted ones' share is one more key, `uncounted_answered`, rather
than a second set of five: the counted exchanges have their `TWRR`
lines for the detail. The initiator counts its uncounted records the
same way (`uncounted`, `uncounted_ok`, `uncounted_no_response`): a
`no_final` at the responder that the initiator's
`uncounted_no_response` matches is a RESPONSE the initiator missed.
These keys come after the older ones, whose meaning is unchanged, so a
parser written for a log without them reads the keys it knows.

**The responder's wait is bounded, and ends its run.** The first POLL
gets sixty seconds and each one after it ten, both fields of the
`dw1000_probe_twr_params` (`first_poll_timeout_us`, `poll_timeout_us`), which
is how the gate proves a run nobody polls ends rather than hangs. A
POLL the responder loses (the chip rejects it, or it is not heard)
stretches its wait by one gap and one attempt, so the initiator's gap
is bounded to leave room for three lost in a row
(`DW1000_PROBE_TWR_POLLS_LOST_MAX`): four gaps and attempts below the
wait. With room for none, one rejected POLL ends the responder's run
while the initiator goes on polling nobody. A wait that runs out ends the
run: before any POLL it means nobody came, after one that the
initiator has finished. So the responder's count is a ceiling on the
POLLs it hears, the initiator's warm-up and settle phase included,
which it cannot tell from the rest: it must be at least the
initiator's count plus its warm-up, with room for a settle phase, or
the initiator's last exchanges go unanswered. Its `STATS`
line says which it was: `of=` is the POLLs it heard (END's `polled=`),
`ok=` the exchanges whose REPORT left (END's `answered=`). An unbounded wait
would be the one failure this instrument could not report: absence,
indistinguishable from a responder that was never started.

## The record

The field list, in order, as the Ruby roles emit it:

```text
TWR seq= t_sp= t_rp= t_sr= t_rr= t_sf= t_rf= sym_mm= asym_mm=
    resp_temp= resp_vbat= init_temp= init_vbat=
    resp_rx= resp_fp= init_rx= init_fp=
```

Units: instants in device clock ticks; distances in millimetres;
temperature in hundredths of a degree Celsius; voltage in millivolts;
receive and first-path power in hundredths of a dBm, negated. A missing
value is rendered `-`.

The probe appends seven fields of its own after those, ahead of
`status=` and the provenance below, so that a positional reader of the
reference's fields still works:

```text
    exchange= ss_mm= init_ttck_ppm= init_rxtofs= init_rxttcki=
    init_carint_ppm= init_ivl_ppm=
```

`exchange` and `ss_mm` say which exchange ran and what a single-sided
estimate makes of it. The next two are the responder's clock offset as
the initiator's receiver tracked it on the RESPONSE, in ppm with three
decimals (parts per billion in the record), from the chip's two
estimators: the timing tracking and the carrier integrator. They are
taken on the RESPONSE because it closes `round1`, whose partner
`reply1` is the interval on the responder's clock a single-sided
estimate has to correct. They are read inside `rx_ok`, with the frame,
because double buffered the integrator is the driver's per-frame sample
only until the callback returns. `init_rxtofs` and `init_rxttcki`,
beside the first, are the two registers it is computed from, raw:
the ratio, rounded to the thousandth of a ppm, drops the interval it
was counted over and the resolution one count of `RXTOFS` stands for,
and a comparison of the tracking across frame lengths wants both. The
last, `init_ivl_ppm`, is the same
offset from the instants alone, the interval method:
`(t_rf - t_rp) / (t_sf - t_sp) - 1`, the responder's POLL-to-FINAL
interval over the initiator's, with the same sign; the initiator holds
all four once the REPORT is in, so it costs no frame.

Sixteen more follow them, the receive diagnostics, eight per side:

```text
    resp_rxpacc= resp_rxpacc_nosat= resp_fp_index= resp_fp_ampl1=
    resp_fp_ampl2= resp_fp_ampl3= resp_std_noise= resp_cir_pwr=
    init_rxpacc= init_rxpacc_nosat= init_fp_index= init_fp_ampl1=
    init_fp_ampl2= init_fp_ampl3= init_std_noise= init_cir_pwr=
```

They are the raw register values `dw1000_rx_get_diagnostics()` reads,
unscaled, in the User Manual's units: `RXPACC` (UM 7.2.18),
`DRX_RXPACC_NOSAT`, `FP_INDEX` and `FP_AMPL1` (UM 7.2.23), and
`FP_AMPL2`, `FP_AMPL3`, `STD_NOISE` and `CIR_PWR` (UM 7.2.20).
`resp_` is the responder's reception of the POLL, `init_` the
initiator's of the RESPONSE: the frames `resp_rx`/`resp_fp` and
`init_rx`/`init_fp` are estimated on, and six of the eight values are
what those estimates are computed from, so a reader can redo them, or
compute another. Each has its own presence bit and prints `-` when its
frame's values never reached the record. The responder's eight travel
in REPORT, payload octets 25 to 40 after the presence word at 23,
taken when the POLL was captured.

Two more follow, `resp_max_noise= init_max_noise=`: `LDE_THRESH` (UM
7.2.47.1) on the same frames, raw, read only while a twr role runs (one
register read more a frame single buffered, the driver's sample double
buffered). The responder's travels in REPORT's last two payload octets,
under a presence bit of its own.

Then `resp_die_pmsc= init_die_pmsc=`: `PMSC_STATE` read just before
each end's temperature and voltage read, present when that read is.
A read with the receiver on returns values that are not the die's or
the supply's: the driver refuses one, and the probe reads with the
chip idle, so a value comes with `PMSC_STATE` 1. The responder's
travels in the unused bits 8 to 12 of REPORT's presence word, under
bit 6, which keeps REPORT at 48 payload octets: a REPORT of a probe
without the field parses, with the state absent.

The last of the probe's own fields are the exchange number the frames
carried and the responder's reply timing, as REPORT stated it:

```text
    xseq= reply= reply_us=
```

`seq` counts the recorded attempts; `xseq` counts every attempt, the
settle phase's and the warm-up included, and is what the header
carries, 32 bits: its low byte
where the reference's one-byte sequence is (byte 4), bits 8 to 31 in
header bytes 9 to 11. Every frame of an exchange carries it. The
responder takes it from the POLL it accepts, whatever its value; from
there each end matches on all 32 bits (the initiator its RESPONSE and
REPORT, the responder its FINAL), so a frame of an exchange 256
attempts earlier is not taken for the current one, and the two ends'
accounts of one exchange can be joined on it. Both ends must share the header:
a probe of either side built without it does not match the other's
frames.

The header, byte by byte (`frame_build_header()` in
`probe/src/exchange.c`), `dst` and `src` little-endian:

```text
           +0              +1              +2              +3
    ┌───────────────┬───────────────┬───────────────┬───────────────┐
 0  │      'd'      │      'w'      │      'p'      │     type      │
    ├───────────────┼───────────────┴───────────────┼───────────────┤
 4  │   xseq 0-7    │              dst              │      src      │
    ├───────────────┼───────────────┬───────────────┼───────────────┤
 8  │      src      │   xseq 8-15   │  xseq 16-23   │  xseq 24-31   │
    └───────────────┴───────────────┴───────────────┴───────────────┘
```

A POLL of an uncounted exchange carries one more octet after the header,
its flags: bit 0 set, bits 1 to 7 reserved, 0 (above, "An uncounted
exchange writes no line at either end").

Two deliberate departures from the reference:

- **A `status=` field, and a line for every attempt.** The Ruby roles
  emit nothing at all for an exchange that does not resolve. Mirroring
  that exactly would make the probe a *regression* on the one statistic
  boards already provide, the resolved count. The probe emits a line
  per attempt, carrying whatever instants arrived.

  `status=` names the first link that failed in the chain POLL,
  RESPONSE, FINAL, REPORT, the instants, the arithmetic: `ok` when none
  did, `no-<thing>` for a lost frame or instant, `bad-<thing>` for
  failed arithmetic (the values are in `<dw1000/probe/record.h>`, in
  that precedence order). It never says which values exist: the `-`
  marks do, except that `ok` promises every distance the exchange
  yields is printed. A separate `distances=` key would restate the
  presence marks and could contradict `status=`; a partial-distance
  status was refused because `bad-distance` already keeps `ss_mm` in its
  cases.
- **Provenance.** Every line says where it came from, last and in one
  order: `node`, `role` (with `end` after it for the two ends of `twr`
  and of `seq`) and
  `run`, the id the shell gives the run: `--run`, or on the Pi by
  default the UTC time to the second and the node, which joins the two
  ends' logs by hand without a word passed between them.
  Transmit power is not on the TWR line; it rides the `STATS` line, as
  in the reference, so that one parser still serves both.

### What a transmit power read-back is worth

The driver's cached transmit power is **not**
the request: the clamp and the encode happen first, and the automatic
setting is resolved out of the power table, so the cache already holds
the exact word that goes on the wire. Nor does reading back catch an
encoder defect: the decode is the exact inverse of the encode, so a
wrong encoder round-trips cleanly through its matching decoder.

What a read-back is genuinely worth is narrower, and it is enough:
**it asserts that the chip is in the state the driver believes.** A
write that did not land, a reset, a brownout, a radio that came up
wrong: none of those are visible in the cache, and all of them
invalidate every number in the run. For a production stack that is not
worth a bus transaction. For an instrument it is, because nothing else
in the record would reveal it. That class includes a board whose
DW1000, after a flash, reports no transmissions until it is
power-cycled.

So the register is read back, a cheap assertion that the radio is
configured as assumed: once for `SETUP` (`dw1000_get_radio_state()`)
and once more, fresh, for `STATS` (`dw1000_tx_get_power()`), each
decoded by `dw1000_tx_power_to_05db()`. `STATS` prints the read-back as
`tx_power_db` (`off` when the output is disabled) and the request
beside it as `tx_power_req_db` (`auto` for the automatic setting), so a
reader never takes one for the other.

### Radio configuration parity is not a formality

A field that differs between the probe and the production stack fails
in one of two ways, and how each is caught says what to build.

**Antenna delay** calibrated for the wrong distance is tens of ticks
out, about a tenth of a metre of range. It is caught in *seconds*,
because both firmwares log the delay at boot and the two lines sit next
to each other.

**The proprietary SFD bit** clear where the production stack sets it is
not cosmetic: it selects the `CHAN_CTRL` SFD mode and with it the
`RXPACC` adjustment, which is the `N` of the UM §4.7.1 power formula.
With the bit clear, the probe's received power sits a few tenths of a dB
from the production stack's, the same magnitude as the estimate error
this instrument exists to detect. It is caught only by reading two
source trees side by side and noticing a field the probe does not set.
So the probe takes no SFD by default: a run on the air names it
(`--sfd`), and one that does not is refused.

The second class is slow to find while the boot log carries the antenna
delay and nothing else. So every run states its **full**
radio configuration (channel, PRF, bitrate, preamble length, PAC, both
codes, the SFD, both antenna delays and the transmit power) in one
line, in a fixed order, read back off the chip (the PAC apart: the chip
holds a tuned `DRX_TUNE2` word and not the size, so `pac` comes from the
driver's applied configuration): the `SETUP` line each
role emits before anything else, with the conditions it reads under
(`dblbuff`, `rxauto`, `send`, `cir`) after the radio. A difference then costs a diff rather
than an afternoon, the next such field cannot hide by being one nobody
thought to check, and two runs at different settings cannot be
confused afterwards.

### A run's log reproduces it

A finding is worth what its re-measurement is, so a log alone must say
what ran: which build, which values, what came of it. Three lines do
it, written by the library, so that both shells print them the same:

```text
SETUP   radio read back │ driver= app= bitters= firmware= host= sched= governor=
PARAMS  every value the role ran with, defaults filled in
PARAMS  cmd_part=I/N cmd='…'   (one line per 160 octets of the command)
…       the role's measurement lines
END     the role's result struct, by key
        └ each line: … node= role= [end=] run=
```

- **The values in PARAMS are the role's, not the shell's echo.** The
  shell describes the run once (`dw1000_probe_run_set()`: its id, the
  command, its identity, its `struct dw1000_probe_params`); each role
  copies those params and writes in the values it was itself called
  with, and the driver's three switches as `dw1000_init()` was given
  them. A shell that passed a role something its params do not say
  still gets a true line. What only the shell holds (the radio as
  asked, the requested power, `rt`, `force`) prints `-` when it set no
  params, so that an application that describes no params prints `-`
  rather than a default it did not use.
- **One struct for every role.** `struct dw1000_probe_params` holds
  every option of every role, so one parser fills it on every platform
  (below, "One grammar"); a role reads its own fields. The Unix shell
  hands argv to the parser and calls each role with its fields.
- **PARAMS follows SETUP, straight to `dw1000_emit()`, and costs no
  RAM.** Both are written before anything is in flight, each line made
  in the one stack buffer SETUP is made in (`DW1000_PROBE_RECORD_MAX`)
  after the line before it is written. The command, up to
  `DW1000_PROBE_CMD_MAX` (1024) octets with its terminating NUL, would
  not fit that buffer, so it goes
  on `PARAMS cmd_part=I/N` lines of its own, `DW1000_PROBE_CMD_PART`
  (160) octets a line: four times that, every octet a quote, still
  fits. A board's line sink takes whole lines, and a board has no 2 KiB
  to spare for one long one.
- **The build is named down to the libraries it runs on.** `driver=`
  is the driver's version and tree; on a Pi `bitters=` is the bitters
  library linked (`bitters_version()`), the layer between the driver
  and the Pi's SPI and GPIO devices; on a board `firmware=` stands for both, its
  commit fixing what it was built from.
- **The command is quoted for a shell.** Each word that needs it is
  quoted by the shell that joins them, and each part goes between
  single quotes with each quote in it written `'\''`: one shell read of
  each value gives its part, the parts joined the command, a second
  read its words.
- **END replaces the shells' summaries.** A result printed as prose by
  each shell is written twice and drifts; END is the result struct
  under its field names, through the same buffered `emit_line` as the
  role's other lines, and its last. A run refused before SETUP writes
  nothing, END included: the shell says why on stderr.
- **One line shape.** `TAG key=value …`, the origin last on every line:
  `TEMP` names its three values (`elapsed_s= temp_cdeg= vbat_mv=`),
  and `TEMP`, `REARM`, `STATS` and `READY` all close on `node= role=
  [end=] run=`.
- **Every line carries its own check, `*N:CRC`.** A console can mangle
  a line (a UART dropping octets, a logger cutting a long one, another
  printer landing inside it) or lose one, and a parser that cannot tell
  reads the damage as data. So each line ends in a trailer: N, the
  run's line count from 1 at `SETUP`, and the CRC-32 of the octets
  before the `*`. It is added in the one place every line passes,
  `dw1000_emit()` (`probe/src/emit.c`), the library's on the Pi and on a
  board alike, over the port's `dw1000_console()`; a host's held lines
  pass it when they are written out, so N is the console's order. It is
  made on the stack as the line is written and never held, so
  `DW1000_PROBE_RECORD_MAX` and a board's line buffer are unchanged; a
  console line is up to 20 octets longer. The CRC is bitwise, with no
  table, and the counter is the one static word (4 octets). A `*` is the
  separator, so no word of a command may hold one (`args.c` refuses it):
  inside the single quotes `PARAMS cmd=` uses, POSIX gives no other
  spelling of a `*`. The CRC covers the line, not N: a damaged N reads
  as a gap.

Antenna delay alone is not enough for the same reason: channel, PRF,
preamble length, PAC size, data rate, SFD mode and preamble code all
move both range and received power. The receive-power estimate in
particular takes a PRF-dependent constant and the preamble accumulation
count, and choosing the wrong constant is an error of several dB,
larger than the effects being chased. **The probe does not re-implement
it**: `dw1000_rx_get_power_estimate()` already does, citing UM §4.7.1
and §4.7.2. That is the shared-driver boundary working as intended,
and it is also why a defect in that estimate is one the probe cannot
see.

Every one of these is a run-time setting on both platforms, as transmit
power is. The shell takes the value; `probe/src/radio.c` spells the
options, so both shells take the same ones, and validates through the
driver before the chip is touched: each field by
`<dw1000/dw1000_validate.h>`, the combination by
`dw1000_radio_is_valid()`, the check `dw1000_configure()` itself
makes. `dw1000_configure()` then applies the radio, and in doing so
moves the estimate's PRF constant and RXPACC adjustment with it, so the
power fields always describe the configuration the run had. The
antenna delays are written by `dw1000_initialise()` alone, so a board
changing one brings the chip up again, and a host sets them before it
brings the chip up at all.

An antenna delay is calibrated on one channel. A run on another
channel keeps the default delay unless given one, and its absolute
distances are then off by the difference, which is tens of centimetres
between channels: give such a run its own `--antenna-delay`.

**Temperature is absolute, by construction.** DW1000 die temperature is
absolute only after the OTP calibration reading is applied, and the
driver applies it, so reporting one node's reading alongside another's
is a claim the driver already supports.

**A die value is read with the chip idle, a millisecond after the
receiver stopped.** A read with the receiver on returns VBAT hundreds
of millivolts low and the temperature degrees high, and the offset
outlasts the receiver: on one node VBAT read a median 393 mV low 6 us
after the stop and within 100 mV after 205 us, and no node was off from
1 ms (`DW1000.md`, "VBAT reads low for a while after the receiver
stops, on some chips"). So every value the probe prints or feeds a rule comes from one
helper, `_dw1000_probe_die_read()` (`capture.c`): the events pass, the
receiver taken down if it is up (RX or RX WAIT), a wait until 1 ms
after its stop, the read if the chip is still IDLE, and the receiver
started again where the role listens through the run. The driver
refuses a read with the receiver up, or while a send is pending
(`dw1000_read_temp_vbat()`), so `-` in a temperature or voltage field
means the value never travelled or the read was refused; only the
opening and closing samples retry. Each read is preceded by a
`SYS_STATE` read whose `PMSC_STATE` the record carries
(`resp_die_pmsc`, `init_die_pmsc`): 1, IDLE, wherever a value is.

Where each role reads:

| Role                    | When                                        | The receiver               |
| ----------------------- | ------------------------------------------- | -------------------------- |
| `twr resp`              | 1 ms after its REPORT, sent in the next one | down, up again for a POLL  |
| `twr init`              | once its exchange is over, inside the gap   | down until its next POLL   |
| `rx`                    | each sample, the opening and closing too    | down, then started again   |
| `dsend --io`            | after a send, the next slot clear           | down, then started again   |
| `seq send --rxon`       | before each cycle, a gap before its frame   | down, then started again   |
| `tx`, `dsend`, `temperature`, `check` | each sample                   | down for the whole run     |

**The responder's die is one exchange old.** Read inside the exchange,
it would hold up the reply or be taken with the receiver just stopped;
so it is read 1 ms after the REPORT goes and travels in the next
exchange's REPORT. The first REPORT of a run carries none. The
initiator's read takes its millisecond out of the gap, which counts
from the exchange's end, not from the read. `dsend --io` takes a sample
only when the read, its millisecond and `SOLO_IO_GUARD_US` (400 us) end
before the next slot, so a gap under 1.4 ms samples at its start and
end alone. `seq send --rxon` waits one gap after the read, so that a
cycle's first frame follows a receiver that listened as long as before
every other frame. On the Pi no stop for the die goes between a listen
and a send: a frame over 41 octets sent more than some 100 us after a
`TRXOFF` is at risk (`DW1000.md`, "A long frame sent more than about
100 µs after a TRXOFF loses its data").

`temperature --rxoff` is the one role that reads early on purpose, the
measurement behind the rule: it reads after a set of delays from the
receiver's stop (0, 50 us, 200 us, 1 ms, 20 ms) against a reference
200 ms after it, every read after the same history (20 ms on, the pass,
`TRXOFF`), so that the delay is the only difference between them. Its
read with the receiver on is the driver's to refuse, and prints `-`.
The short delays are spun on the clock rather than slept, because a
sleep on a Pi overshoots a 50 us delay by more than the delay, and
every read carries the time the host measured, so a run says how close
it came.

## Interface

Argv and stdout on a Linux host; a board's console is its
application's. A measurement is: the command that selects the role and
its values, then the output captured for the duration. On a host every
invocation starts from the defaults, and its line buffer grows.

The library leaves room for a host whose settings outlive a run, as a
long-lived console does: the parser starts from the params it is given
and reports which rows the words named, and
`dw1000_probe_settle_lines()` counts a settle run's lines, so that a
host buffering a run in fixed memory refuses one that would not fit
rather than lose its end.

**Records are buffered and dumped after the run, never emitted inline.**
The reference does this because a write that blocked between the frames
of an exchange would land in the measurement. On a board the channel is
a UART, and a record of a few hundred bytes costs milliseconds, an
amount that differs between board types, because their console speeds
differ. Emitting inline would therefore backpressure the protocol
*differently on the two board types*, manufacturing a board-type
-dependent artifact in an instrument built to compare board types. The
fixed exchange count has a second job: bounding the buffer.

**The CIR lines are the exception, and the contract says so.** A CIR
line carries the whole accumulator, 4064 octets as some 5.4 KB of
base64, one per frame a node receives in an exchange: buffered for the
run, a board would hold a few exchanges' worth and a host megabytes.
So `dw1000_emit()`'s contract (`<dw1000/probe/osal.h>`) is *never
inside an exchange*, not *only between runs*: the roles write the CIR
lines of an exchange straight to it once the exchange is over, the
initiator inside its gap, the responder before it listens for the next
POLL. Every other line but `SETUP`, `PARAMS` and `READY`, written
before the first exchange, still goes through the run's buffer. The
write lands in no measurement, but it needs time the run must give it:
the initiator's gap, counted from the end of an exchange, has to cover
both ends' writes, which is why `--gap` is the initiator's to set.

On Zephyr, `printk()` goes through the logger (`CONFIG_LOG_PRINTK`),
whose message holds a package of at most 2047 octets: a CIR line in one
`printk()` is dropped whole. So the Zephyr port's `dw1000_console()`
(`port/zephyr/osal/src/console.c`) writes a line of 256 octets or more in
pieces of 255, each copied to the stack and printed, the trailer and the
newline with the last. The copy is needed because the logger packages a string
argument up to its NUL, whatever the precision a `%.*s` gives. The cost
is a 256-octet buffer in the function's frame and no static RAM. A
shorter line is one `printk()`, as before. Another thread or an
interrupt printing between two pieces lands inside the line.

What the mode costs inside the exchange is the read itself. The
accumulator reads as zeros while the receiver is on (DW1000.md), so it
is read in `rx_ok`, where the frame has just come in: single buffered
the chip is idle already; double buffered the driver has the receiver
up again for the next frame, so the probe turns it off (keeping the
events it raised), reads, and enables it again, which is what the
driver had done. A frame arriving during the read is lost, which is
the price of keeping double buffering rather than dropping it for CIR
runs. Over a send on the air, or a receiver a send's `WAIT4RESP` put
up, the read would change what the run does next, so it is skipped and
the line says the CIR was lost. The read is about 1.7 ms of SPI on a Pi
at 20 MHz, made after the frame's `host_at` and RMARKER time are taken.
A frame sent at once after it comes that much later: the initiator's
FINAL, and the responder's RESPONSE under `immediate`. Under `lead` and
`wait` RESPONSE keeps its time, counted from those two stamps, and the
read spends part of the reply time instead; a `lead` it leaves too
short is refused as late (`reply_late`). The `SETUP` line's `cir=1` is
what keeps such runs apart from the others. Which frames are read is decided
in `rx_ok` from what it can see, the mark, the destination and the two
types the role waits for; the source and the exchange number are the
wait's to check, so a stale frame of the right type is read too, and
the storage, two CIRs an exchange, prints a frame past it as a lost
CIR rather than dropping it.

Do **not** reach for the alternatives to a run-time setting. A build
option plus a reflash costs a build and a flash per value, and
reflashing power-cycles the board, which resets the die and restarts
the thermal settling. Writing memory over SWD does not work at all:
on the probe's path, transmit power reaches the chip from one write
site inside the driver's radio tuning (`_dw1000_radio_tuning()`), run
by `dw1000_configure()`, reading the driver's own copy of the
configuration, which it holds by value. The driver's other write site,
`dw1000_tx_set_power()`, is one the probe does not call. Poking the
application's struct reaches neither the copy nor the chip.

### One grammar

The words of a run are read by the library (`src/args.c`,
`<dw1000/probe/args.h>`), not by each shell: a shell that spells an
option itself spells it differently, and a run typed on one platform
must mean the same on the other.

```text
argv ─► dw1000_probe_args_parse() ─► struct dw1000_probe_params ─► role
           │  dw1000_probe_args_cmds[]   verb [word]  → role
           │  dw1000_probe_args_table[]  one row per option or positional
           └─ the shell's hook           what no row names (--node, --rt)
```

- **The grammar is two tables.** A command row: its words, its role.
  An option row: its name, its type, the commands that take it, its
  field, its range, its default as typed, its help line. The code
  only reads them: a new option, a new role, an option moved from one
  role to another, is a row changed, and the usage text, the refusals
  and the test follow from it.
- **One meaning a row.** A name may have several rows, each for other
  commands: `--gap` is four, between two exchanges (twr init),
  between two frames' slots (tx; dsend, where it is required), after
  each frame (seq send), each with its own range and default.
- **A duration carries its unit.** `us`, `ms` or `s`, decimals allowed
  as long as the value is whole microseconds (whole seconds for a
  field held in seconds); a bare number is refused. The unit is read
  off the value, never off the option's name, and the PARAMS keys
  keep theirs (`gap_us`, `seconds`).
- **A count is positional.** Every role's count is its argument
  (`tx 3000`, `check 100000`), never an option.
- **Refused, not ignored.** An option a command does not take, a value
  outside its row's range, an option given twice, a positional too
  many or missing, and the combinations a role cannot run (each
  role's `*_params_valid()`) are refused before the chip is touched,
  in one line naming the command, the option and what it takes. What
  needs the radio up (a lead against the preamble's airtime) is the
  shell's to check after bring-up.
- **The shell's values stay the shell's.** The parser starts from the
  params it is given, the library's defaults on a host, the sticky
  settings on a board, and reports which rows the words named
  (`dw1000_probe_args::given`), so a board keeps only those. What no
  row names goes to the shell's hook before it is refused as unknown.
- **The receiver's switches are the listening roles'.** `--rxauto`
  and `--no-rxauto` change how the receiver is re-enabled, so the
  roles that listen for frames take them (twr init, twr resp, rx,
  seq receive) and the others refuse them. `--rearm-stamp` is
  the ones that report it or listen in an exchange: twr init, twr
  resp, seq receive, and spitime events, which writes the
  `REARM` line.
- **No RAM of its own.** The tables are `const`, in flash on a board;
  a parse holds a `struct dw1000_probe_args` (four words) and the
  caller's error buffer, and the usage text is written one line at a
  time.

## The seq role

How does a frame sent after a given radio history look to another
chip: its stamp, and does it decode? Two findings ask it. A DW1000's
counter runs at one rate with its receiver on and another with it off
(`DW1000.md`, "The clock runs at one rate with the receiver on and
another with it off"): the chip cannot see this in its own stamps, a
delayed frame's `TX_STAMP` being its programmed instant by
construction (UM §3.3), and only a second chip timestamping the frames
over the air can. And a long frame sent more than about 100 µs after a
`TRXOFF` loses its data (`DW1000.md`, "A long frame sent more than
about 100 µs after a TRXOFF loses its data"), which only the receiving
chip's rejections show. The role is both measurements, in the probe's
core, so that a Pi and a board run the same cycle and their logs go
through one script. Its two ends are `seq send` and `seq receive`,
`role=seq` with `end=send` and `end=receive`, as twr's.

**The method.** Frames carry their number; the sender logs each one's
`TX_STAMP`, the receiver each one's `RX_STAMP`. For two immediate
frames a and b, both heard:

```text
pair with nothing between:  rho     = (rx_b - rx_a) / (tx_b - tx_a) - 1
pair around one event s:    advance = (tx_b - tx_a) - (rx_b - rx_a) / (1 + rho)
```

`rho` is the drift of the two clocks, a few ppm, which follows the dies'
temperatures through a run; each pair takes the median `rho` of the
pairs with nothing between within 0.5 s of it on the sender's clock (the
run's when none is that close, a cycle over 1 s), not a run-wide value. The median, not the mean: a control pair whose sender
gained over its gap (its receiver stopped by a frame it heard) is off by
the whole effect, and a mean carries it into every pair of the window,
times the pair's length. The pairs with nothing between are the control
and come out at 0. The rate is the median advance over the lead the
frame carries (W's carries its idle), in ppm; a second rate is
over the time the sender's receiver was off before the frame, which the
sender measures on its host clock under `--rxon` (README, "The seq
role"). The second is the one the finding is about: X and Y carry a
2 ms lead, W its 17 ms idle and the long D 17 ms, and all four follow the same
17 ms off. Time is the 40-bit counter unwrapped by accumulation (it
wraps every 17.2 s).

**The cycle.** Every event sits between two immediate frames, 10 ms
each side; a cycle closes on an immediate frame, which with the next
cycle's first is a pair with nothing between. The events separate what
the chip does before a frame from how long its receiver was off:

| Kind | Before the frame                                   | The frame  |
|------|----------------------------------------------------|------------|
| I    | nothing                                            | at once    |
| D    | `DX_TIME` = `SYS_TIME` + 2 ms                      | delayed    |
| X    | armed at 17 ms, `TRXOFF` at 15 ms, re-armed at 2 ms | delayed    |
| D    | `DX_TIME` = `SYS_TIME` + 17 ms                     | delayed    |
| D    | `DX_TIME` = `SYS_TIME` + t (`--dsweep`)            | delayed    |
| Y    | 15 ms idle, then armed at 2 ms (`--idleoff`)       | delayed    |
| W    | 17 ms idle (`--idleoff`), or t (`--sweep`)         | at once    |
| V    | 17 ms idle, the receiver on t, then off (`--onsweep`) | at once |
| C    | armed at 17 ms, `TRXOFF` at 15 ms (`--cancel`)      | none       |
| L    | the receiver on LISTEN, then off IDLE (`--listen`)  | at once    |

X, Y, W and the long D share one receiver-off time, the long lead
(17 ms): X and Y differ in what was armed, W and D in whether the frame
waited for `DX_TIME`, X and D in whether the send was taken back. Equal
advances say the state of the receiver is what counts, not the send. X
is taken back the short lead ahead of its first instant, so the short
lead is at least 1 ms and below the long one. C is X never re-armed:
nothing goes on the air, and its pair says whether the counter advances
with the receiver off and no send at all (its off time, 15 ms, ends at
the `TRXOFF`). X and C are taken back 15 ms after the host time read
just before the arm, so no host delay after it eats the 2 ms margin; one
that went out at its instant all the same is logged `aired` and left out
of the analysis. D over a sweep of leads puts every lead in one run, so
the advance against the off time is one line whose slope is the rate
and whose intercept is the part per event: separate runs each move all
their points by an amount of their own. W over a sweep of idle
times says how fast the step comes; V, how fast it goes. L is the
history of a frame sent after a reception, which a twr frame has: the
receiver on, a `TRXOFF`, the radio idle, then the frame written and
sent at once, so that its off time, from the `TRXOFF` to the start,
holds the idle and the writing, as a twr frame's does. Every value is
an option (`--leads`, `--dsweep`, `--sweep`, `--onsweep`, `--listen`,
`--gap`); the table has the defaults. With `--rxon` the receiver is
started after each completion and stopped before the next frame is
written; without it, it is never on but in V and L. One X, with
`--rxon`:

```text
tx    I                                               X            I
    ──┼───────────────────────────────────────────────┼────────────┼─▸
      │◂─ 10 ms ──▸│◂─────── 15 ms ────────▸│◂ 2 ms ─▸│◂─ 10 ms ──▸│
rx  ░░░▓▓▓▓▓▓▓▓▓▓▓▓░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░░▓▓▓▓▓▓▓▓▓▓▓▓░░░
                   arm 17 ms                TRXOFF, arm 2 ms
```

**Why by hand.** The sender writes the frame, its frame control and
`DX_TIME` and starts it with `dw1000_tx_start()`, never through
`dw1000_tx_send()`: X needs a send taken back by `TRXOFF`, which the
driver's send cannot do, and every kind goes the same way so that X
differs from D by the cancel alone. It waits for each completion
before writing the next frame (Errata TX-2), on the capture's latch
like every role, with no SPI traffic in a lead but the pass an
interrupt asks for.

**`--force` writes through the driver.** Holding the clocks, the PLLs
or the regulators on is `dw1000_test_force()`, under
`DW1000_WITH_TEST_FORCE`, not register writes of the probe's own: the
driver holds every register layout, and it alone knows the two paths
that write `PMSC_CTRL0` behind the role's back (the accumulator read
puts a forced receive clock back, the delayed send's TX clock leaves
the other fields alone). The blocks are forced before `SETUP`, so that
a refusal still emits nothing, and given back after `END`, which
carries the registers as read back before the give-back: the log says
what was held, not only what was asked. The transmitter's own enable
is not offered: forced on outside a frame it could radiate into the
measurement.

**The receiver** is the role's own, not `rx`: `rx` counts frames and
logs none. It reads each frame from the capture ring with its
`RX_STAMP`, 40 bits, its carrier integrator, `DRX_CAR_INT`, and its
timing tracking, `RXTOFS` and `RXTTCKI`, and writes one `SEQRX` line
per frame of the role's. `rx_ok` reads the integrator for this role
alone (a switch in `capture.c`), so the other roles' read-out keeps its
cost; the tracking it reads for every role already. A frame its chip
rejects reaches no
line: the END line counts it, `rejected=` and the seven `rej_` keys,
by the first reason the chip gave, as the twr `STATS` line does
(`record.h`, `dw1000_probe_reject_t`).

**What the emulation proves.** Its clock has no receiver-state effect,
so with a medium stamping each arrival from the sender's `TX_STAMP` on
a receiver clock 5 ppm fast, the analyser must find every condition at
0 (`tests/probe/seq.c`, then `tests/probe/seq-check.rb`). That
pins the cycle, the frame numbering, the pairing, the drift and the
40-bit unwrap; it says nothing of a chip.

## The spitime role

What one driver operation costs the host: its time, and the octets it
puts on the SPI bus. Two questions, two sets, one role: `spitime calls`
asks what one driver call costs, one node and no partner; `spitime
events` asks what a frame or a completion costs the host, the event
pass and a responder's turnaround, which need a sender's frames. Each
set times `empty` first; the run's radio applies to both, and its
`PARAMS` line says which set ran (`side=`).

**What is timed.** One driver call per sample, the clock read just
before and just after it: the exact public call a stack makes, not
the SPI transfer of the register it is named for. Its own code, every
transfer it makes (a read-back, a double buffer sync) and the port's
setup of each are inside the time, and `bytes` counts them all; the
bus time of the transfers alone is the SPI profile's
(`DW1000_WITH_PROFILING_SPI`). What the chip needs between two samples is
outside the time: a send's completion waited for, a delayed send taken
back by `TRXOFF`, the receiver turned off after a start. So a sample is
the call alone, as a stack makes it, and not the state it leaves.

**A frame first.** The chip resets with the probe, and with no frame's
preamble count the power estimate and the read-out of a frame stop
early, 16 octets short of a reception's. So the role listens up to
`DW1000_PROBE_SPITIME_FRAME_WAIT_US` (2 s) for one frame, any sender's,
before its operations, and the banner says whether it came (`frame=`):
the octets of those two lines are then a reception's. Double buffered
it waits for two: the count is `RX_FINFO` of the host side buffer,
which the driver toggles to the other one after the first frame, so
with one frame every later count reads 0.

**The clock.** The host's: the port's cycle clock
(`DW1000_CYCLE_CLOCK`, `_dw1000_cycles_get()`, `_dw1000_cycles_hz()`),
the one the driver's SPI profile uses: nanoseconds on Unix and the
emulation, the CPU clock on a board; without one, `dw1000_now()`, in
microseconds. Its two reads around the call cost an offset, tens of
ns, which the first operation, `empty` (the two reads back to back,
nothing between), measures: every other sample is net of the `empty`
line's median, floored at 0, but for `eof2cb_rx`, `eof2cb_tx` and
`turnaround`, printed raw like `empty` itself. The
latencies alone take the chip's `SYS_TIME` (below). The banner says
what the host clock counts, `clock_kind=`: `elapsed`, or `cpu` for a
Cortex-M DWT, which stops while the core sleeps in a DMA transfer, so
a board's `cpu` figures are not comparable with a Pi's.

**The samples.** Held in a static buffer, `DW1000_PROBE_SPITIME_COUNT_MAX`
of them, 8 bytes each: 1000 by default, 100000 in the Pi build. A p99
of 1000 samples is the 990th, which ten samples decide: too few for a
scheduler's tail on Linux. Each sample is its path and its raw time in
one 64-bit key, sorted in place by a heapsort, which groups the paths
and orders each by time; median and P99 are nearest rank. Net is raw
less the `empty` median, floored at 0, a monotone map, so the ranks
of the raw times are the net ones'; `floored=` counts the samples the
floor took to 0.

**Paths, not one first sample.** The samples of one operation are
grouped by their octets and accesses, and each path is a line, the
most taken first (`path=0`). An operation whose calls all put the same
octets on the bus has one line. A sample that took another branch of
the driver is then neither lost nor mixed in. A refused call
(`refused=`) has no time to keep. At most eight paths; more are
refused.

**Outcomes, counted.** A sample whose call did not end as it should is
kept on its path's line and counted there: `unfinished=`, a send whose
completion never came, taken back by `TRXOFF`; `other=`, an event pass
that reported something else than its event; `aired=`, a delayed send
taken back so near its instant that it may have gone on the air. The
line's median, P99, minimum and maximum cover every sample on it,
whatever its outcome: an unfinished or aired send's call time, and an
other pass's whole time on the host clock, even on a latency's line.
A line whose counts are not all 0 is read with them in mind.

**What the banner records.** Beside the clock, the build's
optimisation (`opt=`, the Pi build's `OPT`, `-O2` by default), the
scheduling (`sched=`, `rt` or `other`) and the CPU frequency governor
(`governor=`), so that a run's figures say under which conditions
they were taken. Repeat whole runs for their spread.

**Why one call per sample.** A sequence timed whole hides which call
costs what, and the operations are what a stack composes. The two
whole sequences timed (`rxframe`, `txframe`) are the probe's own, call
for call, so that their sum can be checked against their parts.

**The octets.** `bytes` and `accesses` are the driver's own count of
what the call put on the bus, read around it
(`dw1000_spi_count_get()`). So the role needs `DW1000_WITH_SPI_COUNT`:
without it `spitime.c` compiles to nothing, and an application that
runs the role stops its build (the Unix probe does). The suite pins
the count against the table below.

**The operations**, in run order. `call=` names the public driver
call or calls the sample times, `+` between several: for an event
pass `dw1000_process_events`, but for `turnaround`, which times the
calls `rx_ok` makes inside it. `bytes` as the driver's source
explains it: each access is its SPI header (1 octet at sub-index 0, 2
below 128, 3 above) and its data. Single buffered, `rxauto` off, no profiling
option, a frame received since the reset:

| `op`             | `call=`                                      | what is timed                                    | bytes |
|------------------|----------------------------------------------|--------------------------------------------------|------:|
| `empty`          | `-`                                          | the two clock reads alone                        |     0 |
| `finfo`          | `dw1000_rx_get_frame_info`                   | `RX_FINFO`                                       |     5 |
| `rxread36`, `127` | `dw1000_rx_read_frame_data`                 | n octets                                         | 1 + n |
| `txwrite36`, `127` | `dw1000_tx_write_frame_data`               | n octets                                         | 1 + n |
| `rxstamp`        | `dw1000_rx_get_rmarker_time`                 | `RX_STAMP`                                       |     6 |
| `status`         | `dw1000_pending_interrupt`                   | `SYS_STATUS`, 4 octets                           |     5 |
| `fctrl`          | `dw1000_tx_fctrl`                            | `TX_FCTRL`                                       |     5 |
| `txstart`        | `dw1000_tx_start`                            | immediate: `SYS_CTRL`                            |     2 |
| `dxstart`        | `dw1000_txrx_set_time+dw1000_tx_start`       | delayed                                          |    33 |
| `dxstamp10`      | `dw1000_tx_extended_send`                    | 36 octets, 40-bit timestamp at 10, inside the frame |    76 |
| `rxstart`        | `dw1000_rx_start`                            | immediate                                        |     8 |
| `rxstart_nosync` | `dw1000_rx_start`                            | the same with `DW1000_RX_NO_DBLBUFF_SYNC`        |     3 |
| `drift`          | `dw1000_rx_get_clock_drift`                  | `RX_TTCKI`, `RX_TTCKO`                           |    10 |
| `power`          | `dw1000_rx_get_power_estimate`               | the preamble count and the amplitudes            |    25 |
| `tempvbat`       | `dw1000_read_temp_vbat`                      | `SYS_STATE`, then the read, its 4 us wait included |    27 |
| `rxframe`        | `dw1000_rx_read_frame_data+dw1000_rx_get_rmarker_time+dw1000_rx_get_power_estimate+dw1000_rx_get_time_tracking+dw1000_rx_get_carrier_drift+dw1000_rx_get_diagnostics` | `capture_rx_frame()`'s calls on 36 octets | 115 |
| `txframe`        | `dw1000_tx_send`                             | 36 octets, as `tx` sends                         |    44 |
| `txdone`         | `dw1000_process_events`                      | the pass reporting a send's completion           | count |
| `rxpass`         | `dw1000_process_events`                      | the pass reporting a frame, the probe's full read-out | count |
| `rxpass_min`     | `dw1000_process_events`                      | the same, the minimal read-out: the driver's figure per frame | count |
| `eof2cb_rx`      | `dw1000_process_events`                      | a received frame's end to `rx_ok`, on the chip's clock | count |
| `eof2cb_tx`      | `dw1000_process_events`                      | a sent frame's end to `tx_done`, on the chip's clock | count |
| `turnaround`     | `dw1000_rx_read_frame_data+dw1000_rx_get_rmarker_time+dw1000_tx_extended_send` | `rx_ok`'s start to its reply accepted | count |

**The event pass.** `spitime events` times
`dw1000_process_events()` itself, the driver's whole handling of an
event, as a stack's interrupt thread calls it. The latch is waited for
and the interrupts masked around the call untimed, as the probe's own
pass does. A wake with nothing pending (an edge an unmask
left) is waited past. A delayed send (`dxstart`, `dxstamp10`, the
turnaround's reply) is set 10 ms out and taken back at once; a host
stall can hold the take-back past the instant, and the frame then goes
on the air: a take-back within 1 ms of the instant or after it counts
the sample in `aired=`. Three waits in a row that end with no event give
the operation up, the rest of its samples refused (`gave_up` in the
result): with no sender, four operations at 1 s a wait would
otherwise take days. A latency sample says its ticks are the chip's;
one that took another event than its own keeps the pass's time on
the host clock, counted in `other=`. `txdone` sends at once, untimed, then times the
pass that reports the completion. The reception passes need a sender:
the receiver is kept up, re-armed by `rx_ok` single buffered as a stack
does and by the driver double buffered. `rxpass` is the probe's full
read-out, the probe's own figure. `rxpass_min` reads out as a ranging
stack does, the frame and its RMARKER time: it is the per-frame driver
figure to set beside the driver's SPI profile
(`DW1000_WITH_PROFILING_SPI`). The table pins none of the pass's octets: its
branches are too many.

**The re-arm stamp.** With `dw1000_config_t::rx_rearm_stamp`
(`--rearm-stamp`), the driver reads `SYS_TIME` one SPI access after each
receiver re-enable its event pass makes, and the probe's full read-out
takes it, against the frame's end. A `spitime events` run writes one
`REARM` line over those frames, just before `END`, when the driver
stamped at least one re-arm; single buffered, or under `RXAUTR`, it
stamps none and the line is absent. The re-arm is an event-pass cost,
so it is that set's.

**The latencies.** `eof2cb_rx` and `eof2cb_tx` are the time from the
end of a frame on the air to its callback, on the chip's clock, so the
same measure on every board: `SYS_TIME`, read as the callback begins
(one read inside the pass), less the frame's RMARKER and the air after
it, the PHY header and the data (`dw1000_tx_get_frame_airtime()` less
`dw1000_tx_get_preamble_airtime()`). The RMARKER is `RX_STAMP` with the
receive antenna delay put back, or `TX_STAMP` less the transmit one,
the configured delays (`dw1000_config_t`). They hold the interrupt, the
host's wake, the pass's first reads, and the chip's own decoding after
the last bit, which no host can shorten: their minimum is that floor.
A difference past half the 40-bit period is stamps that do not hold:
counted in `other=`. `turnaround` is what a responder adds after `rx_ok`
begins: the minimal read-out and the reply, an extended send with its
timestamp inside the frame, dated from its own `SYS_TIME` read and set
10 ms out, then taken back; on the host clock, refused when the chip
found the reply late. A reply lead must cover `eof2cb_rx`,
`turnaround` and the preamble's airtime. The latency samples are
differences, not net of the `empty` median.

Where the octets come from, where they are not one access:

- `dxstart`: `DX_TIME` (6); in the start, the TX clock forced
  (`PMSC_CTRL0` read and written, 4), the TX events cleared (5),
  `SYS_CTRL` (2), `HPDWARN` and `TXPUTE` read (4); then `SYS_TIME` and
  `DX_TIME` read back to date the send for the dropped-send check (12).
  The `SYS_TIME` read that computes `DX_TIME` is the caller's, outside
  the time.
- `dxstamp10`: the frame (37), `TX_FCTRL` (5), the dating `SYS_TIME`
  (6), `DX_TIME` (6), the timestamp (7: its write at sub-index 10 takes
  a 2-octet header, as a timestamp after a MAC header does), the start
  as above without the read-back (15).
- `rxstart`: the double buffer sync reads `SYS_STATUS` (5) on every
  start, single buffered too, then `RXENAB` (3). It adds `HRBPT` (3)
  when the pointers are apart, which a `TRXOFF` has just realigned.
- `power`: `RX_FINFO` (5), `DRX_RXPACC_NOSAT` (4), then `FP_AMPL1`,
  `FP_AMPL2`, `FP_AMPL3`, `CIR_PWR` (4 each). A preamble count of 0 (no
  frame since the reset) stops it after the first two: 9.
- `tempvbat`: three `RF_CONF` octets (3 each), `TC_SARC` cleared and
  set (3 each), `TC_SARL` read (4), `TC_SARC` cleared (3).
- `rxframe`: 37, 6, the power estimate (25), the time tracking (10),
  `DRX_CAR_INT` (5), the diagnostics (32: the preamble count's 9, then
  `FP_INDEX`, `FP_AMPL1`, `FP_AMPL2`, `FP_AMPL3`, `CIR_PWR` at 4 and
  `STD_NOISE` at 3).
- `txframe`: the frame (37), `TX_FCTRL` (5), `SYS_CTRL` (2): the
  transmitter is known free from the driver's state, so no read.

What moves them: double buffered, `DRX_RXPACC_NOSAT` and `DRX_CAR_INT`
are the driver's samples from its event pass and not read (`power` 21,
`rxframe` 102); `rxauto` idles the transceiver at each send's start
(12: `SYS_MASK` cleared and restored from the driver's copy, `TRXOFF`);
`DW1000_WITH_PROFILING` reads `SYS_TIME` once more in `dxstamp10`, and
`DW1000_WITH_PROFILING_TXSTRT` once more in every delayed start (6
each). The count follows the build and the configuration the role
runs with. A refused call (a send busy or too late) is dropped and
counted, `refused=`; a sample on another path (a power estimate with
no count) is a line of its own.

The driver has no public call that switches the receive buffers alone
(`HRBPT` is written only inside the sync), so no operation times one.

**What the emulation proves.** Built with
`DW1000_PROBE_SPITIME_TEST_HOOK` and the port's `_dw1000_spi_send()` and
`_dw1000_spi_recv()` wrapped by the linker, the suite counts every
octet each timed call puts on the bus and compares it with the line,
sample by sample, single and double buffered, before and after a frame,
for each set (`tests/probe/spitime.c`). A second hook hands the
suite each sample raw and net, which it checks against the `empty`
median. That pins `bytes` and the subtraction; the times are the
host's and the emulation's, not a chip's.

## The check role

Can this node be measured? The wiring between host and chip, checked
before any run rests on it, and one verdict: `ok` when no check
failed, which is the exit status too, so that a script measures only a
node that passed. One node, no partner, nothing on the air unless
`--air` asks for `spi_tx`'s frames, so without it the role runs on a
bench with no peer and disturbs none.

**What each check proves, and what it cannot see.**

| Check      | Proves                                                    | Cannot see                                              |
|------------|-----------------------------------------------------------|---------------------------------------------------------|
| `reset`    | RSTn reaches the chip: DEV_ID silent while held, `0xDECA0130` 8 ms after the release | a line that holds the chip in reset for good: `spi_read` sees that |
| `spi_read` | MISO, SCLK and CS carry a known 32-bit word, `<reads>` times | MOSI beyond the header: DEV_ID is read-only           |
| `spi_write`| MOSI and MISO carry every bit both ways, and at each position in the word | a fault both directions share: written and read back alike |
| `spi_long` | the same over a 41-octet transfer, one CS assertion       | a fault past 41 octets: the frame buffers are the receiver's |
| `speeds`   | the bus at the low speed, which the reset and the bring-up use, and at the high one, which the run uses | a speed between the two |
| `spi_rx`   | `spi_read`'s word, `<reads>` times, with the receiver on and its events taken between reads | a fault the receiver's activity on a frame brings (preamble, demodulation): with no traffic, it only hunts |
| `spi_tx`   | `spi_read`'s word, `<reads>` times, 32 reads after each send while it goes out; every send completed, its `TX_STAMP` past the previous one: a status word read all ones carries TXFRS, so a completion alone proves nothing on a silent bus | a read late in a burst, once the frame is over: only the reads within its airtime overlap it |
| `irq`      | the pin follows the chip's IRQ output, up and down        | the edge the host's handler takes: a pin read is a level |
| `clock`    | the chip's 38.4 MHz crystal and PLL run at their nominal rate | an error under its limit, 1000 ppm and the dating's share: 100 ms of host time |
| `tempvbat` | the SAR, its OTP references and the supply read plausibly | a sensor off by less than the bounds                   |

**Why the reads are counted by kind.** All ones is MISO undriven:
the chip absent, unpowered, held in reset, or CS not reaching it. All
zeros is MISO stuck low, or a port that zeroes the buffer of a failed
transfer (`port/unix` and `port/zephyr` do). Anything else is a bit
error: noise, a speed the wiring does not carry, a loose wire.

**Why these registers.** EUI and DX_TIME are the read-write registers
of a few octets that nothing reads while the chip is idle: frame
filtering reads EUI, a delayed send DX_TIME. USR_SFD is read-write
and 41 octets long (UM table 15), one transfer each way; the chip reads
it only with a Decawave or user SFD selected, and the transceiver is
off throughout. Each is saved first and written back
after the last pattern, failed or not.

**Why walking bits as well as 0x55 and 0xAA.** The two alternating
patterns catch a bit stuck at either level. A walking one and a walking
zero also catch two bits shorted together and a bit landing at the
wrong position, which an alternating pattern can read back intact.

**The internal accessors.** The driver has no public call that reads
or writes a register by number, switches the bus speed or reads a
line: the checks use `_dw1000_reg_read()`, `_dw1000_reg_write()`,
`_dw1000_spi_low_speed()`, `_dw1000_spi_high_speed()`, the ones the
driver itself uses, and the port's `_dw1000_ioline_get()`.

**The interrupt pin.** The chip's IRQ output is the OR of SYS_STATUS
over SYS_MASK (UM §7.2.16). CPLOCK is set once the clock PLL locks, and
the driver's event pass leaves it set (`dw1000_interrupt()`'s warning).
The check reads it set first, or skips. With CPLOCK alone unmasked the
output must rise; with nothing unmasked it must fall. SYS_MASK is written
whole, not read-modify-written, so that no other source holds the line,
and put back from the driver's copy (`dw1000_interrupt_get_mask()`),
not from a read a damaged bus could corrupt. The pin is read through
the driver port's `_dw1000_ioline_get()` on the configured IRQ line,
its physical level: the line is the port's, as its set and clear are.
A port that cannot read it returns -1, and the check skips. The rise
latches a wake-up, which the check takes.

**The clock.** Each SYS_TIME read is bracketed by two host clock reads,
and dated at their middle; the narrowest of five brackets is kept, so
a read the host was preempted in does not set the rate. 100 ms of host
sleep between the two. Each read is dated only to within its bracket,
which a board's bus makes some 30 µs wide against 6 µs on a Raspberry
Pi; over a 10 ms window that alone moves the rate by more than
1000 ppm, either way from one pass to the next. The limit is therefore
1000 ppm plus twice the wider bracket over the window (`limit_ppm`):
about 1600 ppm on a board, 1120 on a Pi. A clock that does not run,
or runs at a wrong multiple, is still far outside it. The rate is
against the host's clock, whose own error is in `ppm`.

**The re-initialisation.** `reset` resets the chip, so the role brings
it up again as the probe's start does, with the radio the driver held.
Whatever a host wrote beyond `dw1000_initialise()` and
`dw1000_configure()` is lost. With no reset line configured nothing is
reset and the check skips.

**A chip that fails the bring-up.** The probe stops before any role
when the reset check or the identification fails, which is right for a
measurement and leaves nothing to diagnose. `--force` lets `check` go
on. The bus checks need only the bus: they run, and they are what
characterises the fault (which reads fail, and how). The five that drive
the radio, the event mask or the SAR need an initialised chip, and skip
with `reason=no-init` rather than restate `reset`'s failure. A reset
that leaves the chip down puts back the radio `dw1000_init()` cleared,
so that the next run's reset can configure a chip that comes up.

**What the emulation proves.** `tests/probe/check.c` runs the role
against `port/emulation`, whose SPI fault hook damages the host's reads
(all ones, all zeros, a stuck bit, on one register or all, always or
only while the model receives or transmits). It pins the pass path,
one fail path per bus check, `spi_rx` failing alone on reads damaged
only while receiving and `spi_tx` alone on reads damaged only while
transmitting (the test's medium holds each send on the air for 2 ms,
so every read of a burst falls in it there), the irq outcomes through
the port's own `_dw1000_ioline_get()` (a model hook holds the line
stuck), the mask written back from the driver's copy when SYS_MASK
reads all ones, and, through the port's speed
switch wrapped by the linker, the speed each DEV_ID read is made at.
It cannot pin a bus speed's effect: the emulation's switch does
nothing.

**The low bits of DX_TIME read back.** The manual says the chip
ignores DX_TIME's 9 low bits (UM §7.2.12), not whether they read back
as written. They do: `spi_write` passes on DWM1000 modules, every
pattern on DX_TIME included.

**The bus beside the radio.** The checks before `spi_rx` run with the
transceiver off, the chip at its idle current. A fault that needs the
radio running (a supply that sags under the receiver's or the
transmitter's current, a bus that fails only beside the chip's own
activity) passes them all: a node with corrupt reads during ranging
passes them on 130 000 reads at both speeds. `spi_rx` and
`spi_tx` read the same word with the radio running:

| Check    | The radio during the reads                       | On the air            |
|----------|--------------------------------------------------|-----------------------|
| `spi_rx` | the receiver on throughout, hunting preamble      | nothing               |
| `spi_tx` | a 12-octet frame going out, back to back, completed between bursts | a frame every 32 reads (`--air` only) |

`spi_rx` sends nothing, so it is in every run. Whatever the receiver
reports while it reads (a timeout, a rejection, another node's frame)
goes through the probe's own event pass and callbacks, as in the rx
role, and the receiver is put back up: `rearms=` counts those,
`frames=` the frames among them. The receive timeout is left as the
run found it. `spi_tx` puts frames on the air, which another run on
the channel hears, so it waits for `--air`, and skips without it. 32
reads a frame make 10000 reads some 313 frames.

What still escapes them:

- **Ranging timing.** The reads are back to back, not at the moments
  a ranging exchange reads: a frame's read-out after `RXFCG`, a
  delayed send armed a few hundred microseconds ahead, the receiver
  turned round from a send to its answer.
- **A partner's traffic.** With no other node on the air the receiver
  only hunts preamble; it never acquires, demodulates or runs the LDE,
  whose current and activity a ranging run has on every frame. A
  frame `spi_rx` happens to hear is one, by chance.
- **The rest of a burst.** On a chip, only the reads of a burst made
  within the frame's airtime overlap it; how many depends on the
  airtime and the bus speed, and the rest fall after it, the
  transmitter idle again.

**A stuck read cannot be undone.** With a read bit stuck, the value
saved is wrong, the restore writes it back, and its read-back matches
(`restored=1`): the register now holds the damaged value. `bad=` and
`first=` still fail the check.

## The rxclear role

What the chip does to a frame that completed after its receiver enable,
both buffers held, when the host writes the clears and toggles a
double-buffered event pass writes. A measurement, not a verdict: each
part counts its trials by outcome, and the bench's findings are in
`DW1000.md` ("With both buffers held, a status clear of the swinging
bits wipes the newer frame's", "A released buffer keeps its swinging
status bits past the toggle"). It answers one question, so it is its
own role: a node that passes `check` needs no sender, and this one
needs one.

**Driven on the registers.** Every part writes `SYS_CTRL`,
`SYS_STATUS` and `SYS_MASK` through the driver's internal accessors,
the driver's own state untouched: what is measured is the chip's
answer to a sequence, not the driver's. The `off` part issues `TRXOFF`
and clears the events by hand; it omits the driver's release of both
held buffers, which `dw1000_txrx_off()` makes. `SYS_MASK` is put back from the driver's copy after each
release trial, and the run ends as `dw1000_txrx_off()` leaves the chip.

**When it measures nothing.** Single buffered there is no second
buffer to hold; with `RXAUTR` set the chip re-enables on its own and no
trial can hold both. With no frame in the first trial's 50 ms the run
has no sender. Each writes one line with its `reason=` and exits 2, so
that a script does not read an empty run as a measurement.

**What the emulation proves.** `tests/probe/check.c` runs the role
against `port/emulation` with a medium that delivers a frame for every
receiver enable: every part lands its trials, and the parts the model
implements read as the bench measured (the full clear loses C, the
narrow one keeps it, the released buffer holds `IRQS` and the pin up
unless cleared with the receiver off first, the off leaves both buffers
held). The times of `part=decode` are the bench's: the model hands a
frame over with no air time.

## Facts worth not rediscovering

**Transmit power encoding.** `DW1000_TX_POWER_AUTO` is 0,
`DW1000_TX_POWER_05DB(v)` is `v | 0x80`, and `DW1000_TX_POWER(v)` is
that of `2*v`. The range is 61 half-dB steps, 30.5 dB, per UM
§7.2.31.1: 7 coarse steps of 2.5 dB and 32 fine of 0.5 dB. Coarse steps
of 3 dB, and with them a 33.5 dB range, are wrong for this chip. This is a driver-level claim
the probe cannot independently check.

**Antenna delay: read it, do not transcribe it.** The delay is
calibrated per platform, differs between a board and a host adapter,
and moves with temperature by a per-module amount. A figure copied into
a document goes stale silently, and a tenth of a metre of calibration
distance is centimetres of range, the size of the effects being
chased. So the probe logs its own at boot and the two ends are compared
by inspection, never by a constant written down here.

**The reset is checked, not just pulsed.** A chip the reset line does
not reach starts each run in whatever state the last run left it, and
no measurement may rest on that. `dw1000_hardreset()` pulses the line
and cannot tell, so the Unix probe uses `dw1000_hardreset_check()`,
which proves the line reaches the chip (silent while held, identified
after release) and stops the run otherwise.

**Settling needs the receiver enabled, not traffic, and not a timer.**
A node with its receiver on and nothing arriving heats at several
degrees a minute; with the radio off it cools. So a node settles itself,
alone, and the settle phase of a pair is two independent settle phases
that can run before the peer is even flashed. A soak with the radio off
settles nothing, and a timer alone is not a settle: the criterion has to
watch the temperature stop moving *between* windows, not within one,
because a chip climbing steadily has a small spread inside any short
window. Concretely, and adjustable once measured: **four consecutive
30 s windows whose means differ by less than 0.2 °C, giving up at
15 minutes.**

"Differ by less than" is read as the **spread** of the four means, the
largest minus the smallest, not as each step between neighbours. A die
climbing 0.15 °C a window passes a step test indefinitely while moving
0.45 °C across the four, and a steady climb is exactly what the rule is
there to refuse. The rule is `probe/src/settle.c`, free of the driver
and tested on readings alone; it runs inside the rx role
(`rx --settle`), because the receiver being on is what settles a die,
and inside the temperature role (`temperature --settle`), the radio
stopped, for the idle baseline a run starts from, and before a ranging
run (`twr init --settle`), on both dies at once; its windows are
counted in readings, thirty at 1 Hz, so that it is
a pure function of what it was fed. A read the driver refuses feeds it
nothing, so the role also gives up by the clock: once the give-up time
has passed with the rule still open, it ends on a `state=gave-up` line
naming the last window closed. Its output is a `SETTLE` line per
window rather than a `TEMP` line per reading, which bounds a settle
run's lines by its give-up time: thirty-two at the defaults, which a
board's buffer holds.

A die climbing 15 hundredths of a degree a window, against the default
threshold of 20: each step passes, the spread of the four means does not.

```text
readings    ··············  ··············  ··············  ··············
            └──── 30 ────┘  └──── 30 ────┘  └──── 30 ────┘  └──── 30 ────┘
               window 1        window 2        window 3        window 4
mean, cdeg       3000            3015            3030            3045
step                      15              15              15
                  │◂───────────────── spread 45 ──────────────────▸│
```

**The threshold is below what one reading can resolve, and that is not
a mistake.** Consecutive samples of a chip sitting still read one of
two adjacent codes and nothing between; that step is about 1.1 °C, one
LSB of the DW1000's 8-bit SAR. Two consequences:

- **Compare window means, never raw readings.** A raw-reading
  comparison against 0.2 °C can only pass by coincidence, and an
  implementer who writes it that way will see a settle phase that never
  converges and conclude the chip never settles.
- The mean works because the readings **dither** between adjacent
  codes. Thirty samples at 1 Hz put the standard error of the mean well
  under the threshold. Sample fewer, or at a rate where the readings
  stop dithering, and the resolution goes away with it.

It also recalibrates the temperature figures above: a change of about
1 °C is one LSB, at the edge of what a single reading can see. Read
small deltas accordingly.

### What emulation gives you, and what it does not

Running the probe against `OSAL=emulation`, which is how the chip-free
tests work, comes with standing facts, all deliberate. The port's own
contract is in
[`../port/emulation/README.md`](../port/emulation/README.md).

**Received power reads as absent by default.** There is no signal
model: a frame plan filled with zeros, the default, leaves `RXPACC` and
`RX_FQUAL` zero, so `dw1000_rx_get_power_estimate()` has nothing to
work from and the record prints `-` for the power fields. A test can
supply the eight receive diagnostics in its frame plan (`struct
dw1000_emulation_rx_plan`'s `diag`); they are register values given,
not a signal modelled. A fabricated power estimate would pass for a
real one; an absent one cannot.

**The line callback runs on the model's IRQ thread, and may call the
driver.** The model counts each rising edge of its interrupt line, and
its own IRQ thread calls the line callback once per edge, in order,
never concurrently with itself and holding no lock, where a real port's
IRQ thread stands. A driver call from it that waits on the medium is
answered by the medium's reader, which is free, so
`dw1000_process_events()` may run there, double buffered included. An
edge is delivered after the call that raised it has returned, and
`dw1000_emulation_irq_drain()` waits for the edges still owed. What the
callback may not do is run the driver while another thread does: the
driver takes no lock, so a node that calls it from the callback and from
a thread of its own serialises the two itself
([`../port/emulation/README.md`](../port/emulation/README.md), Threads).

The probe does not use the permission, and the rule it is written
against is not the emulation's. Its roles take the events on their own
thread, and the wake the callback calls only sets the latch
(`<dw1000/probe/osal.h>`): on a board the wake context is an interrupt
handler, where a blocking SPI transaction is not allowed, and that holds
for every such OSAL. So the contract states the rule without resting it
on any port's internals, and a probe that runs on both stays correct on
the host that allows more.

**The chip's status register has a hazard of its own on a board.** Anything that
read-modify-writes the status register from both an interrupt handler
and the main loop can lose an edge: the derived interrupt state ends up
describing neither read, and a rising edge disappears. The symptom is a
transmission whose completion the host is simply never told about,
although the register says it happened. The probe's protection is the
same probe OSAL rule, the status register having one reader, but it is
protection by discipline, and on hardware a lost edge costs a
measurement.

**Emulation can tell you the exchange is logically correct; it cannot
tell you it is fast enough.** A sub-millisecond responder against a
software re-arm that cannot beat it is a race between real latencies,
and the model has neither: it has no notion of how long a host takes to
get from `tx_done` to re-arming the receiver. Correctness under
emulation is worth having; "fast enough" remains a hardware
measurement, per platform, and a cross-platform pair is what finds it.

**A model owns threads and must be stopped, not dropped.** The shutdown
order does not commute: stop the model, close the connection, then
destroy the model, and none of the three from the line callback. A test
that creates one model and exits is fine (threads die with the
process), but anything that creates and discards models in a loop,
sweeping a
parameter say, leaks its threads apiece. The leak surfaces as a
failure to create the nth model, far from the call that leaked the
first.

## Out of scope

Anything that makes the probe resemble the production firmware: the
ranging protocol, multi-node rounds, initiator election, the UAV layer,
the host-link library, the accelerometer, the GUI, sniffing.

Anything bench-specific inside `probe/`. If a change there would need to
know a node's address, a hub port, or the shape of a bench configuration
file, it belongs in a shell. See the split line above.
