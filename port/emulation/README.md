# port/emulation

A DW1000 OSAL port with no chip. The SPI and IO-line calls drive an
in-memory register model (`struct dw1000_emulation`). Frames travel
through a medium server, another process, over a Unix datagram socket.
The server relays frames between nodes and computes reception
timestamps, which a register model cannot.

```text
┌───────────── node process ─────────────┐
│ driver ──SPI, IO lines──► model        │      ┌───────────────┐
│                             │  ▲       │ UWB  │ medium server │
│                       rsvc client ─────┼─────►│ (relays,      │
│                                        │◄─────┼  timestamps)  │
└────────────────────────────────────────┘      └───────────────┘
```

`port/null` exchanges no frame at all; `port/emulation` runs the whole
driver against the model for as long as a server answers.

This page is the contract with the server (the wire) and the model's
behaviour (what the chip does here, and what it does not). No server
lives in this tree: the reference one is written in Ruby, and the wire
below is all the two share.


## The wire

### Socket and header

One connected `AF_UNIX SOCK_DGRAM` socket per node. The node binds
`<socket_path>.<pid>.<n>` and connects it to the server's
`socket_path`. One message is one datagram, a packed header then the
payload.

| Header        | `type` | `id`  | `status` | `flags` | Size |
|---------------|--------|-------|----------|---------|------|
| node → server | `u16`  | `u64` | —        | `u8`    | 11 B |
| server → node | `u16`  | `u64` | `i8`     | `u8`    | 12 B |

- Native byte order, node and server sharing a host, except the RX
  timestamp and the TX_DONE stamp, which are little-endian 64-bit.
- `id`: a per-connection counter set by the node, echoed in the reply;
  `0` on a message the server sends unprompted.
- `status`: `0` on success.
- Payload: at most `RSVC_DATA_MAXLEN` (1200) bytes, enough for an `RX`
  with a 1023-byte frame.

| Flag                            | Value  | Meaning                                       |
|---------------------------------|--------|-----------------------------------------------|
| `RSVC_HDR_FLG_INCLUDE_NICKNAME` | `0x01` | NUL-terminated nickname (≤ 62 B) after header |
| `RSVC_HDR_FLG_INTERRUPT`        | `0x02` | unprompted message, to the registered handler |

### Service types

| Type             | Value    | Sent by the node                            | Reply payload |
|------------------|----------|---------------------------------------------|---------------|
| `RSVC_OPEN`      | `0x0001` | once, with the nickname flag                | none          |
| `RSVC_CLOSE`     | `0x0002` | once; the server finds it by path           | none          |
| `RSVC_SEED_GET`  | `0x0003` | to seed its random generator                | `u32` seed    |
| `RSVC_UWB_OPEN`  | `0x0301` | never (the server takes a `drvid`)          | none          |
| `RSVC_UWB_CLOSE` | `0x0302` | never (the server takes a `drvid`)          | none          |
| `RSVC_UWB_IO`    | `0x0303` | `TX`, `RX_CONFIG`; receives `RX`, `TX_DONE` | none          |

The UWB channel opens when `dw1000_emulation_create()` registers its
`RSVC_UWB_IO` handler. One handler per type; a second registration
fails.

### UWB_IO packets

The `RSVC_UWB_IO` payload is `struct dw1000_driver_iopkt`
(`dw1000/emulation.h`): `drvid`, a one-byte packet type, then one of
four bodies. Packed, native order.

| Packet      | Type   | Way           | Body after `drvid`, `type`                          |
|-------------|--------|---------------|-----------------------------------------------------|
| `TX`        | `0x03` | node → server | `flags u8`, `antenna_delay u16`, `seq u32`, `frame` |
| `RX`        | `0x04` | server → node | `flags u8`, `timestamp u64`, `frame`                |
| `TX_DONE`   | `0x05` | server → node | `timestamp u64`, `seq u32`                          |
| `RX_CONFIG` | `0x06` | node → server | `flags u8` (always 0)                               |

- `drvid` (`uintptr_t`): identifies the device, so that several devices
  can share one connection. The node sends its model's address; the
  server echoes it in `TX_DONE`. `RX` carries `0`: the node takes it for
  its one device.
- `flags` bit `0x02` (`DW1000_RSVC_FLG_RANGING`): in `TX`, the frame's
  `TX_FCTRL.TR`; in `RX`, the sender's.
- `antenna_delay`: the node's `TX_ANTD`, in device ticks.
- `seq`: numbers the device's sends; `TX_DONE` echoes the `TX` it
  completes. The node applies a `TX_DONE` only if its `seq` is the send
  in progress, so the late completion of a send a TRXOFF abandoned does
  not end the next one.
- `frame`: the 802.15.4 frame, FCS included, sent at its real length
  (`DW1000_FRAME_MAXSIZE` is 127, or 1023 with
  `DW1000_WITH_PROPRIETARY_LONG_FRAME=1`).
- `TX` and `RX_CONFIG` are request/reply: the reply is status 0, no
  data. Completion of a `TX` comes as a `TX_DONE` interrupt, which may
  arrive before the reply.

One send from A, heard by B, in the reference server's order:

```text
┌───┐                ┌─────────┐          ┌───┐
│ A │                │ server  │          │ B │
└─┬─┘                └────┬────┘          └─┬─┘
  │                       │                 │
  │    OPEN + nickname    │                 │
  │──────────────────────►│                 │
  │                       │                 │
  │       status 0        │                 │
  │◄──────────────────────│                 │
  │                       │                 │
  │                       │    RX_CONFIG    │
  │                       │◄────────────────│
  │                       │                 │
  │                       │    status 0     │
  │                       │────────────────►│
  │                       │                 │
  │ TX seq=n, antd, frame │                 │
  │──────────────────────►│                 │
  │                       │                 │
  │                       │ RX ts(B), frame │
  │                       │────────────────►│
  │                       │                 │
  │   TX_DONE ts, seq=n   │                 │
  │◄──────────────────────│                 │
  │                       │                 │
  │       status 0        │                 │
  │◄──────────────────────│                 │
  │                       │                 │
```

### What the node drops

The model is untouched by each. The node drops, with a warning:

- a datagram longer than the receive buffer (`MSG_TRUNC`);
- an interrupt longer than any packet;
- an interrupt too short for the fields its type reads;
- an `RX` whose frame is under 2 bytes, or longer than the packet or
  `RX_BUFFER`;
- an interrupt of an unknown type.

The rsvc layer below it drops, before the node sees them: a datagram
too short for a header; one longer than its buffer (with a warning); an
interrupt with no handler; a reply no call waits for.

### Timestamps

All in device ticks: `DW1000_TIME_CLOCK_HZ = 499200000 × 128` Hz,
~15.65 ps per tick. 40 bits meaningful, carried in a `u64`.

- `TX_DONE`: the server sends its send instant, rounded up to 512
  ticks, plus `antenna_delay`. The node writes it to `TX_STAMP`, and
  it less `TX_ANTD` to `TX_RAWST` (asserted on the 512-tick grid).
- `RX`: the server sends the arrival in the receiver's clock
  (propagation, drift), with no antenna delay. The node writes it to
  `RX_STAMP`, and it plus `LDE_RXANTD`, rounded up to 512 ticks, to
  `RX_RAWST`.

`DW1000_CLOCK_ROUNDUP(x)` is `(x + 511) & ~0x1FF`. `RX_RAWST` lands on
the grid but is not how the chip derives a first-path stamp; what it
should be is not established.


## The model

### Threads

| Thread      | Reaches the model through             | Holds the lock                                         |
|-------------|---------------------------------------|--------------------------------------------------------|
| host        | SPI and IO-line calls                 | inside the hold                                        |
| rsvc reader | `RX` and `TX_DONE` from the server    | inside the hold                                        |
| deadline    | programmed times: `DX_TIME`, timeouts | waits on `timer_cond` with it                          |
| IRQ         | calls the line callback               | waits on `irq_cond` with it; released for the callback |

```text
host ──────── SPI, IO line ─────┐
rsvc reader ─ RX, TX_DONE ──────┼──► model (lock) ───► queued outputs
deadline ──── DX_TIME, timeouts ┘                        │
                                                         ▼ send, no lock
                                       1. frame, RX_CONFIG ──► medium
                                       2. edges ─────────────► count
                                                                 │
                                                                 ▼
IRQ thread ◄─────────────────────────────────────────────── one per edge
    │
    └──► line_cb ──► driver ──► SPI ──► model ──► send ───► rsvc_i() ──► server
                                                                ▲             │
                                                                └── reader ◄──┘
```

- **One lock.** `e->lock` (`rt_live.c`) is the hold: every call into
  the model takes it, the deadline and IRQ threads wait on their
  conditions with it, and it is never held across a medium call or the
  line callback.
- **One hold per call.** A call into the model (an SPI write, a frame, a
  `TX_DONE`, a deadline thread's advance) changes the model under the
  lock and queues what goes out: the frame, the `RX_CONFIG`, the rising
  edges of `SYS_STATUS.IRQS`. An SPI write is one hold: the register, the
  command it carries, the start, and `IRQS`.
- **Then the send**, with no lock held. The call takes the frame and the
  `RX_CONFIG` its own hold queued, in that hold, and sends exactly those
  to the medium, then hands the edges to the IRQ thread in a hold of
  its own, whose leave wakes it. The edges are
  one count, whoever raised them. A medium that fails puts the model
  idle; it never aborts the node.
- **The medium sees each thread's sends in that thread's order only**: a
  delayed frame sent by the deadline thread can reach it after a later
  `RX_CONFIG` from the host.
- **A thread never sends what another queued.** The rsvc reader's inputs
  queue no frame and no `RX_CONFIG`, so the reader never calls
  `rsvc_i()`, whose reply only the reader reads.
- `dw1000_emulation_gap_hook(e, fn, arg)` (test hooks) is called by
  every input that runs a transition, on its thread, between its hold
  and its send, with whether that send carries a frame; set until
  cleared.
- `dw1000_emulation_read_hook(e, fn, arg)` (test hooks) is called by
  every host SPI read, after its hold and before the read returns, with
  the register file read; set until cleared. A test lands an input
  between a status read and the write that acts on it. Tests:
  `step_owed_reset_spares_response_at_pass_read`,
  `step_owed_reset_spares_response_at_polled_read`
  (`tests/emulation/timing.c`).
- The IRQ thread calls the line callback once per edge, in order, never
  twice at once, with no lock held.
- **The callback may call the driver**, `dw1000_process_events()`
  included: a call that reaches `rsvc_i()` is answered by the reader,
  which is free. The driver has no lock of its own, so a node calling it
  from the callback and from another thread serialises the two.
- An edge is delivered after the call that raised it has returned.
  `dw1000_emulation_irq_drain(e, timeout_ms)` waits for every edge raised
  so far; not from the callback.
- `dw1000_emulation_irq_hold(e, hold)` (test hooks) holds edges back:
  counted, not delivered, until the hold is cleared; drain then reports
  them undelivered.
- **One deadline thread serves every programmed time.** Each pass reads
  the clock once and, in one hold, fires every slot due at that instant,
  earliest first, a tie to the lower slot (`emu_core_advance()`); then
  it sends. A TRXOFF therefore cancels an action before it runs, never
  while it is on its way.
- **The deadline thread is woken when the earliest deadline changes.** A
  call reads it on taking the lock and again before releasing it, and
  signals the thread only if it was armed, disarmed or moved; SPI
  traffic that arms nothing wakes nobody.
- `DW1000_EMULATION_TEST_WAKE_ALWAYS` (test build) wakes it on every
  release instead, to keep the lock contended: `tests/tests-probe.sh`
  runs `exchange` in it as `exchange_wake_always`.
- The deadline thread blocks in `rsvc_i()` while it sends a frame or an
  `RX_CONFIG`, so a server slow to reply delays every timeout by as much: reply
  first, work after.
- `dw1000_emulation_timer_hold(e, hold)` (test hooks) stops the deadline
  thread once it has found a slot due, before the advance, with the
  lock released and the slot still armed: a TRXOFF in that gap disarms
  it, and the advance after the release fires nothing.
- **Every request must be answered**, an unknown type with a non-zero
  status. The wait is bounded (5 s, `rsvc_set_reply_timeout()`); on a
  timeout the call returns `RSVC_ERR_TIMEOUT`, the model goes idle and
  warns once until the server answers again.

**The virtual runtime** (`sim/src/rt_virtual.c`, test-only) has no
thread and no lock. A sim and its nodes belong to the thread that
created the sim; a call from another thread is fatal. Enter and leave
check that thread. Leave keeps two queue entries per node: its
earliest deadline, and its line callback when the input handed edges
over. Both run inside `dw1000_emulation_sim_run_until()`, the line
callback once per edge, outside the hold, on that same thread; it may
call the driver and the air inputs, never `run_until`. The test hooks
above (`irq_hold`, `irq_drain`, `timer_*`) are the live
runtime's and fatal on a sim node; so is `dw1000_emulation_destroy()`
(`dw1000_emulation_sim_destroy()` frees the nodes).
`dw1000_emulation_sim_jump(sim, t)` (test hooks) moves the clock to `t`
running nothing, a line callback owed moving with it: chip time passing
inside one driver call, in an SPI gap, the caller then running the
deadline due (`emu_node_advance()`). Fatal inside a run or a hold, before
now, or over any other event due before `t`. Test: `tests/emulation/explore.c`.

### Shutdown

1. `dw1000_emulation_stop(e)`: after it the deadline and IRQ threads
   are joined, no call goes to the connection, no callback runs;
   undelivered edges are dropped.
2. `rsvc_close(rsvc)`: after it the reader is joined and the
   descriptor closed; a second call does nothing.
3. `dw1000_emulation_destroy(e)`: the model is freed.
4. `rsvc_free(rsvc)`: the context is freed (closed first if step 2
   did not run). Last, once every model on the connection is
   destroyed: a destroy reads the context.

`_rsvc_cleanup(rsvc)` is not a shutdown step: it only unlinks the
client socket path, for a process that exits from `atexit()` or a
signal handler with its threads still running.

`dw1000_emulation_destroy()` first unregisters its handler
(`rsvc_unregister()` returns once no call of that type is running), then
does step 1 if needed. Steps 2 and 3 may therefore come in either
order; frames arriving after the unregistration are dropped. Not safe:
`destroy` and `rsvc_close` from two threads at once, or any of the four
from the line callback. A handler may unregister its own type.

### The clock

The device clock is `CLOCK_REALTIME` in device ticks, masked to 40 bits.
The server keeps the same clock (Ruby:
`(Time.now.to_r * DW1000_HZ).to_i & DW1000_MASK`), so the two can be
compared. `dw1000_emulation_clock()` returns it, for a medium in the
same process.

```c
uint64_t ticks = ((uint64_t)ts.tv_sec * DW1000_TIME_CLOCK_HZ)
               + ((uint64_t)ts.tv_nsec * 638976ull) / 10000ull;
return ticks & ((1ull << 40) - 1);
```

- `SYS_TIME` reads it on each host read, its low 9 bits clear (UM
  7.2.8: the register counts in units of 512).
- A per-node clock drift exists only in the server: a node with a drift
  has a `SYS_TIME` running at a different rate from its stamps, and
  nothing on the wire tells it.

**The live clock.** The live runtime reads `e_real_now()` (`clock.c`):
device ticks, 64 bits, unmasked. Its deadline thread waits with
`pthread_cond_timedwait()` on `CLOCK_REALTIME` (`e_real_wait_until()`,
`rt_live.c`), so a step of the host clock moves both. The test-hook
holds and `dw1000_now()` stay on real time.

**The virtual clock** (sim nodes): one timeline for every node of a
sim, in device ticks, 64 bits, unmasked; `SYS_TIME` is it masked to 40
bits, its low 9 clear. It starts at `dw1000_emulation_sim_create(start)` and moves only
in `dw1000_emulation_sim_run_until(t)`:

1. Pop the earliest event while its instant is `<= t`, set now to it,
   run it; what it queues at `<= t` runs in the same call.
2. Leave now at `t`.
3. Fatal: a node with an edge not delivered, a node with a deadline
   `<= t`, more than 1 000 000 events in one call.

| Rank | Event                                       | Order within an instant |
|------|---------------------------------------------|-------------------------|
| 0    | `dw1000_emulation_sim_at()` call            | as made                 |
| 1    | a node's deadline (`emu_node_advance()`)    | node creation           |
| 2    | a node's line callback, once per edge       | as queued               |

A driver call between two `run_until` takes no virtual time: every
access in it reads the same now. `dw1000_now()` and the `_dw1000_delay_*`
waits stay on host time; `e_real_now()` is not read.

**Where `now` is read.** By the entry point, inside its hold, from the
runtime (`rt->now()`).
It is passed down as `emu_time_t now` (`core.h`); no transition reads
the clock itself.

| Entry point                          | Reads `now`                   | `now` sets                                               |
|--------------------------------------|-------------------------------|----------------------------------------------------------|
| SPI write (`emu_node_spi_write`)     | on taking the lock            | a delayed start's lap, receive timeouts                  |
| SPI read (`emu_node_spi_read`)       | on taking the lock            | `SYS_TIME` (`now`, 40 bits, low 9 zero), HPDWARN, TXPUTE |
| `emu_node_rx`, `emu_node_tx_done`    | on taking the lock            | receive timeouts, the LDE and phase deadlines, IRQS      |
| deadline thread                      | once per pass                 | which slots are due, and the advance that fires them     |

One place reads it again, because a wait comes between the first read
and the use: the deadline thread, for the advance, after a hold of
`dw1000_emulation_timer_hold()` (test hooks only).

**What the sim's clock does not drive.** It is the model's clock only:

| Call                                  | Reads                                     | Defined in       |
|---------------------------------------|-------------------------------------------|------------------|
| `dw1000_emulation_clock()`            | `e_real_now()` masked to 40 bits          | `clock.c`        |
| a live node's deadlines               | `e_real_now()`                            | `rt_live.c`      |
| a sim node's deadlines                | the sim's timeline                        | `rt_virtual.c`   |
| `dw1000_now()`                        | host `CLOCK_MONOTONIC`                    | `osal.c`         |
| `dw1000_wait()`                       | a condition variable on `CLOCK_MONOTONIC` | probe OSAL       |
| `dw1000_sleep()`                      | `nanosleep()`                             | probe OSAL       |

- The probe OSAL is `probe/port/posix/osal/src/osal.c`. A probe role
  keeps its deadlines in host time, so it cannot run on a sim: it
  would wait out each one. `tests/probe/exchange.c` runs on real time,
  and its timing steps can fail under load.
- Making them deterministic takes `dw1000_now()`, `dw1000_wait()` and
  `dw1000_sleep()` wrapped onto the sim (`dw1000_emulation_sim_now()`,
  `dw1000_emulation_sim_run_until()`). The probe's ports have no such
  wrap.

### Delayed send and receive

`DX_TIME` works for `TXDLYS` and `RXDLYE`.

- `HPDWARN` and `TXPUTE` are derived, not latched (UM §7.2.17), on the
  transmitter start (the programmed time less preamble and SFD), as UM
  §3.3 says. `HPDWARN` reads set while the start is more than half a
  period away; `TXPUTE` inside the power-up window. Writing 1 does
  nothing. Neither cancels: stopping is the host's `TRXOFF`.
- A time already past is waited for, almost a whole period, as on the
  chip.

A delayed send runs in two phases (DW1000.md, a delayed send over a
standing `TXFRS`):

```text
          tx_start                               RMARKER (= DX_TIME)
             │◄──── preamble + SFD (4233 µs here) ────►│
TX_WAIT ─────┼──────────── TX ─────────────────────────┼──── TX_DONE ───►
             │ TXPRS, TXPHS, TXFRS clear, TXFRB set    │ TX to the server
             │ nothing sent                            │
           TRXOFF or reset in between: nothing is sent
```

- Its own stamps are exact: `TX_RAWST` = `DX_TIME` with the low 9 bits
  clear, `TX_STAMP` = that + `TX_ANTD`; the server's stamp is discarded.
  Delayed or not, `TX_ANTD` is the value the send was built with: a
  rewrite while it is on the air changes neither stamp.
- **The other nodes' view is not exact.** The server times their
  arrival from the instant the `TX` reached it, which carries the
  deadline thread's wake-up, tens of µs (metres). Fixing it needs the
  RMARKER on the wire: a contract change, not made.

### Reception

**Receive plans.** What a frame reports beyond payload and stamp comes
from a `struct dw1000_emulation_rx_plan`; the zero plan is the chip's
default.

- `phy_fail`: the frame fails its PHY header: `RXPRD RXSFDD RXPHD RXPHE`, no
  `RXDFR`/`RXFCG`/`RXFCE`, nothing written, `ICRBP` unmoved; `RXAUTR`
  decides re-enable.
- `carrier_integrator`: `DRX_CAR_INT`, written at demodulation.
- `diag`: `RXPACC` (with `RX_FINFO`), `DRX_RXPACC_NOSAT`, `FP_INDEX`,
  `FP_AMPL1`, `RX_FQUAL` and `RX_TTCKO`'s `RXTOFS` (with `RX_TIME`).
- `lde_delay`: length of the LDE phase, 0 for none.
- `airtime`: the frame is received over its airtime (below, "A frame
  in progress"); false: at once.
- `accumulator`: the 4064 octets left in `ACC_MEM`, `NULL` for zeros
  (test hooks; other lengths fatal).

```text
  rx_next(a)  rx_next(b)              rx_default(d)
       │           │                        │
       ▼           ▼                        ▼
queue [ a ]─────[ b ]               default [ d ]
       │           │                        │
    frame 1     frame 2             frame 3, frame 4, ...
```

- `dw1000_emulation_rx_next(e, plan)` queues a plan for one frame
  (8 at most, a ninth is fatal); `dw1000_emulation_rx_default(e, plan)`
  sets the plan of every other frame (`NULL`: zero). Both copy.
- A frame arriving with the receiver on takes the queue's head, else the
  default, once, under the lock; its LDE phase uses the same plan. A
  frame arriving with the receiver off takes none.
- An RSTn reset empties the queue and zeroes the default; a soft reset
  leaves both.

**A bad FCS.** The model checks the frame's FCS. A failing frame is
written whole, `RXFLEN` its full length, stamp and diagnostics as any
frame, `RXFCE` in place of `RXFCG`: what `cb.rx_bad_frame` reads. A test
makes one by inverting an FCS byte.

**The accumulator.** `ACC_MEM` holds the last frame's plan content.
It reads zeros while the receiver is on, the content once it is off; a
receiver turned on and off with nothing received leaves it (DW1000.md).
A delayed receive still waiting is not on. A read starts with a dummy
octet (0): the whole memory is 4065 octets; past the end is fatal.

**Timeouts.** `RXRFTO` and `RXPTO` count from the receiver turning on
(for a delayed receive, `DX_TIME`; UM §7.2.40.9).

| Timeout      | Unit                                                                   |
|--------------|------------------------------------------------------------------------|
| `RX_FWTO`    | 65536 ticks (512 counts of 499.2 MHz, UM §7.2.14)                      |
| `DRX_PRETOC` | `(value + 1)` PACs; PAC size from `DRX_TUNE2`'s eight documented words |

A frame's arrival is its preamble detection: it stops `RXPTO` (UM
§7.2.40.9) and, for a frame received at once, `RXRFTO` with it. For a
frame received over its airtime `RXRFTO` runs on, counted from the
turn-on, to the frame's end (UM §7.2.14(b), p. 78); reached first, it
cuts the frame.

`RXSFDTO` is not modelled: UM §7.2.40.7 counts it from the preamble
detection, and where in the preamble the chip detects it is not
documented, so the time left to the SFD is not known.

**A frame in progress** (a plan's `airtime`):

```text
arrival             + preamble + SFD      + PHY header        + data
   │ RXPRD             │ RXSFDD              │ RXPHD             │ RXDFR, RXFCG or RXFCE,
   │ RXPTO stopped     │                     │ (RXPHE: phy_fail, │ the frame written,
   │                   │                     │  ends here)       │ RXRFTO stopped, then LDE
   ├───────────────────┼─────────────────────┼───────────────────┤
     TRXOFF, soft reset, receiver enable, RXRFTO here: the frame is cut
```

- The lengths come from the model's configuration: `TX_FCTRL`'s
  preamble length and data rate stand for the sender's, `CHAN_CTRL`'s
  `RXPRF` gives the symbol (UM table 60); the standard SFD (UM §4.1.3);
  the PHY header and data as the driver's
  `dw1000_tx_get_frame_airtime()` counts them (UM §10.2, §4.1.4).
- The cut: the bits raised before it stay, nothing after it comes, no
  `RXDFR`. Which bits the chip leaves after a cut the manual says only
  partly; the model keeps the ones raised and invents no other.
- A send started over the frame (state no longer RX) cuts it too.
- The receiver-only reset (bit 28 alone) does not cut it: the model
  takes that reset as storage only (above, "The soft reset").
- A second frame arriving while one is in progress is dropped with a
  warning: the medium has no overlapping frames.

Tests: `tests/emulation/timing.c`, `step_airtime_phases_and_cut`,
`step_owed_reset_cuts_response_in_progress`.

**Frame filtering** (UM §5.2, p. 48-50), with `SYS_CFG.FFEN` set. The
rules of UM §5.2.1, in its order, on the frame control field (UM §11.2)
and the address fields it lays out:

| Rule                                   | Rejected when                                              |
|----------------------------------------|------------------------------------------------------------|
| frame type                             | its bit clear: `FFAB FFAD FFAA FFAM`; 4, 5: `FFAR` nor `FFA4`/`FFA5`; 6, 7: `FFAR` |
| length (every type, the NB)            | shorter than the header the frame control lays out, plus the FCS |
| types 4 to 7, allowed                  | never: "that is the end of the frame filtering"            |
| frame version                          | above 1                                                    |
| destination PAN ID, if present         | neither `0xFFFF` nor `PANADR.PAN_ID`                       |
| destination address, if present        | short: neither `0xFFFF` nor `SHORT_ADDR`; extended: not `EUI` |
| a beacon's source PAN ID, if present   | neither `0xFFFF` nor `PAN_ID`                              |
| data or MAC command, source address only | `FFBC` clear, or source PAN ID not `PAN_ID`              |

- **The rejection** (UM §5.2.2, p. 50: "the reception is aborted
  immediately"; UM §7.2.14, p. 79: "neither RXDFR or RXFCG are set) so
  the receiver and the receive frame wait timeout just continues its
  countdown"): `AFFREJ` with `RXPRD RXSFDD RXPHD`, nothing written
  (`RX_BUFFER`, `RX_FINFO`, the stamps), `ICRBP` unmoved (UM §4.3.2),
  the receiver left on whatever `RXAUTR` says, `RXRFTO` counting on
  from the turn-on. `RXPTO`, stopped by the preamble detection, is not
  armed again: the manual does not say whether it restarts.
- **The order**: a PHY header failure, then the overrun (decided at the
  first data octet, UM §4.3.5), then the filter, then the LDE not
  loaded. The FCS rule is `RXFCE`'s, as without filtering (UM §4.3.2
  tells "rejected by frame filtering" from "bad CRC"): a frame the
  address rules pass with a bad FCS is not `AFFREJ`.
- **When**, for a frame over its airtime: "after the first two octets
  of data are decoded, and at the end of reception of the address
  fields" (UM §5.2.2). The type, length and version rules end the frame
  2 data octets in, the address rules at the header's end, each as
  `e_rx_data_ticks()` counts those octets; at once otherwise.
- `AFFREJ` is cleared by the next receiver enable, `RXAUTR`'s included
  (UM §7.2.17, p. 91), as well as by a write of 1.
- Not in the rules, so accepted: a data or MAC command frame with no
  address, a beacon with no source PAN ID. The reserved addressing mode
  (1, UM tables 63, 64) is taken as no field; the Security Enabled bit
  is ignored (UM §5.2.2).

Tests: `tests/emulation/timing.c`, `step_frame_filtering_rules`,
`step_frame_filtered_out_pass`.

**The double buffer** (UM table 7). `HSRBP`, `ICRBP`, `HRBPT`, per-buffer
`LDEDONE RXDFR RXFCG RXFCE`, a good CRC moving `ICRBP` and a bad one not,
`RXOVRR` when both buffers are held. `DIS_DRXB` selects it.

- **Overrun corruption** (UM §4.3.5, p. 39: "The RX_FINFO, RX_TIME and
  RX_FQUAL registers are affected"; UM §7.2.18, p. 93): at each
  overrun the model writes every bit of `RX_FINFO`, `RX_TIME` and
  `RX_FQUAL` to 1 in both sets. The manual gives no value; all ones is
  one no frame of the model's carries (`RXPSR`, `RXNSPL` read 0), and a
  test may rely only on the registers no longer being the frame's.
  `RX_BUFFER`, which the manual does not name, keeps the frames; the
  status bits and pointers are untouched. The "errored state which may
  persist" until a receiver-only reset is not modelled: the next frame
  into a buffer writes it whole. Tests: `step_overrun`,
  `step_overrun_recovered_in_the_pass` (`tests/emulation/dblbuff.c`),
  `step_polled_overrun_*` (`tests/emulation/timing.c`).
- **Errata RX-1** (errata 1.4 §3.2, p. 7): "The 129th octet (i.e.
  buffer offset index[128]) of the second RX buffer (i.e. the one
  accessed when HSRBP = 1) gets corrupted when the user writes TX data
  at offsets greater than index 127, and issues a TX send command,
  before reading the received frame". Gated on the three: double
  buffering; a host `TX_BUFFER` write reaching index 128 since the last
  send command (`TXSTRT`, taken or dropped, spends it); the frame the IC
  wrote into set 1 not yet read (a host `RX_BUFFER` read on set 1 is
  the reading). The errata gives no value: the model inverts the octet,
  once per frame. Tests: `step_errata_rx1_model`,
  `step_errata_rx1_unreported` (`tests/emulation/dblbuff.c`, long-frame
  build).

| `RXAUTR` re-enables after              | Double buffered | Single buffered |
|----------------------------------------|-----------------|-----------------|
| a good frame                           | yes             | no              |
| a failed frame                         | yes             | yes             |
| a preamble detection timeout (`RXPTO`) | yes             | yes             |
| a frame wait timeout (`RXRFTO`)        | no              | no              |

UM §7.2.6 (p. 73) excepts only "a frame wait timeout" from the re-enable,
and UM §4.1.5 (p. 34) lists `RXPTO` among the "events indicating
failure". An `RXPTO` re-enable counts its timeouts afresh from the
expiry.

- **Aligned pointers** (DW1000.md, "With the buffer pointers aligned,
  the swinging status bits are the chip's flags"): with double buffering
  on and both pointers on one buffer with nothing outstanding, `LDEDONE
  RXDFR RXFCG RXFCE` read the chip's record of its last reception, not
  the host's set. A write-one-to-clear leaves it; it is set when a
  reception completes and reset by the next receiver enable. Both
  buffers held by the host (UM §4.3.5) is the other alignment: there the
  host's set is that buffer's latch. Test: `step_stale_frame_told_apart`.
- **Both buffers held** (DW1000.md, "With both buffers held, a status
  clear of the swinging bits wipes the newer frame's"): with the
  pointers together, both buffers held and the chip idle, a host write
  clearing `LDEDONE RXDFR RXFCG RXFCE` leaves the host's set and clears
  them in the other set. Test: `step_frame_in_the_pass`.
- **Dropped at the enable into the buffer** (DW1000.md, "A released
  buffer keeps its swinging status bits past the toggle"): `HRBPT`
  leaves the swinging bits of the set the host toggles off. A receiver
  turn-on clears them in the set `ICRBP` is on, and in no other. A set
  left with them holds `IRQS` up, from its storage, once the host is
  back on it, pointers aligned or not. Left alone, neither measured:
  the enable with both buffers held, and every enable under `RXAUTR`;
  the next frame into the buffer overwrites them. A host write that
  clears them with the pointers aligned, nothing pending and the chip
  idle leaves them, as measured. Tests:
  `step_off_onto_released_buffer`, `step_response_after_off`, and in
  `tests/probe/check.c` `step_rxclear_with_sender`, which runs every
  `rxclear` part against what the bench read
  (`tests/emulation/timing.c`).
- **Single buffered, cleared by the host's enable** (UM §7.2.17, pp.
  82-83: "automatically cleared by the RX enable"): the host's `RXENAB`,
  immediate or delayed, clears `LDEDONE RXDFR RXFCG RXFCE` when it turns
  the receiver on. The chip's own turn-ons (`WAIT4RESP`, `RXAUTR`, the
  one after an automatic ACK) leave them: for these four bits the manual
  does not say which turn-ons "the RX enable" covers. Test:
  `step_enable_clears_frame_flags`.
- **A dropped receiver enable** (`dw1000_emulation_drop_next_rx_enable()`):
  the next `RXENAB` is taken and nothing follows, the receiver left as
  it was. It stands for an enable lost on the bus or ignored by the
  chip, which no register reports. Test: `step_lost_rx_enable`.
- **The LDE phase**, with a plan's non-zero `lde_delay`:

```text
frame arrives                                   + lde_delay
     │ RX_BUFFER, RX_FINFO written                   │ RX_TIME, RX_TTCKI/O,
     │ RXPRD RXSFDD RXPHD RXDFR + RXFCG or RXFCE      │ diagnostics, LDEDONE,
     │ LDEDONE clear, RX_TIME kept, ICRBP unmoved     │ ICRBP moves
     ├────────────────────────────────────────────────┤
           TRXOFF here: none of the right side happens (the cut)
```

  The cut is what DW1000.md measured ("A TRXOFF between RXFCG and
  LDEDONE leaves the frame without its timestamp"). Whether the chip's
  run ends before or after `RXFCG` is not measured; the delay only gives
  a `TRXOFF` somewhere to fall. Test: `step_lde_cut_frame_is_an_error`.
- **The LDE not loaded.** `LDELOAD` (`OTP_CTRL` bit 15, UM 7.2.46.3,
  p. 193) loads the microcode at once and clears itself; the RSTn
  reset empties the LDE RAM ("After powering up ... the LDE RAM is
  empty"), the soft reset leaves it. A frame received with `LDERUNE`
  set and nothing loaded ends with `RXDFR` and the three detect bits
  alone, none of `RXFCG RXFCE LDEDONE LDEERR` (UM 7.2.17, p. 88, the
  NOTE under `RXDFR`). Nothing else is written (`RX_BUFFER`,
  `RX_FINFO`, `RX_TIME`, `ICRBP` keep what they held) and the receiver
  goes idle, `RXAUTR` or not: the manual says neither. The PMSC_CTRL0
  value of table 4 (UM 2.5.5.10) is not checked. Tests:
  `step_lde_absent_is_an_error`, `step_rx_start_over_lde_absent`
  (`tests/emulation/timing.c`).
- A re-enable by `RXAUTR` sends no `RX_CONFIG`, nor does any turn-on the
  model makes (`WAIT4RESP`'s, the one after an automatic ACK); a host
  enable does, even when the receiver was on. Sound because the
  reference server applies no behaviour to `RX_CONFIG`.

**Automatic acknowledgement** (UM §5.3, p. 50-53; `ACK_RESP_T`, UM
§7.2.28, p. 103-104):

```text
frame end (RXFCG, AAT)   + ACK_TIM symbols          TX_DONE of the ACK
   │ state TX               │ TXFRB; TXPRS TXPHS TXFRS  │ TXFRS; receiver on
   │ nothing sent           │ clear; the ACK to the     │ (see below) or idle
   │                        │ medium                    │
   ├────────────────────────┼───────────────────────────┤
     TRXOFF or reset here: no ACK, idle
```

- **`AAT`** (UM §7.2.17, p. 86): set with `RXFCG` for a data or MAC
  command frame with the ACK request bit, frame filtering on (so the
  frame passed it), `AUTOACK` or not. Cleared, as `AFFREJ` is, by the
  next receiver enable, `RXAUTR`'s included: under `RXAUTR`, double
  buffered and without `AUTOACK`, the re-enable after the frame clears
  it at once.
- **The ACK**, with `AUTOACK` as well: at the frame's end the chip goes
  to TX ("automatically transition into transmit mode", UM §5.3); the
  ACK leaves `ACK_TIM` preamble symbols later, at the `RXPRF` symbol
  length, from the deadline thread. Its 5 octets: frame control type 2
  with Frame Pending from `AACKPEND` (UM §5.3.4), the frame's sequence
  number (UM §11.3), the FCS; the other frame control bits 0 (not
  given). Its `TX_DONE` raises `TXFRS` and writes the stamps as any
  send's.
- **After the ACK** the receiver comes back on when it would have for
  the frame (UM §5.3.2; UM §7.2.6, p. 73, the note under `RXAUTR`:
  double buffered with `RXAUTR`), or when the frame came on
  `WAIT4RESP`'s receiver (UM §5.4, p. 53: "the receiver will re-enable
  following the transmission of the ACK"); otherwise the chip is idle.

**`W4R_TIM`** (UM §7.2.28, p. 103): `WAIT4RESP`'s receiver comes on
`W4R_TIM` × 65536 ticks after the `TX_DONE` (units of "128 system clock
cycles", 124.8 MHz, UM §1.2, p. 8). `WAIT4RESP` stays set until then
(UM §7.2.15, p. 82). The wait is the delayed receive's state, `RX_WAIT`
(`SYS_STATE` PMSC 3): what the chip shows meanwhile is not documented.
With `W4R_TIM` 0 the receiver comes on at the `TX_DONE`.

Tests: `tests/emulation/timing.c`, `step_autoack_sends_ack`,
`step_autoack_completion_pass`, `step_w4r_tim_delays_receiver`.

### Not modelled

- **Masked clear before the toggle**: the chip keeps `RXDFR RXFCG
  LDEDONE` set until `HRBPT` (pointers apart); here the clear takes,
  since holding them would hold `IRQS` high.
- **Frame past `TX_BUFFER`** (`TXBOFFS + TFLEN > 1024`): the start is
  dropped with a warning.
- **Frame over `DW1000_FRAME_MAXSIZE`** (`TFLEN` above it, within
  `TX_BUFFER`): it does not fit the wire packet's frame; the start is
  dropped with a warning.
- **Frame filtering, beyond its rules** (above, "Frame filtering"):
  `RXPTO` after a rejection, what a rejection leaves in `RX_BUFFER`,
  the reserved addressing mode, `EVC_FFR`.
- **Auto-acknowledgement, beyond the above**: the ACK's preamble length
  (UM tables 8, 9), the SFD initialisation (UM 5.3.1.2), the stale
  `AAT` of UM 5.3.5's note, the ACK corrupted by a read (UM 5.3.6), a
  host send or enable during the `ACK_TIM` wait (the model's
  assertions stop the node).
- **Timeouts after a turn-on the model makes**: for the `WAIT4RESP`
  receiver, the receiver back after an automatic ACK and an `RXAUTR`
  re-enable, `RXRFTO` and `RXPTO` count from
  when the model processes the `TX_DONE` or the frame, not from the
  frame's end, which the model does not compute (a delayed send's
  RMARKER is known, the airtime after it is not; a frame's stamp is its
  RMARKER, on the server's clock).
- **Sleep and wake**: `WAKEUP` aborts; `AON` is storage.
- **`RX_TTCKI`, `RX_TTCKO`**: `RX_TTCKI` the constant `0x1000`;
  `RX_TTCKO` the plan's `RXTOFS`, 0 by default, its other fields 0.
- **`DRX_CAR_INT`**: the plan's; `RXAUTR` does not clear it as the chip
  does.
- **Signal quality**: `RXPSR`, `RXBR`, `RXNSPL` are 0; the plan gives
  the rest, so a power estimate is meaningless. With `LDERUNE` clear,
  `RX_STAMP`, `FP_INDEX`, `FP_AMPL1` read 0.
- **The LDE itself**: a length only, no algorithm, no `LDEERR`;
  `LDE_THRESH` read, unused.
- **`TC_SARL`**: constants 0x01 0x01, written when `TC_SARC.SAR_CTRL` is
  set; no temperature or voltage is modelled. One step above the OTP
  references, which read 0: about 24 °C and 3.3 V. Not 0x00 0x00 nor
  0xFF 0xFF, which the driver refuses as a failed read.
- **Derived from the model's state**: `SYS_STATE` (`PMSC_STATE`,
  `TX_STATE`, `RX_STATE`, the values the chip shows on the bench).
- **Stored, read back, driving nothing**: `RX_SNIFF`,
  `DIG_DIAG` (the `EVC_*` counters count nothing and read 0).
- **Stored, driving nothing**: `CHAN_CTRL` (but `RXPRF`), `USR_SFD`,
  `AGC_CTRL`, `EXT_SYNC`, `RF_CONF`, `FS_CTRL`, `AON`, `PMSC`,
  `TX_POWER`, `OTP_IF` (but `LDELOAD`), `DRX_CONF` (but `DRX_PRETOC`, `DRX_TUNE2`,
  `RXPACC_NOSAT`, `DRX_CAR_INT`).
- **Errata 1.4**: neither TX-1 nor IRQ-1 (RX-1 is, above).
- **The overrun's persisting error state** (UM §4.3.5, figure 14): the
  receiver-only reset it calls for changes nothing here (above, "The
  soft reset"); `RX_BUFFER` keeps the frames.
- **Frames overlapping on the air**: a frame arriving while another
  is in progress over its airtime is dropped with a warning.
- **A frame during an LDE phase**: dropped with a warning, the pending
  frame completing untouched; it arises only when a receive plan's
  `lde_delay` exceeds the gap between frames.


## Source layout

`dw/osal/src/`, one file per part of the model, all listed in
`dw1000.cmake`:

- `core.h`: the core's contract: `emu_time_t`, the frame types
  `emu_tx` and `emu_rx`, the `emu_core_*` inputs, knobs and outputs.
  The caller serialises every call; no core function blocks, reads a
  clock or takes a lock.
- `model.h`: `struct emu_core`: registers, states, deadline slots,
  receive plans, the output queue (`struct emu_out`); the prototypes
  shared between the core's files. No thread, lock or medium.
- `core.c`: the SPI write and the command it carries, the SPI read
  (`ACC_MEM` included), the reset, the inputs from the medium, the
  medium-lost transition, the CRC, the knobs' bodies, the takes of the
  queued outputs.
- `node.h`: `struct emu_runtime` (`now`, `enter`, `leave`, `stop`,
  `destroy`); `struct dw1000_emulation`, the core first, with its
  runtime, the lock, the threads, the medium and the line callback.
- `node.c`: the input sequence (enter, core input, take, leave, send):
  `emu_node_spi_write()`, `emu_node_spi_read()`, `emu_node_reset()`,
  `emu_node_reset_line()`,
  `emu_node_rx()`, `emu_node_tx_done()`; the take and the send of the
  queued outputs (`e_out_take_locked()`, `e_out_send()`);
  `emu_node_advance()` and its middle `emu_node_advance_locked()`; the
  public knobs, `reset`, and `stop` and `destroy` through the runtime.
- `rt_live.c`: the live runtime: the lock, enter and leave (the
  deadline wake, the IRQ wake), the deadline and IRQ threads, the clock
  waits (`e_real_wait_until()`), `e_live_create()`, `create` on rsvc, `stop`, `destroy`,
  `irq_drain` and the test hooks (holds, action counts).
- `osal.c`: OSAL glue: `dw1000_now()`, SPI header decode, IO lines, SPI
  to the node.
- `reg.c`: register access tables, swinging sets, `e_reg_write()`,
  `e_reg_read()`.
- `status.c`: `SYS_STATUS` live and derived views, the IRQ line and its
  edge count.
- `clock.c`: the device clock (`e_real_now()`,
  `dw1000_emulation_clock()`) and `e_clock_forward()`, a 40-bit time
  to its next 64-bit instant.
- `deadline.c`: deadline slots, `emu_core_next_deadline()`,
  `emu_core_advance()`.
- `rx.c`: receiver, timeouts, double buffer, LDE phase, a frame in
  progress over its airtime, a frame's
  receive plan and its arrival.
- `tx.c`: immediate and delayed send, `TX_DONE`.
- `medium.h`: `struct emu_medium` (`tx`, `rx_on`, `detach`), the inputs
  a medium delivers, `emu_node_rx()` and `emu_node_tx_done()`.
- `medium_rsvc.c`: the rsvc medium: `TX` and `RX_CONFIG` out, the
  `RSVC_UWB_IO` handler (datagram checks, decode), the unreachable
  latch.
- `rsvc.c`: the socket client: requests, replies, the reader thread.
- `emulation.h`: register access macros (`E_REG_*`), private.
- `emu_log.h`: `EMU_DEBUG`, `EMU_WARNING`, `EMU_FATAL`.

Every `.c` there builds in a live node with no test-only define:
`tests/check-emulation-live.sh` (`make check`) compiles them by glob.

`sim/`, test-only, listed in `dw1000.cmake` as
`DW1000_EMULATION_SIM_INCLUDE_DIR` and `DW1000_EMULATION_SIM_SOURCES`:

- `include/dw1000/emulation_sim.h`: the air (`struct
  dw1000_emulation_air`, `struct dw1000_emulation_tx`),
  `dw1000_emulation_create_air()`, `dw1000_emulation_air_rx()`,
  `dw1000_emulation_air_tx_done()`; the sim (`struct
  dw1000_emulation_sim`, `dw1000_emulation_sim_*`).
- `src/air.h`: `emu_medium_air`, `e_air_new()` (its context).
- `src/medium_air.c`: the air medium; the test is the medium.
  `dw1000_emulation_create_air()` makes a live node on it with
  `e_live_create()`, for the two timing steps that need chip time
  inside one driver call.
- `src/rt_virtual.c`: the virtual runtime: the sim, its event queue,
  `run_until`, `dw1000_emulation_sim_node()` (a node on the air).

## Using it from a node

```c
rsvc_t *rsvc = rsvc_open(socket_path, nickname, NULL);   /* sends OPEN */

uint32_t seed;
size_t   seedlen = sizeof(seed);
rsvc_o(rsvc, RSVC_SEED_GET, &seed, &seedlen);

struct dw1000_emulation *emulation =
    dw1000_emulation_create(rsvc, line_cb, NULL);         /* UWB_IO handler */

ioline_irq.emulation   = emulation;   /* IRQ line   */
ioline_reset.emulation = emulation;   /* RESET line */
spi.emulation          = emulation;   /* SPI bus    */
```

`_dw1000_ioline_set/clear()`, `_dw1000_ioline_pull_low/release()`,
`_dw1000_ioline_get()` and `_dw1000_spi_send/recv()` read that field to
find their model. `_dw1000_ioline_get()` answers for the IRQ line only:
the model's level, `IRQS` as the last input computed it (`status.c`);
-1 for the other lines and `DW1000_IOLINE_NONE`. `line_cb(DW1000_IOLINE_IRQ, args)` is the IRQ
edge (see Threads).

The RESET line, as the chip answers it:

| RSTn | SPI read | SPI write |
|---|---|---|
| held (`pull_low`) | 0xff bytes (DEV_ID 0xffffffff) | lost |
| released (`release`) | the model, reset | the model |

`dw1000_emulation_reset_ignore_hold(e, ignore)` (test hooks) makes the
model answer while held, as a chip whose reset line is not wired.

The soft reset (UM 7.2.50.1, p. 196), `PMSC_CTRL0`'s `SOFTRESET`,
bits 31-28:

| Write to the `SOFTRESET` octet | The model                                          |
|--------------------------------|----------------------------------------------------|
| high nibble `0x0`              | RSTn's reset, `AON` kept; receive plans kept       |
| `0xE` (bit 28 alone low)       | stored; counted by `rx_resets_exposed` (below)     |
| any other                      | stored, nothing else                               |

- The reset is taken at the write that clears the four bits: registers
  at their reset values, state IDLE, every deadline disarmed (a
  delayed send or receive, a timeout, an LDE phase), no flags of a
  last reception. The write that sets them back is stored.
- "The AON block is not reset by this activity" (UM 7.2.50.1): `AON`
  keeps what it held. What it then does on `AON_WCFG` is not modelled
  (`AON` is storage).
- The receiver-only reset (bit 28 alone): the manual says what it is
  for (UM 4.1.6, p. 34), not what it does to the receiver's state, its
  buffers, `RX_FINFO`, the stamps, the swinging bits or the pointers
  (INVESTIGATE.md, entry 8). The model changes none of them.

Test: `tests/emulation/timing.c`, `step_softreset_in_listen`; and
`step_softreset_resets_bookkeeping`, where the invariant check
(`tests/emulation/invariant.h`) vouches for `dw1000_initialise()`'s exit.

The port's SPI driver (`dw1000_spi_driver_t`) reports a failed
transfer through the driver's SPI error hook (`DW1000_SPI_ERROR()`,
`<dw1000/dw1000.h>`): `error` holds the first failure since the
driver's last clear. Its `fail` field fails one transfer, the
`fail`-th from when it is set: a write is not delivered, a read
returns zeros. 0 fails none.

`dw1000_emulation_spi_fault(e, f)` (test hooks) damages the host's SPI
reads, as a faulty bus would. The model is read as usual; the octets
the host gets are then changed. Writes are not damaged.

| Field    | Meaning                                                         |
|----------|-----------------------------------------------------------------|
| `reg`    | the register file whose reads are damaged; `-1`: every one      |
| `set`    | bits forced to 1 in each octet (`0xff`: the bus reads all ones) |
| `clear`  | bits forced to 0 in each octet (`0xff`: all zeros)              |
| `octets` | the octets damaged, bit i the read's i-th; 0: every one         |
| `every`  | the first matching read, then one in every `every`; 0 or 1: all |
| `when`   | the state a read is damaged in (below); `0`: always             |

| `when`                              | A read is damaged in                     |
|-------------------------------------|------------------------------------------|
| `DW1000_EMULATION_SPI_FAULT_ALWAYS` | any state (the default)                  |
| `DW1000_EMULATION_SPI_FAULT_RX`     | `RX`: the receiver on                    |
| `DW1000_EMULATION_SPI_FAULT_TX`     | `TX`: a send started and not yet complete |

A delayed send or receive waiting for `DX_TIME` (`TX_WAIT`, `RX_WAIT`)
is in neither. `NULL` clears it. A read the held reset silences, or one
outside `when`, is neither counted nor damaged. Off until set; a reset
leaves it.

`dw1000_emulation_irq_stuck(e, level)` (test hooks) holds the IRQ line
as `_dw1000_ioline_get()` reads it at `level`, 0 or 1, as a stuck pin
would; -1 follows the model again. `IRQS`, the edges and the line
callback are untouched. Off until set; a reset leaves it.

`dw1000_emulation_rx_resets_exposed(e)` (test hooks) counts the UM
4.1.6 receiver resets the host writes (`0xE0` in `PMSC_CTRL0`'s
`SOFTRESET` octet, bit 28 low) while a buffer holds a frame not
released (double buffered, a buffer pending `HRBPT`; single buffered,
`RXFCG` standing) or the receiver is enabled (`RX`, `RX_WAIT`). The
register takes the write as any other: what the chip does with such a
reset is not documented, and the count claims nothing of it. It starts
at 0 with the model and only grows; a reset leaves it.

`dw1000_emulation_rx_state(e, &on_ago, &off_ago)` says whether the
receiver is up (`RX`, `RX_WAIT`), the device ticks since it last turned
on (`rx_on_at`) and since it last stopped: left `RX` or `RX_WAIT` for any
other state, by a `TRXOFF`, a frame, an error, a timeout, a send or a
reset (`rx_off_at`, noted by `E_SET_STATE()`). `UINT64_MAX` before it
ever has. Read-only, built without the test hooks too: the probe's tests
assert with it that a die read met the receiver down a millisecond
(`tests/probe/dieread.h`).


## Tests

`tests/emulation/`, each file a medium and a node in one process; `sh
tests/tests-emulation.sh` builds and runs them, nothing installed, no
server started. Each build also compiles `sim/` and
`tests/emulation/fixture.c`, with `sim/include` and `dw/osal/src` on its
include path.

`fixture.h` is the medium the tests share:

| Form      | Created by         | Node on                          | Frames and completions                |
|-----------|--------------------|----------------------------------|---------------------------------------|
| `fx`      | `fx_create_live()` | the air (`create_air()`), live   | inline; a delay on the courier thread |
| `fx`      | `fx_create_sim()`  | the air, in a sim (`sim_node()`) | inline; a delay a `sim_at()` call     |
| `fx_wire` | `fx_wire_start()`  | its socket (`create()`)          | datagrams from its server thread      |

Both keep the last frame sent, complete it with TX_STAMP
`ROUNDUP(now) + TX_ANTD`, and hand it back on `RX_CONFIG` stamped `now`
(`fx_now()`: `dw1000_emulation_clock()` live, the sim's clock on the
sim). On the sim, `fx_quiet()` runs everything due now
(`run_until(now)`), line callbacks included, and `fx_after()` is a
`sim_at()` call; `fx_sim()` is the sim, `NULL` live. A step changes that under `fx_lock()` or
`fx_wire_lock()`. On `fx`, `hold_for_step` holds the next completion
until `fx_release_held()`; `hold_tx_done` holds it until the next send,
and sends it just ahead of that one's; `burst` makes the next
`RX_CONFIG` first hand back that many numbered frames
(`fx_burst_frame()`), `corrupt` naming one to damage. On `fx_wire`,
`rx_frame_delay_ms` sends the frame that long after the answer, the
server answering nothing else meanwhile. `fx_wire_vanish()` takes a
server away as an exiting process does.

- `smoke.c`: on `fx_create_sim()`, except five steps on `fx_wire`
  (malformed datagrams, the IRQ hold, a descriptor released on close,
  destroy before close, a context given back by `rsvc_free()`, the
  last in the plain `smoke` build only); covers send, receive, bad FCS,
  ranging frame, the callback calling the driver, teardown, receive
  plans.
- `timing.c`: on `fx_create_sim()`, delivery off, except two steps on
  `fx_create_live()` (the lead measurement, and the late send with no
  retry in the profiling builds: both need chip time inside one driver
  call) and six on `fx_wire` (the late frame fenced by a round trip,
  create/destroy cycles, the unanswered call, the late reply, the
  vanishing server, a send kept on the thread that queued it); covers `SYS_TIME`, delayed send and receive,
  timeouts.
- `dblbuff.c`: on `fx_create_sim()`, delivery off, every frame from a
  `burst`, an LDE run due when `run_until` reaches it; except two steps
  on `fx_wire` in real time (a TRXOFF landing on an LDE run or a frame
  wait timeout the deadline thread holds, `timer_hold()`); covers the
  swinging set, overrun, the LDE cut.
- `refusal.c`: on `fx_create_sim()`, delivery off; covers a send
  refused for its arguments: no SPI transfer and `dw1000_t` unchanged
  from IDLE, RX, RX_W4R and `rx_ok`, and under `rx_keep_on` outside a
  pass no transmit register touched, the receiver left up.
- `explore.c`: on `dw1000_emulation_sim_node()` with a medium of its
  own (not the fixture's): every sequence of host calls and medium
  inputs to a bound, each input also landed in every SPI gap of a call
  (the gap and read hooks, `dw1000_emulation_sim_jump()` for a timeout
  or a deadline), invariants checked after each; the gate runs depth 4,
  `make explore-deep` deeper, both walking the nodes' configurations a
  second time with each pass inside the host's interrupt mask
  (`EXPLORE_MASKED`). The file's header says how to replay a sequence
  it prints.

| Build               | Source          | Adds                                                |
|---------------------|-----------------|-----------------------------------------------------|
| `smoke`             | `smoke.c`       | wraps `rsvc_open` and `free` to count contexts      |
| `smoke_accumulator` | `smoke.c`       | `DW1000_WITH_ACCUMULATOR`, `DW1000_WITH_TEST_FORCE`, test hooks |
| `smoke_asan`        | `smoke.c`       | `-fsanitize=address` (destroy before close)         |
| `smoke_tsan`        | `smoke.c`       | `-fsanitize=thread`, any report fails it            |
| `timing`            | `timing.c`      | —                                                   |
| `timing_dblbuff`    | `timing.c`      | `TIMING_DBLBUFF`                                    |
| `timing_profiling`  | `timing.c`      | three `DW1000_WITH_*` options                       |
| `timing_chipclock`  | `timing.c`      | `DW1000_HOST_CLOCK=0`                               |
| `dblbuff`           | `dblbuff.c`     | —                                                   |
| `dblbuff_longframe` | `dblbuff.c`     | `DW1000_WITH_PROPRIETARY_LONG_FRAME`                |
| `spi_profile`       | `spi_profile.c` | `DW1000_WITH_PROFILING_SPI`, every transfer wrapped |
| `refusal`           | `refusal.c`     | `DW1000_WITH_SPI_COUNT`, every transfer wrapped     |
| `refusal_longframe` | `refusal.c`     | `REFUSAL_LONGFRAME`, double buffered, long frames   |
| `explore`           | `explore.c`     | `explore_engine.c`, test hooks, both transfers and `dw1000_now` wrapped |

Every `timing` build also takes the test hooks and
`-Wl,--wrap=dw1000_now`; every `dblbuff` build the test hooks.
`timing_profiling`'s three are `DW1000_WITH_PROFILING`,
`DW1000_WITH_PROFILING_TXSTRT` and `DW1000_WITH_TEMP_COMPENSATION`.
`dblbuff_longframe` exists because errata RX-1 needs a TX write past
byte 127, which a 127-byte frame cannot reach; `refusal_longframe` for
the same erratum's buffer held refusal.

After the builds, the script compiles `dw1000.c` at `-Os` with
`-fstack-usage` and holds the three frames under
`dw1000_spi_profile_format()` to 512 bytes, libc's `vsnprintf()` not
counted: the line is formatted on small stacks.


## Traces

- `DW1000_EMULATION_DEBUG`: the model's commentary (`EMU_DEBUG`):
  states, toggles, deadlines, frames.
- `DW1000_EMULATION_SPI_TRACE`: one line per host SPI transfer, reads
  and writes, bytes as the host wrote or got them:

  ```text
  dw1000-emulation: spi W rt=sim reg=0x0f off=0 len=4 data=...
  ```

Both off by default, each set on its own (`-D...=1`). `rt` names the
node's runtime: `sim` (the virtual runtime) or `live` (the air in real
time, and the wire).

The SPI trace is for checking a driver refactor: the `spi W` lines are
everything the driver does to the chip, so two builds with the same
lines, in order and in bytes, do the same thing. Only the `rt=sim`
lines count. A sim node runs on its own clock and gives the same bytes
on every run; a `live` node writes values read from the host clock
(`DX_TIME`, the frames that carry it), which differ from run to run.
`tests/spi-trace.sh` runs the emulation tests with the trace on and
keeps, test by test, the `spi W rt=sim` lines:

```sh
sh tests/spi-trace.sh before.trace    # in the tree before
sh tests/spi-trace.sh after.trace     # in the tree after
cmp before.trace after.trace
```

Two runs of one tree give the same file, and one extra driver write
makes it differ.
