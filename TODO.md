# Designs not built yet

Each entry is a change that is designed and not made: the problem it
fixes, the design, what it costs, and its status. `INVESTIGATE.md`
holds questions about the chip and the bench, still to be answered;
this file holds code still to be written. An entry leaves this file
when it is built (the code and its documents then say what it does) or
when it is dropped.


## A virtual-time scheduler for the probe tests

**Superseded** by the virtual runtime (`port/emulation/sim`): the clock
seam this entry builds on is gone. It is to be rewritten on the sim.

**Status**: deferred. The probe tests keep their rerun under low load
until this is built.

### Problem

`tests/probe/exchange.c` fails about 1 run in 8 under host load
(average above 20). Its timing steps run a probe role, whose deadlines
are host time:

| Call             | Reads                                     | In                                  |
|------------------|-------------------------------------------|-------------------------------------|
| `dw1000_now()`   | `CLOCK_MONOTONIC`                         | `port/emulation/dw/osal/src/osal.c` |
| `dw1000_wait()`  | a condition variable on `CLOCK_MONOTONIC` | `probe/port/posix/osal/src/osal.c`  |
| `dw1000_sleep()` | `nanosleep()`                             | `probe/port/posix/osal/src/osal.c`  |

The emulation's test clock (`port/emulation/README.md`, The clock) can
freeze the model, not the role: frozen, the role waits out each host
deadline.

### Design

Every participant's time comes from the test clock; the clock advances
to the earliest deadline only when nothing can run.

```text
role ──────── dw1000_now/wait/sleep ─┐  --wrap, test build only
stub_medium ─ dw1000_sleep, recvfrom ┤
burst_entry ─ dw1000_sleep ──────────┤             sent − handled
                                     ▼                   ▲
              vtime fixture (tests/probe) ◄─── stub_send / rsvc_loop
                  │ all blocked, nothing in flight, settle(e, 0)
                  ▼
  dw1000_emulation_clock_advance(next − now)          clock.c: e_test
                  │ wakes every waiter
        ┌─────────┴──────────┐
  e_live_timer_thread   role and stub waits ──► IRQ thread ──► line_cb
```

**Seams.** No change to `probe/port/posix/osal/src/osal.c` (the OSAL
the Pi runs) nor to the emulation's `dw1000_now()`.

- A build variant in `tests/tests-probe.sh` (`exchange_virtual`) adds
  `-DDW1000_EMULATION_TEST_HOOKS=1` and
  `-Wl,--wrap=dw1000_now,--wrap=dw1000_wait,--wrap=dw1000_sleep,--wrap=dw1000_wake`,
  as `exchange_cir` wraps `dw1000_emit`.
- The wrappers use `dw1000_emulation_clock_test()->now` and
  `->wait_until()`. Running, the test clock waits in real time; frozen,
  it waits for an advance. One path serves both, so steps convert one
  at a time.
- Units: `dw1000_time_t` is µs, a device tick 1/63 897.6 µs.
  `now_us = (now() − base) × 10000 / 638976`, `base` taken at install;
  a deadline is `base + ⌈us × 638976 / 10000⌉` ticks. The driver's lead
  conversion (`dw1000_lead.c`, `dw1000_txrx.c:353`) then sees both
  clocks at one rate.

**Idle accounting.**

- Role, `stub_medium`, `burst_entry`: registered; blocked in wrapped
  `dw1000_sleep`, in wrapped `dw1000_wait` with no wake pending, or
  (the stub) in `recvfrom`.
- A thread in `rsvc_call_extended()`: always runnable, so requests and
  replies need no count.
- The model's deadline and IRQ threads: idle when
  `dw1000_emulation_settle(e, 0)` is true.
- Datagrams stub → node: `sent` counted in `stub_send` before
  `sendto`, `handled` in `rsvc_loop` after the handler or a drop; none
  in flight when they are equal.

The scheduler advances when, between two equal readings of a
generation counter bumped at every transition: every registered thread
is blocked, `sent == handled`, settle is true, and at least one waiter
is timed. It advances to the smallest `at` among the waiters.

**Ownership.**

- `port/emulation` (the chip model's owner): `at` in
  `struct e_test_waiter` and `dw1000_emulation_clock_next(&at)`; the
  `handled` counter in `rsvc_loop`; the README.
- `tests/probe/vtime.c` (the probe's owner): the wrappers, the thread
  registry, the scheduler thread and its policy.
- `probe/`: nothing.

### Safety

- Every scheduler wait is bounded in real time (5 s, under `alarm(20)`);
  expiry is fatal and dumps each participant, the counters and the
  waiters.
- Spin guard: N wrapped `dw1000_now()` calls with no clock change and
  no block are fatal. The role spins on `dw1000_now()` in
  `probe/src/solo.c:341-343` and `probe/src/capture.c:88`.
- Premature advance: a registered thread records the clock when it
  becomes runnable; a wrapper entry seeing another value is fatal. A
  datagram's `handled` must come at the clock value of its `sent`.
- A converted step asserts exact virtual durations, and its (time,
  event) trace is identical over two runs.

### Staging

1. Baseline: each step's failure count under load, kept.
2. The clock accessor and the wrappers alone: a variant of
   `tests/probe/osal.c` where `dw1000_sleep(20000)` moves the clock by
   exactly 20000 µs, a `dw1000_wait(10000)` times out at exactly 10000,
   and a wake at +3000 returns at exactly 3000.
3. `step_silence`: the role, the deadline thread, replies only.
4. `step_tx`, `step_init_nobody`: datagrams in flight.
5. `step_tx_jitter`, `step_tx_behind`, `step_tx_behind_samples`,
   `step_tx_sample_after_send`, `step_tx_overdue_completes`,
   `step_tx_samples_between_sends`, `step_temperature`,
   `step_short_interval`, `step_tx_delayed`; `host_us()` becomes
   `dw1000_now()`, the stall's `usleep` becomes `dw1000_sleep`.
6. On real time by design: `step_tx_delayed_load` (its spin is the
   load), `step_rx_overrun` (a race by construction), anything using
   `rx_hold_wait` (a `CLOCK_REALTIME` hold).

### Cost and risks

About 40 lines in `port/emulation`, 250 in the fixture, one build
variant, and the step edits. Risks, most serious first:

1. An activity source left unregistered lets the clock advance early:
   the run is reordered silently. The checks above cover registered
   threads only.
2. Zero-time execution hides orderings a real host produces: the
   real-time variant stays, with loose bounds.
3. Spins and real-time holds hang a step until its bound.
4. The predicate follows the model's thread set: a new asynchronous
   path in the model breaks it unless `settle` covers it.
5. `--wrap` misses calls inside the defining translation unit (none
   today) and under LTO.
6. Not measured: whether every one of the 1-in-8 failures is a host-time
   deadline; the `STUB_DELIVER_GAP_US` pacing may be a second cause.
7. Not checked: `dw1000_lead.c` seeing `h2 − h0 == 0` while frozen.


## Probe test steps on 20 ms frame timeouts fail under host load

**Status**: found, unfixed, not designed beyond the first steps below.
Met in 1 of 8 runs of the probe tests under heavy host load, in
`tests/probe/exchange.c`, the step "a tx run behind its slots still
samples".

### Problem

Some probe test steps depend on frame timeouts of 20 ms, waits in host
time. A loaded host can stall the role, or the test's medium thread,
past such a wait, and the step then fails on a timing it does not test.
The sequence met:

| Run | Host | Runs | Failed |
| :-- | :-- | --: | --: |
| the probe tests, every step | heavy load | 8 | 1: "a tx run behind its slots still samples" (20000 frames at gap 0, sampled every 5 ms, more than the opening and closing `TEMP` lines wanted) |

Which wait the failing run missed is not known, nor the full list of
the steps that rest on such a wait.

### Design

The answer of "A virtual-time scheduler for the probe tests", above:
the steps run on the virtual runtime (`port/emulation/sim`), whose
clock advances only when nothing can run, so that host load cannot
move a deadline. Before that:

- A rerun loop of the probe tests under load that stops at the first
  failure and keeps its log, to name the wait missed.
- The steps whose verdict rests on a host wait below 100 ms, each with
  that wait, listed in this entry.

### Cost

The loop, some hours of a loaded host; the list, an audit of
`tests/probe/exchange.c`'s timing steps; the fix, each listed step
moved onto the sim, as the scheduler entry costs it.

## Fewer and cheaper SPI accesses per frame on Zephyr

**Status**: designed, not built; the measurements below are the case.

### Problem

On an nRF52840-MDK with Zephyr 4.4, SPIM3 at 16 MHz, redskin's received
frame costs 22 to 23 register accesses and about 1 ms of SPI time
(`DW1000_WITH_PROFILING_SPI`, the chosen counter): 12 in the driver's
pass, 11 in the callback. A send costs 10 to 11. One access, a 5-octet
read of `DEV_ID`, splits as follows (mean of 1000, ns):

| Build | Setup  | Transfer | Wake-up | Access |
|-------|--------|----------|---------|--------|
| -Os   | 8 530  | 12 069   | 20 101  | 40 701 |
| -O2   | 7 295  | 10 000   | 14 001  | 31 296 |

Setup is `spi_transceive()` to the first `nrfx_spim_xfer()`; transfer
is to the last SPIM interrupt; wake-up is from that interrupt to the
caller running again, through the `spi_context` semaphore. The bus
carries the octets for about 3 us of the 12 to 10; the wake-up alone is
a third to half of the access. Zephyr 4.5's SPIM driver adds about 5 us
of setup.

### Design

Two independent halves; either pays alone.

1. **Port: a polled path for small accesses.** On the Nordic SPIM, an
   access of at most `CONFIG_DW1000_SPI_ONE_BUFFER_MAX` octets is run by
   the port itself: take the SPI bus's lock, start the SPIM, spin on its
   END event, release. No semaphore and no thread switch. Larger
   accesses (frame data) keep `spi_transceive()`.

   ```text
   now:    setup ─▸ xfer ─▸ irq ─▸ k_sem_give ─▸ switch ─▸ caller
   polled: setup ─▸ xfer ─▸ spin on END ─────────────────▸ caller
   ```

   Gain: the wake-up, 14 to 20 us an access, about 0.3 to 0.45 ms a
   received frame. Cost: Nordic-only code in `port/zephyr`, beside
   Zephyr's driver and against its internals (the bus lock, the chip
   select, the SPIM instance), which 4.5 rewrote; the CPU spins for the
   transfer, 10 to 12 us. The legacy SPI controller, which the same
   frame runs on in 926 us against 1000 on SPIM3, is a cheaper first
   step: a devicetree change, measured.

2. **Driver: fewer accesses.** Every access is a register file and an
   offset; the octets of one file read in one access cost one header
   instead of two. Candidates, to rank on a trace of a real pass:

   - fields of one file read in separate accesses in the pass (the
     reception's `RX_FINFO`, `RX_TIME`, the diagnostics), read once and
     kept for the callback, which reads them again;
   - `SYS_STATUS` read twice in a row at the start of a double-buffered
     pass, as the emulation's trace shows;
   - values fixed by the configuration (`DRX_CONF`, `LDE_IF` fields)
     read per frame, cached at configure time.

   The callback's 11 are the stack's (spank): what the driver keeps, it
   can hand over through `dw1000_rx_get_info()` and its siblings without
   a new access.

### Cost

Half 1 is a port change with its own test on the bench (the M5 split
again, and the frame time). Half 2 changes the order and the number of
accesses the emulation's `tests/spi-trace.sh` records, so each merge is
checked against the model, and needs the list of a real pass first: the
SPI profile counts accesses, it does not name them.


## Forced clocks and RF blocks in the seq role

**Status**: designed, not built; deferred. Which layer holds the
register writes is the open decision.

### Problem

The receiver-off step is a property of each chip (0.003 to 2.6 ppm over
nine senders). Whether it comes from the receive clock tree, the system
clock's source, or the analogue blocks a frame powers up is not known.
The Ruby delayed-send harness can hold each of them on for a whole run,
the idle included; the probe cannot, so it cannot reproduce those runs.

### Design

A seq sender option, `--force=sys,rx,pll,ldo`, written once before
the first frame and left for the run:

| Name  | Register, field                         | Value  |
|-------|-----------------------------------------|--------|
| `sys` | `PMSC_CTRL0` (0x36:0), `SYSCLKS` [1:0]  | 2, 125 MHz PLL |
| `rx`  | `PMSC_CTRL0` (0x36:0), `RXCLKS` [3:2]   | 2, 125 MHz PLL |
| `pll` | `RF_CONF` (0x28:0), `PLLFEN` [15:13]    | 0x7    |
| `ldo` | `RF_CONF` (0x28:0), `LDOFEN` [20:16]    | 0x1F   |

`TXFEN` is left alone: forced on outside a frame, the transmitter could
radiate into the measurement. The reserved bits stay 0. The banner
carries the forced set, and the register values read back before and
after.

The layer, either:

1. a test-only driver call, `dw1000_test_force(dw, flags)`, under a
   compile-time option: the driver holds the register layouts, as it
   holds every other;
2. the probe writing the registers through the driver's internal
   `_dw1000_reg_read8()` and `_dw1000_reg_write8()`: less code, but
   register layouts in an application.

### Cost

One option in each of the two shells (the Unix probe and the board's,
which is zephyr-redskin's), a banner field, and a test against the
emulation that the registers hold the forced values for the whole run.
The driver's TX-1 workaround read-modify-writes `PMSC_CTRL0` for
`TXCLKS` alone, so a forced `SYSCLKS`/`RXCLKS` survives it, which that
test checks.


## Minor driver findings, deferred

**Status**: deferred. None of these reaches a value the bench measures
or can hang the radio or the host; each is a fix to make when its code
is next touched.

### A frame pending across a reconfiguration, both buffers held

**Problem**: `dw1000_configure()` drops a frame received and not
reported (`_dw1000_rx_configure_drops()`), but not double buffered with
both buffers held, where the status clear leaves the host's buffer's
bits and wipes the newer frame's (`DW1000.md`), nor from inside a
callback. Those frames are reported with the new configuration's
constants: power (the PRF's constant A), the RXPACC adjustment, the
carrier drift.

**Design**: release the two buffers as the overrun recovery does, or
refuse the configure there; the board probe's run-time configure
(`probe_apply()`) expects no refusal but a bad radio's.

**Cost**: a design first.

### Radio combinations checked field by field

**Problem**: `dw1000_radio_is_valid()` checks each field alone. Three
tables of UM 2.12 pair the fields, each differently:

| Table | Pairs | Set |
| :-- | :-- | :-- |
| 6 | PAC against preamble length | 64, 128: 8; 256, 512: 16; 1024: 32; 1536, 2048, 4096: 64 |
| 57 | bit rate against preamble length | 6.8 Mb/s: 64, 128, 256; 850 kb/s: 256, 512, 1024; 110 kb/s: 2048, 4096 |
| 32 | bit rate against preamble length, through DRX_TUNE1b | 110 kb/s: above 1024; 850 kb/s: 128 to 1024; 6.8 Mb/s: 64 to 1024; no value for 850 kb/s with 64 (`AUDIT.md`) |

Tables 6 and 57 are recommendations, not limits. A bad pair fails at
bring-up, not silently.

**Design**: undecided: which table or tables make a refusal. A refusal
also needs `tests/validate/values.c` redesigned: it asserts that the
per-field validate API accepts exactly what `dw1000_radio_is_valid()`
does, field by field.

**Cost**: a table and a lookup at configure, and the validate test.

### The carrier integrator under RXAUTR

**Problem**: under RXAUTR the chip may have re-enabled the receiver
before the pass samples `DRX_CAR_INT`, `DRX_RXPACC_NOSAT` and
`LDE_THRESH`, and whether the carrier loop updates them during a new
preamble is not documented (`DESIGN.md`, the samples' section). The
values reported may then be the next reception's.

**Design**: none without the chip's answer; a bench reading of
`DRX_CAR_INT` sampled during a preamble would settle whether one is
needed.

**Cost**: an hour on the bench first.

### An SPI error channel in the other ports

**Problem**: the OSAL's SPI error hook (`DW1000_SPI_ERROR()`,
`dw1000.h`) is defined by `port/unix` and `port/emulation` only. The
other ports' failed transfers stay unreported, read as zeros.

**Design**: each port that can see a failure defines the two macros in
its `<dw1000/osal.h>`: cf2, ChibiOS, MyNewt, and the nodes' bitters and
Zephyr glue (their owners).

**Cost**: a field and two macros per port.

### The single buffered start's buffer sync

**Problem**: `_dw1000_rx_sync_dblbuff()` runs on every start, single
buffered too, where it has no buffer pointers to align: one
`SYS_STATUS` read per start for nothing, and a longer window between
the start's status read and its enable.

**Design**: skip the sync when double buffering is off, after checking
that no caller relies on its status read there.

**Cost**: one `SYS_STATUS` read less per single buffered start, which
changes the SPI counts tabulated for a reception.

**Kept**: the Pi probe runs single buffered and re-arms with
`dw1000_rx_start()` after every frame (`probe/src/solo.c`, the receive
loop): one start per frame, so the read removed is one per frame on a
thesis path, whose SPI sequence per frame stays as it is.


## Explorer findings off the thesis paths

**Status**: deferred. The bounded exhaustive explorer
(`tests/emulation/explore.c`) finds these at the commit that adds this
entry and after the fixes that followed it; each is listed in its `expected[]` with a replayable sequence
(`EXPLORE_CONFIG=<config> EXPLORE_REPLAY=<sequence>`). None is on a
path the bench uses: the nodes run double buffered, RXAUTR clear,
`rx_keep_on`, event-driven, configured once, with no delayed receive;
the probe's rx role adds RXAUTR; the Pi probe runs single buffered and
re-arms from its callbacks; no host there uses the polled receive API.
Each fix is designed when its path is first used.

| Id | Case | Why off the paths |
| :-- | :-- | :-- |
| W4 | a frame landed during a pass that sends from `rx_ok` is left with the swinging interrupts held (`double-noauto-keep-event-send rx,~good,idle,pass@good#2`, no configure needed) | a send from `rx_ok` after the host's idle or configure while listening |
| L1 | the TRXOFF clear in a late delayed start wipes an unreported frame | a delayed receive |
| W3D | a host's delayed start writes its enable over a timeout that landed during it, then found late its TRXOFF wipes the unreported frame (L1) (`double-noauto-nokeep-event-none rx,~good,rx,rx_dly@fwto#2`) | a delayed receive |
| T1 | single buffered, a response-expected send over an unreported frame: WAIT4RESP's receiver overwrites it | the bench's two-way exchanges have one frame in flight |
| P1 | the polled acknowledgement's release ignores RXRFTO and a host enable when deciding the receiver is up | the polled receive API |
| P3 | `dw1000_rx_clear_status_done()` releases an event the host never read | the polled receive API, an inherent race of its shape |
| P4 | `dw1000_tx_clear_status_done()` after a response leaves the `rx_keep_on` receiver down | the polled API with `rx_keep_on` and RXAUTR |
| R1 | `dw1000_rx_clear_status_done()` writes the receiver reset with the receiver up | the polled receive API |
| W1 | after W1a, a frame received and never reported when a delayed receive (`DW1000_RX_DELAYED`) times out around a landing | a delayed receive (and, in one case, a reconfigure while listening) |
| W2P | a `SYS_STATUS` clear or an HRBPT outside a pass wipes an event landed after the read | the polled receive API |
| E1P | the polled acknowledgement's restore enables over the chip's stale RXFCE record | the polled receive API |
| T1E | a response-expected send started over a receive error or timeout not reported: `WAIT4RESP`'s enable clears it (UM 7.2.17) | not met in the nodes' configuration; the probe sends no response-expected frame |

**Cost**: one design each; the explorer checks the fix by losing its
`expected[]` entry.

### Review findings, deferred

**Status**: deferred. Found by a review of the driver's receive start
and restore; none is pinned by a test yet.

| Id | Where | Case |
| :-- | :-- | :-- |
| RB | `_dw1000_rx_reset_up()` | books `RX_W4R` after a start that recorded and returned without enabling. Not reproduced: the start runs after the TRXOFF and a status read that returns early on `RXFCG`, a receive error or a timeout, and with the receiver off nothing lands after it; every record exit past the reset (a frame due single buffered, an error due under a driver start, both buffers held) needs one of those bits in the start's own read, and an exit before the reset leaves `rx_reset_due` set, which returns first. A record exit added there later would hit `_dw1000_state_rx_expects()`'s assertion (state RX), which the explorer counts as a crash |
| RF | the pass's reported-once guard, double buffered under `RXAUTR` (the probe's rx role) | the window from a frame's end to its pass's clear of `RXPRD`, `RXSFDD` and `RXPHD`: a damaged frame the chip's own re-enable took there reads as `RXFCE` with no detect bit and the pointers on one buffer. The `rx_fce_handled` mark should keep it reported (no enable is written there, so the mark stands as the last enable left it, clear); no test runs it |
| RH | `_dw1000_rx_configure_drops()`, `_dw1000_trxoff_tail()` | the drop passes `ALL_RX` to `_dw1000_trxoff_tail(…, 0)`: the swinging bits are cleared with the group unmasked and raise one spurious interrupt. Only for a reconfigure while listening |
| RI | `probe/port/posix/osal/src/osal.c`, `dw1000_pin()` | a second `dw1000_pin()` before `dw1000_unpin()` saves the one-CPU set of the first, and the unpin restores that set, not the original |
| RJ | `_dw1000_tx_start()`, the `WAIT4RESP` `TXSTRT` | clears `rx_fce_handled` at the write, while the chip's `RXFCE` record stands until that receiver is up: `rx,~bad_fcs,off,tx_resp,pass,~tx_done,pass` reports an `RXFCE` the off had dropped. A regression of the mark; no node trigger: the nodes raise no line there |
| RK | `_dw1000_tx_start()`, a delayed response-expected send | refused as late, it leaves `rx_fce_handled` clear over a standing `RXFCE` record |
| RL | `_dw1000_rx_drop_status()` | clears `RXFCE` without setting `rx_fce_handled`: an overrun during a send can give a second `rx_error` |
| RM | `_dw1000_softreset()` (`dw1000.c`) | does not clear `rx_fce_handled`, whereas the reset clears `SYS_STATUS`. No effect found |
| RN | `_dw1000_rx_start()`, a delayed start | keeps `rx_fce_handled` over a receiver that is up by then. Off the nodes' path: they make no delayed receive |
| RO | `_dw1000_rx_start()`, its own double buffer sync | the sync's toggle means the buffer the start lands on is never tested. Suspected, not reproduced |

## Node-config failures the sampled gate hides

**Status**: found, not designed, unfixed. Met with every landing kept
(`EXPLORE_SAMPLE=1/1`) in `double-noauto-keep-event-none`, `-send` and
`-rxstart`, plain and masked; the gate's 1/32 sample keeps none of
them. Every group below fails the same way on 89dfd64, before the
end of walk completed a send (a017ddc): none comes from that change.

All share one shape. A good frame stands unreported in the host's
buffer, and a receiver up since then (a start over it, or `WAIT4RESP`'s)
takes a damaged frame into the other buffer. Its `RXFCE` is not in
`SYS_STATUS` while the host is on the good frame's buffer. A later
`RXENAB` into that buffer clears it ("a receive error or timeout cleared
and never reported"). Behind a delayed send it stands until the send's
completion, whose pass reports it; the end of walk lets a waiting
delayed send come due (`final_send()`).

At depth 3 (the walk stops there), 10 sequences, each met in all six
configurations unless said:

| Group | Sequences | Replay (`double-noauto-keep-event-none`) | The call that loses it | Node reachability |
| :-- | --: | :-- | :-- | :-- |
| A. host start over the frame | 8 | `rx@good#1,rx,rx@bad_fcs#1` | a host's `dw1000_rx_start()`, immediate or delayed (`rx`, `rx_dly`, also after `spank_send`'s completion): its `RXENAB` | off: the nodes make no host start after setup |
| C. a delayed receive's own pass | 2 (one masked only) | `rx@good#1,rx_dly@time#1,~bad_fcs` | the pass after a delayed start came up over the frame | off: no delayed receive on the nodes |

At depth 4, the `tx_resp,~tx_done` family: a response-expected send
completed, then a call. 73 sequences (each landing in the last call
counted), found when the reordered send opened gaps after `TXSTRT`
and replayed on this tree:

| Group | Sequences | Replay (`double-noauto-keep-event-none`) | Cause | Node reachability |
| :-- | --: | :-- | :-- | :-- |
| E. an error or a timeout standing under `tx_resp` | 69, 15 recognised as T1E | `rx@fwto#1,tx_resp,~tx_done,rx@good#1` | inferred, T1E's: a response-expected send over an error or a timeout not reported; the signature is recognised only when the next call is a send | off: no response-expected send on the nodes |
| F. a good frame standing under `tx_resp` | 4 | `rx@good#1,tx_resp,~tx_done,rx@bad_fcs#1` | `WAIT4RESP`'s receiver takes the damaged frame into the other buffer; then an idle or a host start clears it. A delayed send leaves it to its completion's pass, which reports it; a delayed response-expected send ends as T1E | off, as E |

**Cost**: one design for the shape (what the driver must do before an
`RXENAB` into a buffer it cannot see), then each group's call checked
against it; the depth-3 failures stop a full walk at depth 3.

## A delayed send idles its whole lead

**Status**: designed, not built: it changes the lead every host has
sized, and it needs the bench.

### Problem

A delayed send (`dw1000_tx_extended_sendv()` with
`DW1000_TX_DELAYED_EMBED_TIMESTAMP`, or `DW1000_TX_DELAYED_START`
through any send) idles the receiver first, then writes `TX_FCTRL`,
`TX_BUFFER`, reads `SYS_TIME`, writes `DX_TIME` and the timestamp,
forces the TX clock (`PMSC_CTRL0`, Errata TX-1), clears the transmit
flags, and writes `TXDLYS|TXSTRT`. The transmitter starts at `DX_TIME`
less the preamble and SFD airtime (Ton). The radio is off from the
`TRXOFF` to that start: the whole lead, plus the frame's writes. On the
nodes that is about 200 to 320 µs, past the 100 to 200 µs a long frame
survives (`DW1000.md`, "A long frame sent more than about 100 µs after
a TRXOFF loses its data").

### Design

The immediate send's order, applied to the delayed one: `TX_FCTRL`,
`TX_BUFFER`, the dating read, `DX_TIME`, the timestamp and the transmit
flag clear with the receiver up, then `TRXOFF`, then `TXDLYS|TXSTRT`.

| | Now | Moved |
| :-- | :-- | :-- |
| radio off before the transmitter | the writes before the dating read (4 to 6 accesses, 70 to 100 µs on a Pi) + lead − Ton | lead − Ton − the writes from the dating read to `TXSTRT` (35 µs, the measured residual, + 17 µs for the `TRXOFF`) |
| 128-symbol preamble, Ton | 138.4 µs | 138.4 µs |
| smallest lead accepted | 173.4 µs (Ton + 35 µs) | about 190 µs (one access more) |
| radio off, as a function of the lead | lead − 40 to 70 µs | lead − 190 µs |
| the nodes, off now 200 to 320 µs (a lead of about 250 to 375 µs) | 200 to 320 µs | 60 to 185 µs |

So the radio still idles for the lead's slack over Ton and the host's
writes: under 100 µs only for a lead under about 290 µs, and the 100
to 200 µs edge leaves a lead of at most about 290 to 390 µs. A delayed
send cannot reach the immediate send's single access by design; it can
only shrink the idle to the slack.

Open points, each a reason it is not built:

- `PMSC_CTRL0`'s TX clock force (Errata TX-1) written with the receiver
  up: undocumented. Kept after the `TRXOFF`, it is one access between
  the `TRXOFF` and the `TXSTRT`.
- The lead floor moves by the `TRXOFF` access (about 17 µs on a Pi):
  `dw1000_tx_measure_lead()`, the default leads and the too-late
  counters are sized on the current sequence.
- A late refusal (`HPDWARN`, `TXPUTE`) then comes with the receiver
  already down, as now; the retry writes no second `TRXOFF`.
- Whether a `TXDLYS` start shows the same loss with the same off time:
  not measured.

### Cost

One send path and its tests, the lead measurement and its statistics
checked again, and a bench sweep of the lead against the long-frame
loss.

## Probe findings, deferred

**Status**: found by hunts of the probe, unfixed. B1 is reproduced; the
rest are read, not run.

| Id | Where | Case |
| :-- | :-- | :-- |
| B1 | `dw1000_probe_parse_cdeg()` (`radio.c`) | `"12."` is taken as 12.00 degrees (`--settle-threshold=12.`): no digit is required after the `.`, where `dw1000_probe_parse_power()` and the duration parser refuse it. The value stored is right; the grammars disagree |
| B2 | `dw1000_probe_parse_addr()` (`radio.c`) | `strtol()` base 0: `"010"` is address 0x0008, `" 5"` and `"+5"` are taken. The comment allows any base `strtol()` takes; the README names hex only. Which one is meant is open |
| A1 | `listen_valid()` (`exchange.c`) | a listen before REPORT is checked against `report_delay_us`, while a single-sided CIR run waits `report_delay_cir_us` (`report_delay_of()`): a listen fitting the longer pause is refused. Suspected |
| A2 | the REARM line's p99 (`capture.c`) | rank `n * 99 / 100`, zero-based: for 100 samples the largest, where nearest-rank p99 is the 99th. Suspected |
| A3 | `op_turnaround()` (`spitime.c`), double buffered | its clean-up pass can report a second frame, which runs `spt_lat_rx_hook()` again, overwriting `t0`, `armed` and `rc` and making a second extended send nothing takes back. One pass reports at most one frame; the second needs a frame landed after the sample pass's `RXENAB`. Suspected |
| A4 | `tests/probe/exchange.c` | the twr roles run single buffered in every step but `step_init_cir_dblbuff`, while the Unix probe defaults to double buffering. The stub hands a queued frame over only at a host's `RX_CONFIG`, which a double buffered receiver kept up never writes: such steps need a delivery by time |

**Cost**: B1, one check and a table row; B2, the user's choice, then
the parse or the README; A1 to A3, a step each to reproduce first; A4,
a timed delivery in the stub, then the twr steps run both ways.
