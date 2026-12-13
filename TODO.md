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


## Forced clocks and RF blocks in the rxoffstep role

**Status**: designed, not built; deferred. Which layer holds the
register writes is the open decision.

### Problem

The receiver-off step is a property of each chip (0.003 to 2.6 ppm over
nine senders). Whether it comes from the receive clock tree, the system
clock's source, or the analogue blocks a frame powers up is not known.
The Ruby delayed-send harness can hold each of them on for a whole run,
the idle included; the probe cannot, so it cannot reproduce those runs.

### Design

An rxoffstep sender option, `--force=sys,rx,pll,ldo`, written once before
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


## A host's TXFRS unmask made during a woken send

**Status**: designed, not built.

### Problem

`_dw1000_tx_wake()` unmasks TXFRS for a send whose completion owes a
pass (a receiver restart under `rx_keep_on`, a start recorded over the
send, a double buffered WAIT4RESP), and records it in `dw->tx_wake`.
The completion masks TXFRS again (`_dw1000_tx_wake_release()`). A host
that unmasks TXFRS itself (`dw1000_interrupt()`) while that send is
pending loses its unmask at the completion: the driver's copy and the
chip's SYS_MASK both drop MTXFRS, and a host waiting for its next
`tx_done` interrupt waits for good. An unmask made before the send is
kept: `_dw1000_tx_wake()` does not arm over it (pinned by the step "TXFRS
unmasked for an owed restart is masked again", `tests/emulation/timing.c`).

| Host unmasks TXFRS              | After the completion |
|---------------------------------|----------------------|
| before the send                 | unmasked (kept)      |
| while the woken send is pending | masked (lost)        |

### Design

`dw1000_interrupt()` clears `dw->tx_wake` when its bitmask holds MTXFRS,
enable or not: the host's word on TXFRS replaces the driver's loan, and
the release then has nothing to put back. A host masking TXFRS during
the send masks the wake as well, which is what it asked for.

### Cost

One test and one flag clear in `dw1000_interrupt()`; no SPI. Risk: a
host that masks TXFRS during a woken send loses the pass the wake was
for, and the receiver restart it owed waits for the next pass.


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
| E4 | a host `dw1000_rx_start()` that takes over a response-expected send's completion no pass has taken enables over a bad-FCS error landed beside it, never reported (`double-noauto-keep-event-none off,tx_resp,~tx_done,rx@bad_fcs#1`, found by `explore-deep`; not in `expected[]`). The send's hold of the swinging group stands over `WAIT4RESP`'s receiver until the completion's pass, and the start's takeover (`_dw1000_tx_release()`) does not lift it, so `RXFCE` reads masked; `dw1000_configure()` lifts it for a standing CRC error | needs a response-expected send and a host start before its completion's pass; not checked against the nodes' sequences |
| W3D | a host's delayed start writes its enable over a timeout that landed during it, then found late its TRXOFF wipes the unreported frame (L1) (`double-noauto-nokeep-event-none rx,~good,rx,rx_dly@fwto#2`) | a delayed receive |
| T1 | single buffered, a response-expected send over an unreported frame: WAIT4RESP's receiver overwrites it | the bench's two-way exchanges have one frame in flight |
| O1 | `dw1000_txrx_off()` with both buffers held leaves `RXFCG` standing (the clear does not take, `DW1000.md`) | no double buffered host stops the receiver with both held |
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
and restore; none is reproduced by a test yet.

| Id | Where | Case |
| :-- | :-- | :-- |
| RB | `_dw1000_rx_reset_up()` | books `RX_W4R` after a start that recorded and returned without enabling |
| RC | the pass's hold after a CRC error, `_dw1000_rx_irq_holdable()` | the swinging group's hold decided over an `RXFCE` the pass has just handled |
| RD | `_dw1000_rx_down()`, `_dw1000_trxoff_tail()` | two more status reads per error pass, and `rx_exposed` stays 1 |
| RE | the `RX_W4R` branch of the good-frame pass, `_dw1000_trxoff_tail()` | `rx_off_status` is not read when `rx_irq_held` is set already (`WAIT4RESP`, double buffered) |
| RF | the pass's reported-once guard, double buffered under `RXAUTR` (the probe's rx role) | the window from a frame's end to its pass's clear of `RXPRD`, `RXSFDD` and `RXPHD`: a damaged frame the chip's own re-enable took there reads as `RXFCE` with no detect bit and the pointers on one buffer. The `rx_fce_handled` mark should keep it reported (no enable is written there, so the mark stands as the last enable left it, clear); no test runs it |
| RG | `_dw1000_rx_error_due()` | it still judges `RXFCE` by its detect bits alone: a driver start (a restore, the reconcile) enables over an `RXFCE` with no detect bit that was never reported (the early-enable window of the pass), and it is lost. A fix reads `rx_fce_handled` there too |
| RH | `_dw1000_rx_configure_drops()`, `_dw1000_trxoff_tail()` | the drop passes `ALL_RX` to `_dw1000_trxoff_tail(…, 0)`: the swinging bits are cleared with the group unmasked and raise one spurious interrupt. Only for a reconfigure while listening |
| RI | `probe/port/posix/osal/src/osal.c`, `dw1000_pin()` | a second `dw1000_pin()` before `dw1000_unpin()` saves the one-CPU set of the first, and the unpin restores that set, not the original |

## A CRC error behind a frame standing over Spank's send

**Status**: deferred, found by the explorer with every landing kept
(`EXPLORE_SAMPLE=1/1`); on the nodes' path (double buffered, RXAUTR
clear, `rx_keep_on`, event-driven, Spank's idle, acknowledgement and
send).

**Problem**: `double-noauto-keep-event-none
rx@good#1,spank_send@bad_fcs#2,~tx_done,pass` ends "a receive error or
timeout cleared and never reported". Frame A stands unreported; the
acknowledgement's restore enables over it (`rx_live_kept`), and a
damaged frame lands in the other buffer; the send takes the receiver
down. The completion's pass reports A and toggles onto the damaged
frame's buffer (`RXFCE`, no detect bit, the pointers on one buffer);
its reconcile's `RXENAB` then clears that `RXFCE`, never reported. The
early enable is skipped over a start written since the frame
(`enabled_over`) only with the receiver still booked up, and a send
lies between here. Read from the SPI trace of the replay; not yet
reproduced in `dblbuff.c`. At depth 2 the same landing ends the walk
with the send still on the air ("standing, never reported"), which
stops a full walk of the configuration there.

**Design**: to be made; the detect bits the pass spares on its
`enabled_over` path, or the `rx_fce_handled` mark, extended to the
pass beside a completion.

**Cost**: a design first.
