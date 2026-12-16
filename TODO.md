# Designs not built yet

Each entry is a change that is designed and not made: the problem it
fixes, the design, what it costs, and its status. `INVESTIGATE.md`
holds questions about the chip and the bench, still to be answered;
this file holds code still to be written. An entry leaves this file
when it is built (the code and its documents then say what it does) or
when it is dropped.


## The probe tests on virtual time

**Status**: an idea, deferred until the suite's wall time hurts, or a
load failure needs more than a longer wait.

**Idea**: run the roles under test on `port/emulation/sim`, whose clock
moves only when nothing can run: a test-only probe OSAL whose
`dw1000_now()`, `dw1000_sleep()` and `dw1000_wait()` drive the sim, the
tests' medium threads as its air ops. The two-node tests (`twr init`
with `twr resp`, `seq send` with `seq receive`) also need the roles to
take turns, the clock moving only when both wait: the sim allows no
thread of its own.

**Fixes**: the load failures below, a failure that replays exactly, and
no real milliseconds waited. The live runs stay: they are where the
interrupt thread races the role, and where `dsend --cpu` burns host time.


## Probe test steps on 20 ms frame timeouts fail under host load

**Status**: found, unfixed.

**Problem**: some steps rest on host waits of 20 ms (frame timeouts); a
loaded host stalls the role or the test's medium thread past one, and
the step fails on a timing it does not test. Which waits, and which one
each failure missed, is not known.

| Host | Runs | Failed |
| :-- | --: | :-- |
| heavy load | 8 | 1: `exchange.c`, "a tx run behind its slots still samples" (more than the two `TEMP` lines wanted) |
| a full `make tests` beside it, load 5, 2026-12-16 | 4 | 2: `exchange_cir`'s "initiator: --len pads POLL and FINAL" (`attempted=2 ok=1`, a RESPONSE missing) with seq's "sender: the receiver never on" (`L alone: 19 sent, 20 lines`); the exchange test's alarm |

**Design**: a rerun loop under load that stops at the first failure
and keeps its log; the list of the steps whose verdict rests on a host
wait below 100 ms; each listed wait the step does not test lengthened
in the test's own parameters, as the POLL budgets are. The full answer
is "The probe tests on virtual time", above.

**Cost**: hours of a loaded host, an audit of `tests/probe/exchange.c`
and `seq.c`, a parameter per step.


## Fewer and cheaper SPI accesses per frame on Zephyr

**Status**: designed, not built.

**Problem**: on an nRF52840-MDK (Zephyr 4.4, SPIM3 at 16 MHz) a received
frame costs 22 to 23 register accesses, about 1 ms of SPI
(`DW1000_WITH_PROFILING_SPI`): 12 in the driver's pass, 11 in redskin's
callback; a send 10 to 11. One 5-octet `DEV_ID` read (mean of 1000, ns):

| Build | Setup | Transfer | Wake-up | Access |
|-------|-------|----------|---------|--------|
| -Os   | 8 530 | 12 069   | 20 101  | 40 701 |
| -O2   | 7 295 | 10 000   | 14 001  | 31 296 |

Setup runs from `spi_transceive()` to the first `nrfx_spim_xfer()`,
transfer to the last SPIM interrupt, wake-up from it to the caller,
through the `spi_context` semaphore. The bus is busy about 3 µs of the
transfer; the wake-up is a third to half of the access. Zephyr 4.5's
SPIM driver adds about 5 µs of setup.

**Design**: two halves, either worth it alone.

1. **Port: a polled path.** An access of at most
   `CONFIG_DW1000_SPI_ONE_BUFFER_MAX` octets takes the bus lock, starts
   the SPIM and spins on its END event; frame data keeps
   `spi_transceive()`.

   ```text
   now:    setup ─▸ xfer ─▸ irq ─▸ k_sem_give ─▸ switch ─▸ caller
   polled: setup ─▸ xfer ─▸ spin on END ─────────────────▸ caller
   ```

   Saves the wake-up, 0.3 to 0.45 ms a frame. Costs Nordic-only code
   against Zephyr's internals (bus lock, chip select, SPIM instance),
   which 4.5 rewrote, and a 10 to 12 µs spin. The legacy SPI
   controller is a cheaper first step: a devicetree change, 926 µs a
   frame against 1000 on SPIM3.

2. **Driver: fewer accesses**, one header for the octets of one file.
   To rank on a trace of a real pass: fields of one file read apart in
   the pass and again in the callback (`RX_FINFO`, `RX_TIME`, the
   diagnostics), kept for `dw1000_rx_get_info()` and its siblings;
   `SYS_STATUS` read twice in a row at a double-buffered pass's start;
   values the configuration fixes (`DRX_CONF`, `LDE_IF`) cached at
   configure.

**Cost**: half 1, a port change measured on the bench; half 2, a list
of a real pass's accesses first (the profile counts, it does not name),
then each merge checked against the model's `tests/spi-trace.sh`.


## Minor driver findings, deferred

**Status**: deferred. None reaches a value the bench measures or can
hang the radio or the host; each is fixed when its code is next touched.

### A frame pending across a reconfiguration, both buffers held

**Problem**: `dw1000_configure()` drops a received, unreported frame
(`_dw1000_rx_configure_drops()`), but not double buffered with both
buffers held (the status clear wipes the newer frame's bits,
`DW1000.md`), nor from inside a callback: those frames are reported
with the new configuration's constants (power, RXPACC adjustment,
carrier drift).

**Design**: release both buffers as the overrun recovery does, or
refuse the configure there; the board probe's `probe_apply()` expects
no refusal but a bad radio's. **Cost**: a design first.

### Radio combinations checked field by field

**Problem**: `dw1000_radio_is_valid()` checks each field alone, where
three tables of UM 2.12 pair them:

| Table | Pairs | Set |
| :-- | :-- | :-- |
| 6 | PAC, preamble length | 64, 128: 8; 256, 512: 16; 1024: 32; 1536 to 4096: 64 |
| 57 | bit rate, preamble length | 6.8 Mb/s: 64 to 256; 850 kb/s: 256 to 1024; 110 kb/s: 2048, 4096 |
| 32 | bit rate, preamble length (DRX_TUNE1b) | 110 kb/s: above 1024; 850 kb/s: 128 to 1024; 6.8 Mb/s: 64 to 1024; none for 850 kb/s at 64 (`AUDIT.md`) |

Tables 6 and 57 recommend, they do not limit; a bad pair fails at
bring-up, not silently.

**Design**: undecided: which tables refuse. A refusal also redesigns
`tests/validate/values.c`, which asserts the per-field API accepts
exactly what `dw1000_radio_is_valid()` does. **Cost**: a table, a
lookup at configure, the validate test.

### The carrier integrator under RXAUTR

**Problem**: under RXAUTR the chip may re-enable the receiver before
the pass samples `DRX_CAR_INT`, `DRX_RXPACC_NOSAT` and `LDE_THRESH`;
whether a new preamble updates them is not documented (`DESIGN.md`,
the samples). They may be the next reception's.

**Design**: none without the chip's answer. **Cost**: an hour on the
bench, reading `DRX_CAR_INT` during a preamble.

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

**Status**: deferred; each is designed when its path is first used.
The explorer (`tests/emulation/explore.c`) lists each in `expected[]`,
replayable with `EXPLORE_CONFIG=<config> EXPLORE_REPLAY=<sequence>`.
The bench's paths: the nodes double buffered, RXAUTR clear,
`rx_keep_on`, event-driven, configured once, no delayed receive; the
probe's rx role with RXAUTR; the Pi probe single buffered, re-armed
from its callbacks; no polled receive API anywhere.

| Id | Case | Off the paths because |
| :-- | :-- | :-- |
| W4 | a frame landed during a pass that sends from `rx_ok` is left with the swinging interrupts held (`double-noauto-keep-event-send rx,~good,idle,pass@good#2`) | a send from `rx_ok` after an idle or a configure while listening |
| L1 | the TRXOFF clear of a late delayed start wipes an unreported frame | delayed receive |
| W3D | a delayed start's enable over a timeout landed during it; found late, its TRXOFF wipes the frame (L1) (`double-noauto-nokeep-event-none rx,~good,rx,rx_dly@fwto#2`) | delayed receive |
| T1 | single buffered, a response-expected send over an unreported frame: WAIT4RESP's receiver overwrites it | one frame in flight on the bench |
| P1 | the polled acknowledgement's release ignores RXRFTO and a host enable when deciding the receiver is up | polled API |
| P3 | `dw1000_rx_clear_status_done()` releases an event never read | polled API, a race of its shape |
| P4 | `dw1000_tx_clear_status_done()` after a response leaves the `rx_keep_on` receiver down | polled API with `rx_keep_on` and RXAUTR |
| R1 | `dw1000_rx_clear_status_done()` writes the receiver reset with the receiver up | polled API |
| W1 | after W1a, a frame never reported when a delayed receive times out around a landing | delayed receive (once, a reconfigure while listening) |
| W2P | a `SYS_STATUS` clear or an HRBPT outside a pass wipes an event landed after the read | polled API |
| E1P | the polled acknowledgement's restore enables over the stale RXFCE record | polled API |
| T1E | a response-expected send over an unreported receive error or timeout: `WAIT4RESP`'s enable clears it (UM 7.2.17) | no response-expected frame on the nodes or the probe |

**Cost**: one design each; the fix loses its `expected[]` entry.

### Review findings, deferred

Found by a review of the receive start and restore; none pinned by a
test.

| Id | Where | Case |
| :-- | :-- | :-- |
| RB | `_dw1000_rx_reset_up()` | books `RX_W4R` after a start that recorded and returned without enabling. Not reproduced: every record exit past the reset needs `RXFCG`, an error or a timeout in the start's own read, which returns first, and an exit before the reset leaves `rx_reset_due` set. One added later would trip `_dw1000_state_rx_expects()` (state RX) |
| RF | the pass's reported-once guard, double buffered under `RXAUTR` (the probe's rx role) | a damaged frame the chip's re-enable took between a frame's end and its pass's clear of `RXPRD`, `RXSFDD`, `RXPHD` reads as a bare `RXFCE`; the `rx_fce_handled` mark, clear there, should keep it reported. No test runs it |
| RH | `_dw1000_rx_configure_drops()`, `_dw1000_trxoff_tail()` | `ALL_RX` passed with mask 0: the swinging bits cleared unmasked raise one spurious interrupt. A reconfigure while listening only |
| RJ | `_dw1000_tx_start()`, `WAIT4RESP`'s `TXSTRT` | clears `rx_fce_handled` while the chip's `RXFCE` record stands: `rx,~bad_fcs,off,tx_resp,pass,~tx_done,pass` reports an `RXFCE` the off had dropped. No node trigger |
| RK | `_dw1000_tx_start()`, a delayed response-expected send | refused late, leaves `rx_fce_handled` clear over a standing `RXFCE` |
| RL | `_dw1000_rx_drop_status()` | clears `RXFCE` without setting `rx_fce_handled`: an overrun during a send can give a second `rx_error` |
| RN | `_dw1000_rx_start()`, a delayed start | keeps `rx_fce_handled` over a receiver up by then. No delayed receive on the nodes |
| RO | `_dw1000_rx_start()`, its double buffer sync | the toggle leaves the buffer the start lands on untested. Suspected |


## Node-config failures the sampled gate hides

**Status**: found, not designed. Met with every landing kept
(`EXPLORE_SAMPLE=1/1`) in `double-noauto-keep-event-none`, `-send` and
`-rxstart`, plain and masked; the gate's 1/32 sample keeps none. Each
fails the same on 89dfd64, before a017ddc: none comes from that change.

**Shape**: a good frame stands unreported in the host's buffer; a
receiver up since (a start, or `WAIT4RESP`'s) takes a damaged frame
into the other buffer, whose `RXFCE` is not in `SYS_STATUS` while the
host is on the good one; a later `RXENAB` into that buffer clears it,
never reported. Behind a delayed send it stands until the completion's
pass reports it (the walk's `final_send()`).

| Group | Depth | Seqs | Replay (`double-noauto-keep-event-none`) | Loses it | On the nodes |
| :-- | --: | --: | :-- | :-- | :-- |
| A. host start over the frame | 3 | 8 | `rx@good#1,rx,rx@bad_fcs#1` | a host's `dw1000_rx_start()`, immediate or delayed (also after `spank_send`'s completion): its `RXENAB` | no host start after setup |
| C. a delayed receive's own pass | 3 | 2 (1 masked only) | `rx@good#1,rx_dly@time#1,~bad_fcs` | the pass after a delayed start came up over the frame | no delayed receive |
| E. error or timeout under `tx_resp` | 4 | 69 | `rx@fwto#1,tx_resp,~tx_done,rx@good#1` | T1E's cause (15 recognised as T1E, when the next call is a send) | no response-expected send |
| F. good frame under `tx_resp` | 4 | 4 | `rx@good#1,tx_resp,~tx_done,rx@bad_fcs#1` | `WAIT4RESP`'s receiver takes the damaged frame, then an idle or a host start clears it | as E |

**Cost**: one design for the shape (what the driver does before an
`RXENAB` into a buffer it cannot see), each group checked against it;
the depth-3 failures stop a full walk.


## A delayed send idles its whole lead

**Status**: designed, not built: it changes the lead every host has
sized, and needs the bench.

**Problem**: a delayed send idles the receiver, then writes
`TX_FCTRL`, `TX_BUFFER`, reads `SYS_TIME`, writes `DX_TIME` and the
timestamp, forces the TX clock (Errata TX-1), clears the transmit flags
and writes `TXDLYS|TXSTRT`. The radio is off from the `TRXOFF` to the
transmitter's start at `DX_TIME` less Ton (preamble and SFD): on the
nodes 200 to 320 µs, past the 100 to 200 µs a long frame survives
(`DW1000.md`, "A long frame sent more than about 100 µs after a TRXOFF
loses its data").

**Design**: the immediate send's order: the writes, the dating read,
`DX_TIME`, the timestamp and the flag clear with the receiver up, then
`TRXOFF`, then `TXDLYS|TXSTRT`.

| | Now | Moved |
| :-- | :-- | :-- |
| radio off | lead − Ton + the writes before the dating read (70 to 100 µs on a Pi) | lead − Ton − the writes after it (35 µs) − the `TRXOFF` (17 µs) |
| smallest lead (Ton 138.4 µs at 128 symbols) | 173.4 µs | about 190 µs |
| off, as a function of the lead | lead − 40 to 70 µs | lead − 190 µs |
| the nodes (lead about 250 to 375 µs) | 200 to 320 µs | 60 to 185 µs |

Off under 100 µs only for a lead under about 290 µs, under 200 µs for
one under about 390 µs: the slack over Ton and the writes stays.

Open points, each a reason it is not built:

- The TX-1 clock force written with the receiver up is undocumented;
  kept after the `TRXOFF`, it is one access more before `TXSTRT`.
- The lead floor moves by the `TRXOFF` (about 17 µs on a Pi):
  `dw1000_tx_measure_lead()`, the default leads and the too-late
  counters are sized on today's sequence.
- A late refusal comes with the receiver down, as now; the retry
  writes no second `TRXOFF`.
- Whether a `TXDLYS` start loses the same with the same off time: not
  measured.

**Cost**: one send path and its tests, the lead measurement checked
again, a bench sweep of the lead against the long-frame loss.
