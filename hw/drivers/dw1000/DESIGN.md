# Inside the driver core

How `hw/drivers/dw1000` is put together, and why it behaves the way it
does where that is a choice rather than the manual's instruction. For
using the driver, read [`../../../README.md`](../../../README.md); for
the traps an application falls into, [`README.md`](README.md); for the
repository-wide shape (the port contract, the build, the checks),
[`../../../DESIGN.md`](../../../DESIGN.md).

The audit against the User Manual and the Errata, which is where every
register value was checked and where the open questions live, is
[`../../../AUDIT.md`](../../../AUDIT.md), and the chip's established
behaviour, graded by source, is [`../../../DW1000.md`](../../../DW1000.md).
This file repeats neither.

## The sources

| Source              | Holds                                        |
| ------------------- | -------------------------------------------- |
| `dw1000.c`          | registers, tables, bring-up, frame read-out  |
| `dw1000_txrx.c`     | the transceiver: state, events, start, stop  |
| `dw1000_send.c`     | the transmit entry points and their checks   |
| `dw1000_format.c`   | the lead and latency lines, kept out of the  |
|                     | send code so that sending needs no `stdio.h` |
| `dw1000_lead.c`     | a delayed send's lead, measured on the host  |
| `dw1000_validate.c` | human radio values to encoded fields         |
| `dw1000_state.c`    | reading the radio back off the chip          |

Neither `dw1000.c` nor `dw1000_txrx.c` calls into `dw1000_send.c`,
which is what lets a receive-only application leave the latter out. `dw1000_state.c` is not
part of `DW1000_SOURCES` at all: reading the configuration back is
diagnostic, and it is the only source here that formats strings, so an
image that does not want them does not carry them. `dw1000_lead.c` is
not part of it either: it calls the send functions and nothing calls
it, so it is named by the host that measures its lead.

`dw1000_validate.c` *is* part of `DW1000_SOURCES`, and the reason it is
a separate list anyway is that a receive-only consumer takes
`DW1000_SOURCES_CORE` and has to name it. It validates one field at a
time and deliberately does not check combinations: `dw1000_configure()`
already refuses an inconsistent radio, and re-stating those rules in a
caller is how two copies come to disagree: a hand-written check ends
up accepting preamble codes the driver rejects and rejecting ones it
accepts.

Inside `dw1000.c` the layout is conventional: local definitions, then
the tables, then the static helpers, then the exported functions. The
`_dw1000_` prefix marks what is internal. A handful of `dw1000_rx_*`
functions live among the helpers because the overrun recovery needs
them; only those declared in a header are API. `dw1000_txrx.c` holds
what drives the transceiver (the interrupt mask, the event pass, the
transmit primitives, the receiver start), and shares with `dw1000.c`
only what `dw1000.h` declares as internal.

## The tables are the expensive part

Most of `dw1000.c` above the function bodies is tuning tables indexed by
channel, PRF, bitrate or PAC size, each carrying the User Manual table
number it was transcribed from. They are the reason the core is worth
sharing across hosts, and the reason every value in them is cited: a
disagreement between the code and the chip is then settled by reading
the manual rather than by experiment.

Two properties follow, and both are load-bearing:

**An out-of-range radio value would be an out-of-range read.** Because
the configuration indexes tables, a bad channel number is not merely a
wrong setting; it is a read past the end of an array. So
`dw1000_radio_is_valid()` runs inside `dw1000_configure()` in every
build, not under an assert, and `dw1000_configure()` returns `-1`
without touching the chip. This is the one validation the driver cannot
delegate to the caller.

**Channel 5 carries the current manual's values, not 2.12's.**
`RF_TXCTRL` and `TC_PGDELAY` changed between manual revisions and the
vendor driver kept the old ones. Taking the new values obliges an
antenna-delay re-calibration for anyone who calibrated against the old
ones, which is recorded in AUDIT.md rather than here.

## Bring-up, and the order that matters

`dw1000_initialise()` follows UM table 4. The steps whose order is not
obvious:

- SPI runs below 3 MHz until the PLL is up, then fast. The port supplies
  both speeds; the driver switches between them.
- The LDE microcode load needs the clocks forced, and `LDECLK` must be
  released afterwards (table 4 step L-3). Leaving it forced is one of
  the vendor's defects listed in AUDIT.md.
- The OTP read comes early, while the clocks still run at the crystal
  rate, which is what makes it safe: it yields the chip and lot IDs, the
  reference voltage and temperature, the crystal trim and the LDO tune.
  The antenna delays are not in it: those come from the
  configuration, written near the end of the sequence.
- The crystal trim takes the OTP value first, a configuration override
  second, and `0x10` only as a fallback.
- `DIS_STXP` is set here, turning smart transmit power off, because it
  perturbs the ranging bias correction.

`dw1000_initialise()` returns `-1` and leaves the chip untouched when
the device ID is not a DW1000, and it refuses `cfg->dblbuff` with no
`rx_error` callback before it issues any SPI traffic at all. Rejecting
early is deliberate: a half-configured radio that reports success is the
failure mode worth spending a check on.

The interrupt mask is then derived from the callbacks the configuration
carries, one bit per callback, plus `MRXOVRR` when `dblbuff` is set.
That last one is conditioned on the flag rather than on a callback,
which is the single exception in that block, and it exists because
`RXOVRR` is absent from `ALL_RX_ERR`: a double-buffered host that does
not unmask it stays in the errored state of UM §4.3.5 instead of
recovering.

## `dw1000_process_events()` is the only place events become callbacks

It reads `SYS_STATUS`, dispatches, and clears. Three rules govern it.

**It clears the status bits it reports on, and no others.** A bit it
does not handle stays set, the IRQ line stays asserted, and the host
spins. That is why the guide tells an application not to unmask bits the
function does not handle, and it is a property of the masked-clear
approach rather than an oversight: clearing the whole word would drop
events the host has not been told about.

**It returns whether anything was handled, not whether the status word
was non-zero.** An overrun is handled, reported through `rx_error`, and
stripped from the status, and the call still returns `true`, so a host
driving its interrupt acknowledgement off the return value gets the
overrun case right.

**It performs SPI transfers, so it cannot run in an interrupt handler.**
The IRQ line only says there is something to do; the work happens on a
thread or in a loop. `dw1000_pending_interrupt()` exists so a host can
poll the line instead, which is also the Errata IRQ-1 workaround.

The good-frame path is where the double-buffer difference lives. Single
buffered, the receiver is off when `rx_ok` runs. Double buffered, the
function writes `RXENAB` *before* calling `rx_ok`, so the next frame
lands in the other buffer while this one is read out, and toggles the
host-side buffer pointer as soon as the callback returns.

That ordering is a policy choice, and the vendor made the opposite one:
it reads the frame, the timestamps and the diagnostics into its own
buffers inside the ISR, toggles `HRBPT`, then calls the user. Ours calls
the user first and expects the callback to read the frame. Both are
internally consistent; ours avoids a copy and a fixed-size buffer inside
the driver, at the cost of the two obligations the guide states.

Two naming rules meet here, and the boundary between them is the
register map. **Register and field names are the manual's**, spelled as
it spells them and never adjusted to fit anything here: the bit that
selects this mode is `DIS_DRXB`, the pointers are `HSRBP` and `ICRBP`,
the toggle is `HRBPT`, and the overrun is `RXOVRR`. **Everything the
driver names itself uses one spelling**, `dblbuff`, with two `f`s,
after the `dw1000_config_t` field: the flag
(`DW1000_RX_NO_DBLBUFF_SYNC`), the internals
(`_dw1000_rx_sync_dblbuff()`), the emulation model's own field and
helpers, and the test (`tests/emulation/dblbuff.c`). So `DBLBUFF`
appears in `include/dw1000/dw1000_reg.h` exactly once, in
`DW1000_MSK_SYS_STATUS_ALL_DBLBUFF`, which is this driver's aggregate
over two manual-named bits (`RXDFR | RXFCG`) and takes the house
spelling because the manual names no such group.

### The flags that are not the buffer's

With `HSRBP == ICRBP` the swinging status bits read as the chip's
record of its last reception, not as the host's buffer's latch: no
status write clears them, the next receiver enable does, and the
receive registers meanwhile select the host's buffer (`DW1000.md`,
"With the buffer pointers aligned"). A frame read out with the
receiver off is followed by exactly that state, and the pass after it
would report the previous frame again. `dw1000_process_events()`
therefore takes `RXFCG` with the pointers aligned and none of
`RXPRD|RXSFDD|RXPHD` set as stale: it strips the bits from the word it
works on, reports nothing, toggles nothing, and lets the enable that
ends the pass reset them. Measured, not read (24 of 24 duplicates over
96 runs had that shape, and 0 of 48 runs duplicate with the check), and
reproduced in `port/emulation`, which shows the chip's flags with
the pointers aligned: `tests/emulation/dblbuff.c`,
`step_stale_frame_told_apart`, where the pass over a send on the air
reads the frame out, toggles, and the completion's pass finds that word
and reports nothing.

### The swinging group is masked while the receiver is down

A buffer the host toggles off with `RXDFR|RXFCG|LDEDONE` set keeps them
until a receiver enable into it, and holds the line up once the host is
back on it with the receiver off (`DW1000.md`, "A released buffer keeps
its swinging status bits past the toggle"). The pass that re-enables the
receiver before its read-out leaves a buffer that way, and
`dw1000_txrx_off()` over the next frame, or a pass that ends with the
receiver down, toggles the host back onto it. A send's completion then
raises no edge. No status write is known to clear the bits there, so the
driver masks them: `dw->rx_irq_held` set, `_dw1000_irq_mask_write()`
leaves `MRXDFR|MRXFCG|MRXFCE|MLDEDONE` out of the `SYS_MASK` it writes,
`dw->sys_mask` keeping the whole mask. Nothing raises them with the
receiver off.

| Where                                             | `rx_irq_held` | SPI cost                      |
| :------------------------------------------------ | :------------ | :---------------------------- |
| `_dw1000_txrx_off()`, its mask restore            | set, unless it was clear and a kept `RXFCG` (not the chip's stale record) or `RXFCE` (not the chip's record of one handled, `_dw1000_rx_fce_record()`) stands | one `SYS_STATUS` read, if clear and the receive events are kept |
| an immediate send's idle written with its `TXSTRT` (`_dw1000_tx_start_off()`), after the `TXSTRT` | as `_dw1000_txrx_off()` | one `SYS_STATUS` read, if clear; one `SYS_MASK` write, the transmit wake folded in |
| a good frame's toggle, both buffers held on entry, receiver not re-enabled | cleared, if the buffer reached shows a frame | one `SYS_STATUS` read, one `SYS_MASK` write |
| a good frame's clear, receiver not re-enabled     | set           | none                          |
| a good frame's clear, receiver re-enabled         | cleared       | none                          |
| receive status dropped over a send in flight      | set           | none                          |
| `_dw1000_rx_start()`, after `RXENAB`              | cleared       | one `SYS_MASK` write, if set  |
| `_dw1000_rx_start()` of the driver's own (a restore, the reconcile), over an `RXFCE` never reported (`_dw1000_rx_fce_unreported()`) | cleared, no `RXENAB` | one `SYS_MASK` write, if set |
| `_dw1000_rx_start()` of the driver's own, over a good frame not reported with a start written over it since (`rx_live_kept`), the pointers apart | cleared, no `RXENAB` | one `SYS_MASK` write, if set |
| end of the pass, state `RX_W4R`                   | cleared       | one `SYS_MASK` write, if set  |
| `dw1000_tx_clear_status_done()`, state `RX_W4R`   | cleared       | one `SYS_MASK` write, if set  |
| a completion a start or a send takes over (`_dw1000_tx_release()`), state `RX_W4R` | cleared | one `SYS_MASK` write, if set, shared with the transmit wake's release |
| a delayed send refused as too late                | set, unless it was clear and a kept `RXFCG` (not the chip's stale record) or `RXFCE` (not the chip's record of one handled, `_dw1000_rx_fce_record()`) stands | one `SYS_STATUS` read, if clear; one `SYS_MASK` write, if set here and no transmit wake is released |

The unmask follows the enable, which is what drops the bits; a frame
already in raises the line at the write (UM §7.2.16). One case unmasks
before the chip's enable and may raise one edge with nothing to report:
a delayed receive, until `DX_TIME`.

A send does not touch `rx_irq_held`. The receiver `WAIT4RESP` puts up is
the chip's own enable, and the group comes back where the driver takes
the send's completion: the end of that pass,
`dw1000_tx_clear_status_done()`, or a start or a send that takes the
completion over (`_dw1000_tx_release()`). A pass run over the send holds the
group again, so the completion's pass has to run. With `MTXFRS` masked
no interrupt would run it, so an accepted response-expected send unmasks
`TXFRS` for itself (`_dw1000_tx_wake_response()`, the transmit wake
mask), one `SYS_MASK` write at the send and one at its completion. A
send that is refused as too late or found dropped puts no receiver up
and leaves the group held; refused as too late, not over a frame or a
CRC error standing unreported, whose pass is due.

Single buffered, the same pass is owed where a UM 4.1.6 reset is put
off (`rx_reset_due`, a receive error or timeout handled over a send) and
a response-expected send then brings the receiver up through
`WAIT4RESP`, without `dw1000_rx_start()`, which applies it. The
completion's pass applies it instead, through the same transmit wake
mask:

| The reset is owed                                | `TXFRS` unmasked by                      |
| :----------------------------------------------- | :--------------------------------------- |
| over the response-expected send itself           | `_dw1000_rx_down()`                      |
| over an earlier send, as this one is accepted    | `_dw1000_tx_wake_response()`             |

The pass reads `SYS_STATUS` once more before it applies the reset: a
frame, an error or a timeout the receiver stopped on after the pass's
first read would otherwise have the `TRXOFF` and the enable written over
it. The reset then stays owed to the next start, and the next pass
reports what landed. `dw1000_tx_clear_status_done()` makes the same test,
and a second one once its `TRXOFF` is written (`_dw1000_rx_reset_up()`):
what lands between its read and the `TRXOFF` is left to the host, the
receiver off and the state IDLE.

Tests: `tests/emulation/timing.c`, `step_off_onto_released_buffer`,
`step_response_after_off`, `step_response_after_frame_over_send`,
`step_response_after_error_over_send`, `step_refused_w4r_send_line`,
`step_dropped_w4r_send_line`,
`step_response_after_polled_completion`,
`step_owed_reset_from_plain_send_wakes_w4r`,
`step_owed_reset_spares_response_in_pass`,
`step_owed_reset_spares_response_at_polled_completion`,
`step_owed_reset_spares_response_at_pass_read`,
`step_owed_reset_spares_response_at_polled_read` and
`step_owed_reset_cuts_response_in_progress` (a response still being
received when the `TRXOFF` is written is cut: lost, not reported, the
reset paid and the `WAIT4RESP` receiver put back).

### The frame whose LDE run was cut

A pass can find `RXFCG` set with `LDEDONE` clear and a detect bit
standing: the driver's own send issues a `TRXOFF` through
`dw1000_txrx_idle()`, and a host issues one of its own through
`dw1000_txrx_off()`. Either terminates a reception whose payload and
CRC are already in and whose leading edge run has not run, and the chip
posts that frame's `RXFCG` afterwards all the same, without `RX_TIME`
and without moving `ICRBP` (`DW1000.md`, "A TRXOFF between RXFCG and
LDEDONE leaves the frame without its timestamp, and the IC pointer
where it was", measured: 5 of 4482, 11 of 4415 and 13 of 4507
deliveries over three duplex soaks).

Nothing is waited for, and the measurement is why. A pass that polls
for `LDEDONE` on exactly these words gains nothing: of 46 waits of up
to 1 ms of the chip's own clock, every one ran to the bound and 0
ended by the bit. A wait before the `TRXOFF` of the driver's own send
has nothing to wait on, the frame's `RXFCG` not being posted yet when
the send path reads the status. So `dw1000_process_events()` reads the
word once, and
`_dw1000_rx_lde_pending()` on it is the whole of the decision: the
detect bits are what tell such a frame from the chip's standing record
of an earlier reception, which carries `RXFCG` without `LDEDONE` too
and is stripped a few lines below.

Such a frame is reported through `rx_error`, and no payload is offered
for it. The reason is that no consumer of this driver tests `LDEDONE`
in its `rx_ok`, and in
one ranging stack the status word never reaches the function that reads
the timestamp, so the bit could not be tested there even by a host that
wanted to. What the frame
carries is the `RX_TIME` of an earlier reception into the same buffer,
and a distance or a clock offset computed from it is plausible and
wrong, in every ranging host, silently. Reported as an error it costs
those hosts nothing: every one of them re-arms from `rx_error` and
counts it, and a host that wants these apart tests `RXFCG` set with
`LDEDONE` clear in the word `rx_error` is handed, which no other error
carries.

The route is one strip and one condition. With `_dw1000_rx_lde_pending()`
true the pass takes `RXFCG`, `RXDFR` and `LDEDONE` out of the word it
works on, so neither the stale strip below it nor the `RXFCG` branch
runs for it, keeps the word it was entered with for the callback, and
counts the frame as processed; the error section's condition is that
strip's flag or `ALL_RX_ERR`, and its two arms do for the cut frame
what they do for an `RXFCE`. The bits the chip still shows go with
`rx_drop`, which carries `ALL_RX_GOOD` here because no good frame was
reported in the pass. Two things that happen for an ordinary frame
therefore do not happen at all: no early `RXENAB` over a buffer the
chip still owns, and no `HRBPT`, a toggle with `ICRBP` where it was
being exactly the move that lands the host off the chip's buffer and
delivers the next pass a standing latch as a frame (`DW1000.md`, "A
buffer toggle that moves the host off the chip's buffer under a live
receiver"). Single buffered there is nothing to differ: the frame is
reported the same way, through `rx_error`.

What the chip is left showing is the `RXFCG` and `RXDFR` of that
reception with the two pointers aligned, which no status write clears
and the next receiver enable resets (`DW1000.md`, "With the buffer
pointers aligned, the swinging status bits are the chip's flags, not
the buffer's"). That is the stale record the strip below discards, so a
pass run before any enable reports nothing for it.

The emulation step is `tests/emulation/dblbuff.c`,
`step_lde_cut_frame_is_an_error`: a frame delivered with the model's
LDE run armed long, `dw1000_txrx_idle()` inside the run, and one pass,
which must call `rx_error` once with `RXFCG` set and `LDEDONE` clear,
call `rx_ok` not at all, leave both buffer pointers where they were,
and report the next frame normally with its own stamp.

`RXDFR` alone, with neither `RXFCG` nor `RXFCE` and neither `LDEDONE`
nor `LDEERR`, takes the errors' route too when the LDE is loaded: UM
7.2.17 (p. 88) reads it as the LDE code not loaded or not running. No
frame is reported; `rx_error` is handed the word. The model raises it
for a frame received with `LDERUNE` set and no `LDELOAD` written:
`tests/emulation/timing.c`, `step_lde_absent_is_an_error` (the pass:
`rx_error`, the receiver reset and restarted) and
`step_rx_start_over_lde_absent` (a start over it is made at once).

### The registers that do not swing

UM table 7 lists what the double buffer duplicates. `DRX_RXPACC_NOSAT`,
`DRX_CAR_INT` and `LDE_THRESH` are absent from it, so there is one live
instance of each and the next frame's reception overwrites them. The
driver therefore samples all three for the frame it is about to report,
and the accessors that need them read the sample when `dblbuff` is set
and the register when it is not. `_dw1000_rx_get_pacc_count()` is the
accessor for the first. It is `static inline` in `dw1000.c` and tagged
`@internal`, like every `_dw1000_` helper here, so an application cannot
reach it; what it reports arrives through
`dw1000_rx_get_power_estimate()`. The second is
`dw1000_rx_get_carrier_integrator()`, which is API.

The sample is taken at the top of the good-frame branch, before the
early `RXENAB`, so a frame that lands while `rx_ok` runs cannot reach
it: `tests/emulation/dblbuff.c`, `step_carrier_integrator_is_the_frames`,
has the model overwrite the register from inside `rx_ok` and asks that
the callback still be handed the first frame's integrator. What the
sample cannot exclude is a frame already arriving when the pass begins,
which `RXAUTR` allows: whether the chip's carrier loop updates the
register during a preamble, or only at the end of a reception, is not
documented, and the same holds for the other two.

### What the error and timeout branches drop

Both branches drop one mask, `rx_drop`, built once above them:
`ALL_RX_ERR` and `ALL_RX_TO` always, and the good-frame bits
(`ALL_RX_GOOD`) only when no good frame was reported in the same pass.
A frame whose LDE run was cut is on the other side of that condition
rather than an exception to it: its `RXFCG` was stripped from the word
before either branch, no branch reported it as a frame, and the drop is
what takes its bits away (the section above).
The `TRXOFF` happens whatever that condition, unless a transmission is
in flight, in which case the status is dropped without it and the UM
4.1.6 receiver reset is owed to `dw1000_rx_start()`, or to the
completion of a send that expects a response
(`_dw1000_rx_reset_up()`). The reset itself follows the condition:
with no good frame reported it is written at once; with one reported
it is owed (`rx_reset_due`) to the next start. The reset after an
error is a requirement of the manual, not a matter of what the pass
saw; where it is written is.

### Where the receiver reset is written

What the UM 4.1.6 reset does beside a frame held in the double buffer
is not documented (`INVESTIGATE.md`, entry 8), so the driver never asks
it there. The reset is written by `_dw1000_rx_start()` alone, the
receiver off and no frame held; while one is owed no `RXENAB` is
written. The overrun recovery is the exception: it drops both buffers
first (UM 4.3.5, figure 14), then resets at once.

| Where the reset comes due                         | What is written                                    |
| :------------------------------------------------ | :------------------------------------------------- |
| error or timeout, no frame reported in the pass   | `TRXOFF`, reset; owed over a frame landed since the pass's read |
| error or timeout beside a frame reported          | `TRXOFF`, reset owed (`_dw1000_rx_down()`)         |
| the same acknowledged by a polling host           | reset owed (`dw1000_rx_clear_status_done()`)       |
| over a send in flight                             | status dropped, reset owed                         |
| overrun                                           | both buffers dropped, `HRBPT`, reset               |
| `AUTOACK` hotfix at a completion (UM 5.4)         | `TRXOFF`, reset, or owed beside a frame held       |

A start with the reset owed takes the receiver down (under `RXAUTR`
too, the chip enabling it by itself), then reads `SYS_STATUS`: with a
frame held (`rx_held`, or an `RXFCG` that is not the stale record) it
waits, `_dw1000_rx_reset_waits()`. A host's start is recorded as over a
send (`RXFCG` joins `_dw1000_rx_start_waits_for()` in both modes while
the reset is owed), `_dw1000_rx_reconcile()` makes the same test before
it spends `rx_want`, so that KEEP and ONCE survive, and
`_dw1000_rx_reset_up()` always reads the status once the receiver is
off. The swinging group is unmasked for the held frame, whose pass
then runs; the double buffered frame branch writes no `RXENAB` while
the reset is owed or its word carries an error or a timeout, and
retakes the receiver as beside a completion, so that the end of that
pass writes the reset, then the buffer pointer sync, then the enable.

```
word: RXFCG(A) RXPHE, RXAUTR on    pass 1: rx_ok(A), frame C lands in the other buffer
                                    toggle, TRXOFF, reset owed, start waits (C held)
                                    pass 2: rx_ok(C), toggle, reset, sync, RXENAB
```

The model counts every reset written with a buffer pending or the
receiver on (`dw1000_emulation_rx_resets_exposed()`, test hooks), and
claims nothing of what the chip does with one; the model has no
`AUTOACK`, so the hotfix row has no step. Tests:
`tests/emulation/timing.c`, `step_owed_rx_reset_frame_and_error`,
`step_owed_rx_reset_both_held_at_completion`,
`step_owed_rx_reset_nothing_held`; `tests/emulation/dblbuff.c`,
`step_reset_waits_for_frame_held`.

A word that carries both is handled once: the receiver is taken down
and reset (`_dw1000_rx_down()`) before either callback, then
`_dw1000_rx_reconcile()`, the same helper that closes the pass, runs
once, still before either callback. A second `TRXOFF` would take down
the receiver the first reconcile had just put back. The reconcile does
not wait for the end of the pass, only a few register accesses later:
every microsecond
the receiver is down after an error is a preamble missed, and the sync
inside the start keeps whatever was completed into the other buffer
meanwhile. Not over a send in flight, which leaves the state in TX or
TX_W4R and the reconcile with nothing to do; that send's completion
brings the receiver back in its own pass. A host without the policy
finds the receiver down in `rx_error` and re-arms it there, with one
exception: a `dw1000_rx_start()` recorded over a send
whose completion is in this same status word is honoured here rather
than at the end of the pass, so the enable is written before the
callback instead of after it. The receiver ends the pass in the same
place either way.

The condition is the double buffer's. When the `RXFCG` branch of the
same pass has run it has already cleared the good-frame bits,
re-enabled the receiver and toggled `HRBPT`, so the swinging bits read
in the error branch are the *next* buffer's, and a frame that landed
there while `rx_ok` ran carries an `RXFCG` no branch has reported.
Written over, it is gone: `_dw1000_txrx_off()`'s own
`_dw1000_rx_sync_dblbuff()`, whose guard is exactly a frame the host
has not been told about, then reads the latch the clear has just
removed, issues `HRBPT` and hands that buffer back to the chip unread.
One frame lost with no callback and no counter.

Reaching it takes `RXAUTR` set. With the bit clear the receiver is idle
after a good frame and after an error alike, so no error can stand
beside an `RXFCG` in one snapshot; the bit is kept clear for senders
and set by the raw receiving roles, which is why 43 000 traced duplex
passes never showed the case. The reproduction is deterministic
in the emulation instead: `tests/emulation/dblbuff.c`,
`step_error_beside_a_good_frame`, delivers a good frame, then one
failed in its PHY header through a queued receive plan
(`dw1000_emulation_rx_next()` with `phy_fail`),
then a third from inside `rx_ok`, and asks that the third still be
reported. A second step, `step_reset_waits_for_frame_held`, runs
the same word with the policy on and asks that `rx_error` already
finds the receiver listening (`PMSC_STATE` 5) with a fourth frame
complete, and that the two passes after it report the third and the
fourth in order.

The rule both of these obey (`DW1000.md`, "A buffer toggle that
moves the host off the chip's buffer under a live receiver"): never
toggle `HRBPT` off the chip's buffer with the receiver enabled, and let
every `RXENAB` after a toggle go through `_dw1000_rx_sync_dblbuff()`.
The end-of-pass enable is the driver's because it does; an enable
written before the toggle skips it, and loses the next frame unread and
the one after to an overrun.

### Overrun recovery

A third frame arriving while both buffers are held is an overrun.
`_dw1000_rx_overrun_recover()` turns the transceiver off, resets the
receiver, issues `HRBPT` unconditionally, re-aligns the pointers, and
then lets the caller report `rx_error`.

`HRBPT` is issued unconditionally rather than through the ordinary
conditional toggle because on overrun the IC has wrapped back onto the
buffer the host still holds (§4.3.5), so `ICRBP == HSRBP` and the
conditional toggle would issue nothing, and `HRBPT` is the only thing
that clears `RXOVRR`. `RXOVRR` is never written: §7.2.17 makes it read
only, and the vendor writing 1 to it is another of the defects AUDIT.md
lists.

Re-arming is left to the callback, as it is for every other error. The
driver could re-arm here, and does not, because that would hide the
frames an overrun means were lost. The price is that `dblbuff` without
an `rx_error` callback is unusable, which is why it is refused outright.

## Transmit: one frame at a time

The driver's state says whether a send is pending (TX or TX_W4R), and
`dw1000_send.c` refuses a send while one is on the air, with
`DW1000_TX_ERR_BUSY`, before anything is written to the chip. The
reason is Errata TX-2: writing the
transmit buffer while a transmission is in progress corrupts what is on
the air, and that write happens before any later check could stop it.
A free transmitter costs no SPI: the driver already maintains the
state. The refusals the arguments alone decide (a frame too long, one
Errata RX-1 forbids, a lead, a mode, a timestamp offset) come before
that, and before the idle below: a send refused for them changes
nothing, a `WAIT4RESP` receiver and a standing completion included.

The state is a shadow, and it can be stale: a completion left standing,
or a send the chip dropped. So `_dw1000_tx_idle()` asks the chip
before refusing, once: a completion standing there is consumed by
the new send, a send with no flag goes through `_dw1000_tx_dropped()`,
and only a frame on the air refuses. A completion a `TRXOFF` keeping
the events left behind its send (`dw1000_txrx_idle()` over a send in
progress, `dw->tx_kept`) is consumed the same way by the next start,
one status read there. The consequence for the driver is
that IDLE is enforced rather than documented, the way the vendor does
it, but with the receiver's events kept and only when the receiver may
be up (the state says so, or `rxauto` is set, which re-enables it
unseen): a
`TRXOFF` a host already issued is not issued again, and no `SYS_STATE`
is read for a send that is where it should be. `dw1000_tx_start()`, the
raw primitive, keeps the precondition.

The failure codes are distinguished because the right response differs,
and the driver uses its own distinction: the extended send retries only
`DW1000_TX_ERR_TOO_LATE`, that being the one more lead time can cure.
The retry lead is scaled from the delay actually passed, not from the
configured default, so a long send is never retried with less lead than
the attempt the chip just refused.

Errata TX-1 is handled inside the delayed-send path:
`_dw1000_tx_clock_force()` forces the TX clock on before `TXDLYS|TXSTRT`
and `_dw1000_tx_clock_release()` releases it wherever the send stops
being pending: its completion in `dw1000_process_events()`, a completion
consumed by the next send, a send found dropped, `dw1000_txrx_off()`, the
late refusal of `dw1000_tx_start()`, and the SFD hotfix that
`dw1000_configure()` ends with (it aborts whatever was armed). The last
three share what follows their TRXOFF, `_dw1000_trxoff_tail()`. Each of
those also releases the transmit wake mask (`_dw1000_tx_wake_release()`),
the `TXFRS` unmask made for a receiver restart owed at the completion,
or for a double-buffered response-expected send. Without the clock force a send whose programmed time falls just
after the TXPUTE window is dropped with no flag raised and no TX-done
event, and the driver reports success for a frame that never left.

Errata RX-1 is handled by refusing, double buffered, a transmit that
would write past TX index 127 while a received frame is being read out
or stands unread on the chip. It is unreachable without
proprietary long frames, and `dw1000_tx_write_frame_data()` does not
enforce it, because it returns void and cannot know a send will follow.
The test is made twice. Before the idle, with the refusals the
arguments decide: a frame standing already is refused, the receiver
left up. After the idle's `TRXOFF`, which ends what may land: a frame
that landed between the first `SYS_STATUS` read and the `TRXOFF` is
refused there, the receiver restored as for any refusal
(`_dw1000_tx_rx1_after_idle()`).

## One state, one table

The transceiver is one field, `dw->state`, and every public operation
and every event branch is a cell of one of the two tables below: the
host's calls, then the chip's events as a pass finds them.
`rx_held` (a frame being read out of the double buffer),
`rx_irq_held` (the swinging group out of `SYS_MASK`, the receiver down),
`rx_reset_due` (a receiver reset owed, UM 4.1.6), `rx_want` (what the
host has asked of the receiver: NONE, ONCE for a start that came over a
send, over an unreported receive error or timeout or, single buffered,
over an unreported frame, KEEP for the standing ask of `rx_keep_on`),
`rx_exposed` (a receive event may stand unreported: `dw1000_rx_start()`
reads `SYS_STATUS` before it enables), `rx_w4r_taken` (RX_W4R booked
by a completion taken outside a pass) and `rx_w4r_alone` (that send
was made with no receiver up since the flags were known clear,
`RXAUTR` and `AUTOACK` off: a frame found after it came through
`WAIT4RESP`'s receiver, and the pass books it as any frame rather than
keep RX_W4R; a polling host's `dw1000_rx_clear_status_done()` keeps
RX_W4R the same way, but under `RXAUTR`, where every send idles first)
ride alongside; none of them says
what the transceiver is doing.

The host's calls, by the state the call finds. "Restored" is
`_dw1000_rx_restore()`: nothing with `rx_want` NONE; outside a pass, a
receiver the state has up spends ONCE while it still listens (one
status read), and IDLE runs the reconcile, RXENAB and RX.

| Call                     | IDLE                | RX / RX_W4R                    | TX / TX_W4R                            | Code |
| :----------------------- | :------------------ | :----------------------------- | :------------------------------------- | :--- |
| `dw1000_tx_send()`, `dw1000_tx_sendv()`, `dw1000_tx_extended_sendv()` | start, TX or TX_W4R | TRXOFF keeping events, start; immediate: frame written first, TRXOFF and TXSTRT consecutive | busy; over or dropped: consume, start  | `_dw1000_tx_idle()`, `_dw1000_tx_start()`, `_dw1000_tx_start_off()` |
| the same, refused before the idle: frame size, lead, mode, timestamp, buffer held | nothing written; restored | nothing written; restored | nothing written, no busy test; restored: nothing | `_dw1000_tx_frame_check()`, `_dw1000_tx_embed_check()`, `_dw1000_tx_refused()` |
| the same, a delayed send refused too late | TXSTRT, status read, TRXOFF: IDLE, `DW1000_TX_ERR_TOO_LATE`; the extended send retries once first; restored | TRXOFF keeping events, then as IDLE | busy; over or dropped: consume, then as IDLE | `_dw1000_tx_start()`, `dw1000_tx_start()`, `_dw1000_tx_extended_vsendv()` |
| `dw1000_tx_clear_status_done()` | TX group cleared, TX clock and wake released; restored | the same           | TX: IDLE; TX_W4R: RX_W4R taken, an owed reset paid (`_dw1000_rx_reset_up()`) unless a receive event stands, swinging group unmasked; restored | `dw1000_tx_clear_status_done()` |
| `dw1000_rx_clear_status_done()`, good frame | flags cleared, double buffered by `_dw1000_rx_release_polled()`; IDLE; restored | the same; RX_W4R to RX, then IDLE unless double buffered under `RXAUTR`; an RX_W4R taken, not alone, `rxauto` off: kept, or TRXOFF keeping events to IDLE with `rx_want` set | flags cleared, the double buffer released, state kept | `dw1000_rx_clear_status_done()`, `_dw1000_rx_release_polled()` |
| `dw1000_rx_clear_status_done()`, error or timeout | flags cleared, reset (owed beside a good frame); IDLE; restored | `RXAUTR` and no `RXRFTO`: `_dw1000_rx_reset_up()`, state kept; else reset (owed beside a good frame), IDLE; restored | flags cleared, reset owed, state kept | `dw1000_rx_clear_status_done()`, `_dw1000_rx_reset_up()` |
| `dw1000_rx_clear_status_done()`, overrun (double buffered) | `_dw1000_rx_overrun_recover()`, as at pass entry; restored | the same | the same, the status dropped, reset owed | `dw1000_rx_clear_status_done()`, `_dw1000_rx_overrun_recover()` |
| `dw1000_rx_start()`      | RXENAB, RX          | RXENAB again, RX               | recorded (`rx_want`), stay             | `_dw1000_rx_start()` |
| the same, single buffered, a frame unreported | recorded (`rx_want`), stay | recorded (`rx_want`), stay | recorded (`rx_want`), stay | `_dw1000_rx_start()`, `_dw1000_rx_waits()` |
| the same, an error or timeout unreported, unmasked or inside a pass | recorded (`rx_want`), stay | recorded (`rx_want`), stay | recorded (`rx_want`), stay | `_dw1000_rx_start_waits_for()` |
| the same, a receive event landed since its first status read, the second read showing it | — | TRXOFF keeping events when taken down, recorded (`rx_want`), IDLE | — | `_dw1000_rx_start_landed()` |
| the same, double buffered, `RXAUTR` clear, both buffers held (a host's start, a restore's, the reconcile's) | recorded (`rx_want`), stay; made at the end of the frames' pass | recorded (`rx_want`), stay | — | `_dw1000_rx_start()` |
| a restore (`dw1000_configure()`, a refused send, a polled acknowledgement) or the reconcile, over a receive error or timeout standing, unmasked (`_dw1000_rx_error_due()`) | recorded (`rx_want`), IDLE; made by that event's pass | the same | — | `_dw1000_rx_start()` |
| the same, double buffered, an `RXFCE` with no detect bit and the pointers on one buffer, no `RXFCE` handled since the last enable, `MRXFCE` in the host's mask (`_dw1000_rx_fce_unreported()`) | swinging group unmasked if held, recorded (`rx_want`), IDLE; made by that error's pass | the same | — | `_dw1000_rx_start()` |
| the same, double buffered, `RXAUTR` clear, a good frame not reported, the pointers apart, a start written over it since it landed (`rx_live_kept`), `MRXFCG` in the host's mask | swinging group unmasked if held, recorded (`rx_want`), IDLE; made at the end of the frame's pass, after the toggle | the same | — | `_dw1000_rx_start()` |
| the same, a receiver reset owed | reset, RXENAB, RX; a frame held: recorded, stay (`_dw1000_rx_reset_waits()`) | TRXOFF keeping events, then as IDLE | recorded (`rx_want`), stay | `_dw1000_rx_start()`, `_dw1000_rx_reset_waits()` |
| `dw1000_configure()`     | registers, tuning, TRXOFF: IDLE; restored | the same, the receiver taken down | the same, the send cancelled: no TXFRS, no `tx_dropped` | `dw1000_configure()`, `_dw1000_radio_tuning()` |
| the same, a frame received and not reported, outside a pass, not both buffers held | registers, tuning, TRXOFF clearing every receive event (the frame dropped): IDLE; restored | — | — | `_dw1000_rx_configure_drops()` |
| the same, refused (invalid radio) | nothing written | nothing written | nothing written | `dw1000_configure()`, `dw1000_radio_is_valid()` |
| `dw1000_txrx_stop()`     | IDLE                | IDLE                           | abort; IDLE                            | `dw1000_txrx_stop()`, `_dw1000_txrx_off()` |
| `dw1000_txrx_off()`, double buffered, `RXFCG` standing with the pointers on one buffer (both held, or the chip's record) | the clear, then both buffers given back: HRBPT, status read, HRBPT if apart | the same | the same | `_dw1000_trxoff_tail()`, `_dw1000_rx_drop_both()` |

The chip's events, by the state the pass finds. A completion in the
word is booked first (`_dw1000_state_tx_done()`), so the branches
after it read IDLE or RX_W4R where the pass found TX or TX_W4R.

| Event                    | IDLE                | RX / RX_W4R                    | TX / TX_W4R                            | Code |
| :----------------------- | :------------------ | :----------------------------- | :------------------------------------- | :--- |
| no TX flag past the airtime (a dropped send) | (not looked for) | (not looked for) | first look: suspected, stay; past the airtime and 1 ms: TRXOFF keeping events, IDLE, `tx_dropped` | `_dw1000_tx_dropped()` |
| TXFRS                    | stale, kept by `dw1000_txrx_idle()`: TX group cleared, TX clock and wake released, `tx_done` called; stay | RX, kept by `dw1000_txrx_idle()` before a start: stale, TX group cleared, TX clock and wake released, `tx_done` called; stay | report; IDLE, or RX_W4R from TX_W4R    | `dw1000_process_events()`, `_dw1000_tx_complete()`, `_dw1000_event_tx_done()` |
| TXFRS, `AUTOACK` on, `AAT` | —                 | —                              | from TX_W4R: TRXOFF dropping the TX and RX events, IDLE; reset, owed beside a frame held; report | `_dw1000_event_tx_done()` |
| TXFRS, a receiver reset owed, no `RXFCG` in the word | — | —                     | from TX_W4R: `_dw1000_rx_reset_up()`: TRXOFF, status read, reset, RXENAB, RX_W4R; a receive event landed: left down, IDLE, still owed; report | `_dw1000_event_tx_done()`, `_dw1000_rx_reset_up()` |
| good frame               | kept by `dw1000_txrx_idle()`: report; double buffered RXENAB, RX; single buffered IDLE | report; RX (dblbuff RXENAB; under `RXAUTR`, the receiver up through the frame, none: the chip's own re-enable, UM 7.2.6 (a)) or IDLE | report, stay; no RXENAB          | `_dw1000_event_rx_frame()` |
| the same, beside a completion | —              | single buffered, an RX_W4R taken outside a pass, not alone: kept through `rx_ok`, then IDLE with `rx_want` set | the TXFRS in the word: double buffered, the RX_W4R taken down (TRXOFF keeping events; a frame it took since the status read, both buffers then held, kept for the next pass, one toggle), IDLE, ONCE unless KEEP, enabled at the end of the pass; single buffered, RX_W4R kept for `tx_done` and the owed reset, then IDLE with `rx_want` set | `_dw1000_event_rx_frame()`, `_dw1000_event_tx_done()` |
| the same, double buffered, held off: both buffers held (`RXAUTR` clear), a reset owed, or an error or timeout in the word | — | no RXENAB: IDLE, ONCE unless KEEP, enabled at the end of the pass | (the send's own: no RXENAB) | `_dw1000_event_rx_frame()` |
| `RXDFR` alone (no `RXFCG`, `RXFCE`, `LDEDONE`, `LDEERR`) | LDE loaded: as an error; not loaded: nothing, the next enable clears it | the same | the same | `dw1000_process_events()` |
| error, timeout           | kept by `dw1000_txrx_idle()`: TRXOFF, reset (owed beside a frame reported), the reconcile, report; IDLE | TRXOFF clearing only the bits of the word read, reset, report; IDLE; reset owed beside a frame reported or over one landed since the read; the reconcile before the callback | drop status, owe reset, report; stay | `_dw1000_rx_down()`, `dw1000_process_events()` |
| overrun at pass entry (double buffered) | TRXOFF, reset, `HRBPT`, a second `HRBPT` if the pointers are apart, `rx_error`; IDLE; the rest of the receive side dropped from the word; no frame of either buffer reported | the same | status dropped, reset owed, `HRBPT`, the same alignment, `rx_error`; stay | `_dw1000_rx_overrun_recover()` |
| overrun found after `rx_ok` (double buffered) | — | in place of the toggle, as at pass entry | the same, as at pass entry | `_dw1000_rx_release()` |
| end of the pass          | `rx_want` is ONCE or KEEP: RXENAB, RX; ONCE spent; a reset owed: written first, or a frame held waited for; single buffered, a frame standing in the word the start reads: recorded, made by that frame's pass | nothing | nothing                    | `_dw1000_rx_reconcile()` |

What a cell cannot hold:

- `dw1000_tx_clear_status_done()` books the completion on the host's
  word: it reads no `TXFRS` before `_dw1000_state_tx_taken()`, so a call over a send still on the air ends the
  state all the same.
- The refusals before the idle restore the receiver with
  `_dw1000_rx_restore(dw, false)`: inside a pass that does nothing, and
  single buffered over an unread frame it leaves the start to that
  frame's pass. A late refusal restores with `idled` set, which inside
  a pass puts back a double buffered receiver the send itself took down
  under KEEP (`_dw1000_tx_refused()`, `_dw1000_rx_restore()`). The buffer held
  refusal is decided by `rx_held`, else by one status read
  (`_dw1000_rx_unread()`).
- `rxauto` (the configuration) and `RXAUTR` (the bit in `SYS_CFG`) are
  both read by `dw1000_rx_clear_status_done()`, for the ambiguous
  response and for the state after a frame or a failure respectively.
- The owed reset is paid in four places, each with the receiver off
  and no frame held: a start (`_dw1000_rx_start()`), the reconcile's
  start at the end of a pass, the completion of a TX_W4R send in a pass
  (`_dw1000_event_tx_done()`) and at a polling host's acknowledgement
  (`dw1000_tx_clear_status_done()`), and the overrun recovery, which resets at once.
  The soft reset clears it unpaid (`_dw1000_softreset()`).

The table is in the code as well. Nothing writes `dw->state` but the
transitions beside its definition in `dw1000.h`, one function per
cause: `_dw1000_state_off()` (a TRXOFF, a reset, a send that never
began), `_dw1000_state_tx_started()`, `_dw1000_state_tx_done()`,
`_dw1000_state_tx_taken()` (the same, the completion taken outside a
pass's status word),
`_dw1000_state_rx_started()`, `_dw1000_state_rx_expects()` (a
WAIT4RESP receiver the driver restarted), and the three a good frame
causes: `_dw1000_state_rx_answered()` (RX_W4R to RX),
`_dw1000_state_rx_frame_in()` (single buffered, the chip idle once the
frame is in) and `_dw1000_state_rx_retake()` (a frame beside a
completion, the receiver the driver's to put back). A transition
asserts its source state where every caller establishes it, and the
two that a completion in the same pass changes take that as an
argument. `dw1000_process_events()` itself is the order of the events:
the good frame is `_dw1000_event_rx_frame()`, the completion
`_dw1000_event_tx_done()`, and an error, a timeout and an overrun
share `_dw1000_rx_down()`. "Is a send still on the air" has one
answer for a send, a raw start and a receiver start,
`_dw1000_tx_on_air()`.

A completion is booked into the state before any branch reads it.
`dw1000_process_events()` reads `SYS_STATUS` once, and a `TXFRS` in that
word means the chip left TX before the pass began: the first thing the
pass does, after the dropped-send check, is apply that send's state
transition (`_dw1000_state_tx_done()`, and the suspicion it carried
dropped). What the completion owes the chip and the host stays in the
`TXFRS` branch, in this order: the `TX` status group
cleared, the forced TX clock and the transmit wake mask released
(`_dw1000_tx_complete()`, which a polling host's
`dw1000_tx_clear_status_done()` calls too), the two hotfixes, the receiver
reset owed under UM 4.1.6, and `tx_done`. What the booking buys is that
"is a send on the air" is a question about the state alone
(`_dw1000_tx_pending()`), asked seven times a pass, instead of a
question about the state *and* the status word that every branch would
have to carry around and correct for.

RX_W4R is the receiver the chip put up itself at the end of a send
that expected a response; it is what `dw1000_tx_is_expecting_response()`
answers from inside `tx_done`, and it turns into RX on the first good
frame. "Report, stay" holds for a good frame beside a TX_W4R in single
buffered receive as well: that branch takes the transceiver to IDLE once
the transmitter is off the air, but not over a send that expects a
response, whose RX_W4R the booking above has already produced and which
the branch therefore leaves alone (with the two "RX_W4R to RX" lines of
that branch, which speak for the frame being reported and not for a
receiver put up after it). The chip has its own receiver up by then, so a
state written to IDLE there would have `dw1000_tx_is_expecting_response()`
answer false, leave an owed receiver reset unapplied, and cost the next
send, whose start would go into a listening receiver. A start recorded
over a send is honoured at the end of the completion's pass, whatever
the policy, and a host that tests for `DW1000_RX_ERR_BUSY` never sees
it.
`tests/emulation/timing.c` runs every one of its steps in both receive
modes, `TIMING_DBLBUFF` selecting the build.

## The receiver policy, and the send the chip never began

Two things the driver keeps for a host that asks. `cfg->rx_keep_on` makes
`dw1000_process_events()` reconcile the receiver from `rx_want` and the
state: IDLE means nothing has the receiver up, and `rx_want` is what the
host has asked for, in one field with three settings. NONE is nothing
asked; KEEP is the policy's standing ask, which a `dw1000_rx_start()`
sets under `rx_keep_on` and only `dw1000_txrx_off()` ends, and which no
enable spends; ONCE is a single start, recorded because it came over a
send on the air, and spent the moment the receiver is back up. A start
recorded with the policy also asking is nothing but KEEP, so there is
no fourth setting.
A frame reported beside the completion of a send that expected a
response is taken for that response, and the pass takes the send's
`WAIT4RESP` receiver down with a `TRXOFF` before the callbacks, so that a
send made from them finds the chip idle; a frame that receiver was taking
in that pass is cut and lost, unreported, since the same pass clears the
detect bits and its end-of-pass enable resets the record. That
reconcile is one function, `_dw1000_rx_reconcile()`, and it is the only
thing in the pass that writes `RXENAB` on the policy's behalf (a send
refused after taking down a receiver that was up puts it back itself,
`_dw1000_tx_refused()`, as no completion follows), which is
what makes the order of the branches irrelevant to the receiver; the
same function honours a start that came over a send. It runs at the end
of the pass, after every callback, and once more in each of the timeout
and error branches, where a receiver left down costs preambles (see
above). Neither of the two `RXENAB`s that are not the
policy's goes through it: the good-frame branch's belongs to the double
buffer, and the re-enable the `TXFRS` branch owes a WAIT4RESP receiver
belongs to that receiver. The good-frame branch writes its `RXENAB`
neither beside a completion nor, `RXAUTR` clear, with both buffers held
on entry (`ICRBP` equal to `HSRBP`): `ICRBP` is then on the buffer
`rx_ok` reads, and a frame taken there overruns both (UM §4.3.5). Both
cases retake the receiver (IDLE, ONCE unless KEEP), and the end of the
pass enables it after the toggle.

Outside a pass nothing is due to run the reconcile, so a call that
leaves the state IDLE with `rx_want` set and no completion to come runs
it itself, through `_dw1000_rx_restore()`:

| Caller                          | When                                             |
|---------------------------------|--------------------------------------------------|
| `_dw1000_tx_refused()`          | every refusal of a send function but busy        |
| `dw1000_tx_start()`             | `DW1000_TX_ERR_TOO_LATE`                         |
| `dw1000_configure()`            | after the `TRXOFF` that ends the radio tuning    |
| `dw1000_tx_clear_status_done()` | a polling host's acknowledgement of a completion |
| `dw1000_rx_clear_status_done()` | a polling host's acknowledgement of a reception  |

`dw->rx_pass` tells the two apart. `dw1000_process_events()` sets it on
entry and clears it after its last reconcile; while it is set
`_dw1000_rx_restore()` writes nothing, except, double buffered, for a
send that took down itself a receiver the policy keeps on. Not from
`rx_ok` with both buffers held (`rx_held`, `ICRBP` equal to `HSRBP`):
the chip is back on the buffer being read, and a frame taken there
overruns both (UM §4.3.5); the pass's last reconcile enables it after
the toggle. Single buffered the pass's last reconcile restarts it: a
receiver the state calls up there may be one a frame stopped, its
buffer being read.

A polling host's `dw1000_tx_clear_status_done()` that leaves the
`WAIT4RESP` receiver up spends a start recorded over the send there, as
the completion's pass does, unless `SYS_STATUS` shows that receiver
stopped on a frame, an error or a timeout: the start then brings it
back at the acknowledgement of the reception.

A polling host reads a frame out before `dw1000_rx_clear_status_done()`,
as `rx_ok` reads it inside the pass: the acknowledgement is where the
receiver comes back. Double buffered, whatever `RXAUTR` and over a send
on the air too, a good frame's acknowledgement releases its buffer as
the pass's good-frame branch does (`_dw1000_rx_release_polled()`, through
the pass's own `_dw1000_rx_frame_clear()` and `_dw1000_rx_release()`): the
masked clear, without `RXDFR RXFCG LDEDONE` when the receiver is up
(`RXAUTR`, no send on the air) or both buffers are held, the `RXOVRR`
test, then `HRBPT`. Without it the host stays on the buffer it read,
and the next response-expected exchange reads the old frame. Under
`RXAUTR` the acknowledgement also does what the pass does for the
receiver the chip enabled again:

| Status acknowledged              | Under `RXAUTR`                                          |
|----------------------------------|---------------------------------------------------------|
| an error, a timeout but `RXRFTO` | `TRXOFF`, events kept, reset, `RXENAB` (`_dw1000_rx_reset_up()`) |

Double buffered, with or without `RXAUTR`, an `RXOVRR` standing at the
acknowledgement, or found before that toggle, is recovered by the pass's
own `_dw1000_rx_overrun_recover()`.
Without `RXAUTR` the chip idles after each frame, so both buffers are
held only when the host starts the receiver over frames it has not
read.

Tests: `tests/emulation/timing.c`, `step_polled_frames_keep_on`,
`step_polled_frames_rxauto`, `step_polled_frames_keep_on_rxauto`, the
`step_polled_rxauto_*` and `step_polled_overrun_*` steps,
`step_polled_w4r_in_a_row` and `step_polled_ack_over_send_rxauto`.

```
            rx_pass  IDLE, rx_want set, left by a call
outside        0     the call enables the receiver
callback       1     left down; the pass's last reconcile enables it
after the      0     the call enables it (the rx_error callback for a
last reconcile       delayed start found late runs here)
```

Three constraints place it. An enable written from a single buffered
`rx_ok` would land on the buffer the host is reading, so the pass keeps
the receiver until its callbacks are done. The extended send retries
after a too-late attempt, and a retry written into a listening receiver
is dropped, so the restore sits in the public `dw1000_tx_start()` and in
`_dw1000_tx_refused()`, never in `_dw1000_tx_start()`. Single buffered,
a frame landed and not yet reported is in the one buffer, so the
restore reads `SYS_STATUS` first and leaves the restart to that frame's
pass. A frame is `RXFCG`, the stale record excepted
(`_dw1000_rx_frame_due()`), and not `RXDFR`: UM 7.2.17 (p. 88) raises
that for a frame failed on its FCS too, and alone when the LDE is not
running, and the receiver enable clears it. A `dw1000_rx_start()` over
an unreported frame waits on the same test.

`_dw1000_tx_dropped()` is the one read of `SYS_STATE` in the driver, and
it happens only where a stale state would otherwise refuse
something: a send with no transmit flag and the transceiver neither in
TX nor TX_WAIT is suspected, the time noted, and called dropped on a
later sighting past its airtime and a millisecond. The two sightings are
what keep the moment after `TXSTRT`, when the chip still reads IDLE, from
being mistaken for a drop. The airtime is computed at the start from the
frame length and the bitrate, as a bound rather than a timestamp.

A send called dropped ends on `_dw1000_txrx_off()`, events kept. The
state goes to IDLE there, and the chip has to be idle with it: a start
dropped into a listening receiver leaves that receiver up, and a send
function idles only a receiver the state has up, so the next send would
be written into it and dropped in turn. The `TRXOFF` makes the state
true without asking the chip which case it is.

```
raw TXSTRT into RX     state TX    chip RX
found dropped          TRXOFF      chip IDLE   state IDLE   tx_dropped
next dw1000_tx_send()  no idle due             TXSTRT goes out
```

A delayed send waits for DX_TIME, and its wait is recorded once, at
arming, from a dating read: the read of `SYS_TIME` that computed DX_TIME
for an embedded-timestamp send, one made after the command for a plain
`dw1000_tx_start()`, which then reads DX_TIME once as well, the caller
having set it. The lead is DX_TIME less that read, modulo the 40-bit
clock, and a lead over half the 17.2 s period means DX_TIME had passed
at the read: the send is due at once. DX_TIME alone, judged against the
time of a sighting, would not do: it cannot tell a time ahead from one
more than half the period behind, and a dropped send sighted 10 s later
would read as waiting again, about a minute of refused sends. An
embedded-timestamp send reuses its dating read because a read after
`TXSTRT` is one SPI read per send inside the call and lengthens the lead
`dw1000_tx_measure_lead()` reports, while the earlier origin only widens
the waiting window by the host time between the read and the command; a
plain `dw1000_tx_start()` has no such read, so makes one after the
command, where the frame waits for nothing. The same dating read is the
start of the send's latency sample.

The record, and the clock a sighting reads, depend on the port. With a
host clock (`DW1000_HOST_CLOCK`), the arming records a host deadline,
the host time read beside the dating read plus the lead converted to
microseconds, rounded up; a sighting reads `dw1000_now()` and no
register beyond `SYS_STATE`, and the suspicion is dated on the host
clock too. That clock does not wrap, so a sighting may come any time
later. Without one, the arming records the dating read and DX_TIME, and
a sighting reads `SYS_TIME` once: the send waits while the time since
the dating read is under the lead, and is dropped past its airtime from
the suspicion. Both differences are modulo the period, which bounds this
path: a dropped send first sighted more than a period after its arming
reads as waiting when that sighting falls within its lead of a wrap, and
a pair of sightings straddling a wrap answers "not yet" once; in either
case the next sighting answers right.

`dw1000_tx_is_pending()` reads the record and does not sight the send
itself. Sighting from a query could book a standing completion and lose
its `tx_done`, for a host polling under the bus lock ahead of its event
pass, and would run `tx_dropped` from inside a query. The sighting is
`dw1000_process_events()`'s, completion and callback included, and a
host that finds the query stuck calls it.

## The formulas, and where their constants come from

Five computations in the core are not register shuffling, and each cites
the manual section it implements:

- **Receive power** (`dw1000_rx_get_power_estimate()`, UM §4.7.1/§4.7.2)
  takes a PRF-dependent constant and divides by the preamble
  accumulation count, with the `RXPACC` SFD adjustment applied. The
  count can legitimately be zero, and a failed SPI read produces zero
  too, so both give `-INFINITY` rather than a plausible number.
- **The power correction curve** (`dw1000_rx_power_correction()`)
  applies the published correction to that estimate.
- **Clock drift** (`dw1000_rx_get_clock_drift()`) is `RXTOFS` over the
  interval, negated: `RXTOFS` is positive when the receiver's clock
  runs fast, whatever the §7.2.22 worked example says (`DW1000.md`
  measured it both ways round).
- **Carrier drift** (`dw1000_rx_get_carrier_drift()`) is the same
  quantity from the carrier integrator, by the §7.2.40.11 conversion,
  with the clock drift's sign: positive when the transmitter runs fast.
  NAN with `rxauto` set double buffered, the chip clearing the
  integrator first; single buffered, `RXAUTR` re-enables after a
  failure only (UM §7.2.6), and the integrator stands.
- **The antenna calibration table** (`dw1000_get_calibration()`) is a
  setup helper rather than part of the operating path: given a channel
  and a PRF it hands back the reference receiver input power and the
  antenna separation an antenna-delay calibration is run at. Nothing
  inside the driver calls it.

The power correction curve and the antenna calibration table are ours
alone. Both drifts the vendor has too, with the same sign: uwb-dw1000
negates `RXTOFS`, and its integrator read against a positive
Hz-to-ppm constant comes out the same way. That is worth knowing when comparing numbers with anything built on the
vendor driver, and it is the reason an instrument sharing this driver
cannot independently check them; see
[`../../../probe/DESIGN.md`](../../../probe/DESIGN.md).

The two drifts are two loops' estimates of one offset, both chips
deriving carrier and timing from their 38.4 MHz reference:

| | `RXTOFS` / `RXTTCKI` | `DRX_CAR_INT` |
| :-- | :-- | :-- |
| Where | 0x14 over 0x13 (§7.2.21, §7.2.22) | 0x27:28 (§7.2.40.11) |
| Loop | timing tracking: how far the symbol timing slid | carrier recovery: the integrator of the carrier's frequency error |
| Format | 19-bit signed, over a fixed interval (0x01F00000 at PRF 16 MHz, 0x01FC0000 at 64) | 21-bit signed, 4 integer and 17 fractional bits |
| To a ratio | the ratio itself | × the channel and rate constant of Table 35, which the driver computes from the formula above it |
| One step | about 3e-8 | 5.7e-10 on channel 5 and 9.3e-10 on channel 2, at 850 kbps or 6.8 Mbps; eight times finer at 110 kbps |
| Sign as read | positive: the local clock runs fast (measured; §7.2.22's example says the opposite) | positive: the local clock runs fast (deca_device.c, and measured); the manual's conversion negates it |
| With RXAUTR | reads as usual | reads 0: the chip's re-enable clears it (measured) |
| Double buffer | swings (Table 7) | does not swing: sampled in the pass (above) |

Which of the two is right for correcting a distance is a bench
question, and the probe records both on every RESPONSE so that it can
be answered: [`../../../probe/README.md`](../../../probe/README.md).

## Where this driver departs from Decawave's

The full function-by-function comparison, with file and line on both
sides, is in AUDIT.md under "Comparison with the Decawave driver". The
register map, every field, bit and mask, and every tuning table are
byte-identical; the divergences fall into three groups.

**Vendor defects, not to be adopted.** Nine of them, from `AGC_TUNE3`
never being written to the crystal trim never taking its OTP value.
AUDIT.md tabulates each against the manual section that settles it.

**Deliberate policy differences**, which this driver documents rather
than changes:

| Question                  | Vendor             | Here               |
| ------------------------- | ------------------ | ------------------ |
| Re-arm after a good frame | inside its ISR     | the callback's job |
| Re-arm after an error     | inside its ISR     | the callback's job |
| Before `TXSTRT`           | writes `TRXOFF`    | IDLE is required   |
| Smart TX power            | left on            | `DIS_STXP` at init |
| Reported frame length     | excludes the FCS   | includes it        |
| Read-out order            | driver reads first | callback reads     |
| Radio validation          | debug only         | every build        |

**What only one side has.** The vendor has frame-duration helpers, and
sleep and wake. This driver has the delayed-send retry, `SFCST`, the
`RXPACC` SFD adjustment, the antenna calibration table, the receive
power correction curve, and the configuration validation in every
build. The carrier-integrator clock offset is on both sides. So are the
event counters at 0x2F, the accumulator read and the two temperature
corrections, here as compile-time options that are off by default.

## Adding what is missing

One absence is worth naming with what completing it costs, because it
has pieces already in the tree that look like support and are inert.

**Sleep and deep sleep.** `dw->sleep_mode` is accumulated and never
written to `AON_WCFG`; `AON_CFG1` is cleared and never uploaded with
`UPL_CFG`; and `TX_ANTD` is not preserved across a sleep (UM §7.2.26).
An entry point means finishing all three, and Errata PMSC-1 (a wake-up
event longer than 500 µs) becomes applicable the moment one exists.

`SYS_STATE` (0x19) is a second, smaller case: mapped, and read in one
place only, the dropped-send diagnosis, when a send is pending with no
transmit flag to show for it. The manual 2.12 leaves that register file
reserved; 2.18 documents its fields and APS022 §4.3 to §4.6 tabulates
them. The bench reads in `PMSC_STATE` what 2.18 gives: 1 idle, 2 while
a delayed send waits, 4 while a frame goes out, 5 with the receiver
enabled.
