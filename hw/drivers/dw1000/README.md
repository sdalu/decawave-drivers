# Writing an application against this driver

Every entry below is something that has actually gone wrong: in this
tree, in an application built on it, or on the bench. Each says what
bites, why, and where the behaviour is prescribed, so it can be checked
against the User Manual rather than taken on trust. Read it before
writing an application, not after.

This is not the API reference. The headers are the contract, and they
are where a detail this file only summarises gets settled. The other
documents: [`../../../README.md`](../../../README.md) for the API, the
build and the options; [`DESIGN.md`](DESIGN.md) for how the core works
inside and why it departs from Decawave's driver;
[`../../../AUDIT.md`](../../../AUDIT.md) for the audit against the User
Manual and the Errata, including what is still open;
[`../../../DW1000.md`](../../../DW1000.md) for what the chip does,
each finding graded as spec, errata or measurement.

## Four facts that shape everything else

**Asserts are not validation.** `DW1000_ASSERT` maps to `assert()`,
`__ASSERT` or `osalDbgAssert`, and in six of the seven ports it vanishes
in a shipping build: under `NDEBUG`, without `CONFIG_ASSERT`, or
without `CH_DBG_ENABLE_ASSERTS`. Only `port/cf2` traps unconditionally.
Anything the driver must reject in a release build is checked separately
and reported through a return value. Never rely on an assert to catch a
bad argument in production.

**The configuration must outlive the driver; the radio settings need
not.** `dw1000_init()` stores the `dw1000_config_t *` you hand it and
reads it for the life of the context, callbacks and SPI handle included,
so it cannot be a local. `dw1000_radio_t` is different: it is copied by
value into the context, so a local struct passed to `dw1000_configure()`
is fine.

**Return values are not decoration.** `dw1000_initialise()`,
`dw1000_configure()`, `dw1000_tx_send()`, the extended sends and
`dw1000_rx_start()` all report failure, and in each case the failure is
one an ordinary mistake provokes. Transmitting after `dw1000_configure()`
returns `-1` is a programming error: the radio keeps whatever
configuration it had, which on a first call is none.

The transmit failures are distinguished further, because what to do
about them differs. All are negative, so `rc < 0` still works:

| Failure                       | What to do                           |
| ----------------------------- | ------------------------------------ |
| `DW1000_TX_ERR_TOO_LATE`      | transient; the same call may succeed |
| `DW1000_TX_ERR_BUSY`          | transient; consume the completion    |
| `DW1000_TX_ERR_LEAD`          | a setup to fix; raise the lead       |
| `DW1000_TX_ERR_FRAME_SIZE`    | permanent; the frame is too long     |
| `DW1000_TX_ERR_MODE`          | permanent; the flags disagree        |
| `DW1000_TX_ERR_TIMESTAMP`     | permanent; no room at that offset    |
| `DW1000_TX_ERR_BUFFER_HELD`   | permanent while a frame is unread    |
| `DW1000_TX_ERR_SPI`           | retry; suspect the SPI if it repeats |

The driver uses the distinction itself: the extended send retries only
`DW1000_TX_ERR_TOO_LATE`, that being the one more lead time can cure.

**The reported frame length includes the FCS, and so does the buffer.**
Two bytes of every length `rx_ok` is given, and of every
`dw1000_rx_get_frame_length()`, are the CRC, and the bytes are really
there: `RX_BUFFER` holds the payload followed by the FCS, little endian,
at offset `length - 2`. Subtract `DW1000_CRC_LENGTH` for the payload.
Decawave's own driver excludes them from the length it reports, so code
ported from it is off by two.

The two directions are opposite conventions, deliberately, and this is
the single easiest thing to get wrong here:

| Direction | What the length means                      |
| :-------- | :----------------------------------------- |
| Send      | payload only; the driver adds the two      |
| Receive   | payload **plus** FCS; you subtract the two |

Receive reports what the chip reports (`RXFLEN`), which is what the rest
of the driver does with every register. Send is the one that is helpful.
A round trip written symmetrically is wrong at one end.

The driver computes no CRC of its own, in either direction. On transmit
it adds `DW1000_CRC_LENGTH` to the length it writes to `TX_FCTRL` and
the chip appends the FCS itself; with `DW1000_TX_NO_AUTO_CRC` it does
not, and the frame you supply must already carry a CRC-16-CCITT. On
receive the chip has already checked the FCS, and a bad one raises
`RXFCE` and never reaches `rx_ok`, so re-checking it is redundant. The
FCS is exposed for a sniffer or a log, not for validation.

## Bring-up and configuration

### Set the default delay after every `dw1000_configure()`

`dw1000_tx_set_default_delay()` must be called after
`dw1000_configure()`, and again after every reconfiguration. The
delayed-send lead includes the preamble and SFD airtime, which is only
known once the radio is configured and which changes with the
preamble length: about 138 µs at 128 symbols and 4.2 ms at 4096. A lead
left over from a shorter preamble is refused with `DW1000_TX_ERR_LEAD`
rather than silently lost.

### Double buffering requires an `rx_error` callback

`dw1000_initialise()` refuses `cfg->dblbuff` when `cfg->cb.rx_error` is
`NULL`, and returns `-1`. The overrun recovery puts the chip back in
order and then reports a receive error; re-arming the receiver is the
host's job, as it is for every other error. With no callback the
recovery would run to completion and nothing would ever enable the
receiver again, silently and permanently. The driver refuses the pairing
rather than re-arm by itself, which would hide the frames an overrun
means were lost.

### The interrupt mask is derived from the callbacks you register

`dw1000_initialise()` unmasks `MTXFRS`, `ALL_RX_TO`, `ALL_RX_ERR` and
`MRXFCG` only for the callbacks that are present, plus `MRXOVRR` when
`dblbuff` is set. If you unmask more with `dw1000_interrupt()`, unmask
only bits `dw1000_process_events()` handles. It clears the status bits
it reports on and no others, so a bit it does not handle stays set, the
IRQ line stays asserted, and the host spins. `CPLOCK`, `GPIOIRQ`,
`TXBERR`, `RFPLL_LL`, `CLKPLL_LL` and any intermediate TX or RX bit
without its terminal bit are all in that category.

Double buffered, the driver leaves `MRXDFR`, `MRXFCG`, `MRXFCE` and
`MLDEDONE` out of the `SYS_MASK` it writes while the receiver is down,
and writes them back after the enable (`DESIGN.md`, "The swinging group
is masked while the receiver is down"). `dw1000_interrupt_get_mask()`
returns the whole mask either way.

### A frame that failed its CRC: `rx_bad_frame`

`cb.rx_bad_frame(dw, status, length)` is optional and is called for a
pass whose status has `RXFCE`, before the receiver is reset, so the
frame can be read with `dw1000_rx_read_frame_data()` as the chip kept
it, with `dw1000_rx_get_rmarker_time()` and
`dw1000_rx_get_diagnostics()`. `length` counts the FCS, as `rx_ok`'s
does. `rx_error` is then called as it always was, with the same
status, and `RXFCE` is unmasked with it, so register both. With the
callback `NULL` nothing is read and nothing changes. Like `rx_ok` it
does not enable the receiver.

### Guard against the version you need

The release is written in one place and is usable from the preprocessor:

```c
#include <dw1000/dw1000.h>          /* or <dw1000/dw1000_version.h> alone */

#if !DW1000_VERSION_AT_LEAST(1, 1, 0)
#error this application needs dw1000 1.1.0 or newer
#endif
```

### A bit rate and preamble length with no Table 32 row are refused

`dw1000_configure()` and `dw1000_radio_is_valid()` refuse a bit rate and
preamble length that UM 2.12 Table 32 gives no `DRX_TUNE1b` value for.
Covered:

| Bit rate | Preamble length, symbols |
| :------- | :----------------------- |
| 110 kbps | above 1024               |
| 850 kbps | 128 to 1024              |
| 6.8 Mbps | 64, and 128 to 1024      |

`dw1000_configure()` returns `-1` and writes nothing. Only Table 32
refuses: its missing rows leave the chip without a register value the
manual allows ("Please take care not to write other values... may cause
the DW1000 to malfunction", UM 2.12 p.147). Tables 6 (PAC) and 57
(bit rate and preamble) are recommendations, not limits, and are not
checked.

### Smart transmit power is off

The driver sets `DIS_STXP` at initialisation, where Decawave's leaves
smart power on, because it perturbs the ranging bias correction.
Transmit power is named outright through `DW1000_TX_POWER(dB)` in
`dw1000_radio_t`; start from `manual_tx_power[]` and UM §7.2.31.4 for a
value. There is no board compensation flag, and a board calibration is
not the driver's business.

## Transmitting

### A send reaches IDLE itself

`dw1000_tx_send()` and its variants take the transceiver to IDLE before
writing anything, keeping the receiver's pending events, as
`dw1000_txrx_idle()` does, and only when the receiver may be up: after
an enable, after WAIT4RESP, or with `rxauto` set. A host that idled
already pays nothing more, and a host need not idle at all: a responder
answering from inside `rx_ok` in double buffered receive, the case that
used to bite, just sends, the driver holding the frame's buffer against
the read-out. `dw1000_txrx_off()` remains the call for shutting the
radio down, since it clears every pending event with it, and
`dw1000_txrx_idle()` for abandoning a send by hand; both are
`dw1000_txrx_stop()` with and without `DW1000_TXRX_KEEP_EVENTS`.

`dw1000_tx_start()`, the raw start under those functions, keeps the
IDLE precondition as documented: a host writing `TX_FCTRL` and the
buffer itself reaches IDLE itself, as the probe does with
`dw1000_txrx_off()`.

What `dw1000_txrx_idle()` keeps, the next `dw1000_process_events()`
handles, and that pass may well run while the frame is still on the
air. A receive error, a timeout or an overrun found there is not
answered with TRXOFF while a transmission is pending: TRXOFF would abort
the send, the chip would raise no TXFRS for a frame it never finished,
and a host waiting for the completion would wait for nothing. The
receiver's status is dropped instead, the callback is still called, and
the receiver reset UM 4.1.6 asks for is applied where the receiver is
next brought up. For a send that expects a response the chip brings it
up, at the completion: the receiver is taken down, reset and enabled
again where that completion is taken, the pass or a polling host's
`dw1000_tx_clear_status_done()`, and with `MTXFRS` masked `TXFRS` is
unmasked until then so that the pass runs. A good frame found there is read out as usual, but in
double buffered receive the receiver is not re-enabled on top of the
transmission; the completion's pass brings it back. A good frame found
beside the send's own completion, in one status word, is read out with
the receiver off and the receiver enabled at the end of that pass, once
the completion is booked, through `dw1000_rx_start()` and the buffer
pointer sync it runs first. That sync is why: before the stale frame was
told apart (`273fb9d`), an enable written inside that pass followed by
the pass's own `HRBPT` left the host pointer off the chip's buffer under
a live receiver, and a bench node lost about one frame in fifty that way, none
with the enable at the end of the pass (`DW1000.md`, "A buffer toggle
that moves the host off the chip's buffer under a live receiver"). The
chip's enable timing was not involved; since that fix the two placements
lose alike, and the end-of-pass one stays.

The host's side of that is nothing. `dw1000_rx_start()` over a send on
the air is recorded and honoured at the completion, writing nothing to
the chip now, so a callback that re-arms the receiver may keep doing so
unconditionally. A callback running in a pass whose status word already
carries the completion is not refused, the chip's TXFRS saying the send
is over.

### One frame at a time

A send issued while a frame is on the air is refused with
`DW1000_TX_ERR_BUSY`, and nothing is written to the chip. Errata 1.4
§3.3 (TX-2) is the reason: writing the transmit buffer while a
transmission is in progress corrupts what is on the air, and that write
happens before any later check could stop it.

That is the only refusal. A previous send whose completion the chip
still shows is over: the new send consumes it, unreported, the host
having chosen to send again rather than process it. Every host here
waits for or polls its completion before sending again, so none loses
one; a host that wants the completion reported processes events, or
polls `dw1000_tx_is_status_done()`, before its next send. A previous
send with no flag at all may never have begun, and is asked of the chip
(next section). The pending state is the driver's own, so a free
transmitter costs no SPI; a pending one costs one status read, and the
one SYS_STATE read only when it is neither over nor visibly on the air.

### A send that never began is found out

A `TXSTRT` written into an enabled receiver is dropped by the chip
(measured: 200 raw starts into a listening receiver, 200 dropped), and
Errata 1.4 3.1 (TX-1) drops a delayed one: no
transmit flag is ever raised, and the send stays pending. The driver
notices on its own. On a `dw1000_tx_send()` or a `dw1000_tx_start()`
that would otherwise be refused, on a `dw1000_rx_start()`, and at the
start of every `dw1000_process_events()`, a send that is pending with no transmit flag
and the transceiver neither in TX nor waiting to transmit (`SYS_STATE`,
one read) is suspected, its time noted; seen so again past its airtime
and a millisecond, it is dropped: the transceiver is taken to IDLE
with a `TRXOFF` that keeps the pending events, which turns off a
receiver the start was written into, the `tx_dropped` callback runs,
and the call goes on as if the transmitter had been free. `rx_keep_on`
brings that receiver back; without it the host starts it again. Nothing is read for a send that is where it should be.
So a host still bounds its wait for a completion, as every host here
does, but the transmitter frees itself the moment the host next asks
anything of it, and `DW1000_TX_ERR_BUSY` is never a stale state's doing.

A delayed send waiting for DX_TIME is told from a dropped one by its
arming, the `SYS_TIME` read the wait is dated from. It counts as waiting
while the time since its arming is less than its lead, DX_TIME less the
arming; a lead over half the clock period means DX_TIME had passed at
the arming, and the send is due. So a dropped delayed send is found out
however late it is sighted. For an embedded-timestamp send the arming
is the `SYS_TIME` read that computed DX_TIME; for a `dw1000_tx_start()`
whose DX_TIME the caller set, it is one read made after the command.

`dw1000_tx_is_pending()` reads the driver's record, not the chip. The
record ends when the driver next sights the send (on a send, a
`dw1000_rx_start()` or a `dw1000_process_events()`), or when the host
stops the transmitter. A dropped send raises no interrupt, and a
completion raises one only when a `tx_done` callback is registered
(`TXFRS` is masked otherwise, but for a send whose completion owes a
receiver restart, a response-expected send that owes a receiver reset
and, double buffered, any response-expected send, which unmask it for
themselves), so a host that polls the query with no
other traffic calls `dw1000_process_events()` to have the send sighted.

What the transmitter raised for an earlier send is gone once the next
is enabled: UM 7.2.17 has TXFRB, TXPRS, TXPHS and TXFRS "automatically
cleared at the next transmitter enable", so a completion the chip shows
while a send is pending is that send's, and a host abandoning a send
with `dw1000_txrx_idle()` need not clear anything before the next. For
a delayed send, enabled at DX_TIME rather than at the command, the
driver clears the four itself before the start: measured, a standing
`TXFRS` stays set through the whole wait and is cleared only when the
send goes out.

A completion standing when the next send starts is taken over by that
send, the host's own `dw1000_txrx_idle()` between them or not: the
previous frame went out, the transmitter is free, and no
`tx_done` is called for it. `dw1000_tx_get_consumed()` counts these, so
a host counting its `tx_done` calls can add them back; the two together
are the frames that went out.

### A delayed-send delay is the whole lead, airtime included

Both `DW1000_TX_DELAYED_DELAY` and the pair held by
`dw1000_tx_set_default_delay()` are the lead to the programmed RMARKER,
used exactly as given, with nothing added. The RMARKER is the *end* of
the SFD (APS022 §5.4), so the chip must already be transmitting before
it: a lead at or below `dw1000_tx_get_preamble_airtime()` cannot be met
and is refused with `DW1000_TX_ERR_LEAD`.

A lead of `0` means "no default set", and every send that carries no
delay of its own is then refused.

Measured across a thirty-fold range of preamble length, the minimum
workable lead tracks the computed airtime with a flat residual for the
host's own register writes and the transmitter power-up: a property of
the host rather than of the radio.

### Measuring the lead on the host

`dw1000_tx_measure_lead()` (`<dw1000/dw1000_lead.h>`) makes a number of
delayed embedded-timestamp sends (`DW1000_TX_LEAD_TRIALS_DEFAULT`, 100;
as many as the sample array the caller hands it holds), each stopped long
before its preamble so nothing is transmitted, and reports the preamble
airtime and the minimum, median, 99th percentile and maximum of the host
term, and the lead they add up to: the airtime, plus the host's 99th
percentile, plus `DW1000_TX_LEAD_ALLOWANCE_US` (50 us unless the host
defines it, the same for the driver and its callers; under Zephyr,
`CONFIG_DW1000_LEAD_ALLOWANCE_US`) for the
transmitter power-up and for preemption, its retry one and a half times
that. Call it after `dw1000_configure()` and before the host processes
interrupts: every trial ends in `dw1000_txrx_off()`.

A lead given by hand is `dw1000_tx_lead_fixed()`, its retry the
driver's rule, off, or given. Either way the result is a
`dw1000_tx_lead_t` (`<dw1000/dw1000_send.h>`):
`dw1000_tx_lead_check()` says whether the radio, as configured now,
can send with it, `dw1000_tx_lead_set_default()` makes it the default,
and two lines report it, the same bytes on every stack:

```text
Delayed send lead: airtime 100 us, host p50/p99/max 50/120/200 us, allowance 50 us, lead 270 us (N=100)
Delayed send lead: measured, initial 270 us (17252352 ticks), retry 405 us (25878528 ticks)
```

`dw1000_tx_lead_format_terms()` gives the first, empty for a fixed
lead; `dw1000_tx_lead_format_summary()` the second.

`dw1000_tx_get_late_counters()` and `dw1000_tx_reset_late_counters()`
count the delayed embedded-timestamp sends handed to the chip, the first
attempts it refused as too late, and the retries it refused as well.

### The retry gets one and a half times the delay, unless you name it

When you pass `DW1000_TX_DELAYED_DELAY` without
`DW1000_TX_DELAYED_RETRY_DELAY`, the retry is scaled from *your* delay,
not from the configured default. A retry must never get less lead than
the attempt the chip just called too late, which is what used to happen:
a 10 ms send retried at a 4 ms default, failing precisely on the slow
hosts that raised the delay. An explicit retry delay is honoured as
given, and a configured retry of `0` disables retries.

### Embedding a transmit timestamp

- It implies `DW1000_TX_DELAYED_START`, whether or not you pass it. The
  value embedded is a programmed time, so sending immediately would put
  a future instant in a frame already gone.
- The timestamp must fit inside the frame. An offset leaving fewer than
  5 bytes (or 8, at `_64BIT`) is refused with `DW1000_TX_ERR_TIMESTAMP`.
- The frame you hand in is **written in place**, at the same offset, so
  it must be writable. A Ruby string or any shared or frozen buffer
  needs a copy first.
- The embedded value equals what `TX_STAMP` reports on completion,
  antenna delay included. Comparing the two is a genuine self-check, and
  it is what lets a receiver learn the transmit instant without a second
  exchange.

### The payload ceiling is the frame ceiling less the CRC

`dw1000_tx_get_frame_maxsize()` gives the largest frame the chip can
carry: 127, or 1023 only when the build has proprietary long frames
*and* the radio is configured for them. With the automatic CRC the
largest payload you may pass is that less `DW1000_CRC_LENGTH`, because
the driver adds the two bytes before the ceiling applies. A longer
payload is refused with `DW1000_TX_ERR_FRAME_SIZE`.

`dw1000_tx_fctrl()`, for a caller writing `TX_FCTRL` itself, refuses a
length past `dw1000_tx_get_frame_maxsize()` the same way, and an
offset past the 10-bit `TXBOFFS` field (1023): it returns
`DW1000_TX_ERR_FRAME_SIZE` and leaves `TX_FCTRL` as it was, so its
return is checked before `dw1000_tx_start()`.

### Two errata worth knowing

**TX-1, handled.** A delayed send whose time falls just after the TXPUTE
window used to be dropped with neither `HPDWARN` nor `TXPUTE` raised and
no TX-done event, so the driver reported success for a frame that never
left. The driver now forces the TX clock on before `TXDLYS|TXSTRT` and
releases it on completion. Nothing for a caller to do.

**RX-1, handled, and unreachable by default anyway.** A TX buffer write
past index 127, followed by a send, while a frame sits unread in the
second receive buffer, corrupts that frame's 129th octet. The send
functions refuse such a transmit while a frame is being read out or
stands unread on the chip, so an ordinary caller cannot hit it.

Two things worth knowing if you drive the transmitter yourself.
`dw1000_tx_write_frame_data()` does **not** enforce it: it returns void
and cannot know a send will follow, so a caller using it with
`dw1000_tx_fctrl()` and `dw1000_tx_start()` owns the constraint. And it
cannot arise at all without proprietary long frames, since
`dw1000_tx_get_frame_maxsize()` is otherwise 127, which caps the payload
at 125 and the highest index written at 124.

## Receiving

### The driver does not re-arm the receiver for you

After an error or a timeout the receiver is left off. Re-enabling it is
the callback's job, or `RXAUTR`'s if you set `cfg->rxauto`. Decawave's
driver re-enables inside its ISR; this one does not, deliberately, so
that a host decides when to listen again.

### A polling host reads the frame out, then acknowledges it

A host that polls `dw1000_rx_is_status_done()` instead of calling
`dw1000_process_events()` reads the frame out first, then calls
`dw1000_rx_clear_status_done()`, the order `rx_ok` has inside a pass.
The acknowledgement can enable the receiver (`rx_keep_on`, a
`dw1000_rx_start()` recorded over a send): single buffered into the one
buffer the frame is in, where the next frame overwrites it. Double
buffered under `rxauto` it toggles the host onto the other buffer. A
frame read after the acknowledgement may be the next one.

```
poll   dw1000_rx_is_status_done()      RXFCG
read   dw1000_rx_get_frame_length(), dw1000_rx_read_frame_data(), ...
ack    dw1000_rx_clear_status_done()   receiver back, buffer released
```

### `dw1000_process_events()` returns whether anything was handled

Not whether the status word was non-zero. An overrun is handled,
reported through `rx_error`, and stripped from the status, and the call
still returns `true`. A host driving its interrupt acknowledgement off
that value gets the overrun case right.

### The preamble timeout is not a hard deadline

UM §7.2.40.9: an unconfirmed preamble detection suspends the countdown
by at least one PAC plus 32 symbols. Back
`dw1000_rx_set_timeout_preamble()` with the SFD and frame-wait timeouts
rather than relying on it alone.

### `-INFINITY` means "no estimate", not "very weak"

`dw1000_rx_get_power_estimate()` divides by the preamble accumulation
count, which can legitimately be zero, and which a failed SPI read also
produces. Both outputs are then set to `-INFINITY`: it cannot be
mistaken for a reading, it orders correctly against any threshold, and
it survives `dw1000_rx_power_correction()` unchanged. Returning a
plausible number instead would hand you a believable lie.

## Double buffered receive

Worth reading as a whole before turning `cfg->dblbuff` on.

> [!IMPORTANT]
> For a three-frame exchange, the node that must hear the last frame
> needs this. A single-buffered responder hears the first and the
> middle frame and never the last, with every drop counter at zero: the
> read-out window is simply deaf, and `rxauto` does not cover it. A
> double-buffered one resolves every exchange. A sender that pauses
> before a frame nothing times removes the need, which is what the
> probe's REPORT does. `DW1000.md`, "A single-buffered receiver is deaf
> while its frame is read out", carries the measurements.

Both modes carry a ranging shift. Each end's buffering moves the
asymmetric double-sided estimate by about two centimetres, and the two
ends' shares add, to about five with both switched; which mode is
closer to the true distance is not established. Compare distances taken
in the same mode. See `DW1000.md`, "Double buffering shifts the measured
distance by about two centimetres at each end, and the two add".

### `rx_keep_on`: the driver keeps the receiver on

With `cfg->rx_keep_on` set, `dw1000_process_events()` ends every pass by
enabling the receiver again if the host wants it on and nothing has it
up: after an error, a timeout, an overrun, a single buffered good frame,
and a completion whose send did not ask for a response. The host wants it
on from its first `dw1000_rx_start()` until `dw1000_txrx_off()`;
`dw1000_txrx_idle()` before a send does not count as stopping. The
receiver stays off only while a send is on the air, and the pass that
handles that send's completion brings it back. The callbacks then re-arm
nothing, and the receiver reset UM 4.1.6 asks for is applied where the
receiver is brought back. In a pass this is the one place the policy
writes `RXENAB`, after every callback of the pass has run, so the order
of the branches above it does not matter to it.

Outside a pass, a call that leaves the transceiver idle with no
completion to come puts the receiver back before it returns:

| Call                                   | Leaves the transceiver idle when                         |
|----------------------------------------|----------------------------------------------------------|
| a send function                        | it is refused: too long, too late, a lead or mode refused |
| `dw1000_tx_start()` of a delayed send  | it answers `DW1000_TX_ERR_TOO_LATE`                      |
| `dw1000_configure()`                   | always: the tuning ends on a `TRXOFF`                    |

Whoever took the receiver down does not matter: the call itself, the
host's own `dw1000_txrx_idle()`, or an earlier send whose unprocessed
completion the call took over. A host that drives the transmitter by
hand therefore idles the transceiver again before it retries a
`dw1000_tx_start()` found too late: a start written into a listening
receiver is dropped. Single buffered, over a frame landed and not yet
reported, the restart is left to the pass due for that frame. From a
callback the pass does it, after every callback; only a send that took
down itself a receiver that was up, under `rx_keep_on` and double
buffered, with a buffer free, puts it back from inside one.

`dw1000_txrx_idle()` is not one of those calls: it is how a host stops
the receiver before a send, so it leaves the receiver down. With no
send, no pass and none of the calls above after it, the receiver stays
down; a host that idles and then wants to listen calls
`dw1000_rx_start()`.

A `dw1000_rx_start()` issued over a send on the air is recorded and
honoured at the completion, and returns 0, under either policy;
`DW1000_RX_ERR_BUSY` is never returned any more. A recorded start whose
completion never gets a pass is honoured by the call that ends the wait
for it, as in the table above: a refused send that took the completion
over, or the `dw1000_configure()` that cancelled the send. Delayed and
found late there, it is reported as the pass reports it, by `rx_error`
with `HPDWARN` alone, called from inside that call. A Ruby binding's engine
runs under the policy and has no re-arm of its own left; the probe and
firmware applications still drive the receiver themselves.

### `rxauto` is a separate bit, and a host that sends keeps it off

`cfg->dblbuff` and `cfg->rxauto` are independent. `rxauto` becomes
`SYS_CFG`'s `RXAUTR`, written once by `dw1000_initialise()`; `dblbuff`
is what makes `dw1000_process_events()` write `RXENAB` itself in the
good-frame path, before calling `rx_ok`. Neither bit covers a timeout,
so an `rx_timeout` callback re-arms for itself either way.

`RXAUTR` re-enables the receiver behind the host's back, and one place
that matters: between the transceiver-off a host issues before a send
and the send's `TXSTRT`. When that off cuts a reception, the chip
raises the error and, with `RXAUTR` set, has the receiver back on
within the hundred-odd microseconds the frame write takes; a `TXSTRT`
written while the receiver is enabled is dropped, no transmit flag ever
raised, and the host waits for a completion that never comes. The
measurement, with `dblbuff` set and two nodes sending at each other, is
in `DW1000.md`, "RXAUTR re-enables the receiver after a receive error,
in every buffer mode". So a host that sends, and re-arms
from its `rx_error` and `rx_timeout` callbacks as every host here
does, leaves `rxauto` clear; the bit buys such a host nothing. The
sniffer, which never sends, keeps it; the probe and firmware applications
no longer do.

### The `rx_ok` contract changes

Two obligations, both absolute:

1. **Do not re-enable the receiver.** The driver already did, before
   calling you, so that the next frame lands in the other buffer while
   you read this one out.
2. **Read everything you need before returning.** `RX_BUFFER`,
   `RX_TIME`, `RX_FQUAL`, `RX_TTCKI` and `RX_TTCKO` all swing with the
   buffer pointer, which the driver toggles as soon as the callback
   returns. A host that only queues the event and reads the frame later
   gets the previous frame's data with the current frame's length.

### Read out in the callback, but do the work outside it

Obligation 2 says read everything before returning; it does not say
*process* it there, and the two pull in opposite directions. The
callback is open while the receiver is already armed and the next frame
is landing in the other buffer, so anything slow inside it is time the
following frame's read-out is waiting on, and a third frame arriving
while both buffers are held is the overrun below.

The shape that resolves it, in `probe/src/exchange.c` and again in
`sniffer/app/unix/capture.c`: the callback does the SPI read-out into a
ring of slots and returns; whatever costs real time (a `sendmsg(2)`, a
classification, a write to a file) happens afterwards, from the loop,
on what the ring holds. A monotonic count of frames captured indexes the
ring (`seq % depth`), the producer never refuses, and a consumer that
has fallen more than the depth behind detects it on its next read and
counts the loss.

A single slot instead of a ring is not enough: a peer's answer arriving
between two waits is silently discarded, which costs the whole exchange.
`probe` needs a lock around both ends because its producer is on the
port's event thread; an application whose producer and consumer are the
same thread needs none.

### A frame your own send cut is a receive error

Your own `TRXOFF` before a send can terminate a peer's frame after its
payload and its CRC are in and before the leading-edge run, which is
what writes `RX_TIME`: the chip posts `RXFCG` for that frame all the
same, never posts `LDEDONE`, and leaves `RX_TIME` holding the stamp of
an earlier reception into the same buffer. The `TRXOFF` of the driver's
own send path causes it as much as a `dw1000_txrx_off()` of yours, and
there is nothing to wait for, the bit never coming up afterwards: two
soaks measured that by waiting for it 46 times and never once seeing it
(`DW1000.md`, "A TRXOFF between RXFCG and LDEDONE leaves the frame
without its timestamp, and the IC pointer where it was").

The driver reports such a frame through `rx_error`, with `RXFCG` set
and `LDEDONE` clear in the status word it hands you, and offers no
payload for it. The timestamps are not the frame's, no consumer
surveyed on 2026-09-19 tested the bit, and a distance computed from
some earlier reception's stamp looks plausible and is wrong, so the
frame is not offered as a good one at all.

You need change nothing: every host already re-arms from `rx_error` and
counts it, and this arrives as one more of them. A host that wants to
count these apart tests those two bits in its `rx_error`, `RXFCG` set
with `LDEDONE` clear, which no other error carries. A node that only
listens never sees one, the cut being its own `TRXOFF`. On the three
duplex soaks of 2026-09-19 it was 5 deliveries in 4482, 11 in 4415 and
13 in 4507.

The driver toggles nothing for such a frame, `ICRBP` not having moved,
so the buffers stay where they are and the frame after it is reported
normally.

### Two registers the read-out needs do not swing

`DRX_RXPACC_NOSAT` and `LDE_THRESH` are absent from UM table 7, so there
is one live instance of each and the next frame's LDE run overwrites
them. The driver samples both for the frame being reported, and the
accessors that need them (`dw1000_rx_get_power_estimate()` and
`dw1000_rx_get_info()`) use the sampled values. Nothing for a caller
to do, but it explains why `max_noise` is not a live read in this mode.
`dw1000_rx_get_lde_threshold()` is the getter for `LDE_THRESH` alone
(`max_noise`), without the other registers
`dw1000_rx_get_info()` reads.

Double buffered with `rxauto` set, `DRX_RXPACC_NOSAT` is not sampled:
the chip clears it when it re-enables the receiver. Both power
estimates are then `-INFINITY`, unknown rather than computed, because
assuming no saturation would rest on what the manual leaves unsaid
(see "What the driver does not do").

### `rx_rearm_stamp`: dating the re-arm, for the probe

Double buffered, the pass enables the receiver again before the
read-out. With `rx_rearm_stamp` set in `dw1000_config_t`, it reads
`SYS_TIME` right after that `RXENAB` write, and `rx_ok` gets it from
`dw1000_rx_get_rearm_time()`: one SPI access more per good frame,
after the enable. The read follows the write, so the stamp is an upper
bound on the re-arm. A frame for which the pass wrote no `RXENAB` (one
beside the host's own completion, with a send pending, or under
`RXAUTR`, whose re-enable is the chip's own) has
`DW1000_RX_REARM_NONE`. Its purpose is the probe's measurement of how
long the receiver stays off after a frame; leave it clear otherwise.

### An overrun is reported as a receive error

A third frame arriving while both buffers are held is an overrun. The
driver turns the transceiver off, resets the receiver, re-aligns the
pointers, issues `HRBPT` (which is the only thing that clears `RXOVRR`,
UM §4.3.5) and calls `rx_error` with `RXOVRR` in the status. Re-arm as
you would for any other error.

An overrun also corrupts the good frames received before it: their
`RX_FINFO`, `RX_TIME` and `RX_FQUAL` are to be discarded (UM §4.3.5).
A frame handed to `rx_ok` is void when `rx_error` with `RXOVRR` follows
it in the same `dw1000_process_events()` call: its length, timestamp
and quality values may be corrupted, and so may what the host read from
it inside `rx_ok`. The two are tied by the order of the pass:

| When `RXOVRR` is seen | Frames reported first | `rx_error` with `RXOVRR` |
|---|---|---|
| at the pass's entry | none | before any `rx_ok` |
| after `rx_ok`, before the toggle (UM fig. 14) | the one frame of that `rx_ok` | after it, same call |

Polled, the equivalent is `dw1000_rx_clear_status_done()`: a frame the
host read out before that call is void when the call reports `rx_error`
with `RXOVRR`, found either in its first status read or after its
status clear, before the toggle.

The recovery works, and a node that takes an overrun goes on receiving.
A test that reported otherwise was measuring itself: its flood finished
before the receiver's stall ended, and it outran the
one-frame-at-a-time send discipline so almost none of it transmitted.
See `DW1000.md`, "An overrun is recoverable, and recovery is a receiver
reset".

### `dw1000_rx_start()` syncs the buffer pointers

Only when they have come apart for no reason. The sync reads the whole
status word, and a misalignment that carries `RXFCG` or `RXDFR` is a
frame the chip has completed into the host's buffer and nobody has
processed, not a fault to repair: the pointers are left as they are,
since the toggle would hand that frame back to the chip unread. A start
over a queued frame keeps it, and the `dw1000_process_events()` that
follows reports it.

`DW1000_RX_NO_DBLBUFF_SYNC` is therefore not needed for either case the
driver can recognise: a frame being read out is covered by `rx_held`, and
a frame reported by the chip and not yet reported to the host by the test
above. The flag remains for a host doing its own sequencing.

## Measuring the SPI cost of a frame

`DW1000_WITH_SPI_COUNT` (default 0) only counts: every register
access adds its octets, SPI header included, and one access to two
counters in `dw1000_t`, read with `dw1000_spi_count_get()`. A call's
cost on the bus is the difference of two readings around it. No clock
is read, so the times of the calls measured are not touched: two adds
per access. The probe's `spitime` role reports its octets from it,
and needs it.

`DW1000_WITH_PROFILING_SPI` (default 0) times every SPI transfer on the
port's cycle clock, counts it and its octets (SPI header and data),
for three paths. Time and count are kept apart: each access has a
fixed host cost the bus clock does not show.

```text
 dw1000_process_events()                          one pass
 ├─ SYS_STATUS read ─┐
 ├─ read-out, clear ─┤ held: the pass's kind is not known yet
 ├─ rx_ok ───────────┤──── "callback" part
 │   └─ dw1000_tx_send() ── tx path only; the pass pauses
 ├─ tx_done ─────────┤
 └─ re-arm ──────────┘
    good frame reported? ── yes: one rx sample (driver + callback)
    completion reported? ── yes: one done sample
                         └─ neither: other passes + 1, nothing sampled
```

| Path | One sample is                                                 | Not sampled             |
| ---- | ------------------------------------------------------------- | ----------------------- |
| rx   | an event pass that reported a good frame                      | other passes (counted)  |
| tx   | a `dw1000_tx_send()`, `dw1000_tx_sendv()` or `dw1000_tx_extended_vsendv()` returning 0 | refused sends (counted) |
| done | an event pass that reported a send's completion and no frame  | other passes (counted)  |

A pass that reported both a frame and a completion is an rx sample.
A done sample's PSDU is the length of the driver's last send. A
transfer outside every path (a `dw1000_rx_start()` of the host) is not
counted. Per path: frames, PSDU, access and octet ranges, a histogram
of the time per frame (256 buckets of 8.192 us, 2.097 ms) and the sums,
rx split into driver and callback.

```c
dw1000_spi_profile_t p;
char line[1024];                    /* holds any line */

dw1000_spi_profile_get(dw, &p);     /* under the guard of the passes */
dw1000_spi_profile_format(line, sizeof(line), &p);
dw1000_spi_profile_reset(dw);       /* also done by dw1000_init() */
```

The line is written straight into `line`, so the call's stack is one
`vsnprintf()` and the driver's own frames, which `make tests` holds
under 512 bytes.

The line, on one line (`<dw1000/dw1000.h>` says what each figure is):

```text
SPI rx: N=n, psdu a-b B, accesses a-b, octets a-b,
time p50/p95/p99/max a/b/c/d us (over 2097 us: k),
total D+C=A acc, D+C=O B, D+C=T us; tx: N=n, psdu a-b B,
accesses a-b, octets a-b, time p50/p95/p99/max a/b/c/d us
(over 2097 us: k), total A acc, O B, T us; done: N=n, psdu a-b B,
accesses a-b, octets a-b, time p50/p95/p99/max a/b/c/d us
(over 2097 us: k), total A acc, O B, T us;
other passes P, refused sends R
```

The emulation test's line, 441 bytes (`tests/emulation/spi_profile.c`):

```text
SPI rx: N=3, psdu 22-22 B, accesses 5-7, octets 42-50, time p50/p95/p99/max 3/3/3/3 us (over 2097 us: 0), total 11+6=17 acc, 53+81=134 B, 5+1=6 us; tx: N=4, psdu 22-22 B, accesses 3-3, octets 28-28, time p50/p95/p99/max 9/22/22/22 us (over 2097 us: 0), total 12 acc, 112 B, 34 us; done: N=4, psdu 22-22 B, accesses 2-2, octets 10-10, time p50/p95/p99/max 2/2/2/2 us (over 2097 us: 0), total 8 acc, 40 B, 5 us; other passes 0, refused sends 2
```

It grows with the figures' digits: 988 bytes with every figure at its
type's maximum, so a 1024 byte buffer holds any line; a shorter one
gets the line cut, as `snprintf()` cuts.

> [!WARNING]
> The time sums are printed as `unsigned long`. Where a long is 32 bits
> (a Cortex-M), a path's sum wraps past 2^32 us, about 71 minutes of SPI
> time: reset the profile (`dw1000_spi_profile_reset()`) before that.

The port supplies the clock: `DW1000_CYCLE_CLOCK`,
`_dw1000_cycles_get()` and `_dw1000_cycles_hz()` in its
`<dw1000/osal.h>` (Zephyr, Unix, emulation, null); elsewhere the option
stops the build. On Zephyr the port starts the clock when
`dw1000_initialise()` sets the low SPI speed, and the clock is either:

| Devicetree                                  | Clock                                 | Times      |
| ------------------------------------------- | ------------------------------------- | ---------- |
| chooses `decawave,dw1000-profile-counter`   | that counter, 32 bits                 | elapsed    |
| no such choice                              | the timing API (DWT on a Cortex-M)    | CPU only   |

On an nRF52840 the counter is a TIMER at prescaler 0, 16 MHz:

```dts
/ { chosen { decawave,dw1000-profile-counter = &timer3; }; };
&timer3 { status = "okay"; prescaler = <0>; };
```

The DWT counter stops while the core sleeps in WFI, and a thread
waiting for an SPI transfer sleeps: a transfer then counts only the
CPU's own time around it. A counter that is not ready or not 32 bits
wide stops the node with `k_panic()` at the first `dw1000_initialise()`.

## Holding blocks on: a test of the chip

`DW1000_WITH_TEST_FORCE` (default 0; Zephyr `CONFIG_DW1000_TEST_FORCE`)
adds `dw1000_test_force()`, which holds blocks on until it is called
again, the idle included, and `dw1000_test_force_read()`, which reads
the two registers back. It is an experiment on what the chip's clock
depends on, not a mode to run a node in.

| Flag                    | Register, field (UM)                  | Value                 |
| :---------------------- | :------------------------------------ | :-------------------- |
| `DW1000_TEST_FORCE_SYS` | `PMSC_CTRL0` `SYSCLKS` [1:0] (§7.2.50.1) | 2, the 125 MHz PLL |
| `DW1000_TEST_FORCE_RX`  | `PMSC_CTRL0` `RXCLKS` [3:2] (§7.2.50.1)  | 2, the 125 MHz PLL |
| `DW1000_TEST_FORCE_PLL` | `RF_CONF` `PLLFEN` [15:13] (§7.2.41.1)   | 0x7                |
| `DW1000_TEST_FORCE_LDO` | `RF_CONF` `LDOFEN` [20:16] (§7.2.41.1)   | 0x1F               |

A block left out of the flags goes back to the sequencer (its field at
0); 0 gives every block back. The transmitter's own enable is not
offered: forced on outside a frame, it could radiate. The call is
refused while a send is pending. The driver keeps the set: the
accumulator read, which returns the receive clock to the sequencer,
puts a forced one back, and the delayed send's TX clock (Errata TX-1)
leaves the other fields alone. A reset gives every block back first,
since the manual does not say whether it clears `RF_CONF`. The probe's
`seq send --force` uses it.

## What the driver does not do

Absences worth knowing before you design around them:

- **No sleep or deep sleep.** The pieces that look like support are
  inert: `dw->sleep_mode` is accumulated and never written to
  `AON_WCFG`, `AON_CFG1` is cleared but never uploaded with `UPL_CFG`,
  and `TX_ANTD` is not preserved across a sleep (UM §7.2.26). Adding an
  entry point means finishing all three.
- **Two clock drifts, not one.** `dw1000_rx_get_clock_drift()` comes
  from the receiver's timing tracking (`RXTOFS` over `RXTTCKI`), and
  `dw1000_rx_get_carrier_drift()` from its carrier recovery integrator
  (`DRX_CAR_INT`), a finer estimate of the same offset; `DESIGN.md`
  compares the two. Both give positive for a transmitter that runs
  fast; the raw `RXTOFS` of `dw1000_rx_get_time_tracking()` is the
  other way round, positive for a fast receiver, whatever UM §7.2.22's
  example says. Like the frame, read them in `rx_ok`: double buffered,
  the integrator is the driver's sample for this frame only until the
  callback returns. With `rxauto` set, double buffered, the chip clears
  the integrator before it can be read, and
  `dw1000_rx_get_carrier_drift()` returns NAN. It clears
  `DRX_RXPACC_NOSAT` too, which decides the SFD adjustment of the
  preamble count, so `dw1000_rx_get_power_estimate()` gives -INFINITY
  for both powers there; the raw values of `dw1000_rx_get_diagnostics()`
  remain, for a host that takes the saturation question on itself.
- **The event counters, the accumulator read and the temperature
  corrections are compile-time options, off by default**
  (`DW1000_WITH_EVENT_COUNTERS`, `DW1000_WITH_ACCUMULATOR`,
  `DW1000_WITH_TEMP_COMPENSATION`). Their entry points do not exist
  until the option is set.
- **The host latency of delayed sends is `DW1000_WITH_PROFILING`,
  off by default**: a histogram of each first attempt of
  `dw1000_tx_extended_sendv()`, from the read that dates it to the end
  of its TXSTRT, kept beside the too-late counters and zeroed with them
  (`dw1000_tx_get_latency()`, `dw1000_tx_latency_format()`). Off, none
  of it is compiled, the dating read included.
- **`SYS_STATE` (0x19) is read in one place**, the dropped-send
  diagnosis, and only when a send is pending with no transmit flag. The
  IDLE preconditions this file states in prose could be checked against
  it rather than asserted, at a read per send.

## Release notes

For each release, what a host must act on: an API that changed or went,
a default that moved, a callback that now means something else. Fixes
that need nothing from the host are not listed. Versions 1.3.0 and 1.3.1
were never tagged and are folded into 1.4.0.

### 1.11.2

- The probe's `SEQRX` line gains `rxtofs=` and `rxttcki=`, the frame's
  timing tracking (`RXTOFS` sign-extended, `RXTTCKI`), after `carint=`:
  the values the `TWR` line gives as `init_rxtofs` and `init_rxttcki`,
  already read in `rx_ok`, no register read more. `seq-analyse.rb`
  reads lines by key and adds a `track_ppm` column, the tracking step
  of each condition's events; `-` on logs without the keys.

### 1.11.1

- Behaviour change: a probe `twr resp` waits 10 s for each POLL after
  the first, against 2 s (`poll_timeout_us`). An initiator that stops
  mid-run leaves its responder waiting up to 10 s before its `END`.
- Behaviour change: the initiator's `--gap` must let the responder
  lose 3 POLLs in a row (`DW1000_PROBE_TWR_POLLS_LOST_MAX`) and still
  hear the next: four gaps and attempts below the responder's wait.
  At the defaults `--gap` goes up to 2357999us, 2355999us with
  `--ss --cir`, against 1857999us. One POLL lost, a 1 s gap and the
  2 s wait ended the responder's run while the initiator went on.

### 1.11.0

- `dw1000_read_temp_vbat()` refuses while the receiver is up
  (`PMSC_STATE` RX or RX WAIT): it returns false and writes nothing. A
  read with the receiver on returns VBAT hundreds of millivolts low,
  and the offset outlasts the receiver for up to some 250 us on some
  chips (`DW1000.md`). Take the receiver down and wait 1 ms before the
  read. Each call costs one `SYS_STATE` read more.
- The probe reads every die value idle, 1 ms after its receiver stops.
  The responder's REPORT carries the value read after the exchange
  before: `resp_temp`, `resp_vbat` and `resp_die_pmsc` are one
  exchange old, and absent from a run's first record.
- Every probe console line ends in its trailer, `*N:CRC`: N counts the
  run's lines from 1 at `SETUP`, CRC is zlib's CRC-32 of the octets
  before the `*`. A reader splits on the last `*`. A command word
  holding a `*` is refused. A port's OSAL now provides
  `dw1000_console(line, trailer)`; `dw1000_emit()` is the library's.
- The Zephyr probe writes a line of any length whole: a CIR line no
  longer vanishes under `CONFIG_LOG_PRINTK`.
- The probe's `twr` `END` lines account for every exchange. The
  responder's adds `response_failed=`, `no_final=` and
  `uncounted_answered=`, its five outcomes adding up to `polled=`; the
  initiator's adds `uncounted=`, `uncounted_ok=` and
  `uncounted_no_response=`. The older keys are unchanged.

### 1.10.0

- The probe's SFD has no default: a command that sends or listens
  (every role but `temperature`, `check` without `--air`, and the
  read-backs `info`, `config`, `power`) is refused without
  `--sfd=decawave` or `--sfd=standard`, before the chip is touched. A
  board's shell applies it per command, whatever an earlier one gave.
  A command line that ran on the standard SFD by default now needs
  `--sfd=standard`.
- Zephyr's `CONFIG_DW1000_PROPRIETARY_SFD` says what it does: it
  compiles the Decawave SFD in and sets no default.

### 1.9.2

- `dw1000_configure()` and `dw1000_radio_is_valid()` refuse a bit rate
  and preamble length with no UM Table 32 `DRX_TUNE1b` row: 850 kbps at
  64 symbols, 110 kbps at 1024 or fewer, 850 kbps and 6.8 Mbps above
  1024. A configuration that took one now gets -1.
- Double buffered with `rxauto` set, `rxpacc_nosat` reads 0 on every
  frame and `dw1000_rx_get_power_estimate()` gives -INFINITY for both
  powers: the chip clears `DRX_RXPACC_NOSAT`, which decides the SFD
  adjustment (`DW1000.md`). The carrier drift was NAN there already. A
  host that needs either keeps `rxauto` clear.
- `port/cf2`, `port/chibios`, `port/mynewt` and `port/zephyr` define
  `DW1000_SPI_ERROR()` and `DW1000_SPI_ERROR_CLEAR()` over their
  `spi->error`. The driver clears it at the start of
  `dw1000_read_temp_vbat()` and `dw1000_tx_measure_lead()`: a host that
  reads the field itself reads it before those calls.
- `dw1000_rx_get_lde_threshold()` is new: `LDE_THRESH` alone, the
  `max_noise` of `dw1000_rx_get_info()`.
- `DW1000_WITH_TEST_FORCE` (Zephyr `CONFIG_DW1000_TEST_FORCE`, default
  off) adds `dw1000_test_force()` and `dw1000_test_force_read()`.
- The probe is reworked, with no compatibility with earlier commands or
  logs: one option grammar, from a table in the library; every run's
  log names its options, its build and its results (`SETUP`, `PARAMS`,
  `END`); `rxoffstep` becomes `seq send` and `seq receive`, `smoke`
  becomes `check`, `spitime` splits into `calls` and `events`, `dsend`
  and `rxclear` are new; a short address is hex only. REPORT is 62
  octets, carrying `LDE_THRESH` as `max_noise`: both ends of a twr pair
  run the same build. `seq send --force` needs `DW1000_WITH_TEST_FORCE`.

### 1.9.1

- Double buffered, `RXAUTR` clear: a start of the driver's own (a
  restore, the reconcile) writes no `RXENAB` over a good frame not yet
  reported, the pointers apart, when a start was written over that
  frame since it landed and the receiver is down since. Spank's
  prepare (`dw1000_txrx_idle()`, then `dw1000_tx_clear_status_done()`)
  hit it: the restore's `RXENAB` cleared a bad-FCS frame that receiver
  had taken in the other buffer, never reported. The start is now
  recorded and made at the end of the frame's pass, after the toggle
  that hands the host the `RXFCE`, as the pass holds its own enable off
  in that case; the swinging interrupts are unmasked for the frame if
  held. One `SYS_MASK` write and no `RXENAB` there, and the send that
  follows starts with the receiver down; any other restore writes the
  same SPI sequence as before.
- Double buffered, `RXAUTR` clear: a frame's pass writes no early
  `RXENAB` when a start was written over that frame since it landed
  and a `TRXOFF` has taken that receiver down since
  (`dw1000_txrx_idle()` while a send is on the air, or before the
  pass). That receiver was on the other buffer; a bad-FCS frame it
  took there, invisible to the pass, was cleared by the enable and
  never reported. The receiver is now enabled at the end of the pass,
  after the toggle, as beside a completion: that start finds the
  `RXFCE` and the error's pass reports it through `rx_error`. A pass
  with no start between its frame landing and the pass writes the same
  SPI sequence as before.
- An immediate send from a receiver that is up (`RX`, `RX_W4R`, or
  `RXAUTR`) writes `TX_FCTRL` and `TX_BUFFER` with the receiver still
  listening (UM 2.12 §3.5.2, p. 30), then its idle's `TRXOFF` and the
  `TXSTRT` as two consecutive SPI accesses. Before, the idle came first
  (`SYS_MASK` 0, `TRXOFF`, a status read double buffered, the mask
  restore) and the frame after it: four or five accesses with the
  radio off, 70 to 85 µs on a Pi at about 17 µs an access. The idle's
  status read and its `SYS_MASK` write now follow the `TXSTRT`, the
  transmit wake folded into that write, and its `SYS_MASK` write of 0
  is gone. A long frame started more than about 100 µs after the radio
  stopped loses its data at the peer on the Pis (`DW1000.md`, "A long
  frame sent more than about 100 µs after a TRXOFF loses its data").
  Unchanged: a send with the receiver already off, a delayed send,
  `AUTOACK`, and double buffered a frame longer than 128 octets (Errata
  RX-1's read after the `TRXOFF`). A frame that lands while the frame
  is written stands for a pass, as one landing before the `TRXOFF`
  always did.

### 1.9.0

- The probe's `ROSTEPRX` line gains `carint=`, the frame's raw
  `DRX_CAR_INT`, after `rx=`; `-` when the driver reports it lost. The
  rxoffstep receiver reads it in `rx_ok`: one register read more per
  frame, single buffered. `rxoffstep-analyse.rb` reads lines by key and
  skips it.

- An optional SPI error hook: a port's `<dw1000/osal.h>` may define
  `DW1000_SPI_ERROR(spi)` and `DW1000_SPI_ERROR_CLEAR(spi)`; without
  them no error is reported, as before. `dw1000_read_temp_vbat()` clears
  it at its start and answers `false` when a transfer failed during it;
  `dw1000_tx_measure_lead()` answers `DW1000_TX_ERR_SPI`. `port/unix`
  defines it over its `spi->error`, `port/emulation` too.
- Double buffered, `RXAUTR` clear: a CRC error that lands in the other
  buffer while a frame stands unreported, before a send, is reported
  (`rx_error`) and the receiver reset. The completion's pass toggled
  onto it after clearing `RXPRD`, `RXSFDD` and `RXPHD`, and its closing
  start's `RXENAB` cleared the `RXFCE`, never reported. A start of the
  driver's own (a restore, the reconcile) now waits for an `RXFCE` with
  no detect bit and no `RXFCE` handled since the last enable, as for any
  error standing; it unmasks the swinging interrupts for it if held.
  One `SYS_MASK` write and no `RXENAB` there; a pass with no such error
  writes the same SPI sequence as before.
- The same CRC error under a host that masks its interrupts through
  each pass (`dw1000_interrupt(mask, false)` before
  `dw1000_process_events()`, `true` after, as the nodes do) is
  reported too. Inside the pass `dw->sys_mask` read the `RXFCE` as
  masked, and the closing start enabled over it. The reconcile now
  takes the whole mask as unmasked inside a pass, as a host's start
  does. No SPI access changes for a host that does not mask there.
- Double buffered, `RXAUTR` clear: a frame's pass writes no early
  `RXENAB` when a start was written over that frame since it landed,
  the receiver still up and the start not delayed. That start's
  receiver is on the other buffer already; a bad-FCS frame it took
  there, invisible to the pass, was cleared by the enable and never
  reported. Its `RXPRD`, `RXSFDD` and `RXPHD` are left standing, and
  the pass that follows the toggle reports it through `rx_error`. A
  pass with no start between its frame landing and the pass writes
  the same SPI sequence as before.
- Double buffered, `dw1000_configure()` over a CRC error left standing
  while a send held the swinging interrupts out of the mask (its
  completion taken by no pass yet) unmasks them: the error's pass
  comes, and the receiver it puts back waits for it instead of being
  enabled over it, the error lost. One `SYS_MASK` write more, there
  only.
- Double buffered, `RXAUTR` clear: a CRC error whose frame lands after
  a good frame's pass writes its early `RXENAB` and before that pass
  clears `RXPRD`, `RXSFDD` and `RXPHD` is reported (`rx_error`,
  `rx_bad_frame`) and the receiver reset. Its `RXFCE`, with no detect
  bit and the pointers on one buffer, was taken for the chip's record
  of an error already reported and dropped from the word: no
  `rx_error`, the interrupt line left high, and the receiver down until
  the next enable. That record is now recognised only after an `RXFCE`
  was reported by a pass or cleared by a `TRXOFF`, with no receiver
  enable since. No SPI access more.
- Double buffered, a `dw1000_rx_start()` or a send that takes over the
  completion of a response-expected send no pass has taken unmasks the
  swinging interrupts (`MRXDFR`, `MRXFCG`, `MRXFCE`, `MLDEDONE`):
  `WAIT4RESP`'s receiver is up. A CRC error landed on that receiver
  raised no interrupt, and the start's `RXENAB` cleared it, never
  reported. One `SYS_MASK` write more there, none when the `TXFRS`
  unmask made for the send is released with it.
- `dw1000_interrupt()` with `MTXFRS` in its bitmask, set or cleared,
  replaces the driver's own unmask of `TXFRS` for a send whose
  completion owes a pass (a receiver restart under `rx_keep_on`, a
  start recorded over the send, a double buffered `WAIT4RESP`). A host
  that unmasked `TXFRS` while such a send was pending, as one that
  masks and unmasks its whole `SYS_MASK` around every pass does, found
  it masked again after the completion. A host that masks `TXFRS`
  during such a send now gets no interrupt for its completion: the
  receiver restart waits for the next pass. No SPI access more.
- Double buffered, `dw1000_txrx_off()` with both buffers held (two
  frames landed, neither reported) gives both back, as the overrun
  recovery does: `HRBPT`, a `SYS_STATUS` read, and a second `HRBPT` if
  the pointers are apart. Its clear does not take on the host's buffer:
  the older frame stood, and the next frame after an enable overran
  both. The same three accesses are paid by an off over the chip's
  record of its last reception (`RXFCG` with the pointers on one
  buffer and no detect bit), where the two toggles leave the pointers
  as they were.
- Double buffered, a pass that reports a CRC error and leaves the
  receiver down holds the swinging interrupts out of the mask: the
  error's `RXFCE` stands on as the chip's record, the pointers on one
  buffer, which no status clear takes. Unmasked over it, `IRQS` and the
  line stayed up with nothing to report, every pass after it finding
  nothing, until the next receiver enable. An error pass that enables
  the receiver again (`rx_keep_on`, a recorded start) writes `SYS_MASK`
  once more, at that enable; a good frame's pass is unchanged.
- Double buffered, an error or timeout pass that takes the receiver
  down reads `SYS_STATUS` once less: the receiver reset's wait for a
  frame held takes the word the `TRXOFF`'s mask hold has read, the
  receiver off, instead of a read of its own. With nothing standing in
  that word but the chip's record of a CRC error, the next
  `dw1000_rx_start()` from the host reads no `SYS_STATUS` before its
  enable either. The error pass's SPI sequence changes; a good frame's
  pass is unchanged.
- Double buffered, the pass that reports a response beside its
  send's completion (`RX_W4R`) reads `SYS_STATUS` once after its
  `TRXOFF` when the swinging interrupts were held already (the send
  made after the receiver went down), as it did when they were not. A
  frame `WAIT4RESP`'s receiver took after the pass's first read, both
  buffers then held, went undetected: the clear wiped it, never
  reported. One `SYS_STATUS` read more in that pass only.
- Double buffered, a send longer than 128 octets tests Errata RX-1
  again once its idle has taken the receiver down: a frame landed
  between the first test's `SYS_STATUS` read and that `TRXOFF` is now
  refused (`DW1000_TX_ERR_BUFFER_HELD`), the receiver put back as for
  any refusal. One `SYS_STATUS` read more per such send where the idle
  wrote a `TRXOFF`; builds with `DW1000_WITH_PROPRIETARY_LONG_FRAME`
  only.
- `dw1000_rx_set_autoack()` sets or clears `SYS_CFG`'s `AUTOACK` in the
  chip and in the driver's copy. `SYS_CFG` is the driver's, as
  `SYS_MASK` is: an `AUTOACK` a host writes to the chip itself is
  cleared by the next `dw1000_rx_set_timeout()` or `dw1000_configure()`.
- `dw1000_configure()` drops a frame received and not yet reported,
  with every receive event standing, at the `TRXOFF` that ends its
  tuning: no `rx_ok` runs for it, its report using the new radio's
  constants. Not inside a pass, nor double buffered with both buffers
  held. One `SYS_STATUS` read more per configure. A host that
  reconfigures while receiving loses that frame.
- The event pass's timeout and error branches clear only the receive
  bits of the status word the pass read. A frame, an error or a
  timeout landing after that read stands for the next pass, where it
  was cleared unreported; the receiver reset is then owed to the start
  that follows that frame's pass. One `SYS_STATUS` read more on those
  branches, with the receiver off, to tell (none over a send in flight).
- `dw1000_interrupt_get_mask()` returns the driver's copy of the mask
  and makes no SPI access; the driver never reads `SYS_MASK` back. A
  host that writes `SYS_MASK` itself, not through
  `dw1000_interrupt()`, is no longer seen by it.
- `dw1000_config_t::rx_rearm_stamp` (default clear) and
  `dw1000_rx_get_rearm_time()`: double buffered, the system time read
  right after the event pass's receiver re-enable, for a measurement.
  One SPI access more per good frame when set.
- Double buffered, a frame reported beside the completion of a send
  that expected a response is taken for that response, and the pass
  now turns that send's `WAIT4RESP` receiver off before the callbacks:
  a send made from them reaches the air, and a frame that receiver was
  taking in during that pass is lost, unreported.
- Under `rx_keep_on`, outside a pass, a refused send puts the receiver
  back, whoever took it down: the send, the host's own
  `dw1000_txrx_idle()`, or an earlier send whose unprocessed completion
  it took over. So does a `dw1000_tx_start()` answering
  `DW1000_TX_ERR_TOO_LATE`, and `dw1000_configure()`. A host that
  idled, then retries a raw `dw1000_tx_start()` found too late, idles
  again first: the receiver is listening by then. A restoring call
  costs one `SYS_STATUS` read (single buffered) and the `RXENAB`.
- So does a polling host's `dw1000_tx_clear_status_done()`, the send
  being over for it there with no pass to follow.
- Single buffered, under `rx_keep_on`, a send refused from inside a
  callback (`rx_ok`, `rx_timeout`, `rx_error`, `tx_done`) no longer
  starts the receiver at once: the end of the pass does, after every
  callback. From `rx_ok` beside a response-expected send's completion,
  that enable would have been written over the frame being read.
- A send found never to have begun ends with a `TRXOFF` that keeps the
  pending events, before `tx_dropped` runs: a receiver the start was
  written into is turned off, where it was left listening under a
  state of idle and dropped the next send too. `rx_keep_on` brings it
  back; another host starts it again. Three SPI writes per dropped
  send.
- Single buffered, a response-expected send over which a receive error
  or timeout is handled unmasks `TXFRS` until its completion when
  `MTXFRS` is masked: the completion raises the interrupt, and its pass
  applies the UM 4.1.6 receiver reset to the `WAIT4RESP` receiver.
  Without `tx_done` registered no callback runs for it. One `SYS_MASK`
  write there and one at the completion.
- So does a response-expected send made while that reset is still owed
  from an error or timeout handled over an earlier send, no
  `dw1000_rx_start()` between.
- The completion's pass that applies that owed reset reads
  `SYS_STATUS` once more first, and leaves the reset owed to the next
  `dw1000_rx_start()` when the `WAIT4RESP` receiver has stopped on a
  frame, an error or a timeout since the pass began: that frame is
  reported by the next pass, not discarded by the reset.
- `dw1000_tx_clear_status_done()` applies that owed reset too, where
  the response-expected send's receiver was left listening without it:
  one `SYS_STATUS` read, then the receiver is taken down, reset and
  enabled again, unless it has already stopped on a frame, an error or
  a timeout.
- A polling host's `dw1000_rx_clear_status_done()` books the reception
  it acknowledges. After a good frame
  `dw1000_tx_is_expecting_response()` answers false, and the state is
  idle (not double buffered with `rxauto`, where the chip enables the
  receiver again by itself). After an error or a timeout with no send
  on the air the state is idle (after an error or an `RXPTO` under
  `rxauto` it stays receiving). A receiver `rx_keep_on` keeps on, or a
  `dw1000_rx_start()` recorded over a send, is then enabled: one
  `SYS_STATUS` read (single buffered) and the `RXENAB`, as for
  `dw1000_tx_clear_status_done()`.
- Under `rxauto`, a preamble detection timeout (`RXPTO`) acknowledged
  by `dw1000_rx_clear_status_done()` leaves the state receiving: UM
  §7.2.6 (p. 73) has `RXAUTR` re-enable the receiver after every
  reception failure but the frame wait timeout (`RXRFTO`), and UM
  §4.1.5 (p. 34) counts `RXPTO` as one. After `RXRFTO` the state is
  idle.
- A `dw1000_rx_start()` recorded over a send is made by a refused send
  that took that send's completion over, and by a `dw1000_configure()`
  that cancelled the send, where it was left unmade. A delayed one
  found late is reported by `rx_error` (`HPDWARN` alone) from inside
  that call.
- Double buffered, while the receiver is down the `SYS_MASK` written to
  the chip leaves out `MRXDFR`, `MRXFCG`, `MRXFCE` and `MLDEDONE`, and
  they are written back when the receiver is up again; the driver's
  copy keeps them. A host reading `SYS_MASK` from the chip sees the
  reduced mask; `dw1000_interrupt_get_mask()` does not.
- Double buffered, a response-expected send made with `MTXFRS` masked
  unmasks `TXFRS` until its completion: the completion raises the
  interrupt, and the host calls `dw1000_process_events()` for it (or
  `dw1000_tx_clear_status_done()`) before the response can raise its
  own. Without `tx_done` registered no callback runs for it.
- `dw1000_initialise()` refuses `xtrim` above `0x1F`, which it used to
  cut to its five bits with `dw->xtrim` reporting the value given.
- A send refused as too long (`DW1000_TX_ERR_FRAME_SIZE`) or under
  Errata RX-1 (`DW1000_TX_ERR_BUFFER_HELD`) writes nothing to
  `TX_BUFFER`: those checks run before the payload is written. So do
  the extended send's own refusals of an embedded timestamp, which
  write neither `TX_FCTRL` nor `TX_BUFFER`: the lead of either attempt
  (`DW1000_TX_ERR_LEAD`), the mode (`DW1000_TX_ERR_MODE`) and the
  offset (`DW1000_TX_ERR_TIMESTAMP`).
- An extended send whose retry lead is not longer than the preamble
  and SFD airtime is refused with `DW1000_TX_ERR_LEAD` before its
  first attempt, even when that attempt would have been in time. The
  retry lead is the one given with `DW1000_TX_DELAYED_RETRY_DELAY`,
  or the configured one left over from a shorter preamble. A retry
  lead of `0` still disables the retry.
- A fixed lead given in microseconds (`dw1000_tx_lead_fixed()`) is
  rounded up to ticks, no longer truncated: one tick more for four
  values in five, and the lines read back the microseconds given.
- Single buffered, a receiver reset owed from an error handled over a
  response-expected send is no longer applied by re-enabling the
  receiver once the response is in: it stays owed to the next start,
  and the receiver is idle after the exchange.
- `DW1000_CLR_FLG()` and `DW1000_SET_VAL()` keep the bits above 31 of a
  64-bit value whatever the type of the flag or mask, and
  `DW1000_SET_VAL()` shifts its value at the register's width: a
  `uint8_t` or `int` value reaching bit 31 is no longer undefined.
- Double buffered, `rx_bad_frame` reads the failed frame's own
  `RXPACC_NOSAT`, carrier integrator and LDE threshold, where it was
  handed the last good frame's: three SPI reads before the callback,
  only when it is registered.
- MyNewt: the `DW1000_WITH_*` settings in `syscfg.yml` are `1` or `0`.
  newt writes a value into `syscfg.h` as given, and `TRUE` in an `#if`
  reads as `0` unless something defines it; a target that sets them
  `TRUE` sets them `1` instead.
- A payload too long for any frame is refused `DW1000_TX_ERR_FRAME_SIZE`
  before the Errata RX-1 test, where a frame held made it
  `DW1000_TX_ERR_BUFFER_HELD`.
- Single buffered, a `dw1000_rx_start()` made over a frame landed and
  not yet reported no longer enables the receiver over it: the start is
  recorded, as over a send, and made by the pass that reports the
  frame, after `rx_ok`. It returns 0 at once; a delayed one found late
  by then is reported by `rx_error` (`HPDWARN` alone). One `SYS_STATUS`
  read per `dw1000_rx_start()` while the receiver has been up since the
  last frame reported or the last `dw1000_txrx_off()`; none for a start
  made from `rx_ok`.
- A send refused for its arguments (`DW1000_TX_ERR_FRAME_SIZE`,
  `DW1000_TX_ERR_BUFFER_HELD`, `DW1000_TX_ERR_MODE`,
  `DW1000_TX_ERR_TIMESTAMP`, `DW1000_TX_ERR_LEAD`) is refused before
  the send idles the transceiver, and changes nothing: a `WAIT4RESP`
  receiver stays up, its response reported, and a completion standing
  is left to its pass, no longer taken over. Such a send made while
  one is on the air answers that refusal, not `DW1000_TX_ERR_BUSY`.
- A completion that `dw1000_txrx_idle()` kept over a send in progress
  is consumed by the next send or `dw1000_tx_start()` and counted by
  `dw1000_tx_get_consumed()`, where that start wiped it uncounted. One
  `SYS_STATUS` read at that start; `dw1000_t` gains `tx_kept`.
- A `dw1000_rx_start()` made over a receive error or timeout not yet
  reported, its interrupt unmasked, no longer enables the receiver for
  that event's pass to turn off again: the start is recorded, as over a
  send, and made by that pass after the UM 4.1.6 receiver reset. Both
  buffer modes. Double buffered, one `SYS_STATUS` read per
  `dw1000_rx_start()` while the receiver has been up since the last
  `dw1000_txrx_off()`, when a receive error or timeout is unmasked.
- Single buffered, after a response-expected send whose completion was
  taken outside a pass (`dw1000_tx_clear_status_done()`, a send or a
  start made over it), the next good frame leaves the state at
  "expecting a response" (`dw1000_tx_is_expecting_response()` true)
  unless the receiver is wanted, the frame being possibly one from
  before the send. The next send then pays its `TRXOFF`. Not when the
  send was made with no receiver up since the receive flags were last
  known clear (after `dw1000_txrx_off()`), `rxauto` and `AUTOACK` off:
  the frame is then the response, and the state is idle.
- A polling host's `dw1000_rx_clear_status_done()` after such a
  completion keeps that state the same way, `rxauto` off, where it
  booked idle over the `WAIT4RESP` receiver still up behind a frame
  from before the send, and the next send was dropped into it. Under
  `rxauto` it books idle as before. With the receiver wanted
  (`rx_keep_on`, or a `dw1000_rx_start()` recorded over the send) it
  turns the transceiver off instead, keeping the events, and enables
  the receiver, where it was left down: the `TRXOFF`'s three SPI
  writes more.
- A send abandoned on the air (`dw1000_txrx_idle()`, or any `TRXOFF`
  the driver writes over a send in progress) has `TXFRB`, `TXPRS` and
  `TXPHS` cleared with it; `TXFRS` is kept. One `SYS_STATUS` write
  there when nothing else was cleared.
- Double buffered, a frame reported with both buffers held and the
  receiver left down (beside a completion, or over a send) keeps
  `RXDFR`, `RXFCG` and `LDEDONE` out of its status clear, and the
  second frame is reported by the next pass, where it was lost. One
  `SYS_STATUS` read and one `SYS_MASK` write more in that pass.
- Double buffered, a `TRXOFF` that keeps the events
  (`dw1000_txrx_idle()`, a send from a listening receiver) keeps
  `MRXDFR`, `MRXFCG`, `MRXFCE` and `MLDEDONE` in `SYS_MASK` while a
  good frame or a CRC error stands unreported: the line and
  `dw1000_pending_interrupt()` stay up for it. One `SYS_STATUS` read
  per such `TRXOFF` written with the receiver up.
- A `dw1000_rx_start()` that applies an owed UM 4.1.6 receiver reset
  to a receiver that is up (the `WAIT4RESP` receiver of a completion
  it takes over) turns it off first, keeping the events. Three SPI
  writes there.
- A pass whose status word carries both a receive timeout and a
  receive error turns the receiver off and resets it once, before
  `rx_timeout` and `rx_error`, not once before each: a receiver
  started from `rx_timeout`, or by a start recorded over a send, is
  left up.
- Double buffered, under `rx_keep_on`, a send refused from `rx_ok`
  once a second frame has landed during it (both buffers held) no
  longer enables the receiver over the buffer being read, where a third
  frame overran both; the end of the pass enables it, and the next pass
  reports the second frame. One `SYS_STATUS` read per send refused from
  `rx_ok` after taking down that receiver.
- Double buffered, a delayed send refused as too late
  (`DW1000_TX_ERR_TOO_LATE`) keeps `MRXDFR`, `MRXFCG`, `MRXFCE` and
  `MLDEDONE` in `SYS_MASK` while a good frame or a CRC error stands
  unreported, as a `TRXOFF` that keeps the events does: the next pass
  reports it, where the line fell until the next `dw1000_rx_start()`.
  One `SYS_STATUS` read per such refusal with the group unmasked.
- A polling host's `dw1000_tx_clear_status_done()` that leaves the
  `WAIT4RESP` receiver listening spends a `dw1000_rx_start()` recorded
  over that send, as the completion's pass does: the acknowledgement of
  the response (`dw1000_rx_clear_status_done()`) no longer enables a
  second receiver. A start recorded over the send stands when that
  receiver has already stopped on a frame, an error or a timeout. One
  `SYS_STATUS` read per polled acknowledgement that finds the receiver
  up, with a start recorded or `rx_keep_on` set.
- `dw1000_tx_clear_status_done()` that applies an owed receiver reset
  reads `SYS_STATUS` once more after its `TRXOFF`, and leaves the
  receiver off, the state idle and the reset owed when a response, an
  error or a timeout landed after its first read: that response is the
  host's to read, no longer reset and enabled over.
- Under `rxauto`, `dw1000_rx_clear_status_done()` after an error or a
  timeout other than `RXRFTO` turns off the receiver `RXAUTR` enabled
  again, keeping the events, before the UM 4.1.6 reset, then enables
  it: the `TRXOFF`'s three SPI writes, one `SYS_STATUS` read (two
  double buffered) and the `RXENAB` more.
- Double buffered under `rxauto`, `dw1000_rx_clear_status_done()` after
  a good frame toggles the host onto the other buffer (`HRBPT`), where
  the next frame was never reported and the one after overran both.
  The receive events are cleared with the interrupts masked, `RXDFR`,
  `RXFCG` and `LDEDONE` left out, as the pass clears them. One
  `SYS_STATUS` read, two `SYS_MASK` writes and the `HRBPT` write more.
  The frame is read out before the acknowledgement.
- Double buffered, `dw1000_rx_clear_status_done()` over a standing
  `RXOVRR` (a third frame landed with both buffers held: under
  `rxauto`, or after `dw1000_rx_start()` calls over frames not yet
  read) recovers the overrun as `dw1000_process_events()` does: both
  buffers dropped, the receiver reset, `rx_error` called with the
  status word, then a receiver `rx_keep_on` keeps on put back. The
  host was left with `RXOVRR` standing and no frame reported again.
- `dw1000_t` gains fields (`sys_mask`, `rx_rearm_time`, `rx_delayed`,
  `rx_irq_held`, `rx_pass`, `rx_exposed`, `rx_w4r_taken`,
  `rx_w4r_alone`): a host that
  sizes or copies it rebuilds.
- A send made while the receiver is owed a restart at its completion
  (`rx_keep_on`, or a `dw1000_rx_start()` recorded over a send) unmasks
  `TXFRS` until that completion whenever `MTXFRS` is masked, `tx_done`
  registered or not: with `tx_done` registered and `TXFRS` masked by
  the host (`dw1000_interrupt()`), no pass ran at the completion and
  the receiver stayed down. One `SYS_MASK` write at the send and one
  at the completion.
- Single buffered, a frame unreported is `RXFCG`, no longer `RXDFR`: a
  `dw1000_rx_start()` over a frame failed on its FCS whose `RXFCE` is
  masked enables the receiver at once, where it was recorded for a
  pass that never came and the receiver stayed down. A send refused
  under `rx_keep_on` puts the receiver back over it the same way.
- With the LDE loaded, a pass that finds `RXDFR` with none of `RXFCG`,
  `RXFCE`, `LDEDONE` and `LDEERR` (UM 7.2.17, p. 88: the LDE code is
  not running) takes the receiver down, resets it and calls `rx_error`
  with that word, where nothing was reported.
- Double buffered with `rxauto` clear, a frame reported with both
  buffers held (a `dw1000_rx_start()` over an unread frame and a second
  frame in, or a frame in after the pass beside a completion) no longer
  has the receiver enabled before `rx_ok`, where a third frame landing
  during `rx_ok` overran both: the end of the pass enables it, after
  the toggle. A frame on the air during `rx_ok` is lost there instead.
- Double buffered, `dw1000_rx_clear_status_done()` after a good frame
  toggles the host onto the other buffer (`HRBPT`) with `rxauto` clear,
  and under `rxauto` over a send on the air, as it does under `rxauto`
  otherwise: a polling host's second response-expected exchange in a
  row read the first response again, or nothing, and the frame after
  overran both buffers. The same masked clear, `RXOVRR` test and
  `HRBPT` as the pass; one `SYS_STATUS` read, two `SYS_MASK` writes and
  the `HRBPT` write more per acknowledged frame.
- The UM 4.1.6 receiver reset is written only by a start, the receiver
  off and no frame held, the overrun recovery's excepted. An error or a
  timeout reported beside a frame (by the pass, or acknowledged by
  `dw1000_rx_clear_status_done()`) turns the receiver off and owes the
  reset to the next start. A start with the reset owed and a frame
  held waits for that frame's pass, and its end writes the reset, then
  the enable: a `dw1000_rx_start()` returns 0, recorded as over a send.
  Double buffered, a frame reported while the reset is owed, or beside
  an error or a timeout, no longer has the receiver enabled before
  `rx_ok`: the end of the pass enables it. Under `rx_keep_on` the
  receiver is no longer back before `rx_error` when a frame landed in
  the other buffer during `rx_ok`; it is back after that frame's pass.
  One `SYS_STATUS` read per start or reconcile with the reset owed.
  So does the `AUTOACK` turn-off at a response-expected send's
  completion: beside a frame held the reset is owed, not written; one
  `SYS_STATUS` read there.
- Double buffered, a frame reported with both buffers held (a burst of
  two under `rxauto`, or a `WAIT4RESP` receiver enabled over a frame
  not yet reported) reports its single-instance values as unknown:
  `DRX_RXPACC_NOSAT`, `DRX_CAR_INT` and
  `LDE_THRESH` already hold the newer frame's. `rxpacc_nosat`,
  `max_noise` and `dw1000_rx_get_carrier_integrator()` read 0,
  `dw1000_rx_get_carrier_drift()` NAN, both power estimates
  `-INFINITY`. They were the newer frame's values. Three register reads
  fewer for that frame.
- Double buffered, a good frame standing unreported when the driver
  enables the receiver over it (a `dw1000_rx_start()`, or the end of a
  pass, as after both buffers held) keeps its own `DRX_RXPACC_NOSAT`,
  `DRX_CAR_INT` and `LDE_THRESH` with `RXAUTR` clear: the frame is the
  last to land, and the driver samples the three just before the
  enable, whose effect on them the manual does not say. Three register
  reads, only on such an enable, both buffers held after it or not.
  Under `RXAUTR` that frame reports them unknown.
- `dw1000_rx_start()` over a receiver the state has up writes no
  `RXENAB` when the receiver is listening: its `SYS_STATUS` read shows
  no frame, error or timeout, and one `SYS_STATE` read, only then, has
  `PMSC_STATE` RX or RX WAIT. An enable written there cleared a frame
  or an error landing after the read, never reported, the error's UM
  4.1.6 reset skipped. Idle (an enable the chip never took), the status is
  read again and the enable written. A delayed start, one written
  before, `RXWTOE` set or a reset owed take that receiver down first,
  cutting a reception in progress, and read the status again: one
  `TRXOFF` and one `SYS_STATUS` read more.
- A receive event that second read shows and the first did not (a
  frame, an error, a timeout landed during the start) is left to its
  pass, the start recorded as over an unreported event: the enable
  that followed cleared it (UM 7.2.17). No SPI access more.
- Double buffered with `RXAUTR` clear, no call enables the receiver
  with both buffers held (a `dw1000_rx_start()` over two frames not
  reported, `dw1000_configure()`'s or a refused send's restore): a
  third frame would overrun both (UM 4.3.5). The start is recorded,
  and made at the end of the frames' pass. No SPI access more: the
  status word the start reads already tells.
- The receiver put back by the driver itself (`dw1000_configure()`, a
  refused send, a polled acknowledgement, the end of a pass) is not
  enabled over a receive error or timeout standing with its interrupt
  unmasked: the start is recorded and made by that event's pass, as a
  `dw1000_rx_start()` over it already was. Double buffered, `RXFCE`
  without a detect bit is the chip's record of a failed reception and
  does not count. No SPI access more.
- Single buffered, no start enables the receiver over a frame the
  status word it reads shows standing, the driver's own included (the
  end of a pass that found a frame landed during it): the enable
  cleared the frame's flags (UM 7.2.17), and it was never reported.
  The start is recorded and made by that frame's pass. Single
  buffered, `RXFCG` standing is always a frame: the chip's stale record
  is a double buffered thing. No SPI access more.
- After an overrun's recovery no frame of either buffer is reported:
  the recovery aligns the buffer pointers whatever the host's buffer
  shows, where a frame the overrun corrupted (UM 4.3.5) kept the host
  on it and the next pass reported it. No SPI access more.
- Double buffered, a frame `WAIT4RESP`'s receiver takes during the
  pass that reports another beside the send's completion is reported
  by the next pass. The pass took both buffers as held only from its
  status read, so its clear wiped that frame's flags and two toggles
  handed it back to the chip unreported. The status read the `TRXOFF`
  already makes says both are held now; `dw1000_t` gains
  `rx_off_status`, internal. The older frame's `DRX_RXPACC_NOSAT`,
  `DRX_CAR_INT` and `LDE_THRESH` are then reported unknown, as with
  both buffers held. No SPI access more.
- Double buffered under `RXAUTR`, the event pass writes no `RXENAB`
  for a good frame when the receiver was up through it: the chip has
  enabled it again itself (UM 7.2.6 (a)). The write cut a reception
  begun after the pass's status read (UM 7.2.14), that frame lost. One
  SPI write less per frame; `dw1000_rx_get_rearm_time()` answers
  `DW1000_RX_REARM_NONE` there, no write to date. Single buffered,
  where `RXAUTR` leaves the chip idle after a good frame (UM 7.2.6
  (b)), nothing changes.
- A delayed send refused as `DW1000_TX_ERR_TOO_LATE` clears `TXFRB`,
  `TXPRS` and `TXPHS` with it, as `dw1000_txrx_off()` does over a send:
  refused on `TXPUTE`, its preamble may have begun before the `TRXOFF`,
  and a later start the chip drops inherited the standing `TXFRB`,
  taken for that send on the air: every send after it answered
  `DW1000_TX_ERR_BUSY`. One `SYS_STATUS` write more per refusal.
- Documented: a frame handed to `rx_ok` is void when `rx_error` with
  `RXOVRR` follows it in the same `dw1000_process_events()` call; polled,
  when `dw1000_rx_clear_status_done()` reports it (UM §4.3.5). No change
  to the driver.
- `dw1000_read_temp_vbat()` answers false, `temp` and `vbat` left as
  they were, when both `TC_SARL` bytes read 0x00 (a failed read per the
  OSAL) or 0xFF (a bus returning all ones). It answered true with a
  temperature and voltage computed from them.
- `DW1000_TX_ERR_SPI` (-8), new: `dw1000_tx_measure_lead()` answers it
  when a trial's `SYS_TIME` read cannot be a counter value (any of its
  nine low-order bits set, all ones among them: UM §7.2.8 has them
  always zero) or the read after the send is not between the dating
  read and the read after the `TRXOFF` (zeros, a failed read). It took that read for a sample, which
  could move the lead's 99th percentile. Retry; suspect the bus if it
  repeats.
- Double buffered, RXAUTR clear, a restore (the polled acknowledgement
  `dw1000_tx_clear_status_done()`, a refused send, `dw1000_configure()`)
  or the pass's reconcile no longer enables the receiver over a CRC
  error standing unreported with its interrupt unmasked: it is recorded
  and made by that error's pass, which reports it (`rx_error`,
  `rx_bad_frame`) and resets the receiver (UM §4.1.6). The enable
  cleared it unreported: `RXFCE` was judged with its detect bits,
  which `SYS_MASK` never carries, through the mask. A host that idles
  and acknowledges before each send (Spank) met it. No SPI access more.
- Double buffered, the pass no longer reports the chip's record of a
  failed reception (`RXFCE` with the buffer pointers on one buffer and
  no detect bit) as a second CRC error after the pass that reported it.
  No SPI access more.
- Double buffered, RXAUTR clear, a second enable over the same
  unreported frame before its pass (a second idle and
  `dw1000_tx_clear_status_done()`, a refused send's restore) keeps the
  `DRX_CAR_INT` and `DRX_RXPACC_NOSAT` sampled at the first: that frame
  was handed another reception's. Three SPI reads less on that second
  enable.
- Double buffered, `dw1000_rx_is_status_done()` no longer shows `RXFCG`
  for the chip's record of its last reception (the buffer pointers on
  one buffer, no detect bit): a polling host read a frame that was not
  there. No SPI access more.

### 1.8.1

- `DW1000_WITH_SPI_COUNT` (Zephyr `CONFIG_DW1000_SPI_COUNT`): every
  register access adds its octets, SPI header included, and one access
  to two counters, read with `dw1000_spi_count_get()`. No clock is
  read; 8 bytes in `dw1000_t`.
- `DW1000_WITH_PROFILING_SPI`: each path counts its octets (per frame,
  minimum to maximum, and the total, with the `rx_ok` callback's
  share); `dw1000_tx_send()` and `dw1000_tx_sendv()` are profiled as
  sends; a `done` path holds the event pass that reports a send's
  completion and no frame; each path prints p50, p95, p99 and max.
  The line from `dw1000_spi_profile_format()` is up to 988 bytes: give
  it a 1024-byte buffer. The profile takes about 3.4 KiB in
  `dw1000_t`.
- The probe's two-way roles are `twr init` and `twr resp`, printed
  `role=twr end=init|resp`. The verbs `twr_init` and `twr_resp` are
  refused, naming the new form. `dw1000_probe_role_end()` is new;
  `dw1000_probe_role_lookup()` takes the end word.
- `spitime` needs `DW1000_WITH_SPI_COUNT`: without it the role
  compiles to nothing, and the Unix probe's build stops. `--clock` is
  gone, with `dw1000_probe_spitime_params::clock` and
  `enum dw1000_probe_spitime_clock`: the run is on the host's clock.
- `spitime` operations: the driver's event pass (`txdone`, `rxpass`,
  `rxpass_min`, the minimal read-out of a ranging stack), the
  latencies `eof2cb_rx` and `eof2cb_tx` (a frame's end to its callback,
  on the chip's clock) and `turnaround` (`rx_ok` to its reply
  accepted), and `dxstamp10`. `dxstamp`, `rxread12` and `txwrite12` are
  gone.
- `SPIOP` lines: one per path, a path being the octets and accesses
  the call put on the bus; `call=` names the driver call the line
  times; `bytes=` is the driver's count; `unfinished=`, `other=` and
  `aired=` count the samples of those outcomes; `floored=` counts the
  samples the empty median takes to 0. The banner adds `clock_kind=`,
  `opt=`, `sched=` and `governor=`. Double buffered, the role waits
  for two frames before its operations.

### 1.8.0

- The probe gains the `spitime` role: `probe spitime COUNT` times each
  low-level driver operation, one driver call per sample, on the node it
  runs on. `--clock=host` (the default: the port's cycle clock, or
  `dw1000_now()`) or `--clock=chip` (the chip's `SYS_TIME`). It prints a
  `SPITIME` banner and one `SPIOP` line per operation: the octets the
  call puts on the bus and the count, median, P99, minimum and maximum
  in ns, every sample net of the `empty` line's median. It first listens
  up to 2 s for one frame (`frame=` in the banner). API:
  `dw1000/probe/spitime.h`, `dw1000_probe_spitime_run()`,
  `DW1000_PROBE_ROLE_SPITIME`. A board shell adds the role to offer it.
- Zephyr: `CONFIG_DW1000_CYCLE_CLOCK` gives the port's cycle clock
  without the SPI profile; `CONFIG_DW1000_PROFILING_SPI` selects it.
- `twr_resp` times its RESPONSE three ways: at once (the default),
  `--reply-lead=US` (a delayed send at the POLL's RX timestamp plus US)
  or `--reply-wait=US` (the host waits US from the rx_ok, then sends).
  REPORT gains the mode and US after every existing field: its payload
  is 46 octets, and `DW1000_PROBE_TWR_PAYLOAD_MIN` and `--payload`'s
  floor move from 55 to 60. The TWR, TWRR and READY lines gain `reply=`
  and `reply_us=`. `DW1000_PROBE_RECORD_MAX` is 1018,
  `DW1000_PROBE_TWRR_MAX` 416.
- A 1.8.0 initiator drops a 1.7.x responder's REPORT as short: upgrade
  both ends of a ranging pair together. A 1.7.x initiator still reads a
  1.8.0 responder's REPORT.
- `rxoffstep-analyse.rb` skips a line that only starts with a frame's
  fields (the Unix probe's `TX power:` line) instead of counting it
  damaged.

### 1.7.1

- The probe's advance role is renamed `rxoffstep`: `probe rxoffstep
  send|receive`, its banner `RXOFFSTEP`, its lines `ROSTEPTX` and
  `ROSTEPRX`, `probe/tools/rxoffstep-analyse.rb`, and in the API
  `dw1000/probe/rxoffstep.h`, `dw1000_probe_rxoffstep_*`,
  `DW1000_PROBE_RXOFFSTEP_*` and `DW1000_PROBE_ROLE_RXOFFSTEP`. A board
  shell calling the role's API changes with it. The analyser still reads
  the `ADVTX` and `ADVRX` lines of older logs.
- The sender takes `--cancel` (a C send, armed and taken back, never on
  the air) and `--dsweep=MS,...` (a D frame at each lead, every lead in
  one run). Its parameters gain `cancel`, `dsweeps` and `dsweep_us`, its
  result `cancelled` and `aired`; a shell's summary line prints them.
- An X or C send that went out at its instant before being taken back is
  logged `status=aired` and left out of the analysis. A cycle count
  whose frame numbers would wrap 32 bits, and a swept lead within the
  preamble airtime, are refused.
- The analyser takes several receivers' logs of one run
  (`TX.LOG RX.LOG [RX.LOG ...]`), and its first line reads `sent N,
  cancelled M`. Its 95 % interval is now symmetric in ranks, a hair
  narrower than before.

### 1.7.0

- On the nRF52840 the Zephyr port sends a register access of up to 64
  octets as one SPI buffer (`CONFIG_DW1000_SPI_ONE_BUFFER_MAX`, 32
  before; the rest of the Nordic family keeps 32): every thread that
  reads or writes a register takes 32 bytes more stack for a write and
  64 for a read. Set the option back to 32 to keep the 1.6 stacks.
- The Unix probe takes its options after the role's arguments too, the
  order a board's shell takes: `probe advance send 150 --rxon` as well
  as `probe --rxon advance send 150`.
- `tools/advance-analyse.rb` skips a log line that does not parse (a
  console that dropped characters) and names it on its header line
  (`damaged tx ... rx ...`), where it stopped.

### 1.6.2

- On Zephyr, a counter the devicetree chooses as
  `decawave,dw1000-profile-counter` times the SPI profile, and its times
  are then elapsed time, sleep included. Without the choice the profile
  keeps the timing API (the DWT cycle counter on a Cortex-M), which
  stops while the core sleeps in WFI.
- The probe's advance role: every receiver-off event of the cycle (X,
  Y, W, V and the long D) spans the long lead, now 17 ms by default
  (16 ms before, for W, V and the long D). The short lead must be at
  least 1 ms and below the long one; `--leads` outside that is refused.
  `tools/advance-analyse.rb` reports medians, a 95 % interval and an
  outlier count in place of the mean, its drift a median too.

### 1.6.1

- `dw1000_spi_profile_format()` writes the line straight into its
  buffer: its own frames take 140 bytes on Cortex-M4, where 1.6.0 took
  1064 and overflowed a 2 KiB Zephyr shell thread.

### 1.6.0

- A port provides `_dw1000_ioline_pull_low()` and
  `_dw1000_ioline_release()`: `dw1000_hardreset()` pulls RSTn low and then
  releases it, never driving it high (DW1000 datasheet, RSTn). A port
  written against 1.5.0 adds both.
- `dw1000_hardreset_check()` is new: the reset of `dw1000_hardreset()`,
  reading DEV_ID while RSTn is held and after its release, so a host can
  prove the reset line reaches the chip.
- `DW1000_WITH_PROFILING_SPI` (default 0, Kconfig
  `CONFIG_DW1000_PROFILING_SPI`) adds `dw1000_spi_profile_get()`,
  `dw1000_spi_profile_reset()` and `dw1000_spi_profile_format()`, and
  2240 bytes to `dw1000_t` (amd64). A port that wants it defines the cycle clock
  (`DW1000_CYCLE_CLOCK`); the ones in this tree without it (chibios,
  cf2, mynewt) stop the build with the option on.
- New optional callback `cb.rx_bad_frame`, for a frame that failed its
  CRC; `rx_error` is still called after it, and `NULL` changes nothing.
- `dw1000_tx_fctrl()` returns `int`: `DW1000_TX_ERR_FRAME_SIZE` for a
  length past the maximum or an offset above 1023, where it clamped.
- `rx_error` can carry `DW1000_FLG_SYS_STATUS_HPDWARN` alone, for a
  recorded delay the event pass dropped.
- With `lde_loading = 0` a good frame reaches `rx_ok`; it reached
  `rx_error`.
- `DW1000_WITH_PROPRIETARY_SFD` defaults to 0 when undefined (the
  standard IEEE SFD); a build that wants the Decawave SFD defines it
  as 1. The Decawave SFD and the standard one do not hear each other.
- A send that embeds a timestamp with `DW1000_TX_NO_AUTO_CRC` is refused
  with `DW1000_TX_ERR_MODE`, and so is an embedded send naming no byte
  order or no size.
- A send longer than 128 octets, double buffered, is also refused with
  `DW1000_TX_ERR_BUFFER_HELD` while a frame has landed and is not yet
  reported.
- `dw1000_tx_get_frame_airtime()` returns `uint64_t` ticks, no longer
  saturated at `UINT32_MAX`; a `uint32_t` holding it truncates frames
  longer than 67 ms.
- `dw1000_read_temp_vbat()` returns `bool`: false, with nothing written,
  while a send is pending.
- `dw1000_tx_power_to_05db()` returns `UINT8_MAX` for a `TX_POWER` word
  whose output is off.
- `dw1000_tx_measure_lead()` answers `DW1000_TX_ERR_LEAD` for no trial
  or no sample buffer; `dw1000_tx_lead_t` is declared in
  `<dw1000/dw1000_send.h>`.
- `dw1000_txrx.c` (in `DW1000_SOURCES_CORE`) and `dw1000_format.c` (in
  `DW1000_SOURCES_SEND`) are new sources: a consumer that lists the
  sources by hand adds both.
- `DW1000_WITH_PROFILING_TXSTRT` (default 0, needs
  `DW1000_WITH_PROFILING`) adds `dw1000_tx_get_latency_to_txstrt()`, a
  second latency histogram ended at a read right after the TXSTRT
  write: one more system time read per delayed send, after the
  transmit is started, and 1048 bytes more in `dw1000_t`.
  `dw1000_tx_latency_to_txstrt_format()` prints it as the first part
  of `dw1000_tx_latency_format()`'s line, as `to TXSTRT`.
- No entry point is called from an interrupt handler (each does SPI),
  and the host serialises every call on one `dw1000_t`.
- `dw1000_rx_get_diagnostics()` is new: a frame's raw `RXPACC`,
  `DRX_RXPACC_NOSAT`, `FP_INDEX`, `FP_AMPL1-3`, `STD_NOISE` and
  `CIR_PWR`, in a `dw1000_rxdiag_t`.

### 1.5.0

- A too-late first attempt with the retry disabled returns
  `DW1000_TX_ERR_TOO_LATE` where it returned `DW1000_TX_ERR_LEAD`.
- On the Nordic nRF family the Zephyr port sends a small register access
  as one SPI buffer (`CONFIG_DW1000_SPI_ONE_BUFFER_MAX`), which costs
  stack in every thread that reads or writes a register.
- `dw1000_t` grows by the three too-late counters.

### 1.4.0

- `dw1000_rx_get_clock_drift()` changes sign: positive when the
  transmitter runs fast.
- `dw1000_configure()` returns `int` (0, or -1 for an invalid radio
  setting, with nothing written); it was `void`.
- `dw1000_configure()` keeps its own copy of the radio settings; the
  struct no longer has to outlive the call.
- The send and receive start functions answer distinct negative codes
  (`DW1000_TX_ERR_*`, `DW1000_RX_ERR_TOO_LATE`); `DW1000_TX_ERR_TOO_LATE`
  keeps the value -1, and is the only one more lead time can cure.
- The compile-time delayed-send leads are gone, and with them
  `DW1000_TX_DELAYED_MS` and the Zephyr options that fed them: a host
  sets the lead with `dw1000_tx_set_default_delay()` or per send with
  `DW1000_TX_DELAYED_DELAY`, and until it does there is none. A lead at
  or below `dw1000_tx_get_preamble_airtime()` is refused.
- The retry delay is one and a half times the delay; a caller naming
  only `DW1000_TX_DELAYED_DELAY` no longer gets the compile-time retry.
- The manual transmit power range is 30.5 dB in 2.5 dB coarse steps,
  not 33.5 dB in 3 dB ones: a request above it is clamped.
- `DW1000_WITH_DWM1000_EVK_COMPATIBILITY` is removed (it added about
  3 dB): name the power with `DW1000_TX_POWER(dB)`.
- `DW1000_WITH_HOTFIX_AAT_IEEE802_15_4_2011` is removed; the hotfix is
  always built.
- The channel 5 analogue values are the current manual's: `RF_TXCTRL`
  is `0x001E3FE3` and `TC_PGDELAY` is `0xB5`.
- `DW1000_RX_NO_DBLBUF_SYNC` is `DW1000_RX_NO_DBLBUFF_SYNC`.
- `cfg->rx_enable_early` has an effect only with `DW1000_WITH_DEBUG`
  (default 0).
- `cfg->rx_keep_on` makes the driver keep the receiver on, and the
  callbacks then re-arm nothing. A `dw1000_rx_start()` over a send on
  the air is honoured at the completion and never returns
  `DW1000_RX_ERR_BUSY`.
- A send reaches IDLE itself and consumes a standing completion; only a
  frame on the air is refused. The host's idle-then-clear before a send
  goes, and `cb.tx_dropped` reports a send the chip never began.

### 1.2.0

- `dw1000_process_events()` counts an overrun in the value it returns.
- A signal or first-path power with no preamble accumulation is
  `-INFINITY`, no longer `inf` or NaN.
- `dw1000_read_temp_vbat()` gives a signed temperature.
- The frame length and buffer offset of `TX_FCTRL` are clamped.

### 1.1.0

- `dw1000_pending_interrupt()` is new.
- `DW1000_MSK_RX_FINFO_RXFLEN_EXT` is `DW1000_MSK_RX_FINFO_RXFLE_RXFLEN`.

### 1.0.0

- `dw1000_rx_off()` is `dw1000_txrx_off()`.
- `tx_mode` is `int` in `dw1000_tx_fctrl()`, `dw1000_tx_start()`,
  `dw1000_tx_send()` and `dw1000_tx_sendv()`.
- `DW1000_TX_DELAYED_EMBED_TIMESTAMP_*DELAY` and the matching
  `..._DEFAULT_*DELAY` constants lose `EMBED_TIMESTAMP_`.
- `dw1000_rx_sync_dblbuf()` is private.

### 0.9.4

- `dw1000_rx_get_power_estimate()` returns the estimate without the
  correction; `dw1000_rx_power_correction()` is public.

## Where the reasons live

| Question                               | Look in                           |
| :------------------------------------- | :-------------------------------- |
| What a register write is for           | the comment beside it             |
| How the core is built, and why         | `DESIGN.md`                       |
| Why the driver differs from Decawave's | `DESIGN.md`, and `AUDIT.md`       |
| What is still wrong or unverified      | `INVESTIGATE.md`                  |
| What the chip does, and how we know    | `DW1000.md`                       |
| What a measurement actually was        | `DW1000.md`                       |
| What the API promises                  | the header, which is the contract |
