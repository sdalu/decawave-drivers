# What is still to be investigated

The open questions about the chip and the bench:
what was seen, what has been ruled out, what could explain it, and the
experiment that would settle it. `DW1000.md` holds what is
established; `AUDIT.md` what was checked against the manual. This
file holds what neither can claim yet, so that the next session
starts from the last one's evidence rather than from the symptom.

An entry leaves this file when its experiment has been run, or when
evidence already collected settles it, whichever way it went: a
settled cause goes to `DW1000.md`, a refuted one stays there under
"Unexplained" with the refutation attached.

## The bench's own numbers, for reading the rest

Two nodes, C and D, DWM1000 modules on Raspberry Pis, 6.8
Mbps, 128-symbol preamble, PRF 64 MHz, channel 5, double buffered,
receiver auto re-enable off. Sending at each other every 30 ms, 50
frames a run each way, twelve runs a soak. Where things stand after
the driver as of `10d1882`:

| | Result | Runs |
| :-- | :-- | :-- |
| Sends written and never completed | 0 in 440 000 frames | six soaks |
| node D hearing node C | 47 to 50 of 50, mostly 49 or 50 | 24 |
| node C hearing node D | 27 to 50 of 50, typically 33 to 38 | 24 |

The two receive rows were taken with a harness that started its two
nodes one after the other, so they mix link loss with the prefix of
the peer's burst the later node never listened for (`DW1000.md`, "The
bench, for scale"; settled 2026-09-18). With the nodes started
together, and their bursts kept half a gap apart on an absolute
schedule, the same soak loses nothing at all.

The transmit side is closed. Everything below is about receiving, or
about a claim in `DW1000.md` that rests on one bench and would be
stronger for a second.

Settled entries move to `DW1000.md`, and entry 4 is part of entry 3,
which is why the numbering below starts at 3 and skips 4 and 6.

## 3. Antenna delays are owed a re-calibration on channel 5

**Seen.** The channel 5 analogue values were changed to 2.18's on
2026-09-16, and the measured SDS-TWR distance moved by 4.6 cm with
them; `TC_PGDELAY` sets the pulse width, and pulse width sets the
effective antenna delay.

**Not done.** Re-calibrating `tx_antenna_delay` and `rx_antenna_delay`
on every node against the new values. Every distance measured on
channel 5 since then carries a bias of roughly 4 cm, and measurements
taken across the change are two configurations.

**Next.** APS014's procedure on each node, at the reference distance
the previous calibration used, and the values recorded with the
`RF_TXCTRL`/`TC_PGDELAY` pair they belong to. Cost: a bench session
with a tape measure; blocks nothing in the driver, but blocks any
distance being quoted.

**Which receive mode is closer to the truth.** Each end's buffering
moves the asymmetric estimator by about 2 cm, the shares add, and both
ends together give about 5 cm (`AUDIT.md`, "each end's buffering moves
the distance, and the two add"). Which mode is closer to the truth
needs the calibrated distance this entry owes; until then, compare runs
taken in the same mode.

## 5. RXAUTR's re-enable latency

**Seen.** With auto re-enable set, a send's `TXSTRT` found the receiver
back up 14 times in the lost sends, and the losses vanish with the bit
clear. The mechanism written in `DW1000.md` (the `TRXOFF` cuts a
reception, the error re-enables the receiver, the start lands in it)
is inferred; the latency of the re-enable is not measured.

**Why it matters little.** Every sender now keeps the bit clear, so
nothing depends on the figure. It is here because the inference is
the one place in `DW1000.md` where a mechanism is stated without a
direct reading.

**Next.** Only if a host ever needs the bit set while sending: read
`SYS_STATE` at a fixed short delay after a `TRXOFF` that cuts a
reception in progress, sweeping the delay, and record the first
offset at which it reads RX. Cost: an hour on the two nodes.

## 7. Why the clock rate follows the radio's state

**Seen.** 2026-10-01, all three chips (`DW1000.md`, "The clock runs at
one rate with the receiver on and another with it off"): an interval
the sender spends with its receiver off, idle or with a send armed,
gains 2.0 to 2.6 ppm on node B, 0.55 to 0.68 ppm on node C and 0.43 to
0.69 ppm on node D against frames sent straight after the receiver;
with the receiver never on, 0.02 to 0.10 ppm. The step is complete
within 0.2 ms of the `TRXOFF` and undone within 0.23 ms of the enable;
it is the same at PRF 16 MHz with a 1024-symbol preamble, and single
buffered; two receivers timestamping the sender at once agree to
0.25 ns, receiving a third node's traffic shrinks it by 7 to 9 %, and
it repeats on 2026-10-02 to within 3 %. In SDS-TWR it shortens a
delayed reply's distance by 52.3 cm at 3 ms and 186.5 cm at 10 ms,
against 53.5 and 184.9 cm predicted. A delayed send's preamble
airtime seems to count with the receiver rather than with idle, so the
two rates may be the radio active and the radio idle (inferred, one
run per configuration).

**Ruled out.** The delayed send itself; the ranging bit; SPI traffic
during the interval; the driver's `dw1000_tx_send()` against the bare
`TXSTRT`; the TX-1 workaround (`TXCLKS` forced on or not, in the
harness's TX-1 measurement); the chip's self-heating, the step
being complete in 0.2 ms; the partner, node D's step being the same
heard by node B or by node C, and two observers of one sender agreeing;
the radio configuration; the receive buffering; the chip's digital
clock gating, `RXCLKS`, `SYSCLKS` or both forced to the PLL for a
whole run changing nothing (forced through the debug build's
register write); the RF synthesiser and the regulators being switched
on, `RF_CONF`'s `PLLFEN` and `LDOFEN` forced for a whole run changing
nothing either (2026-10-02). The receiving chip's timing
tracking (`RXTOFS` over `RXTTCKI`) was read for a while as evidence
about the oscillator; it moves with the radio settings (1.9 ppm on
node B by default, 0.2 at PRF 16 MHz, and of either sign from chip to
chip), so it is not evidence either way. The carrier recovery
integrator (`DRX_CAR_INT`) estimates the same offset from a different
loop, thirty to fifty times finer. Read on 2026-10-03 through the
probe, both ways round between node C and node D at the default radio and
at PRF 16 MHz with the long preamble, it agrees with the timestamps on
the pair's offset to 0.1 ppm at both settings, and the part of it that
does not flip with the roles held at +0.28 and +0.31 ppm where the
timing tracking's went from +0.63 to +0.18 (`DW1000.md`, "The two
per-frame clock offsets"; one run per cell). So it may be the witness
the timing tracking failed to be, but those were frames sent straight
after a reception, not the off-state frames this entry is about.
**Next** for it: the harness's delayed-send receiver
reading `:carrier_integrator` on the off-state and on-state frames,
with that receiver's `RXAUTR` clear, which the integrator needs
(`DW1000.md`, "RXAUTR clears the carrier integrator").
The same day's pair baseline (every pair of four
modules, both ways, twice) adds a role dependence worth
keeping beside this entry: the timestamps' clock ratio over POLL to
FINAL does not simply flip with the roles. One pair of modules reads −3.35
ppm one way and −0.18 the other, node B against node C −2.97 and +0.80,
where a pure oscillator offset would give equal and opposite figures;
the pair's responder spends its reply delay with the receiver off, so
the clock-rate step this entry is about would produce exactly such an
asymmetry (inferred, not tested).

**Candidates.** The supply: receiving and transmitting both draw an
order of magnitude more than idle, and a crystal or its oscillator
pulled by the module's supply or by the current through it would
follow the radio's state with a fast time constant; node B, whose step
is four times the others', reads 2.59 V on its SAR against 2.9 V on
node D (the harness's temperature run of the
delayed-send measurement). Or the receive and transmit
signal chains themselves, coupling into the reference some other way.
The digital clock selects, the synthesiser and the regulators are out
(above), so a setting would have to be one no documented register
forces, and the chains are the one part of the radio left that runs in
both active states and not in idle: their current through the supply
remains the simplest account. The SAR cannot separate them: read with
the receiver running it returns values about 565 steps off in supply
and 200 in temperature, which is not a reading of either.

**Next.** Both need hands on the bench. The decisive one: a frequency
counter on node B's 38.4 MHz oscillator, referenced to GPS or rubidium,
picked up with a near-field loop, across receiver on/off edges; a
2.5 ppm step is about 96 Hz there. A crystal that steps is the
oscillator moving, the supply the likely cause; one that does not puts
the step inside the chip, after the crystal. Then the supply itself: a
scope on node B's module VDD across the same edges, and the
`RXON=1 IDLEOFF=1` run repeated with the module fed from a bench supply
at 3.3 V, where a step that shrinks towards node C's size is the supply.
Little is left to try from the host: of the documented forces only
`RF_CONF`'s `TXFEN` has not been tried, deliberately, since the
transmit chain forced on outside a frame could radiate into the
measurement. The sessions of mid-September that put node B at 3.1 to 3.6 ppm
are the one figure the two days of October do not repeat; they went
through the engine on another build and may have carried that day's
temperature or supply, which the supply test would bear on.

## 8. Why one SPI buffer loses at 7 and 8 octets on the nRF52840 SPIM3

**Seen.** On an nRF52840-MDK, SPIM3 at 16 MHz, 2026-11-26: a register
access sent as one SPI buffer (`CONFIG_DW1000_SPI_ONE_BUFFER_MAX`)
gains 15 to 16 us over the two-buffer form at total lengths 2 to 6 and
9 to 24, and loses 5 to 7 us at 7 and 8. Length 7 is a real access, a
3-octet header and a 4-octet register. At 28 the gain drops to 2.6 to
4.3 us. The timings on that controller move in steps of about 21 us,
and between 33 and 80 octets the median flips between two levels 10 us
apart from one run to the next; below 32 and above 80 they repeat to
within 1 us. The legacy SPI of the same chip shows none of it: 2.5 us
an octet, repeating to 0.1 us. Median of 200 accesses, limit 0 against
32 and 256 on the same board.

**Not ruled out.** Nothing has been. A step of 21 us says the end of a
transfer is seen at some period rather than when it happens, in the
controller or in Zephyr's driver for it, and a length that lands just
past a step would then lose where its neighbours gain; that is a
reading of the figures, not something looked at.

**Why it matters little.** The lead of a delayed send, which is what
the path is for, is 140 us shorter with it on that controller whatever
lengths 7 and 8 do (`DESIGN.md`, "Measuring the host term").

**Next.** A logic analyser on SCK and CS for lengths 6 to 9 in both
forms, to see whether the time goes on the wire or between the end of
the clock and the driver's return. If it is off the wire, read
Zephyr's nRF SPIM driver for what waits. Cost: an hour with one board.

## 9. The instant a delayed send clears the transmit flags

**Seen.** A delayed send armed over a standing `TXFRS` keeps it, and
`TXFRB`, through the wait and has them set again once the frame is
out (`DW1000.md`, "The transmit event flags clear at the next
transmitter enable, which for a delayed send is the programmed
instant"). The readings were at 2 and 4.5 ms into a 5 ms wait and
at 9 ms, so they place the clear somewhere in the last half
millisecond of the wait or after it, nothing finer.

**Why it matters.** The transmitter starts one preamble and SFD before
the `DX_TIME` instant, which stamps the RMARKER. If the clear is at
that start, a status word read in the last preamble airtime of the
wait shows no transmit flag at all until `TXFRB`, and only what `_dw1000_tx_dropped()` reads after the
flags, `SYS_STATE` (TX, or the undocumented TX_WAIT) and the deadline
the arming recorded, tells that send from a dropped one. If the clear is at the RMARKER, the previous
send's flags stand through that window instead. The check is written
for both; which one the chip does is not measured, and the window is
long only at long preambles (about 4 ms at 4096 symbols).

**Next.** At a 4096-symbol preamble, arm a delayed send over a
standing `TXFRS` and read `SYS_STATUS` and `SYS_STATE` at fixed
offsets swept across the last preamble airtime before `DX_TIME`, a
few tens of microseconds apart, and record the first offset at which
`TXFRS` reads clear and the state reads TX. Cost: an hour on two
nodes, one to send and one to confirm the frame.

## Housekeeping, not investigation

- The shelf in `docs/` is behind Qorvo's current revisions for seven
  application notes (README, "The vendor documents"). Only APS022 and
  the manual are cited by section, and both are current, so nothing
  cited is stale. The newer files were fetched once and not kept; they
  are to be fetched again if wanted.
- Every entry above that needs bench time needs the bench free of any
  other program that drives the radios and of other sessions' probes,
  which has bitten once already.
