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
ends together give about 5 cm (`DW1000.md`, "Double buffering shifts the measured
distance by about two centimetres at each end, and the two add").
Which mode is closer to the truth needs the calibrated distance this entry owes; until then, compare runs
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
**Next** for it: a receiver of the probe's rxoffstep role reading
`DRX_CAR_INT` on the off-state and on-state frames, with its `RXAUTR`
clear, which the integrator needs (`DW1000.md`, "RXAUTR clears the
carrier integrator"). The role's receiver logs it, raw, as `carint=` on
each `ROSTEPRX` line (`probe/README.md`, "The rxoffstep role"): run
`probe --node=rpi-d rxoffstep receive 60 > rx.log` (`--no-rxauto`, the
default) against `probe --node=rpi-b --rxon --idleoff rxoffstep send
150 > tx.log`, and compare `carint` on the off-state frames (D, X, Y,
W) with the on-state ones (I, V), by `kind` and `lead_us`; the analyser
does not read it yet.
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
node D (the temperature run of the Ruby delayed-send harness,
ruby-dw1000 a03bcae). Or the receive and transmit
signal chains themselves, coupling into the reference some other way.
The digital clock selects, the synthesiser and the regulators are out
(above), so a setting would have to be one no documented register
forces, and the chains are the one part of the radio left that runs in
both active states and not in idle: their current through the supply
remains the simplest account. The SAR cannot separate them with the
receiver on (`DW1000.md`, "A temperature and voltage read with the receiver on returns VBAT
low and temperature high, by a per-chip offset").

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

## 8. What the UM 4.1.6 receiver reset does beside a held buffer

**Seen.** Nothing yet: the question comes from the code. The driver
applies the receiver-only reset (`PMSC_CTRL0` `SOFTRESET` bit 28) the
manual asks for after an error. Written while the other buffer of the
double buffer holds a frame not yet read, the manual says nothing of
it. The manual says what the reset is
for (UM 4.1.6), not what it leaves of `RX_BUFFER`, `RX_FINFO`, the
time stamps or the swinging status bits of the held buffer, nor whether
`HSRBP` and `ICRBP` survive it. The chip model keeps them all.

**Why it matters.** If the reset clears the held buffer or moves a
pointer, the frame is lost or read from the wrong buffer, and the
pass that follows reports it from registers that no longer describe
it. The driver does not ask it: the reset is written only by a
start, the receiver off and no frame held (`hw/drivers/dw1000/DESIGN.md`,
"Where the receiver reset is written"), the overrun recovery's after
both buffers are dropped. The entry is optional now: its answer would
let the reset be written sooner, before a held frame's pass, not fix a
loss.

**Next.** On one node, double buffered: receive two frames without
reading them, apply the reset as `_dw1000_rx_reset()` does, then read
`SYS_STATUS`, `RX_FINFO`, the first octets of the buffer and both
pointers, against the same reads taken just before. Run it 20 times. A
second run with a receiver listening at the reset answers whether the
reset alone stops it. Cost: an hour on the two nodes.

## 9. A single buffered sender's long frames are lost as RXRFSL

**Seen.** 2026-12-13, the probe's `twr` between node A (responder) and
node B (initiator), single buffered (`--no-dblbuff`), a 20 ms gap:
about a quarter of the exchanges fail, every one on REPORT, the
responder's second frame. B rejects it as `RXRFSL` (RS frame sync
loss after the PHR); RESPONSE, the first frame, always arrives, and A
rejects 0 to 1 per run. Double buffered, the same pair is clean down
to a 1 ms gap.

| Runs of 1000, single buffered, gap 20 | ok, mean | range |
| :-- | --: | :-- |
| B on d00f848, A on v1.9.0 | 794 | 781, 807 |
| B on v1.9.0, A on v1.9.0 | 745 | 676 to 798 |
| e36faac, receiver up at once after FINAL | 742 | 706 to 779 |
| e36faac, `--w4r-us=1800` | 746 | 656 to 841 |
| e36faac, A on bitters 1.3.5 | 737 | 701, 773 |
| e36faac, A on bitters 1.3.6 | 699 | 685, 713 |

**Ruled out.**

- A regression of the driver or the probe: the initiator's SPI writes
  for the whole exchange are byte-identical at d00f848 and v1.9.0
  (emulation trace), and the old build loses as much.
- The long listen before REPORT: FINAL goes out with `WAIT4RESP` and
  `W4R_TIM` 0, so B listens 2 ms or more before REPORT's preamble.
  Bringing its receiver up about 200 µs before REPORT
  (`--w4r-us=1800`) changes nothing.
- Bitters 1.3.6 on the sender, the cause of the v1.9.0 pair loss on
  the nodes: A on 1.3.5 loses as much.
- The responder's reply time and the initiator's turnaround: the loss
  tracks neither.

The spread between runs of one configuration (656 to 841) is larger
than any difference above.

**The sender, not the receiver.** 2026-12-14, the two ends crossed,
runs of 1000 at a 20 ms gap, alternated:

| A (sender of REPORT) | B (initiator) | ok, range | REPORT lost | RESPONSE lost |
| :-- | :-- | :-- | :-- | :-- |
| single | double | 589 to 661 | 339 to 411 | 0 to 1 |
| double | single | 996 to 1000 | 0 to 3 | 0 to 3 |
| single, RESPONSE padded to 60 octets | double | 391, 450 | 324, 349 | 226, 260 |
| single, preamble 1024, PAC 32 | double | 989 to 996 | 3 to 11 | 0 to 2 |
| single, preamble 128, PAC 8 | double | 444 to 516 | 484 to 556 | 0 |

The loss follows A's mode and the frame's length: a 60-octet frame from
a single buffered A is lost whatever its type, a 14-octet one never.
The emulated trace of A's exchange has no SPI access between REPORT's
`TXSTRT` and `TXFRS` in either mode, so no write lands in the frame.
Before `TXSTRT` the two modes differ in `SYS_CFG.DIS_DRXB` and in A's
state: single buffered, A has been idle about 2 ms since FINAL was
received; double buffered, its receiver was listening about 400 µs and
a `TRXOFF` stops it just before the send. The manual ties `DIS_DRXB`
to receive buffering only (§4.3).

**Open.** Two readings fit the preamble runs, and the test that would
separate them has not been run.

- **A sender starting from idle.** The clock rate steps between radio
  idle and active and settles within about 0.2 ms (entry 7,
  `DW1000.md`). A frame sent after a long idle would carry that step
  into its data with a 128-symbol preamble (about 130 µs), and not with
  a 1024-symbol one (about 1 ms). A sender that has just listened is
  already active.
- **Better acquisition.** A longer preamble and PAC 32 also strengthen
  the receiver's acquisition and carrier estimate, which would rescue
  a marginal decode whatever the sender's state.

Whether a step of 1 to 3 ppm inside a frame breaks the Reed-Solomon
decode is not documented.

**The boards are clean.** 2026-12-14, in the same shape (single
buffered responder, double buffered initiator, preamble 128, PAC 8,
Decawave SFD, v1.9.0), board pairs lose nothing: 998 to 1000 of 1000,
no `RXRFSL`, both ways between two DWM1001 and from the nRF52840-MDK.
So the loss belongs to the Pis' DWM1000 modules, their supply or their
host, not to the driver's send path, which is the same on both. A
module fed from the Pi's 3.3 V rail fits entry 7's supply candidate
(inferred). Both responders wait the same 2000 µs report delay and run
at the same 20 ms gap (the probe's defaults, which the board's shell
does not override); their idle before REPORT differs only by each
host's latency, which the logs do not show.

**Next.** Keep preamble 128 and change only A's state: the single
buffered responder listens for about 400 µs and stops just before
REPORT's `TXSTRT`, as the double buffered path does. If the loss
vanishes, the idle state is the cause. That needs a probe option
(`twr resp`) that does not exist yet. Cost: half an hour on node A and
node B.

## 10. Early reception stamps and the peak path

**Seen.** The boards stamp some receptions 200 to 300 ns early, which
makes FTM-BC pairs read −20 to −50 m. In about half of them, the first
path is hundreds of taps before the LDE's peak path. The rest cannot be
told apart from good receptions by the frame's quality values. The data
and the method are Spank's (spank `INVESTIGATE.md`, item G).

**What the driver gives.**

| Value | Where | Kept per frame, double buffered? |
| :-- | :-- | :-- |
| `FP_INDEX`, `FP_AMPL1`..`3`, `STD_NOISE`, `CIR_PWR` | `dw1000_rx_get_diagnostics()` | yes: 0x12 and 0x15 are in the swinging set (UM Table 7) |
| `RXPACC_NOSAT`, `LDE_THRESH` | sampled by the driver at the pass start | yes, by the sample |
| `LDE_PPINDX` 0x2E:1000, `LDE_PPAMPL` 0x2E:1002 (UM §7.2.47.3, .4) | no accessor | no: 0x2E is not in the swinging set |

On the nodes the pass re-enables the receiver before `rx_ok`. A raw
read of the peak path there can therefore hold the next frame's LDE
result.

**Sampling rule for a raw read** (used by the study):

1. Read `LDE_PPINDX` and `LDE_PPAMPL` first thing in `rx_ok`.
2. Read `SYS_STATUS` right after.
3. Drop the sample when `RXPRD`, `RXSFDD` or `RXPHD` is set. Those bits
   are single-instance and cleared by the pass before `rx_ok`, so a set
   one means a new reception had started. Pointer misalignment and
   `RXDFR` hold on every frame inside `rx_ok`, so they cannot be the
   test.
4. A kept sample with `LDE_PPINDX − FP_INDEX/64 < 0` mixes two frames.

**Deferred.** An accessor sampling `LDE_PPINDX` and `LDE_PPAMPL` at the
pass start, where `LDE_THRESH` is sampled, would make the peak path the
frame's own on the nodes. Cost: two 16-bit reads per frame in the pass,
before the early enable. It is not built: with half the early stamps
indistinguishable, the study gives no screen that would use it.

## Housekeeping, not investigation

- The shelf in `docs/` is behind Qorvo's current revisions for seven
  application notes (README, "The vendor documents"). Only APS022 and
  the manual are cited by section, and both are current, so nothing
  cited is stale. The newer files were fetched once and not kept; they
  are to be fetched again if wanted.
- Every entry above that needs bench time needs the bench free of any
  other program that drives the radios and of other sessions' probes,
  which has bitten once already.
