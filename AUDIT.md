# Audit against the DW1000 User Manual and Errata

Every SPI register access in the driver core was checked against the
DW1000 User Manual, and the operations checked for coherence with one
another. Recorded here so the next reader does not repeat the work.

- **Tree audited**: commit `117a784` (v1.2.0-1), `hw/drivers/dw1000/`
  only: `src/dw1000.c`, `src/dw1000_send.c`, the inline API in
  `include/dw1000/dw1000.h`, all of `dw1000_reg.h`, and the OTP
  addresses in `dw1000_otp.h`.
- **References**: User Manual 2.12 (every section and page number
  below is 2.12 unless stated), cross-checked with 2.15 and, in a second
  round, with **2.18** (249 pages, the current revision); Errata 1.4
  (April 2021); application note **APS022 v1.4** (Qorvo, 2024). The PDFs
  are not part of the repository (`docs/*.pdf` is git-ignored). For the code-to-code comparison,
  Decawave's own uwb-dw1000 at `9503f2a` (30 September 2020, the last
  upstream commit), https://github.com/Decawave/uwb-dw1000; where each
  vendor source comes from is in [VENDOR-SOURCES.md](VENDOR-SOURCES.md).
- **Dates**: 2026-09-14, against 2.12 and 2.15; same day, a second round
  against 2.18 and APS022 once those PDFs arrived.
- **Not audited**, and still not: the OSAL ports (seven of them now,
  `port/emulation` having landed since), the Zephyr and MyNewt glue,
  `src/dw1000_validate.c` and `src/dw1000_state.c` (both added after
  this audit; the first is in `DW1000_SOURCES` and so in every build,
  the second is opt-in), any consumer of the driver, and whether an
  errata past 1.4 exists.

## Status

Every finding the first round raised has been fixed (`3a6a44f`); the
last of them, the proprietary SFD at 6.8 Mbps, was settled by
measurement on 2026-09-16 in favour of the driver, which needed no
change. The 2.18/APS022 round added five more, all five now resolved:
four fixed, and the channel 5 analogue values adopted on 2026-09-16
after weighing them as a decision rather than a defect. That entry is
kept under **Open** below, with the rest of what remains, because the
antenna-delay re-calibration it obliges is still owed. Fixed findings
are kept as a one-line ledger under **Fixed**; their reasoning now
lives in the code, at the sites named there.

A third round on 2026-09-16 was not a manual audit but a bug hunt over
the double-buffer and embedded-transmit paths. It found six defects, all
fixed and all carrying a regression test against `port/emulation`. None
of them is a place where the manual had been read wrong; every one is a
gap between the driver and its own documented contract. A seventh
candidate, a receiver going deaf after an overrun, was measured and
turned out to be two faults in a Ruby binding's test rather than anything
here.

A fourth round, 2026-09-17 and 18, was neither audit nor bug hunt but
measurement: what the chip does at the transitions the driver used to
leave to the host, read off the bench when a Ruby binding's two-node
tests lost one send in a thousand. The numbers are in
[`DW1000.md`](DW1000.md), which gathers what is established about the
chip from the manual, the errata and the bench, each finding graded by
its source; the driver as of `10d1882` is what they led to.

**Open** now holds no defect at all. What is left there is settled
results kept for the next reader and the latent notes.

The first round's patch was verified against the manual, the errata and
the vendor driver independently of the person who wrote it; `make lib
OSAL=null` and `make check` pass, the latter now covering the option
matrix, the manifest, the radio-value validation, four `port/emulation`
tests and the two probe tests, and `clang --analyze` reports nothing.
The option matrix was 256 combinations when the audit ran, and 128 once
`DW1000_WITH_DWM1000_EVK_COMPATIBILITY` was dropped in `c58f953`. It is
2048 now, at eleven options, the matrix being 2^n.

## Measured: the transceiver's transitions

Moved to [`DW1000.md`](DW1000.md), which holds every established
behaviour of the chip graded by its source; the fourth round's
measurements are its Transmit, Receive and "Unexplained" entries. The
driver work they led to is `10d1882`.

## Open

What this audit did not cover in the first place is the **Not audited**
bullet above; it is still uncovered.

### Settled: channel 5 now carries the current manual's values

- **Location**: `src/dw1000.c`, `channel_tunning[]`, the channel 5 row.
- **Was**: the manual changed both of that row's analogue values after
  2.12, and the driver carried the old ones.

  | Register | was | 2.12 | now, per the manual | changed in |
  | :------- | :-- | :--- | :------------------ | :--------- |
  | RF_TXCTRL (0x28:0C) | `0x001E3FE0` | `0x001E3FE0` | `0x001E3FE3` (Table 38) | 2.16 |
  | TC_PGDELAY (0x2A:0B) | `0xC0` | `0xC0` | `0xB5` (Table 40) | 2.18 |

  2.18's change log gives the reason for the second: "TC_PGDELAY setting
  for channel 5 updated to 0xB5, maximising power in CH B/W". The
  RF_TXCTRL delta sets bits 1:0, which fall in the field 2.18 describes
  as "reserved … program only as directed in Table 38". Both values were
  read off the rendered page; note the table's channel 5 cell is
  literally typeset `0x00 1E3FE3`, a stray space in Decawave's own
  document, and 2.18's bit diagram just below it still draws the old
  `…E0`.
- **Impact**: the transmit spectrum on channel 5 only. Nothing else in
  the driver depends on either value, and channels 1, 2, 3, 4 and 7 are
  unchanged in both tables.
- **Adopted 2026-09-16**, both values. What decided it was that the old
  RF_TXCTRL is a defect rather than a preference: Decawave's own issue
  tracker carries it (uwb-dw1000 issue 2), reporting that the old
  setting produces about 2 dB of spurs in the channel 5 transmit
  spectrum, which "can cause regulatory issues when using channel 5,
  meaning a lower TX power has to be used to meet regulation". That
  issue is still open and its pull request unmerged, so uwb-dw1000
  carrying `0x001E3FE0` is neglect and not a considered choice; the
  earlier argument here, that adopting would put this driver alone among
  DW1000 drivers, was weighing a bug as though it were a convention.
- **Measured** when adopted, node C to node D on channel 5, matched runs
  interleaved:

  | | signal power | SDS-TWR distance |
  | :-- | -----------: | ---------------: |
  | `0x001E3FE0` / `0xC0` | -80.98 dBm | 73.2 cm |
  | `0x001E3FE3` / `0xB5` | -81.59 dBm | 68.6 cm |

  Power over three runs a side, spread 0.02 dB; distance over two runs a
  side of 60 exchanges, every new run below every old one.
- **Consequence, and it is not optional.** The distance is a bias shift,
  not an accuracy gain: there is no ground truth in that measurement.
  TC_PGDELAY sets the pulse width, and pulse width sets the effective
  antenna delay, so every `tx_antenna_delay` and `rx_antenna_delay`
  calibrated against `0xC0` is now wrong by roughly 4 cm on channel 5.
  Re-calibrate every node before trusting a distance, and treat
  measurements taken across this change as different configurations.
  Nothing in the tree does this for you.

### Settled: the proprietary SFD is honoured at 6.8 Mbps

- **Location**: `src/dw1000.c`, `_dw1000_radio_tuning()`, the
  `rxpacc_adj` selection.
- **The doubt**: the DWSFD field text (§7.2.32, p. 112) ends "For 6.8
  Mbps the standard 8-symbol SFD". Read as "DWSFD is ignored there",
  the driver was applying the Decawave-8 adjustment (-10) where the
  standard-8 value is -5 (Table 18, p. 96). What it would have cost, had
  the reading been right: a five-symbol error in the RXPACC used by the
  power estimate when no saturation occurred, about 0.3 dB at N = 128,
  with interoperation between nodes running this driver unaffected.
- **Settled 2026-09-16, in favour of the driver**: no change needed,
  `-10` is correct. Measured node C to node D at 6.8 Mbps, 40 frames a
  run, matched runs interleaved with crossed ones so a dead link could
  not pass for a result:

  | transmitter | receiver | frames heard |
  | :---------- | :------- | -----------: |
  | DWSFD set   | set      | 40, 40 |
  | DWSFD clear | clear    | 40, 40 |
  | DWSFD set   | clear    | 0 |
  | DWSFD clear | set      | 0, 0 |

  Setting DWSFD changes the sequence on the air at 6.8 Mbps: a node with
  it set cannot hear one without it, either way round, so the
  parenthetical is not "DWSFD is ignored". And UM 2.15 §7.2.32 says
  DWSFD takes precedence, TNSSFD and RNSSFD being ignored while it is
  set, so what it selects cannot be the user-defined SFD of Table 22.
  What is left is the Decawave SFD, and with it the Decawave-8 row of
  Table 18.

  This is not the RXPACC measurement asked for below, which the binding
  cannot do (no raw register read). It measures which sequence goes on
  the air, which is the fact the adjustment depends on.

### Settled: a single-buffered responder loses the REPORT, every time

- **Measured** 2026-09-17, node C initiator to node D responder, channel 5,
  4 rounds round-robin over the four combinations, 30 exchanges each, so
  drift falls on all four equally. `D` is `--dblbuff`, `S` is
  `--no-dblbuff`, written `<initiator><responder>`.

  | combination | resolved | records |
  | :---------- | :------- | :------ |
  | DD | 120/120 | `status=ok` |
  | SD | 120/120 | `status=ok` |
  | DS | 0/120 | `status=no-report` |
  | SS | 0/120 | `status=no-report` |

  Every failing record carries `t_sp t_rp t_sr t_rr t_rf` and no `t_sf`,
  with `heard=60` per run of 30 and every `drop_*` at zero: the responder
  heard the POLL and the FINAL, and never the REPORT. Nothing filtered it
  the third frame did not reach the radio, which is the read-out window
  with the receiver off.

- **So the responder must be double buffered.** Not a preference. It is
  the same deafness that cost the pairing in "probe: receive
  double-buffered, and stop arming the receiver off", and it is now
  deterministic rather than intermittent, because the application-level
  re-arm that used to paper over part of it is gone. `rxauto` alone does
  not cover it.

- **Which mode carries the 6 to 10 cm bias is therefore still open, and
  cannot be answered the obvious way.** Turning the responder single
  buffered does not yield a distance to compare; there is no
  both-ends-off measurement to be had from this application as it
  stands. What can be varied is the initiator, and it moves the answer
  far less than 6 to 10 cm:

  | estimator | init `D` | init `S` | difference |
  | :-------- | :------- | :------- | :--------- |
  | `asym_mm` | 767.4 ± 16.2 | 744.4 ± 20.3 | **+23.0 mm, 9.7 sigma** |
  | `sym_mm`  | 653.3 ± 67.0 | 635.7 ± 88.9 | +17.6 mm, 1.7 sigma |
  | `ss_mm`   | 1334.7 ± 79.9 | 1383.6 ± 179.5 | -48.9 mm, 2.7 sigma |

  n = 120 each, sd quoted. Only `asym_mm` is tight enough to call: it is
  consistent across all four rounds (+32.6, +18.4, +18.9, +22.3 mm) and
  its spread is *smaller* double buffered, 16.2 against 20.3. `ss_mm`
  moves the other way and is the drift-sensitive estimator, so the three
  do not agree on a sign and "the bias" is not one number.

- **Not reproduced: 6 to 10 cm.** On this pair, in this geometry, the
  largest defensible shift attributable to double buffering is the
  initiator's ~2.3 cm. The earlier figure was presumably taken with both
  ends toggled together, which is the comparison that is no longer
  available. One pair, one geometry, one session: it does not
  generalise on its own.

### Measured: each end's buffering moves the distance, and the two add

- **Measured** 2026-10-03, node C initiator to node D responder, channel
  5, the same design as the entry above: 4 rounds round-robin over the
  four combinations, 30 exchanges each. The probe's exchange had
  changed in between, and that is what makes this measurement possible:
  REPORT now goes from responder to initiator after a 2 ms pause, so no
  end has to hear a frame that follows another inside its read-out
  window. The three timed frames (POLL, RESPONSE, FINAL) and the six
  instants are as before.

  | combination | resolved | `asym_mm` | sd | shift from `DD` |
  | :---------- | :------- | --------: | ---: | --------------: |
  | DD | 120/120 | 949.1 | 18.5 | (reference) |
  | DS | 120/120 | 930.8 | 16.1 | −18.3 mm, 8.2 sigma |
  | SD | 120/120 | 922.4 | 18.8 | −26.7 mm, 11.1 sigma |
  | SS | 120/120 | 900.1 | 21.3 | −49.0 mm, 19 sigma |

  Written `<initiator><responder>`, `D` double and `S` single buffered,
  sd quoted. The per-round means hold their order in every round (`DD`
  944.1 to 952.3, `SS` 892.5 to 917.6).

- **Every combination resolves**, the single-buffered responder
  included: the 0 of 120 above belonged to the old frame order, not to
  single buffering as such.

- **Each end moves `asym_mm` by about two centimetres, and the two
  shares add**: 18.3 plus 26.7 is 45.0 against 49.0 measured together.
  The initiator's share, 26.7 mm, agrees with the 23.0 mm of
  2026-09-17. Both ends switched together give about 5 cm, the order of
  the 6 to 10 cm figure remembered from earlier, which was presumably
  that comparison. Which mode is closer to the true distance is not
  established: that needs the calibration of `INVESTIGATE.md` entry 3.
  One pair, one geometry, one session.

### Settled: the overrun recovery works, and the test could not see it

Carried here on 2026-09-16 as a live defect: the overrun-recovery
test of a Ruby binding of the driver (the receiver must not be left deaf
after an overrun) reported `received=0 after=0 overruns=1` on node D,
reproducing on a pristine checkout of the binding. It is not a driver defect. Measured the same day on a quiet
channel, with the flood paced so its frames actually reach the air:

```text
rx_ok=3590 matched=3590 before_ovr=0 after_ovr=3590 rx_error=3 overruns=3
```

Three overruns, and 3590 of 4000 flooded frames delivered after the
first of them, every one carrying the flood's own payload. The receiver
recovers exactly as documented.

Two faults in the test produced the zero, and both are in the binding
rather than here:

- **The flood is over before the receiver looks.** The role floods 600
  frames with no gap and the receiver stalls 0.5 s to provoke the
  overrun, but 600 frames take 88 ms (measured: 6791 frames a second,
  0.15 ms each). The flood finishes 412 ms before the stall ends, so
  nothing remains to receive after the recovery and `after` cannot
  exceed 0. The test could never pass.
- **The flood barely transmits.** At 0.15 ms a frame against roughly
  0.17 ms of airtime for a 27 byte frame at 6.8 Mbps, the host issues
  the next send before the previous transmission has finished. Of 20000
  frames sent that way, node D heard 1. The binding's companion test does
  not catch this because its minimum-delivery setting defaults to 0, so
  one frame in twenty thousand passes.

The general lesson is the test's, not the driver's: it counts only
frames whose payload carries its own prefix, so a recovered receiver
hearing anything else scores the same zero as a deaf one. The first run
of this investigation was contaminated by another probe's
traffic on the channel and showed exactly that, 25 frames received and 0 counted.

Bearing on this driver, one thing, since fixed: the send functions
documented "the DW1000 is in IDLE state" as a precondition and did not
check it, so a caller transmitting into a busy transmitter was accepted
silently and its frame quietly lost, which is the second fault above met
from the driver's side. `dw1000_tx_start()` now refuses with
`DW1000_TX_ERR_BUSY` while `dw->tx_pending` says a transmission has not
been reported done (`06cee4f`); the flag is the driver's own record, so
the check costs no SPI. `SYS_STATE` would answer the same question with
a bus read and is still listed under *Latent, not defects*, now only for
the receive-side precondition.

### Settled: the delayed-send floor is airtime, not power-up

Measured on node A (2026-09-15), the smallest lead the chip accepts
against the airtime the driver computes, three runs per configuration:

| preamble | Ton computed | min lead measured | residual |
| :------- | -----------: | ----------------: | -------: |
| 128  | 138.4 µs  | 173.4 µs  | 35.0 µs |
| 256  | 268.7 µs  | 303.4 µs  | 34.7 µs |
| 1024 | 1050.2 µs | 1085.1 µs | 34.9 µs |
| 4096 | 4176.3 µs | 4211.3 µs | 34.9 µs |

The floor tracks the preamble over a 30x range while the residual stays
flat, so it is the preamble and SFD airtime and not the transmit
power-up, which would not scale. It also checks the table 60 arithmetic
behind `dw1000_tx_get_preamble_airtime()`: computed Ton predicts the
hardware boundary to a constant within 0.3 µs in four configurations.
The residual holds the host's register writes and the power-up together;
this cannot separate them, but bounds both at about 35 µs on that node.

### Settled: the TX-1 band does not survive inside the reported region

This was the one measurement left open: whether the fix removes the
silent band or merely moves it into the later, reported region, which
the binding could not tell apart without a raw register read. Measured
on node B on 2026-09-18 with the driver keeping the flags of a refusal
(`tx_late_flags`, a `DW1000_WITH_DEBUG` diagnostic): 0 lost in 8440
delayed sends from 150 to 180 µs, every refusal flagged, `TXPUTE` from
168 to 173.4 µs of lead and `HPDWARN` below. The band is removed, not
moved ([`DW1000.md`](DW1000.md), "Errata TX-1").

### Latent, not defects

- The sleep pieces are inert only because no sleep entry point exists:
  `dw->sleep_mode` is accumulated and never written to AON_WCFG,
  AON_CFG1 is cleared but never uploaded with UPL_CFG, and TX_ANTD is
  not preserved (§7.2.26). A trap for whoever adds one.
- Vendor features we lack, as backlog: frame duration helpers, sleep
  and wake.
- SYS_STATE (0x19) is defined in the register map and never read. 2.18
  documents its fields and APS022 §4.3-4.6 tabulates them, so the one
  IDLE precondition the driver still only asserts in prose
  (`dw1000_rx_set_timeout()`) could be checked against it: PMSC_STATE
  reads 0x1 for IDLE. TXSTRT no longer needs it, being enforced since
  `06cee4f` by `dw->tx_pending`, which costs no SPI where a SYS_STATE
  read would cost one per send.
- The `wait4resp` clear in the RXFCG branch makes the §5.4 workaround in
  the TXFRS branch dead code, now a second time over through the AUTOACK
  gate. Deliberately left undocumented in the code, as moot.

## Fixed

Severity as it was rated: consequence and reachability, not how
interesting the defect was.

| Sev | Defect | Where it was fixed |
| :-- | :----- | :----------------- |
| Med | `dw1000_rx_get_clock_drift()` took the sign of the §7.2.22 worked example, which the bench refutes: `RXTOFS` is positive when the receiver's clock runs fast (`DW1000.md`, 2026-10-03). uwb-dw1000's `-RXTOFS`, listed as a vendor defect until then, was right | `dw1000_rx_get_clock_drift()`, and the probe's `init_ttck_ppm` |
| High | Errata TX-1 not worked around: a delayed transmit could silently never happen | `_dw1000_tx_clock_force()`, `dw1000_tx_start()`, `dw1000_process_events()` |
| Med | Double-buffered frame info read LDE_THRESH, which is not in the swinging set | `dw1000_process_events()`, `dw1000_rx_get_info()` |
| Med | Release-build frame-length clamp ignored the PHR mode | `dw1000_tx_fctrl()` |
| Med | Embed-timestamp without the delayed-start flag sent now with a future timestamp | `dw1000_tx_extended_vsendv()` |
| Med | A stale AAT tore down the receiver WAIT4RESP had just armed | `dw1000_process_events()`, TXFRS branch |
| Med | Frame filtering had no PAN id or short address to filter on | `dw1000_set_pan_id()`, `dw1000_set_short_address()` |
| Med | An overrun during the rx_ok callback was never seen, and never reset | `dw1000_process_events()`, RXFCG branch |
| Med | Antenna-calibration reference power wrong for channels 4 and 7 | `channel_prf_calibration[]` |
| Low | RXFCE cleared with interrupts unmasked in the error branch | `dw1000_process_events()`, RX error branch |
| Low | Clock-drift helper divided by RX_TTCKI with no zero guard | `dw1000_rx_get_clock_drift()` |
| Low | SOFTRESET issued immediately after the AON SAVE | `_dw1000_softreset()` |
| Low | Status bits a caller can unmask but the event loop never clears | documented on `dw1000_interrupt()` |
| Low | A preprocessor directive inside a macro argument | `dw1000_tx_fctrl()` |
| Low | Invalid embed-timestamp modes embedded nothing when asserts are off | `_dw1000_tx_prepare_delayed_embed_timestamp()` |
| Low | The proprietary SFD set DWSFD without TNSSFD and RNSSFD | `_dw1000_radio_tuning()` |
| Low | Late delayed receive cleared the transmit status group | `dw1000_rx_start()`, HPDWARN branch |
| Low | Documentation contradictions: README against the header, three missing preconditions, four wrong section numbers | `README.md`, `dw1000.h`, `dw1000.c` |

Then, from the 2.18 and APS022 round:

| Sev | Defect | Where it was fixed |
| :-- | :----- | :----------------- |
| Med | Manual TX power encoded with a 3 dB coarse step where 2.18 §7.2.31.1 says 2.5 dB: clamp 67 → 61, coarse step 6 → 5 half-dB units | `_dw1000_radio_tuning()`, and the `DW1000_TX_POWER*` docs |
| Low | The preamble timeout documented as a hard deadline, which 2.18 §7.2.40.9 says it is not | `dw1000_rx_set_timeout_preamble()` |
| Low | The LDECLK "reserved in the UM, and unnamed" comment covered seven documented bits | `dw1000_reg.h` |
| Med | The delayed-send lead ignored the preamble and SFD airtime (Ton) that must precede the RMARKER | `_dw1000_radio_tuning()` caches `dw->tx_ton` and `dw1000_tx_get_preamble_airtime()` exports it; the default lead is taken on top of it, an explicit one is used as given, and either is refused with -1 if it cannot be met |

Then, from the 2026-09-16 bug hunt over the double-buffer and
embedded-transmit paths:

| Sev | Defect | Where it was fixed |
| :-- | :----- | :----------------- |
| High | `dw1000_txrx_off()` called from inside `rx_ok` handed the held buffer back to the chip mid-read-out, then left the pointers inverted for every frame after it. The send functions' own `@pre` asked callers to do exactly that | `_dw1000_rx_sync_dblbuff()` honours the new `dw->rx_held`; the three `@pre` blocks in `dw1000_send.h` name `dw1000_txrx_idle()` for the double-buffered case |
| Med | An embedded timestamp that did not fit inside the frame was written past its end, where nothing transmits it, and the send returned 0 | `_dw1000_tx_prepare_delayed_embed_timestamp()` |
| Med | `dblbuff` with no `rx_error` callback recovered an overrun and then left the receiver off for good, silently and permanently | `dw1000_initialise()` refuses the pairing |
| Med | `MRXOVRR` was never unmasked, so the documented overrun recovery ran only when some other event happened to bring the driver in | `dw1000_initialise()` |
| Med | A payload over the frame ceiling was clamped and transmitted truncated, reporting success; the assert beside the clamp is compiled out on six of the seven ports, `port/cf2` alone trapping unconditionally | `_dw1000_tx_prepare_fctrl()`, with `dw1000_tx_get_frame_maxsize()` exported so the rule lives in one place |
| Low | `dw1000_tx_get_power()`'s comment claimed the chip could disagree with the cache. TX_POWER is a plain read/write register, so it cannot; the read is worth one thing only, noticing a chip that reset since it was configured | `dw1000.h` |
| Low | Errata RX-1 neither enforced nor documented. It is the last erratum item that was uncovered, and it turns out to be unreachable without proprietary long frames: the standard 127 byte ceiling means the largest payload is 125 and no host can write past TX index 124 | `_dw1000_tx_prepare_fctrl()` refuses, with `dblbuff` set, a payload of more than 128 bytes while a received frame is unread (reported and not yet released, or landed and not yet reported); documented on `dw1000_tx_write_frame_data()` and the `dblbuff` field |
| Low | The vendor policy differences were documented nowhere but in this file | `hw/drivers/dw1000/README.md`, which covers DIS_STXP, the FCS in the reported length, the IDLE-before-TXSTRT precondition and who re-arms the receiver |

The RX-1 guard is covered by a second build of
`tests/emulation/dblbuff.c` with proprietary long frames turned on, the
only configuration in which the erratum can be reached at all; the
default build compiles that step out. Each of the other five carries a
regression test against `port/emulation`
and each was cycled (failing before, passing after, failing again
reverted): `tests/emulation/dblbuff.c` gained "frame held across
txrx_off" and "dblbuff needs rx_error", `tests/emulation/timing.c`
gained "tx embed timestamp" and "tx frame too long". Worth recording
that `dblbuff.c` had never called `dw1000_process_events()` before this
round: the driver's double-buffer event path had no test at all, which
is how a defect of that severity survived two audits.

Verified on hardware as well, node A driving node C and node D: the
embedded-timestamp path passes over the air, ranging is unchanged (60/60
exchanges, 60.76 cm symmetric, 59.55 cm asymmetric), and four
consecutive runs of the single-node suite are clean in both receive
modes.

**The TX-1 measurement**, the only one taken on hardware. The Ruby
binding's errata-TX-1 test counts delayed sends the driver accepts (`tx_start()`
returns 0) that never raise TXFRS; one node, no receiver, since the
symptom is sender side. On node B, sweeping each build's own boundary at
0.1 µs, 200 attempts per lead, trials shuffled: 85 silent losses in 3347
eligible attempts before (`117a784`) against 0 in 3279 after
(`3a6a44f`). The band is about 0.4 µs wide, immediately above the lead
at which the chip stops refusing the send as too late, with the loss
rate running 85.7%, 52.7%, 18.3%, 4.9%, 0 at 159.2 to 159.6 µs. The
fix costs about 8.5 µs of extra lead (159.3 to 167.8 µs on node B), of
which only ~1.6 µs is SPI clocking at 20 MHz and the rest spidev ioctl
overhead, so that delta belongs to the port; against the 400 µs default
lead, ~2%. The boundary itself is not a host figure: at the 128-symbol
preamble the sweep used, about 138 µs of it is the preamble and SFD
airtime APS022 calls Ton. Since that was measured, Ton is computed from
the radio configuration and exported, the default lead is taken on top
of it so that one constant serves every preamble length, and a lead that
cannot be met is refused with -1 before the frame is written, rather
than left to the chip to report as HPDWARN afterwards. The silent band
itself is gone: TX-1 is worked around for every delayed start, which is
what the 0 above measures.
The clock-rate excess then read as a property of a pending send
(measured through the Ruby binding) is unchanged with TXCLKS forced
on (2.57-3.01 ppm against 2.58-3.35 ppm), so the two effects are
unrelated. That reading was revised on 2026-10-01: the excess is the
clock running faster with the radio idle than with it receiving, which
the engine those runs went through made every delayed send's lead
([`DW1000.md`](DW1000.md), "The clock runs at one rate with the
receiver on and another with it off"); both sides of the TXCLKS
comparison went through that engine, so the comparison stands.

Then, from driver work after that round, neither one an audit finding:

| Sev | Defect | Where it was fixed |
| :-- | :----- | :----------------- |
| Med | The send functions documented "the DW1000 is in IDLE state" as a precondition and took the caller's word for it, so a host sending faster than the air allows was accepted every time and lost nearly every frame | `_dw1000_tx_idle()` refuses before a byte is written, and `dw1000_tx_start()` re-checks for a caller driving the transmitter by hand, both with `DW1000_TX_ERR_BUSY` (`06cee4f`) |
| Low | Every transmit failure answered -1, so a caller could not tell a refusal worth retrying from one that never would be | seven `DW1000_TX_ERR_*` codes in `dw1000.h`, all negative so `rc < 0` still works; the extended send retries only `_TOO_LATE` (`28125d7`) |

## Refuted candidates

Kept here so they are not raised again.

| Candidate | Why it is not a defect |
| :-------- | :--------------------- |
| 850 kbps proprietary SFD sets DWSFD but not TNSSFD/RNSSFD; 2.12 Table 22 calls 1/0/0 the 8-symbol SFD | UM 2.15 §7.2.32 adds "DWSFD takes precedence over TNSSFD & RNSSFD. If DWSFD is set, the settings of TNSSFD & RNSSFD are ignored." DWSFD with SFD_LENGTH 16 is the 16-symbol SFD; the 2.12 table row is the self-contradiction. |
| GPIO_MODE written without GPCE/GPRN set (§7.2.39 note) | Vendor `dwt_setleds()` does the same; the LED clock is GPDCE, which is set. |
| Temperature/voltage read without ADCCE (§7.2.50.1) | Table 14 (§6.4), the manual's own procedure, omits it; the vendor omits it; SAR readings taken through the Ruby binding track ambient in 1.14 °C steps. |
| 12 µs between clearing and setting SOFTRESET | The manual states no timing (§7.2.50.1, p. 196); the comment's "PLL lock" rationale is wrong but harmless. |
| RXENAB issued in double-buffered mode when RXAUTR already re-enabled the receiver | The manual is silent on RXENAB while already enabled. Suspected only. |
| No HSRBP == ICRBP test in the good-frame path (Figure 14) | Figure 14's arrow polarity contradicts §4.3.2; the driver relies on RXOVRR one frame later. Manual ambiguous. |
| CRC error in double-buffered mode causes a full TRXOFF and receiver reset | Matches the vendor ISR; the effect is visible through `rx_error`. |
| TXPUTE aborts a frame §7.2.17 says would still be on time | Settled the other way, in our favour: APS022 §5.4 requires it. "The TXPUTE event should always be checked, and if it is set, the transmission must be aborted (SYS_CTRL_TRXOFF issued) otherwise the DW1000 may never issue a TXFRS event." |

## Coherence between operations

- **SYS_CFG shadow.** All four writers (`dw1000_initialise()`,
  `dw1000_configure()`, `dw1000_rx_set_timeout()`,
  `dw1000_rx_set_frame_filtering()`) keep `dw->reg.sys_cfg` in step with
  the chip, so configuration preserves filtering and timeout bits and
  initialisation rebuilds the shadow after the reset.
- **Bring-up sequence.** Soft reset follows §7.2.50.1 exactly; the LDE
  load, OTP reads, LDO kick and XTAL trim all run under the forced XTI
  clock in the order Table 4 and §6.3 require, and the return to
  sequencing produces exactly 0x0200. `dw1000_configure()` relies on the
  shadow and on DIS_STXP set by `dw1000_initialise()`;
  `dw1000_tx_fctrl()` relies on the TX_FCTRL base cached by
  `dw1000_configure()`. Only the README states this order.
- **Transceiver off and event handling.** The mask, TRXOFF, clear,
  unmask order of Figure 15 holds everywhere, once the redundant RXFCE
  write was dropped. The double-buffer pointer sync is gated on dropping
  the good-frame bits, which this entry used to call sufficient to keep
  a reported but unread frame from being handed back to the chip. It is
  not, and was not when that was written: `dw1000_txrx_off()` passes
  those very bits, so a host calling it from inside `rx_ok`, which the
  send functions asked it to do, handed back the buffer it was still
  reading. What holds the invariant is `dw->rx_held`, checked in
  `_dw1000_rx_sync_dblbuff()` since 2026-09-16.
- **Delayed send.** DX_TIME is the raw RMARKER time with its low nine
  bits zeroed, the embedded value is DX_TIME plus TX_ANTD, and that
  equals what TX_STAMP reports (§3.3, §7.2.25). The retry path rewrites
  only DX_TIME and the timestamp, leaving buffer and frame control
  intact.

## Register map

Every `#define` in `dw1000_reg.h` (432 in total at `117a784`) was
checked against the manual: register file ids, sub-register offsets, bit
positions, widths and masks. No mismatch. The fix commit `3a6a44f` then
added eighteen more, all of them written from the manual as part of the
two fixes that needed them: the PANADR PAN_ID and SHORT_ADDR fields
(offset, mask and shift each) for the frame-filtering fix, and the
PMSC_CTRL0 TXCLKS and RXCLKS fields with their four values each for the
errata TX-1 workaround. Three notes:

- `DW1000_LEN_DRX_CONF` (46) and `DW1000_LEN_OTP_IF` (19) disagree with
  Table 2's 44 and 18, but Table 2 would exclude RXPACC_NOSAT and
  OTP_SF, which the driver uses. The driver is self-consistent and the
  constants are unused.
- `DW1000_FLG_PMSC_CTRL0_LDECLK` (bit 8) is reserved in §7.2.50.1 and
  corroborated only by Table 4's 0x0301/0x0200 values.
- The comment "Reserved in the UM, and unnamed" above LDECLK also covers
  seven documented bits (ADCCE to KHZCLKEN). Fixed: the comment now
  names LDECLK alone.

Every tuning table was compared entry by entry on the rendered pages: 30
channel values (FS_PLLCFG, FS_PLLTUNE, RF_TXCTRL, RF_RXCTRLH,
TC_PGDELAY), 12 manual TX power words, 24 LDE_REPC values, the PRF, PAC,
bitrate and preamble tables, and the five RXPACC adjustments. Against
2.12 all match, apart from the channel 4 and 7 calibration power, since
corrected. Against **2.18** two more differed, both in the channel 5 row,
RF_TXCTRL and TC_PGDELAY; both were adopted on 2026-09-16 and the table
now matches 2.18 throughout. No other table moved between 2.12 and 2.18.

## Errata 1.4 coverage

| Item | Status in this driver |
| :--- | :-------------------- |
| TX-1 delayed TX may not complete | Worked around: the TX clock is forced on for a delayed send. Measured on hardware, 85 silent losses before against 0 after; see **Fixed**. Nor does the band survive inside the reported region: 0 lost in 8440, every refusal flagged; see **Open**. |
| RX-1 byte 128 of the second RX buffer corrupted by a TX write past offset 127 before readout | Enforced since 2026-09-16: the send functions refuse, with `dblbuff` set, a payload reaching past TX index 127 while a received frame is unread (reported and not yet released, or landed and not yet reported). Unreachable anyway without proprietary long frames. Every erratum item is now covered. |
| TX-2 TX buffer index reset at TXSTRT | Guarded since `06cee4f`: the send functions refuse while a transmission is pending, before a byte reaches the chip, and `dw1000_tx_start()` refuses again for a caller driving the transmitter by hand. The driver offers no fast-turnaround write of its own, but `dw1000_tx_write_frame_data()` lets a caller make one, so the erratum is reachable rather than inapplicable. |
| IRQ-1 IRQ glitch in double-buffered mode | Mitigated by the masked clears; `dw1000_pending_interrupt()` supports the poll-the-line workaround. |
| PMSC-1 wake-up event longer than 500 µs | Not applicable; no sleep entry point. `dw1000_hardreset()` holds WAKEUP high. |
| SYSSTAT-1 PLL lock bits unreliable | Not applicable; the driver never reads CPLOCK or CLKPLL_LL, and never calibrates the PLL. |

## Comparison with the Decawave driver

The core was compared function by function with uwb-dw1000
(`dw1000_dev.c`, `dw1000_phy.c`, `dw1000_mac.c`, `dw1000_otp.c`,
`dw1000_regs.h`), in six areas (register map and tables, bring-up,
radio configuration, transmit, receive and events, formulas), each
citing file and line on both sides. The register map, every field, bit
and mask, and every tuning table are byte-identical but for one length:
ours gives AGC_CTRL 33 octets, uwb-dw1000 gives it 32. §7.2.36 says 33,
and so does deca_device.c 05.01.00; 04.00.06 said 32 and uwb-dw1000 kept
it. Where the two diverge, ours nearly always follows the User Manual
or the older deca_device.c, and uwb-dw1000 is the one that drifted. The
comparison
added four findings above (PANADR, the overrun re-check, TNSSFD/RNSSFD,
the late delayed receive).

**Vendor differences that are the vendor's defects.** Not to be adopted:

| Item | uwb-dw1000 | Ours |
| :--- | :--------- | :--- |
| AGC_TUNE3 | never written (constant 0x0055, unused) | 0x0035, Table 26 |
| DRX_TUNE1b | 0x0010 for any rate with a 64-symbol preamble | Table 32: 0x0010 only at 6.8 Mbps |
| DRX_SFDTOC | fixed 129 from its config default | 1 + preamble + SFD − PAC (§7.2.40.7) |
| TC_PGDELAY | the channel 5 value for every channel, from its default config | per-channel table |
| XTAL trim | OTP value applied only when the config says 0xFF; its default is 0x10, so never | OTP first, config override, 0x10 fallback |
| AON_CFG1 at init | `reg \|= ~SMXX` sets the bits its comment says to clear | 0x0000 |
| LDECLK after the LDE load | left forced (PMSC_CTRL0 byte 1 stays 0x03) | 0x0200, Table 4 step L-3 |
| RXOVRR | written as 1 to clear | never written; §7.2.17 makes it read-only, HRBPT clears it |
| Frame filtering across reconfigure | reset to the config default | preserved |

Two rows where this driver now follows the current manual and
uwb-dw1000 does not: `RF_TXCTRL_CH5` and `TC_PGDELAY_CH5`. Both were
changed after 2.12 and uwb-dw1000 kept the old values, the RF_TXCTRL one
against an open issue of its own; ours took the new ones on 2026-09-16.
See the channel 5 entry above, including the antenna-delay
re-calibration it obliges.

The DRX_TUNE1b row is the one in that table both vendor generations
share: deca_device.c 05.01.00 gates its PLEN_64 test on the preamble
length alone, exactly as uwb-dw1000 does, so both write 0x0010 at
850 kbps where Table 32 scopes that value to 6.8 Mbps. The table has no
row for a 64 symbol preamble at 850 kbps at all, so ours reads the
bitrate as the deciding term and writes 0x0020. The combination is
unreachable in practice, a 64 symbol preamble being a 6.8 Mbps
instrument, and the choice rests on that reading rather than on a stated
rule. `dw1000.c` carries the same note where the value is chosen.

**Where ours follows deca_device.c rather than uwb-dw1000**: the SAR
temperature read (RF_CONF 0x80, 0x0A, 0x0F then TC_SARC; uwb-dw1000 only
reads the wakeup sample), the AAT-plus-wait4resp workaround after TXFRS
(absent in uwb-dw1000; ours gates it on AUTOACK), the
per-frame TR bit, and the OTP read with no delay before OTP_RDAT.

**Policy differences, to document rather than change**:

"The vendor" below means uwb-dw1000 wherever deca_device.c is not named.
The receiver, TRXOFF and frame-length rows said "the vendor" without
qualification until 2026-09-19, when they were checked against
deca_device.c 05.01.00 for the first time: each is true of uwb-dw1000
and false of deca_device.c, and the frame-length one was wrong about
both vendors outright.

- uwb-dw1000 re-enables the receiver inside its ISR
  (`dw1000_interrupt_ev_cb`) after a good frame in single-buffer mode
  and after every RX error; ours leaves that to the callback or to
  RXAUTR, and leaves the receiver off after an error or timeout.
  deca_device.c does neither: `dwt_isr()` never writes RXENAB, which is
  written only by `dwt_rxenable()`. Here ours and deca_device.c agree.
- uwb-dw1000 writes TRXOFF before every TXSTRT, gated on
  `config->trxoff_enable`; ours requires IDLE as a documented
  precondition. deca_device.c does not: `dwt_starttx()` writes TRXOFF
  only on the too-late delayed-send path.
- Ours sets DIS_STXP at init; both vendors leave smart TX power on.
- The frame length ours reports includes the FCS, and so does
  deca_device.c's: `cbData.datalength` is the raw RXFLEN, which by
  §7.2.18 includes the FCS. The vendor drops the FCS only on the
  transmit side, `dwt_writetxdata()` writing len-2 for the
  auto-generated CRC. The claim recorded here until 2026-09-19, that the
  vendor's reported length excludes the FCS, had conflated the two
  directions.
- LDEERR is an RX error in ours (as in deca_regs.h) but only cleared in
  uwb-dw1000, which puts RXOVRR in that group instead. Ours unmasks
  RXOVRR on its own account, whenever `cfg->dblbuff` is set. It did not
  until 2026-09-16, on the reasoning recorded here that an overrun
  always coincides with a pending RXFCG so the IRQ line is asserted
  anyway. That was never verified, and it is wrong often enough that a
  double-buffered host with no other pending event wedged.
- The vendor reads the frame, the timestamps and the diagnostics into
  its own buffers inside the ISR, then toggles HRBPT, then calls the
  user; ours calls the user first and expects the callback to read the
  frame, then toggles. Both are internally consistent.
- `dw1000_otp_read()` does not force the XTI clock for the read, where
  `dwt_otpread()` does. Ours puts the requirement on the caller as a
  precondition rather than enforcing it per read. Recorded here on
  2026-09-19; until then it was documented only as the `@pre` on
  `dw1000_otp_read()` in `dw1000.h`, in neither this file nor DESIGN.md.

**Only the vendor has**: frame duration helpers, sleep and wake.
**Only ours has**: the delayed-send retry, SFCST, the RXPACC SFD adjustment, the
antenna-calibration table, the RX power correction curve, the
configuration validation in every build.

The carrier-integrator clock offset (DRX_CAR_INT), the event counters
(0x2F), the accumulator read and the two temperature corrections are on
both sides. Both drivers report both offsets positive for a fast
transmitter: uwb-dw1000 negates RXTOFS, and negates the integrator
against a positive Hz-to-ppm constant (`uwb_mac.h:82`), where
deca_device.c's constants are negative. Ours reads 0 under RXAUTR
and reports NAN for it (`DW1000.md`). The integrator is always built; the
other three are compile-time options, all off by default:
`DW1000_WITH_EVENT_COUNTERS`, `DW1000_WITH_ACCUMULATOR` and
`DW1000_WITH_TEMP_COMPENSATION`.

**Defects found in the vendor sources while implementing them.** None
affects us, all three being in code or headers we did not copy, but each
is a trap for anyone reading deca_device.c beside this driver:

| Item | The defect |
| :--- | :--------- |
| `deca_regs.h`, EVC_STO | its `_LEN` and `_MASK` lines redefine `EVC_OVR_LEN` and `EVC_OVR_MASK` instead, so `EVC_STO_LEN` does not exist. A copy-paste; the values happen to be equal, so nothing miscompiles. |
| `deca_regs.h`, TC_PGCAL_STATUS | given one octet where §7.2.43.5 gives it two, contradicted by deca_device.c itself, which reads the register 16 bits wide to get at a 12-bit count. |
| `_dwt_computetxpowersetting()` | the guard that stops the DA attenuator is asymmetric. Rising, it tests for 8 and backs off to 7; falling, it tests for 0, which is where the counter started, so it never fires. The result is then masked to three bits rather than clamped, so an attenuation driven below zero wraps to a large one and asks for *less* power. Ours reproduced both for a time, as a port of that function; it does neither now, the correction having been rewritten from §5.3 and §7.2.31.1 in the driver's own half-dB units, where it clamps. |

**Where the temperature compensation comes from.** Not the reference
code alone, as it first appeared: APS023 part 2 documents it, and the
User Manual points there from §7.2.43.5. The split is

| Item | Source |
| :--- | :----- |
| power slopes, 0.035 dB/°C on channel 2 and 0.065 on channel 5 | APS023 part 2 §5.3, from testing over a number of parts |
| power adjustment, in outline | APS023 part 2 §5.3, three steps |
| how the coarse and fine gains share a step | UM §7.2.31.1, which asks for the coarse gain first; deca_device.c moves the fine gain first instead and reaches for the coarse only when forced |
| PG_COUNT as the temperature-stable reference | UM §7.2.43.5 and APS023 part 2 §4.2 |
| the four register writes that free the pulse generator | APS023 part 2 §4.2, given as literals (0x01, 0x0000, 0x001FA700, 0x22) |
| the 0xBC / 0xBD writes to TC_PG_CTRL | APS023 part 2 §4.2, though the UM leaves those bits reserved |
| the binary search over PG_DELAY | APS023 part 2 §4.3 |
| the 300-count window it starts from | `dwt_calcbandwidthtempadj()` only |
| mixer 0.5 dB and DA 2.5 dB steps | UM §7.2.31 |

**Units**, which both halves of the vendor's documentation make easy to
misread: `delta_temp` is in raw SAR steps and not degrees (about 1.14°C
each, §7.2.43.2), and `TEMP_COMP_FACTOR_CH2` and `TEMP_COMP_FACTOR_CH5`
yield mixer gain steps and not dB. Channel 5's 0.1482 is 0.1482 × 0.5 /
1.14 = 0.065 dB/°C, which is the app note's figure. Channels other than
2 and 5 have no published slope and are left uncorrected, as
deca_device.c leaves them.

**PG_COUNT is 11 bits, not 12.** APS023 part 2 says "the least
significant 11-bits" in both §4.2 and §4.3; `deca_regs.h` masks
`0x0FFF`. Ours masks `0x07FF`. A count above 2047 is where the two would
part, and the vendor's own worked example (API example 09b) carries a
reference of 0x369.

## Manual versions

2.12 was the reference for the first round. 2.15 (244 pages) lists in
its change log the edits after 2.12: LDE_CFG1 and LDE_CFG2 NLOS notes,
OTP Table 10 (part id in word 6), PLL2_SEQ_EN at PMSC_CTRL0 bit 24
(unused here), RXRFTO/LDEERR wording, the transmitter configuration
procedure, and the DWSFD precedence note.

**2.18** (249 pages, dated July 2019, the current revision) closes the
gap. Its change log gives the edits after 2.15, and every one was chased
down:

| Rev | Edit | Bearing on the driver |
| :-- | :--- | :-------------------- |
| 2.16 | Table 38, channel 5 default | **RF_TXCTRL `0x001E3FE0` → `0x001E3FE3`**; adopted 2026-09-16 |
| 2.16 | PRES_SLEEP defined (AON_WCFG) | None: the driver defines only the two ONW_* bits, and has no sleep path |
| 2.16 | PART/CHIP/LOT ID scheme, Appendix 4 | None; OTP decoding the driver does not do |
| 2.17 | HIRQ_POL "as part of 0x04" | A correction to §2.2.2, which had said 0x0D. The register map was right all along, and so is the driver |
| 2.18 | Fig 10, PHR 21 bits → 19 | None; the driver's "7-bit length" statement is about TFLEN, untouched |
| 2.18 | §7.2.31.1 coarse gain 3 dB → 2.5 dB, range 33.5 → 30.5 dB | **The manual TX power encoding**; see **Fixed** |
| 2.18 | 0x19 SYS_STATE described | An opportunity, not a defect: the driver defines the register, never reads it, and documents IDLE preconditions it cannot check. APS022 §4.3-4.6 tabulates the values |
| 2.18 | §7.2.40.9 preamble timeout comment | **The PTO is suspendable**; see **Fixed** |
| 2.18 | Table 40, TC_PGDELAY channel 5 → `0xB5` | **The other half of the channel 5 row**; adopted 2026-09-16 |
| 2.18 | NLOS note removed from LDE_CFG1/CFG2 | None: `lde_cfg2` comes from the PRF table and is never the 0x0003 the note named |

APS022 v1.4 (Qorvo, 2024, 23 pages) was read in the same round. It
settles the TXPUTE candidate in the refuted table, supplies the Ton
constraint on delayed sends, and tabulates SYS_STATE. Nothing in it
contradicts the driver.

The errata history ends at 1.4 (15 April 2021); whether a newer revision
exists is still unchecked.

## Tooling

- **Locally**: `make lib OSAL=null`, `make check-options` (all 128
  option combinations, `-Wall -Wextra`, zero warnings; it was 256 when
  the audit ran, see **Status**), `clang --analyze` on both sources (no
  reports).
- **On node A** (Debian, LLVM 19.1.7, Cppcheck 2.17.1, GCC 12), over the
  core plus `port/null`: `gcc -O2 -Wall -Wextra -fanalyzer` reports
  nothing. `clang-tidy` (`clang-analyzer-*`, `bugprone-*`, `cert-*`,
  `misc-*`) gave the two `switch` warnings since fixed, plus two
  narrowing conversions checked to be range-safe (the temperature result
  fits `int16_t` for any 8-bit delta; the RX_TTCKO cast is the intended
  sign extension); the rest is `_dw1000_*` reserved-identifier naming
  and `memset`/`memcpy` advisories. `cppcheck --force
  --check-level=exhaustive` (`warning,style,performance,portability`)
  aborted on the directive inside the assert, since rewritten; with that
  assert rewritten on a scratch copy the whole tree was clean across all
  option configurations, bar the identity byte-swap macros on
  little-endian and two pointers that could be `const`.
- **Would widen the hunt**: `port/emulation` now carries a register
  model and `make check` runs four tests against it, which is most of
  the register-write recorder this audit asked for. The 2026-09-16 round
  turned each of its findings into a regression test against it, which
  is the practice this entry asked for; the manual-audit findings above
  still have none.

## Method

Seven review pieces ran in parallel: the register map in two halves,
and five function groups (initialisation and clocks, radio
configuration, transmit, receive, event processing). Each cited the
code line and quoted the manual for every claim. Every High and Medium
was re-derived from the manual text, and for tables from the rendered
PDF page, before entering this file. A candidate the vendor driver
shares, that the manual contradicts elsewhere, or that measurement
refutes was moved to the refuted table rather than downgraded silently.

The second round, once the 2.18 and APS022 PDFs arrived, was narrower:
walk 2.18's change log entry by entry from 2.16 forward, read each cited
page, and check the driver against it; then read APS022 whole. Table
values were confirmed on the rendered page, not on extracted text; the
channel 5 RF_TXCTRL cell needed it, since Decawave typeset it with a
stray space. Every claim in that round is checked against the current
tree, not against the audited commit.
