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
