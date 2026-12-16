# Design of the DW1000 driver

Why the driver is shaped the way it is, what the port contract asks of a
new host, and how the build and the checks fit together. For using the
driver, read [`README.md`](README.md); for the traps an application
falls into, [`hw/drivers/dw1000/README.md`](hw/drivers/dw1000/README.md);
for what the core does inside,
[`hw/drivers/dw1000/DESIGN.md`](hw/drivers/dw1000/DESIGN.md).

## One core, one port, and nothing between them

The driver is split so that the part which knows about the chip knows
nothing about the system it runs on. The core holds the register map,
the tuning tables and the transmit and receive sequencing, and contains
no RTOS call and no vendor header. Everything host-specific sits behind
`<dw1000/osal.h>`, a contract small enough to state in a table, with one
implementation per supported system.

The reason is that the chip facts are the expensive part. A register
sequence, a tuning table indexed by channel and PRF, the order in which
the LDE microcode has to be loaded: each of those cost a reading of the
User Manual and, often, a measurement. They are worth writing once. What
a host contributes is an SPI transfer, a GPIO write and a delay, which
is worth writing per host and nothing more.

Two consequences that shape the code. The core never allocates and never
blocks on anything but a delay, because it cannot know what either would
mean on the host. And every register access carries a comment naming the
User Manual section or table that prescribes it, so that a disagreement
between the code and the chip can be settled by reading rather than by
experiment. [`AUDIT.md`](AUDIT.md) is the record of that reading.

The names come from the manual too. A register, a sub-register offset, a
field or a bit is spelled the way the User Manual spells it, and is
never adjusted to fit a convention of this driver's: `DIS_DRXB` stays
`DIS_DRXB` even though the configuration field that drives it is called
`dblbuff`, and stays it even though the bit is inverted (setting it
turns double buffering off). That is what makes `dw1000_reg.h` checkable
against §7.2 definition by definition, which is how it was audited, and
it is why grep on a name out of the manual finds the code that
implements it. The house conventions apply to everything the driver
names itself, which is where the boundary falls: the `_dw1000_` prefix
for internals, and one spelling per concept for the rest.

## The tree

```text
decawave-drivers
├── hw/drivers/dw1000              the portable core
│   ├── include/dw1000
│   │   ├── dw1000.h               driver API, config and radio structs
│   │   ├── dw1000_send.h          frame transmission helpers
│   │   ├── dw1000_lead.h          a delayed send's lead, measured
│   │   ├── dw1000_validate.h      human radio values to radio fields
│   │   ├── dw1000_state.h         read the radio back off the chip
│   │   ├── dw1000_reg.h           register, field and flag definitions
│   │   ├── dw1000_otp.h           OTP memory map
│   │   ├── dw1000_bswap.h         endian helpers
│   │   └── dw1000_version.h       the release, and nothing else
│   ├── src                        dw1000.c, dw1000_txrx.c,
│   │                              dw1000_send.c, dw1000_format.c,
│   │                              dw1000_lead.c, dw1000_validate.c,
│   │                              and dw1000_state.c which is the one
│   │                              optional source
│   ├── README.md                  the pitfalls guide, for applications
│   └── DESIGN.md                  how the core works inside
│
├── port                           one OSAL per host, pick one
│   ├── unix                       through the bitters library
│   ├── zephyr                     Zephyr 2 and later
│   ├── chibios                    ChibiOS, SPI API v1 or v2
│   ├── mynewt                     Apache MyNewt
│   ├── cf2                        Crazyflie 2.x, on FreeRTOS
│   ├── emulation                  a register model, no chip
│   └── null                       no hardware, for compile checks
│
├── probe                          a two-way-ranging instrument, built
│                                  on the driver rather than part of it
├── sniffer                        forwards captured frames over ethernet,
│                                  or writes them as pcapng
│
├── dw1000.cmake                   the file list, read by both of these
├── Makefile                       compile checks, vendoring, doxygen
├── scripts                        reads dw1000.cmake for the Makefile
├── tests                          what `make check` runs
├── zephyr                         Kconfig and CMakeLists, as a module
├── docs                           the vendor shelf: manuals, errata
└── doc                            generated doxygen output, and bench/
```

`probe/` and `sniffer/` are applications that consume the driver, not
parts of it. They live here because they are built against this driver
and nothing else, and because a measurement is interpretable only if the
driver that produced it is known; co-located, that pairing cannot be
forged.

## Writing a port

An OSAL is a header and a source file. The header defines the types and
the macros, the source implements the SPI transfers. The whole contract:

| Symbol                               | Purpose                      |
| ------------------------------------ | ---------------------------- |
| `dw1000_ioline_t`                    | a GPIO line                  |
| `DW1000_IOLINE_NONE`                 | sentinel for "not wired"     |
| `_dw1000_ioline_set/clear()`         | drive it high or low         |
| `_dw1000_ioline_pull_low/release()`  | reset line: low, then let go |
| `_dw1000_ioline_get()`               | its physical level, 1 or 0; -1 when the port cannot read it or for `DW1000_IOLINE_NONE` |
| `_dw1000_delay_usec/msec()`          | busy wait, or sleep          |
| `DW1000_ASSERT(cond, reason)`        | programming-error trap       |
| `dw1000_spi_driver_t`                | bus handle, plus `int error` |
| `_dw1000_spi_send/recv()`            | header then data, CS around  |
| `_dw1000_spi_low_speed/high_speed()` | probe slowly, then run fast  |
| `DW1000_CYCLE_CLOCK`, `_dw1000_cycles_get/hz()` | optional: the clock of `DW1000_WITH_PROFILING_SPI` |

Copy `port/null`, which implements all of it wired to nothing, and fill
it in. Only the probe's check and rxclear roles call `_dw1000_ioline_get()`,
on the IRQ line; `port/null`, `cf2`, `chibios` and `mynewt` return -1, no bench
having verified a read there. Three rules the existing ports learned the hard way.

**A failed read must zero the caller's buffer.** The core's register
helpers return an uninitialised local whatever happens, so a buffer left
untouched is read back as register content.

**The first failure is latched in `spi->error` and left for the caller
to clear.** The core has no error path of its own to carry it, so a port
that clears the field itself loses the only report there is. Every port
but `port/null` hands it to the driver through `DW1000_SPI_ERROR()` and
`DW1000_SPI_ERROR_CLEAR()`, which the driver clears at the start of
`dw1000_read_temp_vbat()` and `dw1000_tx_measure_lead()`: a host that
reads the field itself reads it before those calls, after each of its
own operations.

**`DW1000_ASSERT` is not validation, and the port decides whether it
survives.** Six of the seven ports map it to something that vanishes in
a release build: `assert()` under `NDEBUG`, `__ASSERT` without
`CONFIG_ASSERT`, `osalDbgAssert` without `CH_DBG_ENABLE_ASSERTS`. Only
`port/cf2` traps unconditionally, with a breakpoint. Anything the driver
must reject in a shipping build is therefore checked separately and
reported through a return value; the asserts catch programming errors
during development and are not a safety net.

How the header and the data reach the wire is the port's own business:
the core hands them over separately and asks only for one chip-select
span around both. `port/unix` passes two segments to one transfer,
`port/cf2` copies both into its bounce buffer, and `port/zephyr` copies
a small access into one buffer when the SPI controller charges for a
second one (`CONFIG_DW1000_SPI_ONE_BUFFER_MAX`). A cost that belongs to
one host's controller is settled in that host's port, never in the core.

The two speeds are a chip requirement, not a convenience: the DW1000
must be probed below 3 MHz until its PLL is up, and run fast afterwards.
`dw1000_initialise()` calls both.

## Where an SPI transfer counts

`DW1000_WITH_PROFILING_SPI` charges each transfer to one path. The
kind of an event pass is known only once its status word has been
read, and that read is itself a transfer of the pass, so the pass's
transfers are held in a tally of their own and, when the pass ends,
committed as an rx sample (a good frame reported), a done sample (a
completion reported and no frame) or dropped. One index, `spi_at`, says
where the next transfer goes:

| `spi_at` | Set by                         | Restored by                  |
| -------- | ------------------------------ | ---------------------------- |
| `PASS`   | `dw1000_process_events()` entry | its exit                    |
| `RX_OK`  | just before `rx_ok`            | its return (back to `PASS`)  |
| `SEND`   | a send (`dw1000_tx_send()`, `dw1000_tx_sendv()`, `dw1000_tx_extended_vsendv()`) | its return (back to the one before) |
| `NONE`   | default                        |                              |

A send saves the index and puts it back, so a send from `rx_ok` or
`tx_done` pauses the pass and every transfer counts once. The transfer
reads the clock only when the index is not `NONE`, so outside the paths
the cost is a load and a branch. The pass is the unit rather than the
frame's own reads because the figure wanted is what one received
frame costs the host, re-arm and status traffic included.

## Why the options are compile-time

Ten of the eleven `DW1000_WITH_*` options change the public headers.
Three add fields to `struct dw1000_radio` (`SFD_TIMEOUT`,
`PROPRIETARY_SFD`, `PROPRIETARY_LONG_FRAME`), and `DEBUG` adds one to
`dw1000_config_t` and several to `dw1000_t`. Five add entry points:
`EXTENDED_SEND` and `PROFILING` (with fields in `dw1000_t`) to
`<dw1000/dw1000_send.h>`, and `EVENT_COUNTERS`,
`ACCUMULATOR` and `TEMP_COMPENSATION` to `<dw1000/dw1000.h>`.
`PROPRIETARY_PREAMBLE_LENGTH` adds the non-standard `DW1000_PLEN_*`
values, and `PROPRIETARY_LONG_FRAME` also changes
`DW1000_FRAME_MAXSIZE` from 127 to 1023 and with it every buffer sized
from it. Only `SFD_TIMEOUT_DEFAULT` stays inside `dw1000.c`. None of
the rest can be decided after the driver is compiled, and none of it can
differ between the driver and its caller without the two disagreeing
about a struct layout or a symbol.

That is also why they are options at all rather than always-on. The
proprietary modes are outside 802.15.4, the long-frame mode quadruples
the frame buffers, and the event counters, the accumulator read and the
temperature corrections are code a ranging node does not need. An MCU
with 32 KB of RAM should not pay for features it does not use, and a
deployment that must stay standard should not be able to reach the ones
that leave the standard.

The consequence for whoever vendors the driver is the one warning worth
repeating: define the set in one place the whole build sees. Nothing in
this tree selects any of them, which is deliberate (the consumer
decides), and it is why `make check` exists.

## Why the delayed-send lead is a run-time argument

It used to be a compile-time option, and it cannot be, because it has
two parts and no single build-time number can carry both.

The first part is the airtime of the preamble and SFD. What a delayed
send programs is the RMARKER, the *end* of the SFD (APS022 §5.4), so the
chip has to be transmitting well before it: about 138 µs at a 128 symbol
preamble, 1.05 ms at 1024, and 4.2 ms at 4096. That depends on the radio
configuration, so the driver computes it at `dw1000_configure()` and
`dw1000_tx_get_preamble_airtime()` reports it.

The second part is the host's own latency between reading the system
time and writing `TXSTRT`, which only the host knows.

A third part is no measurement's: the transmitter's power-up after
`TXSTRT`, and the host being preempted in the middle of the sequence.
The host covers both with an allowance of its own choosing.

All three are the caller's to add up. A lead always means the lead to
the RMARKER and is programmed as given, whether it is a default set once
through `dw1000_tx_set_default_delay()` or a `DW1000_TX_DELAYED_DELAY`
passed with one send. Until a default is set there is none, and every
delayed send has to carry its own. A lead at or below the airtime cannot
be met and is refused, so a default left over from a shorter preamble
shows up at the next send rather than as a lost frame.

### Measuring the host term

`dw1000_tx_measure_lead()` measures the second part on the host it runs
on, and reports the first beside it. It lives in a source of its own
(`dw1000_lead.c`) and drives the send path through the public call: each
trial is a `dw1000_tx_extended_send()` like any other, so what it times
is a send exactly as a host makes one. Of the driver's internals it
reads the antenna delay and sets one flag, `tx_trials`, which the send
path honours by counting neither its late counters nor its latency for
the trials. Both ends of a sample
come from what any caller has. The start is the system-time read that
dated the send, recovered from the timestamp the send embeds in the
caller's frame: that stamp is the dating read plus the lead plus the
antenna delay, rounded up by less than 8 ns. The end is a system-time
read made as soon as the send returns, which is one small register read
past `TXSTRT` (the send's own too-late check), so a sample is longer
than the host term by that much, on the safe side.

The trial is programmed `DW1000_TX_LEAD_TRIAL_GUARD_US` (5 ms) beyond
the airtime, so it is never late, and `dw1000_txrx_off()` stops it at
once; a third read bounds when that happened, and a trial not stopped
within the guard is refused as `DW1000_TX_ERR_TOO_LATE`, since its
preamble may have started: the answer a trial held up before `TXSTRT`
already gets from the chip, the cause and the remedy being the same.
A trial whose `SYS_TIME` reads cannot be readings, any of the nine
low-order bits set (UM §7.2.8: they are always zero) or the read after
the send not between the dating read and the third, is refused as
`DW1000_TX_ERR_SPI`, tested first: an all-ones third read would
otherwise read as late. So a measurement costs no airtime. The trials are not sends, and the
too-late counters are left as they were found.

It reports the minimum, median, 99th percentile and maximum of the
samples (nearest rank). The samples are kept in the caller's array, so
the caller decides how many trials there are and where a few hundred
words of memory come from. The figure a lead is built from is the 99th
percentile: the median would make one send in two late, and the maximum
lets one interrupt in a hundred trials set the lead for every send
after it. It adds up the lead from it: the airtime, plus that
percentile, plus `DW1000_TX_LEAD_ALLOWANCE_US` (50 us, a host's to
redefine) for the transmitter power-up and the preemption no trial
met; the retry follows the driver's rule.

What a stack does with a lead is the same everywhere, so it lives
beside the send rather than in each stack: `dw1000_tx_lead_fixed()`
for one given by hand, `dw1000_tx_lead_check()` against the radio as
configured when asked, `dw1000_tx_lead_set_default()`, and the two
lines that report it, `dw1000_tx_lead_format_terms()` and
`dw1000_tx_lead_format_summary()`, whose bytes every stack prints the
same, as it does `dw1000_tx_latency_format()`'s. These are in the send
component, not in `dw1000_lead.c`: a host with a fixed lead compiles no
measurement. A lead given in microseconds is rounded up to ticks and
read back truncated, so a line shows the microseconds given.

What it reads on four hosts (channel 5, PRF 64 MHz, 6.8 Mbps,
128-symbol preamble, so 138 us of airtime; 100 trials a boot, 3 to 5
boots a board). The lead is the airtime, plus the host's 99th
percentile, plus an allowance of 50 us:

| Host                   | SPI               | One buffer | Host p99      | Lead          |
| ---------------------- | ----------------- | ---------- | ------------- | ------------- |
| nRF52840-MDK           | legacy SPI, 8 MHz | to 32      | 272 to 303 us | 460 to 492 us |
| nRF52840-MDK           | SPIM3, 16 MHz     | to 32      | 308 us        | 496 us        |
| nRF52840-MDK           | SPIM3, 16 MHz     | none       | 436 to 451 us | 624 to 639 us |
| DWM1001-DEV (nRF52832) | SPI, 8 MHz        | to 32      | 270 to 308 us | 458 to 496 us |
| DWM1001-DEV (nRF52832) | SPI, 8 MHz        | none       | 287 us        | 475 us        |
| Raspberry Pi 4 B       | spidev, 19 MHz    | no such    | 49 to 122 us  | 237 to 310 us |

With those leads and every send delayed, no first attempt was late in
about 2400 sends a board over 210 s, on any of the three boards; the Pi
was measured (1000 trials a call, 100 calls a run) and not run in
service.

The Pi's spread is its CPU clock, not its scheduler: with the
`performance` governor the 99th percentile is 49 to 51 us, and with
`ondemand`, as deployed, the clock dips every five seconds and the
trials it catches make the whole tail. Real-time scheduling shortens
the maximum and little else.

Two things to read in it. The host term is a handful of small register
accesses, so it follows what one access costs on the host's SPI
controller, and with it the port's one-buffer limit
(`CONFIG_DW1000_SPI_ONE_BUFFER_MAX`): on SPIM3 the lead is 140 us longer
without that path. A measured lead follows by itself; a lead fixed by
hand holds for one controller and one limit, as it holds for one
preamble length. And with 100 trials the nearest-rank 99th percentile
is the second-largest sample, so two trials that catch a 35 us outlier
move it to the maximum: that is the 270 or 308 us of the DWM1001 from
one boot to the next. More trials steady it.

A measurement of the whole lead, a binary search over the delay passed
to real sends, reports one figure that the luckiest trial at the
boundary sets, airtime included; it transmits a frame per step, and
cannot tell the host term from the airtime or a typical send from a
lucky one. That is why the terms are measured apart.

`dw1000_tx_get_late_counters()` is how a lead is then judged in
service: the sends handed to the chip, the first attempts it refused as
too late, and the retries it refused as well.

Transmit power is left out of the options for a related reason: it is
part of `dw1000_radio_t` and `DW1000_TX_POWER(dB)` names it outright, so
a board whose RF path differs from the reference one is corrected where
the radio is configured rather than by a build switch. The usual case is
a DWM1000 module driven by software written for the EVB1000 evaluation
board, which wants roughly 3 dB above the calibrated default for its
channel and PRF; those defaults are `manual_tx_power[]` in `dw1000.c`,
encoded as UM §7.2.31.4 describes.

## Why vendored, not installed

There is no `make install` and no `pkg-config` file. Since the options
change the public headers, a shared library could not carry them: two
consumers of one `libdw1000.so` with different option sets would
disagree about `dw1000_config_t`, and nothing would say so. A
`pkg-config` file naming one option set would be a trap of the same
shape.

So the driver is compiled into its consumer, once per project, against
whichever OSAL is on the include path, and the top-level `Makefile` does
the other half of the job: it answers what to compile and with what
flags. `make lib` builds `libdw1000.a` locally, which is useful for a
quick check and is not how a project should consume the driver.

## One file list

`dw1000.cmake` is the single place the file list lives. A CMake consumer
includes it directly; the `Makefile` reads it through
`scripts/manifest.sh`, which parses the `set()` calls. Adding a source
or a port means editing that file and nothing else.

It defines variables rather than targets, for the reason above: a target
would bake in one option set and hide it from the consumer. It also
parses the three numbers out of `dw1000_version.h` into `DW1000_VERSION`,
so the version cannot be written twice.

`tests/check-manifest.sh` fails if either side starts keeping a list of
its own again, which is the failure this arrangement exists to prevent
and the one that would otherwise be found months later by a build that
silently stopped compiling a file.

## The checks

`make check` is preflight: it runs none of the suite below, and needs
nothing built.

| Check                 | Proves                                      |
| --------------------- | ------------------------------------------- |
| `check-options`       | the options compile, every pair of factors  |
| `check-manifest`      | `dw1000.cmake` still describes the tree     |
| `check-radio-options` | the sniffer takes the probe's radio options |

None of them needs hardware, which is the point: a check that needs a
DW1000 on a bench is a check that does not run.

`check-options` compiles the core over the fifteen boolean options,
against `port/null` and with `-fsyntax-only`. Nothing
in this tree selects any of them (whoever vendors the driver does),
so without this an option that stopped compiling would be found by the
one consumer who wanted it, which is how `DW1000_WITH_EXTENDED_SEND=0`
came to spend an unknown length of time broken. It also names
`dw1000_state.c` explicitly, because that source is absent from
`DW1000_SOURCES` and nothing else would ever compile it.

The options are grouped into factors. Options whose `#if`s nest in one
another or share a condition form one factor; every other option is a
factor of its own. `FACTORS` in `tests/check-options.sh` declares them,
with the defaults:

| Factor   | Options (prefix `DW1000_WITH_`)                                    | Values |
| -------- | ------------------------------------------------------------------ | ------ |
| PREAMBLE | `PROPRIETARY_PREAMBLE_LENGTH`                                      | 2      |
| R        | `PROPRIETARY_SFD` `PROPRIETARY_LONG_FRAME` `SFD_TIMEOUT` `SFD_TIMEOUT_DEFAULT` | 16 |
| P        | `EXTENDED_SEND` `PROFILING` `PROFILING_TXSTRT`                     | 6      |
| SPIP     | `PROFILING_SPI`                                                    | 2      |
| EVENTS   | `EVENT_COUNTERS`                                                   | 2      |
| ACC      | `ACCUMULATOR`                                                      | 2      |
| TEMP     | `TEMP_COMPENSATION`                                                | 2      |
| DEBUG    | `DEBUG`                                                            | 2      |
| SPIC     | `SPI_COUNT`                                                        | 2      |
| FORCE    | `TEST_FORCE`                                                       | 2      |

P has 6 values, not 8: `PROFILING_TXSTRT` without `PROFILING` is an
`#error` (`NEEDS` in the script), so it is not a value. `PROFILING_SPI`
is a factor of its own: the send functions are written once, its
hooks no-ops without it (`dw1000.h`), so no `#if` of it nests in
`EXTENDED_SEND`.

| Run                   | Compiles                                    | Time  |
| --------------------- | ------------------------------------------- | ----- |
| `make check`          | 292: at most two factors off the defaults   | 41 s   |
| `make check FULL=yes` | 24576: all 32768 combinations, 8192 skipped | not timed; 32 min at half as many |

The base point is the defaults, as the README's table gives them. The
default run compiles the base, each factor through all its values, and
each pair of factors through all their value pairs. A failure caused by
options in at most two factors is caught by every `make check`. One that
needs three or more factors off their defaults at once is caught only by
the full run, which `make tag` makes. Times are with `JOBS=4` at idle
priority; the 44 s is the whole `make check`.

That guarantee holds only while the factors are independent, so a
nesting guard runs first, over `hw/drivers/dw1000` and `port/null`. It
fails on an `#if`, `#ifdef`, `#ifndef` or `#elif` that names:

- an option in no factor;
- options of two factors in one condition;
- an option of one factor nested in a condition on another, or as an
  `#elif` of one.

A new option joins the factor of the option its `#if` nests in or shares
a condition with; otherwise it is a new line, a binary factor of its own.
`sh tests/check-options.sh -g` runs the guard alone.

The run prints a row of dots so that it is visibly working. One broken
option breaks many configurations, so failures are
grouped by the errors they produced and reported once per group, with
the options every member of the group shares, which is the option to
go and look at:

```text
  FAILED  64 combinations, all with these errors.
          What they have in common: DW1000_WITH_EXTENDED_SEND=0
```

`make check WERROR=yes` is the CI form.

## The suite

`make tests` builds and runs what `check` does not: four targets, each
its own program built and actually run, none needing hardware.

| Test              | Proves                                                  |
| ----------------- | -------------------------------------------------------- |
| `tests-validate`  | the radio-value validation matches `dw1000_configure()` |
| `tests-emulation` | the driver runs against a model of the chip             |
| `tests-probe`     | the probe's record format, settle rule and roles        |
| `tests-sniffer`   | the sniffer's host-buildable logic                      |

`tests-emulation` needs `port/emulation`, which is the one port requiring
nothing installed and no server: it is what lets this be run rather than
only compiled. `tests-probe` and `tests-sniffer` build against the same
port for the same reason.

`make tests WERROR=yes` is the CI form, same as `check`.

## The version scheme

The release is written in exactly one place, `dw1000_version.h`, because
a C header can read no other file: a consumer must be able to have the
version without running anything. Everything else parses those three
lines (`dw1000.cmake` for `DW1000_VERSION`, `scripts/manifest.sh` for
the `Makefile`), so nothing can disagree with the header.

The git part reaches the code only through `-DDW1000_VERSION_GIT`, which
`make lib` passes and `make sources` hands over for a vendoring build to
pass on. `scripts/gitversion.sh` works it out, and it deliberately
answers nothing when the answer would be somebody else's: a tarball has
no repository, and a tree copied into another project's repository would
otherwise report that project's tags and dirt as the driver's.

Bumping a release is editing the three numbers, committing, and
`make tag`, which reads the number out of the header rather than having
it typed again:

```sh
$EDITOR hw/drivers/dw1000/include/dw1000/dw1000_version.h
git commit -am 'Bump the version to 1.1.1.'
make tag                             # v1.1.1, from the header
git push origin v1.1.1
```

`make tag` refuses an unclean worktree or an existing tag, then asks,
then runs the whole check suite, the full option matrix included, and
builds the manuals, a LaTeX error or an undefined reference failing it,
before it tags, so declining costs nothing and nothing gets tagged that
the suite and the manuals have not passed. `YES=1`
answers yes for a script, and a non-interactive run without it declines,
which is the safe way round. It pushes nothing.

A tag made by hand can still disagree, so `scripts/checktag.sh` gates
the other direction from inside `make check`. On a tag with a clean
worktree, a release build, which has no later chance to be wrong,
the header must say what the tag says; anywhere else it must be at or
ahead of the nearest tag. Bumped-but-not-yet-tagged is the normal state
between releases and passes; behind a tag that exists does not. It says
nothing at all where the answer would be somebody else's.
