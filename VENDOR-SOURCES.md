# Vendor sources: the official Decawave DW1000 drivers

Where the vendor code that [`AUDIT.md`](AUDIT.md) compares ours with comes
from, and why each copy can be trusted. Two generations of Decawave's own
driver for the DW1000. They were downloaded on 2026-09-19 into a read-only
reference folder (`~/Repos/decawave-official`), which was removed on
2026-10-09; this file is what is left of it, and every row below can be
fetched again from the origin it names. None of it is built or patched.

| Directory | Generation | Version | Origin |
|---|---|---|---|
| `dw1000-api-04.00.06/` | old (bare-metal API) | 04.00.06 | Decawave's own GitHub |
| `dw1000-api-05.01.00/` | old (bare-metal API) | 05.01.00, the last one | reconstructed, see below |
| `uwb-dw1000/` | new (uwb-core driver) | master `d44078a` | Decawave's own GitHub |
| `uwb-core/` | new (stack uwb-dw1000 plugs into) | master `66f4686` | Decawave's own GitHub |

## The old generation: the DW1000 Device Driver API

`deca_device.c` and friends. This is the code the comments in our driver
cite. Decawave never published it in a repository of its own; it was a zip
from the Decawave (now Qorvo) design centre, behind a click-through
licence, and that download is no longer reachable without an account.

### 04.00.06

Taken verbatim from Decawave's own GitHub, so its provenance is direct:

    https://github.com/Decawave/dwm1001-examples @ 1b2a46e14546
    path deca_driver/

The `port/` subdirectory is the DWM1001 board glue that shipped alongside
it (SPI, sleep, mutex). It is not part of the API proper.

### 05.01.00

The last DW1000 API release. No Decawave-owned repository carries it, so
it was reconstructed from module vendors and integrators who vendored the
official zip unchanged. Five independent copies were compared and agree
byte for byte once line endings are normalised:

    RT-LOC/zephyr-dwm1001        @ 6a6015698ee4  decadriver/            (CRLF)
    insightsip/ISP3010-Examples  @ aec67d9b8a2c  apps/uwb_cw/decadriver/
    dDreamCatcher/RFCLOCK        @ b0564f5386b7  src/decadriver/
    PhilippWendel/NodeMCU-BU01   @ 043b65d01c09  lib/decadriver/
    johnxiao3/UWB_STM32_firmware @ 81459f88352a  Src/decadriver/

The copy used is RT-LOC's, which still has the CRLF line endings the
Decawave zip shipped with. Agreement across five unrelated integrators is
good evidence the files are pristine, but it is not the same thing as a
receipt from Qorvo: treat 05.01.00 as very probably original rather than
certainly so. If a licensed download is ever obtained, diff it against
this and delete this paragraph.

Copies that are *not* pristine, and why they were rejected:

  - `lab11/dw1000-driver` — 05.01.00 but with local behaviour patches on
    top, several of them in the double-buffer pointer handling that our
    own investigation is currently in. Actively misleading as a reference.
  - `d3s-trento/contiki-uwb` — Contiki integration edits.
  - `wjxway/DW1000_ESP32`, `shalabymhd/uwb_firmware` — patched.

### deca_range_tables.c

Not an omission by the integrators: Decawave **dropped range bias
correction from the driver** in 05.01.00. `dwt_getrangebias()` is declared
in 04.00.06 (`deca_device_api.h:1850`, implemented in
`deca_range_tables.c:636`) and in 05.01.00 the name survives only inside
the header's own REMOVED API LIST comment. The reason is stated in
04.00.06 itself (`deca_device_api.h:266`): the correction values are
platform dependent and belong at application level.

So the file is correctly absent from `dw1000-api-05.01.00/`. The 04.00.06
copy is the one to use because the tables themselves are still the vendor's
numbers — the only copy found alongside a 05.01.00 tree (Contiki's) is
byte-for-byte the 04.00.06 file plus one added `#include`. Read it as
04.x-era reference data, not as part of the final API.

## The new generation

`uwb-dw1000` is the DW1000 driver rewritten as a uwb-core device, for
MyNewt and for Linux. `uwb-core` is the stack around it. Both are at
upstream master; upstream has been dormant since 2020.

AUDIT.md's code-to-code comparison was made against `uwb-dw1000` at
`9503f2a`, exactly one commit behind master's `d44078a` (that commit
replaces `OS_*_CRITICAL` with `DPL_*_CRITICAL` in `dw1000_hal`), and keeps
citing `9503f2a`: check that commit out to follow it.

The generation between the two, `Decawave/mynewt-dw1000-core` (deprecated,
last touched 2020-07-09), was not downloaded. Say so if it is wanted.

## Licence

The old-generation API is proprietary Decawave code under the disclaimer
in each directory's `disclaimer.txt`: usable and modifiable in end products
that incorporate Decawave silicon, no warranty, no other licence granted.
`uwb-core` and `uwb-dw1000` carry Apache 2.0 in their own trees.
