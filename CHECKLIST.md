# Closing a round on decawave-drivers

What has to be true before a unit of work here is done, and before a
release.

## Gates

Run in order, on what will be committed (the index, not a working copy
holding someone else's changes). A red gate is answered first.

- [ ] `make check WERROR=yes` (preflight: the option matrix, the manifest, the shared radio options)
- [ ] `make tests WERROR=yes` (the suite: validation, emulation, probe, sniffer)
- [ ] `make manuals` (the probe, sniffer and emulation manuals: a LaTeX error or an undefined reference fails it)

## Documents

Re-read each that describes code this round changed, against that code:
every option, default, range, output field and number it states.

- [ ] `README.md`, `DESIGN.md`: the driver's API, options and build; the decision this round took and the alternative it rejected
- [ ] `probe/README.md`, `probe/DESIGN.md`, `docs/probe/chapters/`: does each still state what the probe does, and do the three agree?
- [ ] `sniffer/README.md`, `sniffer/DESIGN.md`, `docs/sniffer/`: the same for the sniffer
- [ ] `port/emulation/README.md`, `docs/emulation/`: the same for the chip model
- [ ] `DW1000.md`, `INVESTIGATE.md`, `AUDIT.md`: did this round find, settle or contradict a fact about the chip?
- [ ] `TODO.md`: is a design this round built still listed, or a failure it found missing?
- [ ] `CLAUDE.md`: does every pointer resolve, and are this round's traps in it?

Before a release, every document above is read against the code as a
whole, not only the parts the round touched: a review by two readers
of different model families, each finding checked against the tree.

## Release

- [ ] Does this round move the number? It lives in `hw/drivers/dw1000/include/dw1000/dw1000_version.h` alone; the user decides and edits it.
- [ ] `make tag` (after the bump is committed: it runs the three gates above, then tags; it pushes nothing)
