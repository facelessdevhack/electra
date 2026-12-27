# Driver board extraction

The source baseline is [kwavers 34fa3f47](https://github.com/ryancinsight/kwavers/tree/34fa3f47ae07e28d433b10a22c746f2c982e042e/crates/kwavers-driver/src). The production migration merged in [kwavers #1177](https://github.com/ryancinsight/kwavers/pull/1177) at `4ec0d254`. Its lockfile pins the shared provider at `7a5d4c65`. [Consumer CI](https://github.com/ryancinsight/kwavers/actions/runs/46094394493). The driver suite passed 495 tests on the baseline and 495 tests with the extracted types delegated locally. The suite includes per-layer differential-pair length, pad entry, routing, and repeated-UUID cases.

| Electra module | Extracted driver responsibilities | Remaining driver consumers |
|---|---|---|
| `geom` | Integer nanometres, points, planar distances, polygon containment and hull | The driver's grid specification, mechanics, floorplan, router, physics and exporters use the public geometry facade. |
| `board` | Nets, layer IDs, pad connectivity, tracks, vias, zone boundaries and storage | `board::Board` specializes the shared storage to the driver grid. Routing, audit, fabrication, simulation and IO continue to use that alias. |
| `place` | Role classification, placement rotation and legal rotation policy | The driver owns footprint catalogues, the annealing schedule and its physics-guided placement objectives. |
| `route` | Midpoint and per-layer electrical trace length in original segment order | Pair auditing, coupled routing and the negotiated-congestion search remain in the driver. |
| `dfm` | Generic `Board<S>` DFM passes: collinear merge, body-junction splits, dangling-stub trim, via dedup, teardrops, plane distribution, corner mitering, clearance-bounded widening, quietest layer, and ground pour | Grid-coupled `pad_entry_stubs`, `remove_orphan_copper`, and diagonal cleanup remain queued for Phase 3. |
| `electra-board-field::{ampacity, dielectric, pdn_budget, si_emi}` | Aequitas-typed IPC-2221 ampacity/spacing, skin depth, foil AC resistance, Black electromigration, Paschen air breakdown, CAF lifetime, PDN budget/resonance, Hammerstad/Wadell impedance, crosstalk/skew, switching losses, and CISPR-22 loop EMI | Consumer cut-over merged in `kwavers` `351bd9525` (`electra-network 0.12.1` unified on the same revision). |
| `kicad` | Deterministic sequence UUID formatting and duplicate UUID audit | Driver board and schematic writers retain their emission order and generator/version conventions. |

See [kwavers-driver-migration.md](kwavers-driver-migration.md) for the full
Phase 1–6 vertical-slice ledger, Aequitas SI type mapping, and permanent
domain boundary.

The board owns its copper vectors exactly once. The grid type is chosen at compile time. Net-domain classification walks the original name without allocating uppercase text or a token vector. The UUID audit borrows each unique value and allocates output strings only for duplicates.
