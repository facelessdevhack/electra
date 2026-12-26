# `kwavers-driver` → `electra` Migration Ledger

This document tracks the incremental vertical-slice migration of general-purpose
PCB layout, DFM, and engineering-physics modules from `kwavers-driver 0.7.0`
(`repos/kwavers/crates/kwavers-driver`) into `electra`.

> [!NOTE]
> The `repos/kwavers` checkout currently carries uncommitted work from another
> active session, so all Phase 2A and 2B code lands directly inside `electra`
> with zero external direct dependencies and full `aequitas 0.14.0` SI typing.
> Consumer delegation in `repos/kwavers` (Phase 6) is queued until that
> working tree is clean.

## Phase Status Overview

| Phase | Slice | Source (`kwavers-driver/src`) | Target (`electra`) | Status |
| --- | --- | --- | --- | --- |
| 1 | Geometry, board storage, rotation/role, length, UUIDs | `geom`, `board`, `place`, `route`, `kicad` | `electra-board::{geom, board, place, route, kicad}` | Merged (`kwavers #1177`) |
| 2A | Board physics calculators | `physics::{ampacity, dielectric, pdn, si, emi}` | `electra-board-field::{ampacity, dielectric, pdn_budget, si_emi}` | Merged (`4000650`) |
| 2B | Generic `Board<S>` DFM post-processing | `dfm/{tracks, vias, miter, copper}.rs` | `electra-board::dfm::{tracks, vias, miter, copper}` | Merged (this change) |
| 3 | PathFinder negotiated-congestion router | `route/{grid, search, pathfinder, tree, emission}.rs` | `electra-board::route` | Queued |
| 4 | Placement annealing & `.kicad_mod`/`.kicad_sym` import | `place/` | `electra-board::place` / `electra-schematic` | Queued |
| 5 | Board rules, audit, and LVS/DRC verification | `rules.rs`, `audit/`, `verify/` | `electra-board::rules` / `electra-review` | Queued |
| 6 | Consumer cut-over in `repos/kwavers` | `crates/kwavers-driver` | Thin delegation layer pinning `electra` | Queued (blocked on clean `repos/kwavers`) |

## Phase 2A: Board Physics (`electra-board-field`)

Every physical interface uses `aequitas 0.14.0` quantities (plus
`electra_ac::conductor::Resistivity` and CODATA 2018 constants
`SPEED_OF_LIGHT`, `VACUUM_PERMEABILITY`, `BOLTZMANN_CONSTANT`,
`ELEMENTARY_CHARGE`).

| Module | Exported API | Aequitas / Electra Types |
| --- | --- | --- |
| `ampacity` | `COPPER_OZ_THICKNESS`, `copper_thickness`, `ipc2221_min_width`, `current_density_a_per_mm2`, `AmpacityDeficit`, `ampacity_check<S>`, `skin_depth`, `copper_skin_depth`, `foil_ac_resistance_factor`, `black_mttf_relative`, `annular_ring`, `pth_aspect_ratio` | `ElectricCurrent`, `TemperatureDifference`, `Length`, `Frequency`, `ThermodynamicTemperature`, `Dimensionless`, `Resistivity`, `Board<S>`, `NetId`, `Nm` |
| `dielectric` | `ipc2221_min_spacing`, `paschen_breakdown`, `paschen_min_air`, `air_breakdown_possible`, `caf_ttf_relative` | `ElectricPotential`, `Length`, `Dimensionless` |
| `pdn_budget` | `target_impedance`, `holdup_capacitance`, `self_resonant_frequency`, `anti_resonance_frequency`, `max_decoupling_distance`, `plane_resonance` | `ElectricPotential`, `ElectricCurrent`, `ElectricalImpedance`, `Capacitance`, `Inductance`, `Time`, `Frequency`, `Length`, `Dimensionless` |
| `si_emi` | `microstrip_effective_er`, `microstrip_impedance`, `stripline_impedance`, `crosstalk_coupling`, `differential_microstrip_impedance`, `branch_match_impedance`, `channel_operating_margin_db`, `microstrip_propagation_delay`, `within_skew`, `risetime_degradation_ps_per_m`, `capacitive_drive_current`, `inductive_overshoot`, `switching_loss`, `gate_drive_power`, `reverse_recovery_loss`, `radiated_emi_dbuv_m` | `Length`, `Dimensionless`, `ElectricalImpedance`, `ElectricPotential`, `Time`, `Frequency`, `Capacitance`, `Inductance`, `ElectricCurrent`, `Power`, `ElectricCharge`, `Area` |

Differential parity tests live in
[`crates/electra-board-field/tests/driver_physics_migration.rs`](../../crates/electra-board-field/tests/driver_physics_migration.rs).

## Phase 2B: Generic DFM Passes (`electra-board::dfm`)

All passes operate generically on `Board<S>` in exact integer nanometre
coordinates without tying `electra-board` to the driver's grid struct.

| Submodule | Exported API | Role |
| --- | --- | --- |
| `dfm` | `BoardBounds`, `PadObstacle`, `ResolvedVia` | Shared outline, clearance-obstacle, and via-stack policy records |
| `dfm::tracks` | `merge_collinear`, `split_track_body_junctions`, `trim_dangling_stubs` | Consolidate collinear runs, materialize T-junction endpoints, peel floating degree-1 stubs |
| `dfm::vias` | `default_resolve_via`, `dedup_vias`, `teardrops`, `plane_distribute_net` | Union coincident vias, add solid teardrop fillets, replace plane-net traces with stitching vias |
| `dfm::miter` | `miter_right_angle_corners` | Replace 90° H+V junctions with adaptive 135°–45°–135° chamfers guarded by foreign pad obstacles |
| `dfm::copper` | `widen_tracks`, `quietest_layer`, `ground_pour` | Clearance-bounded widening, quietest-layer selection, and thermal-relief ground pours |

Integration tests (including `electra_board::rules::contact::check` DRC
assertions) live in
[`crates/electra-board/tests/dfm.rs`](../../crates/electra-board/tests/dfm.rs).

## Phase 6: Consumer Cut-Over Plan (`repos/kwavers`)

Once `repos/kwavers` is clean:

1. Bump the pinned `electra-board` and `electra-board-field` dependency in
   `repos/kwavers/crates/kwavers-driver/Cargo.toml` to the commit containing
   Phases 2A and 2B.
2. Replace `kwavers-driver/src/physics/{ampacity, dielectric, pdn, si, emi}.rs`
   bodies with thin unit-converting wrappers delegating to
   `electra_board_field::{ampacity, dielectric, pdn_budget, si_emi}`.
3. Replace `kwavers-driver/src/dfm/{tracks, vias, miter, copper}.rs` bodies with
   thin adapters calling `electra_board::dfm::*` using the driver's `GridSpec`,
   `DesignRules::resolve_via`, and component-pad obstacle table.
4. Keep `pad_entry_stubs`, `remove_orphan_copper`, and `diagonal.rs` in the
   driver until Phase 3 migrates the grid/router representation they depend on.
5. Verify the full `kwavers-driver` test suite matches the pre-cut-over baseline.

## Permanent `kwavers-driver` Domain Boundary

The following slices are ultrasound-pulser or repository-specific and stay in
`kwavers-driver` permanently:

- `physics/acoustic/` (transducer acoustics and beam coupling)
- `experiment/` (bench experiment scripts and capture workflows)
- `validate/kwavers_beam.rs` (kwavers acoustic-beam validation)
- `component_db/` (bill-of-materials and vendor part catalog)
- `five_level`, `pulse_skip`, `tr_switch` (pulser circuit topologies)
- `manifest/`, `stack/` (driver build manifest and stackup presets)
