# `kwavers-driver` → `electra` Migration Ledger

This document tracks the incremental vertical-slice migration of general-purpose
PCB layout, DFM, and engineering-physics modules from `kwavers-driver 0.7.0`
(`repos/kwavers/crates/kwavers-driver`) into `electra`.

> [!NOTE]
> All Phases 1–6 are merged on `origin/main` across both repositories:
> `electra` (`4000650`, `5c3c97f`, `1801c23`, `54af6b2`, `b2ab8d5`) and
> `kwavers` (`351bd9525`, pinning `electra-*` including `electra-network 0.12.1`
> to `54af6b28b92ffd1b2f629726708b4939037dffcf`). Zero external direct
> dependencies (`scripts/check-dependencies.py`), `#![forbid(unsafe_code)]`,
> `#![deny(missing_docs)]`, and `aequitas 0.14.0` SI quantities (`tyche-core`
> for deterministic placement annealing).

## Phase Status Overview

| Phase | Slice | Source (`kwavers-driver/src`) | Target (`electra`) | Status |
| --- | --- | --- | --- | --- |
| 1 | Geometry, board storage, rotation/role, length, UUIDs | `geom`, `board`, `place`, `route`, `kicad` | `electra-board::{geom, board, place, route, kicad}` | Merged (`kwavers #1177`) |
| 2A | Board physics calculators | `physics::{ampacity, dielectric, pdn, si, emi}` | `electra-board-field::{ampacity, dielectric, pdn_budget, si_emi}` | Merged (`4000650`) |
| 2B | Generic `Board<S>` DFM post-processing | `dfm/{tracks, vias, miter, copper}.rs` | `electra-board::dfm::{tracks, vias, miter, copper}` | Merged (`5c3c97f`) |
| 3 | Grid, rules, physics cost, PathFinder router & grid/diagonal DFM | `geom.rs`, `rules.rs`, `cost/`, `route/`, `dfm/{tracks, diagonal}.rs` | `electra-board::{geom, rules, cost, route, dfm}` | Merged (`1801c23`) |
| 4 | Placement annealing, KiCad import/export, SVG render, KiCad CLI, thermal physics & co-optimization | `place/`, `io/`, `render/`, `kicad_cli/`, `fabrication.rs`, `physics/thermal/`, `pipeline/`, `physics/{ampacity, pdn, si, emi}` parity | `electra-board::{place, kicad, render, fabrication, pipeline}`, `electra-schematic::kicad::symbol`, `electra-board-field::{ampacity, pdn_budget, si_emi, thermal, pipeline}` | Merged (`1801c23`, `54af6b2`) |
| 5 | Board audit, verification, physics validation & unified board review | `audit/`, `verify/`, `validate/{check, board_checks, transmission_line}.rs` | `electra-board::{audit, verify}`, `electra-board-field::{audit, verify, validate}`, `electra-review::board` | Merged (`1801c23`) |
| 6 | Consumer cut-over in `repos/kwavers` | `crates/kwavers-driver` | Thin delegation layer pinning `electra` | Merged (`kwavers` `351bd9525`) |

## Phase 2A: Board Physics (`electra-board-field`)

### Migration for the typed board interfaces

The updated interfaces break source compatibility with the original driver
cut-over. Keep pinned consumers on their existing revision until the caller
changes and dependency update can be tested together.

- Use `CopperWeight::from_oz_per_ft2(1.)` for nominal one-ounce foil throughout
  ampacity, IR drop, heating and rise-time analysis. The nominal thickness
  convention remains 34.8 µm per oz/ft². IPC width now returns a continuous
  `Length`. Compare physical widths before rounding. A route up to half a
  nanometre below the requirement could previously pass after nearest-nm rounding.
- `current_density` returns A/m² in base units. Multiply by a typed square
  millimetre to obtain current through that area. Pass `CurrentDensity` and
  `Energy::from_unit::<ElectronVolt>(0.9)` to Black's equation.
- Supply `pressure * gap` to Paschen breakdown. The returned minimum uses
  Pa·m. The empirical constants use Torr·cm, with one Torr defined from
  `STANDARD_ATMOSPHERIC_PRESSURE / 760.` in Aequitas 0.14.0.
- Supply loop inductance divided by routed length to the PDN budget.
  `AngularFrequency::from_frequency` and `.frequency()` handle phase rates.
  Geometric factors of 2π remain in the trace integrals.
- `channel_operating_margin`, `return_loss` and `radiated_emi` return
  `AmplitudeLevel`. Use `level.square_law_power().in_unit::<Decibel>()`
  for display. The field reference is 1 µV/m. Rise-time degradation is in
  s/m. Multiply by a typed route length to get a time.
- Build checks with paired operands, for example
  `Check::Length(Bound::lower("clearance", measured, required))`.
  Use `.passes()` for decisions and `.readout()` for display.
- `pipeline::density_potential` uses a dimensionless courtyard weight
  relative to 1 mm². The screened stencil has a 40 mm screening length
  and gain 31.25. The original score uses the absolute peak even though
  the feedback uses the normalized field. Only the dissipation callback
  supplies heat to the component thermal solve.

| Module | Exported API | Aequitas / Electra Types |
| --- | --- | --- |
| `ampacity` | `COPPER_OZ_THICKNESS`, `copper_thickness`, `ipc2221_min_width`, `current_density`, `AmpacityDeficit`, `ampacity_check<S>`, `skin_depth`, `copper_skin_depth`, `foil_ac_resistance_factor`, `black_mttf_relative`, `annular_ring`, `pth_aspect_ratio` | `ElectricCurrent`, `TemperatureDifference`, `Length`, `Frequency`, `ThermodynamicTemperature`, `Dimensionless`, `Resistivity`, `Board<S>`, `NetId`, `CopperWeight`, `CurrentDensity`, `Energy` |
| `dielectric` | `ipc2221_min_spacing`, `paschen_breakdown`, `paschen_min_air`, `air_breakdown_possible`, `caf_ttf_relative` | `PressureDistance`, `ElectricPotential`, `Length`, `Dimensionless` |
| `pdn_budget` | `target_impedance`, `holdup_capacitance`, `self_resonant_frequency`, `anti_resonance_frequency`, `max_decoupling_distance`, `plane_resonance` | `InductancePerLength`, `ElectricPotential`, `ElectricCurrent`, `ElectricalImpedance`, `Capacitance`, `Inductance`, `Time`, `Frequency`, `Length`, `Dimensionless` |
| `si_emi` | `microstrip_effective_er`, `microstrip_impedance`, `stripline_impedance`, `crosstalk_coupling`, `differential_microstrip_impedance`, `branch_match_impedance`, `channel_operating_margin`, `microstrip_propagation_delay`, `within_skew`, `risetime_degradation`, `capacitive_drive_current`, `inductive_overshoot`, `switching_loss`, `gate_drive_power`, `reverse_recovery_loss`, `radiated_emi` | `AmplitudeLevel`, `TimePerLength`, `Length`, `Dimensionless`, `ElectricalImpedance`, `ElectricPotential`, `Time`, `Frequency`, `Capacitance`, `Inductance`, `ElectricCurrent`, `Power`, `ElectricCharge`, `Area` |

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

## Phase 3: Grid, Rules, Physics Cost & PathFinder Router (`electra-board`)

Phase 3 completes the exact-integer routing grid, manufacturing/creepage rules,
physics-guided routing cost model, negotiated-congestion PathFinder router, and
grid/diagonal DFM passes:

| Module | Exported API | Role |
| --- | --- | --- |
| `electra_board::geom` | `GridSpec`, `GridError`, `MechKind`, `MechFeature`, `mechanical_features` | Exact integer nanometre 3D grid lattice, corner mounting holes, and fiducial keepouts |
| `electra_board::rules` | `ViaPolicy`, `DielectricGrade`, `DesignRules`, `CreepageRule` | General PCB design rules, SI property getters (`Frequency`, `Length`, `ElectricPotential`, `Time`, `ElectricalImpedance`), and via stack resolution |
| `electra_board::cost` | `RoutingCost`, `PhysicsCost` (`routing_cost`, `physics`, `geometry_modulated`, `adapter`) | High-voltage creepage, layer affinity, reference-plane margin, and high-speed edge/spacing cost model |
| `electra_board::route` | `Grid`, `NodeId`, `Step`, `Scratch`, `grow_tree`, `PadObstacle`, `NetTerminals`, `NetRoute`, `PathFinderParams`, `RouteOutcome`, `Router`, `emission` | Negotiated-congestion PathFinder A* router with diagonal/via clearance guards, Prim/chain-tip trees, and board track/via emission |
| `electra_board::dfm` | `tracks::{PadEntryAnchor, pad_entry_stubs, remove_orphan_copper}`, `diagonal::{chamfer_diagonal_traps, resolve_diagonal_via_clearance}` | Grid-aware pad-entry fanout, orphan copper removal, and diagonal acid-trap / via-clearance repair |

Integration tests live in
[`crates/electra-board/tests/route_pathfinder.rs`](../../crates/electra-board/tests/route_pathfinder.rs).

## Phase 4: Placement, KiCad I/O, Rendering, Thermal Physics & Co-Optimization

Phase 4 adds simulated-annealing component placement (backed by `tyche-core`),
native KiCad symbol/footprint/PCB import and export, SVG rendering, KiCad CLI
fabrication readiness, Phase 2A physics parity additions, 2D electrothermal
solvers, and the placement-to-routing co-optimization loop:

| Crate / Module | Exported API | Role |
| --- | --- | --- |
| `electra_schematic::kicad::symbol` | `SymbolPinMap`, `SymbolParseError`, `parse_symbol_pinmap`, `import_symbol_pinmap` | `.kicad_sym` pin function-to-number map with exact UTF-8 byte-offset diagnostics |
| `electra_board::place` | `footprint::{PackageFormFactor, IsolationDomain, PadDef, Model3D, FootprintDef, DielectricGrade}`, `component::{Placement, Component, Rect, ComponentClearanceViolation, component_clearance_violations}`, `energy::{Axis, CongestionField, EnergyTerms, PlaceConfig, PlaceWeights, energy}`, `anneal::{AnnealParams, anneal}` | 17-term placement energy model and deterministic simulated annealing via `tyche_core::{Counter, Seed, SplitMix64, UserDomain}` |
| `electra_board::kicad` | `sexpr::{Sexpr, SexprError, parse_sexpr}`, `footprint_import::{ImportError, parse_kicad_mod, import_kicad_mod}`, `pcb_grid::{PcbGridError, parse_kicad_pcb_on_grid}`, `export::{KiCadExportOptions, write_kicad_pcb, write_kicad_dru, write_kicad_pro, write_kicad_sch, save_kicad_pcb, save_kicad_project}` | UTF-8-offset S-expression AST parser, `.kicad_mod`/`.kicad_pcb` grid import, and zero-dependency KiCad project export |
| `electra_board::render` | `render_board_svg`, `save_board_svg` | Self-contained SVG board renderer |
| `electra_board::fabrication` | `readiness::{FabReadiness, is_exact_footprint, fabrication_readiness}`, `kicad_cli::{KiCadCli, DrcOptions, DrcReport, DrcDefectCount, FabBundle}` | Footprint exactness readiness and `kicad-cli` DRC/render/fabrication export wrappers |
| `electra_board::pipeline` | `place_board::{RoutingInputs, place_to_board, pad_entry_stubs_for_components, block_component_bodies, block_mechanical, seed_symmetric_groups, apply_emi_pair_repulsion}` | Placement-to-routing board preparation and obstacle/symmetry seeding |
| `electra_board_field::{ampacity, pdn_budget, si_emi}` | `ampacity::track_resistance`, `pdn_budget::pdn_impedance_at_freq`, `si_emi::{return_loss, trace_partial_inductance, loop_inductance, CommutationLoop, commutation_loops}` | Phase 2A physics parity fills in `aequitas 0.14.0` SI types |
| `electra_board_field::thermal` | `ThermalConductance`, `HeatTransferCoefficient`, `ThermalField`, `solve_poisson`, `power_source`, `solve_board`, `solve_electrothermal`, `joule_source`, `IrDrop`, `ir_drop`, `thermal_via_conductance`, `thermal_time_constant`, `transient_rise`, `junction_temperature`, `temperature_derated_resistance` | Steady-state 2D Poisson heat conduction, Joule heating, IR drop, thermal via conductance, and transient junction temperature |
| `electra_board_field::pipeline` | `CoOpt`, `CoOptResult`, `role_footprint_dissipation`, `cooptimize`, `cooptimize_min_layers`, `cooptimize_min_area` | Physics-coupled placement, routing, DFM, thermal, and verification co-optimization loop |

Integration tests live in
[`crates/electra-schematic/tests/symbol_pinmap.rs`](../../crates/electra-schematic/tests/symbol_pinmap.rs),
[`crates/electra-board/tests/place_anneal.rs`](../../crates/electra-board/tests/place_anneal.rs),
[`crates/electra-board/tests/kicad_import_export.rs`](../../crates/electra-board/tests/kicad_import_export.rs), and
[`crates/electra-board-field/tests/thermal_validate_coopt.rs`](../../crates/electra-board-field/tests/thermal_validate_coopt.rs).

## Phase 5: Audit, Verification, Physics Validation & Unified Review

Phase 5 separates cycle-free board-level geometric/topological auditing and
verification (`electra-board`) from field-physics validation and coupled
detectors (`electra-board-field`), and feeds the unified result into
`electra-review`:

| Crate / Module | Exported API | Role |
| --- | --- | --- |
| `electra_board::audit` | `FaultReport`, `AuditPolicy`, `FieldAudit`, `NoFieldAudit`, `audit`, `audit_with_policy`, `audit_with_field`, `weakness_field`, `rasterize_hotspots`, `rasterize_hotspots_radius`, `emi_hotspots`, `copper_area_per_layer`, `copper_imbalance`, `shorts`, `crosstalk`, `antenna`, `detect_track`, `detect_diff_pair`, `detect_high_speed`, `detect_power` | Adversarial DFM/physical-integrity board critic, hotspot congestion rasterization, and `FieldAudit` extension hook |
| `electra_board::verify` | `AcCouplingPolicy`, `AcCouplingReport`, `AcCouplingViolation`, `IsolationPolicy`, `IsolationReport`, `IsolationViolation`, `AssemblyReport`, `BomReport`, `DecouplingReport`, `ErcReport`, `KeepinReport`, `LvsReport`, `PinList`, `BoardVerification`, `erc`, `lvs`, `assembly`, `bom`, `keepin`, `decoupling_proximity`, `parasitic_ac_coupling_check`, `parasitic_ac_coupling_check_with`, `schematic_isolation_bfs`, `schematic_isolation_bfs_with`, `verify_board`, `verify_board_with_policy` | Netlist ERC, LVS connectivity, assembly/3D envelopes, BOM, keep-in, decoupling proximity, galvanic isolation BFS, and coplanar AC coupling checks |
| `electra_board_field::audit` | `ElectraFieldAudit`, `detect_antenna_impedance_mismatch`, `detect_decoupling_loop_area_violations`, `detect_charge_reservoir_violations`, `audit`, `audit_with_policy` | `FieldAudit` implementation backed by `si_emi::{microstrip_impedance, commutation_loops, capacitive_drive_current}` |
| `electra_board_field::validate` | `Bound`, `Check`, `Readout`, `PhysicsReport`, `ViaCensus`, `TransmissionLineViolation`, `min_hv_spacing`, `worst_ampacity_margin`, `core_checks`, `via_census`, `microvia_aspect_check`, `net_length`, `group_skew`, `transmission_line_threshold`, `check_transmission_line_lengths` | Whole-design SI/HV/ampacity validation checks, via census, and transmission-line length checks |
| `electra_board_field::verify` | `Verification`, `verify_all` | Sign-off verification aggregator combining `BoardVerification`, `ElectraFieldAudit`, and `PhysicsReport` |
| `electra_review::board` | `BoardReviewSubject`, `review_board` (plus `Report::{to_text, to_json, to_sarif}`) | Unified board + optional `ExtractedSchematic` review emitting `electra_review::Finding` and `Report` artifacts |

Integration tests live in
[`crates/electra-board/tests/audit_verify.rs`](../../crates/electra-board/tests/audit_verify.rs),
[`crates/electra-board-field/tests/thermal_validate_coopt.rs`](../../crates/electra-board-field/tests/thermal_validate_coopt.rs), and
[`crates/electra-review/tests/board_review.rs`](../../crates/electra-review/tests/board_review.rs).

## Phase 6: Consumer Cut-Over (`repos/kwavers` `351bd9525`)

Completed and merged in `kwavers` `main` (`351bd9525`, `+2,110 / -15,381` lines
across 116 files):

1. Pinned `electra-board`, `electra-board-field`, `electra-schematic`,
   `electra-review`, `electra-ac`, and `electra-network` (`0.12.1`, eliminating
   the earlier `0.9.7` duplicate) in `repos/kwavers/crates/kwavers-driver/Cargo.toml`
   to `https://github.com/ryancinsight/electra` rev
   `54af6b28b92ffd1b2f629726708b4939037dffcf` with `0` `[[patch.unused]]` entries
   in `Cargo.lock`.
2. Replaced `kwavers-driver/src/physics/{ampacity, dielectric, pdn, si, emi, thermal}`
   bodies with thin unit-converting wrappers delegating to `electra_board_field`.
3. Replaced `kwavers-driver/src/{geom.rs, rules.rs, fabrication.rs, cost/*, route/*, dfm/*, place/*, io/*, kicad_cli/*, render/*, pipeline/*, verify/*, validate/{check, board_checks, transmission_line}.rs}`
   and general `audit/*` bodies with thin adapters/re-exports delegating to
   `electra_board`, `electra_board_field`, `electra_schematic`, and `electra_review`
   (folding the permanent pulser-domain checks in `kwavers-driver::audit::audit`).
4. Verified `cargo fmt --check`, `cargo clippy -D warnings` (`--all-features` and
   `--no-default-features`), `RUSTDOCFLAGS="-D warnings" cargo doc --no-deps`, and
   all 4 feature matrix cells (`--no-default-features`: `514/514`, default `io`:
   `537/537`, `--no-default-features --features kwavers`: `516/516`,
   `--all-features`: `539/539`).

## Permanent `kwavers-driver` Domain Boundary

The following slices are ultrasound-pulser or repository-specific and stay in
`kwavers-driver` permanently:

- `physics/acoustic/` (transducer acoustics and beam coupling)
- `experiment/` (bench experiment scripts and capture workflows)
- `validate/kwavers_beam.rs` (kwavers acoustic-beam validation)
- `component_db/` (bill-of-materials and vendor part catalog)
- `five_level`, `pulse_skip`, `tr_switch` (pulser circuit topologies)
- `manifest/`, `stack/` (driver build manifest and stackup presets)
