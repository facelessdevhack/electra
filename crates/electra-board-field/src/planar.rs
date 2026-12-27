//! Common scalar operations on the planar grid. Callers own all constitutive laws.
use electra_board::{
    geom::{GridSpec, Nm},
    place::{Component, FootprintDef},
};

/// Deposit each positive weight uniformly over covered cell centres. Divide after
/// splitting to preserve the per-cell rounding and the ordering of overlapping sources.
pub(crate) fn deposit(
    spec: GridSpec,
    comps: &[Component],
    lib: &[FootprintDef],
    weight: impl Fn(&FootprintDef) -> f64,
    divisor: f64,
) -> Vec<f64> {
    let mut q = vec![0.; spec.nx * spec.ny];
    if spec.is_empty() || !divisor.is_finite() || divisor <= 0. {
        return q;
    }
    for c in comps {
        if c.fp >= lib.len() {
            continue;
        }
        let p = weight(&lib[c.fp]);
        if !(p.is_finite() && p > 0.0) {
            continue;
        }
        let rect = c.courtyard(lib);
        let cells = spec.cells_in_rect(
            c.placement.pos,
            Nm((rect.max.x - rect.min.x).0 / 2),
            Nm((rect.max.y - rect.min.y).0 / 2),
        );
        if cells.is_empty() {
            continue;
        }
        let p_per_cell = p / cells.len() as f64;
        let q_cell = p_per_cell / divisor;
        for (ix, iy) in cells {
            q[iy * spec.nx + ix] += q_cell;
        }
    }

    q
}

/// Row-major Gauss–Seidel sweeps with zero Dirichlet boundary.
pub(crate) fn relax(
    spec: GridSpec,
    diagonal: f64,
    iters: usize,
    rhs: impl Fn(usize) -> f64,
) -> Vec<f64> {
    let (nx, ny) = (spec.nx, spec.ny);
    let mut t = vec![0.; nx * ny];
    if nx >= 3 && ny >= 3 && diagonal > 0. {
        for _ in 0..iters {
            for iy in 1..ny - 1 {
                // The left neighbour is the last update in this sweep. Carry
                // it across the row instead of reloading it after every store.
                let mut left = 0.0;
                for ix in 1..nx - 1 {
                    let i = iy * nx + ix;
                    left = (left + t[i + 1] + t[i - nx] + t[i + nx] + rhs(i)) / diagonal;
                    t[i] = left;
                }
            }
        }
    }
    t
}
