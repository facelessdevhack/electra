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

/// Lexicographic Gauss–Seidel with a zero Dirichlet boundary and fixed RHS.
/// Interleave two rows at a time. The top update consumes the old bottom
/// value before it is overwritten. The bottom update reads the new top
/// value. Left is always new and right is always old in both rows.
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
            let mut iy = 1;
            while iy + 2 < ny {
                let mut upper = 0.;
                let mut lower = 0.;
                for ix in 1..nx - 1 {
                    let i = iy * nx + ix;
                    let j = i + nx;
                    upper = (upper + t[i + 1] + t[i - nx] + t[j] + rhs(i)) / diagonal;
                    lower = (lower + t[j + 1] + upper + t[j + nx] + rhs(j)) / diagonal;
                    t[i] = upper;
                    t[j] = lower;
                }
                iy += 2;
            }
            if iy + 1 < ny {
                let mut left = 0.;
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interleaving_matches_scalar_sweeps_bit_for_bit() {
        for nx in 1..=17 {
            for ny in 1..=18 {
                let spec =
                    GridSpec::cover(Nm((nx - 1) * 1000), Nm((ny - 1) * 1000), Nm(1000), 2).unwrap();
                let (width, height) = (spec.nx, spec.ny);
                let rhs = |i: usize| ((i * 73 + 19) % 101) as f64 / 13. - 4.;
                for count in [0, 1, 2, 7, 31] {
                    let mut expected = vec![0.0_f64; width * height];
                    for _ in 0..count {
                        for y in 1..height - 1 {
                            for x in 1..width - 1 {
                                let k = y * width + x;
                                expected[k] = (expected[k - 1]
                                    + expected[k + 1]
                                    + expected[k - width]
                                    + expected[k + width]
                                    + rhs(k))
                                    / 4.125;
                            }
                        }
                    }
                    let actual = relax(spec, 4.125, count, rhs);
                    assert!(
                        expected
                            .iter()
                            .zip(&actual)
                            .all(|(a, b)| a.to_bits() == b.to_bits()),
                        "{width} × {height}, {count} iterations"
                    );
                }
            }
        }
    }
}
