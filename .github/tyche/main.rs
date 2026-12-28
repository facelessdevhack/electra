use mnemosyne::counting::{CountingAllocator, measure};
use std::{alloc::System, hint::black_box, io::Write, time::Instant};

#[global_allocator]
static ALLOCATOR: CountingAllocator<System> = CountingAllocator::new(System);

use electra_circuit::{
    MonteCarloSpec,
    ParamDistribution::{Gaussian, Uniform},
    monte_carlo,
    nonlinear::NewtonOptions,
};

fn main() {
    let deck =
        "* divider\n.param vin=2 r1=1k r2=3k\nV1 in 0 {vin}\nR1 in out {r1}\nR2 out 0 {r2}\n.end\n";
    let run = |seed| {
        let spec = MonteCarloSpec {
            seed,
            trials: 257,
            distributions: vec![
                (
                    "vin".into(),
                    Gaussian {
                        nominal: 2.0,
                        sigma: 0.1,
                    },
                ),
                (
                    "r1".into(),
                    Uniform {
                        nominal: 1000.0,
                        half_width: 100.0,
                    },
                ),
                (
                    "r2".into(),
                    Gaussian {
                        nominal: 3000.0,
                        sigma: 100.0,
                    },
                ),
            ],
        };
        monte_carlo(deck, &spec, NewtonOptions::default()).unwrap()
    };
    if std::env::args().nth(1).is_some() {
        let mut out = std::io::stdout().lock();
        for seed in [0, 42, u64::MAX] {
            let result = run(seed);
            assert_eq!(result.trials, 257);
            for name in ["in", "out"] {
                let v = result.nodes[name];
                for value in [v.mean, v.std_dev, v.min, v.max] {
                    let x = value.into_base();
                    assert!(x.is_finite());
                    out.write_all(&x.to_le_bytes()).unwrap();
                }
            }
        }
        return;
    }

    black_box(run(1));
    let (elapsed, counts) = measure(|| {
        let start = Instant::now();
        for seed in 2..6 {
            black_box(run(black_box(seed)));
        }
        start.elapsed()
    });
    println!(
        "{} {} {} {}",
        elapsed.as_nanos(),
        counts.allocations,
        counts.reallocations,
        counts.bytes_allocated
    );
}
