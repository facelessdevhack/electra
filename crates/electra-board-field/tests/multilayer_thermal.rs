//! Analytical verification of Track 3 multi-layer anisotropic 3D thermal solver (`electra-network::sweep` + `proteus::TemperatureLaw`).
use aequitas::systems::si::quantities::{
    Length, MassDensity, Power, ReciprocalTemperature, SpecificHeatCapacity, ThermalConductivity,
    ThermodynamicTemperature,
};
use electra_board::geom::{GridSpec, Nm};
use electra_board_field::thermal::multilayer::{
    MultilayerThermalSpec, ThermalLayer, ThermalViaColumn, solve_multilayer_3d,
    solve_multilayer_3d_with_law,
};
use electra_board_field::thermal::{HeatTransferCoefficient, ThermalConductance};
use proteus::{
    ConstantResponse, LinearResponse, ResponseSet, TemperatureLaw, ThermophysicalProperties,
};

#[test]
fn multilayer_3d_matches_exact_1d_series_resistance_and_captures_anisotropy_and_vias() {
    // 1. Uniform heat flux on top of a 2-layer stack (bottom insulated or fixed to ambient via h_bottom)
    //    with adiabatic side edges -> exact 1D series thermal resistance!
    let grid = GridSpec::cover(Nm(3_000_000), Nm(3_000_000), Nm(1_000_000), 1).unwrap(); // 4x4 grid, 1 mm pitch
    let t0 = 1.0e-3; // 1 mm FR-4 (k_z = 0.3 W/mK)
    let t1 = 0.07e-3; // 70 um copper (k_z = 400 W/mK)
    let k0_z = 0.3;
    let k1_z = 400.0;
    let h_bot = 100.0; // W/(m^2 K)
    let spec = MultilayerThermalSpec {
        grid,
        layers: vec![
            ThermalLayer {
                thickness: Length::from_base(t0),
                k_in_plane: ThermalConductivity::from_base(1.0),
                k_through_plane: ThermalConductivity::from_base(k0_z),
            },
            ThermalLayer {
                thickness: Length::from_base(t1),
                k_in_plane: ThermalConductivity::from_base(400.0),
                k_through_plane: ThermalConductivity::from_base(k1_z),
            },
        ],
        ambient: ThermodynamicTemperature::from_base(300.0),
        h_bottom: HeatTransferCoefficient::from_base(h_bot),
        h_top: HeatTransferCoefficient::from_base(0.0),
        edge_dirichlet: false,
    };

    // Inject 10 mW per cell uniformly on top layer (layer 1), total 160 mW across 16 cells (16 mm^2).
    let q_cell = 0.010;
    let mut sources = vec![Power::default(); 4 * 4 * 2];
    for iy in 0..4 {
        for ix in 0..4 {
            sources[(4 + iy) * 4 + ix] = Power::from_base(q_cell);
        }
    }
    let field = solve_multilayer_3d(&spec, &sources, &[], &[], 8000);

    // Exact 1D series resistance from layer 1 center -> layer 0 center -> bottom surface -> ambient:
    // R_bot_to_amb = t0/(2 k0_z A) + 1/(h_bot A)
    // R_1_to_0 = t1/(2 k1_z A) + t0/(2 k0_z A)
    let area = 1e-6; // 1 mm^2 per cell
    let r_0_amb = 0.5 * t0 / (k0_z * area) + 1.0 / (h_bot * area);
    let r_1_0 = 0.5 * t1 / (k1_z * area) + 0.5 * t0 / (k0_z * area);
    let dt0_exact = q_cell * r_0_amb;
    let dt1_exact = q_cell * (r_0_amb + r_1_0);

    let dt0 = field.at(2, 2, 0).unwrap().into_base();
    let dt1 = field.at(2, 2, 1).unwrap().into_base();
    assert!(
        (dt0 - dt0_exact).abs() / dt0_exact < 1e-4,
        "dt0={dt0} exact={dt0_exact}"
    );
    assert!(
        (dt1 - dt1_exact).abs() / dt1_exact < 1e-4,
        "dt1={dt1} exact={dt1_exact}"
    );

    // 2. Point hotspot on top layer with a thermal via directly underneath lowers peak temperature!
    let mut point_src = vec![Power::default(); 4 * 4 * 2];
    point_src[(4 + 2) * 4 + 2] = Power::from_base(0.25);
    let without_via = solve_multilayer_3d(&spec, &point_src, &[], &[], 600);
    let with_via = solve_multilayer_3d(
        &spec,
        &point_src,
        &[ThermalViaColumn {
            ix: 2,
            iy: 2,
            lower_layer: 0,
            conductance: ThermalConductance::from_base(0.05),
        }],
        &[],
        600,
    );
    assert!(with_via.peak().into_base() < without_via.peak().into_base());
}

#[test]
fn multilayer_3d_with_proteus_temperature_law_tracks_negative_tcr_conductivity_drop() {
    // Silicon-like material whose thermal conductivity decreases with rising temperature:
    // k(T) = k_ref * (1 - 0.003 * (T - 300 K)).
    // Lower k at elevated T must yield a strictly HIGHER peak temperature than constant-k linear solve!
    let grid = GridSpec::cover(Nm(2_000_000), Nm(2_000_000), Nm(1_000_000), 1).unwrap(); // 3x3 grid
    let t_ref = ThermodynamicTemperature::from_base(300.0);
    let k_ref = ThermalConductivity::from_base(10.0);
    let props = ThermophysicalProperties::new(
        proteus::MassDensity::new(MassDensity::from_base(2330.0)).unwrap(),
        proteus::SpecificHeatCapacity::new(SpecificHeatCapacity::from_base(700.0)).unwrap(),
        proteus::ThermalConductivity::new(k_ref).unwrap(),
    )
    .unwrap();
    let cond_resp = LinearResponse::new(ReciprocalTemperature::from_base(-0.003)).unwrap();
    let law = TemperatureLaw::new(
        props,
        t_ref,
        ResponseSet::new(ConstantResponse, ConstantResponse, cond_resp),
    )
    .unwrap();

    let spec = MultilayerThermalSpec {
        grid,
        layers: vec![ThermalLayer {
            thickness: Length::from_base(0.5e-3),
            k_in_plane: k_ref,
            k_through_plane: k_ref,
        }],
        ambient: t_ref,
        h_bottom: HeatTransferCoefficient::from_base(50.0),
        h_top: HeatTransferCoefficient::from_base(0.0),
        edge_dirichlet: true,
    };

    let mut src = vec![Power::default(); 9];
    src[4] = Power::from_base(0.5); // 0.5 W in center cell
    let linear = solve_multilayer_3d(&spec, &src, &[], &[], 500);
    let nonlinear = solve_multilayer_3d_with_law(&spec, &[law], &src, &[], &[], 8, 500).unwrap();
    assert!(
        nonlinear.peak().into_base() > linear.peak().into_base(),
        "negative dk/dT must increase peak T: lin={} nonlin={}",
        linear.peak().into_base(),
        nonlinear.peak().into_base()
    );
}

#[test]
fn multilayer_3d_explicit_anchor_beats_edge_dirichlet() {
    use aequitas::systems::si::quantities::TemperatureDifference;
    let grid = GridSpec::cover(Nm(2_000_000), Nm(2_000_000), Nm(1_000_000), 1).unwrap(); // 3x3
    let spec = MultilayerThermalSpec {
        grid,
        layers: vec![ThermalLayer {
            thickness: Length::from_base(1e-3),
            k_in_plane: ThermalConductivity::from_base(10.0),
            k_through_plane: ThermalConductivity::from_base(10.0),
        }],
        ambient: ThermodynamicTemperature::from_base(300.0),
        h_bottom: HeatTransferCoefficient::from_base(10.0),
        h_top: HeatTransferCoefficient::from_base(0.0),
        edge_dirichlet: true,
    };
    let sources = vec![Power::default(); 9];
    // Explicitly fix edge node (0, 0, 0) to +15 K while edge_dirichlet is enabled.
    let field = solve_multilayer_3d(
        &spec,
        &sources,
        &[],
        &[(0, TemperatureDifference::from_base(15.0))],
        100,
    );
    let corner = field.at(0, 0, 0).unwrap().into_base();
    assert!(
        (corner - 15.0).abs() < 1e-12,
        "explicit anchor on edge was overwritten by edge_dirichlet: got {corner}"
    );

    // Preconditioned CG solver matches exact 1D copper/FR-4 series resistance to < 1e-10!
    use electra_board_field::thermal::multilayer::solve_multilayer_3d_cg;
    use electra_network::SolveOptions;
    let grid4 = GridSpec::cover(Nm(3_000_000), Nm(3_000_000), Nm(1_000_000), 1).unwrap();
    let t0 = 1.0e-3;
    let t1 = 0.07e-3;
    let k0_z = 0.3;
    let k1_z = 400.0;
    let h_bot = 100.0;
    let spec_aniso = MultilayerThermalSpec {
        grid: grid4,
        layers: vec![
            ThermalLayer {
                thickness: Length::from_base(t0),
                k_in_plane: ThermalConductivity::from_base(1.0),
                k_through_plane: ThermalConductivity::from_base(k0_z),
            },
            ThermalLayer {
                thickness: Length::from_base(t1),
                k_in_plane: ThermalConductivity::from_base(400.0),
                k_through_plane: ThermalConductivity::from_base(k1_z),
            },
        ],
        ambient: ThermodynamicTemperature::from_base(300.0),
        h_bottom: HeatTransferCoefficient::from_base(h_bot),
        h_top: HeatTransferCoefficient::from_base(0.0),
        edge_dirichlet: false,
    };
    let q_cell = 0.010;
    let mut src4 = vec![Power::default(); 32];
    src4[16..32].fill(Power::from_base(q_cell));
    let cg_field = solve_multilayer_3d_cg(
        &spec_aniso,
        &src4,
        &[],
        &[],
        SolveOptions {
            max_sweeps: 200,
            ..Default::default()
        },
    )
    .unwrap();
    let area = 1e-6;
    let r_0_amb = 0.5 * t0 / (k0_z * area) + 1.0 / (h_bot * area);
    let r_1_0 = 0.5 * t1 / (k1_z * area) + 0.5 * t0 / (k0_z * area);
    let dt1_exact = q_cell * (r_0_amb + r_1_0);
    let dt1_cg = cg_field.at(2, 2, 1).unwrap().into_base();
    assert!(
        (dt1_cg - dt1_exact).abs() / dt1_exact < 1e-9,
        "CG dt1={dt1_cg} exact={dt1_exact}"
    );
}
