//! Lumped thermal time constant, exponential rise, junction temperature, and copper resistance
//! temperature derating.

use aequitas::systems::si::quantities::{
    ElectricalImpedance, HeatCapacity, Power, ReciprocalTemperature, TemperatureDifference,
    ThermodynamicTemperature, Time,
};

use crate::rail::ThermalResistance;

/// Lumped first-order thermal time constant `τ = R_th · C_th`.
#[must_use]
pub fn thermal_time_constant(r_th: ThermalResistance, heat_capacity: HeatCapacity) -> Time {
    Time::from_base(r_th.into_base() * heat_capacity.into_base())
}

/// Transient temperature rise `ΔT(t) = ΔT_∞ · (1 − exp(−t / τ))` at `time` toward `steady`
/// with time constant `tau`.
///
/// Non-positive `tau` returns `steady` instantaneously.
#[must_use]
pub fn transient_rise(
    steady: TemperatureDifference,
    tau: Time,
    time: Time,
) -> TemperatureDifference {
    let tau_s = tau.into_base();
    if !(tau_s.is_finite() && tau_s > 0.0) {
        return steady;
    }
    TemperatureDifference::from_base(steady.into_base() * (1.0 - (-time.into_base() / tau_s).exp()))
}

/// Total junction temperature `T_j = T_ambient + ΔT_board + θ_jc · P_device`.
#[must_use]
pub fn junction_temperature(
    t_ambient: ThermodynamicTemperature,
    board_rise: TemperatureDifference,
    theta_jc: ThermalResistance,
    p_device: Power,
) -> ThermodynamicTemperature {
    ThermodynamicTemperature::from_base(
        t_ambient.into_base()
            + board_rise.into_base()
            + theta_jc.into_base() * p_device.into_base(),
    )
}

/// Copper conductor resistance `R(T_op) = R_dc · (1 + α · (T_op − T_ref))`.
#[must_use]
pub fn temperature_derated_resistance(
    r_dc: ElectricalImpedance,
    t_ref: ThermodynamicTemperature,
    t_op: ThermodynamicTemperature,
    alpha: ReciprocalTemperature,
) -> ElectricalImpedance {
    ElectricalImpedance::from_base(
        r_dc.into_base() * (1.0 + alpha.into_base() * (t_op.into_base() - t_ref.into_base())),
    )
}
