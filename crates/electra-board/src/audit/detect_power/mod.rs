//! Power-integrity, decoupling, and via-quality auditors.

mod decoupling;
mod plane;
mod via;

pub(crate) use decoupling::{
    detect_cap_dielectric_grade_violations, detect_decoupling_cap_distance_violations,
    detect_decoupling_power_layer_violations,
};

pub(crate) use plane::{
    detect_active_ic_power_plane_violations, detect_split_plane_crossings,
    point_projects_inside_segment,
};

pub(crate) use via::{
    detect_decoupling_ground_via_violations, detect_high_speed_via_stub_violations,
    detect_microvia_aspect_violations, detect_surge_suppressor_via_violations,
    detect_unfilled_via_in_pad_violations,
};
