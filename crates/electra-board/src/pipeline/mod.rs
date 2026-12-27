//! Placement-to-routing bridge and board-level layout preparation helpers.

pub mod place_board;

pub use place_board::{
    RoutingInputs, apply_emi_pair_repulsion, block_component_bodies, block_mechanical,
    pad_entry_stubs_for_components, place_to_board, seed_symmetric_groups,
};
