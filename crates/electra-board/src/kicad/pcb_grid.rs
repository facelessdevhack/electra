//! Conversion of KiCad `.kicad_pcb` boards into [`Board<GridSpec>`] using `Edge.Cuts` bounds.

use std::fmt;

use super::pcb::KicadPcb;
use crate::board::Board;
use crate::geom::{GridError, GridSpec, Nm, Point};

/// Error returned when converting or parsing a `.kicad_pcb` onto a discrete [`GridSpec`].
#[derive(Debug)]
pub enum PcbGridError {
    /// Underlying `.kicad_pcb` parse or board-conversion error.
    Parse(std::io::Error),
    /// Grid specification could not be constructed from the outline and pitch.
    Grid(GridError),
}

impl From<std::io::Error> for PcbGridError {
    fn from(err: std::io::Error) -> Self {
        Self::Parse(err)
    }
}

impl From<GridError> for PcbGridError {
    fn from(err: GridError) -> Self {
        Self::Grid(err)
    }
}

impl fmt::Display for PcbGridError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Parse(err) => err.fmt(f),
            Self::Grid(err) => err.fmt(f),
        }
    }
}

impl std::error::Error for PcbGridError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Parse(err) => Some(err),
            Self::Grid(err) => Some(err),
        }
    }
}

impl KicadPcb {
    /// Bounding box `(min, max)` of the `Edge.Cuts` outline in exact board coordinates, or `None`
    /// if no `Edge.Cuts` geometry is present.
    #[must_use]
    pub fn outline_bbox(&self) -> Option<(Point, Point)> {
        let mut points = self.outline.iter().flat_map(|&(a, b)| [a, b]);
        let first = points.next()?;
        let (mut min_x, mut min_y) = (first.x, first.y);
        let (mut max_x, mut max_y) = (first.x, first.y);
        for p in points {
            min_x = Nm(min_x.0.min(p.x.0));
            min_y = Nm(min_y.0.min(p.y.0));
            max_x = Nm(max_x.0.max(p.x.0));
            max_y = Nm(max_y.0.max(p.y.0));
        }
        Some((Point::new(min_x, min_y), Point::new(max_x, max_y)))
    }

    /// Convert this parsed [`KicadPcb`] into a [`Board<GridSpec>`] at grid `pitch`.
    ///
    /// Derives the [`GridSpec`] extent and origin from the `Edge.Cuts` bounding box (falling back
    /// to a 100 mm × 100 mm board at the origin when no `Edge.Cuts` outline is present) and
    /// delegates copper/net/pad/via/zone extraction to [`KicadPcb::to_board`].
    ///
    /// # Errors
    ///
    /// Returns [`PcbGridError::Grid`] if `pitch <= 0`, or [`PcbGridError::Parse`] if board
    /// conversion rejects undeclared layers/nets or unsupported zone cutouts.
    pub fn to_board_grid(&self, pitch: Nm) -> Result<Board<GridSpec>, PcbGridError> {
        let (min, max) = self.outline_bbox().unwrap_or_else(|| {
            (
                Point::default(),
                Point::new(Nm::from_mm(100.0), Nm::from_mm(100.0)),
            )
        });
        let width = max.x - min.x;
        let height = max.y - min.y;
        let nlayers = self.copper_layer_count().max(2);
        let mut spec = GridSpec::cover(width, height, pitch, nlayers)?;
        spec.origin = min;
        Ok(self.to_board(spec)?)
    }
}

/// Parse KiCad `.kicad_pcb` text (v6–v10) directly onto a [`Board<GridSpec>`] at `pitch`.
///
/// # Errors
///
/// Returns [`PcbGridError`] when parsing fails, the grid pitch is non-positive, or board
/// conversion encounters undeclared references.
pub fn parse_kicad_pcb_on_grid(text: &str, pitch: Nm) -> Result<Board<GridSpec>, PcbGridError> {
    let pcb = KicadPcb::parse(text)?;
    pcb.to_board_grid(pitch)
}
