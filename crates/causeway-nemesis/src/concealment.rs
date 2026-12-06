//! The concealment layer for nemesis (round BOT-17): a `.cwnav`'s `CONC` grid and foliage volumes as a nemesis
//! `ConcealmentGrid`, so bots cannot see through grass and foliage the human cannot see through.

use causeway_format::conc::{CELL_PRESENT, CONC_TILE_CELLS, FOLIAGE_OPAQUE};
use causeway_format::{FormatError, NavView};
use nemesis_ai::{ConcealmentGrid, FoliageVolume, GroundCover};
use nemesis_proto::Vec3;

/// The frame of the grid handed to nemesis.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ConcFrame {
    /// causeway's own (the bake's) frame.
    #[default]
    Causeway,
    /// causeway's frame mirrored in y (`(x, -y, z)`): a host whose nemesis frame is the bake's mirror (the BFBC2
    /// host: Frostbite `(x, y, z)` is causeway `(x, z, y)` and nemesis `(x, -z, y)`).
    MirrorY,
}

/// The `.cwnav`'s concealment layer as a nemesis grid; `None` when the file has no `CONC` chunk.
pub fn concealment_grid(nav: &[u8], frame: ConcFrame) -> Result<Option<ConcealmentGrid>, FormatError> {
    let v = NavView::open(nav)?;
    let Some(c) = v.conc else {
        return Ok(None);
    };
    let g = c.grid;
    let tc = CONC_TILE_CELLS as i32;
    let mirror = frame == ConcFrame::MirrorY;
    let origin = if mirror { [g.origin[0], -g.origin[1]] } else { g.origin };
    let mut out = ConcealmentGrid::new(origin, g.cell);
    for k in 0..c.tiles.len() {
        let ((ty, tx), cells) = c.tile(k)?;
        for (n, cell) in cells.iter().enumerate() {
            if cell.flags & CELL_PRESENT == 0 {
                continue;
            }
            let i = tx * tc + n as i32 % tc;
            let j = ty * tc + n as i32 / tc;
            // Cell j covers [oy + j, oy + j + 1); mirrored it covers (-(oy + j + 1), -(oy + j)], cell -j - 1 from -oy.
            let j = if mirror { -j - 1 } else { j };
            out.set(
                i,
                j,
                GroundCover {
                    ground_z: cell.ground_z,
                    height: f32::from(cell.height_cm) / 100.0,
                    density: f32::from(cell.density) / 255.0,
                    view_distance: f32::from(cell.view_distance_m),
                },
            );
        }
    }
    for f in c.volumes.iter() {
        let y = if mirror { -f.base[1] } else { f.base[1] };
        out.add_volume(FoliageVolume {
            base: Vec3::new(f.base[0], y, f.base[2]),
            radius: f.radius,
            height: f.height,
            density: f.density,
            opaque: f.flags & FOLIAGE_OPAQUE != 0,
        });
    }
    Ok(Some(out))
}
