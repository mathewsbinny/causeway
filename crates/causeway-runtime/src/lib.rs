//! causeway's run time: a navigation world loaded in place from `.cwnav` bytes.
//!
//! Round CW1 provides loading (validated once, then zero-copy), tile lookup, tile revisions and version stamps,
//! and hot-swapping of re-baked tiles. The queries (path, nearest, raycast) are round CW3, the event-driven
//! rebuilds CW5; their API is stubbed here with the shape of docs/02-integration.md 2.4 / 2.6 and returns
//! [`QueryError::NotYet`] or an empty result.
//!
//! The world borrows the file bytes (`World<'a>`): the host memory-maps the `.cwnav` (or reads it into a buffer)
//! and keeps it alive for as long as the world.

use std::collections::BTreeMap;

use causeway_format::common::AgentClass;
use causeway_format::le::Records;
use causeway_format::nav::{NavTileView, NavView, check_nav_record};
use causeway_format::{FormatError, OwnedTileRecord, TileKey};

/// A point in the world frame (Z up, metres).
pub type Vec3 = [f32; 3];

/// Agent class id (the `CLAS` id).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct AgentClassId(pub u16);

/// The tile revisions a plan was made against: a plan stays valid while none of its tiles changed.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct VersionStamp {
    /// (tile, revision) pairs, sorted by tile.
    pub tiles: Vec<(TileKey, u32)>,
}

/// Why a query gave no answer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QueryError {
    /// The query is not implemented yet (round CW3).
    NotYet,
    /// No class with that id.
    UnknownClass,
    /// No navmesh at the start or the goal.
    OffMesh,
}

/// A world change reported by the host (docs/02-integration.md 2.6). Handled from round CW5 on.
#[derive(Clone, Debug, PartialEq)]
pub enum NavEvent {
    /// A destructible part changed state.
    PartState {
        /// Engine object reference.
        object: u32,
        /// Part number inside the object.
        part: u16,
        /// New state.
        state: u8,
    },
    /// An object collapsed into its ruin.
    ObjectCollapsed {
        /// Engine object reference.
        object: u32,
    },
    /// A door, gate or lift opened or closed.
    LinkState {
        /// Link id.
        link: u32,
        /// Open.
        open: bool,
    },
}

/// Tiles marked for rebuild by an event.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Invalidation {
    /// The tiles, sorted.
    pub tiles: Vec<TileKey>,
}

/// A navigation world over borrowed `.cwnav` bytes.
#[derive(Clone, Debug)]
pub struct World<'a> {
    view: NavView<'a>,
    swapped: BTreeMap<TileKey, OwnedTileRecord>,
}

impl<'a> World<'a> {
    /// Validate the file once and build the world; no tile data is copied.
    pub fn load(bytes: &'a [u8]) -> Result<Self, FormatError> {
        Ok(Self { view: NavView::open(bytes)?, swapped: BTreeMap::new() })
    }

    /// The validated file.
    pub fn file(&self) -> &NavView<'a> {
        &self.view
    }

    /// Agent classes.
    pub fn classes(&self) -> Records<'a, AgentClass> {
        self.view.classes
    }

    /// The class with an id.
    pub fn class(&self, id: AgentClassId) -> Option<AgentClass> {
        self.view.classes.iter().find(|c| c.id == id.0)
    }

    /// The navmesh tile at a key: a swapped-in tile if there is one, else the file's, read in place.
    pub fn tile(&self, key: TileKey) -> Option<NavTileView<'_>> {
        if let Some(r) = self.swapped.get(&key) {
            return NavTileView::parse(&r.stored).ok();
        }
        self.view.tile(key)
    }

    /// The current revision of a tile (`None` if absent).
    pub fn tile_revision(&self, key: TileKey) -> Option<u32> {
        self.swapped.get(&key).map(|r| r.revision).or_else(|| self.view.tiles.get(key).map(|r| r.revision))
    }

    /// Replace (or add) one navmesh tile with a re-baked record. The record is checked (CRC, layout, key) and its
    /// revision must be newer than the tile's current one. Returns the new revision.
    pub fn swap_tile(&mut self, rec: OwnedTileRecord) -> Result<u32, FormatError> {
        check_nav_record(&rec)?;
        if let Some(cur) = self.tile_revision(rec.key)
            && rec.revision <= cur
        {
            return Err(FormatError::Malformed {
                id: causeway_format::nav::TILE,
                what: format!("swapped tile revision {} is not newer than {cur}", rec.revision),
            });
        }
        let r = rec.revision;
        self.swapped.insert(rec.key, rec);
        Ok(r)
    }

    /// Number of tiles swapped in since loading.
    pub fn swapped_count(&self) -> usize {
        self.swapped.len()
    }

    /// The stamp of a set of tiles (their current revisions).
    pub fn stamp(&self, keys: &[TileKey]) -> VersionStamp {
        let mut tiles: Vec<(TileKey, u32)> = keys.iter().map(|&k| (k, self.tile_revision(k).unwrap_or(0))).collect();
        tiles.sort();
        tiles.dedup();
        VersionStamp { tiles }
    }

    /// Whether none of a stamp's tiles changed since it was taken.
    pub fn still_valid(&self, s: &VersionStamp) -> bool {
        s.tiles.iter().all(|&(k, r)| self.tile_revision(k).unwrap_or(0) == r)
    }

    /// A path on one class's layer (round CW3).
    pub fn find_path(&self, class: AgentClassId, _from: Vec3, _to: Vec3) -> Result<Vec<Vec3>, QueryError> {
        self.class(class).ok_or(QueryError::UnknownClass)?;
        Err(QueryError::NotYet)
    }

    /// The nearest navmesh point within `max_dist` (round CW3).
    pub fn nearest(&self, class: AgentClassId, _p: Vec3, _max_dist: f32) -> Result<Vec3, QueryError> {
        self.class(class).ok_or(QueryError::UnknownClass)?;
        Err(QueryError::NotYet)
    }

    /// Report a world change; marks the tiles to rebuild (round CW5: today nothing is marked).
    pub fn apply(&mut self, _ev: &NavEvent) -> Invalidation {
        Invalidation::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use causeway_format::NavData;
    use causeway_format::common::Domain;
    use causeway_format::nav::{NavTile, NavTileHeader, Poly};

    fn tile(tx: i32, n: u16) -> NavTile {
        NavTile {
            header: NavTileHeader { layer: 0, class: 0, tx, ty: 0, ..NavTileHeader::default() },
            verts: vec![[0, 0, 0], [n, 0, 0], [n, n, 0]],
            polys: vec![Poly { verts: [0, 1, 2, 0, 0, 0], vert_count: 3, area: 1, part: 0xFFFF, ..Poly::default() }],
            ..NavTile::default()
        }
    }

    fn file() -> Vec<u8> {
        let class = AgentClass {
            id: 0,
            domain: Domain::Foot as u8,
            cell_mm: 200,
            cell_h_mm: 100,
            tile_cells: 128,
            ..AgentClass::default()
        }
        .with_name("infantry");
        NavData {
            classes: vec![class],
            tiles: vec![tile(0, 10).to_record(0), tile(1, 10).to_record(0)],
            ..NavData::default()
        }
        .to_bytes()
    }

    #[test]
    fn load_and_hot_swap() {
        let bytes = file();
        let mut w = World::load(&bytes).unwrap();
        let k = TileKey { layer: 0, tx: 1, ty: 0 };
        assert_eq!(w.tile(k).unwrap().verts.get(1), Some([10, 0, 0]));
        let stamp = w.stamp(&[k, TileKey { layer: 0, tx: 0, ty: 0 }]);
        assert!(w.still_valid(&stamp));
        // Same revision is refused; a newer one goes in and invalidates the stamp.
        assert!(w.swap_tile(tile(1, 20).to_record(0)).is_err());
        assert_eq!(w.swap_tile(tile(1, 20).to_record(1)), Ok(1));
        assert_eq!(w.tile(k).unwrap().verts.get(1), Some([20, 0, 0]));
        assert!(!w.still_valid(&stamp));
        // A corrupt record is refused.
        let mut bad = tile(1, 30).to_record(2);
        bad.stored[60] ^= 1;
        assert!(w.swap_tile(bad).is_err());
        assert_eq!(w.find_path(AgentClassId(0), [0.0; 3], [1.0; 3]), Err(QueryError::NotYet));
        assert_eq!(w.find_path(AgentClassId(9), [0.0; 3], [1.0; 3]), Err(QueryError::UnknownClass));
    }
}
