//! `PTIL`: which tile-cache records hold each destructible part's spans (docs/reference/file-formats.md 6.3.5, round
//! CW5).
//!
//! The run time's dynamic layer looks a part up here when its state changes: every listed `TCAC` record's tile is
//! rebuilt (a wall's spans carry no polygons, so polygon tags alone miss tiles). Written by the baker with the
//! cache; a file without it (older bakes) has the index computed at load by decoding the cache.
//!
//! Payload: a 16-byte header (`part_count`, `entry_count`, `cache_count`, reserved, all u32), then two sections at
//! 16-byte boundaries: `part_count + 1` u32 prefix indices (the records of part `p` are
//! `entries[first[p]..first[p + 1]]`) and `entry_count` u32 entries, each an index into the `TCAC` directory,
//! strictly ascending within a part. `cache_count` is the `TCAC` record count the index was made for.

use crate::container::{Chunk, ChunkId, FormatError, malformed};
use crate::le::{Records, get_at, push_all};
use crate::sect;

/// `PTIL`: part -> tile-cache records.
pub const PTIL: ChunkId = ChunkId(*b"PTIL");

/// The part -> cache-record index (owned).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PartTiles {
    /// `parts + 1` prefix indices into `entries`.
    pub first: Vec<u32>,
    /// `TCAC` directory indices.
    pub entries: Vec<u32>,
    /// `TCAC` records the index refers to.
    pub cache_count: u32,
}

/// The index over borrowed bytes.
#[derive(Clone, Copy, Debug)]
pub struct PartTilesView<'a> {
    /// Prefix indices.
    pub first: Records<'a, u32>,
    /// `TCAC` directory indices.
    pub entries: Records<'a, u32>,
    /// `TCAC` records the index refers to.
    pub cache_count: u32,
}

impl PartTiles {
    /// Build from per-part lists (each sorted ascending, no duplicates).
    pub fn from_lists(lists: &[Vec<u32>], cache_count: u32) -> Self {
        let mut first = Vec::with_capacity(lists.len() + 1);
        let mut entries = Vec::new();
        first.push(0);
        for l in lists {
            entries.extend_from_slice(l);
            first.push(entries.len() as u32);
        }
        Self { first, entries, cache_count }
    }

    /// Whether the index lists nothing (not written then).
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// The chunk payload.
    pub fn encode(&self) -> Vec<u8> {
        let parts = self.first.len().saturating_sub(1) as u32;
        let mut h = Vec::new();
        for n in [parts, self.entries.len() as u32, self.cache_count, 0] {
            h.extend_from_slice(&n.to_le_bytes());
        }
        let (mut f, mut e) = (Vec::new(), Vec::new());
        push_all(&mut f, &self.first);
        push_all(&mut e, &self.entries);
        sect::write(&h, &[&f, &e])
    }
}

impl<'a> PartTilesView<'a> {
    /// Validate a `PTIL` chunk against the part and cache-record counts of its file.
    pub fn parse(c: &Chunk<'a>, parts: usize, cache_count: usize) -> Result<Self, FormatError> {
        let (id, d) = (c.id, c.data);
        let count = |o| get_at::<u32>(d, o).ok_or_else(|| malformed(id, "header truncated"));
        let (np, ne, nc) = (count(0)?, count(4)?, count(8)?);
        if count(12)? != 0 {
            return Err(malformed(id, "reserved header field"));
        }
        if np as usize != parts || nc as usize != cache_count {
            return Err(malformed(id, "part or cache-record count does not match the file"));
        }
        let sizes = [
            sect::bytes_of(np.checked_add(1).ok_or_else(|| malformed(id, "counts"))?, 4)
                .ok_or_else(|| malformed(id, "counts"))?,
            sect::bytes_of(ne, 4).ok_or_else(|| malformed(id, "counts"))?,
        ];
        let (o, total) = sect::layout(16, &sizes).ok_or_else(|| malformed(id, "counts"))?;
        if total != d.len() || !sect::padding_is_zero(d, 16, &o, &sizes) {
            return Err(malformed(id, "length or padding is not canonical"));
        }
        let v = Self {
            first: Records::new(&d[o[0]..], np as usize + 1).ok_or_else(|| malformed(id, "prefix"))?,
            entries: Records::new(&d[o[1]..], ne as usize).ok_or_else(|| malformed(id, "entries"))?,
            cache_count: nc,
        };
        let mut prev = 0u32;
        for (i, f) in v.first.iter().enumerate() {
            if (i == 0 && f != 0) || f < prev || f > ne {
                return Err(malformed(id, "prefix index"));
            }
            if i > 0 {
                let mut last: Option<u32> = None;
                for k in prev..f {
                    let e = v.entries.get(k as usize).unwrap_or(u32::MAX);
                    if e >= nc || last.is_some_and(|l| l >= e) {
                        return Err(malformed(id, "entry out of range or unsorted"));
                    }
                    last = Some(e);
                }
            }
            prev = f;
        }
        if prev != ne {
            return Err(malformed(id, "last prefix index"));
        }
        Ok(v)
    }

    /// The `TCAC` directory indices of a part's records.
    pub fn of(&self, part: u32) -> impl Iterator<Item = u32> + '_ {
        let a = self.first.get(part as usize).unwrap_or(0);
        let b = self.first.get(part as usize + 1).unwrap_or(a);
        (a..b).filter_map(move |k| self.entries.get(k as usize))
    }

    /// Copy out.
    pub fn to_owned_index(&self) -> PartTiles {
        PartTiles { first: self.first.to_vec(), entries: self.entries.to_vec(), cache_count: self.cache_count }
    }
}
