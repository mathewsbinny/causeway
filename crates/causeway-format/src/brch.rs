//! `BRCH`: the breach candidates of a bake (docs/reference/file-formats.md 6.3.6, round CW5).
//!
//! Each destructible part that is not a ruin, with the footprint of its intact pieces: where a breach link would
//! cross it (docs/explanation/techniques.md 3.4). The baker places a tile's breach links from these and the tile's
//! compact heightfields; the run time's rebuilds place them the same way for the current part states, so a rebuilt
//! tile's breach links equal a fresh bake's. Written by the baker when there are any.
//!
//! Payload: a 16-byte header (`count`, three reserved u32), then `count` [`BreachRecord`]s (32 bytes) at a 16-byte
//! boundary, strictly ascending by part.

use crate::container::{Chunk, ChunkId, FormatError, malformed};
use crate::le::{Record, Records, get_at};
use crate::sect;

/// `BRCH`: breach candidates.
pub const BRCH: ChunkId = ChunkId(*b"BRCH");

crate::record! {
    /// A breach candidate (32 bytes).
    pub struct BreachRecord(32) {
        /// Part index.
        part: u32,
        /// Thin axis: 0 = x, 1 = y (the link crosses along it).
        axis: u8,
        /// Reserved, zero.
        reserved0: [u8; 3],
        /// Centre of the intact pieces' footprint, metres.
        center: [f32; 2],
        /// Half the thickness along the thin axis, metres.
        half_thick: f32,
        /// Extent along the long axis, metres.
        long: f32,
        /// Bottom of the intact pieces, metres.
        zmin: f32,
        /// Reserved, zero.
        reserved1: u32,
    }
}

/// Encode a candidate list (sorted by part).
pub fn encode(recs: &[BreachRecord]) -> Vec<u8> {
    let mut h = Vec::new();
    for n in [recs.len() as u32, 0, 0, 0] {
        h.extend_from_slice(&n.to_le_bytes());
    }
    let mut b = Vec::new();
    for r in recs {
        r.push_to(&mut b);
    }
    sect::write(&h, &[&b])
}

/// Validate a `BRCH` chunk (parts below `parts`, ascending; axes 0 / 1; reserved fields zero).
pub fn parse<'a>(c: &Chunk<'a>, parts: usize) -> Result<Records<'a, BreachRecord>, FormatError> {
    let (id, d) = (c.id, c.data);
    let count = |o| get_at::<u32>(d, o).ok_or_else(|| malformed(id, "header truncated"));
    let n = count(0)?;
    if count(4)? != 0 || count(8)? != 0 || count(12)? != 0 {
        return Err(malformed(id, "reserved header field"));
    }
    let sizes = [sect::bytes_of(n, BreachRecord::SIZE).ok_or_else(|| malformed(id, "counts"))?];
    let (o, total) = sect::layout(16, &sizes).ok_or_else(|| malformed(id, "counts"))?;
    if total != d.len() || !sect::padding_is_zero(d, 16, &o, &sizes) {
        return Err(malformed(id, "length or padding is not canonical"));
    }
    let recs: Records<'a, BreachRecord> =
        Records::new(&d[o[0]..], n as usize).ok_or_else(|| malformed(id, "records"))?;
    let mut prev: Option<u32> = None;
    for r in recs.iter() {
        if r.part as usize >= parts || prev.is_some_and(|p| p >= r.part) {
            return Err(malformed(id, "part out of range or unsorted"));
        }
        if r.axis > 1 || r.reserved0 != [0; 3] || r.reserved1 != 0 {
            return Err(malformed(id, "axis or reserved field"));
        }
        prev = Some(r.part);
    }
    Ok(recs)
}
