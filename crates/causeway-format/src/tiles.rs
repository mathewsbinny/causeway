//! Tile sets: a chunk of independently compressed, independently versioned per-tile records.
//!
//! Payload: a 16-byte header (`record_count u32`, `entry_size u16` = 32, reserved), a directory of
//! [`TileEntry`] records sorted strictly by (layer, ty, tx), then each record's stored bytes at a 16-byte boundary
//! in directory order, zero-padded. A record with codec [`CODEC_NONE`] is read in place; a [`CODEC_LZ`] record is
//! decompressed on demand (the tile cache). Each record carries its own payload-layout version, a revision
//! counter (bumped by every rebuild) and a CRC-32 of its stored bytes, so one tile can be streamed, rebuilt or
//! hot-swapped without touching the others.

use std::borrow::Cow;

use crate::container::{ALIGN, Chunk, ChunkId, FormatError, malformed};
use crate::hash::crc32;
use crate::le::{Record, Records, get_at};
use crate::lz;

/// Stored as-is.
pub const CODEC_NONE: u8 = 0;
/// Compressed with [`crate::lz`] (`CWLZ1`).
pub const CODEC_LZ: u8 = 1;

/// Largest raw size a tile record may claim (64 MiB): a guard against corrupt sizes.
pub const MAX_RAW_LEN: u32 = 64 << 20;

crate::record! {
    /// One directory entry of a tile set (32 bytes).
    pub struct TileEntry(32) {
        /// Layer (agent class layer for `TILE`, rasterisation group for `TCAC`).
        layer: u16,
        /// [`CODEC_NONE`] or [`CODEC_LZ`].
        codec: u8,
        /// Layout version of the decoded payload.
        payload_version: u8,
        /// Tile column.
        tx: i32,
        /// Tile row.
        ty: i32,
        /// Revision: 0 for a bake, bumped by every run-time or single-tile rebuild.
        revision: u32,
        /// Offset of the stored bytes from the start of the chunk payload.
        offset: u32,
        /// Stored (possibly compressed) length.
        stored_len: u32,
        /// Decoded length.
        raw_len: u32,
        /// CRC-32 of the stored bytes.
        crc: u32,
    }
}

/// Where a tile is: (layer, column, row). Ordered by layer, then row, then column (the file order).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct TileKey {
    /// Layer.
    pub layer: u16,
    /// Column.
    pub tx: i32,
    /// Row.
    pub ty: i32,
}

impl TileKey {
    fn sort_key(&self) -> (u16, i32, i32) {
        (self.layer, self.ty, self.tx)
    }
}

impl PartialOrd for TileKey {
    fn partial_cmp(&self, o: &Self) -> Option<core::cmp::Ordering> {
        Some(self.cmp(o))
    }
}

impl Ord for TileKey {
    fn cmp(&self, o: &Self) -> core::cmp::Ordering {
        self.sort_key().cmp(&o.sort_key())
    }
}

/// A tile record borrowed from a file (or from an [`OwnedTileRecord`]).
#[derive(Clone, Copy, Debug)]
pub struct TileRecord<'a> {
    /// Position.
    pub key: TileKey,
    /// Codec.
    pub codec: u8,
    /// Payload layout version.
    pub payload_version: u8,
    /// Revision.
    pub revision: u32,
    /// Decoded length.
    pub raw_len: u32,
    /// CRC-32 of `stored`.
    pub crc: u32,
    /// The stored bytes.
    pub stored: &'a [u8],
}

impl<'a> TileRecord<'a> {
    /// Check the record's own CRC (the chunk checksum already covers records read from a validated file).
    pub fn verify(&self) -> bool {
        crc32(self.stored) == self.crc
    }

    /// The decoded payload: borrowed in place when stored raw, decompressed otherwise.
    pub fn raw(&self, chunk: ChunkId) -> Result<Cow<'a, [u8]>, FormatError> {
        match self.codec {
            CODEC_NONE => Ok(Cow::Borrowed(self.stored)),
            CODEC_LZ => lz::decompress(self.stored, self.raw_len as usize)
                .map(Cow::Owned)
                .map_err(|err| FormatError::Codec { id: chunk, err }),
            c => Err(malformed(chunk, format!("unknown codec {c}"))),
        }
    }

    /// A copy that owns its bytes.
    pub fn to_owned_record(&self) -> OwnedTileRecord {
        OwnedTileRecord {
            key: self.key,
            codec: self.codec,
            payload_version: self.payload_version,
            revision: self.revision,
            raw_len: self.raw_len,
            crc: self.crc,
            stored: self.stored.to_vec(),
        }
    }
}

/// A tile record that owns its stored bytes (built by a bake or a rebuild, or swapped in at run time).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct OwnedTileRecord {
    /// Position.
    pub key: TileKey,
    /// Codec.
    pub codec: u8,
    /// Payload layout version.
    pub payload_version: u8,
    /// Revision.
    pub revision: u32,
    /// Decoded length.
    pub raw_len: u32,
    /// CRC-32 of `stored`.
    pub crc: u32,
    /// The stored bytes.
    pub stored: Vec<u8>,
}

impl OwnedTileRecord {
    /// Encode a decoded payload with a codec.
    pub fn encode(key: TileKey, payload_version: u8, revision: u32, raw: &[u8], codec: u8) -> Self {
        let stored = match codec {
            CODEC_LZ => lz::compress(raw),
            _ => raw.to_vec(),
        };
        Self {
            key,
            codec: if codec == CODEC_LZ { CODEC_LZ } else { CODEC_NONE },
            payload_version,
            revision,
            raw_len: raw.len() as u32,
            crc: crc32(&stored),
            stored,
        }
    }

    /// Borrow as a [`TileRecord`].
    pub fn as_record(&self) -> TileRecord<'_> {
        TileRecord {
            key: self.key,
            codec: self.codec,
            payload_version: self.payload_version,
            revision: self.revision,
            raw_len: self.raw_len,
            crc: self.crc,
            stored: &self.stored,
        }
    }
}

/// A validated tile set over borrowed chunk bytes.
#[derive(Clone, Copy, Debug)]
pub struct TileSet<'a> {
    id: ChunkId,
    data: &'a [u8],
    dir: Records<'a, TileEntry>,
}

const SET_HEADER: usize = 16;

impl<'a> TileSet<'a> {
    /// An empty set.
    pub fn empty(id: ChunkId) -> Self {
        Self { id, data: &[], dir: Records::empty() }
    }

    /// Validate a chunk as a tile set: directory bounds and order, canonical record placement, codecs, sizes.
    pub fn parse(chunk: &Chunk<'a>) -> Result<Self, FormatError> {
        let id = chunk.id;
        let data = chunk.data;
        if data.len() < SET_HEADER {
            return Err(malformed(id, "tile set header truncated"));
        }
        let n: u32 = get_at(data, 0).unwrap_or(0);
        if get_at::<u16>(data, 4) != Some(TileEntry::SIZE as u16) {
            return Err(malformed(id, "tile entry size"));
        }
        if data[6..SET_HEADER].iter().any(|&b| b != 0) {
            return Err(malformed(id, "tile set reserved bytes"));
        }
        let dir = Records::<TileEntry>::new(&data[SET_HEADER..], n as usize)
            .ok_or_else(|| malformed(id, "tile directory truncated"))?;
        let mut cursor = (SET_HEADER + dir.bytes().len()).next_multiple_of(ALIGN);
        if cursor > data.len() || data[SET_HEADER + dir.bytes().len()..cursor].iter().any(|&b| b != 0) {
            return Err(malformed(id, "tile directory padding"));
        }
        let mut prev: Option<TileKey> = None;
        for e in dir.iter() {
            let key = TileKey { layer: e.layer, tx: e.tx, ty: e.ty };
            if prev.is_some_and(|p| p >= key) {
                return Err(malformed(id, "tile directory not strictly sorted by (layer, ty, tx)"));
            }
            prev = Some(key);
            if e.offset as usize != cursor {
                return Err(malformed(id, "tile record not at its canonical offset"));
            }
            let end = cursor
                .checked_add(e.stored_len as usize)
                .filter(|&x| x <= data.len())
                .ok_or_else(|| malformed(id, "tile record out of bounds"))?;
            match e.codec {
                CODEC_NONE if e.raw_len != e.stored_len => return Err(malformed(id, "raw record length mismatch")),
                CODEC_NONE | CODEC_LZ => {}
                c => return Err(malformed(id, format!("unknown codec {c}"))),
            }
            if e.raw_len > MAX_RAW_LEN {
                return Err(malformed(id, "tile record raw length too large"));
            }
            let next = end.next_multiple_of(ALIGN);
            if next > data.len() || data[end..next].iter().any(|&b| b != 0) {
                return Err(malformed(id, "tile record padding"));
            }
            cursor = next;
        }
        if cursor != data.len() {
            return Err(malformed(id, "bytes after the last tile record"));
        }
        Ok(Self { id, data, dir })
    }

    /// The chunk id this set came from.
    pub fn chunk_id(&self) -> ChunkId {
        self.id
    }

    /// Number of records.
    pub fn len(&self) -> usize {
        self.dir.len()
    }

    /// Whether the set is empty.
    pub fn is_empty(&self) -> bool {
        self.dir.is_empty()
    }

    fn record(&self, e: TileEntry) -> TileRecord<'a> {
        let o = e.offset as usize;
        TileRecord {
            key: TileKey { layer: e.layer, tx: e.tx, ty: e.ty },
            codec: e.codec,
            payload_version: e.payload_version,
            revision: e.revision,
            raw_len: e.raw_len,
            crc: e.crc,
            stored: &self.data[o..o + e.stored_len as usize],
        }
    }

    /// Record `i` in file order.
    pub fn at(&self, i: usize) -> Option<TileRecord<'a>> {
        self.dir.get(i).map(|e| self.record(e))
    }

    /// The record at a key (binary search over the sorted directory).
    pub fn get(&self, key: TileKey) -> Option<TileRecord<'a>> {
        let (mut lo, mut hi) = (0usize, self.dir.len());
        while lo < hi {
            let mid = (lo + hi) / 2;
            let e = self.dir.get(mid)?;
            let k = TileKey { layer: e.layer, tx: e.tx, ty: e.ty };
            match k.cmp(&key) {
                core::cmp::Ordering::Less => lo = mid + 1,
                core::cmp::Ordering::Greater => hi = mid,
                core::cmp::Ordering::Equal => return Some(self.record(e)),
            }
        }
        None
    }

    /// Iterate the records in file order.
    pub fn iter(&self) -> impl Iterator<Item = TileRecord<'a>> + '_ {
        self.dir.iter().map(|e| self.record(e))
    }
}

/// Write a tile set payload. Records are sorted by key; a duplicate key is a caller bug and panics.
pub fn write_tile_set(records: &[OwnedTileRecord]) -> Vec<u8> {
    let mut order: Vec<&OwnedTileRecord> = records.iter().collect();
    order.sort_by_key(|r| r.key);
    for w in order.windows(2) {
        assert!(w[0].key != w[1].key, "duplicate tile key {:?}", w[0].key);
    }
    let mut out = Vec::new();
    out.extend_from_slice(&(order.len() as u32).to_le_bytes());
    out.extend_from_slice(&(TileEntry::SIZE as u16).to_le_bytes());
    out.resize(SET_HEADER, 0);
    let dir_at = out.len();
    out.resize(dir_at + order.len() * TileEntry::SIZE, 0);
    crate::le::pad_to(&mut out, ALIGN);
    for (i, r) in order.iter().enumerate() {
        let e = TileEntry {
            layer: r.key.layer,
            codec: r.codec,
            payload_version: r.payload_version,
            tx: r.key.tx,
            ty: r.key.ty,
            revision: r.revision,
            offset: out.len() as u32,
            stored_len: r.stored.len() as u32,
            raw_len: r.raw_len,
            crc: r.crc,
        };
        e.write(&mut out[dir_at + i * TileEntry::SIZE..]);
        out.extend_from_slice(&r.stored);
        crate::le::pad_to(&mut out, ALIGN);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rec(layer: u16, tx: i32, ty: i32, codec: u8) -> OwnedTileRecord {
        let raw: Vec<u8> = (0..300u32).map(|i| ((i * 7).wrapping_add(tx as u32) % 13) as u8).collect();
        OwnedTileRecord::encode(TileKey { layer, tx, ty }, 1, 0, &raw, codec)
    }

    #[test]
    fn set_round_trip_and_lookup() {
        let recs = vec![rec(1, 0, 0, CODEC_LZ), rec(0, 5, -2, CODEC_NONE), rec(0, -1, 3, CODEC_LZ), rec(0, 2, 3, 0)];
        let bytes = write_tile_set(&recs);
        let ch = Chunk { id: ChunkId(*b"TILE"), major: 1, minor: 0, offset: 0, crc: 0, data: &bytes };
        let set = TileSet::parse(&ch).unwrap();
        assert_eq!(set.len(), 4);
        let keys: Vec<TileKey> = set.iter().map(|r| r.key).collect();
        let mut sorted = keys.clone();
        sorted.sort();
        assert_eq!(keys, sorted);
        for r in &recs {
            let got = set.get(r.key).unwrap();
            assert!(got.verify());
            assert_eq!(got.to_owned_record(), *r);
            assert_eq!(got.raw(ch.id).unwrap().len(), 300);
            assert_eq!(got.stored.as_ptr() as usize % 16, bytes.as_ptr() as usize % 16);
        }
        assert!(set.get(TileKey { layer: 9, tx: 0, ty: 0 }).is_none());
        let back: Vec<OwnedTileRecord> = set.iter().map(|r| r.to_owned_record()).collect();
        assert_eq!(write_tile_set(&back), bytes);
    }
}
