//! The chunked container shared by `.cwscene` and `.cwnav` (docs/reference/file-formats.md, section 1).
//!
//! Layout: a 64-byte header, a chunk table of 32-byte entries, then the chunk payloads, each starting at a
//! 16-byte boundary and padded with zeros. Everything is little-endian. The layout is *canonical*: given the same
//! chunks in the same order, every writer produces the same bytes, and the reader refuses any other placement
//! (so a write -> read -> write round trip is byte-identical by construction).
//!
//! [`Container::parse`] validates everything once (magic, major version, header and table checksums, bounds,
//! alignment, order, chunk checksums, duplicate ids); after that, chunk payloads are plain `&[u8]` slices into the
//! caller's bytes (typically a memory-mapped file) and the typed views read records in place.

use crate::hash::crc32;
use crate::le::get_at;

/// Size of the file header in bytes.
pub const HEADER_SIZE: usize = 64;
/// Size of one chunk-table entry in bytes.
pub const ENTRY_SIZE: usize = 32;
/// Alignment of every chunk payload (and of the sections inside the tile records).
pub const ALIGN: usize = 16;
/// Axis tag: Z up, right-handed (the nemesis frame).
pub const AXIS_Z_UP: u8 = 1;
/// Unit tag: metres.
pub const UNIT_METRES: u8 = 1;

/// A four-character chunk id such as `CLAS`.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ChunkId(pub [u8; 4]);

impl ChunkId {
    /// The id as text (lossy).
    pub fn as_str(&self) -> String {
        self.0.iter().map(|&c| if c.is_ascii_graphic() { c as char } else { '?' }).collect()
    }
}

impl core::fmt::Debug for ChunkId {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "ChunkId({})", self.as_str())
    }
}

impl core::fmt::Display for ChunkId {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(&self.as_str())
    }
}

/// Everything that can be wrong with a container or a chunk inside it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FormatError {
    /// Fewer bytes than the header or the stated file size.
    Truncated {
        /// Bytes needed.
        need: u64,
        /// Bytes present.
        have: u64,
    },
    /// The file is longer than its header says.
    TrailingBytes {
        /// Size from the header.
        stated: u64,
        /// Bytes present.
        have: u64,
    },
    /// Not this kind of file.
    BadMagic {
        /// Magic expected.
        expected: [u8; 4],
        /// Magic found.
        found: [u8; 4],
    },
    /// A major format version this reader does not support (minor versions are compatible).
    MajorVersion {
        /// Major version in the file.
        found: u16,
        /// Major version this reader reads.
        supported: u16,
    },
    /// The header or chunk table checksum does not match.
    HeaderChecksum,
    /// The chunk table checksum does not match.
    TableChecksum,
    /// Header fields that are not valid for this version (sizes, axis, unit).
    BadHeader(&'static str),
    /// A chunk does not start at a 16-byte boundary.
    Misaligned {
        /// The chunk.
        id: ChunkId,
        /// Its offset.
        offset: u64,
    },
    /// A chunk lies (partly) outside the file.
    OutOfBounds {
        /// The chunk.
        id: ChunkId,
    },
    /// Chunks overlap, are out of order or leave non-canonical gaps.
    Layout {
        /// The chunk.
        id: ChunkId,
    },
    /// A padding byte is not zero.
    NonZeroPadding {
        /// Offset of the first bad byte.
        offset: u64,
    },
    /// A chunk payload checksum does not match.
    ChunkChecksum {
        /// The chunk.
        id: ChunkId,
    },
    /// The same chunk id appears twice.
    DuplicateChunk {
        /// The chunk.
        id: ChunkId,
    },
    /// A known chunk with a major version this reader does not support.
    ChunkVersion {
        /// The chunk.
        id: ChunkId,
        /// Major version in the file.
        found: u16,
        /// Major version this reader reads.
        supported: u16,
    },
    /// A chunk the file kind requires is missing.
    MissingChunk {
        /// The chunk.
        id: ChunkId,
    },
    /// A chunk's contents are malformed (counts, offsets, references).
    Malformed {
        /// The chunk.
        id: ChunkId,
        /// What is wrong.
        what: String,
    },
    /// A valid file from an older bake that this reader no longer runs on (round CONC-ALL: a `.cwnav` without the
    /// concealment layer); re-bake it.
    Stale {
        /// Why.
        what: String,
    },
    /// A compressed record does not decode.
    Codec {
        /// The chunk.
        id: ChunkId,
        /// The codec's error.
        err: crate::lz::CodecError,
    },
}

impl core::fmt::Display for FormatError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        use FormatError::*;
        match self {
            Truncated { need, have } => write!(f, "truncated: need {need} bytes, have {have}"),
            TrailingBytes { stated, have } => write!(f, "file is {have} bytes but its header says {stated}"),
            BadMagic { expected, found } => write!(
                f,
                "bad magic {:?}, expected {:?}",
                String::from_utf8_lossy(found),
                String::from_utf8_lossy(expected)
            ),
            MajorVersion { found, supported } => {
                write!(f, "format major version {found} is not supported (this reader reads {supported}.x)")
            }
            HeaderChecksum => f.write_str("header checksum mismatch"),
            TableChecksum => f.write_str("chunk table checksum mismatch"),
            BadHeader(w) => write!(f, "bad header: {w}"),
            Misaligned { id, offset } => write!(f, "chunk {id} at {offset} is not 16-byte aligned"),
            OutOfBounds { id } => write!(f, "chunk {id} lies outside the file"),
            Layout { id } => write!(f, "chunk {id} is not at its canonical place"),
            NonZeroPadding { offset } => write!(f, "padding byte at {offset} is not zero"),
            ChunkChecksum { id } => write!(f, "chunk {id} checksum mismatch"),
            DuplicateChunk { id } => write!(f, "chunk {id} appears twice"),
            ChunkVersion { id, found, supported } => {
                write!(f, "chunk {id} major version {found} is not supported (reads {supported}.x)")
            }
            MissingChunk { id } => write!(f, "required chunk {id} is missing"),
            Malformed { id, what } => write!(f, "chunk {id} is malformed: {what}"),
            Stale { what } => f.write_str(what),
            Codec { id, err } => write!(f, "chunk {id}: {err}"),
        }
    }
}

impl std::error::Error for FormatError {}

/// Build a [`FormatError::Malformed`].
pub(crate) fn malformed(id: ChunkId, what: impl Into<String>) -> FormatError {
    FormatError::Malformed { id, what: what.into() }
}

/// The header of a container, as read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// File kind (`CWSC` or `CWNV`).
    pub magic: [u8; 4],
    /// Format major version.
    pub major: u16,
    /// Format minor version.
    pub minor: u16,
    /// Axis tag ([`AXIS_Z_UP`]).
    pub axis: u8,
    /// Unit tag ([`UNIT_METRES`]).
    pub unit: u8,
    /// Number of chunks.
    pub chunk_count: u32,
    /// Total file size in bytes.
    pub file_size: u64,
    /// 128-bit hash of the inputs (for `.cwnav`: scene + settings + baker version; for `.cwscene`: producer-defined).
    pub source_hash: [u8; 16],
}

/// One chunk, its payload borrowed from the file bytes.
#[derive(Clone, Copy, Debug)]
pub struct Chunk<'a> {
    /// Chunk id.
    pub id: ChunkId,
    /// Chunk layout major version.
    pub major: u16,
    /// Chunk layout minor version.
    pub minor: u16,
    /// Byte offset of the payload in the file.
    pub offset: u64,
    /// CRC-32 of the payload.
    pub crc: u32,
    /// The payload.
    pub data: &'a [u8],
}

impl Chunk<'_> {
    /// Refuse a chunk whose major version differs from `supported`.
    pub fn require_major(&self, supported: u16) -> Result<(), FormatError> {
        if self.major != supported {
            return Err(FormatError::ChunkVersion { id: self.id, found: self.major, supported });
        }
        Ok(())
    }
}

/// A validated container over borrowed bytes.
#[derive(Clone, Debug)]
pub struct Container<'a> {
    /// The header.
    pub header: Header,
    /// The chunks in file order.
    pub chunks: Vec<Chunk<'a>>,
    bytes: &'a [u8],
}

/// Offset of the first chunk payload for `n` chunks.
pub fn first_payload_offset(n: usize) -> usize {
    (HEADER_SIZE + n * ENTRY_SIZE).next_multiple_of(ALIGN)
}

fn check_zero(bytes: &[u8], from: usize, to: usize) -> Result<(), FormatError> {
    if let Some(k) = bytes[from..to].iter().position(|&b| b != 0) {
        return Err(FormatError::NonZeroPadding { offset: (from + k) as u64 });
    }
    Ok(())
}

impl<'a> Container<'a> {
    /// Validate `bytes` as a container with the given magic and supported major version.
    pub fn parse(bytes: &'a [u8], magic: [u8; 4], major: u16) -> Result<Self, FormatError> {
        let have = bytes.len() as u64;
        if bytes.len() < HEADER_SIZE {
            // Still report a wrong kind or major version first when the bytes that say so are present.
            if bytes.len() >= 4 && bytes[..4] != magic {
                let found = [bytes[0], bytes[1], bytes[2], bytes[3]];
                return Err(FormatError::BadMagic { expected: magic, found });
            }
            return Err(FormatError::Truncated { need: HEADER_SIZE as u64, have });
        }
        let found = [bytes[0], bytes[1], bytes[2], bytes[3]];
        if found != magic {
            return Err(FormatError::BadMagic { expected: magic, found });
        }
        // The magic and the major version sit at fixed places in every version, so a newer major is reported
        // as such even if the rest of its header changed.
        let fmajor: u16 = get_at(bytes, 4).unwrap_or(0);
        if fmajor != major {
            return Err(FormatError::MajorVersion { found: fmajor, supported: major });
        }
        let hcrc: u32 = get_at(bytes, 60).unwrap_or(0);
        if crc32(&bytes[..60]) != hcrc {
            return Err(FormatError::HeaderChecksum);
        }
        let g16 = |o| get_at::<u16>(bytes, o).unwrap_or(0);
        let g32 = |o| get_at::<u32>(bytes, o).unwrap_or(0);
        if g16(8) as usize != HEADER_SIZE || g16(10) as usize != ENTRY_SIZE {
            return Err(FormatError::BadHeader("header or entry size"));
        }
        if bytes[12] != AXIS_Z_UP || bytes[13] != UNIT_METRES {
            return Err(FormatError::BadHeader("axis or unit tag"));
        }
        if g16(14) != 0 {
            return Err(FormatError::BadHeader("flags must be zero"));
        }
        check_zero(bytes, 52, 60)?;
        let header = Header {
            magic,
            major: fmajor,
            minor: g16(6),
            axis: bytes[12],
            unit: bytes[13],
            chunk_count: g32(16),
            file_size: get_at::<u64>(bytes, 24).unwrap_or(0),
            source_hash: get_at(bytes, 32).unwrap_or([0; 16]),
        };
        if header.file_size > have {
            return Err(FormatError::Truncated { need: header.file_size, have });
        }
        if header.file_size < have {
            return Err(FormatError::TrailingBytes { stated: header.file_size, have });
        }
        if g32(20) as usize != HEADER_SIZE {
            return Err(FormatError::BadHeader("chunk table offset"));
        }
        let n = header.chunk_count as usize;
        let table_end = n
            .checked_mul(ENTRY_SIZE)
            .and_then(|t| t.checked_add(HEADER_SIZE))
            .ok_or(FormatError::BadHeader("chunk count"))?;
        let first = first_payload_offset(n);
        if first > bytes.len() {
            return Err(FormatError::Truncated { need: first as u64, have });
        }
        if crc32(&bytes[HEADER_SIZE..table_end]) != g32(48) {
            return Err(FormatError::TableChecksum);
        }
        check_zero(bytes, table_end, first)?;
        let mut chunks: Vec<Chunk<'a>> = Vec::with_capacity(n);
        let mut cursor = first;
        for k in 0..n {
            let e = &bytes[HEADER_SIZE + k * ENTRY_SIZE..];
            let id = ChunkId([e[0], e[1], e[2], e[3]]);
            let offset: u64 = get_at(e, 8).unwrap_or(0);
            let size: u64 = get_at(e, 16).unwrap_or(0);
            let crc: u32 = get_at(e, 24).unwrap_or(0);
            if get_at::<u32>(e, 28) != Some(0) {
                return Err(malformed(id, "chunk entry reserved field is not zero"));
            }
            if !offset.is_multiple_of(ALIGN as u64) {
                return Err(FormatError::Misaligned { id, offset });
            }
            let end = offset.checked_add(size).ok_or(FormatError::OutOfBounds { id })?;
            if end > have {
                return Err(FormatError::OutOfBounds { id });
            }
            if offset != cursor as u64 {
                return Err(FormatError::Layout { id });
            }
            let (o, e_) = (offset as usize, end as usize);
            let next = e_.next_multiple_of(ALIGN);
            if next > bytes.len() {
                return Err(FormatError::Truncated { need: next as u64, have });
            }
            check_zero(bytes, e_, next)?;
            let data = &bytes[o..e_];
            if crc32(data) != crc {
                return Err(FormatError::ChunkChecksum { id });
            }
            if chunks.iter().any(|c| c.id == id) {
                return Err(FormatError::DuplicateChunk { id });
            }
            chunks.push(Chunk {
                id,
                major: get_at(e, 4).unwrap_or(0),
                minor: get_at(e, 6).unwrap_or(0),
                offset,
                crc,
                data,
            });
            cursor = next;
        }
        if cursor != bytes.len() {
            return Err(FormatError::TrailingBytes { stated: cursor as u64, have });
        }
        Ok(Self { header, chunks, bytes })
    }

    /// The chunk with this id, if present.
    pub fn chunk(&self, id: ChunkId) -> Option<&Chunk<'a>> {
        self.chunks.iter().find(|c| c.id == id)
    }

    /// The chunk with this id, or [`FormatError::MissingChunk`].
    pub fn require(&self, id: ChunkId) -> Result<&Chunk<'a>, FormatError> {
        self.chunk(id).ok_or(FormatError::MissingChunk { id })
    }

    /// The whole file.
    pub fn bytes(&self) -> &'a [u8] {
        self.bytes
    }
}

/// Writes a container in canonical layout.
#[derive(Clone, Debug)]
pub struct ContainerWriter {
    magic: [u8; 4],
    major: u16,
    minor: u16,
    source_hash: [u8; 16],
    chunks: Vec<(ChunkId, u16, u16, Vec<u8>)>,
}

impl ContainerWriter {
    /// A writer for a file kind and version.
    pub fn new(magic: [u8; 4], major: u16, minor: u16, source_hash: [u8; 16]) -> Self {
        Self { magic, major, minor, source_hash, chunks: Vec::new() }
    }

    /// A writer holding a copy of every chunk of `c`, in the same order (unknown chunks included).
    pub fn from_container(c: &Container<'_>) -> Self {
        let mut w = Self::new(c.header.magic, c.header.major, c.header.minor, c.header.source_hash);
        for ch in &c.chunks {
            w.chunks.push((ch.id, ch.major, ch.minor, ch.data.to_vec()));
        }
        w
    }

    /// Append a chunk (chunks are written in the order added; the typed writers use a fixed order).
    pub fn add(&mut self, id: ChunkId, major: u16, minor: u16, data: Vec<u8>) -> &mut Self {
        self.chunks.push((id, major, minor, data));
        self
    }

    /// Replace the payload of an existing chunk, or append it.
    pub fn set(&mut self, id: ChunkId, major: u16, minor: u16, data: Vec<u8>) -> &mut Self {
        if let Some(c) = self.chunks.iter_mut().find(|c| c.0 == id) {
            *c = (id, major, minor, data);
        } else {
            self.add(id, major, minor, data);
        }
        self
    }

    /// Remove a chunk.
    pub fn remove(&mut self, id: ChunkId) -> &mut Self {
        self.chunks.retain(|c| c.0 != id);
        self
    }

    /// The finished file bytes.
    pub fn finish(&self) -> Vec<u8> {
        let n = self.chunks.len();
        let mut out = vec![0u8; first_payload_offset(n)];
        let mut table = Vec::with_capacity(n * ENTRY_SIZE);
        for (id, maj, min, data) in &self.chunks {
            let off = out.len() as u64;
            out.extend_from_slice(data);
            crate::le::pad_to(&mut out, ALIGN);
            table.extend_from_slice(&id.0);
            table.extend_from_slice(&maj.to_le_bytes());
            table.extend_from_slice(&min.to_le_bytes());
            table.extend_from_slice(&off.to_le_bytes());
            table.extend_from_slice(&(data.len() as u64).to_le_bytes());
            table.extend_from_slice(&crc32(data).to_le_bytes());
            table.extend_from_slice(&0u32.to_le_bytes());
        }
        out[HEADER_SIZE..HEADER_SIZE + table.len()].copy_from_slice(&table);
        let size = out.len() as u64;
        let h = &mut out[..HEADER_SIZE];
        h[0..4].copy_from_slice(&self.magic);
        h[4..6].copy_from_slice(&self.major.to_le_bytes());
        h[6..8].copy_from_slice(&self.minor.to_le_bytes());
        h[8..10].copy_from_slice(&(HEADER_SIZE as u16).to_le_bytes());
        h[10..12].copy_from_slice(&(ENTRY_SIZE as u16).to_le_bytes());
        h[12] = AXIS_Z_UP;
        h[13] = UNIT_METRES;
        h[16..20].copy_from_slice(&(n as u32).to_le_bytes());
        h[20..24].copy_from_slice(&(HEADER_SIZE as u32).to_le_bytes());
        h[24..32].copy_from_slice(&size.to_le_bytes());
        h[32..48].copy_from_slice(&self.source_hash);
        h[48..52].copy_from_slice(&crc32(&table).to_le_bytes());
        let hc = crc32(&h[..60]);
        h[60..64].copy_from_slice(&hc.to_le_bytes());
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const M: [u8; 4] = *b"TEST";

    fn sample() -> Vec<u8> {
        let mut w = ContainerWriter::new(M, 1, 3, [7; 16]);
        w.add(ChunkId(*b"AAAA"), 1, 0, vec![1, 2, 3]);
        w.add(ChunkId(*b"BBBB"), 2, 1, (0..40).collect());
        w.add(ChunkId(*b"EMPT"), 1, 0, vec![]);
        w.finish()
    }

    #[test]
    fn round_trip_and_alignment() {
        let b = sample();
        let c = Container::parse(&b, M, 1).unwrap();
        assert_eq!(c.header.minor, 3);
        assert_eq!(c.chunks.len(), 3);
        for ch in &c.chunks {
            assert_eq!(ch.offset % 16, 0);
        }
        assert_eq!(c.chunk(ChunkId(*b"BBBB")).unwrap().data.len(), 40);
        assert_eq!(ContainerWriter::from_container(&c).finish(), b);
        assert_eq!(b.len() % 16, 0);
    }

    #[test]
    fn every_truncation_is_an_error() {
        let b = sample();
        for n in 0..b.len() {
            assert!(Container::parse(&b[..n], M, 1).is_err(), "len {n}");
        }
        let mut long = b.clone();
        long.push(0);
        assert!(matches!(Container::parse(&long, M, 1), Err(FormatError::TrailingBytes { .. })));
    }

    #[test]
    fn every_bit_flip_is_detected() {
        let b = sample();
        for k in 0..b.len() {
            for bit in [0, 3, 7] {
                let mut d = b.clone();
                d[k] ^= 1 << bit;
                assert!(Container::parse(&d, M, 1).is_err(), "byte {k} bit {bit}");
            }
        }
    }

    #[test]
    fn versions() {
        let b = ContainerWriter::new(M, 2, 0, [0; 16]).finish();
        assert_eq!(Container::parse(&b, M, 1).unwrap_err(), FormatError::MajorVersion { found: 2, supported: 1 });
        // A newer minor version is read.
        let b = ContainerWriter::new(M, 1, 9, [0; 16]).finish();
        assert_eq!(Container::parse(&b, M, 1).unwrap().header.minor, 9);
        assert!(matches!(Container::parse(&b, *b"NOPE", 1), Err(FormatError::BadMagic { .. })));
    }
}
