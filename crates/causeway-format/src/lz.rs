//! `CWLZ1`: causeway's own small LZ77-style block codec for the tile cache (no dependencies).
//!
//! A block is a series of *sequences*. Each sequence is:
//!
//! 1. a token byte: high nibble = literal count (15 means "more follows"), low nibble = match length - 4
//!    (15 means "more follows");
//! 2. if the literal nibble was 15, extension bytes: each adds its value, a byte below 255 ends the run;
//! 3. the literal bytes;
//! 4. unless the block ends here: a match offset, `u16` little-endian, 1..=65535 bytes back into the output;
//! 5. if the match nibble was 15, extension bytes as in 2.
//!
//! The last sequence carries literals only and ends exactly at the end of the block. Matches may overlap their
//! own output (offset < length: run-length repeats). The raw length is stored outside the block (the tile record);
//! the decoder refuses any block that would write more or fewer bytes, read past its input, or point before the
//! start of the output. Compression is greedy with a fixed-size hash table: deterministic, so the same input
//! always gives the same bytes on every platform.

/// Codec errors (a corrupt or truncated block).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodecError {
    /// The block ended in the middle of a sequence.
    Truncated,
    /// A match offset of 0 or before the start of the output.
    BadOffset,
    /// The block decodes to more bytes than the stated raw length.
    Overrun,
    /// The block decodes to fewer bytes than the stated raw length.
    Underrun,
}

impl core::fmt::Display for CodecError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let s = match self {
            CodecError::Truncated => "compressed block truncated",
            CodecError::BadOffset => "compressed block has a bad match offset",
            CodecError::Overrun => "compressed block decodes past its raw length",
            CodecError::Underrun => "compressed block decodes short of its raw length",
        };
        f.write_str(s)
    }
}

impl std::error::Error for CodecError {}

const MIN_MATCH: usize = 4;
const HASH_BITS: u32 = 13;
const MAX_OFFSET: usize = 65535;

#[inline]
fn hash4(b: &[u8]) -> usize {
    let v = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
    (v.wrapping_mul(2_654_435_761) >> (32 - HASH_BITS)) as usize
}

fn put_len(out: &mut Vec<u8>, mut n: usize) {
    while n >= 255 {
        out.push(255);
        n -= 255;
    }
    out.push(n as u8);
}

fn emit(out: &mut Vec<u8>, lits: &[u8], m: Option<(usize, usize)>) {
    let ll = lits.len();
    let ml = m.map_or(0, |(_, len)| len - MIN_MATCH);
    let tok = ((ll.min(15) as u8) << 4) | (ml.min(15) as u8);
    out.push(tok);
    if ll >= 15 {
        put_len(out, ll - 15);
    }
    out.extend_from_slice(lits);
    if let Some((off, _)) = m {
        out.extend_from_slice(&(off as u16).to_le_bytes());
        if ml >= 15 {
            put_len(out, ml - 15);
        }
    }
}

/// Compress `src` into a new block.
pub fn compress(src: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(src.len() / 2 + 16);
    let mut table = vec![0u32; 1 << HASH_BITS]; // position + 1; 0 = empty
    let mut anchor = 0usize;
    let mut i = 0usize;
    while i + MIN_MATCH <= src.len() {
        let h = hash4(&src[i..]);
        let cand = table[h] as usize;
        table[h] = (i + 1) as u32;
        if cand != 0 {
            let c = cand - 1;
            let off = i - c;
            if off <= MAX_OFFSET && src[c..c + MIN_MATCH] == src[i..i + MIN_MATCH] {
                let mut len = MIN_MATCH;
                while i + len < src.len() && src[c + len] == src[i + len] {
                    len += 1;
                }
                emit(&mut out, &src[anchor..i], Some((off, len)));
                // Index a few positions inside the match so following data can refer to it.
                let end = i + len;
                let mut j = i + 1;
                while j + MIN_MATCH <= src.len() && j < end {
                    table[hash4(&src[j..])] = (j + 1) as u32;
                    j += if len > 64 { 4 } else { 1 };
                }
                i = end;
                anchor = end;
                continue;
            }
        }
        i += 1;
    }
    emit(&mut out, &src[anchor..], None);
    out
}

fn get_len(src: &[u8], p: &mut usize, base: usize) -> Result<usize, CodecError> {
    let mut n = base;
    loop {
        let b = *src.get(*p).ok_or(CodecError::Truncated)?;
        *p += 1;
        n = n.checked_add(b as usize).ok_or(CodecError::Overrun)?;
        if b != 255 {
            return Ok(n);
        }
    }
}

/// Decompress a block that must decode to exactly `raw_len` bytes.
pub fn decompress(src: &[u8], raw_len: usize) -> Result<Vec<u8>, CodecError> {
    // Capacity is capped: a corrupt raw length must not reserve gigabytes before the block is checked.
    let mut out = Vec::with_capacity(raw_len.min(1 << 20));
    decompress_into(src, raw_len, &mut out)?;
    Ok(out)
}

/// Decompress into `out` (cleared first), reusing its allocation.
pub fn decompress_into(src: &[u8], raw_len: usize, out: &mut Vec<u8>) -> Result<(), CodecError> {
    out.clear();
    let mut p = 0usize;
    loop {
        let tok = *src.get(p).ok_or(CodecError::Truncated)?;
        p += 1;
        let mut ll = (tok >> 4) as usize;
        if ll == 15 {
            ll = get_len(src, &mut p, 15)?;
        }
        let lits = src.get(p..p.checked_add(ll).ok_or(CodecError::Truncated)?).ok_or(CodecError::Truncated)?;
        if out.len() + ll > raw_len {
            return Err(CodecError::Overrun);
        }
        out.extend_from_slice(lits);
        p += ll;
        if p == src.len() {
            break;
        }
        let ob = src.get(p..p + 2).ok_or(CodecError::Truncated)?;
        let off = u16::from_le_bytes([ob[0], ob[1]]) as usize;
        p += 2;
        let mut ml = (tok & 15) as usize;
        if ml == 15 {
            ml = get_len(src, &mut p, 15)?;
        }
        let ml = ml + MIN_MATCH;
        if off == 0 || off > out.len() {
            return Err(CodecError::BadOffset);
        }
        if out.len() + ml > raw_len {
            return Err(CodecError::Overrun);
        }
        let start = out.len() - off;
        if off >= ml {
            out.extend_from_within(start..start + ml);
        } else {
            for k in 0..ml {
                let b = out[start + k];
                out.push(b);
            }
        }
    }
    if out.len() != raw_len {
        return Err(CodecError::Underrun);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// splitmix64: a fixed-seed generator for property-style tests (no dependency).
    struct Rng(u64);
    impl Rng {
        fn next(&mut self) -> u64 {
            self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
            let mut z = self.0;
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^ (z >> 31)
        }
        fn below(&mut self, n: u64) -> u64 {
            self.next() % n
        }
    }

    fn sample(r: &mut Rng) -> Vec<u8> {
        let len = match r.below(4) {
            0 => r.below(16) as usize,
            1 => r.below(300) as usize,
            2 => r.below(5000) as usize,
            _ => r.below(140_000) as usize,
        };
        let style = r.below(5);
        let mut v = Vec::with_capacity(len);
        while v.len() < len {
            match style {
                0 => v.push(r.next() as u8),
                1 => v.push((r.below(4)) as u8),
                2 => {
                    // runs
                    let b = r.next() as u8;
                    for _ in 0..r.below(600) {
                        v.push(b);
                    }
                }
                3 if v.len() > 8 => {
                    // copy from far back (exercises offsets near the 64 KiB window)
                    let back = 1 + r.below(v.len().min(70_000) as u64) as usize;
                    let n = r.below(300) as usize;
                    let s = v.len() - back;
                    for k in 0..n {
                        let b = v[s + k % back];
                        v.push(b);
                    }
                }
                _ => {
                    // span-like records: small integers with structure
                    let base = r.below(64) as u16;
                    v.extend_from_slice(&base.to_le_bytes());
                    v.extend_from_slice(&(base + 18).to_le_bytes());
                    v.extend_from_slice(&[0, 1, 0, 0]);
                }
            }
        }
        v.truncate(len);
        v
    }

    #[test]
    fn round_trip_property() {
        let mut r = Rng(0xC0FFEE_u64);
        for _ in 0..400 {
            let v = sample(&mut r);
            let c = compress(&v);
            assert_eq!(decompress(&c, v.len()).unwrap(), v);
            assert_eq!(compress(&v), c, "deterministic");
        }
    }

    #[test]
    fn edge_cases() {
        for v in [vec![], vec![1u8], vec![7u8; 4], vec![7u8; 5], vec![0u8; 100_000], (0..=255u8).collect()] {
            let c = compress(&v);
            assert_eq!(decompress(&c, v.len()).unwrap(), v);
        }
        assert!(compress(&[0u8; 100_000]).len() < 500);
    }

    #[test]
    fn wrong_length_and_garbage_never_panic() {
        let mut r = Rng(42);
        let v = sample(&mut r);
        let c = compress(&v);
        assert!(decompress(&c, v.len() + 1).is_err());
        if !v.is_empty() {
            assert!(decompress(&c, v.len() - 1).is_err());
        }
        for cut in 0..c.len().min(200) {
            let _ = decompress(&c[..cut], v.len());
        }
        for _ in 0..2000 {
            let n = r.below(64) as usize;
            let g: Vec<u8> = (0..n).map(|_| r.next() as u8).collect();
            let _ = decompress(&g, r.below(4096) as usize);
        }
        // Bit flips in a real block: never a panic.
        for k in 0..c.len().min(500) {
            let mut d = c.clone();
            d[k] ^= 1 << (k % 8);
            let _ = decompress(&d, v.len());
        }
        assert_eq!(decompress(&[0x00, 0x00, 0x00], 10), Err(CodecError::BadOffset));
    }
}
