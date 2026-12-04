//! Checksums and content hashes, written here so the format crate has no dependencies.

/// CRC-32 (IEEE 802.3, reflected polynomial 0xEDB88320), the chunk and tile-record checksum.
pub fn crc32(data: &[u8]) -> u32 {
    crc32_update(0, data)
}

/// Continue a CRC-32 over more bytes (`crc32_update(crc32(a), b) == crc32(a ++ b)`).
pub fn crc32_update(crc: u32, data: &[u8]) -> u32 {
    let mut c = !crc;
    for &b in data {
        c = CRC_TABLE[((c ^ b as u32) & 0xFF) as usize] ^ (c >> 8);
    }
    !c
}

const CRC_TABLE: [u32; 256] = {
    let mut t = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 { 0xEDB8_8320 ^ (c >> 1) } else { c >> 1 };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
};

/// A 128-bit content hash (FNV-1a, 128-bit): the `.cwnav` source hash of scene + settings + baker version.
///
/// Not cryptographic: it identifies inputs for the golden ratchet and for "is this bake stale?" checks.
#[derive(Clone, Copy, Debug)]
pub struct Hash128 {
    state: u128,
}

const FNV128_OFFSET: u128 = 0x6c62272e07bb014262b821756295c58d;
const FNV128_PRIME: u128 = 0x0000000001000000000000000000013B;

impl Default for Hash128 {
    fn default() -> Self {
        Self::new()
    }
}

impl Hash128 {
    /// A new hasher.
    pub fn new() -> Self {
        Self { state: FNV128_OFFSET }
    }
    /// Feed bytes.
    pub fn update(&mut self, data: &[u8]) -> &mut Self {
        let mut h = self.state;
        for &b in data {
            h ^= b as u128;
            h = h.wrapping_mul(FNV128_PRIME);
        }
        self.state = h;
        self
    }
    /// Feed a length-prefixed byte string (so `("ab","c")` and `("a","bc")` differ).
    pub fn update_framed(&mut self, data: &[u8]) -> &mut Self {
        self.update(&(data.len() as u64).to_le_bytes());
        self.update(data)
    }
    /// The digest, little-endian bytes.
    pub fn finish(&self) -> [u8; 16] {
        self.state.to_le_bytes()
    }
}

/// Hash bytes in one call.
pub fn hash128(data: &[u8]) -> [u8; 16] {
    Hash128::new().update(data).finish()
}

/// Lower-case hex of bytes.
pub fn hex(b: &[u8]) -> String {
    const D: &[u8; 16] = b"0123456789abcdef";
    let mut s = String::with_capacity(b.len() * 2);
    for &x in b {
        s.push(D[(x >> 4) as usize] as char);
        s.push(D[(x & 15) as usize] as char);
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_check_value() {
        assert_eq!(crc32(b"123456789"), 0xCBF4_3926);
        assert_eq!(crc32_update(crc32(b"1234"), b"56789"), 0xCBF4_3926);
        assert_eq!(crc32(b""), 0);
    }

    #[test]
    fn fnv128_known() {
        // FNV-1a 128 of the empty string is the offset basis; of "a" a published test vector.
        assert_eq!(u128::from_le_bytes(hash128(b"")), FNV128_OFFSET);
        assert_eq!(u128::from_le_bytes(hash128(b"a")), 0xd228cb696f1a8caf78912b704e4a8964);
    }
}
