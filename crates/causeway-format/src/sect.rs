//! Sectioned payloads: a fixed header followed by record arrays, each starting at a 16-byte boundary.
//!
//! The section offsets are not stored: they follow from the header size and the counts (every section starts at
//! the next multiple of 16 after the previous one, and the payload ends padded to 16). A reader recomputes them
//! and refuses a payload whose length is not exactly the canonical one.

use crate::container::ALIGN;

/// Offsets of sections of `sizes` bytes following a header of `header` bytes, and the canonical total length.
/// `None` on arithmetic overflow.
pub fn layout(header: usize, sizes: &[usize]) -> Option<(Vec<usize>, usize)> {
    let mut at = header.checked_next_multiple_of(ALIGN)?;
    let mut offs = Vec::with_capacity(sizes.len());
    for &s in sizes {
        offs.push(at);
        at = at.checked_add(s)?.checked_next_multiple_of(ALIGN)?;
    }
    Some((offs, at))
}

/// Byte size of `count` records of `rec` bytes, `None` on overflow.
pub fn bytes_of(count: u32, rec: usize) -> Option<usize> {
    (count as usize).checked_mul(rec)
}

/// Write a header and sections in canonical layout.
pub fn write(header: &[u8], sections: &[&[u8]]) -> Vec<u8> {
    let sizes: Vec<usize> = sections.iter().map(|s| s.len()).collect();
    let (offs, total) = layout(header.len(), &sizes).expect("section layout overflow");
    let mut out = vec![0u8; total];
    out[..header.len()].copy_from_slice(header);
    for (o, s) in offs.iter().zip(sections) {
        out[*o..*o + s.len()].copy_from_slice(s);
    }
    out
}

/// Check that the gaps between sections are zero (canonical bytes).
pub fn padding_is_zero(data: &[u8], header: usize, offs: &[usize], sizes: &[usize]) -> bool {
    let mut from = header;
    for (o, s) in offs.iter().zip(sizes) {
        if data[from..*o].iter().any(|&b| b != 0) {
            return false;
        }
        from = o + s;
    }
    data[from..].iter().all(|&b| b == 0)
}
