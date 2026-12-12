//! Tile-cache payload version 2 (round CW5): the spans of a [`CacheTile`] as predicted, delta-coded byte streams,
//! so the record's `CWLZ1` compression finds long runs (version 1 stored the 8-byte span records as they are and
//! compressed about 3.5 : 1 on BFBC2 levels).
//!
//! Layout (docs/reference/file-formats.md 6.3.2): the 32-byte [`CacheTileHeader`] (counts filled in), five stream
//! lengths (`u32` each), the overflow tags ([`SpanPart`], 8 bytes each), then the streams back to back:
//!
//! 1. **counts**: spans per column minus the left column's (else the one above, else 0), zigzag LEB128,
//!    columns row-major (x fastest);
//! 2. **bottoms**: `smin` minus the prediction, zigzag LEB128;
//! 3. **heights**: `smax - smin` minus the prediction's, zigzag LEB128;
//! 4. **tags**: `2 * (part - predicted part) + flagged` (static part = -1), zigzag LEB128;
//! 5. **flags**: for flagged spans only, two bytes, state and area, each XOR the prediction's (not both 0).
//!
//! The prediction of span `j` of a column comes from span `j` of the columns to the left, above and above-left:
//! planar (left + above - above-left, for the bottom and the top) when all three have one, else the left or the
//! above span as it is; otherwise bottom = the previous span's top in the column (0 for the first), height 0,
//! part static, state 0, area 0. Part, state and area are predicted by the left (else above) span. Integer arithmetic only, so every platform writes
//! the same bytes; the decoder checks every stream is consumed exactly and every value fits.

use crate::container::{FormatError, malformed};
use crate::le::Record;
use crate::nav::{CacheSpan, CacheTile, CacheTileHeader, SpanPart, TCAC};

const STREAMS: usize = 5;

fn put_uv(out: &mut Vec<u8>, mut v: u64) {
    while v >= 0x80 {
        out.push((v as u8) | 0x80);
        v >>= 7;
    }
    out.push(v as u8);
}

fn put_sv(out: &mut Vec<u8>, v: i64) {
    put_uv(out, ((v << 1) ^ (v >> 63)) as u64);
}

struct Reader<'a> {
    d: &'a [u8],
    at: usize,
}

impl Reader<'_> {
    fn uv(&mut self) -> Option<u64> {
        let mut v = 0u64;
        for shift in (0..64).step_by(7) {
            let b = *self.d.get(self.at)?;
            self.at += 1;
            v |= ((b & 0x7F) as u64) << shift;
            if shift == 63 && b > 1 {
                return None;
            }
            if b & 0x80 == 0 {
                // Canonical: no trailing zero groups.
                return (shift == 0 || b != 0).then_some(v);
            }
        }
        None
    }
    fn sv(&mut self) -> Option<i64> {
        let u = self.uv()?;
        Some((u >> 1) as i64 ^ -((u & 1) as i64))
    }
    fn byte(&mut self) -> Option<u8> {
        let b = *self.d.get(self.at)?;
        self.at += 1;
        Some(b)
    }
    fn done(&self) -> bool {
        self.at == self.d.len()
    }
}

fn part_i(p: u16) -> i64 {
    if p == u16::MAX { -1 } else { p as i64 }
}

/// The predicted span count of column `c`: the left column's (else the one above, else 0).
fn count_pred(columns: &[u32], c: usize, w: usize) -> i64 {
    let r = if !c.is_multiple_of(w) {
        c - 1
    } else if c >= w {
        c - w
    } else {
        return 0;
    };
    columns[r + 1] as i64 - columns[r] as i64
}

/// Span `j` of column `c`, if the column is complete (`c + 1 < columns.len()`) and has one.
fn span_at(columns: &[u32], spans: &[CacheSpan], c: usize, j: usize) -> Option<CacheSpan> {
    let (a, b) = (*columns.get(c)? as usize, *columns.get(c + 1)? as usize);
    (a + j < b).then(|| spans[a + j])
}

/// The prediction of span `j` of column `c` (`w` columns per row) from the columns before it: (bottom, height,
/// part, state, area). Planar (left + above - above-left) when all three have a span `j`, else the left or the
/// above span, else stacked on the previous span of the column.
fn predict(
    columns: &[u32],
    spans: &[CacheSpan],
    c: usize,
    w: usize,
    j: usize,
    prev_top: i64,
) -> (i64, i64, i64, u8, u8) {
    let (x, y) = (c % w, c / w);
    let left = if x > 0 { span_at(columns, spans, c - 1, j) } else { None };
    let up = if y > 0 { span_at(columns, spans, c - w, j) } else { None };
    let diag = if x > 0 && y > 0 { span_at(columns, spans, c - w - 1, j) } else { None };
    match (left, up, diag) {
        (Some(l), Some(u), Some(d)) => {
            let b = l.smin as i64 + u.smin as i64 - d.smin as i64;
            let t = l.smax as i64 + u.smax as i64 - d.smax as i64;
            (b, t - b, part_i(l.part), l.state, l.area)
        }
        (Some(r), _, _) | (None, Some(r), _) => {
            (r.smin as i64, r.smax as i64 - r.smin as i64, part_i(r.part), r.state, r.area)
        }
        _ => (prev_top, 0, -1, 0, 0),
    }
}

/// Encode a cache tile as payload version 2.
pub fn encode(t: &CacheTile) -> Vec<u8> {
    let mut h = t.header;
    h.span_count = t.spans.len() as u32;
    h.overflow_count = t.overflow.len() as u32;
    let w = (h.width as usize).max(1);
    let ncol = t.columns.len().saturating_sub(1);
    let mut s: [Vec<u8>; STREAMS] = Default::default();
    for c in 0..ncol {
        let (a, b) = (t.columns[c] as usize, t.columns[c + 1] as usize);
        put_sv(&mut s[0], (b - a) as i64 - count_pred(&t.columns, c, w));
        let mut prev_top = 0i64;
        for (j, x) in t.spans[a..b].iter().enumerate() {
            let (pb, ph, pp, pst, par) = predict(&t.columns, &t.spans, c, w, j, prev_top);
            put_sv(&mut s[1], x.smin as i64 - pb);
            put_sv(&mut s[2], x.smax as i64 - x.smin as i64 - ph);
            let (ds, da) = (x.state ^ pst, x.area ^ par);
            let flagged = (ds | da) != 0;
            put_sv(&mut s[3], (part_i(x.part) - pp) * 2 + flagged as i64);
            if flagged {
                s[4].push(ds);
                s[4].push(da);
            }
            prev_top = x.smax as i64;
        }
    }
    let mut out = Vec::with_capacity(CacheTileHeader::SIZE + 20 + s.iter().map(Vec::len).sum::<usize>());
    h.push_to(&mut out);
    for st in &s {
        out.extend_from_slice(&(st.len() as u32).to_le_bytes());
    }
    for o in &t.overflow {
        o.push_to(&mut out);
    }
    for st in &s {
        out.extend_from_slice(st);
    }
    out
}

/// Decode and validate a version 2 payload.
pub fn decode(d: &[u8]) -> Result<CacheTile, FormatError> {
    let bad = |w: &str| malformed(TCAC, w.to_string());
    let hs = CacheTileHeader::SIZE;
    if d.len() < hs + 4 * STREAMS {
        return Err(bad("cache header truncated"));
    }
    let h = CacheTileHeader::read(d);
    if h.height_div == 1 || h.reserved1 != 0 {
        return Err(bad("cache header reserved field"));
    }
    let mut lens = [0usize; STREAMS];
    for (k, l) in lens.iter_mut().enumerate() {
        let o = hs + 4 * k;
        *l = u32::from_le_bytes([d[o], d[o + 1], d[o + 2], d[o + 3]]) as usize;
    }
    let ov_at = hs + 4 * STREAMS;
    let ov_len = (h.overflow_count as usize).checked_mul(SpanPart::SIZE).ok_or_else(|| bad("cache counts"))?;
    let mut at = ov_at.checked_add(ov_len).ok_or_else(|| bad("cache counts"))?;
    let mut st: Vec<Reader<'_>> = Vec::with_capacity(STREAMS);
    for &l in &lens {
        let end = at.checked_add(l).filter(|&e| e <= d.len()).ok_or_else(|| bad("cache stream length"))?;
        st.push(Reader { d: &d[at..end], at: 0 });
        at = end;
    }
    if at != d.len() {
        return Err(bad("cache length is not canonical"));
    }
    let ncol = h.width as usize * h.height as usize;
    // Every column takes at least one count byte, every span at least one bottom byte: bounds the sizes.
    if ncol > lens[0] || h.span_count as usize > lens[1] {
        return Err(bad("cache counts"));
    }
    let w = (h.width as usize).max(1);
    let mut columns: Vec<u32> = Vec::with_capacity(ncol + 1);
    let mut spans: Vec<CacheSpan> = Vec::with_capacity(h.span_count as usize);
    columns.push(0);
    let fits = |v: i64| (0..=u16::MAX as i64).contains(&v);
    for c in 0..ncol {
        let n = st[0]
            .sv()
            .and_then(|d| d.checked_add(count_pred(&columns, c, w)))
            .filter(|&n| (0..=(h.span_count as usize - spans.len()) as i64).contains(&n))
            .ok_or_else(|| bad("cache span count"))?;
        let mut prev_top = 0i64;
        for j in 0..n as usize {
            let (pb, ph, pp, pst, par) = predict(&columns, &spans, c, w, j, prev_top);
            let e = || bad("cache span stream");
            let smin = pb.checked_add(st[1].sv().ok_or_else(e)?).ok_or_else(e)?;
            let smax = smin.checked_add(ph.checked_add(st[2].sv().ok_or_else(e)?).ok_or_else(e)?).ok_or_else(e)?;
            let tag = st[3].sv().ok_or_else(e)?;
            let part = pp.checked_add(tag.div_euclid(2)).ok_or_else(e)?;
            let (state, area) = if tag.rem_euclid(2) == 1 {
                let (ds, da) = (st[4].byte().ok_or_else(e)?, st[4].byte().ok_or_else(e)?);
                if ds | da == 0 {
                    return Err(e());
                }
                (ds ^ pst, da ^ par)
            } else {
                (pst, par)
            };
            if !fits(smin) || !fits(smax) || !(-1..u16::MAX as i64).contains(&part) {
                return Err(e());
            }
            let part = if part < 0 { u16::MAX } else { part as u16 };
            spans.push(CacheSpan { smin: smin as u16, smax: smax as u16, part, state, area });
            prev_top = smax;
        }
        columns.push(spans.len() as u32);
    }
    if spans.len() != h.span_count as usize || !st.iter().all(Reader::done) {
        return Err(bad("cache streams not consumed exactly"));
    }
    let mut overflow = Vec::with_capacity(h.overflow_count as usize);
    let mut prev_span = 0u32;
    for k in 0..h.overflow_count as usize {
        let o = SpanPart::read(&d[ov_at + k * SpanPart::SIZE..]);
        if o.span >= h.span_count || o.span < prev_span {
            return Err(bad("overflow span index"));
        }
        prev_span = o.span;
        overflow.push(o);
    }
    Ok(CacheTile { header: h, columns, spans, overflow })
}
