//! Regions: watershed partitioning on the distance field (docs/explanation/techniques.md 3.2 step 4), Recast's
//! algorithm in our own code, with the layer rule built into the merge: two regions that hold spans of one column
//! (stacked floors: a house's storeys, a deck over a channel) never merge, so no region overlaps itself in plan view.
//!
//! The tile border is painted first as four border regions ([`BORDER_REG`]), so only the tile's interior gets
//! regions and the contours along the tile edge become portals. Regions never cross a change of key (area,
//! posture, part), so every polygon has one area, one posture flag and one part tag.

use std::collections::BTreeSet;

use super::compact::{Compact, chamfer};
use super::params::ClassParams;

/// Region-id flag of the four border regions.
pub const BORDER_REG: u16 = 0x8000;

/// Distance field (Recast's: chamfer distance to the nearest edge of a key change or wall, then a 3 x 3 box blur).
fn distance_field(ch: &Compact, keys: &[u32]) -> (Vec<u16>, u16) {
    let src = chamfer(ch, |i| keys[i] == 0 || (0..4).any(|d| ch.nei(i, d).is_none_or(|k| keys[k] != keys[i])));
    // Box blur, threshold 2 (Recast's boxBlur(thr = 1)).
    let mut dst = src.clone();
    for i in 0..ch.spans.len() {
        let cd = src[i] as u32;
        if cd <= 2 {
            continue;
        }
        let mut d = cd;
        for dir in 0..4 {
            if let Some(a) = ch.nei(i, dir) {
                d += src[a] as u32;
                d += ch.nei(a, (dir + 1) & 3).map_or(cd, |b| src[b] as u32);
            } else {
                d += cd * 2;
            }
        }
        dst[i] = ((d + 5) / 9).min(u16::MAX as u32) as u16;
    }
    let max = dst.iter().copied().zip(keys).filter(|(_, k)| **k != 0).map(|(d, _)| d).max().unwrap_or(0);
    (dst, max)
}

struct Watershed<'a> {
    ch: &'a Compact,
    keys: &'a [u32],
    dist: &'a [u16],
    reg: Vec<u16>,
    rdist: Vec<u16>,
}

impl Watershed<'_> {
    fn expand(&mut self, max_iter: usize, level: u16) {
        let mut pending: Vec<usize> = (0..self.ch.spans.len())
            .filter(|&i| self.keys[i] != 0 && self.reg[i] == 0 && self.dist[i] >= level)
            .collect();
        let mut iter = 0;
        let mut dirty: Vec<(usize, u16, u16)> = Vec::new();
        while !pending.is_empty() {
            dirty.clear();
            for &i in &pending {
                let mut r = 0u16;
                let mut d2 = u16::MAX;
                for d in 0..4 {
                    let Some(a) = self.ch.nei(i, d) else { continue };
                    if self.keys[a] != self.keys[i] {
                        continue;
                    }
                    let ra = self.reg[a];
                    if ra > 0 && ra & BORDER_REG == 0 && self.rdist[a].saturating_add(2) < d2 {
                        r = ra;
                        d2 = self.rdist[a].saturating_add(2);
                    }
                }
                if r != 0 {
                    dirty.push((i, r, d2));
                }
            }
            if dirty.is_empty() {
                break;
            }
            for &(i, r, d2) in &dirty {
                self.reg[i] = r;
                self.rdist[i] = d2;
            }
            pending.retain(|&i| self.reg[i] == 0);
            if level > 0 {
                iter += 1;
                if iter >= max_iter {
                    break;
                }
            }
        }
    }

    fn flood(&mut self, start: usize, level: u16, r: u16) -> bool {
        let key = self.keys[start];
        let lev = level.saturating_sub(2);
        let mut stack = vec![start];
        self.reg[start] = r;
        self.rdist[start] = 0;
        let mut count = 0;
        while let Some(c) = stack.pop() {
            // Stop at spans next to another region (8-neighbourhood).
            let mut other = false;
            'dirs: for d in 0..4 {
                let Some(a) = self.ch.nei(c, d) else { continue };
                if self.keys[a] != key {
                    continue;
                }
                let nr = self.reg[a];
                if nr & BORDER_REG != 0 {
                    continue;
                }
                if nr != 0 && nr != r {
                    other = true;
                    break;
                }
                if let Some(b) = self.ch.nei(a, (d + 1) & 3) {
                    if self.keys[b] != key {
                        continue;
                    }
                    let nr2 = self.reg[b];
                    if nr2 & BORDER_REG == 0 && nr2 != 0 && nr2 != r {
                        other = true;
                        break 'dirs;
                    }
                }
            }
            if other {
                self.reg[c] = 0;
                continue;
            }
            count += 1;
            for d in 0..4 {
                let Some(a) = self.ch.nei(c, d) else { continue };
                if self.keys[a] == key && self.dist[a] >= lev && self.reg[a] == 0 {
                    self.reg[a] = r;
                    self.rdist[a] = 0;
                    stack.push(a);
                }
            }
        }
        count > 0
    }
}

#[derive(Clone, Debug, Default)]
struct RegionInfo {
    spans: i32,
    key: u32,
    border: bool,
    conn: BTreeSet<u16>,
    floors: BTreeSet<u16>,
}

fn find(parent: &mut [u16], mut r: u16) -> u16 {
    while parent[r as usize] != r {
        let g = parent[parent[r as usize] as usize];
        parent[r as usize] = g;
        r = g;
    }
    r
}

/// Watershed regions of a compact heightfield: one region id per span (0 = none, [`BORDER_REG`] set for the
/// border strips), ids compacted to 1..=count in first-seen order of the original ids.
pub fn build(p: &ClassParams, ch: &Compact) -> Vec<u16> {
    let ns = ch.spans.len();
    let keys: Vec<u32> = (0..ns).map(|i| ch.key(i)).collect();
    let (dist, max_dist) = distance_field(ch, &keys);
    let mut w = Watershed { ch, keys: &keys, dist: &dist, reg: vec![0; ns], rdist: vec![0; ns] };
    // Border strips.
    let (n, bw) = (ch.n, ch.border.min(ch.n));
    let rects = [(0, 0, bw, n), (n - bw, 0, n, n), (0, 0, n, bw), (0, n - bw, n, n)];
    for (id, &(x0, y0, x1, y1)) in rects.iter().enumerate() {
        for y in y0..y1 {
            for x in x0..x1 {
                for i in ch.col(x, y) {
                    if keys[i] != 0 {
                        w.reg[i] = (id as u16 + 1) | BORDER_REG;
                    }
                }
            }
        }
    }
    let mut next_id: u16 = 1;
    let mut level = (max_dist + 1) & !1;
    while level > 0 {
        level = level.saturating_sub(2);
        w.expand(8, level);
        for y in 0..n {
            for x in 0..n {
                for i in ch.col(x, y) {
                    if keys[i] == 0 || w.reg[i] != 0 || dist[i] < level {
                        continue;
                    }
                    if next_id >= BORDER_REG - 1 {
                        continue;
                    }
                    if w.flood(i, level, next_id) {
                        next_id += 1;
                    }
                }
            }
        }
    }
    w.expand(usize::MAX, 0);
    let mut reg = w.reg;
    merge_and_filter(p, ch, &keys, &mut reg, next_id);
    reg
}

fn merge_and_filter(p: &ClassParams, ch: &Compact, keys: &[u32], reg: &mut [u16], nreg: u16) {
    let nr = nreg as usize;
    let mut info: Vec<RegionInfo> = vec![RegionInfo::default(); nr];
    let n = ch.n;
    let mut in_col: Vec<u16> = Vec::new();
    for y in 0..n {
        for x in 0..n {
            in_col.clear();
            for i in ch.col(x, y) {
                let r = reg[i];
                if r == 0 || r & BORDER_REG != 0 {
                    continue;
                }
                in_col.push(r);
                let ri = &mut info[r as usize];
                ri.spans += 1;
                ri.key = keys[i];
                for d in 0..4 {
                    let Some(a) = ch.nei(i, d) else { continue };
                    let ra = if keys[a] == 0 { 0 } else { reg[a] };
                    if ra == r || ra == 0 {
                        continue;
                    }
                    if ra & BORDER_REG != 0 {
                        info[r as usize].border = true;
                    } else {
                        info[r as usize].conn.insert(ra);
                    }
                }
            }
            for &a in &in_col {
                for &b in &in_col {
                    if a != b {
                        info[a as usize].floors.insert(b);
                    }
                }
            }
        }
    }
    // Drop islands (connected groups of regions) smaller than the minimum that do not reach the tile border.
    let mut removed = vec![false; nr];
    let mut seen = vec![false; nr];
    for r in 1..nr {
        if seen[r] || info[r].spans == 0 {
            continue;
        }
        let mut group = vec![r];
        let mut stack = vec![r];
        seen[r] = true;
        let (mut total, mut border) = (0i64, false);
        while let Some(c) = stack.pop() {
            total += info[c].spans as i64;
            border |= info[c].border;
            for &o in &info[c].conn {
                let o = o as usize;
                if !seen[o] && info[o].spans > 0 {
                    seen[o] = true;
                    stack.push(o);
                    group.push(o);
                }
            }
        }
        if total < p.min_region as i64 && !border {
            for g in group {
                removed[g] = true;
            }
        }
    }
    for r in 1..nr {
        if removed[r] {
            info[r].spans = 0;
        }
    }
    // Merge small regions into their smallest mergeable neighbour (same key, no shared column).
    let mut parent: Vec<u16> = (0..nr as u16).collect();
    loop {
        let mut merged = false;
        for r in 1..nr {
            if parent[r] != r as u16 || info[r].spans == 0 || info[r].spans > p.merge_region {
                continue;
            }
            let conns: Vec<u16> = info[r].conn.iter().map(|&c| find(&mut parent, c)).collect();
            let floors: BTreeSet<u16> = info[r].floors.iter().map(|&c| find(&mut parent, c)).collect();
            let mut best: Option<(i32, u16)> = None;
            for c in conns {
                let ci = c as usize;
                if ci == r || info[ci].spans == 0 || info[ci].key != info[r].key || floors.contains(&c) {
                    continue;
                }
                let of: BTreeSet<u16> = info[ci].floors.iter().map(|&x| find(&mut parent, x)).collect();
                if of.contains(&(r as u16)) {
                    continue;
                }
                if best.is_none_or(|(s, id)| (info[ci].spans, c) < (s, id)) {
                    best = Some((info[ci].spans, c));
                }
            }
            // Round BOT-PERF-2: a lone span with no same-key neighbour (a one-cell doorway whose lintel makes it
            // crouch-only, or a floor seam between two parts) has no contour of its own, so it would leave a hole
            // that cuts the rooms either side apart; it joins a neighbour of another key, the same part first.
            if best.is_none() && info[r].spans == 1 {
                let part = info[r].key >> 16;
                let mut any: Option<(bool, i32, u16)> = None;
                for &c0 in &info[r].conn {
                    let c = find(&mut parent, c0);
                    let ci = c as usize;
                    if ci == r || info[ci].spans == 0 || floors.contains(&c) {
                        continue;
                    }
                    if info[ci].floors.iter().any(|&x| find(&mut parent, x) == r as u16) {
                        continue;
                    }
                    let cand = (info[ci].key >> 16 != part, info[ci].spans, c);
                    if any.is_none_or(|a| cand < a) {
                        any = Some(cand);
                    }
                }
                best = any.map(|(_, s, c)| (s, c));
            }
            let Some((_, t)) = best else { continue };
            let t = t as usize;
            parent[r] = t as u16;
            let src = core::mem::take(&mut info[r]);
            let dst = &mut info[t];
            dst.spans += src.spans;
            dst.border |= src.border;
            dst.conn.extend(src.conn);
            dst.floors.extend(src.floors);
            let conn: BTreeSet<u16> = core::mem::take(&mut dst.conn);
            let floors: BTreeSet<u16> = core::mem::take(&mut info[t].floors);
            let conn: BTreeSet<u16> =
                conn.into_iter().map(|c| find(&mut parent, c)).filter(|&c| c as usize != t).collect();
            let floors: BTreeSet<u16> = floors.into_iter().map(|c| find(&mut parent, c)).collect();
            info[t].conn = conn;
            info[t].floors = floors;
            merged = true;
        }
        if !merged {
            break;
        }
    }
    // Remap to compact ids.
    let mut remap = vec![0u16; nr];
    let mut next = 1u16;
    for r in 1..nr {
        let root = find(&mut parent, r as u16) as usize;
        if info[root].spans == 0 || removed[r] {
            continue;
        }
        if remap[root] == 0 {
            remap[root] = next;
            next += 1;
        }
        remap[r] = remap[root];
    }
    for v in reg.iter_mut() {
        if *v != 0 && *v & BORDER_REG == 0 {
            *v = remap[*v as usize];
        }
    }
}
