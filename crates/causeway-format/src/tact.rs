//! `TACT`: the tactical layer of a bake (docs/reference/file-formats.md 6.3.9, round CW11;
//! docs/explanation/techniques.md 3.10).
//!
//! One chunk for the tactical class (the first foot class): cover points along the navmesh boundary, observer
//! points (4 m samples and polygon centroids) grouped into clusters, cluster-pair visibility as sparse sets with
//! the destructible parts that block a pair, exposure per point and cluster, role-scored vantage points, baked
//! spawn -> objective lanes, choke points, and the solid **visibility field** the run time's exact `visible()`
//! rays march (0.6 m columns of 0.2 m sub-cells, part-tagged, every state).
//!
//! Payload: a 128-byte header (16 `u32` counts, then [`TactParams`]), then thirteen sections at 16-byte
//! boundaries (offsets computed from the counts, payload padded to 16): tiles ([`TactTile`]), cover points
//! ([`CoverPoint`]), observer points ([`ObsPoint`]), clusters ([`Cluster`]), the visibility byte stream, the
//! part-blocked byte stream, perches ([`Perch`]), the sight byte stream, lanes ([`Lane`]), lane points
//! ([`LanePoint`]), lane references (`u32`), chokes ([`Choke`]) and the visibility field (a tile set,
//! docs/reference/file-formats.md 6.4.0, whose records are [`VisBlock`] payloads compressed with `CWLZ1`, keyed by
//! block (layer 0, bx, by)).
//!
//! Byte streams are LEB128 ([`put_uv`], [`Leb`]); their entry layouts are in the docs of [`Cluster`] and [`Perch`].

use crate::container::{Chunk, ChunkId, FormatError, malformed};
use crate::le::{Record, Records, get_at, push_all};
use crate::sect;
use crate::tiles::{CODEC_LZ, OwnedTileRecord, TileKey, TileSet, write_tile_set};

/// `TACT`: the tactical layer.
pub const TACT: ChunkId = ChunkId(*b"TACT");
/// Payload version of a visibility-field block record.
pub const VIS_BLOCK_VERSION: u8 = 1;
/// Cover kind: half cover (0.9 - 1.4 m above the floor).
pub const COVER_HALF: u8 = 1;
/// Cover kind: full cover (above 1.4 m; docs/explanation/techniques.md 3.10 says >= 1.6 m, the 1.4 - 1.6 m band is
/// counted full).
pub const COVER_FULL: u8 = 2;
/// Role: sniper.
pub const ROLE_SNIPER: u8 = 0;
/// Role: machine-gun overwatch.
pub const ROLE_MG: u8 = 1;
/// Role: anti-tank ambush.
pub const ROLE_AT: u8 = 2;
/// Number of roles.
pub const ROLES: usize = 3;
/// Choke kind: a narrow wall-to-wall portal of the navmesh.
pub const CHOKE_PORTAL: u8 = 0;
/// Choke kind: a door link.
pub const CHOKE_DOOR: u8 = 1;
/// Choke kind: a ladder link (single file).
pub const CHOKE_LADDER: u8 = 2;
/// Choke kind: a breach link (closed until its part is breached).
pub const CHOKE_BREACH: u8 = 3;
/// Cluster flag: within 30 m of an objective.
pub const CLUSTER_OBJECTIVE: u8 = 1;
/// Cluster flag: on a road a ground vehicle class can drive (its representative within 6 m of that mesh).
pub const CLUSTER_ROAD: u8 = 2;
/// Cluster flag: a lane passes within 8 m.
pub const CLUSTER_LANE: u8 = 4;
/// Sight entry kind: an objective (index = objective number in seed order).
pub const SIGHT_OBJECTIVE: u8 = 0;
/// Sight entry kind: a lane (index = lane index).
pub const SIGHT_LANE: u8 = 1;
/// Visibility mask bits: posture 0 (stand, eye 1.6 m), 1 (crouch, 1.0 m), 2 (prone, 0.4 m).
pub const VIS_POSTURES: usize = 3;

crate::record! {
    /// Settings of the tactical bake (64 bytes).
    pub struct TactParams(64) {
        /// The tactical class id.
        class: u16,
        /// Its layer.
        layer: u16,
        /// Visibility-field column size, mm (3 sub-cells of the class's cell).
        cell_mm: u32,
        /// Visibility-field height unit, mm (the class's cell height).
        cell_h_mm: u32,
        /// Sub-cells per column side.
        sub: u8,
        /// Columns per block side.
        block: u8,
        /// Reserved, zero.
        reserved0: u16,
        /// Field origin, mm (the class origin).
        origin_mm: [i32; 3],
        /// Visibility range, mm.
        range_mm: u32,
        /// Observer sample spacing, mm.
        sample_mm: u32,
        /// Eye heights per posture, mm.
        eye_mm: [u16; 3],
        /// Clusters per tile side.
        cluster_div: u8,
        /// Rays per octant of the bake's sweep (the square ring's radius).
        ring: u8,
        /// The largest exposure per posture (normalisation).
        exposure_max: [u16; 3],
        /// Reserved, zero.
        reserved1: u16,
        /// Exposure range, mm: observer clusters within it count towards a point's exposure.
        exposure_range_mm: u32,
        /// Reserved, zero.
        reserved2: [u32; 2],
    }
}

crate::record! {
    /// One navmesh tile's tactical records (32 bytes), sorted by (ty, tx).
    pub struct TactTile(32) {
        /// Tile column.
        tx: i32,
        /// Tile row.
        ty: i32,
        /// First cover point.
        cover_first: u32,
        /// Cover points.
        cover_count: u32,
        /// First observer point.
        point_first: u32,
        /// Observer points.
        point_count: u32,
        /// First cluster.
        cluster_first: u32,
        /// Clusters.
        cluster_count: u32,
    }
}

crate::record! {
    /// A cover point (32 bytes): a place on the navmesh boundary with solid beside it.
    pub struct CoverPoint(32) {
        /// Position on the mesh edge, world millimetres.
        pos: [i32; 3],
        /// Unit direction from the point towards the cover, x and y times 30000.
        dir: [i16; 2],
        /// Cover height above the floor, centimetres.
        height_cm: u16,
        /// [`COVER_HALF`] or [`COVER_FULL`].
        kind: u8,
        /// The providing part's state (0 for static cover).
        state: u8,
        /// The part whose solid gives the cover (its top), `0xFFFF` static.
        part: u16,
        /// Reserved, zero.
        flags: u16,
        /// The cluster of the point.
        cluster: u32,
        /// Observer clusters that see the point at the cover's posture (crouched behind half cover, standing
        /// behind full cover).
        exposure: u16,
        /// Reserved, zero.
        reserved: u16,
    }
}

crate::record! {
    /// An observer point (24 bytes): a 4 m sample or a polygon centroid on the navmesh.
    pub struct ObsPoint(24) {
        /// Position on the mesh surface, world millimetres.
        pos: [i32; 3],
        /// Its cluster.
        cluster: u32,
        /// Observer clusters (standing eye) that see a body part at each posture's height above the point.
        exposure: [u16; 3],
        /// 1 grid sample, 2 polygon centroid.
        kind: u8,
        /// The polygon's posture flags (1 stand, 2 crouch, 4 prone).
        posture: u8,
    }
}

crate::record! {
    /// A cluster of observer points (48 bytes): one floor of one block of a tile.
    ///
    /// Visibility stream (`vis_off .. + vis_len` of the visibility bytes): entries in ascending target order,
    /// each one LEB128 value `(target - previous - 1) << 3 | mask` (previous starts at -1; mask bit k = the
    /// representatives see each other with both eyes at posture k's height). Part-blocked stream (`dyn_off ..`):
    /// entries `(target - previous - 1) << 3 | mask`, then the blocking part + 1, for pairs blocked at those postures
    /// only by one destructible part's solid (state 0); they become visible when it is destroyed.
    pub struct Cluster(48) {
        /// Representative point, world millimetres.
        pos: [i32; 3],
        /// Tile index (into the tiles section).
        tile: u32,
        /// First observer point.
        point_first: u32,
        /// Observer points.
        point_count: u16,
        /// Floor within its block (0 lowest).
        floor: u8,
        /// `CLUSTER_*` flags.
        flags: u8,
        /// Offset in the visibility stream.
        vis_off: u32,
        /// Length in the visibility stream.
        vis_len: u32,
        /// Offset in the part-blocked stream.
        dyn_off: u32,
        /// Length in the part-blocked stream.
        dyn_len: u32,
        /// Clusters that see this one, per posture.
        exposure: [u16; 3],
        /// Reserved, zero.
        reserved: u16,
    }
}

crate::record! {
    /// A vantage point (64 bytes): a perch with height advantage, scored per role.
    ///
    /// Sight stream (`sight_off .. + sight_len`): entries sorted by (role, kind, index), each two LEB128 values:
    /// `index << 3 | kind << 2 | role` and the share (per mille) of that objective's or lane's clusters seen from
    /// the perch (crouched eye, a crouched body's height) in the role's range band. Zero shares are not stored.
    pub struct Perch(64) {
        /// Position, world millimetres.
        pos: [i32; 3],
        /// Observer point index.
        point: u32,
        /// Cluster index.
        cluster: u32,
        /// The part carrying the floor, `0xFFFF` static.
        part: u16,
        /// Bit 0: on an upper floor (its cluster's floor > 0); other bits reserved, zero.
        flags: u8,
        /// Roles the perch qualifies for (bit = role).
        roles: u8,
        /// Height advantage over the ground around it, decimetres.
        hadv_dm: u16,
        /// Cover at the perch: 2 per full and 1 per half cover point within 1.5 m (at most 255).
        cover: u8,
        /// Escape directions (octants reachable 15-40 m away on the mesh), 0-8.
        escape: u8,
        /// Exposure of the perch (observer clusters seeing a crouched body there).
        exposure: u16,
        /// Reserved, zero.
        reserved0: u16,
        /// Base score per role (0-1000): height, cover, exposure, escape, general sightlines.
        base: [u16; 3],
        /// Reserved, zero.
        reserved1: u16,
        /// Offset in the sight stream.
        sight_off: u32,
        /// Length in the sight stream.
        sight_len: u32,
        /// Target clusters seen in the role's band, per role.
        area: [u16; 3],
        /// Reserved, zero.
        reserved2: u16,
        /// Reserved, zero.
        reserved3: [u32; 2],
    }
}

crate::record! {
    /// A lane (48 bytes): one of k distinct corridors from a spawn group to an objective for a class.
    pub struct Lane(48) {
        /// Class id.
        class: u16,
        /// Team of the spawn group.
        team: u8,
        /// Rank among the pair's lanes (0 = cheapest).
        rank: u8,
        /// Seed id of the spawn group's representative.
        spawn: u32,
        /// Seed id of the objective.
        objective: u32,
        /// First lane point.
        point_first: u32,
        /// Lane points.
        point_count: u32,
        /// First lane reference: `part_count` part indices, then `choke_count` choke indices.
        ref_first: u32,
        /// Parts whose floors the lane uses.
        part_count: u16,
        /// Chokes on the lane.
        choke_count: u16,
        /// Cost under the class's default costs, metres.
        cost_m: u32,
        /// Length of the straight path, decimetres.
        length_dm: u32,
        /// Largest overlap with a lane of better rank, per mille of its length.
        overlap_pm: u16,
        /// Cost over the pair's best lane, per mille.
        stretch_pm: u16,
        /// Reserved, zero.
        reserved: [u32; 2],
    }
}

crate::record! {
    /// A lane point (16 bytes).
    pub struct LanePoint(16) {
        /// Position, world millimetres.
        pos: [i32; 3],
        /// Bit 0: an off-mesh link starts here.
        flags: u32,
    }
}

crate::record! {
    /// A choke point (48 bytes): where agents must pass one or a few abreast.
    pub struct Choke(48) {
        /// Centre, world millimetres.
        pos: [i32; 3],
        /// Unit crossing direction, x and y times 30000.
        dir: [i16; 2],
        /// Free width, mm (portal length + 2 x the class radius; links: their width).
        width_mm: u32,
        /// `CHOKE_*`.
        kind: u8,
        /// Reserved, zero.
        flags: u8,
        /// The part carrying its floor (portals) or the breach part, `0xFFFF` none.
        part: u16,
        /// Link reference (scene link id, breach part), 0 for portals.
        reference: u32,
        /// Cluster of the choke (`u32::MAX`: no observer point within 8 m, e.g. a ladder's middle).
        cluster: u32,
        /// Lanes through it.
        lanes: u16,
        /// Agents abreast (width / 0.9 m, at least 1).
        capacity: u8,
        /// Reserved, zero.
        reserved0: u8,
        /// Half of the portal segment, mm (x, y; zero for links).
        half: [i32; 2],
        /// Reserved, zero.
        reserved1: u32,
    }
}

/// The tactical layer, owned (the baker's output).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TactData {
    /// Settings.
    pub params: TactParams,
    /// Tiles, sorted by (ty, tx).
    pub tiles: Vec<TactTile>,
    /// Cover points, tile by tile.
    pub covers: Vec<CoverPoint>,
    /// Observer points, tile by tile.
    pub points: Vec<ObsPoint>,
    /// Clusters, tile by tile.
    pub clusters: Vec<Cluster>,
    /// Visibility stream.
    pub vis: Vec<u8>,
    /// Part-blocked stream.
    pub dyn_vis: Vec<u8>,
    /// Perches.
    pub perches: Vec<Perch>,
    /// Sight stream.
    pub sights: Vec<u8>,
    /// Lanes.
    pub lanes: Vec<Lane>,
    /// Lane points.
    pub lane_points: Vec<LanePoint>,
    /// Lane references.
    pub lane_refs: Vec<u32>,
    /// Chokes.
    pub chokes: Vec<Choke>,
    /// Visibility-field block records (key layer 0, tx = bx, ty = by).
    pub blocks: Vec<OwnedTileRecord>,
}

const COUNTS: usize = 16;
const HEADER: usize = COUNTS * 4 + TactParams::SIZE;

impl TactData {
    /// Whether there is nothing to write.
    pub fn is_empty(&self) -> bool {
        self.tiles.is_empty() && self.blocks.is_empty() && self.lanes.is_empty()
    }

    /// The chunk payload.
    pub fn encode(&self) -> Vec<u8> {
        let blocks = write_tile_set(&self.blocks);
        let counts: [u32; COUNTS] = [
            self.tiles.len() as u32,
            self.covers.len() as u32,
            self.points.len() as u32,
            self.clusters.len() as u32,
            self.vis.len() as u32,
            self.dyn_vis.len() as u32,
            self.perches.len() as u32,
            self.sights.len() as u32,
            self.lanes.len() as u32,
            self.lane_points.len() as u32,
            self.lane_refs.len() as u32,
            self.chokes.len() as u32,
            blocks.len() as u32,
            0,
            0,
            0,
        ];
        let mut h = Vec::with_capacity(HEADER);
        for c in counts {
            h.extend_from_slice(&c.to_le_bytes());
        }
        self.params.push_to(&mut h);
        let (mut t, mut c, mut p, mut k, mut pe, mut l, mut lp, mut lr, mut ch) = (
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
        );
        push_all(&mut t, &self.tiles);
        push_all(&mut c, &self.covers);
        push_all(&mut p, &self.points);
        push_all(&mut k, &self.clusters);
        push_all(&mut pe, &self.perches);
        push_all(&mut l, &self.lanes);
        push_all(&mut lp, &self.lane_points);
        push_all(&mut lr, &self.lane_refs);
        push_all(&mut ch, &self.chokes);
        sect::write(&h, &[&t, &c, &p, &k, &self.vis, &self.dyn_vis, &pe, &self.sights, &l, &lp, &lr, &ch, &blocks])
    }
}

/// The tactical layer over borrowed bytes, validated.
#[derive(Clone, Copy, Debug)]
pub struct TactView<'a> {
    /// Settings.
    pub params: TactParams,
    /// Tiles.
    pub tiles: Records<'a, TactTile>,
    /// Cover points.
    pub covers: Records<'a, CoverPoint>,
    /// Observer points.
    pub points: Records<'a, ObsPoint>,
    /// Clusters.
    pub clusters: Records<'a, Cluster>,
    /// Visibility stream.
    pub vis: &'a [u8],
    /// Part-blocked stream.
    pub dyn_vis: &'a [u8],
    /// Perches.
    pub perches: Records<'a, Perch>,
    /// Sight stream.
    pub sights: &'a [u8],
    /// Lanes.
    pub lanes: Records<'a, Lane>,
    /// Lane points.
    pub lane_points: Records<'a, LanePoint>,
    /// Lane references.
    pub lane_refs: Records<'a, u32>,
    /// Chokes.
    pub chokes: Records<'a, Choke>,
    /// Visibility-field blocks.
    pub blocks: TileSet<'a>,
}

impl<'a> TactView<'a> {
    /// Validate a `TACT` chunk: canonical layout, ranges in bounds, tiles sorted, kinds known, reserved zero.
    pub fn parse(c: &Chunk<'a>) -> Result<Self, FormatError> {
        let (id, d) = (c.id, c.data);
        let bad = |w: &str| malformed(id, w);
        let mut n = [0u32; COUNTS];
        for (i, v) in n.iter_mut().enumerate() {
            *v = get_at::<u32>(d, i * 4).ok_or_else(|| bad("header truncated"))?;
        }
        if n[13..].iter().any(|&x| x != 0) {
            return Err(bad("reserved header count"));
        }
        if d.len() < HEADER {
            return Err(bad("header truncated"));
        }
        let params = TactParams::read(&d[COUNTS * 4..]);
        if params.reserved0 != 0 || params.reserved1 != 0 || params.reserved2 != [0; 2] {
            return Err(bad("reserved parameter"));
        }
        if params.sub == 0 || params.block == 0 || params.cell_mm == 0 || params.cell_h_mm == 0 {
            return Err(bad("zero field setting"));
        }
        let size = |i: usize, rec: usize| sect::bytes_of(n[i], rec).ok_or_else(|| bad("counts"));
        let sizes = [
            size(0, TactTile::SIZE)?,
            size(1, CoverPoint::SIZE)?,
            size(2, ObsPoint::SIZE)?,
            size(3, Cluster::SIZE)?,
            n[4] as usize,
            n[5] as usize,
            size(6, Perch::SIZE)?,
            n[7] as usize,
            size(8, Lane::SIZE)?,
            size(9, LanePoint::SIZE)?,
            size(10, 4)?,
            size(11, Choke::SIZE)?,
            n[12] as usize,
        ];
        let (o, total) = sect::layout(HEADER, &sizes).ok_or_else(|| bad("counts"))?;
        if total != d.len() || !sect::padding_is_zero(d, HEADER, &o, &sizes) {
            return Err(bad("length or padding is not canonical"));
        }
        let recs = |i: usize| &d[o[i]..o[i] + sizes[i]];
        let tiles = Records::new(recs(0), n[0] as usize).ok_or_else(|| bad("tiles"))?;
        let covers = Records::new(recs(1), n[1] as usize).ok_or_else(|| bad("covers"))?;
        let points = Records::new(recs(2), n[2] as usize).ok_or_else(|| bad("points"))?;
        let clusters = Records::new(recs(3), n[3] as usize).ok_or_else(|| bad("clusters"))?;
        let perches = Records::new(recs(6), n[6] as usize).ok_or_else(|| bad("perches"))?;
        let lanes = Records::new(recs(8), n[8] as usize).ok_or_else(|| bad("lanes"))?;
        let lane_points = Records::new(recs(9), n[9] as usize).ok_or_else(|| bad("lane points"))?;
        let lane_refs = Records::new(recs(10), n[10] as usize).ok_or_else(|| bad("lane refs"))?;
        let chokes = Records::new(recs(11), n[11] as usize).ok_or_else(|| bad("chokes"))?;
        let blocks = if n[12] == 0 { TileSet::empty(id) } else { TileSet::parse(&Chunk { data: recs(12), ..*c })? };
        let v = Self {
            params,
            tiles,
            covers,
            points,
            clusters,
            vis: recs(4),
            dyn_vis: recs(5),
            perches,
            sights: recs(7),
            lanes,
            lane_points,
            lane_refs,
            chokes,
            blocks,
        };
        v.check(id)?;
        Ok(v)
    }

    fn check(&self, id: ChunkId) -> Result<(), FormatError> {
        let bad = |w: &str| malformed(id, w);
        let within = |first: u32, count: u32, len: usize| (first as u64 + count as u64) <= len as u64;
        let mut prev: Option<(i32, i32)> = None;
        for t in self.tiles.iter() {
            if prev.is_some_and(|p| p >= (t.ty, t.tx)) {
                return Err(bad("tiles not sorted by (ty, tx)"));
            }
            prev = Some((t.ty, t.tx));
            if !within(t.cover_first, t.cover_count, self.covers.len())
                || !within(t.point_first, t.point_count, self.points.len())
                || !within(t.cluster_first, t.cluster_count, self.clusters.len())
            {
                return Err(bad("tile range"));
            }
        }
        let nc = self.clusters.len() as u32;
        for c in self.covers.iter() {
            if !matches!(c.kind, COVER_HALF | COVER_FULL) || c.flags != 0 || c.reserved != 0 || c.cluster >= nc {
                return Err(bad("cover point"));
            }
        }
        for p in self.points.iter() {
            if p.cluster >= nc || !matches!(p.kind, 1 | 2) {
                return Err(bad("observer point"));
            }
        }
        for c in self.clusters.iter() {
            if c.tile as usize >= self.tiles.len()
                || !within(c.point_first, c.point_count as u32, self.points.len())
                || !within(c.vis_off, c.vis_len, self.vis.len())
                || !within(c.dyn_off, c.dyn_len, self.dyn_vis.len())
                || c.reserved != 0
            {
                return Err(bad("cluster"));
            }
        }
        for p in self.perches.iter() {
            if p.point as usize >= self.points.len()
                || p.cluster >= nc
                || !within(p.sight_off, p.sight_len, self.sights.len())
                || p.reserved0 != 0
                || p.reserved1 != 0
                || p.reserved2 != 0
                || p.reserved3 != [0; 2]
            {
                return Err(bad("perch"));
            }
        }
        for l in self.lanes.iter() {
            if !within(l.point_first, l.point_count, self.lane_points.len())
                || !within(l.ref_first, l.part_count as u32 + l.choke_count as u32, self.lane_refs.len())
                || l.reserved != [0; 2]
            {
                return Err(bad("lane"));
            }
        }
        for c in self.chokes.iter() {
            if c.kind > CHOKE_BREACH
                || c.flags != 0
                || c.reserved0 != 0
                || c.reserved1 != 0
                || (c.cluster >= nc && c.cluster != u32::MAX)
            {
                return Err(bad("choke"));
            }
        }
        for r in self.blocks.iter() {
            if r.payload_version != VIS_BLOCK_VERSION || r.key.layer != 0 {
                return Err(bad("visibility block version or key"));
            }
        }
        Ok(())
    }

    /// The tile index of tile (tx, ty) (binary search).
    pub fn tile_index(&self, tx: i32, ty: i32) -> Option<usize> {
        let (mut lo, mut hi) = (0usize, self.tiles.len());
        while lo < hi {
            let mid = (lo + hi) / 2;
            let t = self.tiles.get(mid)?;
            match (t.ty, t.tx).cmp(&(ty, tx)) {
                core::cmp::Ordering::Less => lo = mid + 1,
                core::cmp::Ordering::Greater => hi = mid,
                core::cmp::Ordering::Equal => return Some(mid),
            }
        }
        None
    }

    /// Decode the visibility-field block at (bx, by).
    pub fn block(&self, bx: i32, by: i32) -> Option<Result<VisBlock, FormatError>> {
        self.blocks.get(TileKey { layer: 0, tx: bx, ty: by }).map(|r| decode_block(&r.raw(TACT)?))
    }

    /// Copy into owned data.
    pub fn to_owned_data(&self) -> TactData {
        TactData {
            params: self.params,
            tiles: self.tiles.to_vec(),
            covers: self.covers.to_vec(),
            points: self.points.to_vec(),
            clusters: self.clusters.to_vec(),
            vis: self.vis.to_vec(),
            dyn_vis: self.dyn_vis.to_vec(),
            perches: self.perches.to_vec(),
            sights: self.sights.to_vec(),
            lanes: self.lanes.to_vec(),
            lane_points: self.lane_points.to_vec(),
            lane_refs: self.lane_refs.to_vec(),
            chokes: self.chokes.to_vec(),
            blocks: self.blocks.iter().map(|r| r.to_owned_record()).collect(),
        }
    }
}

/// Append an unsigned LEB128 value.
pub fn put_uv(out: &mut Vec<u8>, mut v: u64) {
    while v >= 0x80 {
        out.push((v as u8) | 0x80);
        v >>= 7;
    }
    out.push(v as u8);
}

/// Append a zigzag-coded signed LEB128 value.
pub fn put_sv(out: &mut Vec<u8>, v: i64) {
    put_uv(out, ((v << 1) ^ (v >> 63)) as u64);
}

/// A LEB128 reader over a byte stream.
#[derive(Clone, Copy, Debug)]
pub struct Leb<'a> {
    d: &'a [u8],
    at: usize,
}

impl<'a> Leb<'a> {
    /// A reader at the start of `d`.
    pub fn new(d: &'a [u8]) -> Self {
        Self { d, at: 0 }
    }
    /// The next unsigned value (`None` at the end or on a malformed value).
    pub fn uv(&mut self) -> Option<u64> {
        let mut v = 0u64;
        for shift in (0..64).step_by(7) {
            let b = *self.d.get(self.at)?;
            self.at += 1;
            v |= ((b & 0x7F) as u64) << shift;
            if b & 0x80 == 0 {
                return Some(v);
            }
        }
        None
    }
    /// The next signed (zigzag) value.
    pub fn sv(&mut self) -> Option<i64> {
        let u = self.uv()?;
        Some((u >> 1) as i64 ^ -((u & 1) as i64))
    }
    /// Whether every byte was read.
    pub fn done(&self) -> bool {
        self.at >= self.d.len()
    }
}

/// Iterate a visibility stream: (target cluster, mask).
pub fn vis_entries(d: &[u8]) -> impl Iterator<Item = (u32, u8)> + '_ {
    let mut r = Leb::new(d);
    let mut prev: i64 = -1;
    core::iter::from_fn(move || {
        let v = r.uv()?;
        prev += (v >> 3) as i64 + 1;
        Some((prev as u32, (v & 7) as u8))
    })
}

/// Iterate a part-blocked stream: (target cluster, mask, part).
pub fn dyn_entries(d: &[u8]) -> impl Iterator<Item = (u32, u8, u32)> + '_ {
    let mut r = Leb::new(d);
    let mut prev: i64 = -1;
    core::iter::from_fn(move || {
        let v = r.uv()?;
        let p = r.uv()?;
        prev += (v >> 3) as i64 + 1;
        Some((prev as u32, (v & 7) as u8, (p as u32).wrapping_sub(1)))
    })
}

/// Iterate a perch's sight entries: (role, kind, index, value).
pub fn sight_entries(d: &[u8]) -> impl Iterator<Item = (u8, u8, u32, u32)> + '_ {
    let mut r = Leb::new(d);
    core::iter::from_fn(move || {
        let k = r.uv()?;
        let v = r.uv()?;
        Some(((k & 3) as u8, ((k >> 2) & 1) as u8, (k >> 3) as u32, v as u32))
    })
}

/// One solid interval of a visibility-field column.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct VisIval {
    /// Bottom, height units above the field origin.
    pub lo: i32,
    /// Top.
    pub hi: i32,
    /// Sub-cells holding it (bit `sy * sub + sx`).
    pub mask: u16,
    /// Destructible part, `0xFFFF` static.
    pub part: u16,
    /// The part state that shows it (0 for static).
    pub state: u8,
}

/// One decoded block of the visibility field: `n x n` columns, row-major (x fastest).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct VisBlock {
    /// Block column.
    pub bx: i32,
    /// Block row.
    pub by: i32,
    /// Columns per side.
    pub n: u16,
    /// `n * n + 1` prefix indices into `ivals`.
    pub cols: Vec<u32>,
    /// Intervals, column by column, sorted within a column.
    pub ivals: Vec<VisIval>,
}

impl VisBlock {
    /// The intervals of local column (x, y).
    pub fn column(&self, x: usize, y: usize) -> &[VisIval] {
        let c = y * self.n as usize + x;
        match (self.cols.get(c), self.cols.get(c + 1)) {
            (Some(&a), Some(&b)) => &self.ivals[a as usize..b as usize],
            _ => &[],
        }
    }
}

/// Encode a block: 16-byte header (bx, by, n, reserved), then per column the interval count and per interval
/// the bottom minus the previous bottom in the column (the first: minus the first bottom of the previous column),
/// the height, the mask, part + 1 (0 static) and, for parts, the state; all LEB128 (bottoms zigzag).
pub fn encode_block(b: &VisBlock) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&b.bx.to_le_bytes());
    out.extend_from_slice(&b.by.to_le_bytes());
    out.extend_from_slice(&b.n.to_le_bytes());
    out.extend_from_slice(&[0u8; 6]);
    let mut first_prev = 0i64;
    let cells = b.n as usize * b.n as usize;
    for c in 0..cells {
        let col = &b.ivals[b.cols[c] as usize..b.cols[c + 1] as usize];
        put_uv(&mut out, col.len() as u64);
        let mut prev = first_prev;
        for (j, v) in col.iter().enumerate() {
            put_sv(&mut out, v.lo as i64 - prev);
            put_uv(&mut out, (v.hi - v.lo).max(0) as u64);
            put_uv(&mut out, v.mask as u64);
            let part = if v.part == u16::MAX { 0 } else { v.part as u64 + 1 };
            put_uv(&mut out, part);
            if part != 0 {
                out.push(v.state);
            }
            prev = v.lo as i64;
            if j == 0 {
                first_prev = v.lo as i64;
            }
        }
    }
    out
}

/// Decode a block payload ([`encode_block`]).
pub fn decode_block(d: &[u8]) -> Result<VisBlock, FormatError> {
    let bad = |w: &str| malformed(TACT, w);
    if d.len() < 16 || d[10..16].iter().any(|&x| x != 0) {
        return Err(bad("visibility block header"));
    }
    let bx = get_at::<i32>(d, 0).unwrap_or(0);
    let by = get_at::<i32>(d, 4).unwrap_or(0);
    let n = get_at::<u16>(d, 8).unwrap_or(0);
    let mut r = Leb::new(&d[16..]);
    let cells = n as usize * n as usize;
    let mut cols = Vec::with_capacity(cells + 1);
    let mut ivals = Vec::new();
    cols.push(0u32);
    let mut first_prev = 0i64;
    for _ in 0..cells {
        let k = r.uv().ok_or_else(|| bad("visibility block truncated"))?;
        if k > 1 << 16 {
            return Err(bad("visibility column too long"));
        }
        let mut prev = first_prev;
        for j in 0..k {
            let lo = prev + r.sv().ok_or_else(|| bad("visibility block truncated"))?;
            let h = r.uv().ok_or_else(|| bad("visibility block truncated"))?;
            let mask = r.uv().ok_or_else(|| bad("visibility block truncated"))?;
            let part = r.uv().ok_or_else(|| bad("visibility block truncated"))?;
            let state = if part != 0 {
                let s = *r.d.get(r.at).ok_or_else(|| bad("visibility block truncated"))?;
                r.at += 1;
                s
            } else {
                0
            };
            let hi = lo + h as i64;
            if lo < i32::MIN as i64 || hi > i32::MAX as i64 || mask > u16::MAX as u64 || part > u16::MAX as u64 {
                return Err(bad("visibility interval out of range"));
            }
            ivals.push(VisIval {
                lo: lo as i32,
                hi: hi as i32,
                mask: mask as u16,
                part: if part == 0 { u16::MAX } else { (part - 1) as u16 },
                state,
            });
            prev = lo;
            if j == 0 {
                first_prev = lo;
            }
        }
        cols.push(ivals.len() as u32);
    }
    if !r.done() {
        return Err(bad("bytes after the visibility block"));
    }
    Ok(VisBlock { bx, by, n, cols, ivals })
}

/// A block as a compressed tile-set record.
pub fn block_record(b: &VisBlock) -> OwnedTileRecord {
    OwnedTileRecord::encode(TileKey { layer: 0, tx: b.bx, ty: b.by }, VIS_BLOCK_VERSION, 0, &encode_block(b), CODEC_LZ)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn block_round_trip() {
        let mut b = VisBlock { bx: -2, by: 5, n: 2, cols: vec![0], ivals: Vec::new() };
        for c in 0..4 {
            for j in 0..c {
                b.ivals.push(VisIval {
                    lo: -40 + j * 30 + c,
                    hi: -10 + j * 30,
                    mask: 0x1FF >> j,
                    part: if j == 1 { 7 } else { u16::MAX },
                    state: if j == 1 { 1 } else { 0 },
                });
            }
            b.cols.push(b.ivals.len() as u32);
        }
        let e = encode_block(&b);
        assert_eq!(decode_block(&e).unwrap(), b);
        assert!(decode_block(&e[..e.len() - 1]).is_err());
        let rec = block_record(&b);
        let data = TactData { blocks: vec![rec], ..TactData::default() };
        let mut params = TactParams { sub: 3, block: 2, cell_mm: 600, cell_h_mm: 100, ..TactParams::default() };
        params.eye_mm = [1600, 1000, 400];
        let data = TactData { params, ..data };
        let bytes = data.encode();
        let ch = Chunk { id: TACT, major: 1, minor: 0, offset: 0, crc: 0, data: &bytes };
        let v = TactView::parse(&ch).unwrap();
        assert_eq!(v.block(-2, 5).unwrap().unwrap(), b);
        assert_eq!(v.to_owned_data().encode(), bytes);
    }

    #[test]
    fn streams() {
        let mut s = Vec::new();
        let mut prev: i64 = -1;
        for (t, m) in [(3u32, 1u8), (4, 7), (900, 2)] {
            put_uv(&mut s, (((t as i64 - prev - 1) as u64) << 3) | m as u64);
            prev = t as i64;
        }
        assert_eq!(vis_entries(&s).collect::<Vec<_>>(), vec![(3, 1), (4, 7), (900, 2)]);
    }
}
