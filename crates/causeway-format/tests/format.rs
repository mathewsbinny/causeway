//! Container-level tests of `.cwnav` and `.cwscene`: round trips, determinism, alignment, corruption, truncation,
//! unknown chunks and versions.

use causeway_format::brch::BreachRecord;
use causeway_format::common::{
    AgentClass, DestObject, DestPart, DestState, DestructionGraph, Domain, NONE_U16, NONE_U32,
};
use causeway_format::container::{ChunkId, Container, ContainerWriter, FormatError};
use causeway_format::debug::{nav_to_json, nav_to_obj, scene_to_json, scene_to_obj};
use causeway_format::hpa::{
    CROSS_AB, CROSS_BA, ENTRANCE_LINK, ENTRANCE_PORTAL_X, Entrance, HpaClass, HpaData, HpaEdge,
};
use causeway_format::nav::{
    self, BvNode, CacheSpan, CacheTile, CacheTileHeader, DetailMesh, DetailTri, LINK_BIDIR, LinkKind, NavData, NavTile,
    NavTileHeader, NavView, OffMeshLink, Poly, SpanPart,
};
use causeway_format::ptil::PartTiles;
use causeway_format::scene::{self, Heightfield, Piece, PieceKind, Scene, SceneView, Seed};
use causeway_format::spancodec;
use causeway_format::tact::{
    COVER_FULL, Cluster, CoverPoint, ObsPoint, TactData, TactParams, TactTile, VisBlock, VisIval, block_record,
    vis_entries,
};
use causeway_format::tiles::{OwnedTileRecord, TileKey};
use causeway_format::watr::{WATR, WaterClass, WaterData, WaterLevel, WaterLink, XL_BOARD, XL_DOCK};

fn class(id: u16, name: &str) -> AgentClass {
    AgentClass {
        id,
        domain: Domain::Foot as u8,
        cell_mm: 200,
        cell_h_mm: 100,
        tile_cells: 128,
        layer: id,
        radius_mm: 400,
        ..AgentClass::default()
    }
    .with_name(name)
}

fn graph() -> DestructionGraph {
    DestructionGraph {
        objects: vec![DestObject {
            object_ref: 7,
            part_first: 0,
            part_count: 2,
            ruin_part: NONE_U16,
            ..Default::default()
        }],
        parts: vec![
            DestPart { object: 0, state_first: 0, state_count: 2, part_number: 0, flags: 0 },
            DestPart { object: 0, state_first: 2, state_count: 1, part_number: 1, flags: 0 },
        ],
        states: vec![
            DestState { part: 0, health_permille: 1000, state: 0, ..Default::default() },
            DestState { part: 0, health_permille: 0, state: 1, ..Default::default() },
            DestState { part: 1, health_permille: 1000, state: 0, ..Default::default() },
        ],
    }
}

fn nav_tile(tx: i32, ty: i32) -> NavTile {
    NavTile {
        header: NavTileHeader { layer: 0, class: 0, tx, ty, origin_z: -5, ..Default::default() },
        verts: vec![[0, 0, 3], [128, 0, 3], [128, 128, 4], [0, 128, 4], [64, 200, 9]],
        polys: vec![
            Poly {
                verts: [0, 1, 2, 3, 0, 0],
                neis: [0, 0x8002, 2, 0, 0, 0],
                vert_count: 4,
                area: 1,
                part: 0xFFFF,
                ..Default::default()
            },
            Poly {
                verts: [3, 2, 4, 0, 0, 0],
                neis: [1, 0, 0, 0, 0, 0],
                vert_count: 3,
                area: 1,
                part: 0,
                ..Default::default()
            },
        ],
        detail_meshes: vec![
            DetailMesh { vert_base: 0, tri_base: 0, vert_count: 1, tri_count: 2 },
            DetailMesh { vert_base: 1, tri_base: 2, vert_count: 0, tri_count: 1 },
        ],
        detail_verts: vec![[64, 64, 3]],
        detail_tris: vec![
            DetailTri { v: [0, 1, 4], flags: 0 },
            DetailTri { v: [1, 2, 4], flags: 0 },
            DetailTri { v: [0, 1, 2], flags: 0 },
        ],
        bv_nodes: vec![
            BvNode { min: [0, 0, 3], max: [128, 200, 9], index: -3 },
            BvNode { min: [0, 0, 3], max: [128, 128, 4], index: 0 },
            BvNode { min: [0, 128, 4], max: [128, 200, 9], index: 1 },
        ],
        links: vec![OffMeshLink {
            a: [10, 10, 3],
            b: [10, -4, 40],
            radius: 3,
            kind: LinkKind::Ladder as u8,
            flags: LINK_BIDIR,
            reference: 1,
        }],
    }
}

fn cache_tile(tx: i32, ty: i32) -> CacheTile {
    let (w, h) = (6u16, 5u16);
    let mut columns = vec![0u32];
    let mut spans = Vec::new();
    for c in 0..(w as u32 * h as u32) {
        for k in 0..(c % 3) {
            spans.push(CacheSpan {
                smin: (k * 30) as u16,
                smax: (k * 30 + 12) as u16,
                part: if k == 1 { 0 } else { 0xFFFF },
                state: 0,
                area: 1,
            });
        }
        columns.push(spans.len() as u32);
    }
    CacheTile {
        header: CacheTileHeader {
            layer: 0,
            tx,
            ty,
            width: w,
            height: h,
            border: 1,
            origin_z: 10,
            ..Default::default()
        },
        columns,
        overflow: vec![SpanPart { span: 1, part: 1, state: 0, reserved: 0 }],
        spans,
    }
}

fn sample_nav() -> NavData {
    NavData {
        source_hash: [9; 16],
        classes: vec![class(0, "infantry"), class(1, "light_vehicle")],
        parts: graph(),
        tiles: vec![nav_tile(1, 0).to_record(0), nav_tile(0, 0).to_record(3), nav_tile(-2, 5).to_record(0)],
        cache: vec![cache_tile(0, 0).to_record(0), cache_tile(1, 0).to_record(0)],
        // Part 0 has spans in both cache records, part 1 in none.
        part_tiles: PartTiles::from_lists(&[vec![0, 1], vec![]], 2),
        breach: vec![BreachRecord {
            part: 0,
            axis: 1,
            center: [3.0, 4.5],
            half_thick: 0.2,
            long: 3.0,
            zmin: 0.0,
            ..Default::default()
        }],
        hpa: sample_hpa(),
        tact: sample_tact(),
        water: WaterData::default(),
        air: Default::default(),
        conc: Default::default(),
        meta: vec![("baker".into(), "test".into()), ("note".into(), "a=b is fine in values".into())],
    }
}

fn sample_tact() -> TactData {
    let mut cols = vec![0u32; 32 * 32 + 1];
    for c in cols.iter_mut().skip(1) {
        *c = 2;
    }
    let block = VisBlock {
        bx: 0,
        by: 0,
        n: 32,
        cols,
        ivals: vec![
            VisIval { lo: -5, hi: 0, mask: 0x1FF, part: 0xFFFF, state: 0 },
            VisIval { lo: 1, hi: 20, mask: 0x7, part: 0, state: 0 },
        ],
    };
    let cluster = |i: i32, vis_off| Cluster {
        pos: [1000 * i, 0, 0],
        point_first: i as u32,
        point_count: 1,
        vis_off,
        vis_len: 1,
        exposure: [1, 1, 1],
        ..Default::default()
    };
    TactData {
        params: TactParams {
            cell_mm: 600,
            cell_h_mm: 100,
            sub: 3,
            block: 32,
            range_mm: 300_000,
            exposure_range_mm: 150_000,
            sample_mm: 4267,
            eye_mm: [1600, 1000, 400],
            cluster_div: 2,
            ring: 47,
            exposure_max: [1, 1, 1],
            ..Default::default()
        },
        tiles: vec![TactTile {
            tx: 0,
            ty: 0,
            cover_first: 0,
            cover_count: 1,
            point_first: 0,
            point_count: 2,
            cluster_first: 0,
            cluster_count: 2,
        }],
        covers: vec![CoverPoint {
            pos: [500, 0, 0],
            dir: [30000, 0],
            height_cm: 180,
            kind: COVER_FULL,
            part: 0xFFFF,
            ..Default::default()
        }],
        points: vec![
            ObsPoint { pos: [0, 0, 0], cluster: 0, exposure: [1, 1, 1], kind: 1, posture: 7 },
            ObsPoint { pos: [1000, 0, 0], cluster: 1, exposure: [1, 1, 1], kind: 1, posture: 7 },
        ],
        clusters: vec![cluster(0, 0), cluster(1, 1)],
        vis: vec![(1 << 3) | 7, 7],
        blocks: vec![block_record(&block)],
        ..Default::default()
    }
}

fn sample_hpa() -> HpaData {
    let e = |kind, ord, tx_b, owner_dx| Entrance {
        kind,
        flags: CROSS_AB | CROSS_BA,
        ord,
        tx_a: 0,
        ty_a: 0,
        poly_a: 0,
        tx_b,
        ty_b: 0,
        poly_b: 0,
        pos_a: [25_600, 1_000, 300],
        pos_b: [25_600, 1_000, 300],
        cost_ab: 0,
        cost_ba: 0,
        owner_dx,
        owner_dy: 0,
        reserved: 0,
    };
    HpaData {
        classes: vec![HpaClass {
            class: 0,
            layer: 0,
            entrance_first: 0,
            entrance_count: 2,
            edge_first: 0,
            edge_count: 2,
            reserved: [0; 3],
        }],
        entrances: vec![e(ENTRANCE_PORTAL_X, 0, 1, 0), e(ENTRANCE_LINK, 0, 1, 1)],
        edges: vec![HpaEdge { from: 0, to: 2, cost: 5000 }, HpaEdge { from: 2, to: 0, cost: 5100 }],
    }
}

fn sample_scene() -> Scene {
    let mut s = Scene { source_hash: [3; 16], classes: vec![class(0, "infantry")], ..Scene::default() };
    s.verts = vec![[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [4.0, 4.0, 1.0], [0.0, 4.0, 1.0]];
    s.tris = vec![[0, 1, 2], [0, 2, 3]];
    s.pieces = vec![
        Piece { tri_first: 0, tri_count: 1, kind: PieceKind::Static as u8, part: NONE_U32, ..Default::default() },
        Piece {
            tri_first: 1,
            tri_count: 1,
            kind: PieceKind::Destructible as u8,
            part: 0,
            state: 1,
            ..Default::default()
        },
    ];
    s.heightfields = vec![Heightfield {
        origin: [0.0, 0.0, -1.0],
        cell: 1.0,
        scale: 0.01,
        width: 3,
        height: 2,
        sample_first: 0,
        ..Default::default()
    }];
    s.samples = vec![100, 110, 120, 130, 140, 0xFFFF];
    s.seeds = vec![Seed { kind: 0, team: 1, id: 0, pos: [1.0, 1.0, 0.0], ..Default::default() }];
    s.parts = graph();
    s.meta = vec![("scene".into(), "sample".into())];
    s
}

#[test]
fn nav_round_trip_is_byte_identical() {
    let d = sample_nav();
    let a = d.to_bytes();
    assert_eq!(d.to_bytes(), a, "two writes of the same data");
    let v = NavView::open(&a).unwrap();
    let back = v.to_owned_data();
    assert_eq!(back.to_bytes(), a, "write -> read -> write");
    // Container-level copy (keeps chunks verbatim) is identical too.
    assert_eq!(ContainerWriter::from_container(&v.container).finish(), a);
    // Typed contents survive.
    let t = v.tile(TileKey { layer: 0, tx: 0, ty: 0 }).unwrap();
    assert_eq!(t.to_owned_tile().encode(), {
        let mut n = nav_tile(0, 0);
        n.header = t.header;
        n.encode()
    });
    assert_eq!(v.tiles.get(TileKey { layer: 0, tx: 0, ty: 0 }).unwrap().revision, 3);
    let c = v.cache_tile(TileKey { layer: 0, tx: 1, ty: 0 }).unwrap().unwrap();
    assert_eq!(c.spans, cache_tile(1, 0).spans);
    assert_eq!(v.meta()[1].1, "a=b is fine in values");
    // Tile directory is sorted (layer, ty, tx) regardless of input order.
    let keys: Vec<(i32, i32)> = v.tiles.iter().map(|r| (r.key.ty, r.key.tx)).collect();
    assert_eq!(keys, vec![(0, 0), (0, 1), (5, -2)]);
}

#[test]
fn scene_round_trip_is_byte_identical() {
    let s = sample_scene();
    let a = s.to_bytes();
    let v = SceneView::open(&a).unwrap();
    assert_eq!(v.hf_sample(&v.heightfields.get(0).unwrap(), 2, 1), None, "hole");
    assert_eq!(v.to_owned_scene(), s);
    assert_eq!(Scene::from_bytes(&a).unwrap().to_bytes(), a);
}

#[test]
fn alignment_of_chunks_and_records() {
    let a = sample_nav().to_bytes();
    let v = NavView::open(&a).unwrap();
    assert_eq!(a.len() % 16, 0);
    for c in &v.container.chunks {
        assert_eq!(c.offset % 16, 0, "chunk {}", c.id);
    }
    let base = a.as_ptr() as usize;
    for set in [&v.tiles, &v.cache] {
        for r in set.iter() {
            assert_eq!((r.stored.as_ptr() as usize - base) % 16, 0, "record {:?}", r.key);
        }
    }
    // Sections inside an in-place tile start at 16-byte boundaries too.
    let t = v.tile(TileKey { layer: 0, tx: 1, ty: 0 }).unwrap();
    for b in [
        t.verts.bytes(),
        t.polys.bytes(),
        t.detail_meshes.bytes(),
        t.detail_tris.bytes(),
        t.bv_nodes.bytes(),
        t.links.bytes(),
    ] {
        assert_eq!((b.as_ptr() as usize - base) % 16, 0);
    }
}

#[test]
fn every_bit_flip_and_truncation_is_refused() {
    for a in [sample_nav().to_bytes(), sample_scene().to_bytes()] {
        let open = |b: &[u8]| -> Result<(), FormatError> {
            if a.starts_with(&nav::MAGIC) { NavView::open(b).map(|_| ()) } else { SceneView::open(b).map(|_| ()) }
        };
        open(&a).unwrap();
        for n in 0..a.len() {
            assert!(open(&a[..n]).is_err(), "truncated to {n}");
        }
        for k in 0..a.len() {
            let mut d = a.clone();
            d[k] ^= 0x10;
            assert!(open(&d).is_err(), "flip at {k}");
        }
    }
}

#[test]
fn checksums_valid_but_contents_malformed_are_refused() {
    // Rewrite a chunk with bad contents and a correct checksum: the structural checks must catch it.
    let a = sample_nav().to_bytes();
    let c = Container::parse(&a, nav::MAGIC, nav::MAJOR).unwrap();
    let mut w = ContainerWriter::from_container(&c);
    let mut tile = nav_tile(0, 0);
    tile.polys[1].verts[2] = 99; // vertex index out of range
    let mut d = sample_nav();
    d.tiles = vec![tile.to_record(0)];
    let tbytes =
        Container::parse(&{ d.to_bytes() }, nav::MAGIC, nav::MAJOR).unwrap().chunk(nav::TILE).unwrap().data.to_vec();
    w.set(nav::TILE, 1, 0, tbytes);
    assert!(matches!(NavView::open(&w.finish()), Err(FormatError::Malformed { .. })));
    // A part pointing at a missing object.
    let mut d = sample_nav();
    d.parts.parts[1].object = 5;
    assert!(matches!(NavView::open(&d.to_bytes()), Err(FormatError::Malformed { .. })));
    // Duplicate class ids.
    let mut d = sample_nav();
    d.classes[1].id = 0;
    assert!(NavView::open(&d.to_bytes()).is_err());
    // Corrupt compressed cache record with a fixed-up CRC: open checks structure, decoding reports the codec error.
    let mut d = sample_nav();
    let r = &mut d.cache[0];
    let last = r.stored.len() - 1;
    r.stored[last] ^= 0xFF;
    r.crc = causeway_format::hash::crc32(&r.stored);
    let b = d.to_bytes();
    let v = NavView::open(&b).unwrap();
    assert!(v.cache_tile(TileKey { layer: 0, tx: 0, ty: 0 }).unwrap().is_err());
    // HPA0: an edge to a vertex past the class's entrances, unsorted edges, an owner offset on a portal.
    let mut d = sample_nav();
    d.hpa.edges[1].to = 4;
    assert!(matches!(NavView::open(&d.to_bytes()), Err(FormatError::Malformed { .. })));
    let mut d = sample_nav();
    d.hpa.edges.swap(0, 1);
    assert!(matches!(NavView::open(&d.to_bytes()), Err(FormatError::Malformed { .. })));
    let mut d = sample_nav();
    d.hpa.entrances[0].owner_dx = 1;
    assert!(matches!(NavView::open(&d.to_bytes()), Err(FormatError::Malformed { .. })));
    // PTIL: an entry past the cache records, entries not ascending, a part count that does not match PART.
    for pt in [
        PartTiles::from_lists(&[vec![0, 2], vec![]], 2),
        PartTiles::from_lists(&[vec![1, 0], vec![]], 2),
        PartTiles::from_lists(&[vec![0]], 2),
        PartTiles::from_lists(&[vec![0], vec![]], 3),
    ] {
        let d = NavData { part_tiles: pt, ..sample_nav() };
        assert!(matches!(NavView::open(&d.to_bytes()), Err(FormatError::Malformed { .. })));
    }
    // BRCH: a part past PART's parts, an axis other than 0 / 1, unsorted parts.
    let r = sample_nav().breach[0];
    for b in [
        vec![BreachRecord { part: 2, ..r }],
        vec![BreachRecord { axis: 2, ..r }],
        vec![BreachRecord { part: 1, ..r }, r],
    ] {
        let d = NavData { breach: b, ..sample_nav() };
        assert!(matches!(NavView::open(&d.to_bytes()), Err(FormatError::Malformed { .. })));
    }
    let v = sample_nav().to_bytes();
    assert_eq!(NavView::open(&v).unwrap().breach.to_vec(), sample_nav().breach);
}

#[test]
fn part_tiles_round_trip_and_are_optional() {
    let d = sample_nav();
    let b = d.to_bytes();
    let v = NavView::open(&b).unwrap();
    let pt = v.part_tiles.unwrap();
    assert_eq!(pt.of(0).collect::<Vec<_>>(), vec![0, 1]);
    assert_eq!(pt.of(1).count(), 0);
    assert_eq!(pt.of(7).count(), 0);
    assert_eq!(pt.to_owned_index(), d.part_tiles);
    let d = NavData { part_tiles: PartTiles::default(), ..sample_nav() };
    let v = NavView::open(&{ d.to_bytes() }).unwrap().part_tiles.is_none();
    assert!(v);
}

#[test]
fn cache_payload_v2_round_trips_and_v1_is_still_read() {
    let t = cache_tile(3, -2);
    let enc = t.encode();
    let mut want = t.clone();
    want.header.span_count = t.spans.len() as u32;
    want.header.overflow_count = t.overflow.len() as u32;
    assert_eq!(spancodec::decode(&enc).unwrap(), want);
    // Every truncation and every single-byte change is refused or decodes to different spans; never a panic.
    for n in 0..enc.len() {
        assert!(spancodec::decode(&enc[..n]).is_err(), "truncated to {n}");
    }
    for i in 0..enc.len() {
        for x in [1u8, 0x80, 0xFF] {
            let mut e = enc.clone();
            e[i] ^= x;
            if let Ok(d) = spancodec::decode(&e) {
                assert_ne!(d, want, "byte {i} ^ {x:#x} decodes to the same tile");
            }
        }
    }
    // A version 1 record still opens and decodes to the same tile.
    let v1 = OwnedTileRecord::encode(
        TileKey { layer: 0, tx: 3, ty: -2 },
        nav::CACHE_TILE_VERSION_1,
        0,
        &t.encode_v1(),
        causeway_format::tiles::CODEC_LZ,
    );
    let d = NavData { cache: vec![v1], part_tiles: PartTiles::default(), ..sample_nav() };
    let b = d.to_bytes();
    let v = NavView::open(&b).unwrap();
    assert_eq!(v.cache_tile(TileKey { layer: 0, tx: 3, ty: -2 }).unwrap().unwrap(), want);
    // A random-looking tile (tall columns, parts, later states) round-trips too.
    let mut r = cache_tile(0, 0);
    let mut seed = 12345u32;
    let mut next = move || {
        seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12_345);
        seed >> 8
    };
    r.columns = vec![0];
    r.spans.clear();
    for _ in 0..30 {
        let mut top = 0u16;
        for _ in 0..next() % 6 {
            let smin = top + (next() % 50) as u16;
            let smax = smin + (next() % 40) as u16;
            let part = if next() % 3 == 0 { (next() % 9) as u16 } else { 0xFFFF };
            let state = if part != 0xFFFF { (next() % 3) as u8 } else { 0 };
            r.spans.push(CacheSpan {
                smin,
                smax,
                part,
                state,
                area: (next() % 3) as u8 | if state > 0 { 0x80 } else { 0 },
            });
            top = smax;
        }
        r.columns.push(r.spans.len() as u32);
    }
    let back = spancodec::decode(&r.encode()).unwrap();
    assert_eq!((back.columns, back.spans), (r.columns, r.spans));
}

#[test]
fn hpa_chunk_round_trips_and_is_optional() {
    let d = sample_nav();
    let b = d.to_bytes();
    let v = NavView::open(&b).unwrap();
    assert_eq!(v.hpa.unwrap().to_owned_data(), d.hpa);
    assert_eq!(v.container.header.minor, nav::MINOR);
    // Without an abstract graph the chunk is not written at all.
    let d = NavData { hpa: HpaData::default(), ..sample_nav() };
    let b = d.to_bytes();
    let v = NavView::open(&b).unwrap();
    assert!(v.hpa.is_none());
    assert!(v.container.chunk(causeway_format::hpa::HPA0).is_none());
}

#[test]
fn tact_chunk_round_trips_and_is_optional() {
    let d = sample_nav();
    let b = d.to_bytes();
    let v = NavView::open(&b).unwrap();
    let t = v.tact.unwrap();
    assert_eq!(t.to_owned_data(), d.tact);
    assert_eq!(vis_entries(&t.vis[..1]).collect::<Vec<_>>(), vec![(1, 7)]);
    assert_eq!(vis_entries(&t.vis[1..]).collect::<Vec<_>>(), vec![(0, 7)]);
    let blk = t.block(0, 0).unwrap().unwrap();
    assert_eq!(blk.column(0, 0).len(), 2);
    assert!(t.block(1, 0).is_none());
    // Without a tactical layer the chunk is not written at all.
    let d = NavData { tact: TactData::default(), ..sample_nav() };
    let v2 = d.to_bytes();
    let v = NavView::open(&v2).unwrap();
    assert!(v.tact.is_none());
    assert!(v.container.chunk(causeway_format::tact::TACT).is_none());
}

#[test]
fn water_chunk_round_trips_and_is_optional() {
    // Without water the chunk is not written at all.
    let b0 = sample_nav().to_bytes();
    let v = NavView::open(&b0).unwrap();
    assert!(v.water.is_none());
    assert!(v.container.chunk(WATR).is_none());
    let water = WaterData {
        classes: vec![WaterClass {
            class: 1,
            layer: 1,
            draft_mm: 500,
            above_mm: 2000,
            shallow_mm: 1000,
            radius_mm: 2500,
            link_first: 0,
            link_count: 1,
            polys: 7,
        }],
        bodies: vec![WaterLevel {
            body: 0,
            surface_mm: 1500,
            min_mm: [-1000, -2000],
            max_mm: [9000, 8000],
            ..Default::default()
        }],
        links: vec![WaterLink {
            kind: XL_DOCK,
            flags: XL_BOARD,
            seat: 0xFF,
            boat_class: 1,
            foot_class: 0,
            site: 4,
            body: 0,
            water: [1000, 2000, 1500],
            yaw_mrad: 1571,
            land: [1000, 500, 1900],
            radius_mm: 4000,
            ..Default::default()
        }],
    };
    let d = NavData { water: water.clone(), ..sample_nav() };
    let b = d.to_bytes();
    let v = NavView::open(&b).unwrap();
    let w = v.water.unwrap();
    assert_eq!(w.to_owned_data(), water);
    assert_eq!(w.class(1).unwrap().draft_mm, 500);
    assert_eq!(w.links_of(1).len(), 1);
    assert!(w.class(0).is_none());
    // Any chunk combination reads: this file has TACT and WATR together.
    assert!(v.tact.is_some());
    assert_eq!(v.to_owned_data().to_bytes(), b);
}

#[test]
fn unknown_chunks_are_skipped_and_kept() {
    let a = sample_nav().to_bytes();
    let c = Container::parse(&a, nav::MAGIC, nav::MAJOR).unwrap();
    let mut w = ContainerWriter::from_container(&c);
    w.add(ChunkId(*b"XLNK"), 3, 7, vec![1, 2, 3, 4, 5]);
    let b = w.finish();
    let v = NavView::open(&b).unwrap();
    assert_eq!(v.tiles.len(), 3);
    assert_eq!(v.container.chunk(ChunkId(*b"XLNK")).unwrap().data, &[1, 2, 3, 4, 5]);
    // A verbatim copy keeps it; the typed copy drops it.
    assert_eq!(ContainerWriter::from_container(&v.container).finish(), b);
    assert_eq!(v.to_owned_data().to_bytes(), a);
}

#[test]
fn versions_major_refused_minor_accepted() {
    let a = sample_nav().to_bytes();
    let c = Container::parse(&a, nav::MAGIC, nav::MAJOR).unwrap();
    let copy = |maj: u16, min: u16| {
        let mut w = ContainerWriter::new(nav::MAGIC, maj, min, c.header.source_hash);
        for ch in &c.chunks {
            w.add(ch.id, ch.major, ch.minor, ch.data.to_vec());
        }
        w.finish()
    };
    assert_eq!(NavView::open(&copy(2, 0)).unwrap_err(), FormatError::MajorVersion { found: 2, supported: 1 });
    assert_eq!(NavView::open(&copy(0, 9)).unwrap_err(), FormatError::MajorVersion { found: 0, supported: 1 });
    assert_eq!(NavView::open(&copy(1, 5)).unwrap().container.header.minor, 5);
    // A known chunk with a newer major is refused; a newer minor is read.
    let mut w = ContainerWriter::from_container(&c);
    let tiles = c.chunk(nav::TILE).unwrap().data.to_vec();
    w.set(nav::TILE, 2, 0, tiles.clone());
    assert!(matches!(NavView::open(&w.finish()), Err(FormatError::ChunkVersion { .. })));
    w.set(nav::TILE, 1, 4, tiles);
    assert!(NavView::open(&w.finish()).is_ok());
    // A scene is not a nav file.
    assert!(matches!(NavView::open(&sample_scene().to_bytes()), Err(FormatError::BadMagic { .. })));
    assert!(matches!(SceneView::open(&a), Err(FormatError::BadMagic { .. })));
    let _ = scene::MAJOR;
}

#[test]
fn debug_exports_are_deterministic() {
    let a = sample_nav().to_bytes();
    let v = NavView::open(&a).unwrap();
    let j = nav_to_json(&v, true);
    assert_eq!(j, nav_to_json(&NavView::open(&a).unwrap(), true));
    assert!(j.contains("\"magic\": \"CWNV\""));
    assert!(j.contains("\"kind\": \"ladder\""));
    let o = nav_to_obj(&v, true);
    assert!(o.lines().filter(|l| l.starts_with("f ")).count() >= 6);
    let s = sample_scene().to_bytes();
    let sv = SceneView::open(&s).unwrap();
    assert!(scene_to_json(&sv).contains("\"kind\": \"destructible\""));
    // 2 piece triangles + 2 heightfield quads, one touching the hole -> 2 + 1 * 2 faces.
    assert_eq!(scene_to_obj(&sv).lines().filter(|l| l.starts_with("f ")).count(), 4);
}
