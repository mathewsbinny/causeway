//! The `AIRF` chunk (round CW8): round trips, canonical bytes, refusals of malformed contents, the parachute link
//! kind kept out of navmesh tiles.

use causeway_format::air::{
    AIRF, AirClassRec, AirData, AirDrop, AirLane, AirSpot, AirTile, AirTileHeader, AirView, LANE_CLEAR, LANE_TAKEOFF,
    SPOT_OPEN,
};
use causeway_format::common::{AgentClass, Domain};
use causeway_format::container::{Container, ContainerWriter, FormatError};
use causeway_format::nav::{self, LinkKind, NavData, NavTile, NavTileHeader, NavView, OffMeshLink};

fn classes() -> Vec<AgentClass> {
    let c = |id: u16, d: Domain, cell: u32| AgentClass {
        id,
        domain: d as u8,
        cell_mm: cell,
        cell_h_mm: 500,
        tile_cells: 4,
        layer: id,
        ..AgentClass::default()
    };
    vec![c(0, Domain::Foot, 200), c(4, Domain::RotaryWing, 2000), c(5, Domain::FixedWing, 4000)]
}

fn rec(class: u16, domain: Domain) -> AirClassRec {
    AirClassRec {
        class,
        layer: class,
        domain: domain as u8,
        tile_cells: 4,
        cell_mm: 2000,
        quantum_mm: 100,
        origin_mm: [0, 0, -1000],
        tx0: -1,
        ty0: 0,
        tiles_x: 3,
        tiles_y: 2,
        clear_r_mm: 10_000,
        clear_v_mm: 5_000,
        empty_floor: 60,
        ceiling_mm: 300_000,
        ..AirClassRec::default()
    }
}

fn tile(class: u16, tx: i32, ty: i32) -> AirTile {
    AirTile {
        header: AirTileHeader { class, tx, ty, cells: 4, ..AirTileHeader::default() },
        top: (0..16).map(|k| k as u16 * 3).collect(),
        floor: (0..16).map(|k| 60 + k as u16).collect(),
        flags: (0..16).map(|k| (k % 3) as u8).collect(),
    }
}

fn air() -> AirData {
    AirData {
        classes: vec![rec(4, Domain::RotaryWing), rec(5, Domain::FixedWing)],
        spots: vec![AirSpot {
            kind: SPOT_OPEN,
            class: 4,
            id: 0,
            pos: [1, 2, 3],
            radius_mm: 15_000,
            ..AirSpot::default()
        }],
        lanes: vec![AirLane {
            kind: LANE_TAKEOFF,
            flags: LANE_CLEAR,
            team: 1,
            class: 5,
            site: 7,
            start: [0, 0, 0],
            end: [120_000, 0, 0],
            outer: [420_000, 0, 60_000],
            ..AirLane::default()
        }],
        drops: vec![AirDrop {
            class: 4,
            id: 3,
            ground: [5, 6, 7],
            radius_mm: 30_000,
            exit_agl_mm: 30_000,
            ..AirDrop::default()
        }],
        tiles: vec![tile(4, 1, 1).to_record(4, 0), tile(4, -1, 0).to_record(4, 0), tile(5, 0, 0).to_record(5, 0)],
    }
}

fn nav(a: AirData) -> Vec<u8> {
    NavData { classes: classes(), air: a, ..NavData::default() }.to_bytes()
}

#[test]
fn round_trip_is_byte_identical() {
    let b = nav(air());
    let v = NavView::open(&b).unwrap();
    let a = v.air.unwrap();
    assert_eq!(a.classes.len(), 2);
    assert_eq!(a.tiles.len(), 3);
    let t = a.tile(4, -1, 0).unwrap();
    assert_eq!(t.top.get(5), Some(15));
    assert_eq!(t.floor.get(15), Some(75));
    assert_eq!(t.flags.get(4), Some(1));
    assert!(a.tile(4, 0, 0).is_none());
    assert_eq!(v.to_owned_data().to_bytes(), b);
    assert_eq!(v.container.header.minor, nav::MINOR_AIR);
    assert_eq!(nav(air()), b, "deterministic");
    // The chunk sits before META and its payload is 16-byte aligned.
    let c = v.container.chunk(AIRF).unwrap();
    assert_eq!(c.offset % 16, 0);
    // An empty air layer writes no chunk.
    let e = nav(AirData::default());
    assert!(NavView::open(&e).unwrap().air.is_none());
    assert_eq!(NavView::open(&e).unwrap().container.header.minor, nav::MINOR);
}

fn refused(a: AirData) -> FormatError {
    NavView::open(&nav(a)).unwrap_err()
}

#[test]
fn malformed_contents_are_refused() {
    let mut a = air();
    a.classes.swap(0, 1);
    assert!(matches!(refused(a), FormatError::Malformed { .. }));
    let mut a = air();
    a.spots[0].class = 9;
    refused(a);
    let mut a = air();
    a.lanes[0].kind = 9;
    refused(a);
    let mut a = air();
    a.drops[0].reserved = 1;
    refused(a);
    let mut a = air();
    a.classes[0].quantum_mm = 0;
    refused(a);
    // A tile outside its class's tile range, of the wrong size or naming another class.
    let mut a = air();
    a.tiles[0] = tile(4, 2, 0).to_record(4, 0);
    refused(a);
    let mut a = air();
    let mut t = tile(4, 1, 1);
    t.header.class = 5;
    a.tiles[0] = t.to_record(4, 0);
    refused(a);
    let mut a = air();
    a.tiles.push(tile(4, 0, 0).to_record(7, 0));
    refused(a);
    // An air class not in CLAS (or of another domain there).
    let mut a = air();
    a.classes[1].domain = Domain::RotaryWing as u8;
    refused(a);
}

#[test]
fn truncated_or_padded_payloads_are_refused() {
    let b = nav(air());
    let c = Container::parse(&b, nav::MAGIC, nav::MAJOR).unwrap();
    let payload = c.chunk(AIRF).unwrap().data.to_vec();
    for cut in [payload.len() - 16, 20, 0] {
        let mut w = ContainerWriter::from_container(&c);
        w.set(AIRF, 1, 0, payload[..cut].to_vec());
        assert!(NavView::open(&w.finish()).is_err(), "cut {cut}");
    }
    let mut w = ContainerWriter::from_container(&c);
    let mut longer = payload.clone();
    longer.extend_from_slice(&[0; 16]);
    w.set(AIRF, 1, 0, longer);
    assert!(NavView::open(&w.finish()).is_err());
    // A newer chunk major is refused.
    let mut w = ContainerWriter::from_container(&c);
    w.set(AIRF, 2, 0, payload.clone());
    assert!(matches!(NavView::open(&w.finish()), Err(FormatError::ChunkVersion { .. })));
    let chunk = c.chunk(AIRF).unwrap();
    let v = AirView::parse(chunk).unwrap();
    assert_eq!(v.to_owned_data().encode(), air().encode());
}

#[test]
fn parachute_is_a_link_kind_but_not_in_tiles() {
    assert_eq!(LinkKind::from_u8(6), Some(LinkKind::Parachute));
    assert_eq!(LinkKind::Parachute.name(), "parachute");
    let link = |kind: LinkKind| NavTile {
        header: NavTileHeader::default(),
        links: vec![OffMeshLink { kind: kind as u8, ..OffMeshLink::default() }],
        ..NavTile::default()
    };
    let file =
        |t: NavTile| NavData { classes: classes(), tiles: vec![t.to_record(0)], ..NavData::default() }.to_bytes();
    assert!(NavView::open(&file(link(LinkKind::Drop))).is_ok());
    assert!(NavView::open(&file(link(LinkKind::Parachute))).is_err());
}
