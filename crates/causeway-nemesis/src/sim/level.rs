//! A baked level for the host and the twin (round SIM-2): [`RealLevel`] reads a `.cwnav` and the `.cwscene` beside
//! it; [`LevelTerrain`] answers nemesis-sim's `Terrain` queries over the level's foot mesh and tactical layer.
//!
//! Level bakes come from the game's data (EA-derived, tens of MB): they are never committed. Tests find them through
//! an environment variable and skip without it.

use std::path::{Path, PathBuf};

use causeway_format::scene::{SceneView, SeedKind, SiteKind};
use causeway_format::{AgentClass, Domain, FormatError, NavView};
use causeway_runtime::multimodal::{SeatInfo, SeatRole};
use causeway_runtime::tact::Tactical;
use causeway_runtime::{AgentClassId, World};
use nemesis_ai::ConcealmentGrid;
use nemesis_proto::{Aabb, Vec3};

use super::Arena;
use crate::concealment::{ConcFrame, concealment_grid};
use crate::{BridgeOptions, CausewayNav};

/// Why a level could not be opened.
#[derive(Debug)]
pub enum LevelError {
    /// A file could not be read.
    Io(PathBuf, std::io::Error),
    /// A file is not a valid `.cwnav` / `.cwscene` (which, the error).
    Format(&'static str, FormatError),
    /// The bake is stale ([`stale_bake`]'s reason).
    Stale(String),
    /// The bake has no foot class.
    NoFootClass,
}

impl std::fmt::Display for LevelError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(p, e) => write!(f, "{}: {e}", p.display()),
            Self::Format(which, e) => write!(f, "{which}: {e:?}"),
            Self::Stale(why) => f.write_str(why),
            Self::NoFootClass => f.write_str("the bake has no foot class"),
        }
    }
}

impl std::error::Error for LevelError {}

/// Why a bake is stale, if it is: no concealment layer (`CONC`; every bake since `.cwnav` 1.6 writes one, so its
/// absence means the bake predates it, the BFBC2 host's rule since round CONC-ALL), or, given the scene, a
/// `.cwscene` other than the one it was baked from (the bake's `META` `scene_hash`).
pub fn stale_bake(nav: &[u8], scene: Option<&[u8]>) -> Option<String> {
    let v = match NavView::open(nav) {
        Ok(v) => v,
        Err(e) => return Some(format!("not a .cwnav: {e:?}")),
    };
    if v.conc.is_none() {
        return Some(format!(
            "stale bake (.cwnav {}.{} without the concealment layer CONC): bake it again",
            v.container.header.major, v.container.header.minor
        ));
    }
    if let Some(scene) = scene {
        let want = causeway_format::hash::hex(&causeway_format::hash::hash128(scene));
        if let Some((_, had)) = v.meta().into_iter().find(|(k, _)| k == "scene_hash")
            && !had.eq_ignore_ascii_case(&want)
        {
            return Some(format!("stale bake: baked from scene {had}, the .cwscene beside it is {want}"));
        }
    }
    None
}

/// The level's agent classes by domain (the lowest id of each).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LevelClasses {
    /// On foot.
    pub foot: AgentClassId,
    /// Ground vehicles.
    pub ground: Option<AgentClassId>,
    /// Boats.
    pub boat: Option<AgentClassId>,
    /// Helicopters.
    pub heli: Option<AgentClassId>,
    /// Aeroplanes.
    pub plane: Option<AgentClassId>,
}

impl LevelClasses {
    /// From a bake's class table; `None` without a foot class.
    pub fn of(classes: &[AgentClass]) -> Option<Self> {
        let of = |d: Domain| {
            classes.iter().filter(|c| Domain::from_u8(c.domain) == Some(d)).map(|c| AgentClassId(c.id)).min()
        };
        Some(Self {
            foot: of(Domain::Foot)?,
            ground: of(Domain::GroundVehicle),
            boat: of(Domain::Boat),
            heli: of(Domain::RotaryWing),
            plane: of(Domain::FixedWing),
        })
    }
}

/// A seed of the scene: a soldier or vehicle spawn, or an objective (bake frame).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LevelPoint {
    /// Seed id.
    pub id: u32,
    /// Team (0: neutral).
    pub team: u8,
    /// Position.
    pub pos: Vec3,
    /// Heading, radians.
    pub yaw: f32,
}

/// A transition site of the scene (bake frame): a vehicle spawner with its seats, a helipad, a dock, ...
#[derive(Clone, Debug, PartialEq)]
pub struct VehicleSite {
    /// Its kind.
    pub kind: SiteKind,
    /// Site id.
    pub id: u32,
    /// Team (0: neutral).
    pub team: u8,
    /// The vehicle's agent class (spawners), else 0.
    pub class: u16,
    /// Pose position.
    pub pos: Vec3,
    /// Heading, radians from +x towards +y.
    pub yaw: f32,
    /// Seats, relative to the pose with its yaw already applied (seat 0 drives).
    pub seats: Vec<SeatInfo>,
}

/// A baked level (see the module documentation). The `.cwnav` bytes live for the program (a host keeps a level
/// loaded; the bridge and the host borrow them `'static`).
pub struct RealLevel {
    /// The file stem (`mp_012gr`).
    pub name: String,
    /// The `.cwnav` bytes.
    pub nav: &'static [u8],
    /// Its classes.
    pub classes: LevelClasses,
    /// Soldier spawns.
    pub soldier_spawns: Vec<LevelPoint>,
    /// Vehicle spawns.
    pub vehicle_spawns: Vec<LevelPoint>,
    /// Objectives (flags, M-COMs).
    pub objectives: Vec<LevelPoint>,
    /// Vehicle spawners, helipads, docks, decks and airstrips.
    pub sites: Vec<VehicleSite>,
    /// The foot mesh's polygon centres' box, 2 m out (and 300 m up, for aircraft and drops).
    pub bounds: Aabb,
}

impl std::fmt::Debug for RealLevel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RealLevel")
            .field("name", &self.name)
            .field("nav_bytes", &self.nav.len())
            .field("classes", &self.classes)
            .field("soldier_spawns", &self.soldier_spawns.len())
            .field("objectives", &self.objectives.len())
            .field("sites", &self.sites.len())
            .field("bounds", &self.bounds)
            .finish_non_exhaustive()
    }
}

fn v(p: [f32; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

impl RealLevel {
    /// Opens `cwnav` and the `.cwscene` beside it; a stale bake ([`stale_bake`]) is refused. The `.cwnav` bytes are
    /// leaked (they live as long as the program, as in a game host).
    pub fn open(cwnav: &Path) -> Result<Self, LevelError> {
        let read = |p: &Path| std::fs::read(p).map_err(|e| LevelError::Io(p.to_path_buf(), e));
        let nav: &'static [u8] = Box::leak(read(cwnav)?.into_boxed_slice());
        let scene = read(&cwnav.with_extension("cwscene"))?;
        let name = cwnav.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        Self::from_bytes(name, nav, &scene)
    }

    /// A level from its bytes; a stale bake ([`stale_bake`]) is refused.
    pub fn from_bytes(name: impl Into<String>, nav: &'static [u8], scene: &[u8]) -> Result<Self, LevelError> {
        if let Some(why) = stale_bake(nav, Some(scene)) {
            return Err(LevelError::Stale(why));
        }
        let world = World::load(nav).map_err(|e| LevelError::Format(".cwnav", e))?;
        let all: Vec<AgentClass> = world.classes().iter().collect();
        let classes = LevelClasses::of(&all).ok_or(LevelError::NoFootClass)?;
        let s = SceneView::open(scene).map_err(|e| LevelError::Format(".cwscene", e))?;
        let (mut soldier_spawns, mut vehicle_spawns, mut objectives) = (Vec::new(), Vec::new(), Vec::new());
        for i in 0..s.seeds.len() {
            let Some(seed) = s.seeds.get(i) else { continue };
            let p = LevelPoint { id: seed.id, team: seed.team, pos: v(seed.pos), yaw: seed.yaw };
            match seed.kind {
                k if k == SeedKind::SoldierSpawn as u8 => soldier_spawns.push(p),
                k if k == SeedKind::VehicleSpawn as u8 => vehicle_spawns.push(p),
                k if k == SeedKind::Objective as u8 => objectives.push(p),
                _ => {}
            }
        }
        let mut sites = Vec::new();
        for i in 0..s.sites.len() {
            let Some(site) = s.sites.get(i) else { continue };
            let Some(kind) = SiteKind::from_u8(site.kind) else { continue };
            let seats = (0..site.seat_count)
                .filter_map(|k| s.seats.get((site.seat_first + k) as usize))
                .map(|st| SeatInfo {
                    index: st.seat,
                    role: if st.seat == 0 { SeatRole::Driver } else { SeatRole::Passenger },
                    entry: st.entry.map(f64::from),
                    exit: st.exit.map(f64::from),
                    radius: f64::from(st.radius).max(1.0),
                    occupant: None,
                    parachute: st.flags & causeway_format::scene::SEAT_PARACHUTE != 0,
                })
                .collect();
            sites.push(VehicleSite {
                kind,
                id: site.id,
                team: site.team,
                class: site.class,
                pos: v(site.pos),
                yaw: site.yaw,
                seats,
            });
        }
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        for p in world.polys(classes.foot) {
            if let Some(c) = world.poly_center(p) {
                for k in 0..3 {
                    lo[k] = lo[k].min(c[k]);
                    hi[k] = hi[k].max(c[k]);
                }
            }
        }
        if !lo[0].is_finite() {
            (lo, hi) = ([0.0; 3], [0.0; 3]);
        }
        let bounds = Aabb {
            min: Vec3::new(lo[0] - 2.0, lo[1] - 2.0, lo[2] - 2.0),
            max: Vec3::new(hi[0] + 2.0, hi[1] + 2.0, hi[2] + 300.0),
        };
        Ok(Self { name: name.into(), nav, classes, soldier_spawns, vehicle_spawns, objectives, sites, bounds })
    }

    /// Bridge options with the level's foot, ground and boat classes (the rest default).
    pub fn bridge_options(&self) -> BridgeOptions {
        BridgeOptions {
            foot: self.classes.foot,
            ground: self.classes.ground,
            boat: self.classes.boat,
            ..BridgeOptions::default()
        }
    }

    /// The level's navigation bridge for nemesis, with `opts` (start from [`Self::bridge_options`]).
    pub fn bridge(&self, opts: BridgeOptions) -> Result<CausewayNav, FormatError> {
        CausewayNav::new(self.nav, opts)
    }

    /// The kinematic host on the level (no tile rebuilds: give it one with [`Arena::with_rebuilder`]).
    pub fn arena(&self) -> Result<Arena, FormatError> {
        Arena::new(self.nav, self.classes.foot)
    }

    /// The level as nemesis-sim's `Terrain`, with its concealment in the bake's frame.
    pub fn terrain(&self) -> Result<LevelTerrain, FormatError> {
        LevelTerrain::new(self.nav, self.classes.foot)
    }

    /// The concealment layer as nemesis's grid in `frame`; `None` when the bake has none.
    pub fn concealment(&self, frame: ConcFrame) -> Result<Option<ConcealmentGrid>, FormatError> {
        concealment_grid(self.nav, frame)
    }
}

/// Every `.cwnav` under `dir` (one level of subfolders deep, as an install keeps them:
/// `levels/<level>/<level>.cwnav`), sorted by path.
pub fn find_levels(dir: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let is_nav = |p: &Path| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("cwnav"));
    let Ok(rd) = std::fs::read_dir(dir) else { return out };
    for e in rd.flatten() {
        let p = e.path();
        if p.is_dir() {
            if let Ok(sub) = std::fs::read_dir(&p) {
                out.extend(sub.flatten().map(|e| e.path()).filter(|q| is_nav(q)));
            }
        } else if is_nav(&p) {
            out.push(p);
        }
    }
    out.sort();
    out
}

/// A level as nemesis-sim's `Terrain` (round SIM-2), in the bake's frame:
///
/// - **ground**: the highest point of the foot mesh within 0.5 m in plan of `(x, y)` (a host that knows the height
///   it stands at asks [`LevelTerrain::ground_near`], which picks the floor nearest that height on many-storey
///   ground);
/// - **step**: the foot class's step height;
/// - **lines**: the bake's tactical visibility field (terrain, buildings, solid cover) when it has one, else
///   [`super::line_over_mesh`];
/// - **concealment**: the bake's `CONC` layer.
///
/// Static: destruction after loading is not seen (the [`Arena`] applies it to its own world).
pub struct LevelTerrain {
    world: World<'static>,
    tact: Option<Tactical<'static>>,
    foot: AgentClassId,
    max_step_m: f32,
    top_z: f32,
    conc: Option<ConcealmentGrid>,
}

impl std::fmt::Debug for LevelTerrain {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("LevelTerrain")
            .field("foot", &self.foot)
            .field("max_step_m", &self.max_step_m)
            .field("tactical", &self.tact.is_some())
            .field("concealment", &self.conc.is_some())
            .finish_non_exhaustive()
    }
}

impl LevelTerrain {
    /// The terrain of a `.cwnav` whose soldiers walk on `foot`.
    pub fn new(nav: &'static [u8], foot: AgentClassId) -> Result<Self, FormatError> {
        let world = World::load_without_hpa(nav)?;
        let tact = Tactical::load(&world);
        let max_step_m = world.class(foot).map_or(0.6, |c| c.step_mm as f32 / 1000.0);
        let mut top_z = 0.0f32;
        for p in world.polys(foot) {
            if let Some(c) = world.poly_center(p) {
                top_z = top_z.max(c[2]);
            }
        }
        let conc = concealment_grid(nav, ConcFrame::Causeway)?;
        Ok(Self { world, tact, foot, max_step_m, top_z: top_z + 50.0, conc })
    }

    /// The floor of the foot mesh at `(x, y)` nearest the height `z` (within 0.5 m in plan and 4 m in height).
    pub fn ground_near(&self, x: f32, y: f32, z: f32) -> Option<f32> {
        self.world.nearest_in(self.foot, [x, y, z], [0.5, 0.5, 4.0]).ok().map(|n| n.pos[2])
    }
}

impl nemesis_sim::Terrain for LevelTerrain {
    fn ground_z(&self, x: f32, y: f32) -> Option<f32> {
        let reach = self.top_z + 10_000.0;
        self.world.nearest_in(self.foot, [x, y, self.top_z], [0.5, 0.5, reach]).ok().map(|n| n.pos[2])
    }

    fn max_step_m(&self) -> f32 {
        self.max_step_m
    }

    fn line_clear(&self, from: Vec3, to: Vec3) -> bool {
        match &self.tact {
            Some(t) => t.visible(&self.world, [from.x, from.y, from.z], [to.x, to.y, to.z]),
            None => super::line_over_mesh(&self.world, self.foot, from, to),
        }
    }

    fn concealment(&self) -> Option<ConcealmentGrid> {
        self.conc.clone()
    }
}
