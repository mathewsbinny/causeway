//! What the multimodal planner needs beside the world: the air classes' flight fields and planning layers, and the
//! danger model. The host builds them once per loaded world (the flight fields are read in place from the `.cwnav`
//! bytes, so they live as long as the bytes) and lends them to every plan:
//!
//! ```ignore
//! let air = AirSet::load(&world);
//! let env = MmEnv::new(&air, &danger);
//! let mut p = MmPlanner::new(&world, &env, &reservations, request)?;
//! let plan = loop { if let Some(r) = p.step(&world, 2000) { break r } };
//! ```

use causeway_format::{AgentClass, Domain};

use super::Mode;
use super::danger::{Danger, ModeExposure};
use crate::air::{AirField, HeliLayer, HeliSpec, PlaneLayer, PlaneSpec};
use crate::geom::P3;
use crate::{AgentClassId, World};

use std::cell::RefCell;
use std::collections::BTreeMap;

/// The flight fields of a world's air classes.
#[derive(Clone, Debug, Default)]
pub struct AirSet<'a> {
    /// (class record, field), in `CLAS` order.
    pub fields: Vec<(AgentClass, AirField<'a>)>,
}

impl<'a> AirSet<'a> {
    /// Every air class's field in the world's file (none without an `AIRF` chunk).
    pub fn load(world: &World<'a>) -> Self {
        let mut fields = Vec::new();
        for c in world.classes().iter() {
            let d = Domain::from_u8(c.domain);
            if matches!(d, Some(Domain::RotaryWing) | Some(Domain::FixedWing))
                && let Ok(f) = AirField::new(world.file(), c.id)
            {
                fields.push((c, f));
            }
        }
        Self { fields }
    }

    /// The field of a class.
    pub fn field(&self, class: AgentClassId) -> Option<&AirField<'a>> {
        self.fields.iter().find(|(c, _)| c.id == class.0).map(|(_, f)| f)
    }
}

/// One air class's planning layer.
#[derive(Clone, Debug)]
pub enum AirLayer<'e> {
    /// Helicopters.
    Heli(HeliLayer<'e, 'e>),
    /// Aeroplanes.
    Plane(PlaneLayer<'e, 'e>),
}

/// The planner's environment: air layers and the danger model.
pub struct MmEnv<'e> {
    /// The danger model.
    pub danger: &'e dyn Danger,
    /// The danger as a helicopter's exposure (for [`crate::air::HeliPlanner::with_exposure`]).
    pub heli_exposure: ModeExposure<'e>,
    /// (class, field, layer) per air class.
    pub air: Vec<(AgentClassId, &'e AirField<'e>, AirLayer<'e>)>,
    /// Island crossings found earlier on the same world (round BOT-PERF-1), if the host keeps them.
    pub crossings: Option<&'e CrossingCache>,
}

/// Crossing parameters as a key: foot class, start and goal islands, reach / drop / climb bits.
type CrossKey = (u16, u32, u32, [u64; 3]);

/// The crossing (or `None`: no crossing) per key.
type Crossings = BTreeMap<CrossKey, Option<(P3, P3)>>;

/// Island crossings already looked for (round BOT-PERF-1), per world epoch. The crossing between two islands is a
/// function of the world (its islands, polygons and water) and the crossing options, and the search for it scans
/// every polygon of the class: a host whose agents ask again and again from an island they cannot walk off (a stuck
/// bot on a deck or an islet) keeps one cache per world and lends it with [`MmEnv::with_crossings`]. A new world epoch
/// empties it (islands are renumbered).
#[derive(Debug, Default)]
pub struct CrossingCache {
    inner: RefCell<(u64, Crossings)>,
    hits: std::cell::Cell<u64>,
}

impl CrossingCache {
    /// An empty cache.
    pub fn new() -> Self {
        Self::default()
    }

    /// Crossings answered from the cache.
    pub fn hits(&self) -> u64 {
        self.hits.get()
    }

    pub(crate) fn get(
        &self,
        world: &World<'_>,
        foot: AgentClassId,
        from: u32,
        to: u32,
        o: &super::MmOptions,
        find: impl FnOnce() -> Option<(P3, P3)>,
    ) -> Option<(P3, P3)> {
        let key = (foot.0, from, to, [o.cross_reach.to_bits(), o.cross_drop.to_bits(), o.cross_climb.to_bits()]);
        {
            let mut g = self.inner.borrow_mut();
            if g.0 != world.epoch() {
                g.0 = world.epoch();
                g.1.clear();
            } else if let Some(&v) = g.1.get(&key) {
                self.hits.set(self.hits.get() + 1);
                return v;
            }
        }
        let v = find();
        self.inner.borrow_mut().1.insert(key, v);
        v
    }
}

impl std::fmt::Debug for MmEnv<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MmEnv").field("air_classes", &self.air.len()).finish_non_exhaustive()
    }
}

impl<'e> MmEnv<'e> {
    /// Layers for every field of `air` (helicopters with [`HeliSpec::default`], aeroplanes with the class's
    /// [`PlaneSpec::for_class`]) and the danger model.
    pub fn new(air: &'e AirSet<'e>, danger: &'e dyn Danger) -> Self {
        Self::with_specs(air, danger, HeliSpec::default(), None)
    }

    /// Like [`Self::new`] with a helicopter spec for the layers (block size, levels) and, optionally, one aeroplane
    /// spec for every fixed-wing class.
    pub fn with_specs(air: &'e AirSet<'e>, danger: &'e dyn Danger, heli: HeliSpec, plane: Option<PlaneSpec>) -> Self {
        let mut layers = Vec::new();
        for (class, f) in &air.fields {
            let layer = if class.domain == Domain::RotaryWing as u8 {
                AirLayer::Heli(HeliLayer::new(f, &heli))
            } else {
                AirLayer::Plane(PlaneLayer::new(f, plane.unwrap_or_else(|| PlaneSpec::for_class(class))))
            };
            layers.push((AgentClassId(class.id), f, layer));
        }
        Self { danger, heli_exposure: ModeExposure { danger, mode: Mode::Heli }, air: layers, crossings: None }
    }

    /// The same environment with a host's crossing cache (round BOT-PERF-1).
    #[must_use]
    pub fn with_crossings(mut self, crossings: &'e CrossingCache) -> Self {
        self.crossings = Some(crossings);
        self
    }

    /// The field of an air class.
    pub fn field(&self, class: AgentClassId) -> Option<&'e AirField<'e>> {
        self.air.iter().find(|(c, _, _)| *c == class).map(|(_, f, _)| *f)
    }

    /// The layer of an air class.
    pub fn layer(&self, class: AgentClassId) -> Option<&AirLayer<'e>> {
        self.air.iter().find(|(c, _, _)| *c == class).map(|(_, _, l)| l)
    }

    /// Any air field (for masking and parachute jumps: the first helicopter field, else the first field).
    pub fn any_field(&self) -> Option<&'e AirField<'e>> {
        self.air
            .iter()
            .find(|(_, _, l)| matches!(l, AirLayer::Heli(_)))
            .or_else(|| self.air.first())
            .map(|(_, f, _)| *f)
    }
}
