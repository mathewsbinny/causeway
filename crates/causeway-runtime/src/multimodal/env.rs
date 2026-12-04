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
use crate::{AgentClassId, World};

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
        Self { danger, heli_exposure: ModeExposure { danger, mode: Mode::Heli }, air: layers }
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
