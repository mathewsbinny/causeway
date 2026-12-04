//! Vehicle kinds and vehicle classes.
//!
//! **Kinds** are the user's BF1943 `rsnvhybrid.KINDS` table, unchanged: the lattice and its motion primitives
//! (turning radius, lattice pitch, headings, the body's reach beyond its clearance disc, the reverse cost factor in
//! 1/256, the direction switch cost in 1/16 m, the pivot-turn cost of tracked vehicles).
//!
//! **Vehicle specs** put a kind together with BFBC2 data where DICE's blueprints have it (round CW6 read them from
//! the prepared levels' `Objects/Vehicles/Land/*.xml`, PC build): the body's reach from the wheel layout
//! (`WheelComponentData.Transform` spans plus the wheel radius: a lower bound of the body length), the slope grip
//! band (`WheelConfigData.SlopeGripMinAngle` / `SlopeGripMaxAngle`) and the masses in the docs. Values marked [E] are
//! estimates: BFBC2's blueprints have no turning radius or top speed field (`WheelConfigData.SteeringSensitivity` is a
//! speed table of a unit not yet resolved, and the gearbox lists shift speeds, not top speeds), so the turning radius
//! stays rsnvhybrid's 4.5 m for every wheeled vehicle and the speeds / accelerations are estimates until CW14 measures
//! them in game. docs/03-techniques.md 3.6 has the table with sources.

/// How a vehicle turns.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DriveKind {
    /// Wheeled, steering on a minimum turning radius (`car` in rsnvhybrid).
    Car,
    /// Tracked: turns on the spot (pivot), no arcs (`tracked`).
    Tracked,
    /// A boat: a wide turning radius, a coarse lattice (`boat`; CW7's water layer uses it).
    Boat,
}

/// A kind's lattice and motion-primitive parameters (rsnvhybrid's `KINDS` entry).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KindSpec {
    /// Which kind.
    pub kind: DriveKind,
    /// Minimum turning radius, metres (0: turns only on the spot).
    pub radius: f64,
    /// Lattice pitch, metres.
    pub pitch: f64,
    /// Headings (16).
    pub headings: u16,
    /// The body's reach ahead of and behind its clearance disc, metres.
    pub reach: f64,
    /// Reverse cost factor, x / 256.
    pub reverse: u32,
    /// Direction switch cost, 1/16 m.
    pub switch: u32,
    /// Pivot turn cost per heading, 1/16 m (0: no pivot turns).
    pub pivot: u32,
    /// Whether the kind may reverse at all (false: forward-only search and Dubins shots).
    pub may_reverse: bool,
}

impl KindSpec {
    /// rsnvhybrid's `car`: radius 4.5 m, pitch 0.8 m, 16 headings, reach 0.6 m, reverse x2, switch 3 m.
    pub const CAR: Self = Self {
        kind: DriveKind::Car,
        radius: 4.5,
        pitch: 0.8,
        headings: 16,
        reach: 0.6,
        reverse: 512,
        switch: 48,
        pivot: 0,
        may_reverse: true,
    };
    /// rsnvhybrid's `tracked`: pivot turns (1.5 m per heading), straight steps, reach 1.2 m, reverse x1.5, switch 2 m.
    pub const TRACKED: Self = Self {
        kind: DriveKind::Tracked,
        radius: 0.0,
        pitch: 0.8,
        headings: 16,
        reach: 1.2,
        reverse: 384,
        switch: 32,
        pivot: 24,
        may_reverse: true,
    };
    /// rsnvhybrid's `boat`: radius 8 m, pitch 2 m, reach 2.2 m, reverse x3, switch 10 m.
    pub const BOAT: Self = Self {
        kind: DriveKind::Boat,
        radius: 8.0,
        pitch: 2.0,
        headings: 16,
        reach: 2.2,
        reverse: 768,
        switch: 160,
        pivot: 0,
        may_reverse: true,
    };

    /// The kind's spec by rsnav's numbering (`RSN_DRIVE_*`: 0 car, 1 tracked, 2 boat).
    pub fn of(kind: DriveKind) -> Self {
        match kind {
            DriveKind::Car => Self::CAR,
            DriveKind::Tracked => Self::TRACKED,
            DriveKind::Boat => Self::BOAT,
        }
    }
}

/// A vehicle class for planning: the lattice kind plus dynamics for the speed profile.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VehicleSpec {
    /// Name (`jeep`, `tank` ...).
    pub name: &'static str,
    /// Lattice and primitives.
    pub kind: KindSpec,
    /// Top speed forward, m/s [E].
    pub v_max: f64,
    /// Top speed in reverse, m/s [E].
    pub v_reverse: f64,
    /// Acceleration, m/s^2 [E].
    pub accel: f64,
    /// Braking deceleration, m/s^2 [E].
    pub decel: f64,
    /// Lateral acceleration limit in turns, m/s^2 [E] (v^2 / R <= this).
    pub lateral: f64,
    /// Slope (degrees) up to which the vehicle keeps full speed (DICE: `SlopeGripMinAngle`).
    pub slope_full_deg: f64,
    /// Slope (degrees) at which grip is gone (DICE: `SlopeGripMaxAngle`); speed falls to `slope_min_factor` there.
    pub slope_zero_deg: f64,
    /// Speed factor left at `slope_zero_deg` [E].
    pub slope_min_factor: f64,
    /// Turning in place, rad/s (tracked) [E]; 0 for wheeled.
    pub pivot_rate: f64,
}

impl VehicleSpec {
    /// Light four-wheelers (HMMWV, Vodnik, Cobra, CAV; the `light_vehicle` class). Reach 0.8 m from DICE's wheel
    /// layout (HMMWV: wheels 3.67 m apart, radius 0.475 m: body >= 4.62 m, half 2.31 m beyond the 1.5 m disc);
    /// slope grip 20-35 deg (DICE); turning radius rsnvhybrid's 4.5 m [E].
    pub const JEEP: Self = Self {
        name: "jeep",
        kind: KindSpec { reach: 0.8, ..KindSpec::CAR },
        v_max: 15.0,
        v_reverse: 6.0,
        accel: 4.0,
        decel: 7.0,
        lateral: 5.0,
        slope_full_deg: 20.0,
        slope_zero_deg: 35.0,
        slope_min_factor: 0.3,
        pivot_rate: 0.0,
    };
    /// The quad bike (`light_vehicle` class). Its body (wheels 1.69 m apart, radius 0.32 m: >= 2.33 m long) fits
    /// in the 1.5 m disc, so reach 0; slope grip 20-45 deg (DICE); turning radius rsnvhybrid's 4.5 m [E].
    pub const QUAD: Self = Self {
        name: "quad",
        kind: KindSpec { reach: 0.0, ..KindSpec::CAR },
        v_max: 18.0,
        v_reverse: 5.0,
        accel: 5.0,
        decel: 8.0,
        lateral: 6.0,
        slope_full_deg: 20.0,
        slope_zero_deg: 45.0,
        slope_min_factor: 0.3,
        pivot_rate: 0.0,
    };
    /// Main battle tanks (M1A2, T-90; the `heavy_vehicle` class, DICE's 2.5 m Kynapse radius). Reach 1.6 m from
    /// DICE's track wheels (M1A2: 7.30 m between the end wheels, radius 0.48 m: >= 8.26 m long, half 4.13 m beyond
    /// the 2.5 m disc; T-90 1.36 m); slope grip 30-45 deg (DICE); pivot turns.
    pub const TANK: Self = Self {
        name: "tank",
        kind: KindSpec { reach: 1.6, ..KindSpec::TRACKED },
        v_max: 10.0,
        v_reverse: 4.0,
        accel: 2.0,
        decel: 5.0,
        lateral: 3.0,
        slope_full_deg: 30.0,
        slope_zero_deg: 45.0,
        slope_min_factor: 0.3,
        pivot_rate: 0.6,
    };
    /// Tracked APCs (M3A3 Bradley, BMD-3; `heavy_vehicle`). Reach 0.8 m from DICE's track wheels (M3A3: 5.73 m
    /// between the end wheels, radius 0.4 m: >= 6.53 m long; BMD-3 0.43 m); slope grip 30-45 deg (DICE).
    pub const APC: Self = Self {
        name: "apc",
        kind: KindSpec { reach: 0.8, ..KindSpec::TRACKED },
        v_max: 12.0,
        v_reverse: 5.0,
        accel: 2.5,
        decel: 5.0,
        lateral: 3.5,
        slope_full_deg: 30.0,
        slope_zero_deg: 45.0,
        slope_min_factor: 0.3,
        pivot_rate: 0.7,
    };
    /// rsnvhybrid's car unchanged (reach 0.6 m), with the jeep's dynamics.
    pub const CAR: Self = Self { name: "car", kind: KindSpec::CAR, ..Self::JEEP };
    /// rsnvhybrid's boat unchanged (reach 2.2 m); dynamics [E]. BFBC2's patrol boat is [`Self::RHIB`].
    pub const BOAT: Self = Self {
        name: "boat",
        kind: KindSpec::BOAT,
        v_max: 15.0,
        v_reverse: 3.0,
        accel: 2.0,
        decel: 2.5,
        lateral: 3.0,
        slope_full_deg: 90.0,
        slope_zero_deg: 90.0,
        slope_min_factor: 1.0,
        pivot_rate: 0.0,
    };

    /// BFBC2's patrol boat (RHIB, `Objects/Vehicles/Sea/Pbl`; the `boat` class, round CW7) on rsnvhybrid's boat
    /// lattice. DICE's data (prepared levels, `Pbl.xml`): the ten `VehicleExitPointComponentData` points lie at
    /// +-4.4..4.5 m along the hull and +-2.5 m across, so the hull reaches about 4.5 m from its centre: reach 2.0 m
    /// beyond the suite's 2.5 m class radius [O]; `GearboxConfigData.ForwardGearSpeeds` 20 / 60 / 90 and
    /// `ReverseGearSpeeds` 20 (km/h [H], as BF1943's gear tables): 25 m/s forward, 5.5 m/s reverse; a water-jet
    /// engine (`JetEngineConfigData.IsWaterJetEngine`, `IsTurnable`) with no turning radius field, so rsnvhybrid's 8 m
    /// stays [E]; acceleration, braking and lateral limits [E].
    pub const RHIB: Self = Self {
        name: "rhib",
        kind: KindSpec { reach: 2.0, ..KindSpec::BOAT },
        v_max: 25.0,
        v_reverse: 5.5,
        accel: 3.0,
        decel: 4.0,
        lateral: 4.0,
        slope_full_deg: 90.0,
        slope_zero_deg: 90.0,
        slope_min_factor: 1.0,
        pivot_rate: 0.0,
    };

    /// Every preset.
    pub const ALL: [Self; 7] = [Self::JEEP, Self::QUAD, Self::TANK, Self::APC, Self::CAR, Self::BOAT, Self::RHIB];

    /// A preset by name.
    pub fn by_name(name: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|s| s.name == name)
    }
}
