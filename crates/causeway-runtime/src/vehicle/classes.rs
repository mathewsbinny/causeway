//! Vehicle kinds and vehicle classes.
//!
//! **Kinds** are the user's BF1943 `rsnvhybrid.KINDS` table, unchanged: the lattice and its motion primitives
//! (turning radius, lattice pitch, headings, the body's reach beyond its clearance disc, the reverse cost factor in
//! 1/256, the direction switch cost in 1/16 m, the pivot-turn cost of tracked vehicles).
//!
//! **Vehicle specs** put a kind together with BFBC2 data where DICE's blueprints have it (round CW6 read them from
//! the prepared levels' `Objects/Vehicles/Land/*.xml`, PC build): the body's reach from the wheel layout
//! (`WheelComponentData.Transform` spans plus the wheel radius: a lower bound of the body length), the slope grip
//! band (`WheelConfigData.SlopeGripMinAngle` / `SlopeGripMaxAngle`) and the masses in the docs.
//!
//! Round CW-RE2 read how BFBC2Game.exe (PC build 795745) turns those fields into motion (addresses only):
//! - **[D] steering**: a wheel with `SteeringType` 1 is turned by `pi x yaw input x S(|v| km/h)` radians, S the
//!   `WheelConfigData.SteeringSensitivity` table (linear between its points, clamped to +-0.5, 1 if empty; 0xAE34D0,
//!   0xAE62D0, the wheel's steer setter 0xAD5210 / 0xACD7F0). The unit is half-turns: HMMWV 0.25 = 45 deg. With the
//!   wheelbase from the wheel transforms, the kinematic radius of the vehicle's centre is
//!   `hypot(L / tan(steer), L / 2)`, taken at 10 km/h (manoeuvring speed). Tyre slip only widens it.
//! - **[D] slope**: drive force x `(1 - clamp((slope - Min) / (Max - Min)))^SlopeGripExponent` (0xAE5620): zero at
//!   `SlopeGripMaxAngle` (exponent 1 on every MP vehicle), so `slope_min_factor` is 0.
//! - **tracked turning** is a torque, not a radius: it falls to zero at a yaw rate of `2 / TrackedTurnSpeedLimit`
//!   rad/s (0xAE63A0): a ceiling on `pivot_rate`, not the rate reached.
//! - **speeds**: the engine rpm follows the driven wheels (`|w| x 60 / 2 pi x gear x DiffGearRatio x
//!   TransmissionEfficiency`, 0xAEDFD0), is clamped to `RpmMax` (0xAD89A0) and the automatic gearbox keeps gear g up to
//!   `ForwardGearSpeeds[g - 1]` km/h (0xAE4E80). For the wheeled vehicles the torque left at `RpmMax` is 3-6 % of the
//!   peak, so the speed at `RpmMax` in the top gear bounds the top speed [D]; the top speed itself is a balance with
//!   rolling resistance and tyre forces that was not derived, so speeds, accelerations, braking and the lateral limit
//!   stay [E] (below the bounds) until CW13 measures them in game.
//!
//! [D]: DICE-derived (formula on DICE's data); [E]: estimate. docs/explanation/techniques.md 3.6.1 has the table with
//! sources.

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
    /// The minimum turning radius against speed [D]: (speed m/s, radius m of the vehicle's centre) points, speeds
    /// ascending, linear between them and flat past the last; empty: no speed dependence (tracked, boat, `car`).
    /// Sampled from DICE's `SteeringSensitivity` tables (`hypot(L / tan(pi S(v)), L / 2)`, the widest member of the
    /// class at each point); the speed profile keeps |curvature| <= 1 / r(v) (`max_speed_for_curvature`).
    pub turn_radius: &'static [(f64, f64)],
}

/// The jeep class's r(v): the widest of HMMWV / Vodnik / Cobra / CAV at each DICE table speed (km/h in comments).
/// 0-15 km/h Vodnik 0.2 (36 deg) on 3.12 m; 30-55 CAV 0.15; 58 CAV 0.144; 66 CAV 0.123; 68-75 CAV 0.12; 90 CAV 0.1.
const JEEP_TURN_RADIUS: [(f64, f64); 9] = [
    (0.0, 4.57),
    (4.167, 4.57),  // 15
    (8.333, 5.75),  // 30
    (15.278, 5.75), // 55
    (16.111, 6.06), // 58
    (18.333, 7.02), // 66
    (18.889, 7.31), // 68
    (20.833, 7.31), // 75
    (25.0, 8.86),   // 90
];

/// The quad's r(v) (1.69 m wheelbase): its table rises with speed, so it turns tighter when moving (0.1 at 0 km/h,
/// 0.131 at 5, 0.15 at 8, 0.157 at 10, 0.2 at 22-45, 0.18 at 50, 0.15 from 55).
const QUAD_TURN_RADIUS: [(f64, f64); 8] = [
    (0.0, 5.26),
    (1.389, 3.95),  // 5
    (2.222, 3.42),  // 8
    (2.778, 3.25),  // 10
    (6.111, 2.47),  // 22
    (12.5, 2.47),   // 45
    (13.889, 2.79), // 50
    (15.278, 3.42), // 55
];

impl VehicleSpec {
    /// The minimum turning radius at speed `v` (m/s) from `turn_radius`; 0 when the class has no table.
    pub fn turn_radius_at(&self, v: f64) -> f64 {
        let t = self.turn_radius;
        if t.is_empty() {
            return 0.0;
        }
        if v <= t[0].0 {
            return t[0].1;
        }
        for k in 1..t.len() {
            let (v1, r1) = t[k];
            if v <= v1 {
                let (v0, r0) = t[k - 1];
                return r0 + (v - v0) * (r1 - r0) / (v1 - v0);
            }
        }
        t[t.len() - 1].1
    }

    /// The highest speed in [0, `top`] at which a curvature `k` (1/m) can be driven, r(v) <= 1 / |k|; `top` when the
    /// class has no table or the curve is straight. A curve tighter than every r(v) gets the highest speed of the smallest
    /// radius (the lattice never asks for one: its radius is at least the low-speed minimum). Only + - * / are used.
    pub fn max_speed_for_curvature(&self, k: f64, top: f64) -> f64 {
        let t = self.turn_radius;
        if t.is_empty() || k == 0.0 || top <= 0.0 {
            return top;
        }
        let r_need = 1.0 / k.abs();
        let last = t[t.len() - 1];
        if top >= last.0 && last.1 <= r_need {
            return top;
        }
        // Segments from the fastest down: the first feasible point found is the highest one.
        for i in (0..t.len() - 1).rev() {
            let (v0, r0) = t[i];
            if v0 > top {
                continue;
            }
            let hi = if t[i + 1].0 < top { t[i + 1].0 } else { top };
            let r_hi = self.turn_radius_at(hi);
            if r_hi <= r_need {
                return hi;
            }
            if r0 <= r_need {
                // r rises from r0 <= r_need to r_hi > r_need: the crossing.
                return v0 + (r_need - r0) * (hi - v0) / (r_hi - r0);
            }
        }
        // Nothing feasible: the highest speed of the smallest radius.
        let mut best = t[0];
        for &p in t {
            if p.1 <= best.1 {
                best = p;
            }
        }
        if best.0 < top { best.0 } else { top }
    }

    /// Light four-wheelers (HMMWV, Vodnik, Cobra, CAV; the `light_vehicle` class). Reach 0.8 m from DICE's wheel
    /// layout (HMMWV: wheels 3.67 m apart, radius 0.475 m: body >= 4.62 m, half 2.31 m beyond the 1.5 m disc);
    /// slope grip 20-35 deg (DICE), drive force zero at 35 deg [D].
    ///
    /// Lattice radius 4.6 m [D]: the class's low-speed minimum (0-15 km/h), centre of the vehicle (front wheels'
    /// `SteeringSensitivity` x pi, wheelbase from the wheel transforms): Vodnik 0.2 = 36 deg on 3.12 m: 4.57 m;
    /// Cobra 0.25 on 3.84 m: 4.29 m; CAV 0.2 on 2.84 m: 4.16 m; HMMWV 0.25 on 3.67 m: 4.10 m. Faster, r(v) widens
    /// to 5.75 m at 30 km/h and 8.86 m at 90 km/h (`JEEP_TURN_RADIUS`): the speed profile slows for tight curves.
    ///
    /// Speeds [E], below DICE's bounds [D]: forward <= 46.8 m/s (HMMWV at `RpmMax` 5000 in gear 4, 1.4 x 3.8,
    /// wheel 0.475 m; Vodnik / Cobra 54.1, CAV 49.0), reverse <= 10.9 m/s (HMMWV, reverse gear 1: -6).
    pub const JEEP: Self = Self {
        name: "jeep",
        kind: KindSpec { radius: 4.6, reach: 0.8, ..KindSpec::CAR },
        v_max: 15.0,
        v_reverse: 6.0,
        accel: 4.0,
        decel: 7.0,
        lateral: 5.0,
        slope_full_deg: 20.0,
        slope_zero_deg: 35.0,
        slope_min_factor: 0.0,
        pivot_rate: 0.0,
        turn_radius: &JEEP_TURN_RADIUS,
    };
    /// The quad bike (`light_vehicle` class). Its body (wheels 1.69 m apart, radius 0.32 m: >= 2.33 m long) fits
    /// in the 1.5 m disc, so reach 0; slope grip 20-45 deg (DICE), drive force zero at 45 deg [D].
    ///
    /// Lattice radius 3.3 m [D]: `SteeringSensitivity` rises with speed (0.1 at 0, 0.15 at 8, 0.2 at 22 km/h), so the
    /// quad's smallest radius (2.47 m) needs 22-45 km/h, where the lateral limit forbids it; the lattice uses r(10
    /// km/h): 0.157 = 28.3 deg on the 1.69 m wheelbase, 3.25 m at the centre, drivable from about 9.5 km/h to 54
    /// km/h (`QUAD_TURN_RADIUS`); above 54 km/h the profile slows it. Speeds [E], below DICE's bounds [D]:
    /// forward <= 33.5 m/s (`RpmMax` 5000, gear 3 2.0 x 2.5, wheel 0.32 m), reverse <= 11.2 m/s.
    pub const QUAD: Self = Self {
        name: "quad",
        kind: KindSpec { radius: 3.3, reach: 0.0, ..KindSpec::CAR },
        v_max: 18.0,
        v_reverse: 5.0,
        accel: 5.0,
        decel: 8.0,
        lateral: 6.0,
        slope_full_deg: 20.0,
        slope_zero_deg: 45.0,
        slope_min_factor: 0.0,
        pivot_rate: 0.0,
        turn_radius: &QUAD_TURN_RADIUS,
    };
    /// Main battle tanks (M1A2, T-90; the `heavy_vehicle` class, DICE's 2.5 m Kynapse radius). Reach 1.6 m from
    /// DICE's track wheels (M1A2: 7.30 m between the end wheels, radius 0.48 m: >= 8.26 m long, half 4.13 m beyond
    /// the 2.5 m disc; T-90 1.36 m); slope grip 30-45 deg (DICE), drive force zero at 45 deg [D]; pivot turns.
    ///
    /// Pivot rate 0.6 rad/s [E], under DICE's turn-torque ceiling [D] `2 / TrackedTurnSpeedLimit`: M1A2 1.21, T-90
    /// 1.00 rad/s. Speeds [E]: the speed at `RpmMax` (1600, gear 2 1.4 x 4.88 x 0.75, wheel 0.48 m: M1A2 15.7, T-90
    /// 15.5 m/s) is no bound here, 54-56 % of the peak torque is left there.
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
        slope_min_factor: 0.0,
        pivot_rate: 0.6,
        turn_radius: &[],
    };
    /// Tracked APCs (M3A3 Bradley, BMD-3, AA BMD-3; `heavy_vehicle`). Reach 0.8 m from DICE's track wheels (M3A3:
    /// 5.73 m between the end wheels, radius 0.4 m: >= 6.53 m long; BMD-3 0.43 m); slope grip 30-45 deg (DICE),
    /// drive force zero at 45 deg [D]. Pivot rate 0.7 rad/s [E], under DICE's ceiling [D] (M3A3 1.00, BMD-3 1.11
    /// rad/s); speeds [E] (speed at `RpmMax`: M3A3 17.0, BMD-3 16.1 m/s, no bound).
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
        slope_min_factor: 0.0,
        pivot_rate: 0.7,
        turn_radius: &[],
    };
    /// rsnvhybrid's car unchanged (radius 4.5 m, reach 0.6 m), with the jeep's dynamics but no r(v) table.
    pub const CAR: Self = Self { name: "car", kind: KindSpec::CAR, turn_radius: &[], ..Self::JEEP };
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
        turn_radius: &[],
    };

    /// BFBC2's patrol boat (RHIB, `Objects/Vehicles/Sea/Pbl`; the `boat` class, round CW7) on rsnvhybrid's boat
    /// lattice. DICE's data (prepared levels, `Pbl.xml`): the ten `VehicleExitPointComponentData` points lie at
    /// +-4.4..4.5 m along the hull and +-2.5 m across, so the hull reaches about 4.5 m from its centre: reach 2.0 m
    /// beyond the suite's 2.5 m class radius [O]. CW-RE2: the water jet's `MaxVelocity` is 0 (no cap) and the
    /// gearbox holds ratios (5.0 / 3.2 / 2.3, reverse -3.2), so DICE gives no top speed: 25 m/s forward and 5.5 m/s
    /// reverse are [E] (the PWC's capped jet, 80 km/h = 22.2 m/s, is the only DICE boat speed). Steering is a turnable
    /// jet nozzle (yaw input x -45 deg) plus the hull's `NonEngineSteer` 45 between 45 and 70 km/h; no turning radius
    /// derives from it, so rsnvhybrid's 8 m stays [E] and there is no r(v) table. Acceleration, braking and lateral
    /// limits [E] (CW13 tunes them live).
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
        turn_radius: &[],
    };

    /// Every preset.
    pub const ALL: [Self; 7] = [Self::JEEP, Self::QUAD, Self::TANK, Self::APC, Self::CAR, Self::BOAT, Self::RHIB];

    /// A preset by name.
    pub fn by_name(name: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|s| s.name == name)
    }
}
