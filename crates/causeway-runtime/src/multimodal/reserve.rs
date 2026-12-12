//! Seat reservations (docs/explanation/techniques.md 3.8): `reserve(vehicle, seat, agent, until)`; a plan through a
//! seat another agent holds is not made, and deterministic arbitration decides who gets a contested seat.
//!
//! - Every seat is exclusive (the driver's or pilot's, gunners', passengers'); an agent holds at most one seat: a new
//!   reservation releases its others.
//! - **Arbitration:** the earliest request wins, then the lower agent id, whatever order the host files the requests
//!   in: a request in the same millisecond from a lower id takes the seat from the holder, which is told through
//!   [`Reservations::take_lost`] (and its [`Token`] stops holding).
//! - **Deadlines:** a reservation lapses at its deadline (the claimant's ETA plus slack, [`super::SeatClaim`]); the
//!   seat is then free. [`Reservations::expire`] reports the lapsed ones as lost.
//! - **Occupancy:** when the host reports a seat occupied ([`Reservations::occupied`]), the occupant's reservation
//!   is fulfilled and dropped; anyone else holding it loses it.
//!
//! A passenger plan waits for a driver: the planner reads the driver's seat's holder and its ETA here.

use std::collections::BTreeMap;

/// A held reservation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Claim {
    /// Who holds it.
    pub agent: u32,
    /// When it was first requested, host milliseconds (arbitration).
    pub requested_ms: u64,
    /// When it lapses, host milliseconds.
    pub deadline_ms: u64,
    /// When the holder expects to be in the seat, host milliseconds.
    pub eta_ms: u64,
    /// Serial number (a [`Token`] holds while the claim with its serial does).
    pub serial: u64,
}

/// Proof of a reservation, kept with a plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Token {
    /// Vehicle.
    pub vehicle: u32,
    /// Seat.
    pub seat: u8,
    /// Agent.
    pub agent: u32,
    /// The claim's serial.
    pub serial: u64,
}

/// A refused reservation: someone with an earlier request (or the same time and a lower id) holds the seat.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Denied {
    /// Vehicle.
    pub vehicle: u32,
    /// Seat.
    pub seat: u8,
    /// The holder.
    pub holder: u32,
}

/// A reservation an agent lost (taken by an earlier request, lapsed, or the seat occupied by someone else): replan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lost {
    /// Vehicle.
    pub vehicle: u32,
    /// Seat.
    pub seat: u8,
    /// Who lost it.
    pub agent: u32,
}

/// The seat reservations of a world.
#[derive(Clone, Debug, Default)]
pub struct Reservations {
    seats: BTreeMap<(u32, u8), Claim>,
    serial: u64,
    lost: Vec<Lost>,
}

impl Reservations {
    /// No reservations.
    pub fn new() -> Self {
        Self::default()
    }

    /// Reserve `seat` of `vehicle` for `agent` until `deadline_ms`, expecting it there at `eta_ms`. Granted when the
    /// seat is free (or lapsed, or the agent's own: then the deadline and ETA are updated); a holder with a later
    /// request (or the same time and a higher id) loses it; else denied. The agent's other seats are released.
    pub fn reserve(
        &mut self,
        vehicle: u32,
        seat: u8,
        agent: u32,
        now_ms: u64,
        deadline_ms: u64,
        eta_ms: u64,
    ) -> Result<Token, Denied> {
        let key = (vehicle, seat);
        if let Some(c) = self.seats.get(&key).copied() {
            let live = c.deadline_ms >= now_ms;
            if live && c.agent == agent {
                let c = self.seats.get_mut(&key).expect("claim");
                c.deadline_ms = deadline_ms;
                c.eta_ms = eta_ms;
                return Ok(Token { vehicle, seat, agent, serial: c.serial });
            }
            if live && (c.requested_ms, c.agent) < (now_ms, agent) {
                return Err(Denied { vehicle, seat, holder: c.agent });
            }
            self.lost.push(Lost { vehicle, seat, agent: c.agent });
        }
        self.release_agent(agent);
        self.serial += 1;
        let claim = Claim { agent, requested_ms: now_ms, deadline_ms, eta_ms, serial: self.serial };
        self.seats.insert(key, claim);
        Ok(Token { vehicle, seat, agent, serial: claim.serial })
    }

    /// File several requests made in the same tick: they are arbitrated in (time, agent) order, so the result does
    /// not depend on the order given. Returns one result per request, in the given order.
    pub fn reserve_batch(&mut self, requests: &[(u32, u8, u32, u64, u64, u64)]) -> Vec<Result<Token, Denied>> {
        let mut order: Vec<usize> = (0..requests.len()).collect();
        order.sort_by_key(|&i| {
            let r = requests[i];
            (r.3, r.2, r.0, r.1, i)
        });
        let mut out = vec![None; requests.len()];
        for i in order {
            let (v, s, a, now, dl, eta) = requests[i];
            out[i] = Some(self.reserve(v, s, a, now, dl, eta));
        }
        out.into_iter().map(|r| r.expect("every request filed")).collect()
    }

    fn release_agent(&mut self, agent: u32) {
        self.seats.retain(|_, c| c.agent != agent);
    }

    /// Release the agent's reservation of a seat (if it holds it).
    pub fn release(&mut self, vehicle: u32, seat: u8, agent: u32) {
        if self.seats.get(&(vehicle, seat)).is_some_and(|c| c.agent == agent) {
            self.seats.remove(&(vehicle, seat));
        }
    }

    /// The live holder of a seat at `now_ms`.
    pub fn holder(&self, vehicle: u32, seat: u8, now_ms: u64) -> Option<Claim> {
        self.seats.get(&(vehicle, seat)).copied().filter(|c| c.deadline_ms >= now_ms)
    }

    /// Whether a token still holds at `now_ms`.
    pub fn holds(&self, t: &Token, now_ms: u64) -> bool {
        self.holder(t.vehicle, t.seat, now_ms).is_some_and(|c| c.agent == t.agent && c.serial == t.serial)
    }

    /// Drop lapsed reservations; they are reported as lost.
    pub fn expire(&mut self, now_ms: u64) -> Vec<Lost> {
        let mut out = Vec::new();
        self.seats.retain(|&(vehicle, seat), c| {
            let keep = c.deadline_ms >= now_ms;
            if !keep {
                out.push(Lost { vehicle, seat, agent: c.agent });
            }
            keep
        });
        out
    }

    /// The host reports a seat's occupant: the occupant's own reservation is fulfilled (dropped), anyone else's is
    /// lost. Returns the loser, if any.
    pub fn occupied(&mut self, vehicle: u32, seat: u8, occupant: Option<u32>) -> Option<Lost> {
        let c = self.seats.get(&(vehicle, seat)).copied()?;
        match occupant {
            Some(o) if o == c.agent => {
                self.seats.remove(&(vehicle, seat));
                None
            }
            Some(_) => {
                self.seats.remove(&(vehicle, seat));
                let l = Lost { vehicle, seat, agent: c.agent };
                self.lost.push(l);
                Some(l)
            }
            None => None,
        }
    }

    /// A vehicle is gone: every reservation in it is lost.
    pub fn vehicle_gone(&mut self, vehicle: u32) -> Vec<Lost> {
        let mut out = Vec::new();
        self.seats.retain(|&(v, seat), c| {
            let keep = v != vehicle;
            if !keep {
                out.push(Lost { vehicle: v, seat, agent: c.agent });
            }
            keep
        });
        self.lost.extend(out.iter().copied());
        out
    }

    /// The reservations taken from agents since the last call (by earlier requests, occupancy or a vehicle gone).
    pub fn take_lost(&mut self) -> Vec<Lost> {
        std::mem::take(&mut self.lost)
    }

    /// Every live reservation, in (vehicle, seat) order.
    pub fn claims(&self) -> impl Iterator<Item = ((u32, u8), Claim)> + '_ {
        self.seats.iter().map(|(&k, &c)| (k, c))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn earliest_request_then_lowest_id_whatever_the_filing_order() {
        // Agents 7 and 3 ask for the driver's seat in the same millisecond, in both filing orders.
        for flip in [false, true] {
            let mut r = Reservations::new();
            let (a, b) = if flip { (3, 7) } else { (7, 3) };
            let ra = r.reserve(10, 0, a, 100, 5000, 900);
            let rb = r.reserve(10, 0, b, 100, 5000, 900);
            assert_eq!(r.holder(10, 0, 100).unwrap().agent, 3);
            let lost = r.take_lost();
            if flip {
                assert!(ra.is_ok() && rb.is_err());
                assert!(lost.is_empty());
            } else {
                assert!(ra.is_ok() && rb.is_ok());
                assert_eq!(lost, vec![Lost { vehicle: 10, seat: 0, agent: 7 }]);
                assert!(!r.holds(&ra.unwrap(), 100));
            }
        }
        // An earlier request keeps the seat against a later lower id.
        let mut r = Reservations::new();
        let t = r.reserve(10, 0, 9, 100, 5000, 900).unwrap();
        assert_eq!(r.reserve(10, 0, 1, 101, 5000, 900), Err(Denied { vehicle: 10, seat: 0, holder: 9 }));
        assert!(r.holds(&t, 4000));
        // Deadlines lapse.
        assert!(!r.holds(&t, 5001));
        assert_eq!(r.expire(5001), vec![Lost { vehicle: 10, seat: 0, agent: 9 }]);
        // One seat per agent: a new reservation releases the old one.
        let a = r.reserve(10, 1, 4, 6000, 9000, 7000).unwrap();
        let b = r.reserve(11, 0, 4, 6000, 9000, 7000).unwrap();
        assert!(!r.holds(&a, 6000) && r.holds(&b, 6000));
        // Batches give the same result in any order.
        let reqs = [(12, 0, 8, 7000, 9000, 8000), (12, 0, 2, 7000, 9000, 8000), (12, 1, 8, 7000, 9000, 8000)];
        let mut r1 = Reservations::new();
        let mut r2 = Reservations::new();
        let o1 = r1.reserve_batch(&reqs);
        let mut rev = reqs;
        rev.reverse();
        let mut o2 = r2.reserve_batch(&rev);
        o2.reverse();
        assert_eq!(o1, o2);
        assert_eq!(r1.holder(12, 0, 7000).unwrap().agent, 2);
        assert_eq!(r1.holder(12, 1, 7000).unwrap().agent, 8);
        // Occupancy: the claimant sits down (fulfilled), or someone else does (lost).
        assert_eq!(r1.occupied(12, 0, Some(2)), None);
        assert!(r1.holder(12, 0, 7000).is_none());
        assert_eq!(r1.occupied(12, 1, Some(5)), Some(Lost { vehicle: 12, seat: 1, agent: 8 }));
        assert_eq!(r.vehicle_gone(11), vec![Lost { vehicle: 11, seat: 0, agent: 4 }]);
    }
}
