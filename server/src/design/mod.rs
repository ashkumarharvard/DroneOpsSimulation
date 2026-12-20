//! Drone design: the cheapest quadcopter, built from the off-the-shelf parts in the catalog,
//! that can fly a trip's planned mission with its cargo, and the speed of each of its rotors
//! along the way. A genetic algorithm searches the combinations of parts; the cheapest designs
//! it finds are then flown through random gusts (Monte Carlo) until one reliably completes the
//! mission.

pub mod airframe;
pub mod bemt;
pub mod candidate;
pub mod catalog;
pub mod electric;
pub mod flight;
pub mod genetic;
pub mod mission;
pub mod montecarlo;
pub mod powertrain;
pub mod search;
pub mod tolerance;

use crate::drone::{Catalog, DesignRequest, DesignRow, DesignSummary, Parts, Requirements};
use crate::planner::FlightSample;
use bemt::PropTable;
use candidate::{AvionicsTotal, Candidate};
use genetic::{Genome, Space};
use rayon::prelude::*;
use serde::Serialize;

/// Feasible designs listed after the best one.
const ALTERNATIVES: usize = 5;
/// Resolution of a design's cargo capacity.
const CARGO_STEP_KG: f64 = 0.01;
/// Heaviest cargo tried when finding a design's capacity.
const MAX_CARGO_KG: f64 = 50.0;
pub const UNRELIABLE: &str = "completes too few Monte Carlo gust trials";

/// A design search's summary and its CSV files.
pub struct DesignOutput {
    pub summary: DesignSummary,
    /// Every design evaluated, feasible and cheapest first.
    pub configurations_csv: Vec<u8>,
    /// The best design's rotor speeds over the mission.
    pub rotor_speeds_csv: Option<Vec<u8>>,
}

pub fn to_csv<T: Serialize>(rows: &[T]) -> Result<Vec<u8>, String> {
    let mut writer = csv::Writer::from_writer(Vec::new());
    for row in rows {
        writer.serialize(row).map_err(|e| e.to_string())?;
    }
    writer.into_inner().map_err(|e| e.to_string())
}

fn parts_of(c: &Candidate) -> Parts {
    Parts {
        frame: c.frame.clone(),
        motor: c.motor.clone(),
        esc: c.esc.clone(),
        propeller: c.prop.clone(),
        battery: c.battery.clone(),
    }
}

fn sort_designs(designs: &mut [(Genome, DesignRow)]) {
    designs.sort_by(|a, b| search::rank(&a.1, &b.1));
}

/// Flies the feasible designs (sorted cheapest first) through Monte Carlo trials until the best
/// and its alternatives complete enough of them; the ones that do not are marked infeasible.
/// Pricier feasible designs are left untried (no `success_probability`).
fn simulate(space: Space, designs: &mut [(Genome, DesignRow)], samples: &[FlightSample], rho: f64) {
    let mut reliable = 0;
    for (g, row) in designs.iter_mut().take_while(|(_, r)| r.feasible) {
        if reliable > ALTERNATIVES {
            return;
        }
        let p = montecarlo::success_probability(&space.candidate(*g), samples, rho);
        row.success_probability = Some(p);
        if p >= montecarlo::REQUIRED_SUCCESS {
            reliable += 1;
        } else {
            row.feasible = false;
            row.reason = UNRELIABLE.into();
        }
    }
}

/// Largest value in `[0, hi]`, to within `step`, at which `ok` holds (0 if none), assuming
/// `ok` holds below any value where it holds.
fn largest_below(ok: impl Fn(f64) -> bool, hi: f64, step: f64) -> f64 {
    if ok(hi) {
        return hi;
    }
    let (mut lo, mut hi) = (0.0, hi);
    while hi - lo > step {
        let mid = 0.5 * (lo + hi);
        if ok(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

/// Heaviest cargo design `g` can carry on the mission, passing the nominal checks and the
/// Monte Carlo gust trials.
fn max_cargo(space: Space, g: Genome, req: &Requirements, samples: &[FlightSample]) -> f64 {
    let with = |cargo_kg: f64| Candidate {
        cargo_kg,
        ..space.candidate(g)
    };
    let nominal = |kg: f64| search::evaluate(&with(kg), req, samples).feasible;
    let reliable = |kg: f64| {
        nominal(kg)
            && montecarlo::success_probability(&with(kg), samples, req.min_air_density)
                >= montecarlo::REQUIRED_SUCCESS
    };
    let upper = tolerance::largest(nominal, MAX_CARGO_KG);
    (largest_below(reliable, upper, CARGO_STEP_KG) / CARGO_STEP_KG).floor() * CARGO_STEP_KG
}

fn check(samples: &[FlightSample], request: DesignRequest) -> Result<(), String> {
    if samples.is_empty() {
        return Err("The flight plan has no mission to fly".into());
    }
    if !(request.cargo_kg.is_finite() && (0.0..=MAX_CARGO_KG).contains(&request.cargo_kg)) {
        return Err(format!("Cargo must be between 0 and {MAX_CARGO_KG} kg"));
    }
    Ok(())
}

/// Every design the genetic algorithm evaluated, the cheapest reliable one first, with how many
/// generations it ran.
fn ranked_designs(
    space: Space,
    req: &Requirements,
    samples: &[FlightSample],
) -> (Vec<(Genome, DesignRow)>, usize) {
    let found = genetic::search(space, req, samples, &genetic::SETTINGS);
    let mut designs = found.rows;
    sort_designs(&mut designs);
    simulate(space, &mut designs, samples, req.min_air_density);
    sort_designs(&mut designs);
    (designs, found.generations)
}

/// Fills in the cargo capacity of the leading feasible designs; returns how many there are.
fn add_cargo_capacity(
    space: Space,
    designs: &mut [(Genome, DesignRow)],
    req: &Requirements,
    samples: &[FlightSample],
) -> usize {
    let listed = designs
        .iter()
        .take_while(|(_, r)| r.feasible)
        .take(ALTERNATIVES + 1)
        .count();
    for (g, row) in designs.iter_mut().take(listed) {
        row.max_cargo_kg = Some(max_cargo(space, *g, req, samples));
    }
    listed
}

struct Outcome<'a> {
    rows: Vec<DesignRow>,
    best: Option<Candidate<'a>>,
    listed: usize,
    generations: usize,
}

fn summarize(space: Space, req: Requirements, o: &Outcome<'_>, created: String) -> DesignSummary {
    let rows = &o.rows;
    DesignSummary {
        created,
        cargo_kg: space.cargo_kg,
        configurations: space.size(),
        evaluated: rows.len(),
        generations: o.generations,
        feasible: rows.iter().filter(|r| r.feasible).count(),
        trials: montecarlo::TRIALS,
        required_success: montecarlo::REQUIRED_SUCCESS,
        requirements: req,
        best: o.best.as_ref().map(|_| rows[0].clone()),
        parts: o.best.as_ref().map(parts_of),
        alternatives: rows
            .iter()
            .skip(1)
            .take(o.listed.saturating_sub(1))
            .cloned()
            .collect(),
        failures: search::failure_counts(rows),
    }
}

/// Finds the cheapest design flying `samples` with the requested cargo.
pub fn design(
    catalog: &Catalog,
    samples: &[FlightSample],
    request: DesignRequest,
    created: String,
) -> Result<DesignOutput, String> {
    check(samples, request)?;
    let tables: Vec<PropTable> = catalog.propellers.par_iter().map(PropTable::new).collect();
    let avionics = AvionicsTotal::of(&catalog.avionics);
    let space = Space {
        catalog,
        tables: &tables,
        avionics: &avionics,
        cargo_kg: request.cargo_kg,
    };
    let req = mission::requirements(samples);
    let (mut designs, generations) = ranked_designs(space, &req, samples);
    let listed = add_cargo_capacity(space, &mut designs, &req, samples);
    let best = designs
        .first()
        .filter(|(_, r)| r.feasible)
        .map(|(g, _)| space.candidate(*g));
    let rotor_speeds_csv = match &best {
        Some(c) => Some(to_csv(&mission::timeline(c, samples)?)?),
        None => None,
    };
    let rows = designs.into_iter().map(|(_, r)| r).collect();
    let outcome = Outcome {
        rows,
        best,
        listed,
        generations,
    };
    Ok(DesignOutput {
        summary: summarize(space, req, &outcome, created),
        configurations_csv: to_csv(&outcome.rows)?,
        rotor_speeds_csv,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn largest_below_finds_the_threshold_to_the_step() {
        let at = largest_below(|x| x <= 1.234, 5.0, 0.01);
        assert!(at <= 1.234 && 1.234 - at <= 0.01, "{at}");
        assert_eq!(largest_below(|x| x <= 9.0, 5.0, 0.01), 5.0);
        assert_eq!(largest_below(|_| false, 5.0, 0.01), 0.0);
    }

    fn shipped_catalog() -> Catalog {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../catalog");
        catalog::load(&dir).unwrap()
    }

    #[test]
    fn designs_the_cheapest_reliable_drone_from_the_shipped_catalog() {
        let catalog = shipped_catalog();
        let samples = mission::tests::mission();
        let request = DesignRequest { cargo_kg: 0.5 };
        let out = design(&catalog, &samples, request, "2026-12-20T00:00:00Z".into()).unwrap();
        let s = &out.summary;
        assert_eq!(s.configurations, 7 * 10 * 6 * 10 * 9);
        assert!(s.evaluated < s.configurations && s.evaluated > 100);
        assert!(s.feasible > 0, "{:?}", s.failures);
        let best = s.best.as_ref().unwrap();
        assert!(best.success_probability.unwrap() >= montecarlo::REQUIRED_SUCCESS);
        assert!(best.max_cargo_kg.unwrap() >= 0.5);
        assert!(s
            .alternatives
            .iter()
            .all(|a| a.feasible && a.cost_usd >= best.cost_usd));
        assert_eq!(s.parts.as_ref().unwrap().motor.id, best.motor);

        let csv = String::from_utf8(out.configurations_csv).unwrap();
        assert_eq!(csv.lines().count(), s.evaluated + 1);
        assert!(csv.starts_with("feasible,reason,cost_usd,mass_kg,frame,motor"));
        let speeds = String::from_utf8(out.rotor_speeds_csv.unwrap()).unwrap();
        assert_eq!(speeds.lines().count(), samples.len() + 1);
        assert!(speeds
            .lines()
            .next()
            .unwrap()
            .contains("rotor1_rpm,rotor2_rpm,rotor3_rpm,rotor4_rpm"));
    }

    #[test]
    fn heavier_cargo_costs_at_least_as_much() {
        let catalog = shipped_catalog();
        let samples = mission::tests::mission();
        let cost = |cargo_kg| {
            let out = design(
                &catalog,
                &samples,
                DesignRequest { cargo_kg },
                String::new(),
            )
            .unwrap();
            out.summary.best.map(|b| b.cost_usd)
        };
        let (light, heavy) = (cost(0.0).unwrap(), cost(2.0).unwrap());
        assert!(heavy >= light, "{heavy} < {light}");
    }

    #[test]
    fn rejects_an_empty_mission_and_bad_cargo() {
        let samples = mission::tests::mission();
        assert!(design(
            &Catalog::default(),
            &[],
            DesignRequest::default(),
            String::new()
        )
        .is_err());
        let bad = DesignRequest { cargo_kg: -1.0 };
        assert!(design(&shipped_catalog(), &samples, bad, String::new()).is_err());
    }
}
