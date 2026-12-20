//! Drone design: the cheapest quadcopter, built from the off-the-shelf parts in the catalog,
//! that can fly a trip's planned mission, and the speed of each of its rotors along the way.

pub mod airframe;
pub mod bemt;
pub mod candidate;
pub mod catalog;
pub mod electric;
pub mod flight;
pub mod mission;
pub mod powertrain;
pub mod search;
pub mod tolerance;

use crate::drone::{Catalog, DesignRow, DesignSummary, Parts};
use crate::planner::FlightSample;
use bemt::PropTable;
use candidate::{AvionicsTotal, Candidate};
use rayon::prelude::*;
use serde::Serialize;

/// Feasible designs listed after the best one.
const ALTERNATIVES: usize = 5;

/// A design search's summary and its CSV files.
pub struct DesignOutput {
    pub summary: DesignSummary,
    /// Every combination of parts, feasible and cheapest first.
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

/// The candidate made of `row`'s parts.
fn candidate_of<'a>(
    catalog: &'a Catalog,
    tables: &'a [PropTable],
    avionics: &'a AvionicsTotal,
    row: &DesignRow,
) -> Option<Candidate<'a>> {
    let prop = catalog
        .propellers
        .iter()
        .position(|p| p.id == row.propeller)?;
    Some(Candidate {
        frame: catalog.frames.iter().find(|f| f.id == row.frame)?,
        motor: catalog.motors.iter().find(|m| m.id == row.motor)?,
        esc: catalog.escs.iter().find(|e| e.id == row.esc)?,
        prop: &catalog.propellers[prop],
        table: &tables[prop],
        battery: catalog.batteries.iter().find(|b| b.id == row.battery)?,
        avionics,
    })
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

/// Evaluates every combination of catalog parts on the mission `samples`.
pub fn design(
    catalog: &Catalog,
    samples: &[FlightSample],
    created: String,
) -> Result<DesignOutput, String> {
    if samples.is_empty() {
        return Err("The flight plan has no mission to fly".into());
    }
    let tables: Vec<PropTable> = catalog.propellers.par_iter().map(PropTable::new).collect();
    let avionics = AvionicsTotal::of(&catalog.avionics);
    let req = mission::requirements(samples);
    let mut rows: Vec<DesignRow> = search::candidates(catalog, &tables, &avionics)
        .par_iter()
        .map(|c| search::evaluate(c, &req, samples))
        .collect();
    search::sort_rows(&mut rows);

    let best = rows.first().filter(|r| r.feasible).cloned();
    let best_candidate = best
        .as_ref()
        .and_then(|row| candidate_of(catalog, &tables, &avionics, row));
    let rotor_speeds_csv = match &best_candidate {
        Some(c) => Some(to_csv(&mission::timeline(c, samples)?)?),
        None => None,
    };
    let feasible = rows.iter().filter(|r| r.feasible).count();
    let summary = DesignSummary {
        created,
        configurations: rows.len(),
        feasible,
        requirements: req,
        alternatives: rows
            .iter()
            .skip(1)
            .take_while(|r| r.feasible)
            .take(ALTERNATIVES)
            .cloned()
            .collect(),
        failures: search::failure_counts(&rows),
        parts: best_candidate.as_ref().map(parts_of),
        best,
    };
    Ok(DesignOutput {
        summary,
        configurations_csv: to_csv(&rows)?,
        rotor_speeds_csv,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn designs_the_cheapest_drone_from_the_shipped_catalog() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../catalog");
        let catalog = catalog::load(&dir).unwrap();
        let samples = mission::tests::mission();
        let out = design(&catalog, &samples, "2026-12-20T00:00:00Z".into()).unwrap();
        let s = &out.summary;
        let total = catalog.frames.len()
            * catalog.motors.len()
            * catalog.escs.len()
            * catalog.propellers.len()
            * catalog.batteries.len();
        assert_eq!(s.configurations, total);
        assert!(s.feasible > 0, "{:?}", s.failures);
        let best = s.best.as_ref().unwrap();
        assert!(s
            .alternatives
            .iter()
            .all(|a| a.feasible && a.cost_usd >= best.cost_usd));
        assert_eq!(s.parts.as_ref().unwrap().motor.id, best.motor);

        let csv = String::from_utf8(out.configurations_csv).unwrap();
        assert_eq!(csv.lines().count(), total + 1);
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
    fn an_empty_mission_is_rejected() {
        assert!(design(&Catalog::default(), &[], String::new()).is_err());
    }
}
