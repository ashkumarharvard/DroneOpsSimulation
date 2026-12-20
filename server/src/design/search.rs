//! Evaluating every combination of catalog parts on a mission and ranking them by cost.

use super::bemt::PropTable;
use super::candidate::{AvionicsTotal, Candidate, ROTORS};
use super::electric::usable_energy_wh;
use super::flight::G;
use super::mission::fly;
use super::tolerance::{gust_tolerance, vertical_gust_tolerance};
use crate::drone::{Catalog, DesignRow, Requirements};
use crate::planner::FlightSample;
use std::collections::HashMap;

/// Maximum thrust over weight a multirotor needs for control authority.
pub const MIN_THRUST_TO_WEIGHT: f64 = 2.0;
pub const LOW_THRUST: &str = "thrust-to-weight below 2";
pub const LOW_GUST: &str = "cannot hold against the mission's gusts";
pub const LOW_VERTICAL_GUST: &str = "cannot hold altitude in the mission's vertical gusts";
pub const LOW_ENERGY: &str = "battery too small for the mission";

fn round(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

/// The design's row: feasible, or the first check it fails, with the metrics reached so far.
pub fn evaluate(c: &Candidate, req: &Requirements, samples: &[FlightSample]) -> DesignRow {
    let mut row = c.row();
    match check(c, req, samples, &mut row) {
        Ok(()) => row.feasible = true,
        Err(reason) => row.reason = reason.into(),
    }
    row.cost_usd = round(row.cost_usd);
    row.mass_kg = (row.mass_kg * 1000.0).round() / 1000.0;
    row
}

/// Checks a design against the mission, cheapest checks first.
fn check(
    c: &Candidate,
    req: &Requirements,
    samples: &[FlightSample],
    row: &mut DesignRow,
) -> Result<(), &'static str> {
    c.compatibility()?;
    check_thrust(c, req.min_air_density, row)?;
    check_gusts(c, req, row)?;
    let flown = fly(c, samples, |_, _, _| {})?;
    let usable = usable_energy_wh(c.battery);
    row.energy_wh = Some(round(flown.energy_wh));
    row.usable_energy_wh = Some(round(usable));
    row.peak_motor_current_a = Some(round(flown.peak_motor_current_a));
    row.max_rpm = Some(flown.max_rpm.round());
    if flown.energy_wh > usable {
        return Err(LOW_ENERGY);
    }
    Ok(())
}

fn check_thrust(c: &Candidate, rho: f64, row: &mut DesignRow) -> Result<(), &'static str> {
    let pt = c.powertrain();
    let weight = c.mass_kg() * G;
    let ratio = ROTORS * pt.max_state(0.0, rho, c.avionics.power_w).thrust_n / weight;
    row.thrust_to_weight = Some(round(ratio));
    row.hover_rpm = pt
        .for_thrust(weight / ROTORS, 0.0, rho)
        .map(|s| s.rpm.round());
    if ratio < MIN_THRUST_TO_WEIGHT {
        return Err(LOW_THRUST);
    }
    Ok(())
}

fn check_gusts(c: &Candidate, req: &Requirements, row: &mut DesignRow) -> Result<(), &'static str> {
    let rho = req.min_air_density;
    let gust = gust_tolerance(c, rho);
    let vertical = vertical_gust_tolerance(c, rho);
    row.gust_tolerance_ms = Some(round(gust));
    row.vertical_gust_tolerance_ms = Some(round(vertical));
    if gust < req.gust_ms {
        return Err(LOW_GUST);
    }
    if vertical < req.vertical_gust_ms {
        return Err(LOW_VERTICAL_GUST);
    }
    Ok(())
}

/// Every combination of one frame, motor, ESC, propeller and battery (four of each rotor part).
pub fn candidates<'a>(
    catalog: &'a Catalog,
    tables: &'a [PropTable],
    avionics: &'a AvionicsTotal,
) -> Vec<Candidate<'a>> {
    let mut all = Vec::new();
    for frame in &catalog.frames {
        for motor in &catalog.motors {
            for esc in &catalog.escs {
                for (prop, table) in catalog.propellers.iter().zip(tables) {
                    for battery in &catalog.batteries {
                        all.push(Candidate {
                            frame,
                            motor,
                            esc,
                            prop,
                            table,
                            battery,
                            avionics,
                        });
                    }
                }
            }
        }
    }
    all
}

/// Feasible designs first, then by cost and mass.
pub fn sort_rows(rows: &mut [DesignRow]) {
    rows.sort_by(|a, b| {
        b.feasible
            .cmp(&a.feasible)
            .then(a.cost_usd.total_cmp(&b.cost_usd))
            .then(a.mass_kg.total_cmp(&b.mass_kg))
    });
}

/// How many designs failed for each reason, most common first.
pub fn failure_counts(rows: &[DesignRow]) -> Vec<(String, usize)> {
    let mut counts: HashMap<&str, usize> = HashMap::new();
    for row in rows.iter().filter(|r| !r.feasible) {
        *counts.entry(&row.reason).or_default() += 1;
    }
    let mut counts: Vec<(String, usize)> = counts
        .into_iter()
        .map(|(r, n)| (r.to_string(), n))
        .collect();
    counts.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(&b.0)));
    counts
}

#[cfg(test)]
mod tests {
    use super::super::candidate::tests::Parts;
    use super::super::mission::{requirements, tests::mission};
    use super::*;

    #[test]
    fn a_450_quad_passes_a_short_mission_and_fails_a_long_one() {
        let parts = Parts::quad_450();
        let c = parts.candidate();
        let samples = mission();
        let row = evaluate(&c, &requirements(&samples), &samples);
        assert!(row.feasible, "{row:?}");
        assert!(row.thrust_to_weight.unwrap() >= MIN_THRUST_TO_WEIGHT);
        assert!(row.energy_wh.unwrap() < row.usable_energy_wh.unwrap());

        let long: Vec<FlightSample> = samples
            .iter()
            .map(|s| FlightSample { dt_s: 120.0, ..*s })
            .collect();
        let row = evaluate(&c, &requirements(&long), &long);
        assert_eq!(row.reason, LOW_ENERGY);
    }

    #[test]
    fn strong_gusts_rule_a_design_out() {
        let parts = Parts::quad_450();
        let c = parts.candidate();
        let samples: Vec<FlightSample> = mission()
            .iter()
            .map(|s| FlightSample {
                gust_ms: 40.0,
                ..*s
            })
            .collect();
        let row = evaluate(&c, &requirements(&samples), &samples);
        assert_eq!(row.reason, LOW_GUST);
        assert!(row.gust_tolerance_ms.is_some() && row.energy_wh.is_none());
    }

    #[test]
    fn incompatible_parts_are_not_flown() {
        let mut parts = Parts::quad_450();
        parts.battery.cells = 6;
        let samples = mission();
        let row = evaluate(&parts.candidate(), &requirements(&samples), &samples);
        assert!(!row.feasible && row.thrust_to_weight.is_none());
    }

    #[test]
    fn rows_sort_feasible_and_cheap_first_and_failures_are_counted() {
        let row = |feasible, cost_usd, reason: &str| DesignRow {
            feasible,
            cost_usd,
            reason: reason.into(),
            ..DesignRow::default()
        };
        let mut rows = vec![
            row(false, 10.0, "a"),
            row(true, 50.0, ""),
            row(true, 30.0, ""),
            row(false, 5.0, "b"),
            row(false, 6.0, "a"),
        ];
        sort_rows(&mut rows);
        assert_eq!(rows[0].cost_usd, 30.0);
        assert_eq!(rows[1].cost_usd, 50.0);
        assert!(!rows[2].feasible);
        assert_eq!(
            failure_counts(&rows),
            vec![("a".into(), 2), ("b".into(), 1)]
        );
    }

    #[test]
    fn candidates_cover_every_combination() {
        let parts = Parts::quad_450();
        let catalog = Catalog {
            propellers: vec![parts.prop.clone(); 2],
            motors: vec![parts.motor.clone(); 3],
            escs: vec![parts.esc.clone()],
            batteries: vec![parts.battery.clone(); 2],
            frames: vec![parts.frame.clone(); 2],
            avionics: Vec::new(),
        };
        let tables = vec![parts.table.clone(), parts.table.clone()];
        assert_eq!(candidates(&catalog, &tables, &parts.avionics).len(), 24);
    }
}
