//! Flying a candidate drone through a planned mission, sample by sample.

use super::candidate::Candidate;
use super::electric::{loaded_voltage, open_voltage};
use super::flight::steady_loads;
use super::powertrain::RotorState;
use super::tolerance::{required_gust, required_vertical_gust};
use crate::drone::Requirements;
use crate::planner::FlightSample;
use serde::Serialize;

pub const ROTOR_LIMIT: &str = "a rotor cannot make the thrust needed";
pub const CURRENT_LIMIT: &str = "current or voltage limit exceeded in flight";
const J_PER_WH: f64 = 3600.0;

/// What the mission's weather and flight profile ask of any drone.
pub fn requirements(samples: &[FlightSample]) -> Requirements {
    samples.iter().fold(
        Requirements {
            min_air_density: f64::INFINITY,
            ..Requirements::default()
        },
        |r, s| Requirements {
            gust_ms: r.gust_ms.max(required_gust(s)),
            vertical_gust_ms: r.vertical_gust_ms.max(required_vertical_gust(s)),
            min_air_density: r.min_air_density.min(s.air_density),
            duration_s: r.duration_s + s.dt_s,
        },
    )
}

/// The propulsion system's state during one sample.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Step {
    pub rotors: [RotorState; 4],
    pub thrust_n: f64,
    pub battery_current_a: f64,
    pub battery_voltage_v: f64,
    /// Power delivered to the electronics.
    pub power_w: f64,
    /// Power drawn from the cells' charge: `power_w` plus the pack's internal losses.
    pub drawn_w: f64,
}

impl Step {
    /// Energy drawn from the pack (at its nominal voltage) over `dt_s`.
    pub fn drawn_wh(&self, dt_s: f64) -> f64 {
        self.drawn_w * dt_s / J_PER_WH
    }
}

/// The rotor states that fly sample `s`.
pub fn fly_step(c: &Candidate, s: &FlightSample) -> Result<Step, &'static str> {
    let air = [s.air_e_ms, s.air_n_ms];
    let loads = steady_loads(&c.craft(), s.air_density, air, s.climb_ms, s.heading_deg);
    let pt = c.powertrain();
    let mut rotors = [RotorState::default(); 4];
    for (rotor, thrust) in rotors.iter_mut().zip(loads.rotor_thrust_n) {
        *rotor = pt
            .for_thrust(thrust, loads.axial_inflow_ms, s.air_density)
            .ok_or(ROTOR_LIMIT)?;
    }
    if !pt.within_limits(&rotors, c.avionics.power_w) {
        return Err(CURRENT_LIMIT);
    }
    let current = pt
        .battery_current(&rotors, c.avionics.power_w)
        .ok_or(CURRENT_LIMIT)?;
    Ok(Step {
        rotors,
        thrust_n: loads.thrust_n,
        battery_current_a: current,
        battery_voltage_v: loaded_voltage(c.battery, current),
        drawn_w: open_voltage(c.battery) * current,
        power_w: rotors.iter().map(|r| r.input_power_w).sum::<f64>() + c.avionics.power_w,
    })
}

/// Energy and peaks over a whole mission.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Flown {
    pub energy_wh: f64,
    pub peak_motor_current_a: f64,
    pub max_rpm: f64,
}

/// Flies every sample, calling `each` with the sample, its step and the energy used so far.
pub fn fly(
    c: &Candidate,
    samples: &[FlightSample],
    mut each: impl FnMut(&FlightSample, &Step, f64),
) -> Result<Flown, &'static str> {
    let mut flown = Flown::default();
    for s in samples {
        let step = fly_step(c, s)?;
        flown.energy_wh += step.drawn_wh(s.dt_s);
        for r in &step.rotors {
            flown.peak_motor_current_a = flown.peak_motor_current_a.max(r.current_a);
            flown.max_rpm = flown.max_rpm.max(r.rpm);
        }
        each(s, &step, flown.energy_wh);
    }
    Ok(flown)
}

/// One line of the rotor-speed schedule. Rotors are in ArduPilot quad-X order: 1 front-right
/// (CCW), 2 rear-left (CCW), 3 front-left (CW), 4 rear-right (CW).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TimelineRow {
    pub t_s: f64,
    pub duration_s: f64,
    pub leg: usize,
    pub lat: f64,
    pub lon: f64,
    pub alt_msl_m: f64,
    pub agl_m: f64,
    pub heading_deg: f64,
    pub airspeed_ms: f64,
    pub climb_ms: f64,
    pub wind_e_ms: f64,
    pub wind_n_ms: f64,
    pub air_density: f64,
    pub total_thrust_n: f64,
    pub rotor1_rpm: f64,
    pub rotor2_rpm: f64,
    pub rotor3_rpm: f64,
    pub rotor4_rpm: f64,
    pub rotor1_current_a: f64,
    pub rotor2_current_a: f64,
    pub rotor3_current_a: f64,
    pub rotor4_current_a: f64,
    pub battery_voltage_v: f64,
    pub battery_current_a: f64,
    pub power_w: f64,
    pub energy_used_wh: f64,
    pub battery_remaining_pct: f64,
}

fn round(v: f64, places: i32) -> f64 {
    let k = 10f64.powi(places);
    (v * k).round() / k
}

/// The schedule line for sample `s` flown with `step`, after `used_wh` of a `capacity_wh` pack.
pub fn timeline_row(s: &FlightSample, step: &Step, used_wh: f64, capacity_wh: f64) -> TimelineRow {
    let [r1, r2, r3, r4] = step
        .rotors
        .map(|r| (round(r.rpm, 0), round(r.current_a, 2)));
    TimelineRow {
        t_s: round(s.t_s, 2),
        duration_s: round(s.dt_s, 2),
        leg: s.leg + 1,
        lat: round(s.lat, 6),
        lon: round(s.lon, 6),
        alt_msl_m: round(s.alt_msl_m, 1),
        agl_m: round(s.agl_m, 1),
        heading_deg: round(s.heading_deg, 1),
        airspeed_ms: round(s.air_e_ms.hypot(s.air_n_ms), 2),
        climb_ms: round(s.climb_ms, 2),
        wind_e_ms: round(s.wind_e_ms, 2),
        wind_n_ms: round(s.wind_n_ms, 2),
        air_density: round(s.air_density, 4),
        total_thrust_n: round(step.thrust_n, 2),
        rotor1_rpm: r1.0,
        rotor2_rpm: r2.0,
        rotor3_rpm: r3.0,
        rotor4_rpm: r4.0,
        rotor1_current_a: r1.1,
        rotor2_current_a: r2.1,
        rotor3_current_a: r3.1,
        rotor4_current_a: r4.1,
        battery_voltage_v: round(step.battery_voltage_v, 2),
        battery_current_a: round(step.battery_current_a, 2),
        power_w: round(step.power_w, 1),
        energy_used_wh: round(used_wh, 3),
        battery_remaining_pct: round(100.0 * (1.0 - used_wh / capacity_wh), 1),
    }
}

/// The rotor-speed schedule of the whole mission.
pub fn timeline(c: &Candidate, samples: &[FlightSample]) -> Result<Vec<TimelineRow>, &'static str> {
    let capacity = super::electric::energy_wh(c.battery);
    let mut rows = Vec::with_capacity(samples.len());
    fly(c, samples, |s, step, used| {
        rows.push(timeline_row(s, step, used, capacity))
    })?;
    Ok(rows)
}

#[cfg(test)]
pub mod tests {
    use super::super::candidate::tests::Parts;
    use super::*;

    /// A 1 km mission: climb, cruise north at 10 m/s in a 5 m/s wind from the west, descend.
    pub fn mission() -> Vec<FlightSample> {
        let base = FlightSample {
            leg: 0,
            t_s: 0.0,
            dt_s: 5.0,
            lat: 40.0,
            lon: -105.0,
            alt_msl_m: 1625.0,
            agl_m: 25.0,
            heading_deg: 0.0,
            air_e_ms: -5.0,
            air_n_ms: 0.0,
            climb_ms: 2.0,
            wind_e_ms: 5.0,
            wind_n_ms: 0.0,
            gust_ms: 8.0,
            air_density: 1.05,
        };
        let mut samples = vec![base];
        samples.extend((0..20).map(|k| FlightSample {
            t_s: 5.0 + 5.0 * k as f64,
            agl_m: 50.0,
            air_n_ms: 10.0,
            climb_ms: 0.0,
            ..base
        }));
        samples.push(FlightSample {
            t_s: 105.0,
            climb_ms: -2.0,
            ..base
        });
        samples
    }

    #[test]
    fn requirements_cover_the_worst_sample() {
        let r = requirements(&mission());
        assert!((r.duration_s - 110.0).abs() < 1e-9);
        assert_eq!(r.min_air_density, 1.05);
        // Cruise airspeed hypot(5, 10) plus the 3 m/s gust excess.
        assert!(
            (r.gust_ms - (125f64.sqrt() + 3.0)).abs() < 1e-9,
            "{}",
            r.gust_ms
        );
        assert!(r.vertical_gust_ms > 1.0);
    }

    #[test]
    fn a_450_quad_flies_the_mission() {
        let parts = Parts::quad_450();
        let c = parts.candidate();
        let samples = mission();
        let flown = fly(&c, &samples, |_, _, _| {}).unwrap();
        // A 1.4 kg quad uses a few hundred watts: some 5 to 15 Wh in 110 s.
        assert!(
            (3.0..20.0).contains(&flown.energy_wh),
            "{}",
            flown.energy_wh
        );
        assert!(flown.max_rpm > 4000.0 && flown.peak_motor_current_a > 1.0);
        // The pack's internal losses come out of its charge too.
        let mut delivered_wh = 0.0;
        fly(&c, &samples, |s, step, _| {
            delivered_wh += step.power_w * s.dt_s / J_PER_WH
        })
        .unwrap();
        assert!(flown.energy_wh > delivered_wh, "{delivered_wh}");

        let rows = timeline(&c, &samples).unwrap();
        assert_eq!(rows.len(), samples.len());
        let cruise = &rows[5];
        // Flying north into a crosswind: rear rotors (2, 4) work harder than front (1, 3).
        assert!(cruise.rotor2_rpm > cruise.rotor3_rpm && cruise.rotor4_rpm > cruise.rotor1_rpm);
        assert!(cruise.rotor1_rpm != cruise.rotor3_rpm);
        let last = rows.last().unwrap();
        assert!((last.energy_used_wh - flown.energy_wh).abs() < 1e-3);
        assert!(last.battery_remaining_pct < 100.0 && last.battery_remaining_pct > 50.0);
    }

    #[test]
    fn too_heavy_a_drone_cannot_fly() {
        let mut parts = Parts::quad_450();
        parts.frame.mass_g = 8000.0;
        let c = parts.candidate();
        assert!(fly(&c, &mission(), |_, _, _| {}).is_err());
    }
}
