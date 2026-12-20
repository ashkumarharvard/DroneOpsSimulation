//! Gust and turbulence: what a mission's weather asks of a drone, and what a drone tolerates.

use super::candidate::{Candidate, ROTORS};
use super::flight::{steady_loads, G};
use crate::planner::FlightSample;

/// Share of the maximum thrust kept for attitude control while rejecting a gust.
pub const CONTROL_RESERVE: f64 = 0.2;
const MAX_TESTED_GUST_MS: f64 = 40.0;
const MAX_TESTED_VERTICAL_GUST_MS: f64 = 40.0;
const FT_PER_M: f64 = 1.0 / 0.3048;

/// Dryden low-altitude turbulence intensities (MIL-F-8785C) for mean wind `wind_ms` at
/// `agl_m`: (horizontal, vertical) standard deviations.
pub fn dryden_sigmas(wind_ms: f64, agl_m: f64) -> (f64, f64) {
    let sigma_w = 0.1 * wind_ms;
    let h_ft = (agl_m * FT_PER_M).clamp(10.0, 1000.0);
    (sigma_w / (0.177 + 0.000_823 * h_ft).powf(0.4), sigma_w)
}

fn wind_speed(s: &FlightSample) -> f64 {
    s.wind_e_ms.hypot(s.wind_n_ms)
}

/// Airspeed the drone must hold at a sample: its own airspeed plus the stronger of the
/// forecast gust excess and 3-sigma horizontal turbulence.
pub fn required_gust(s: &FlightSample) -> f64 {
    let wind = wind_speed(s);
    let (sigma_u, _) = dryden_sigmas(wind, s.agl_m);
    s.air_e_ms.hypot(s.air_n_ms) + (s.gust_ms - wind).max(3.0 * sigma_u)
}

/// 3-sigma vertical turbulence at a sample.
pub fn required_vertical_gust(s: &FlightSample) -> f64 {
    3.0 * dryden_sigmas(wind_speed(s), s.agl_m).1
}

/// Dryden low-altitude turbulence length scales (MIL-F-8785C) at `agl_m`: (horizontal,
/// vertical), in meters.
pub fn dryden_lengths(agl_m: f64) -> (f64, f64) {
    let h_ft = (agl_m * FT_PER_M).clamp(10.0, 1000.0);
    let l_u = h_ft / (0.177 + 0.000_823 * h_ft).powf(1.2);
    (l_u / FT_PER_M, h_ft / FT_PER_M)
}

/// Largest value in `[0, max]` passing `ok` (assumed to pass below some threshold only).
pub fn largest(ok: impl Fn(f64) -> bool, max: f64) -> f64 {
    if !ok(0.0) {
        return 0.0;
    }
    if ok(max) {
        return max;
    }
    let (mut lo, mut hi) = (0.0, max);
    for _ in 0..30 {
        let mid = 0.5 * (lo + hi);
        if ok(mid) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

/// Whether the drone can hold position against `airspeed_ms` of wind from ahead or from a
/// diagonal (where one rotor takes the whole drag moment), keeping the control reserve.
pub fn holds_airspeed(c: &Candidate, rho: f64, airspeed_ms: f64) -> bool {
    let (craft, pt) = (c.craft(), c.powertrain());
    [0.0, 45.0].iter().all(|&heading| {
        let loads = steady_loads(&craft, rho, [0.0, airspeed_ms], 0.0, heading);
        let max = pt.max_state(loads.axial_inflow_ms, rho, c.avionics.power_w);
        let usable = (1.0 - CONTROL_RESERVE) * max.thrust_n;
        loads.rotor_thrust_n.iter().all(|t| *t <= usable)
    })
}

/// Strongest wind or gust the drone can hold against at air density `rho`.
pub fn gust_tolerance(c: &Candidate, rho: f64) -> f64 {
    largest(|v| holds_airspeed(c, rho, v), MAX_TESTED_GUST_MS)
}

/// Strongest downdraft the drone can hold altitude in: the air rushing through the disks cuts
/// the propellers' thrust (from BEMT), which must still carry the weight with the reserve kept.
pub fn vertical_gust_tolerance(c: &Candidate, rho: f64) -> f64 {
    let (weight, pt) = (c.mass_kg() * G, c.powertrain());
    let holds = |w: f64| {
        let max = pt.max_state(w, rho, c.avionics.power_w);
        ROTORS * (1.0 - CONTROL_RESERVE) * max.thrust_n >= weight
    };
    largest(holds, MAX_TESTED_VERTICAL_GUST_MS)
}

#[cfg(test)]
mod tests {
    use super::super::candidate::tests::Parts;
    use super::*;

    pub fn sample() -> FlightSample {
        FlightSample {
            leg: 0,
            t_s: 0.0,
            dt_s: 5.0,
            lat: 40.0,
            lon: -105.0,
            alt_msl_m: 1600.0,
            agl_m: 50.0,
            heading_deg: 0.0,
            air_e_ms: -6.0,
            air_n_ms: 8.0,
            climb_ms: 0.0,
            wind_e_ms: 6.0,
            wind_n_ms: 0.0,
            gust_ms: 9.0,
            air_density: 1.0,
        }
    }

    #[test]
    fn dryden_intensities_follow_the_military_spec() {
        let (su, sw) = dryden_sigmas(10.0, 50.0);
        assert!((sw - 1.0).abs() < 1e-12);
        // At 164 ft: sigma_u = sigma_w / (0.177 + 0.000823 * 164)^0.4, about 1.6 sigma_w.
        assert!((su - 1.0 / (0.177f64 + 0.000_823 * 50.0 / 0.3048).powf(0.4)).abs() < 1e-12);
        assert!(su > sw);
    }

    #[test]
    fn dryden_lengths_grow_with_height() {
        let (lu, lw) = dryden_lengths(50.0);
        assert!((lw - 50.0).abs() < 1e-9);
        assert!(lu > 150.0 && lu < 250.0, "{lu}");
        assert!(dryden_lengths(100.0).0 > lu);
    }

    #[test]
    fn requirements_add_gusts_to_the_airspeed() {
        let s = sample();
        // Airspeed 10 m/s, gust excess 3 m/s, 3 sigma_u about 1.0 m/s.
        assert!(
            (required_gust(&s) - 13.0).abs() < 1e-9,
            "{}",
            required_gust(&s)
        );
        assert!((required_vertical_gust(&s) - 1.8).abs() < 1e-9);
    }

    #[test]
    fn tolerances_are_found_by_bisection() {
        assert_eq!(largest(|v| v <= 7.5, 40.0).round(), 8.0);
        assert!((largest(|v| v <= 7.5, 40.0) - 7.5).abs() < 1e-6);
        assert_eq!(largest(|_| false, 40.0), 0.0);
        assert_eq!(largest(|_| true, 40.0), 40.0);
    }

    #[test]
    fn a_450_quad_tolerates_moderate_gusts() {
        let parts = Parts::quad_450();
        let c = parts.candidate();
        let gust = gust_tolerance(&c, 1.2);
        assert!((8.0..40.0).contains(&gust), "{gust}");
        assert!(holds_airspeed(&c, 1.2, gust * 0.9) && !holds_airspeed(&c, 1.2, gust * 1.1));
        let vertical = vertical_gust_tolerance(&c, 1.2);
        assert!((1.0..40.0).contains(&vertical), "{vertical}");
        // Thinner air lowers the thrust left to hold against downdrafts.
        assert!(vertical_gust_tolerance(&c, 0.9) < vertical);
    }
}
