//! Monte Carlo flights through random gusts and turbulence.
//!
//! Each trial flies the mission once with gusts drawn from Dryden turbulence (MIL-F-8785C),
//! modeled as a first-order Gauss-Markov process along the flown distance so gusts are
//! correlated over the Dryden length scales. The process runs at unit variance and is scaled by
//! each sample's intensity, so a change in turbulence takes effect at once. The forecast gust sets a floor on the horizontal
//! intensity (the gust is taken as a 3-sigma peak). A trial fails if a gust exceeds what the
//! drone can hold against, a rotor or current limit is reached, or the battery runs into its
//! reserve.

use super::candidate::Candidate;
use super::electric::usable_energy_wh;
use super::mission::fly_step;
use super::tolerance::{dryden_lengths, dryden_sigmas, gust_tolerance, vertical_gust_tolerance};
use crate::planner::FlightSample;
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rayon::prelude::*;

pub const TRIALS: usize = 200;
/// Share of trials a design must complete.
pub const REQUIRED_SUCCESS: f64 = 0.95;
const SEED: u64 = 0x00D2_0E5E;

/// A standard normal draw (Box-Muller).
pub fn normal(rng: &mut StdRng) -> f64 {
    let u1: f64 = rng.gen::<f64>().max(1e-12);
    let u2: f64 = rng.gen();
    (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
}

/// Gust standard deviations (east, north, up) at a sample.
pub fn gust_sigmas(s: &FlightSample) -> [f64; 3] {
    let wind = s.wind_e_ms.hypot(s.wind_n_ms);
    let (sigma_u, sigma_w) = dryden_sigmas(wind, s.agl_m);
    let horizontal = sigma_u.max((s.gust_ms - wind).max(0.0) / 3.0);
    [horizontal, horizontal, sigma_w]
}

/// Correlation of the gusts (horizontal, vertical) between samples `distance_m` apart.
pub fn correlations(distance_m: f64, agl_m: f64) -> [f64; 3] {
    let (l_u, l_w) = dryden_lengths(agl_m);
    let (h, w) = ((-distance_m / l_u).exp(), (-distance_m / l_w).exp());
    [h, h, w]
}

/// The next state of the unit-variance Gauss-Markov process.
pub fn next_state(prev: [f64; 3], corr: [f64; 3], rng: &mut StdRng) -> [f64; 3] {
    std::array::from_fn(|i| corr[i] * prev[i] + (1.0 - corr[i] * corr[i]).sqrt() * normal(rng))
}

/// The gust for process state `z` at intensities `sigma`.
pub fn gust(z: [f64; 3], sigma: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| z[i] * sigma[i])
}

/// Sample `s` flown in gust `g` (east, north, up): the air moves with the gust, so the drone's
/// velocity relative to the air drops by it.
pub fn perturb(s: &FlightSample, g: [f64; 3]) -> FlightSample {
    FlightSample {
        air_e_ms: s.air_e_ms - g[0],
        air_n_ms: s.air_n_ms - g[1],
        climb_ms: s.climb_ms - g[2],
        ..*s
    }
}

/// Distance the drone moves through the air during a sample (at least 1 m).
fn air_distance(s: &FlightSample) -> f64 {
    (s.air_e_ms.hypot(s.air_n_ms).hypot(s.climb_ms) * s.dt_s).max(1.0)
}

/// What a design can withstand.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    pub gust_ms: f64,
    pub vertical_gust_ms: f64,
    pub usable_wh: f64,
}

pub fn limits(c: &Candidate, rho: f64) -> Limits {
    Limits {
        gust_ms: gust_tolerance(c, rho),
        vertical_gust_ms: vertical_gust_tolerance(c, rho),
        usable_wh: usable_energy_wh(c.battery),
    }
}

/// One flight of the mission through random gusts; whether it completes.
pub fn trial(c: &Candidate, samples: &[FlightSample], lim: &Limits, rng: &mut StdRng) -> bool {
    let (mut z, mut used_wh) = ([0.0; 3], 0.0);
    let mut corr = [0.0; 3];
    for s in samples {
        z = next_state(z, corr, rng);
        corr = correlations(air_distance(s), s.agl_m);
        let g = gust(z, gust_sigmas(s));
        let p = perturb(s, g);
        if p.air_e_ms.hypot(p.air_n_ms) > lim.gust_ms || g[2].abs() > lim.vertical_gust_ms {
            return false;
        }
        match fly_step(c, &p) {
            Ok(step) => used_wh += step.drawn_wh(s.dt_s),
            Err(_) => return false,
        }
    }
    used_wh <= lim.usable_wh
}

/// Share of `TRIALS` random flights that complete, with tolerances at air density `rho`.
pub fn success_probability(c: &Candidate, samples: &[FlightSample], rho: f64) -> f64 {
    let lim = limits(c, rho);
    let ok = (0..TRIALS)
        .into_par_iter()
        .filter(|k| {
            trial(
                c,
                samples,
                &lim,
                &mut StdRng::seed_from_u64(SEED + *k as u64),
            )
        })
        .count();
    ok as f64 / TRIALS as f64
}

#[cfg(test)]
mod tests {
    use super::super::candidate::tests::Parts;
    use super::super::mission::tests::mission;
    use super::*;

    #[test]
    fn normal_draws_have_unit_variance() {
        let mut rng = StdRng::seed_from_u64(1);
        let draws: Vec<f64> = (0..20_000).map(|_| normal(&mut rng)).collect();
        let mean = draws.iter().sum::<f64>() / draws.len() as f64;
        let var = draws.iter().map(|d| (d - mean).powi(2)).sum::<f64>() / draws.len() as f64;
        assert!(
            mean.abs() < 0.03 && (var - 1.0).abs() < 0.05,
            "{mean} {var}"
        );
    }

    #[test]
    fn gauss_markov_gusts_keep_their_intensity_and_correlation() {
        let mut rng = StdRng::seed_from_u64(2);
        let (sigma, corr) = ([2.0, 2.0, 1.0], [0.8, 0.8, 0.5]);
        let (mut z, mut g) = ([0.0; 3], [0.0; 3]);
        let (mut sum_sq, mut lag) = (0.0, 0.0);
        let n = 50_000;
        for _ in 0..n {
            z = next_state(z, corr, &mut rng);
            let next = gust(z, sigma);
            sum_sq += next[0] * next[0];
            lag += next[0] * g[0];
            g = next;
        }
        let var = sum_sq / n as f64;
        assert!((var - 4.0).abs() < 0.3, "{var}");
        assert!((lag / sum_sq - 0.8).abs() < 0.03);
    }

    #[test]
    fn a_change_in_intensity_applies_at_once() {
        let z = [0.5, -1.0, 2.0];
        assert_eq!(gust(z, [1.0, 1.0, 1.0]), z);
        assert_eq!(gust(z, [4.0, 4.0, 0.5]), [2.0, -4.0, 1.0]);
    }

    #[test]
    fn gusts_follow_the_forecast_and_the_dryden_scales() {
        let s = mission()[5];
        // Forecast gust excess 3 m/s exceeds Dryden 3-sigma at 5 m/s mean wind.
        let [h, _, w] = gust_sigmas(&s);
        assert!((h - 1.0).abs() < 1e-12);
        assert!((w - 0.5).abs() < 1e-12);
        let near = correlations(10.0, 50.0);
        let far = correlations(500.0, 50.0);
        assert!(near[0] > far[0] && near[2] > far[2] && far[2] < 0.01);
        let p = perturb(&s, [1.0, -2.0, 0.5]);
        assert_eq!((p.air_e_ms, p.air_n_ms, p.climb_ms), (-6.0, 12.0, -0.5));
    }

    #[test]
    fn a_450_quad_completes_the_mission_in_light_turbulence() {
        let parts = Parts::quad_450();
        let c = parts.candidate();
        let samples = mission();
        assert!(success_probability(&c, &samples, 1.05) >= REQUIRED_SUCCESS);
        let stormy: Vec<FlightSample> = samples
            .iter()
            .map(|s| FlightSample {
                gust_ms: 45.0,
                ..*s
            })
            .collect();
        assert!(success_probability(&c, &stormy, 1.05) < 0.5);
    }
}
