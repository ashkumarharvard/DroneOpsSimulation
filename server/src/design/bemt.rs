//! Propeller thrust and torque from blade element momentum theory (BEMT).
//!
//! Each blade section's lift and drag (from its pitch angle and the local inflow) is balanced
//! against the axial momentum the annulus it sweeps gives the air, with Prandtl tip loss. Swirl
//! is neglected. The results are tabulated as thrust and power coefficients against advance
//! ratio, so a rotor's speed for a thrust is found without re-running BEMT.

use crate::drone::Propeller;
use std::f64::consts::PI;

pub const INCH_M: f64 = 0.0254;
/// Blades start at this fraction of the radius.
const HUB_RATIO: f64 = 0.15;
const ELEMENTS: usize = 24;
/// Section lift slope (per radian), zero-lift angle and stall lift of a thin cambered airfoil.
const LIFT_SLOPE: f64 = 5.7;
const ZERO_LIFT_ANGLE: f64 = -0.05;
const MAX_LIFT: f64 = 1.2;
/// Section drag rises as `cd0 + DRAG_RISE * cl^2`.
const DRAG_RISE: f64 = 0.02;
/// Highest speed tried, in revolutions per second (30,000 rpm).
pub const MAX_REV_S: f64 = 500.0;
const SEA_LEVEL_DENSITY: f64 = 1.225;
const TABLE_REV_S: f64 = 100.0;
const J_STEP: f64 = 0.02;
const J_MAX: f64 = 1.2;

/// A propeller blade's geometry and section drag.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Blade {
    pub radius_m: f64,
    pub blades: f64,
    pub chord_75_m: f64,
    pub pitch_m: f64,
    pub cd0: f64,
}

impl Blade {
    pub fn new(p: &Propeller) -> Self {
        let radius_m = p.diameter_in * INCH_M / 2.0;
        Blade {
            radius_m,
            blades: f64::from(p.blades),
            chord_75_m: p.chord_ratio * radius_m,
            pitch_m: p.pitch_in * INCH_M,
            cd0: p.cd0,
        }
    }

    /// Chord at radius `r`, tapering toward the tip.
    pub fn chord(&self, r: f64) -> f64 {
        self.chord_75_m * (1.3 - 0.4 * r / self.radius_m)
    }

    /// Geometric pitch angle at radius `r`.
    pub fn pitch_angle(&self, r: f64) -> f64 {
        (self.pitch_m / (2.0 * PI * r)).atan()
    }
}

/// Section lift and drag coefficients at angle of attack `alpha` (radians).
pub fn section_coefficients(alpha: f64, cd0: f64) -> (f64, f64) {
    let attached = LIFT_SLOPE * (alpha - ZERO_LIFT_ANGLE);
    let cl = attached.clamp(-MAX_LIFT, MAX_LIFT);
    // Beyond stall the lift stays flat and drag grows quickly.
    let stalled = (attached.abs() - MAX_LIFT).max(0.0) / LIFT_SLOPE;
    (cl, cd0 + DRAG_RISE * cl * cl + 2.0 * stalled.sin().powi(2))
}

/// Prandtl's tip-loss factor at radius fraction `x` with inflow angle `phi`.
pub fn tip_loss(blades: f64, x: f64, phi: f64) -> f64 {
    let f = blades * (1.0 - x) / (2.0 * x * phi.sin().abs().max(1e-6));
    (2.0 / PI * (-f).exp().acos()).max(1e-3)
}

/// Thrust and torque per meter of span (all blades) at radius `r`, and the inflow angle, for
/// axial speed `v` and induced speed `vi`.
fn blade_element(b: &Blade, r: f64, omega: f64, v: f64, vi: f64, rho: f64) -> (f64, f64, f64) {
    let (axial, tangential) = (v + vi, omega * r);
    let phi = axial.atan2(tangential);
    let (cl, cd) = section_coefficients(b.pitch_angle(r) - phi, b.cd0);
    let q = 0.5 * rho * (axial * axial + tangential * tangential) * b.blades * b.chord(r);
    let thrust = q * (cl * phi.cos() - cd * phi.sin());
    let torque = q * (cl * phi.sin() + cd * phi.cos()) * r;
    (thrust, torque, phi)
}

/// Thrust per meter of span that the momentum given to the annulus at `r` accounts for.
fn momentum_thrust(b: &Blade, r: f64, v: f64, vi: f64, rho: f64, phi: f64) -> f64 {
    let f = tip_loss(b.blades, r / b.radius_m, phi);
    4.0 * PI * r * rho * (v + vi) * vi * f
}

/// Induced axial speed at `r` balancing blade and momentum thrust (bisection; the blade thrust
/// falls and the momentum thrust rises with it).
pub fn induced_velocity(b: &Blade, r: f64, omega: f64, v: f64, rho: f64) -> f64 {
    let residual = |vi: f64| {
        let (thrust, _, phi) = blade_element(b, r, omega, v, vi, rho);
        thrust - momentum_thrust(b, r, v, vi, rho, phi)
    };
    if residual(0.0) <= 0.0 {
        return 0.0;
    }
    let (mut lo, mut hi) = (0.0, omega * r + v + 1.0);
    for _ in 0..50 {
        let mid = 0.5 * (lo + hi);
        if residual(mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// Rotor thrust (N) and torque (N m) at angular speed `omega` (rad/s) with the air flowing
/// through the disk at `v_axial` (m/s, positive as in a climb). Descent inflow is treated as
/// hover, which is conservative and avoids the vortex ring state.
pub fn rotor_loads(b: &Blade, omega: f64, v_axial: f64, rho: f64) -> (f64, f64) {
    let v = v_axial.max(0.0);
    let r0 = HUB_RATIO * b.radius_m;
    let dr = (b.radius_m - r0) / ELEMENTS as f64;
    (0..ELEMENTS)
        .map(|i| {
            let r = r0 + (i as f64 + 0.5) * dr;
            let vi = induced_velocity(b, r, omega, v, rho);
            let (thrust, torque, _) = blade_element(b, r, omega, v, vi, rho);
            (thrust * dr, torque * dr)
        })
        .fold((0.0, 0.0), |(t, q), (dt, dq)| (t + dt, q + dq))
}

/// A propeller's thrust and power coefficients (`T = ct rho n^2 D^4`, `P = cp rho n^3 D^5`,
/// with `n` in revolutions per second) against advance ratio `J = V / (n D)`.
#[derive(Debug, Clone, PartialEq)]
pub struct PropTable {
    pub diameter_m: f64,
    ct: Vec<f64>,
    cp: Vec<f64>,
}

impl PropTable {
    pub fn new(p: &Propeller) -> Self {
        let blade = Blade::new(p);
        let (n, d, rho) = (TABLE_REV_S, 2.0 * blade.radius_m, SEA_LEVEL_DENSITY);
        let points = (J_MAX / J_STEP).round() as usize + 1;
        let (ct, cp) = (0..points)
            .map(|k| {
                let (thrust, torque) =
                    rotor_loads(&blade, 2.0 * PI * n, k as f64 * J_STEP * n * d, rho);
                (
                    thrust / (rho * n * n * d.powi(4)),
                    2.0 * PI * torque / (rho * n * n * d.powi(5)),
                )
            })
            .unzip();
        PropTable {
            diameter_m: d,
            ct,
            cp,
        }
    }

    /// Thrust and power coefficients at advance ratio `j` (clamped to the table).
    pub fn coefficients(&self, j: f64) -> (f64, f64) {
        let last = self.ct.len() - 1;
        let x = (j.max(0.0) / J_STEP).min(last as f64);
        let i = (x.floor() as usize).min(last - 1);
        let f = x - i as f64;
        let lerp = |v: &[f64]| v[i] + (v[i + 1] - v[i]) * f;
        (lerp(&self.ct), lerp(&self.cp))
    }

    fn advance_ratio(&self, rev_s: f64, v: f64) -> f64 {
        v.max(0.0) / (rev_s * self.diameter_m)
    }

    /// Thrust at `rev_s` revolutions per second with axial inflow `v`.
    pub fn thrust(&self, rev_s: f64, v: f64, rho: f64) -> f64 {
        if rev_s <= 0.0 {
            return 0.0;
        }
        let (ct, _) = self.coefficients(self.advance_ratio(rev_s, v));
        ct * rho * rev_s * rev_s * self.diameter_m.powi(4)
    }

    /// Shaft power at `rev_s` revolutions per second with axial inflow `v`.
    pub fn power(&self, rev_s: f64, v: f64, rho: f64) -> f64 {
        if rev_s <= 0.0 {
            return 0.0;
        }
        let (_, cp) = self.coefficients(self.advance_ratio(rev_s, v));
        cp * rho * rev_s.powi(3) * self.diameter_m.powi(5)
    }

    /// Slowest speed (rev/s) giving `thrust`, or `None` above `MAX_REV_S`.
    pub fn speed_for_thrust(&self, thrust: f64, v: f64, rho: f64) -> Option<f64> {
        if thrust <= 0.0 {
            return Some(0.0);
        }
        if self.thrust(MAX_REV_S, v, rho) < thrust {
            return None;
        }
        let (mut lo, mut hi) = (0.0, MAX_REV_S);
        for _ in 0..50 {
            let mid = 0.5 * (lo + hi);
            if self.thrust(mid, v, rho) < thrust {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Some(hi)
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// APC 10x4.7SF.
    pub fn apc_10x47() -> Propeller {
        Propeller {
            id: "apc-10x47sf".into(),
            name: "APC 10x4.7SF".into(),
            material: "nylon".into(),
            diameter_in: 10.0,
            pitch_in: 4.7,
            blades: 2,
            chord_ratio: 0.15,
            cd0: 0.012,
            mass_g: 20.0,
            price_usd: 5.5,
        }
    }

    #[test]
    fn static_coefficients_match_measured_apc_data() {
        // UIUC propeller database: static CT about 0.11 and CP about 0.045 for the APC 10x4.7SF.
        let table = PropTable::new(&apc_10x47());
        let (ct, cp) = table.coefficients(0.0);
        assert!((0.08..0.14).contains(&ct), "ct {ct}");
        assert!((0.03..0.06).contains(&cp), "cp {cp}");
    }

    #[test]
    fn thrust_falls_with_advance_ratio() {
        let table = PropTable::new(&apc_10x47());
        let ct: Vec<f64> = [0.0, 0.2, 0.4, 0.6]
            .map(|j| table.coefficients(j).0)
            .to_vec();
        assert!(ct.windows(2).all(|w| w[1] < w[0]), "{ct:?}");
        // Past the pitch-speed advance ratio (pitch / diameter, about 0.47) the thrust is gone.
        assert!(table.coefficients(0.6).0 < 0.02);
    }

    #[test]
    fn thrust_scales_with_density_and_speed_squared() {
        let table = PropTable::new(&apc_10x47());
        let t = table.thrust(100.0, 0.0, 1.225);
        assert!((table.thrust(200.0, 0.0, 1.225) / t - 4.0).abs() < 1e-9);
        assert!((table.thrust(100.0, 0.0, 1.0) / t - 1.0 / 1.225).abs() < 1e-9);
    }

    #[test]
    fn speed_for_thrust_inverts_thrust() {
        let table = PropTable::new(&apc_10x47());
        let n = table.speed_for_thrust(5.0, 3.0, 1.1).unwrap();
        assert!((table.thrust(n, 3.0, 1.1) - 5.0).abs() < 1e-6);
        assert_eq!(table.speed_for_thrust(0.0, 0.0, 1.2), Some(0.0));
        assert_eq!(table.speed_for_thrust(1e5, 0.0, 1.2), None);
    }

    #[test]
    fn tip_loss_vanishes_at_the_tip_only() {
        assert!(tip_loss(2.0, 0.5, 0.1) > 0.99);
        assert!(tip_loss(2.0, 0.999, 0.1) < 0.2);
    }

    #[test]
    fn stalled_sections_lose_lift_slope_and_gain_drag() {
        let (cl, cd) = section_coefficients(0.0, 0.01);
        assert!((cl - LIFT_SLOPE * 0.05).abs() < 1e-12 && cd > 0.01);
        let (cl_stall, cd_stall) = section_coefficients(0.5, 0.01);
        assert_eq!(cl_stall, MAX_LIFT);
        assert!(cd_stall > 0.1);
    }

    #[test]
    fn induced_velocity_matches_momentum_theory_in_hover() {
        // Ideal hover: T = 2 rho A vi^2, so the mean induced speed is sqrt(T / (2 rho A)).
        let blade = Blade::new(&apc_10x47());
        let omega = 2.0 * PI * 100.0;
        let (thrust, _) = rotor_loads(&blade, omega, 0.0, 1.225);
        let area = PI * blade.radius_m.powi(2);
        let ideal = (thrust / (2.0 * 1.225 * area)).sqrt();
        let vi = induced_velocity(&blade, 0.7 * blade.radius_m, omega, 0.0, 1.225);
        assert!((vi / ideal - 1.0).abs() < 0.5, "vi {vi} ideal {ideal}");
    }
}
