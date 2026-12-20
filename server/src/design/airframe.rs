//! Quadcopter geometry: rotor layout, propeller clearance and the motor mixer.

use super::bemt::INCH_M;
use crate::drone::{Frame, Propeller};

/// Gap kept between neighboring propeller tips.
pub const PROP_CLEARANCE_M: f64 = 0.02;

/// Mass, drag and size of an aircraft in flight.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Craft {
    pub mass_kg: f64,
    pub drag_area_m2: f64,
    pub arm_m: f64,
}

/// Rotor positions (forward, left) in meters, in ArduPilot quad-X order: 1 front-right (CCW),
/// 2 rear-left (CCW), 3 front-left (CW), 4 rear-right (CW).
pub fn rotor_positions(arm_m: f64) -> [[f64; 2]; 4] {
    let a = arm_m / std::f64::consts::SQRT_2;
    [[a, -a], [-a, a], [a, a], [-a, -a]]
}

/// Whether the propeller is allowed by the frame and clears its neighbors (in an X layout,
/// neighboring motors are `arm * sqrt(2)` apart).
pub fn prop_fits(frame: &Frame, prop: &Propeller) -> bool {
    let spacing = frame.arm_length_mm / 1000.0 * std::f64::consts::SQRT_2;
    prop.diameter_in <= frame.max_prop_in && prop.diameter_in * INCH_M + PROP_CLEARANCE_M <= spacing
}

/// Rotor thrusts giving `thrust_n` in total and cancelling the aerodynamic moment `moment`
/// (about the forward and left axes, N m). Equal-and-opposite spin pairs keep the yaw balanced.
pub fn mix(thrust_n: f64, moment: [f64; 2], arm_m: f64) -> [f64; 4] {
    let positions = rotor_positions(arm_m);
    let a2 = 4.0 * (arm_m / std::f64::consts::SQRT_2).powi(2);
    positions.map(|[x, y]| (thrust_n / 4.0 - moment[0] * y / a2 + moment[1] * x / a2).max(0.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(arm_length_mm: f64, max_prop_in: f64) -> Frame {
        Frame {
            id: "f".into(),
            name: "F".into(),
            material: "carbon".into(),
            arm_length_mm,
            max_prop_in,
            drag_area_m2: 0.03,
            mass_g: 300.0,
            price_usd: 30.0,
        }
    }

    fn prop(diameter_in: f64) -> Propeller {
        Propeller {
            diameter_in,
            ..super::super::bemt::tests::apc_10x47()
        }
    }

    #[test]
    fn props_must_clear_each_other_and_suit_the_frame() {
        // 225 mm arms put neighboring motors 318 mm apart.
        assert!(prop_fits(&frame(225.0, 12.0), &prop(10.0)));
        assert!(!prop_fits(&frame(225.0, 12.0), &prop(12.0)));
        assert!(!prop_fits(&frame(400.0, 10.0), &prop(11.0)));
    }

    #[test]
    fn mixer_shares_thrust_and_cancels_moments() {
        let arm = 0.25;
        let moment = [0.3, -0.2];
        let t = mix(20.0, moment, arm);
        assert!((t.iter().sum::<f64>() - 20.0).abs() < 1e-12);
        // Rotor thrust (along body up) at (x, y) gives moment (y T, -x T); it cancels `moment`.
        let pos = rotor_positions(arm);
        let mx: f64 = pos.iter().zip(t).map(|(p, ti)| p[1] * ti).sum();
        let my: f64 = pos.iter().zip(t).map(|(p, ti)| -p[0] * ti).sum();
        assert!((mx + moment[0]).abs() < 1e-12 && (my + moment[1]).abs() < 1e-12);
        // Yaw: rotors 1 and 2 spin one way, 3 and 4 the other, with torque proportional to thrust.
        assert!(((t[0] + t[1]) - (t[2] + t[3])).abs() < 1e-12);
        assert_eq!(mix(8.0, [0.0, 0.0], arm), [2.0; 4]);
    }
}
