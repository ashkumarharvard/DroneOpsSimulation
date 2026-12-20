//! Steady-flight forces: weight, body drag and the rotor thrusts that balance them.

use super::airframe::{mix, Craft};

pub const G: f64 = 9.806_65;
/// Height of the center of drag above the center of gravity; body drag there pitches the
/// aircraft, and the rotors must cancel it.
pub const DRAG_CENTER_HEIGHT_M: f64 = 0.03;

/// Total and per-rotor thrust, and the axial speed of the air through the rotor disks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Loads {
    pub thrust_n: f64,
    pub rotor_thrust_n: [f64; 4],
    pub axial_inflow_ms: f64,
}

/// Body drag (east, north) for velocity `air` (east, north) relative to the air.
pub fn drag(rho: f64, drag_area_m2: f64, air: [f64; 2]) -> [f64; 2] {
    let k = -0.5 * rho * drag_area_m2 * air[0].hypot(air[1]);
    air.map(|c| k * c)
}

/// An east/north vector in body axes (forward, left) for heading `heading_deg`.
pub fn to_body(v: [f64; 2], heading_deg: f64) -> [f64; 2] {
    let (s, c) = heading_deg.to_radians().sin_cos();
    [v[0] * s + v[1] * c, -v[0] * c + v[1] * s]
}

/// Moment (about the forward and left axes) of body drag acting above the center of gravity.
pub fn drag_moment(drag_body: [f64; 2]) -> [f64; 2] {
    [
        -DRAG_CENTER_HEIGHT_M * drag_body[1],
        DRAG_CENTER_HEIGHT_M * drag_body[0],
    ]
}

/// Thrust needed to fly steadily with velocity `air` relative to the air, climbing at `climb_ms`
/// and facing `heading_deg`. The thrust tilts to balance the weight and the drag; the air passes
/// through the tilted disks at the component of the flight velocity along the thrust.
pub fn steady_loads(c: &Craft, rho: f64, air: [f64; 2], climb_ms: f64, heading_deg: f64) -> Loads {
    let weight = c.mass_kg * G;
    let d = drag(rho, c.drag_area_m2, air);
    let d_mag = d[0].hypot(d[1]);
    let thrust_n = weight.hypot(d_mag);
    let axial_inflow_ms = (d_mag * air[0].hypot(air[1]) + weight * climb_ms) / thrust_n;
    let moment = drag_moment(to_body(d, heading_deg));
    Loads {
        thrust_n,
        rotor_thrust_n: mix(thrust_n, moment, c.arm_m),
        axial_inflow_ms,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CRAFT: Craft = Craft {
        mass_kg: 1.5,
        drag_area_m2: 0.04,
        arm_m: 0.25,
    };

    #[test]
    fn hover_shares_the_weight_equally() {
        let l = steady_loads(&CRAFT, 1.2, [0.0, 0.0], 0.0, 0.0);
        assert!((l.thrust_n - 1.5 * G).abs() < 1e-12);
        assert!(l
            .rotor_thrust_n
            .iter()
            .all(|t| (t - 1.5 * G / 4.0).abs() < 1e-12));
        assert_eq!(l.axial_inflow_ms, 0.0);
    }

    #[test]
    fn body_axes_follow_the_heading() {
        let east = [1.0, 0.0];
        let close = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).abs() + (a[1] - b[1]).abs() < 1e-12;
        assert!(close(to_body(east, 90.0), [1.0, 0.0]));
        assert!(close(to_body(east, 0.0), [0.0, -1.0]));
        assert!(close(to_body([0.0, 1.0], 0.0), [1.0, 0.0]));
    }

    #[test]
    fn forward_flight_tilts_thrust_and_loads_the_rear_rotors() {
        // Flying north at 12 m/s relative to the air, facing north.
        let l = steady_loads(&CRAFT, 1.2, [0.0, 12.0], 0.0, 0.0);
        let d = 0.5 * 1.2 * 0.04 * 144.0;
        assert!((l.thrust_n - (1.5 * G).hypot(d)).abs() < 1e-9);
        assert!((l.axial_inflow_ms - d * 12.0 / l.thrust_n).abs() < 1e-9);
        let [front_right, rear_left, front_left, rear_right] = l.rotor_thrust_n;
        assert!(rear_left > front_left && rear_right > front_right);
        assert!((front_right - front_left).abs() < 1e-12);
    }

    #[test]
    fn crosswind_loads_the_downwind_side() {
        // Facing north in a wind from the east: drag pushes toward the west, on the left.
        let l = steady_loads(&CRAFT, 1.2, [-10.0, 0.0], 0.0, 0.0);
        let [front_right, _, front_left, _] = l.rotor_thrust_n;
        assert!(front_left != front_right);
    }

    #[test]
    fn climbing_pushes_air_through_the_disk() {
        let l = steady_loads(&CRAFT, 1.2, [0.0, 0.0], 2.0, 0.0);
        assert!((l.axial_inflow_ms - 2.0).abs() < 1e-12);
    }
}
