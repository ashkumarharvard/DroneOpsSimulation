//! A rotor's propulsion chain: propeller (BEMT table), motor, speed controller and battery.

use super::bemt::{PropTable, MAX_REV_S};
use super::electric::{
    battery_current, esc_input_power, loaded_voltage, max_current, motor_point, MAX_DUTY,
};
use crate::drone::{Battery, Esc, Motor};
use std::f64::consts::PI;

/// A rotor's operating point.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RotorState {
    pub rpm: f64,
    pub thrust_n: f64,
    pub current_a: f64,
    pub voltage_v: f64,
    /// Battery power drawn for this rotor.
    pub input_power_w: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct Powertrain<'a> {
    pub table: &'a PropTable,
    pub motor: &'a Motor,
    pub esc: &'a Esc,
    pub battery: &'a Battery,
}

impl Powertrain<'_> {
    /// The rotor turning at `rev_s` revolutions per second with axial inflow `v`.
    pub fn at_speed(&self, rev_s: f64, v: f64, rho: f64) -> RotorState {
        let power = self.table.power(rev_s, v, rho).max(0.0);
        let torque = if rev_s > 0.0 {
            power / (2.0 * PI * rev_s)
        } else {
            0.0
        };
        let rpm = 60.0 * rev_s;
        let m = motor_point(self.motor, torque, rpm);
        RotorState {
            rpm,
            thrust_n: self.table.thrust(rev_s, v, rho),
            current_a: m.current_a,
            voltage_v: m.voltage_v,
            input_power_w: esc_input_power(self.esc, m.power_w()),
        }
    }

    /// The rotor making `thrust_n`, if the propeller can at any speed.
    pub fn for_thrust(&self, thrust_n: f64, v: f64, rho: f64) -> Option<RotorState> {
        let rev_s = self.table.speed_for_thrust(thrust_n, v, rho)?;
        Some(self.at_speed(rev_s, v, rho))
    }

    /// Battery current while the rotors and `other_power_w` of electronics run, or `None`
    /// past the battery's limit.
    pub fn battery_current(&self, rotors: &[RotorState], other_power_w: f64) -> Option<f64> {
        let power: f64 = rotors.iter().map(|r| r.input_power_w).sum::<f64>() + other_power_w;
        let current = battery_current(self.battery, power);
        (current <= max_current(self.battery)).then_some(current)
    }

    /// Whether the rotors stay within the motor, speed-controller and battery current limits,
    /// with enough battery voltage left after its sag.
    pub fn within_limits(&self, rotors: &[RotorState], other_power_w: f64) -> bool {
        let Some(current) = self.battery_current(rotors, other_power_w) else {
            return false;
        };
        let supply = loaded_voltage(self.battery, current) * MAX_DUTY;
        let max_motor_current = self.motor.max_current_a.min(self.esc.max_current_a);
        rotors
            .iter()
            .all(|r| r.current_a <= max_motor_current && r.voltage_v <= supply)
    }

    /// Fastest state all four rotors can hold together at full throttle.
    pub fn max_state(&self, v: f64, rho: f64, other_power_w: f64) -> RotorState {
        let ok = |rev_s: f64| self.within_limits(&[self.at_speed(rev_s, v, rho); 4], other_power_w);
        let (mut lo, mut hi) = (0.0, MAX_REV_S);
        if ok(hi) {
            return self.at_speed(hi, v, rho);
        }
        for _ in 0..40 {
            let mid = 0.5 * (lo + hi);
            if ok(mid) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        self.at_speed(lo, v, rho)
    }
}

#[cfg(test)]
mod tests {
    use super::super::bemt::tests::apc_10x47;
    use super::super::electric::open_voltage;
    use super::super::electric::tests::{battery, esc, motor};
    use super::*;

    #[test]
    fn rotor_for_thrust_is_consistent() {
        let (table, m, e, b) = (PropTable::new(&apc_10x47()), motor(), esc(), battery());
        let pt = Powertrain {
            table: &table,
            motor: &m,
            esc: &e,
            battery: &b,
        };
        let s = pt.for_thrust(4.0, 0.0, 1.225).unwrap();
        assert!((s.thrust_n - 4.0).abs() < 1e-6);
        assert!(s.rpm > 3000.0 && s.rpm < 9000.0, "{}", s.rpm);
        // Electrical power exceeds shaft power.
        let shaft = table.power(s.rpm / 60.0, 0.0, 1.225);
        assert!(s.input_power_w > shaft);
    }

    #[test]
    fn max_state_is_limited_by_voltage_or_current() {
        let (table, m, e, b) = (PropTable::new(&apc_10x47()), motor(), esc(), battery());
        let pt = Powertrain {
            table: &table,
            motor: &m,
            esc: &e,
            battery: &b,
        };
        let max = pt.max_state(0.0, 1.225, 5.0);
        assert!(pt.within_limits(&[max; 4], 5.0));
        let faster = pt.at_speed(max.rpm / 60.0 * 1.01, 0.0, 1.225);
        assert!(!pt.within_limits(&[faster; 4], 5.0));
        // The 920 kV motor on 4S cannot spin faster than its unloaded speed.
        assert!(max.rpm < 920.0 * open_voltage(&b));
        // Thin air lets the propeller spin faster but makes less thrust.
        let thin = pt.max_state(0.0, 0.9, 5.0);
        assert!(thin.thrust_n < max.thrust_n);
    }
}
