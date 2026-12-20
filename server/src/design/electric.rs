//! Electrical side of the propulsion system: brushless motor, speed controller and battery.

use crate::drone::{Battery, Esc, Motor};
use std::f64::consts::PI;

/// Average lithium-polymer cell voltage over a discharge.
pub const CELL_NOMINAL_V: f64 = 3.7;
/// Highest speed-controller duty cycle (share of the battery voltage reaching the motor).
pub const MAX_DUTY: f64 = 0.95;
/// Share of the battery capacity a mission may use; the rest is the landing reserve.
pub const USABLE_CAPACITY: f64 = 0.8;

/// Motor torque per amp (N m / A) from its speed constant (rpm / V).
pub fn torque_constant(kv_rpm_per_v: f64) -> f64 {
    60.0 / (2.0 * PI * kv_rpm_per_v)
}

/// A motor's current and terminal voltage.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct MotorPoint {
    pub current_a: f64,
    pub voltage_v: f64,
}

impl MotorPoint {
    pub fn power_w(&self) -> f64 {
        self.current_a * self.voltage_v
    }
}

/// Current and voltage for a motor turning at `rpm` against `torque_nm`.
pub fn motor_point(m: &Motor, torque_nm: f64, rpm: f64) -> MotorPoint {
    let current_a = torque_nm.max(0.0) / torque_constant(m.kv_rpm_per_v) + m.no_load_current_a;
    MotorPoint {
        current_a,
        voltage_v: rpm / m.kv_rpm_per_v + current_a * m.resistance_ohm,
    }
}

/// Battery power the speed controller draws to deliver `motor_power_w`.
pub fn esc_input_power(esc: &Esc, motor_power_w: f64) -> f64 {
    motor_power_w / esc.efficiency
}

pub fn open_voltage(b: &Battery) -> f64 {
    f64::from(b.cells) * CELL_NOMINAL_V
}

fn resistance_ohm(b: &Battery) -> f64 {
    b.resistance_mohm / 1000.0
}

/// Terminal voltage while delivering `current_a`.
pub fn loaded_voltage(b: &Battery, current_a: f64) -> f64 {
    open_voltage(b) - current_a * resistance_ohm(b)
}

pub fn max_current(b: &Battery) -> f64 {
    b.c_rating * b.capacity_mah / 1000.0
}

pub fn energy_wh(b: &Battery) -> f64 {
    open_voltage(b) * b.capacity_mah / 1000.0
}

pub fn usable_energy_wh(b: &Battery) -> f64 {
    USABLE_CAPACITY * energy_wh(b)
}

/// Current delivering `power_w` through the pack's internal resistance (infinite if it cannot).
pub fn battery_current(b: &Battery, power_w: f64) -> f64 {
    let (v, r) = (open_voltage(b), resistance_ohm(b));
    if r <= 0.0 {
        return power_w / v;
    }
    let disc = v * v - 4.0 * r * power_w;
    if disc < 0.0 {
        f64::INFINITY
    } else {
        (v - disc.sqrt()) / (2.0 * r)
    }
}

#[cfg(test)]
pub mod tests {
    use super::*;

    pub fn motor() -> Motor {
        Motor {
            id: "mn2212".into(),
            name: "T-Motor MN2212 KV920".into(),
            kv_rpm_per_v: 920.0,
            resistance_ohm: 0.13,
            no_load_current_a: 0.4,
            max_current_a: 15.0,
            min_cells: 3,
            max_cells: 4,
            max_prop_in: 11.0,
            mass_g: 55.0,
            price_usd: 45.0,
        }
    }

    pub fn esc() -> Esc {
        Esc {
            id: "xrotor20".into(),
            name: "Hobbywing XRotor 20A".into(),
            max_current_a: 20.0,
            min_cells: 2,
            max_cells: 4,
            efficiency: 0.95,
            mass_g: 10.0,
            price_usd: 15.0,
        }
    }

    pub fn battery() -> Battery {
        Battery {
            id: "4s5200".into(),
            name: "Tattu 4S 5200mAh 35C".into(),
            cells: 4,
            capacity_mah: 5200.0,
            c_rating: 35.0,
            resistance_mohm: 16.0,
            mass_g: 470.0,
            price_usd: 60.0,
        }
    }

    #[test]
    fn motor_draws_no_load_current_plus_torque_current() {
        let m = motor();
        let kt = torque_constant(920.0);
        assert!((kt - 0.010_38).abs() < 1e-4);
        let p = motor_point(&m, 0.05, 6000.0);
        assert!((p.current_a - (0.05 / kt + 0.4)).abs() < 1e-12);
        assert!((p.voltage_v - (6000.0 / 920.0 + p.current_a * 0.13)).abs() < 1e-12);
        assert!((p.power_w() - p.current_a * p.voltage_v).abs() < 1e-12);
    }

    #[test]
    fn battery_sags_under_load() {
        let b = battery();
        assert!((open_voltage(&b) - 14.8).abs() < 1e-12);
        assert!((loaded_voltage(&b, 50.0) - 14.0).abs() < 1e-12);
        assert!((max_current(&b) - 182.0).abs() < 1e-9);
        assert!((usable_energy_wh(&b) - 0.8 * 14.8 * 5.2).abs() < 1e-9);
        let i = battery_current(&b, 300.0);
        assert!((i * loaded_voltage(&b, i) - 300.0).abs() < 1e-6);
        assert!(battery_current(&b, 1e6).is_infinite());
    }

    #[test]
    fn esc_losses_raise_battery_power() {
        assert!((esc_input_power(&esc(), 95.0) - 100.0).abs() < 1e-9);
    }
}
