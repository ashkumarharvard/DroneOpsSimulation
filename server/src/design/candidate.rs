//! One combination of off-the-shelf parts.

use super::airframe::{prop_fits, Craft};
use super::bemt::PropTable;
use super::powertrain::Powertrain;
use crate::drone::{Avionics, Battery, DesignRow, Esc, Frame, Motor, Propeller};

pub const ROTORS: f64 = 4.0;

/// The electronics every design carries, added up.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AvionicsTotal {
    pub mass_kg: f64,
    pub power_w: f64,
    pub price_usd: f64,
}

impl AvionicsTotal {
    pub fn of(items: &[Avionics]) -> Self {
        items.iter().fold(Self::default(), |t, a| AvionicsTotal {
            mass_kg: t.mass_kg + a.mass_g / 1000.0,
            power_w: t.power_w + a.power_w,
            price_usd: t.price_usd + a.price_usd,
        })
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Candidate<'a> {
    pub frame: &'a Frame,
    pub motor: &'a Motor,
    pub esc: &'a Esc,
    pub prop: &'a Propeller,
    pub table: &'a PropTable,
    pub battery: &'a Battery,
    pub avionics: &'a AvionicsTotal,
    pub cargo_kg: f64,
}

impl Candidate<'_> {
    /// Takeoff mass, cargo included.
    pub fn mass_kg(&self) -> f64 {
        let per_rotor = self.motor.mass_g + self.esc.mass_g + self.prop.mass_g;
        (self.frame.mass_g + ROTORS * per_rotor + self.battery.mass_g) / 1000.0
            + self.avionics.mass_kg
            + self.cargo_kg
    }

    pub fn cost_usd(&self) -> f64 {
        let per_rotor = self.motor.price_usd + self.esc.price_usd + self.prop.price_usd;
        self.frame.price_usd + ROTORS * per_rotor + self.battery.price_usd + self.avionics.price_usd
    }

    pub fn craft(&self) -> Craft {
        Craft {
            mass_kg: self.mass_kg(),
            drag_area_m2: self.frame.drag_area_m2,
            arm_m: self.frame.arm_length_mm / 1000.0,
        }
    }

    pub fn powertrain(&self) -> Powertrain<'_> {
        Powertrain {
            table: self.table,
            motor: self.motor,
            esc: self.esc,
            battery: self.battery,
        }
    }

    /// Whether the parts work together, before any flying.
    pub fn compatibility(&self) -> Result<(), &'static str> {
        let cells = self.battery.cells;
        if !(self.motor.min_cells..=self.motor.max_cells).contains(&cells) {
            return Err("battery voltage outside the motor rating");
        }
        if !(self.esc.min_cells..=self.esc.max_cells).contains(&cells) {
            return Err("battery voltage outside the ESC rating");
        }
        if self.prop.diameter_in > self.motor.max_prop_in {
            return Err("propeller too large for the motor");
        }
        if !prop_fits(self.frame, self.prop) {
            return Err("propeller does not fit the frame");
        }
        Ok(())
    }

    /// The design's row with its parts, cost and mass; metrics are filled in by the evaluation.
    pub fn row(&self) -> DesignRow {
        DesignRow {
            cost_usd: self.cost_usd(),
            mass_kg: self.mass_kg(),
            frame: self.frame.id.clone(),
            motor: self.motor.id.clone(),
            esc: self.esc.id.clone(),
            propeller: self.prop.id.clone(),
            battery: self.battery.id.clone(),
            ..DesignRow::default()
        }
    }
}

#[cfg(test)]
pub mod tests {
    use super::super::bemt::tests::apc_10x47;
    use super::super::electric::tests::{battery, esc, motor};
    use super::*;

    pub struct Parts {
        pub frame: Frame,
        pub motor: Motor,
        pub esc: Esc,
        pub prop: Propeller,
        pub table: PropTable,
        pub battery: Battery,
        pub avionics: AvionicsTotal,
    }

    impl Parts {
        /// A 450-class quadcopter: 10 inch props, 920 kV motors, 4S 5200 mAh.
        pub fn quad_450() -> Self {
            let prop = apc_10x47();
            Parts {
                frame: Frame {
                    id: "f450".into(),
                    name: "F450".into(),
                    material: "glass fiber".into(),
                    arm_length_mm: 225.0,
                    max_prop_in: 10.0,
                    drag_area_m2: 0.03,
                    mass_g: 282.0,
                    price_usd: 20.0,
                },
                motor: motor(),
                esc: esc(),
                table: PropTable::new(&prop),
                prop,
                battery: battery(),
                avionics: AvionicsTotal {
                    mass_kg: 0.2,
                    power_w: 4.5,
                    price_usd: 375.0,
                },
            }
        }

        pub fn candidate(&self) -> Candidate<'_> {
            Candidate {
                frame: &self.frame,
                motor: &self.motor,
                esc: &self.esc,
                prop: &self.prop,
                table: &self.table,
                battery: &self.battery,
                avionics: &self.avionics,
                cargo_kg: 0.0,
            }
        }
    }

    #[test]
    fn adds_up_four_rotors_and_the_rest() {
        let parts = Parts::quad_450();
        let c = parts.candidate();
        let mass = (282.0 + 4.0 * (55.0 + 10.0 + 20.0) + 470.0) / 1000.0 + 0.2;
        assert!((c.mass_kg() - mass).abs() < 1e-12);
        let cost = 20.0 + 4.0 * (45.0 + 15.0 + 5.5) + 60.0 + 375.0;
        assert!((c.cost_usd() - cost).abs() < 1e-9);
        assert_eq!(c.row().motor, "mn2212");
        assert!(c.compatibility().is_ok());
        let loaded = Candidate { cargo_kg: 0.5, ..c };
        assert!((loaded.mass_kg() - mass - 0.5).abs() < 1e-12);
        assert_eq!(loaded.cost_usd(), c.cost_usd());
    }

    #[test]
    fn rejects_mismatched_parts() {
        let mut parts = Parts::quad_450();
        parts.battery.cells = 6;
        assert_eq!(
            parts.candidate().compatibility(),
            Err("battery voltage outside the motor rating")
        );
        let mut parts = Parts::quad_450();
        parts.frame.max_prop_in = 9.0;
        assert_eq!(
            parts.candidate().compatibility(),
            Err("propeller does not fit the frame")
        );
    }

    #[test]
    fn avionics_are_summed() {
        let item = |mass_g, power_w, price_usd| Avionics {
            id: "a".into(),
            name: "A".into(),
            power_w,
            mass_g,
            price_usd,
        };
        let t = AvionicsTotal::of(&[item(50.0, 2.0, 100.0), item(30.0, 0.5, 40.0)]);
        assert_eq!(
            t,
            AvionicsTotal {
                mass_kg: 0.08,
                power_w: 2.5,
                price_usd: 140.0
            }
        );
    }
}
