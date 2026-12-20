//! The parts catalog: one CSV file per kind of part, read-only for the app and edited by hand.

use crate::drone::{Avionics, Battery, Catalog, Esc, Frame, Motor, Propeller};
use serde::de::DeserializeOwned;
use std::collections::HashSet;
use std::path::Path;

pub const PROPELLERS: &str = "propellers.csv";
pub const MOTORS: &str = "motors.csv";
pub const ESCS: &str = "escs.csv";
pub const BATTERIES: &str = "batteries.csv";
pub const FRAMES: &str = "frames.csv";
pub const AVIONICS: &str = "avionics.csv";

/// Reads and checks every catalog file in `dir`.
pub fn load(dir: &Path) -> Result<Catalog, String> {
    let catalog = Catalog {
        propellers: read(dir, PROPELLERS)?,
        motors: read(dir, MOTORS)?,
        escs: read(dir, ESCS)?,
        batteries: read(dir, BATTERIES)?,
        frames: read(dir, FRAMES)?,
        avionics: read(dir, AVIONICS)?,
    };
    validate(&catalog)?;
    Ok(catalog)
}

fn read<T: DeserializeOwned>(dir: &Path, file: &str) -> Result<Vec<T>, String> {
    let path = dir.join(file);
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    parse(&text).map_err(|e| format!("{file}: {e}"))
}

/// Parses CSV rows with a header line; `#` starts a comment line.
pub fn parse<T: DeserializeOwned>(text: &str) -> Result<Vec<T>, String> {
    csv::ReaderBuilder::new()
        .comment(Some(b'#'))
        .trim(csv::Trim::All)
        .from_reader(text.as_bytes())
        .deserialize()
        .collect::<Result<Vec<T>, _>>()
        .map_err(|e| e.to_string())
}

/// A catalog row: its id, the values that must be positive, and any other checks.
trait Row {
    fn id(&self) -> &str;
    fn positive(&self) -> Vec<(&'static str, f64)>;
    fn check(&self) -> Result<(), String> {
        Ok(())
    }
}

fn non_negative(v: f64) -> bool {
    v.is_finite() && v >= 0.0
}

fn cell_range(min: u32, max: u32) -> Result<(), String> {
    if min == 0 || min > max {
        return Err("min_cells must be at least 1 and at most max_cells".into());
    }
    Ok(())
}

impl Row for Propeller {
    fn id(&self) -> &str {
        &self.id
    }
    fn positive(&self) -> Vec<(&'static str, f64)> {
        vec![
            ("diameter_in", self.diameter_in),
            ("pitch_in", self.pitch_in),
            ("blades", f64::from(self.blades)),
            ("chord_ratio", self.chord_ratio),
            ("cd0", self.cd0),
            ("mass_g", self.mass_g),
        ]
    }
}

impl Row for Motor {
    fn id(&self) -> &str {
        &self.id
    }
    fn positive(&self) -> Vec<(&'static str, f64)> {
        vec![
            ("kv_rpm_per_v", self.kv_rpm_per_v),
            ("resistance_ohm", self.resistance_ohm),
            ("no_load_current_a", self.no_load_current_a),
            ("max_current_a", self.max_current_a),
            ("max_prop_in", self.max_prop_in),
            ("mass_g", self.mass_g),
        ]
    }
    fn check(&self) -> Result<(), String> {
        cell_range(self.min_cells, self.max_cells)
    }
}

impl Row for Esc {
    fn id(&self) -> &str {
        &self.id
    }
    fn positive(&self) -> Vec<(&'static str, f64)> {
        vec![
            ("max_current_a", self.max_current_a),
            ("efficiency", self.efficiency),
            ("mass_g", self.mass_g),
        ]
    }
    fn check(&self) -> Result<(), String> {
        if self.efficiency > 1.0 {
            return Err("efficiency must be at most 1".into());
        }
        cell_range(self.min_cells, self.max_cells)
    }
}

impl Row for Battery {
    fn id(&self) -> &str {
        &self.id
    }
    fn positive(&self) -> Vec<(&'static str, f64)> {
        vec![
            ("cells", f64::from(self.cells)),
            ("capacity_mah", self.capacity_mah),
            ("c_rating", self.c_rating),
            ("resistance_mohm", self.resistance_mohm),
            ("mass_g", self.mass_g),
        ]
    }
}

impl Row for Frame {
    fn id(&self) -> &str {
        &self.id
    }
    fn positive(&self) -> Vec<(&'static str, f64)> {
        vec![
            ("arm_length_mm", self.arm_length_mm),
            ("max_prop_in", self.max_prop_in),
            ("drag_area_m2", self.drag_area_m2),
            ("mass_g", self.mass_g),
        ]
    }
}

impl Row for Avionics {
    fn id(&self) -> &str {
        &self.id
    }
    fn positive(&self) -> Vec<(&'static str, f64)> {
        Vec::new()
    }
    fn check(&self) -> Result<(), String> {
        if !non_negative(self.power_w) || !non_negative(self.mass_g) {
            return Err("power_w and mass_g must not be negative".into());
        }
        Ok(())
    }
}

/// Checks every row of a file: unique, non-empty ids, positive values and row checks. Prices
/// must not be negative (checked separately, as every row has one).
fn check_rows<T: Row>(file: &str, rows: &[T], price: impl Fn(&T) -> f64) -> Result<(), String> {
    let mut seen = HashSet::new();
    for row in rows {
        let id = row.id();
        let fail = |e: String| format!("{file}, row \"{id}\": {e}");
        if id.is_empty() || !seen.insert(id) {
            return Err(fail("ids must be present and unique".into()));
        }
        if let Some((name, _)) = row
            .positive()
            .into_iter()
            .find(|(_, v)| !(*v > 0.0 && v.is_finite()))
        {
            return Err(fail(format!("{name} must be a positive number")));
        }
        if !non_negative(price(row)) {
            return Err(fail("price_usd must not be negative".into()));
        }
        row.check().map_err(fail)?;
    }
    Ok(())
}

fn not_empty<T>(file: &str, rows: &[T]) -> Result<(), String> {
    if rows.is_empty() {
        return Err(format!("{file} lists no parts"));
    }
    Ok(())
}

fn validate(c: &Catalog) -> Result<(), String> {
    check_rows(PROPELLERS, &c.propellers, |r| r.price_usd)?;
    check_rows(MOTORS, &c.motors, |r| r.price_usd)?;
    check_rows(ESCS, &c.escs, |r| r.price_usd)?;
    check_rows(BATTERIES, &c.batteries, |r| r.price_usd)?;
    check_rows(FRAMES, &c.frames, |r| r.price_usd)?;
    check_rows(AVIONICS, &c.avionics, |r| r.price_usd)?;
    not_empty(PROPELLERS, &c.propellers)?;
    not_empty(MOTORS, &c.motors)?;
    not_empty(ESCS, &c.escs)?;
    not_empty(BATTERIES, &c.batteries)?;
    not_empty(FRAMES, &c.frames)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_shipped_catalog_loads() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../catalog");
        let c = load(&dir).unwrap();
        assert!(c.propellers.len() >= 5 && c.motors.len() >= 5 && c.batteries.len() >= 5);
        assert!(c.frames.len() >= 3 && c.escs.len() >= 3 && !c.avionics.is_empty());
    }

    #[test]
    fn parses_comments_and_spaces() {
        let text = "# Avionics\nid, name, power_w, mass_g, price_usd\n# a comment\nfc, Flight controller, 2.5, 40, 100\n";
        let rows: Vec<Avionics> = parse(text).unwrap();
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].name, "Flight controller");
        assert_eq!(rows[0].mass_g, 40.0);
    }

    #[test]
    fn rejects_bad_rows() {
        let bad_number = "id,name,power_w,mass_g,price_usd\nfc,FC,x,40,100\n";
        assert!(parse::<Avionics>(bad_number).is_err());

        let frame = |id: &str, arm: f64| Frame {
            id: id.into(),
            name: "F".into(),
            material: "carbon".into(),
            arm_length_mm: arm,
            max_prop_in: 10.0,
            drag_area_m2: 0.03,
            mass_g: 300.0,
            price_usd: 30.0,
        };
        let price = |f: &Frame| f.price_usd;
        assert!(check_rows(FRAMES, &[frame("a", 200.0)], price).is_ok());
        let e = check_rows(FRAMES, &[frame("a", 0.0)], price).unwrap_err();
        assert!(e.contains("arm_length_mm"), "{e}");
        assert!(check_rows(FRAMES, &[frame("a", 200.0), frame("a", 250.0)], price).is_err());
        assert!(not_empty::<Frame>(FRAMES, &[]).is_err());
        assert!(cell_range(4, 3).is_err() && cell_range(3, 6).is_ok());
    }
}
