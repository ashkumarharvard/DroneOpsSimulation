//! Drone parts catalog and design results, shared by the trips server and the web app.

use serde::{Deserialize, Serialize};

/// A propeller; the price is for one.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Propeller {
    pub id: String,
    pub name: String,
    pub material: String,
    pub diameter_in: f64,
    pub pitch_in: f64,
    pub blades: u32,
    /// Blade chord at 75% of the radius divided by the radius.
    pub chord_ratio: f64,
    /// Zero-lift drag coefficient of the blade sections.
    pub cd0: f64,
    pub mass_g: f64,
    pub price_usd: f64,
}

/// A brushless motor; the price is for one.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Motor {
    pub id: String,
    pub name: String,
    pub kv_rpm_per_v: f64,
    /// Winding resistance.
    pub resistance_ohm: f64,
    pub no_load_current_a: f64,
    pub max_current_a: f64,
    /// Battery cell counts (S) the motor is rated for.
    pub min_cells: u32,
    pub max_cells: u32,
    pub max_prop_in: f64,
    pub mass_g: f64,
    pub price_usd: f64,
}

/// An electronic speed controller for one motor; the price is for one.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Esc {
    pub id: String,
    pub name: String,
    pub max_current_a: f64,
    pub min_cells: u32,
    pub max_cells: u32,
    /// Output power over input power.
    pub efficiency: f64,
    pub mass_g: f64,
    pub price_usd: f64,
}

/// A lithium-polymer battery pack.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Battery {
    pub id: String,
    pub name: String,
    pub cells: u32,
    pub capacity_mah: f64,
    /// Maximum continuous discharge current in multiples of the capacity.
    pub c_rating: f64,
    /// Internal resistance of the whole pack.
    pub resistance_mohm: f64,
    pub mass_g: f64,
    pub price_usd: f64,
}

/// A quadcopter frame (X layout).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Frame {
    pub id: String,
    pub name: String,
    pub material: String,
    /// Distance from the frame center to each motor (half the wheelbase).
    pub arm_length_mm: f64,
    pub max_prop_in: f64,
    /// Drag coefficient times reference area of the whole aircraft.
    pub drag_area_m2: f64,
    pub mass_g: f64,
    pub price_usd: f64,
}

/// Electronics carried by every design (flight controller, GPS, radios, wiring).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Avionics {
    pub id: String,
    pub name: String,
    pub power_w: f64,
    pub mass_g: f64,
    pub price_usd: f64,
}

#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct Catalog {
    pub propellers: Vec<Propeller>,
    pub motors: Vec<Motor>,
    pub escs: Vec<Esc>,
    pub batteries: Vec<Battery>,
    pub frames: Vec<Frame>,
    pub avionics: Vec<Avionics>,
}

/// One combination of parts and how it does on the mission. Metrics the evaluation did not
/// reach are `None`.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct DesignRow {
    pub feasible: bool,
    /// Why the design fails, empty when it is feasible.
    pub reason: String,
    pub cost_usd: f64,
    pub mass_kg: f64,
    pub frame: String,
    pub motor: String,
    pub esc: String,
    pub propeller: String,
    pub battery: String,
    /// Maximum thrust over weight at the lowest air density of the mission.
    pub thrust_to_weight: Option<f64>,
    pub hover_rpm: Option<f64>,
    /// Strongest wind or gust the drone can hold against.
    pub gust_tolerance_ms: Option<f64>,
    /// Strongest vertical gust the drone can hold altitude in.
    pub vertical_gust_tolerance_ms: Option<f64>,
    pub energy_wh: Option<f64>,
    pub usable_energy_wh: Option<f64>,
    pub peak_motor_current_a: Option<f64>,
    pub max_rpm: Option<f64>,
    /// Share of Monte Carlo flights through random gusts and turbulence that complete the
    /// mission (only for designs that were simulated).
    pub success_probability: Option<f64>,
    /// Heaviest cargo the design can carry on the mission (only for the designs listed).
    pub max_cargo_kg: Option<f64>,
}

/// What the mission asks of any drone that flies it.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Requirements {
    /// Highest airspeed plus gust or turbulence (3 sigma) the drone meets.
    pub gust_ms: f64,
    /// Highest vertical gust (3 sigma turbulence) the drone meets.
    pub vertical_gust_ms: f64,
    pub min_air_density: f64,
    pub duration_s: f64,
}

/// The parts of a design.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Parts {
    pub frame: Frame,
    pub motor: Motor,
    pub esc: Esc,
    pub propeller: Propeller,
    pub battery: Battery,
}

/// What to design for.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct DesignRequest {
    /// Cargo carried on the whole mission, on top of the drone and its avionics.
    #[serde(default)]
    pub cargo_kg: f64,
}

/// Result of a design search for a trip's planned mission.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DesignSummary {
    /// When the search ran, ISO 8601 UTC.
    pub created: String,
    pub cargo_kg: f64,
    /// Possible combinations of catalog parts.
    pub configurations: usize,
    /// Combinations the genetic algorithm evaluated, and how many of those fly the mission.
    pub evaluated: usize,
    pub generations: usize,
    pub feasible: usize,
    /// Monte Carlo flights per simulated design, and the success rate the design must reach.
    pub trials: usize,
    pub required_success: f64,
    pub requirements: Requirements,
    /// The cheapest feasible design and its parts.
    pub best: Option<DesignRow>,
    pub parts: Option<Parts>,
    /// The next cheapest feasible designs.
    pub alternatives: Vec<DesignRow>,
    /// How many designs failed for each reason, most common first.
    pub failures: Vec<(String, usize)>,
}
