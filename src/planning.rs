//! Weather and flight-plan types shared by the trips server and the web app.

use serde::{Deserialize, Serialize};

/// The RRFS weather and terrain stored for a trip.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct WeatherSummary {
    pub source: String,
    /// RRFS model run (cycle) time, ISO 8601 UTC.
    pub cycle: String,
    /// Forecast valid times, ISO 8601 UTC.
    pub valid_times: Vec<String>,
    /// Stored variables.
    pub variables: Vec<String>,
    /// Wind heights above ground, in meters.
    pub levels_m: Vec<f64>,
    /// Pressure levels with height, temperature and humidity, in hPa.
    pub pressure_levels_hpa: Vec<f64>,
    /// Weather grid points (y, x) covering the bounding box.
    pub grid: [usize; 2],
    /// Terrain grid points (y, x) covering the bounding box.
    pub terrain_grid: [usize; 2],
    pub terrain_resolution_m: f64,
    /// Path of the Zarr store on the server.
    pub store: String,
    #[serde(default)]
    pub size_bytes: u64,
}

/// A point of a planned flight path.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PathPoint {
    pub lat: f64,
    pub lon: f64,
    /// Terrain height above sea level under the point, in meters.
    pub ground_m: f64,
    pub height_agl_m: f64,
}

/// The planned path between two consecutive waypoints.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlannedLeg {
    /// Index of the leg's first waypoint (0-based); the leg ends at the next one.
    pub from: usize,
    pub points: Vec<PathPoint>,
    pub energy_wh: f64,
    pub duration_s: f64,
    pub distance_m: f64,
    /// Energy of the straight line between the waypoints, when it can be flown.
    pub direct_energy_wh: Option<f64>,
    /// Time-averaged headwind along the path (negative for a tailwind), in m/s.
    pub mean_headwind_ms: f64,
    pub max_crosswind_ms: f64,
    /// Time-averaged air density along the path, in kg/m^3.
    pub mean_air_density: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FlightPlan {
    /// Departure time the plan assumes, ISO 8601 UTC.
    pub departure: String,
    /// Forecast time the winds were taken from, ISO 8601 UTC.
    pub weather_valid_at: String,
    pub legs: Vec<PlannedLeg>,
}

impl FlightPlan {
    pub fn total_energy_wh(&self) -> f64 {
        self.legs.iter().map(|l| l.energy_wh).sum()
    }

    pub fn total_duration_s(&self) -> f64 {
        self.legs.iter().map(|l| l.duration_s).sum()
    }
}
