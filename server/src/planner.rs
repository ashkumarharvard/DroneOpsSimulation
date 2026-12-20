//! Energy-optimal flight paths between waypoints: RRT* in 3D over the trip's bounding box, with
//! a multirotor power model driven by RRFS wind, gusts and air density, and terrain clearance
//! from the trip's terrain grid.

use crate::planning::{FlightPlan, PathPoint, PlannedLeg};
use crate::terrain::{bilinear, TerrainGrid};
use crate::trips::{self, Trip};
use crate::weather::{iso, TripWeather, WeatherGrid};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use serde::{Deserialize, Serialize};

/// Lowest and highest flight height above ground (400 ft is the FAA Part 107 limit).
pub const MIN_AGL_M: f64 = 30.0;
pub const MAX_AGL_M: f64 = 120.0;
/// Height above ground at the waypoints, where each leg starts and ends.
pub const WAYPOINT_AGL_M: f64 = 50.0;
/// Terrain clearance and wind are checked at most this far apart along a path.
const SAMPLE_SPACING_M: f64 = 10.0;
/// Longest piece of path summarized by one mission sample.
const MISSION_SAMPLE_M: f64 = 50.0;
const RRT_ITERATIONS: usize = 2500;
const GOAL_BIAS: f64 = 0.1;
const MAX_NEIGHBORS: usize = 24;
const NEIGHBOR_RADIUS_STEPS: f64 = 2.0;

const G: f64 = 9.806_65;
/// Gas constant of dry air, J/(kg K).
const R_DRY: f64 = 287.05;
const SEA_LEVEL_DENSITY: f64 = 1.225;

/// Wind and air at a point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Air {
    /// Wind toward the east and north, m/s.
    pub u: f64,
    pub v: f64,
    pub gust: f64,
    /// Air density, kg/m^3.
    pub density: f64,
}

/// Air density from pressure (Pa), temperature (K) and specific humidity (kg/kg).
pub fn air_density(pressure: f64, temperature: f64, specific_humidity: f64) -> f64 {
    pressure / (R_DRY * virtual_temperature(temperature, specific_humidity))
}

fn virtual_temperature(t: f64, q: f64) -> f64 {
    t * (1.0 + 0.608 * q)
}

/// Pressure `height_m` above a level at `base_pressure`, from the hypsometric equation with the
/// mean virtual temperature of the layer.
pub fn pressure_at(base_pressure: f64, height_m: f64, mean_virtual_temperature: f64) -> f64 {
    base_pressure * (-G * height_m / (R_DRY * mean_virtual_temperature)).exp()
}

/// Lapse rate used to extrapolate temperature beyond the forecast profile, K/m.
const LAPSE_RATE: f64 = 0.0065;

/// Pressure (Pa), temperature (K) and specific humidity at a height in a column of the atmosphere.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ProfilePoint {
    pub z: f64,
    pub p: f64,
    pub t: f64,
    pub q: f64,
}

impl ProfilePoint {
    /// Interpolates to height `z`: log-pressure, temperature and humidity linear in height
    /// between `self` (below) and `above`.
    fn between(self, above: ProfilePoint, z: f64) -> ProfilePoint {
        let w = (z - self.z) / (above.z - self.z);
        ProfilePoint {
            z,
            p: (self.p.ln() * (1.0 - w) + above.p.ln() * w).exp(),
            t: self.t * (1.0 - w) + above.t * w,
            q: self.q * (1.0 - w) + above.q * w,
        }
    }

    /// Extrapolates to height `z` with the standard lapse rate and the hypsometric equation.
    fn extrapolate(self, z: f64) -> ProfilePoint {
        let t = self.t - LAPSE_RATE * (z - self.z);
        let tv = (virtual_temperature(self.t, self.q) + virtual_temperature(t, self.q)) / 2.0;
        ProfilePoint {
            z,
            p: pressure_at(self.p, z - self.z, tv),
            t,
            q: self.q,
        }
    }

    pub fn density(self) -> f64 {
        air_density(self.p, self.t, self.q)
    }
}

/// The air at height `z` in a column given as points sorted by height.
pub fn interpolate_profile(points: &[ProfilePoint], z: f64) -> ProfilePoint {
    match points.iter().position(|p| p.z > z) {
        Some(0) => points[0].extrapolate(z),
        Some(i) => points[i - 1].between(points[i], z),
        None => points[points.len() - 1].extrapolate(z),
    }
}

/// A rotary-wing aircraft and its power model (Zeng, Xu and Zhang, "Energy Minimization for
/// Wireless Communication With Rotary-Wing UAV", IEEE TWC 2019), extended to other air densities:
/// fixed-pitch rotors spin faster in thin air to make the same thrust (thrust scales with
/// density x rotor speed squared), so hover power grows as 1 / sqrt(density), and the maximum
/// thrust at full rotor speed falls in proportion to density.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Aircraft {
    pub weight_n: f64,
    pub profile_drag_coefficient: f64,
    pub rotor_solidity: f64,
    pub rotor_disc_area_m2: f64,
    pub blade_angular_velocity: f64,
    pub rotor_radius_m: f64,
    pub induced_power_correction: f64,
    pub fuselage_drag_ratio: f64,
    /// Maximum thrust over weight at sea-level density; available thrust scales with density.
    pub thrust_to_weight: f64,
    /// Share of the available thrust usable in steady flight; the rest is kept for gusts and
    /// control.
    pub max_thrust_fraction: f64,
    pub climb_efficiency: f64,
    pub max_climb_ms: f64,
    pub max_descent_ms: f64,
    pub min_airspeed_ms: f64,
    pub max_airspeed_ms: f64,
    pub airspeed_step_ms: f64,
    /// Extra power per unit of gust excess (gust minus mean wind) relative to airspeed.
    pub gust_sensitivity: f64,
}

impl Default for Aircraft {
    /// The 2 kg quadcopter of Zeng et al. (2019).
    fn default() -> Self {
        Aircraft {
            weight_n: 20.0,
            profile_drag_coefficient: 0.012,
            rotor_solidity: 0.05,
            rotor_disc_area_m2: 0.503,
            blade_angular_velocity: 300.0,
            rotor_radius_m: 0.4,
            induced_power_correction: 0.1,
            fuselage_drag_ratio: 0.6,
            thrust_to_weight: 2.0,
            max_thrust_fraction: 0.8,
            climb_efficiency: 0.8,
            max_climb_ms: 3.0,
            max_descent_ms: 2.0,
            min_airspeed_ms: 2.0,
            max_airspeed_ms: 20.0,
            airspeed_step_ms: 1.0,
            gust_sensitivity: 0.3,
        }
    }
}

/// Energy, time and conditions along part of a path.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Cost {
    pub energy_j: f64,
    pub time_s: f64,
    pub distance_m: f64,
    /// Headwind integrated over time (m); divide by `time_s` for the mean headwind.
    pub headwind_m: f64,
    /// Air density integrated over time; divide by `time_s` for the mean.
    pub density_s: f64,
    pub max_crosswind_ms: f64,
}

impl Cost {
    fn add(self, o: Cost) -> Cost {
        Cost {
            energy_j: self.energy_j + o.energy_j,
            time_s: self.time_s + o.time_s,
            distance_m: self.distance_m + o.distance_m,
            headwind_m: self.headwind_m + o.headwind_m,
            density_s: self.density_s + o.density_s,
            max_crosswind_ms: self.max_crosswind_ms.max(o.max_crosswind_ms),
        }
    }
}

impl Aircraft {
    /// Power in level flight at airspeed `v` in air of density `rho`, in watts.
    pub fn level_power(&self, v: f64, rho: f64) -> f64 {
        let (s, a, w) = (self.rotor_solidity, self.rotor_disc_area_m2, self.weight_n);
        let tip =
            self.blade_angular_velocity * self.rotor_radius_m * (SEA_LEVEL_DENSITY / rho).sqrt();
        let blade = self.profile_drag_coefficient / 8.0 * rho * s * a * tip.powi(3);
        let induced = (1.0 + self.induced_power_correction) * w.powf(1.5) / (2.0 * rho * a).sqrt();
        let v0_sq = w / (2.0 * rho * a);
        let parasite = 0.5 * self.fuselage_drag_ratio * rho * s * a * v.powi(3);
        let induced_factor = ((1.0 + v.powi(4) / (4.0 * v0_sq * v0_sq)).sqrt()
            - v * v / (2.0 * v0_sq))
            .max(0.0)
            .sqrt();
        blade * (1.0 + 3.0 * v * v / (tip * tip)) + induced * induced_factor + parasite
    }

    /// Whether the rotors can produce the thrust needed at airspeed `v` and climb rate `vz`.
    pub fn has_thrust(&self, v: f64, vz: f64, rho: f64) -> bool {
        let drag = 0.5
            * self.fuselage_drag_ratio
            * rho
            * self.rotor_solidity
            * self.rotor_disc_area_m2
            * v
            * v;
        // Steady climb needs no thrust beyond the weight; the climb power is added separately.
        let _ = vz;
        let vertical = self.weight_n;
        let available = self.thrust_to_weight * self.weight_n * rho / SEA_LEVEL_DENSITY;
        vertical.hypot(drag) <= self.max_thrust_fraction * available
    }

    fn climb_power(&self, vz: f64) -> f64 {
        if vz > 0.0 {
            self.weight_n * vz / self.climb_efficiency
        } else {
            0.0
        }
    }

    fn gust_factor(&self, air: Air, va: f64) -> f64 {
        let excess = (air.gust - air.u.hypot(air.v)).max(0.0);
        1.0 + self.gust_sensitivity * excess / va.max(1.0)
    }

    /// Cost of flying `horizontal_m` along unit direction `dir` (east, north) while climbing
    /// `climb_m`, at the airspeed that uses the least energy. `None` if it cannot be flown.
    pub fn piece(
        &self,
        air: Air,
        dir: Option<[f64; 2]>,
        horizontal_m: f64,
        climb_m: f64,
    ) -> Option<Cost> {
        let m = self.motion(air, dir, horizontal_m, climb_m)?;
        Some(Cost {
            energy_j: m.power_w * m.time_s,
            time_s: m.time_s,
            distance_m: horizontal_m.hypot(climb_m),
            headwind_m: -m.tailwind_ms * m.time_s,
            density_s: air.density * m.time_s,
            max_crosswind_ms: m.crosswind_ms,
        })
    }

    /// The least-energy way to fly a piece of path; vertical when `dir` is `None`.
    pub fn motion(
        &self,
        air: Air,
        dir: Option<[f64; 2]>,
        horizontal_m: f64,
        climb_m: f64,
    ) -> Option<Motion> {
        match dir {
            None => self.vertical_motion(air, climb_m),
            Some(d) => self.track_motion(air, d, horizontal_m, climb_m),
        }
    }

    fn vertical_motion(&self, air: Air, climb_m: f64) -> Option<Motion> {
        let rate = if climb_m >= 0.0 {
            self.max_climb_ms
        } else {
            self.max_descent_ms
        };
        let t = climb_m.abs() / rate;
        let va = air.u.hypot(air.v);
        let vz = climb_m / t.max(1e-9);
        if !self.has_thrust(va, vz, air.density) {
            return None;
        }
        Some(Motion {
            airspeed_ms: va,
            ground_speed_ms: 0.0,
            climb_ms: vz,
            time_s: t,
            power_w: self.power(air, va, vz),
            tailwind_ms: 0.0,
            crosswind_ms: va,
        })
    }

    fn power(&self, air: Air, va: f64, vz: f64) -> f64 {
        self.level_power(va, air.density) * self.gust_factor(air, va) + self.climb_power(vz)
    }

    /// Tries every airspeed, heading downwind or (in a tailwind stronger than the aircraft)
    /// upwind while drifting forward slowly, e.g. to keep a climb rate.
    fn track_motion(
        &self,
        air: Air,
        d: [f64; 2],
        horizontal_m: f64,
        climb_m: f64,
    ) -> Option<Motion> {
        // Wind along the track (tailwind positive) and across it.
        let along = air.u * d[0] + air.v * d[1];
        let cross = (air.v * d[0] - air.u * d[1]).abs();
        let mut best: Option<Motion> = None;
        let mut va = self.min_airspeed_ms;
        while va <= self.max_airspeed_ms + 1e-9 {
            if va > cross {
                let along_air = (va * va - cross * cross).sqrt();
                for ground in [along + along_air, along - along_air] {
                    let candidate = Motion {
                        airspeed_ms: va,
                        ground_speed_ms: ground,
                        climb_ms: 0.0,
                        time_s: 0.0,
                        power_w: 0.0,
                        tailwind_ms: along,
                        crosswind_ms: cross,
                    };
                    if let Some(m) = self.fly_at(air, candidate, horizontal_m, climb_m) {
                        if best.is_none_or(|b| m.energy_j() < b.energy_j()) {
                            best = Some(m);
                        }
                    }
                }
            }
            va += self.airspeed_step_ms;
        }
        best
    }

    /// Completes `m` (airspeed and ground speed set) for the piece, if it can be flown.
    fn fly_at(&self, air: Air, mut m: Motion, horizontal_m: f64, climb_m: f64) -> Option<Motion> {
        if m.ground_speed_ms <= 0.5 {
            return None;
        }
        m.time_s = horizontal_m / m.ground_speed_ms;
        m.climb_ms = climb_m / m.time_s;
        let feasible = m.climb_ms <= self.max_climb_ms
            && -m.climb_ms <= self.max_descent_ms
            && self.has_thrust(m.airspeed_ms, m.climb_ms, air.density);
        m.power_w = self.power(air, m.airspeed_ms, m.climb_ms);
        feasible.then_some(m)
    }
}

/// How a piece of path is flown.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Motion {
    pub airspeed_ms: f64,
    /// Speed along the track over the ground (0 when climbing or descending vertically).
    pub ground_speed_ms: f64,
    pub climb_ms: f64,
    pub time_s: f64,
    pub power_w: f64,
    /// Wind along the track (positive behind the aircraft) and across it.
    pub tailwind_ms: f64,
    pub crosswind_ms: f64,
}

impl Motion {
    fn energy_j(&self) -> f64 {
        self.power_w * self.time_s
    }
}

/// Terrain and weather in a local east/north frame (meters from the bounding-box center).
pub trait Environment {
    /// Terrain height above sea level.
    fn ground_m(&self, e: f64, n: f64) -> f64;
    /// The air at `p` (east, north, height above sea level), `agl` above the ground.
    fn air(&self, p: P3, agl: f64) -> Air;
}

/// Local tangent-plane coordinates around a center point.
#[derive(Debug, Clone, Copy)]
pub struct LocalFrame {
    lat0: f64,
    lon0: f64,
    m_lat: f64,
    m_lon: f64,
}

impl LocalFrame {
    pub fn new(lat0: f64, lon0: f64) -> Self {
        let (m_lat, m_lon) = trips::meters_per_degree(lat0);
        LocalFrame {
            lat0,
            lon0,
            m_lat,
            m_lon,
        }
    }

    pub fn to_local(self, lat: f64, lon: f64) -> (f64, f64) {
        (
            trips::wrap_lon(lon - self.lon0) * self.m_lon,
            (lat - self.lat0) * self.m_lat,
        )
    }

    pub fn to_geo(self, e: f64, n: f64) -> (f64, f64) {
        (
            self.lat0 + n / self.m_lat,
            trips::wrap_lon(self.lon0 + e / self.m_lon),
        )
    }
}

/// The weather at one time, interpolated from the RRFS grid.
pub struct WeatherField {
    nx: usize,
    ny: usize,
    levels_m: Vec<f64>,
    pressure_levels_pa: Vec<f64>,
    /// `[level][y][x]`
    u: Vec<f32>,
    v: Vec<f32>,
    /// `[pressure level][y][x]`
    height: Vec<f32>,
    temperature: Vec<f32>,
    humidity: Vec<f32>,
    /// `[y][x]`
    gust: Vec<f32>,
    surface_pressure: Vec<f32>,
    surface_height: Vec<f32>,
    temperature_2m: Vec<f32>,
    humidity_2m: Vec<f32>,
    origin: (f64, f64),
    /// Maps local (east, north) offsets from `origin` to grid (x, y) indices.
    to_index: [[f64; 2]; 2],
}

/// Linear interpolation weights between the values at `times` for `t`, clamped to the range.
fn time_weights(times: &[i64], t: i64) -> (usize, usize, f64) {
    match times.iter().position(|&x| x > t) {
        None => (times.len() - 1, times.len() - 1, 0.0),
        Some(0) => (0, 0, 0.0),
        Some(i) => (
            i - 1,
            i,
            (t - times[i - 1]) as f64 / (times[i] - times[i - 1]) as f64,
        ),
    }
}

/// The forecast time used for departure time `t`: `t` clamped to the forecast range.
pub fn weather_time(grid: &WeatherGrid, t: i64) -> i64 {
    t.clamp(grid.times[0], grid.times[grid.times.len() - 1])
}

fn blend(data: &[f32], per_time: usize, (a, b, w): (usize, usize, f64)) -> Vec<f32> {
    let (sa, sb) = (
        &data[a * per_time..(a + 1) * per_time],
        &data[b * per_time..(b + 1) * per_time],
    );
    sa.iter()
        .zip(sb)
        .map(|(&x, &y)| (f64::from(x) * (1.0 - w) + f64::from(y) * w) as f32)
        .collect()
}

/// Index of the interval of `levels` containing `h` and the weight of its upper end (clamped).
fn level_weights(levels: &[f64], h: f64) -> (usize, usize, f64) {
    if h <= levels[0] {
        return (0, 0, 0.0);
    }
    match levels.iter().position(|&l| l >= h) {
        None => (levels.len() - 1, levels.len() - 1, 0.0),
        Some(i) => (i - 1, i, (h - levels[i - 1]) / (levels[i] - levels[i - 1])),
    }
}

/// Most pressure levels kept per column, plus the surface.
const MAX_PROFILE_POINTS: usize = 32;

impl WeatherField {
    pub fn new(grid: &WeatherGrid, frame: &LocalFrame, t: i64) -> Result<Self, String> {
        let (nx, ny) = (grid.nx, grid.ny);
        if nx < 2 || ny < 2 || grid.times.is_empty() || grid.levels_m.is_empty() {
            return Err("The weather grid is too small".into());
        }
        if grid.pressure_levels_pa.len() >= MAX_PROFILE_POINTS {
            return Err("The weather has too many pressure levels".into());
        }
        let tw = time_weights(&grid.times, t);
        let cells = nx * ny;
        let np = grid.pressure_levels_pa.len();
        let p = |x: usize, y: usize| frame.to_local(grid.lat[y * nx + x], grid.lon[y * nx + x]);
        let origin = p(0, 0);
        let ax = (
            (p(nx - 1, 0).0 - origin.0) / (nx - 1) as f64,
            (p(nx - 1, 0).1 - origin.1) / (nx - 1) as f64,
        );
        let ay = (
            (p(0, ny - 1).0 - origin.0) / (ny - 1) as f64,
            (p(0, ny - 1).1 - origin.1) / (ny - 1) as f64,
        );
        let det = ax.0 * ay.1 - ay.0 * ax.1;
        if det.abs() < 1e-6 {
            return Err("The weather grid is degenerate".into());
        }
        let surface = |d: &[f32]| blend(d, cells, tw);
        let aloft = |d: &[f32]| blend(d, np * cells, tw);
        let field = WeatherField {
            nx,
            ny,
            levels_m: grid.levels_m.clone(),
            pressure_levels_pa: grid.pressure_levels_pa.clone(),
            u: blend(&grid.u, grid.levels_m.len() * cells, tw),
            v: blend(&grid.v, grid.levels_m.len() * cells, tw),
            height: aloft(&grid.geopotential_height),
            temperature: aloft(&grid.temperature),
            humidity: aloft(&grid.specific_humidity),
            gust: surface(&grid.gust),
            surface_pressure: surface(&grid.surface_pressure),
            surface_height: surface(&grid.surface_height),
            temperature_2m: surface(&grid.temperature_2m),
            humidity_2m: surface(&grid.specific_humidity_2m),
            origin,
            to_index: [[ay.1 / det, -ay.0 / det], [-ax.1 / det, ax.0 / det]],
        };
        let all = [
            &field.u,
            &field.v,
            &field.height,
            &field.temperature,
            &field.humidity,
            &field.gust,
            &field.surface_pressure,
            &field.surface_height,
            &field.temperature_2m,
            &field.humidity_2m,
        ];
        if !all.iter().all(|d| d.iter().all(|x| x.is_finite())) {
            return Err("The weather data has missing values over the bounding box".into());
        }
        Ok(field)
    }

    fn index(&self, e: f64, n: f64) -> (f64, f64) {
        let (de, dn) = (e - self.origin.0, n - self.origin.1);
        let m = self.to_index;
        (m[0][0] * de + m[0][1] * dn, m[1][0] * de + m[1][1] * dn)
    }

    fn at(&self, data: &[f32], layer: usize, x: f64, y: f64) -> f64 {
        let cells = self.nx * self.ny;
        bilinear(
            &data[layer * cells..(layer + 1) * cells],
            self.nx,
            self.ny,
            x,
            y,
        )
    }

    fn at_height(&self, data: &[f32], x: f64, y: f64, agl: f64) -> f64 {
        let (a, b, w) = level_weights(&self.levels_m, agl);
        self.at(data, a, x, y) * (1.0 - w) + self.at(data, b, x, y) * w
    }

    /// The air `msl` meters above sea level in grid column `col`: the surface (2 m) values and
    /// the pressure levels above the model ground, interpolated in height.
    pub fn column_air(&self, col: usize, msl: f64) -> ProfilePoint {
        let cells = self.nx * self.ny;
        let ground = f64::from(self.surface_height[col]);
        let mut points = [ProfilePoint {
            z: 0.0,
            p: 0.0,
            t: 0.0,
            q: 0.0,
        }; MAX_PROFILE_POINTS];
        points[0] = ProfilePoint {
            z: ground + 2.0,
            p: f64::from(self.surface_pressure[col]),
            t: f64::from(self.temperature_2m[col]),
            q: f64::from(self.humidity_2m[col]),
        };
        let mut n = 1;
        // Pressure levels run from high to low pressure, so their heights increase.
        for (k, &p) in self.pressure_levels_pa.iter().enumerate() {
            let i = k * cells + col;
            let z = f64::from(self.height[i]);
            if z > points[n - 1].z {
                points[n] = ProfilePoint {
                    z,
                    p,
                    t: f64::from(self.temperature[i]),
                    q: f64::from(self.humidity[i]),
                };
                n += 1;
            }
        }
        interpolate_profile(&points[..n], msl)
    }

    /// Air density `msl` meters above sea level, interpolated between the four nearest columns.
    fn density(&self, x: f64, y: f64, msl: f64) -> f64 {
        let x = x.clamp(0.0, (self.nx - 1) as f64);
        let y = y.clamp(0.0, (self.ny - 1) as f64);
        let (x0, y0) = (
            (x.floor() as usize).min(self.nx - 2),
            (y.floor() as usize).min(self.ny - 2),
        );
        let (fx, fy) = (x - x0 as f64, y - y0 as f64);
        let d = |xi: usize, yi: usize| self.column_air(yi * self.nx + xi, msl).density();
        (d(x0, y0) * (1.0 - fx) + d(x0 + 1, y0) * fx) * (1.0 - fy)
            + (d(x0, y0 + 1) * (1.0 - fx) + d(x0 + 1, y0 + 1) * fx) * fy
    }

    pub fn air(&self, p: P3, agl: f64) -> Air {
        let (x, y) = self.index(p[0], p[1]);
        let agl = agl.max(0.0);
        Air {
            u: self.at_height(&self.u, x, y, agl),
            v: self.at_height(&self.v, x, y, agl),
            gust: self.at(&self.gust, 0, x, y),
            density: self.density(x, y, p[2]),
        }
    }
}

/// A trip's terrain and weather.
pub struct TripEnvironment<'a> {
    pub frame: LocalFrame,
    pub terrain: &'a TerrainGrid,
    pub weather: WeatherField,
}

impl Environment for TripEnvironment<'_> {
    fn ground_m(&self, e: f64, n: f64) -> f64 {
        let (lat, lon) = self.frame.to_geo(e, n);
        self.terrain.height_at(lat, lon)
    }

    fn air(&self, p: P3, agl: f64) -> Air {
        self.weather.air(p, agl)
    }
}

pub type P3 = [f64; 3];

fn dist(a: P3, b: P3) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn lerp(a: P3, b: P3, f: f64) -> P3 {
    [
        a[0] + (b[0] - a[0]) * f,
        a[1] + (b[1] - a[1]) * f,
        a[2] + (b[2] - a[2]) * f,
    ]
}

#[derive(Debug, Clone, Copy)]
pub struct Limits {
    /// The flight area is the square [-half, half] in east and north.
    pub half_extent_m: f64,
    pub min_agl_m: f64,
    pub max_agl_m: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct RrtConfig {
    pub iterations: usize,
    pub step_m: f64,
    pub seed: u64,
}

struct Node {
    p: P3,
    parent: Option<usize>,
    cost: f64,
    children: Vec<usize>,
}

pub struct Planner<'a, E> {
    pub env: &'a E,
    pub aircraft: Aircraft,
    pub limits: Limits,
}

impl<E: Environment> Planner<'_, E> {
    /// Height above ground at `p`, if `p` is inside the flight area and height limits.
    fn agl(&self, p: P3) -> Option<f64> {
        let h = self.limits.half_extent_m;
        if p[0].abs() > h || p[1].abs() > h {
            return None;
        }
        let agl = p[2] - self.env.ground_m(p[0], p[1]);
        (self.limits.min_agl_m - 1e-6..=self.limits.max_agl_m + 1e-6)
            .contains(&agl)
            .then_some(agl)
    }

    /// Cost of flying straight from `a` to `b`, or `None` if the line leaves the flight area or
    /// height limits or cannot be flown in the wind.
    pub fn edge(&self, a: P3, b: P3) -> Option<Cost> {
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let horizontal = d[0].hypot(d[1]);
        let pieces = ((horizontal.hypot(d[2]) / SAMPLE_SPACING_M).ceil() as usize).max(1);
        for k in 0..=pieces {
            self.agl(lerp(a, b, k as f64 / pieces as f64))?;
        }
        let dir = (horizontal > 1e-6).then(|| [d[0] / horizontal, d[1] / horizontal]);
        let mut total = Cost::default();
        for k in 0..pieces {
            let p = lerp(a, b, (k as f64 + 0.5) / pieces as f64);
            let agl = p[2] - self.env.ground_m(p[0], p[1]);
            let air = self.env.air(p, agl);
            let piece =
                self.aircraft
                    .piece(air, dir, horizontal / pieces as f64, d[2] / pieces as f64)?;
            total = total.add(piece);
        }
        Some(total)
    }

    pub fn path_cost(&self, path: &[P3]) -> Option<Cost> {
        path.windows(2).try_fold(Cost::default(), |acc, w| {
            Some(acc.add(self.edge(w[0], w[1])?))
        })
    }

    fn sample(&self, rng: &mut StdRng) -> P3 {
        let h = self.limits.half_extent_m;
        let (e, n) = (rng.gen_range(-h..=h), rng.gen_range(-h..=h));
        let agl = rng.gen_range(self.limits.min_agl_m..=self.limits.max_agl_m);
        [e, n, self.env.ground_m(e, n) + agl]
    }

    /// RRT*: grows a tree of feasible straight segments from `start`, choosing and rewiring
    /// parents to minimize energy, and returns the cheapest path found to `goal`.
    pub fn rrt_star(&self, start: P3, goal: P3, cfg: RrtConfig) -> Result<Vec<P3>, String> {
        if self.agl(start).is_none() || self.agl(goal).is_none() {
            return Err("a waypoint is outside the bounding box or height limits".into());
        }
        if dist(start, goal) < 1e-6 {
            return Ok(vec![start]);
        }
        let mut rng = StdRng::seed_from_u64(cfg.seed);
        let radius = cfg.step_m * NEIGHBOR_RADIUS_STEPS;
        let mut nodes = vec![Node {
            p: start,
            parent: None,
            cost: 0.0,
            children: Vec::new(),
        }];
        for _ in 0..cfg.iterations {
            let target = if rng.gen::<f64>() < GOAL_BIAS {
                goal
            } else {
                self.sample(&mut rng)
            };
            let (nearest, d) = nodes
                .iter()
                .enumerate()
                .map(|(i, n)| (i, dist(n.p, target)))
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .expect("the tree has a root");
            if d < 1e-6 {
                continue;
            }
            let new = lerp(nodes[nearest].p, target, (cfg.step_m / d).min(1.0));
            if self.agl(new).is_none() {
                continue;
            }
            let mut near: Vec<(f64, usize)> = nodes
                .iter()
                .enumerate()
                .map(|(i, n)| (dist(n.p, new), i))
                .filter(|&(d, i)| d <= radius || i == nearest)
                .collect();
            near.sort_by(|a, b| a.0.total_cmp(&b.0));
            near.truncate(MAX_NEIGHBORS);
            if !near.iter().any(|&(_, i)| i == nearest) {
                near.push((0.0, nearest));
            }

            let parent = near
                .iter()
                .filter_map(|&(_, i)| {
                    Some((i, nodes[i].cost + self.edge(nodes[i].p, new)?.energy_j))
                })
                .min_by(|a, b| a.1.total_cmp(&b.1));
            let Some((parent, cost)) = parent else {
                continue;
            };
            let id = nodes.len();
            nodes.push(Node {
                p: new,
                parent: Some(parent),
                cost,
                children: Vec::new(),
            });
            nodes[parent].children.push(id);

            for &(_, i) in &near {
                if i == parent || i == 0 {
                    continue;
                }
                if let Some(c) = self.edge(new, nodes[i].p) {
                    if cost + c.energy_j < nodes[i].cost - 1e-9 {
                        reparent(&mut nodes, i, id, cost + c.energy_j);
                    }
                }
            }
        }

        let best = nodes
            .iter()
            .enumerate()
            .filter(|(_, n)| dist(n.p, goal) <= radius)
            .filter_map(|(i, n)| Some((i, n.cost + self.edge(n.p, goal)?.energy_j)))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .ok_or("no feasible path found within the bounding box")?;
        let mut path = vec![goal];
        let mut k = Some(best.0);
        while let Some(i) = k {
            path.push(nodes[i].p);
            k = nodes[i].parent;
        }
        path.reverse();
        Ok(path)
    }

    /// Replaces runs of segments with one straight segment wherever that costs no more energy.
    pub fn shortcut(&self, path: Vec<P3>) -> Vec<P3> {
        let mut out = vec![path[0]];
        let mut i = 0;
        while i + 1 < path.len() {
            let next = (i + 2..path.len())
                .rev()
                .find(|&j| {
                    let direct = self.edge(path[i], path[j]);
                    let via = self.path_cost(&path[i..=j]);
                    matches!((direct, via), (Some(d), Some(v)) if d.energy_j <= v.energy_j)
                })
                .unwrap_or(i + 1);
            out.push(path[next]);
            i = next;
        }
        out
    }
}

fn reparent(nodes: &mut [Node], child: usize, parent: usize, cost: f64) {
    if let Some(old) = nodes[child].parent {
        nodes[old].children.retain(|&c| c != child);
    }
    nodes[child].parent = Some(parent);
    nodes[parent].children.push(child);
    let delta = cost - nodes[child].cost;
    let mut stack = vec![child];
    while let Some(k) = stack.pop() {
        nodes[k].cost += delta;
        stack.extend(nodes[k].children.iter().copied());
    }
}

/// Steady flight over one piece of the planned mission, for sizing an aircraft to fly it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct FlightSample {
    /// Leg index; the takeoff belongs to the first leg and the landing to the last.
    pub leg: usize,
    /// Start of the piece, in seconds after takeoff, and its duration.
    pub t_s: f64,
    pub dt_s: f64,
    pub lat: f64,
    pub lon: f64,
    pub alt_msl_m: f64,
    pub agl_m: f64,
    /// Direction the aircraft faces, in degrees clockwise from north.
    pub heading_deg: f64,
    /// Velocity relative to the air, toward the east and north, m/s.
    pub air_e_ms: f64,
    pub air_n_ms: f64,
    pub climb_ms: f64,
    pub wind_e_ms: f64,
    pub wind_n_ms: f64,
    pub gust_ms: f64,
    pub air_density: f64,
}

/// A trip's flight plan and the mission samples it is flown with.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PlannedTrip {
    pub plan: FlightPlan,
    pub samples: Vec<FlightSample>,
}

/// Compass heading of an east/north direction, in degrees clockwise from north.
pub fn heading_of(d: [f64; 2]) -> f64 {
    d[0].atan2(d[1]).to_degrees().rem_euclid(360.0)
}

/// The straight lines flown on a mission: a vertical takeoff to the first waypoint, every leg's
/// path, and a vertical landing from the last waypoint.
fn mission_edges(legs: &[Vec<P3>], ground: impl Fn(P3) -> f64) -> Vec<(usize, P3, P3)> {
    let (Some(first), Some(last)) = (
        legs.first().and_then(|l| l.first()),
        legs.last().and_then(|l| l.last()),
    ) else {
        return Vec::new();
    };
    let mut edges = vec![(0, [first[0], first[1], ground(*first)], *first)];
    for (k, path) in legs.iter().enumerate() {
        edges.extend(path.windows(2).map(|w| (k, w[0], w[1])));
    }
    edges.push((legs.len() - 1, *last, [last[0], last[1], ground(*last)]));
    edges
}

/// Heading of the first horizontal move, or north.
fn first_heading(legs: &[Vec<P3>]) -> f64 {
    let points: Vec<P3> = legs.iter().flatten().copied().collect();
    points
        .windows(2)
        .find_map(|w| {
            let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
            (d[0].hypot(d[1]) > 1e-6).then(|| heading_of(d))
        })
        .unwrap_or(0.0)
}

fn assign_times(samples: &mut [FlightSample]) {
    let mut t = 0.0;
    for s in samples {
        s.t_s = t;
        t += s.dt_s;
    }
}

impl<E: Environment> Planner<'_, E> {
    /// Mission samples along the straight line `a`-`b`, each at most `MISSION_SAMPLE_M` long.
    /// A vertical line keeps `heading_deg`.
    pub fn edge_samples(
        &self,
        frame: LocalFrame,
        leg: usize,
        (a, b): (P3, P3),
        heading_deg: f64,
    ) -> Option<Vec<FlightSample>> {
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let horizontal = d[0].hypot(d[1]);
        let pieces = ((horizontal.hypot(d[2]) / MISSION_SAMPLE_M).ceil() as usize).max(1);
        let dir = (horizontal > 1e-6).then(|| [d[0] / horizontal, d[1] / horizontal]);
        let heading = dir.map_or(heading_deg, heading_of);
        let n = pieces as f64;
        (0..pieces)
            .map(|k| {
                let p = lerp(a, b, (k as f64 + 0.5) / n);
                let agl = p[2] - self.env.ground_m(p[0], p[1]);
                let air = self.env.air(p, agl.max(0.0));
                let m = self.aircraft.motion(air, dir, horizontal / n, d[2] / n)?;
                let ground = dir.map_or([0.0; 2], |d| d.map(|c| c * m.ground_speed_ms));
                let (lat, lon) = frame.to_geo(p[0], p[1]);
                Some(FlightSample {
                    leg,
                    t_s: 0.0,
                    dt_s: m.time_s,
                    lat,
                    lon,
                    alt_msl_m: p[2],
                    agl_m: agl,
                    heading_deg: heading,
                    air_e_ms: ground[0] - air.u,
                    air_n_ms: ground[1] - air.v,
                    climb_ms: m.climb_ms,
                    wind_e_ms: air.u,
                    wind_n_ms: air.v,
                    gust_ms: air.gust,
                    air_density: air.density,
                })
            })
            .collect()
    }

    /// The whole mission from takeoff to landing as steady-flight samples, timed from takeoff.
    pub fn mission_samples(
        &self,
        frame: LocalFrame,
        legs: &[Vec<P3>],
    ) -> Option<Vec<FlightSample>> {
        let mut heading = first_heading(legs);
        let mut samples = Vec::new();
        for (leg, a, b) in mission_edges(legs, |p| self.env.ground_m(p[0], p[1])) {
            let mut edge = self.edge_samples(frame, leg, (a, b), heading)?;
            if let Some(last) = edge.last() {
                heading = last.heading_deg;
            }
            samples.append(&mut edge);
        }
        samples.retain(|s| s.dt_s > 0.0);
        assign_times(&mut samples);
        Some(samples)
    }
}

fn seed(id: &str, leg: usize) -> u64 {
    // FNV-1a, so plans are repeatable for the same trip and weather.
    id.bytes().fold(0xcbf2_9ce4_8422_2325u64, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3)
    }) ^ leg as u64
}

const J_PER_WH: f64 = 3600.0;

/// Plans every leg of the trip for departure at `departure` (seconds since 1970-01-01 UTC).
pub fn plan_trip(
    trip: &Trip,
    weather: &TripWeather,
    departure: i64,
) -> Result<PlannedTrip, String> {
    let bbox = trip
        .bounding_box
        .ok_or("Draw a bounding box for the trip first")?;
    if bbox != weather.bounding_box {
        return Err(
            "The weather was downloaded for a different bounding box. Get weather again.".into(),
        );
    }
    let frame = LocalFrame::new(bbox.center_lat, bbox.center_lon);
    let valid_at = weather_time(&weather.grid, departure);
    let env = TripEnvironment {
        frame,
        terrain: &weather.terrain,
        weather: WeatherField::new(&weather.grid, &frame, valid_at)?,
    };
    let planner = Planner {
        env: &env,
        aircraft: Aircraft::default(),
        limits: Limits {
            half_extent_m: bbox.side_m / 2.0,
            min_agl_m: MIN_AGL_M,
            max_agl_m: MAX_AGL_M,
        },
    };
    let step_m = (bbox.side_m / 12.0).clamp(80.0, 500.0);
    let point = |w: &trips::Waypoint| {
        let (e, n) = frame.to_local(w.lat, w.lon);
        [e, n, env.ground_m(e, n) + WAYPOINT_AGL_M]
    };

    let mut legs = Vec::new();
    let mut paths = Vec::new();
    for (k, pair) in trip.waypoints.windows(2).enumerate() {
        let (start, goal) = (point(&pair[0]), point(&pair[1]));
        let cfg = RrtConfig {
            iterations: RRT_ITERATIONS,
            step_m,
            seed: seed(&trip.id, k),
        };
        let name = format!("Leg {} to {}", k + 1, k + 2);
        let raw = planner
            .rrt_star(start, goal, cfg)
            .map_err(|e| format!("{name}: {e}"))?;
        let path = planner.shortcut(raw);
        let cost = planner
            .path_cost(&path)
            .ok_or_else(|| format!("{name}: the planned path is not flyable"))?;
        let time = cost.time_s.max(1e-9);
        legs.push(PlannedLeg {
            from: k,
            points: path
                .iter()
                .map(|p| {
                    let (lat, lon) = frame.to_geo(p[0], p[1]);
                    let ground_m = env.ground_m(p[0], p[1]);
                    PathPoint {
                        lat,
                        lon,
                        ground_m,
                        height_agl_m: p[2] - ground_m,
                    }
                })
                .collect(),
            energy_wh: cost.energy_j / J_PER_WH,
            duration_s: cost.time_s,
            distance_m: cost.distance_m,
            direct_energy_wh: planner.edge(start, goal).map(|c| c.energy_j / J_PER_WH),
            mean_headwind_ms: cost.headwind_m / time,
            max_crosswind_ms: cost.max_crosswind_ms,
            mean_air_density: cost.density_s / time,
        });
        paths.push(path);
    }
    let samples = planner
        .mission_samples(frame, &paths)
        .ok_or("The takeoff or landing cannot be flown in this wind")?;
    Ok(PlannedTrip {
        plan: FlightPlan {
            departure: iso(departure),
            weather_valid_at: iso(valid_at),
            legs,
        },
        samples,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::trips::{BoundingBox, Waypoint};

    /// Flat ground at 0 m with an optional ridge, in uniform air.
    struct Synthetic {
        air: Air,
        ridge: Option<(f64, f64)>,
    }

    impl Environment for Synthetic {
        fn ground_m(&self, e: f64, n: f64) -> f64 {
            match self.ridge {
                // A 300 m wall across the area along e = 0, except a gap at n in [lo, hi].
                Some((lo, hi)) if e.abs() < 50.0 && !(lo..=hi).contains(&n) => 300.0,
                _ => 0.0,
            }
        }

        fn air(&self, _: P3, _: f64) -> Air {
            self.air
        }
    }

    fn calm() -> Air {
        Air {
            u: 0.0,
            v: 0.0,
            gust: 0.0,
            density: SEA_LEVEL_DENSITY,
        }
    }

    fn planner(env: &Synthetic) -> Planner<'_, Synthetic> {
        Planner {
            env,
            aircraft: Aircraft::default(),
            limits: Limits {
                half_extent_m: 1000.0,
                min_agl_m: MIN_AGL_M,
                max_agl_m: MAX_AGL_M,
            },
        }
    }

    const CFG: RrtConfig = RrtConfig {
        iterations: 800,
        step_m: 150.0,
        seed: 7,
    };

    #[test]
    fn power_model_matches_the_paper_at_sea_level() {
        let a = Aircraft::default();
        // Hover power is P0 + Pi = 79.86 + 88.63 W.
        assert!((a.level_power(0.0, SEA_LEVEL_DENSITY) - 168.49).abs() < 0.1);
        // Power first falls with airspeed, then rises.
        let p = |v| a.level_power(v, SEA_LEVEL_DENSITY);
        assert!(p(10.0) < p(0.0) && p(30.0) > p(10.0));
    }

    #[test]
    fn thin_air_costs_more_and_limits_thrust() {
        let a = Aircraft::default();
        // Hovering needs more power in thin air (induced power grows as 1/sqrt(density)).
        assert!(a.level_power(0.0, 0.9) > a.level_power(0.0, SEA_LEVEL_DENSITY));
        assert!(a.has_thrust(10.0, 0.0, SEA_LEVEL_DENSITY));
        // At a density ratio below 1 / (2 * 0.8) the rotors cannot hold the aircraft up.
        assert!(!a.has_thrust(0.0, 0.0, 0.7));
    }

    #[test]
    fn standard_atmosphere_density() {
        assert!((air_density(101_325.0, 288.15, 0.0) - 1.225).abs() < 1e-3);
        // About 1.2% lower pressure 100 m up.
        let p = pressure_at(101_325.0, 100.0, 288.0);
        assert!((p / 101_325.0 - 0.988).abs() < 1e-3);
        // Humid air is lighter.
        assert!(air_density(101_325.0, 300.0, 0.02) < air_density(101_325.0, 300.0, 0.0));
    }

    #[test]
    fn profile_interpolates_pressure_levels() {
        use crate::weather::tests::standard_atmosphere;
        let point = |z: f64| {
            let (t, p) = standard_atmosphere(z);
            ProfilePoint { z, p, t, q: 0.0 }
        };
        let column = [point(0.0), point(500.0), point(1000.0)];
        // Between levels, beyond the top and below the bottom.
        for z in [250.0, 800.0, 1300.0, -100.0] {
            let got = interpolate_profile(&column, z);
            let (t, p) = standard_atmosphere(z);
            // Log-linear interpolation is within 0.02% of the exact pressure.
            assert!((got.p - p).abs() < 20.0, "{z}: {} vs {p}", got.p);
            assert!((got.t - t).abs() < 0.01, "{z}");
            let want = air_density(p, t, 0.0);
            assert!((got.density() - want).abs() < 1e-3, "{z}");
        }
    }

    #[test]
    fn headwind_costs_more_than_tailwind_and_strong_crosswind_is_infeasible() {
        let a = Aircraft::default();
        let wind = |u| Air {
            u,
            v: 0.0,
            gust: 0.0,
            density: SEA_LEVEL_DENSITY,
        };
        let east = Some([1.0, 0.0]);
        let tail = a.piece(wind(6.0), east, 1000.0, 0.0).unwrap();
        let head = a.piece(wind(-6.0), east, 1000.0, 0.0).unwrap();
        assert!(head.energy_j > tail.energy_j * 1.5);
        assert!(head.headwind_m > 0.0 && tail.headwind_m < 0.0);
        assert!(a.piece(wind(25.0), Some([0.0, 1.0]), 1000.0, 0.0).is_none());
        // A steep climb in a 15 m/s tailwind: flying forward is too fast to climb 100 m in 300 m
        // at 3 m/s, but heading upwind and drifting forward at no more than 9 m/s works.
        let climb = a.piece(wind(15.0), east, 300.0, 100.0).unwrap();
        assert!(300.0 / climb.time_s <= 9.0 + 1e-9);
        // Gusts cost energy.
        let gusty = Air {
            gust: 12.0,
            ..wind(0.0)
        };
        assert!(
            a.piece(gusty, east, 1000.0, 0.0).unwrap().energy_j
                > a.piece(wind(0.0), east, 1000.0, 0.0).unwrap().energy_j
        );
    }

    #[test]
    fn calm_flat_plan_is_nearly_straight() {
        let env = Synthetic {
            air: calm(),
            ridge: None,
        };
        let p = planner(&env);
        let (start, goal) = ([-800.0, 0.0, 50.0], [800.0, 0.0, 50.0]);
        let path = p.shortcut(p.rrt_star(start, goal, CFG).unwrap());
        let cost = p.path_cost(&path).unwrap();
        let direct = p.edge(start, goal).unwrap();
        assert_eq!(path.first(), Some(&start));
        assert_eq!(path.last(), Some(&goal));
        assert!(
            cost.energy_j <= direct.energy_j * 1.02,
            "{cost:?} vs {direct:?}"
        );
    }

    #[test]
    fn plan_goes_through_the_gap_in_a_ridge() {
        let env = Synthetic {
            air: calm(),
            ridge: Some((400.0, 600.0)),
        };
        let p = planner(&env);
        let (start, goal) = ([-800.0, 0.0, 50.0], [800.0, 0.0, 50.0]);
        assert!(p.edge(start, goal).is_none());
        let path = p.shortcut(p.rrt_star(start, goal, CFG).unwrap());
        assert!(p.path_cost(&path).is_some());
        // Every point along the path keeps the clearance limits.
        for w in path.windows(2) {
            for k in 0..=100 {
                let q = lerp(w[0], w[1], k as f64 / 100.0);
                let agl = q[2] - env.ground_m(q[0], q[1]);
                assert!(
                    (MIN_AGL_M - 1e-6..=MAX_AGL_M + 1e-6).contains(&agl),
                    "{q:?}"
                );
            }
        }
    }

    #[test]
    fn plan_trip_uses_the_stored_weather() {
        let bbox = BoundingBox {
            center_lat: 39.7,
            center_lon: -105.2,
            side_m: 4000.0,
        };
        let weather = crate::weather::tests::sample(bbox);
        let mut trip = Trip::new("trip-x".into(), "x".into());
        trip.waypoints = vec![
            Waypoint {
                lat: 39.69,
                lon: -105.21,
                elevation_m: 0.0,
            },
            Waypoint {
                lat: 39.71,
                lon: -105.19,
                elevation_m: 0.0,
            },
        ];
        trip.bounding_box = Some(bbox);
        let planned = plan_trip(&trip, &weather, weather.grid.times[0] + 600).unwrap();
        let plan = planned.plan;
        assert_eq!(plan.legs.len(), 1);
        let leg = &plan.legs[0];
        assert!(leg.energy_wh > 0.0 && leg.duration_s > 0.0);
        assert!(leg.energy_wh <= leg.direct_energy_wh.unwrap() * 1.02);
        // The 5 m/s wind blows toward the east, so the north-east leg has a tailwind.
        assert!(leg.mean_headwind_ms < 0.0);
        // The standard atmosphere 150 m above sea level.
        assert!(
            (leg.mean_air_density - 1.207).abs() < 0.005,
            "{}",
            leg.mean_air_density
        );
        assert!((leg.points[0].height_agl_m - WAYPOINT_AGL_M).abs() < 1e-6);
        assert!((leg.points[0].ground_m - 100.0).abs() < 1e-3);

        let mut other = trip.clone();
        other.bounding_box = Some(BoundingBox {
            side_m: 5000.0,
            ..bbox
        });
        assert!(plan_trip(&other, &weather, 0).is_err());

        // Mission samples: a vertical takeoff, the leg and a vertical landing, timed from takeoff.
        let samples = planned.samples;
        let (first, last) = (samples[0], *samples.last().unwrap());
        assert!(first.climb_ms > 0.0 && first.agl_m < WAYPOINT_AGL_M);
        assert!(last.climb_ms < 0.0 && last.agl_m < WAYPOINT_AGL_M);
        assert_eq!(first.t_s, 0.0);
        assert!(samples
            .windows(2)
            .all(|w| (w[1].t_s - w[0].t_s - w[0].dt_s).abs() < 1e-9));
        let flown: f64 = samples.iter().map(|s| s.dt_s).sum();
        let vertical = WAYPOINT_AGL_M / 3.0 + WAYPOINT_AGL_M / 2.0;
        assert!((flown - leg.duration_s - vertical).abs() < 1.0, "{flown}");
        let mid = samples[samples.len() / 2];
        // Facing north-east, with the eastward wind behind.
        assert!((mid.heading_deg - 45.0).abs() < 20.0, "{}", mid.heading_deg);
        assert_eq!(mid.wind_e_ms, 5.0);
        assert!(mid.air_e_ms.hypot(mid.air_n_ms) > 0.0);
    }

    #[test]
    fn mission_edges_add_takeoff_and_landing() {
        let legs = vec![
            vec![[0.0, 0.0, 50.0], [100.0, 0.0, 60.0]],
            vec![[100.0, 0.0, 60.0], [100.0, 100.0, 50.0]],
        ];
        let edges = mission_edges(&legs, |_| 10.0);
        assert_eq!(edges.len(), 4);
        assert_eq!(edges[0], (0, [0.0, 0.0, 10.0], [0.0, 0.0, 50.0]));
        assert_eq!(edges[3], (1, [100.0, 100.0, 50.0], [100.0, 100.0, 10.0]));
        assert!((first_heading(&legs) - 90.0).abs() < 1e-9);
        assert!(mission_edges(&[], |_| 0.0).is_empty());
    }
}
