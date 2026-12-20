//! RRFS weather for a trip: downloads the fields the planner needs from NOAA's RRFS archive on
//! AWS, decodes the GRIB2 messages, crops them to the trip's bounding box and stores them with
//! terrain heights in a Zarr v3 store.
//!
//! Store layout (`data/weather/<trip-id>.zarr`), all zstd-compressed, one chunk per time:
//! - `u`, `v`: earth-relative wind (m/s), `[time, height_above_ground, y, x]`
//! - `geopotential_height` (m), `temperature` (K), `specific_humidity` (kg/kg) on pressure
//!   levels: `[time, isobaric, y, x]`
//! - `gust` (m/s), `surface_pressure` (Pa), `surface_height` (m), `temperature_2m` (K),
//!   `specific_humidity_2m` (kg/kg): `[time, y, x]`
//! - coordinates `time` (seconds since 1970-01-01 UTC), `height_above_ground` (m),
//!   `isobaric` (Pa), `latitude` and `longitude` (degrees, `[y, x]`)
//! - `terrain`: heights above sea level (m) on the Web Mercator pixel grid, 256 x 256 chunks

use crate::coords::LatLon;
use crate::planning::WeatherSummary;
use crate::terrain::{self, TerrainGrid};
use crate::trips::{self, BoundingBox, Trip};
use chrono::{DateTime, Duration, DurationRound, Utc};
use futures::{StreamExt, TryStreamExt};
use serde_json::{json, Map, Value};
use std::path::Path;
use std::sync::Arc;
use zarrs::array::codec::ZstdCodec;
use zarrs::array::{data_type, Array, ArrayBuilder};
use zarrs::filesystem::FilesystemStore;
use zarrs::group::{Group, GroupBuilder};

pub const RRFS_BUCKET: &str = "https://noaa-rrfs-ops-pds.s3.amazonaws.com";
pub const SOURCE: &str = "NOAA RRFS (CONUS, 3 km)";
/// Heights above ground of the RRFS wind fields used, in meters.
pub const WIND_LEVELS_M: [u32; 7] = [10, 30, 50, 80, 100, 160, 320];
/// RRFS pressure levels from 1000 hPa up to 500 hPa (about 5.5 km).
pub const PRESSURE_LEVELS_HPA: [u32; 21] = [
    1000, 975, 950, 925, 900, 875, 850, 825, 800, 775, 750, 725, 700, 675, 650, 625, 600, 575, 550,
    525, 500,
];
/// Pressure levels are kept from just below the ground to this far above it (about 550 m), which
/// covers flight heights with room for differences between model and real terrain.
const PROFILE_TOP_HPA: f64 = 60.0;
const PRESSURE_LEVEL_SPACING_HPA: f64 = 25.0;
/// Hourly forecasts downloaded, starting with the current hour.
pub const FORECAST_HOURS: i64 = 3;
/// How many hourly cycles back to look for one that has the needed forecasts.
const MAX_CYCLE_AGE_H: i64 = 6;
/// Weather is kept this far beyond the box (about two 3 km grid cells) for interpolation.
const CROP_PADDING_DEG: f64 = 0.06;
const TERRAIN_PADDING_DEG: f64 = 0.002;
const DOWNLOAD_CONCURRENCY: usize = 8;
const ZSTD_LEVEL: i32 = 5;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Bounds {
    pub south: f64,
    pub north: f64,
    pub west: f64,
    pub east: f64,
}

impl Bounds {
    pub fn of_box(b: &BoundingBox) -> Result<Self, String> {
        let corners = trips::square_corners(
            LatLon {
                lat: b.center_lat,
                lon: b.center_lon,
            },
            b.side_m,
        )?;
        let lats = corners.iter().map(|c| c.lat);
        let lons = corners.iter().map(|c| c.lon);
        let bounds = Bounds {
            south: lats.clone().fold(f64::INFINITY, f64::min),
            north: lats.fold(f64::NEG_INFINITY, f64::max),
            west: lons.clone().fold(f64::INFINITY, f64::min),
            east: lons.fold(f64::NEG_INFINITY, f64::max),
        };
        if bounds.east - bounds.west > 180.0 {
            return Err("Bounding boxes across the antimeridian are not supported".into());
        }
        Ok(bounds)
    }

    pub fn padded(&self, deg: f64) -> Self {
        Bounds {
            south: self.south - deg,
            north: self.north + deg,
            west: self.west - deg,
            east: self.east + deg,
        }
    }

    fn contains(&self, lat: f64, lon: f64) -> bool {
        (self.south..=self.north).contains(&lat) && (self.west..=self.east).contains(&lon)
    }
}

/// RRFS fields on the cropped grid. Per-time layouts are `[time][level][y][x]` for level fields
/// and `[time][y][x]` for surface fields.
#[derive(Debug, Clone, PartialEq)]
pub struct WeatherGrid {
    /// Forecast valid times, seconds since 1970-01-01 UTC.
    pub times: Vec<i64>,
    /// Wind heights above ground, m.
    pub levels_m: Vec<f64>,
    /// Pressure levels, Pa, highest pressure (lowest altitude) first.
    pub pressure_levels_pa: Vec<f64>,
    pub ny: usize,
    pub nx: usize,
    pub lat: Vec<f64>,
    pub lon: Vec<f64>,
    /// Earth-relative wind toward the east and north, m/s.
    pub u: Vec<f32>,
    pub v: Vec<f32>,
    /// Geopotential height of each pressure level, m above sea level.
    pub geopotential_height: Vec<f32>,
    /// Temperature on pressure levels, K.
    pub temperature: Vec<f32>,
    /// Specific humidity on pressure levels, kg/kg.
    pub specific_humidity: Vec<f32>,
    /// Surface gust speed, m/s.
    pub gust: Vec<f32>,
    /// Surface pressure, Pa.
    pub surface_pressure: Vec<f32>,
    /// Model terrain height, m above sea level.
    pub surface_height: Vec<f32>,
    /// Temperature 2 m above ground, K.
    pub temperature_2m: Vec<f32>,
    /// Specific humidity 2 m above ground, kg/kg.
    pub specific_humidity_2m: Vec<f32>,
}

/// Everything stored for a trip.
#[derive(Debug, Clone, PartialEq)]
pub struct TripWeather {
    /// RRFS cycle, seconds since 1970-01-01 UTC.
    pub cycle: i64,
    /// The bounding box the data covers.
    pub bounding_box: BoundingBox,
    pub grid: WeatherGrid,
    pub terrain: TerrainGrid,
}

pub fn iso(seconds: i64) -> String {
    DateTime::<Utc>::from_timestamp(seconds, 0)
        .map(|t| t.format("%Y-%m-%dT%H:%M:%SZ").to_string())
        .unwrap_or_default()
}

pub async fn get_bytes(
    client: &reqwest::Client,
    url: &str,
    range: Option<(u64, Option<u64>)>,
) -> Result<Vec<u8>, String> {
    let mut request = client.get(url);
    if let Some((start, end)) = range {
        let end = end.map(|e| e.to_string()).unwrap_or_default();
        request = request.header(reqwest::header::RANGE, format!("bytes={start}-{end}"));
    }
    let response = request
        .send()
        .await
        .and_then(|r| r.error_for_status())
        .map_err(|e| format!("Download failed: {e}"))?;
    response
        .bytes()
        .await
        .map(|b| b.to_vec())
        .map_err(|e| format!("Download failed: {e}"))
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Product {
    /// 2D fields: near-surface winds, gusts and surface state.
    Surface,
    /// Pressure-level fields.
    PressureLevels,
}

impl Product {
    fn name(self) -> &'static str {
        match self {
            Product::Surface => "2dfld",
            Product::PressureLevels => "prslev",
        }
    }
}

/// URL of an RRFS CONUS GRIB2 file.
fn file_url(cycle: DateTime<Utc>, product: Product, fxx: u32) -> String {
    format!(
        "{RRFS_BUCKET}/rrfs.{d}/{h}/rrfs.t{h}z.{p}.3km.f{fxx:03}.conus.grib2",
        d = cycle.format("%Y%m%d"),
        h = cycle.format("%H"),
        p = product.name(),
    )
}

/// The newest RRFS cycle whose forecasts cover the hours from now on, and their forecast hours.
async fn find_cycle(
    client: &reqwest::Client,
    now: DateTime<Utc>,
) -> Result<(DateTime<Utc>, Vec<u32>), String> {
    let hour = now
        .duration_trunc(Duration::hours(1))
        .map_err(|e| e.to_string())?;
    for age in 0..=MAX_CYCLE_AGE_H {
        let cycle = hour - Duration::hours(age);
        let hours: Vec<u32> = (age..age + FORECAST_HOURS).map(|h| h as u32).collect();
        let last = hours[hours.len() - 1];
        let mut available = true;
        for product in [Product::Surface, Product::PressureLevels] {
            let idx = format!("{}.idx", file_url(cycle, product, last));
            available &= client
                .head(&idx)
                .send()
                .await
                .is_ok_and(|r| r.status().is_success());
        }
        if available {
            return Ok((cycle, hours));
        }
    }
    Err("No recent RRFS forecast is available from NOAA".into())
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum Field {
    U(usize),
    V(usize),
    Gust,
    SurfacePressure,
    SurfaceHeight,
    Temperature2m,
    Humidity2m,
    /// Pressure-level fields, by index into the selected levels.
    Height(usize),
    Temperature(usize),
    Humidity(usize),
}

impl Field {
    fn surface() -> Vec<Field> {
        (0..WIND_LEVELS_M.len())
            .flat_map(|l| [Field::U(l), Field::V(l)])
            .chain([
                Field::Gust,
                Field::SurfacePressure,
                Field::SurfaceHeight,
                Field::Temperature2m,
                Field::Humidity2m,
            ])
            .collect()
    }

    fn pressure_levels(count: usize) -> Vec<Field> {
        (0..count)
            .flat_map(|k| [Field::Height(k), Field::Temperature(k), Field::Humidity(k)])
            .collect()
    }

    /// The part of a GRIB2 `.idx` inventory line that identifies the field.
    fn idx_key(self, levels_hpa: &[u32]) -> String {
        match self {
            Field::U(l) => format!(":UGRD:{} m above ground:", WIND_LEVELS_M[l]),
            Field::V(l) => format!(":VGRD:{} m above ground:", WIND_LEVELS_M[l]),
            Field::Gust => ":GUST:surface:".into(),
            Field::SurfacePressure => ":PRES:surface:".into(),
            Field::SurfaceHeight => ":HGT:surface:".into(),
            Field::Temperature2m => ":TMP:2 m above ground:".into(),
            Field::Humidity2m => ":SPFH:2 m above ground:".into(),
            Field::Height(k) => format!(":HGT:{} mb:", levels_hpa[k]),
            Field::Temperature(k) => format!(":TMP:{} mb:", levels_hpa[k]),
            Field::Humidity(k) => format!(":SPFH:{} mb:", levels_hpa[k]),
        }
    }
}

/// Byte ranges (start, inclusive end or `None` for the rest of the file) of the inventory lines
/// matching each key.
pub fn idx_ranges(idx: &str, keys: &[String]) -> Result<Vec<(u64, Option<u64>)>, String> {
    let lines: Vec<(u64, &str)> = idx
        .lines()
        .filter_map(|line| {
            let offset = line.split(':').nth(1)?.parse().ok()?;
            Some((offset, line))
        })
        .collect();
    keys.iter()
        .map(|key| {
            let i = lines
                .iter()
                .position(|(_, line)| line.contains(key.as_str()))
                .ok_or_else(|| format!("RRFS file has no{}", key.trim_end_matches(':')))?;
            Ok((lines[i].0, lines.get(i + 1).map(|(next, _)| next - 1)))
        })
        .collect()
}

/// The pressure levels (hPa) from just below the highest surface pressure to `PROFILE_TOP_HPA`
/// above the lowest one, so every flight height lies between two of them.
pub fn select_pressure_levels(min_surface_hpa: f64, max_surface_hpa: f64) -> Vec<u32> {
    let bottom = max_surface_hpa + PRESSURE_LEVEL_SPACING_HPA;
    let top = min_surface_hpa - PROFILE_TOP_HPA - PRESSURE_LEVEL_SPACING_HPA;
    let levels: Vec<u32> = PRESSURE_LEVELS_HPA
        .into_iter()
        .filter(|&p| (top..=bottom).contains(&f64::from(p)))
        .collect();
    if levels.len() >= 2 {
        return levels;
    }
    // Surfaces above the 500 hPa level: use the two highest levels.
    PRESSURE_LEVELS_HPA[PRESSURE_LEVELS_HPA.len() - 2..].to_vec()
}

/// Lambert conformal cone constant for standard parallels `lat1` and `lat2` (degrees).
pub fn cone_constant(lat1: f64, lat2: f64) -> f64 {
    let (p1, p2) = (lat1.to_radians(), lat2.to_radians());
    if (lat1 - lat2).abs() < 1e-9 {
        return p1.sin();
    }
    let t = |p: f64| (std::f64::consts::FRAC_PI_4 + p / 2.0).tan();
    (p1.cos() / p2.cos()).ln() / (t(p2) / t(p1)).ln()
}

/// Rotates grid-relative wind on a Lambert conformal grid to earth-relative (east, north).
pub fn rotate_to_earth(u: f64, v: f64, lon: f64, lon_0: f64, cone: f64) -> (f64, f64) {
    let angle = (cone * trips::wrap_lon(lon - lon_0)).to_radians();
    let (s, c) = angle.sin_cos();
    (c * u + s * v, -s * u + c * v)
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Crop {
    y0: usize,
    x0: usize,
    ny: usize,
    nx: usize,
    full_nx: usize,
}

impl Crop {
    fn find(lat: &[f64], lon: &[f64], full_nx: usize, b: &Bounds) -> Option<Crop> {
        let (mut y0, mut y1, mut x0, mut x1) = (usize::MAX, 0, usize::MAX, 0);
        for (k, (&la, &lo)) in lat.iter().zip(lon).enumerate() {
            if b.contains(la, trips::wrap_lon(lo)) {
                let (y, x) = (k / full_nx, k % full_nx);
                (y0, y1, x0, x1) = (y0.min(y), y1.max(y), x0.min(x), x1.max(x));
            }
        }
        (y0 != usize::MAX && y1 > y0 && x1 > x0).then(|| Crop {
            y0,
            x0,
            ny: y1 - y0 + 1,
            nx: x1 - x0 + 1,
            full_nx,
        })
    }

    fn apply(&self, data: &[f64]) -> Vec<f64> {
        (self.y0..self.y0 + self.ny)
            .flat_map(|y| {
                let start = y * self.full_nx + self.x0;
                data[start..start + self.nx].iter().copied()
            })
            .collect()
    }
}

fn grib_err(e: gribberish::error::GribberishError) -> String {
    format!("Could not decode RRFS GRIB2: {e}")
}

/// Decodes GRIB2 messages on the RRFS Lambert conformal grid and crops them to the trip.
struct Decoder {
    dims: (usize, usize),
    crop: Crop,
    lat: Vec<f64>,
    lon: Vec<f64>,
    lon_0: f64,
    cone: f64,
}

impl Decoder {
    fn new(message: &[u8], bounds: &Bounds) -> Result<Self, String> {
        let msg = gribberish::message::read_message(message, 0).ok_or("Not a GRIB2 message")?;
        let dims = msg.grid_dimensions().map_err(grib_err)?;
        let (lat, lon) = msg.latlng_projector().map_err(grib_err)?.lat_lng();
        let params = msg.grid_template().map_err(grib_err)?.proj_params();
        let (Some(&lon_0), Some(&lat_1), Some(&lat_2)) = (
            params.get("lon_0"),
            params.get("lat_1"),
            params.get("lat_2"),
        ) else {
            return Err("RRFS grid is not Lambert conformal".into());
        };
        let crop = Crop::find(&lat, &lon, dims.1, bounds)
            .ok_or("The bounding box is outside the RRFS CONUS domain")?;
        Ok(Decoder {
            dims,
            lat: crop.apply(&lat),
            lon: crop.apply(&lon).into_iter().map(trips::wrap_lon).collect(),
            crop,
            lon_0,
            cone: cone_constant(lat_1, lat_2),
        })
    }

    fn values(&self, message: &[u8]) -> Result<Vec<f64>, String> {
        let msg = gribberish::message::read_message(message, 0).ok_or("Not a GRIB2 message")?;
        if msg.grid_dimensions().map_err(grib_err)? != self.dims {
            return Err("RRFS fields are on different grids".into());
        }
        Ok(self.crop.apply(&msg.data().map_err(grib_err)?))
    }
}

impl WeatherGrid {
    fn empty(times: Vec<i64>, decoder: &Decoder) -> Self {
        let cells = decoder.crop.ny * decoder.crop.nx;
        let surface = vec![f32::NAN; times.len() * cells];
        let winds = vec![f32::NAN; times.len() * WIND_LEVELS_M.len() * cells];
        WeatherGrid {
            levels_m: WIND_LEVELS_M.iter().map(|&l| f64::from(l)).collect(),
            pressure_levels_pa: Vec::new(),
            ny: decoder.crop.ny,
            nx: decoder.crop.nx,
            lat: decoder.lat.clone(),
            lon: decoder.lon.clone(),
            u: winds.clone(),
            v: winds,
            geopotential_height: Vec::new(),
            temperature: Vec::new(),
            specific_humidity: Vec::new(),
            gust: surface.clone(),
            surface_pressure: surface.clone(),
            surface_height: surface.clone(),
            temperature_2m: surface.clone(),
            specific_humidity_2m: surface,
            times,
        }
    }

    fn set_pressure_levels(&mut self, levels_hpa: &[u32]) {
        self.pressure_levels_pa = levels_hpa.iter().map(|&p| f64::from(p) * 100.0).collect();
        let len = self.times.len() * levels_hpa.len() * self.ny * self.nx;
        self.geopotential_height = vec![f32::NAN; len];
        self.temperature = vec![f32::NAN; len];
        self.specific_humidity = vec![f32::NAN; len];
    }

    fn put(&mut self, t: usize, field: Field, values: &[f64]) {
        let cells = self.ny * self.nx;
        let (nl, np) = (self.levels_m.len(), self.pressure_levels_pa.len());
        let (target, offset) = match field {
            Field::U(l) => (&mut self.u, (t * nl + l) * cells),
            Field::V(l) => (&mut self.v, (t * nl + l) * cells),
            Field::Height(k) => (&mut self.geopotential_height, (t * np + k) * cells),
            Field::Temperature(k) => (&mut self.temperature, (t * np + k) * cells),
            Field::Humidity(k) => (&mut self.specific_humidity, (t * np + k) * cells),
            Field::Gust => (&mut self.gust, t * cells),
            Field::SurfacePressure => (&mut self.surface_pressure, t * cells),
            Field::SurfaceHeight => (&mut self.surface_height, t * cells),
            Field::Temperature2m => (&mut self.temperature_2m, t * cells),
            Field::Humidity2m => (&mut self.specific_humidity_2m, t * cells),
        };
        for (dst, src) in target[offset..offset + cells].iter_mut().zip(values) {
            *dst = *src as f32;
        }
    }

    /// RRFS Lambert grids carry grid-relative winds (GRIB2 resolution flag bit 5).
    fn rotate_winds(&mut self, decoder: &Decoder) {
        let cells = self.ny * self.nx;
        for k in 0..self.u.len() {
            let (u, v) = rotate_to_earth(
                f64::from(self.u[k]),
                f64::from(self.v[k]),
                self.lon[k % cells],
                decoder.lon_0,
                decoder.cone,
            );
            (self.u[k], self.v[k]) = (u as f32, v as f32);
        }
    }
}

type Message = (usize, Field, Vec<u8>);

/// Downloads `fields` of `product` for every forecast hour, as (time index, field, GRIB2 bytes).
async fn fetch_fields(
    client: &reqwest::Client,
    cycle: DateTime<Utc>,
    hours: &[u32],
    product: Product,
    fields: &[Field],
    levels_hpa: &[u32],
) -> Result<Vec<Message>, String> {
    let keys: Vec<String> = fields.iter().map(|f| f.idx_key(levels_hpa)).collect();
    let mut jobs = Vec::new();
    for (t, &fxx) in hours.iter().enumerate() {
        let url = file_url(cycle, product, fxx);
        let idx = get_bytes(client, &format!("{url}.idx"), None).await?;
        let ranges = idx_ranges(&String::from_utf8_lossy(&idx), &keys)?;
        for (&field, range) in fields.iter().zip(ranges) {
            jobs.push((t, field, url.clone(), range));
        }
    }
    futures::stream::iter(jobs)
        .map(|(t, field, url, range)| async move {
            get_bytes(client, &url, Some(range))
                .await
                .map(|b| (t, field, b))
        })
        .buffer_unordered(DOWNLOAD_CONCURRENCY)
        .try_collect()
        .await
}

async fn blocking<T: Send + 'static>(
    f: impl FnOnce() -> Result<T, String> + Send + 'static,
) -> Result<T, String> {
    tokio::task::spawn_blocking(f)
        .await
        .map_err(|e| e.to_string())?
}

/// Downloads and decodes the RRFS forecast and terrain for the trip's bounding box: near-surface
/// fields first, then the pressure levels that bracket the flight heights.
pub async fn download(
    client: &reqwest::Client,
    trip: &Trip,
    now: DateTime<Utc>,
) -> Result<TripWeather, String> {
    let bounding_box = trip
        .bounding_box
        .ok_or("Draw a bounding box for the trip first")?;
    let bounds = Bounds::of_box(&bounding_box)?;
    let (cycle, hours) = find_cycle(client, now).await?;
    let times: Vec<i64> = hours
        .iter()
        .map(|&h| (cycle + Duration::hours(i64::from(h))).timestamp())
        .collect();

    let surface = fetch_fields(
        client,
        cycle,
        &hours,
        Product::Surface,
        &Field::surface(),
        &[],
    )
    .await?;
    let crop_bounds = bounds.padded(CROP_PADDING_DEG);
    let (decoder, mut grid) = blocking(move || {
        let decoder = Decoder::new(&surface.first().ok_or("No RRFS data")?.2, &crop_bounds)?;
        let mut grid = WeatherGrid::empty(times, &decoder);
        for (t, field, bytes) in &surface {
            grid.put(*t, *field, &decoder.values(bytes)?);
        }
        grid.rotate_winds(&decoder);
        Ok((decoder, grid))
    })
    .await?;

    let pressures = grid.surface_pressure.iter().map(|&p| f64::from(p) / 100.0);
    let levels = select_pressure_levels(
        pressures.clone().fold(f64::INFINITY, f64::min),
        pressures.fold(f64::NEG_INFINITY, f64::max),
    );
    let fields = Field::pressure_levels(levels.len());
    let aloft = fetch_fields(
        client,
        cycle,
        &hours,
        Product::PressureLevels,
        &fields,
        &levels,
    )
    .await?;
    let terrain = terrain::fetch(client, &bounds.padded(TERRAIN_PADDING_DEG)).await?;
    let grid = blocking(move || {
        grid.set_pressure_levels(&levels);
        for (t, field, bytes) in &aloft {
            grid.put(*t, *field, &decoder.values(bytes)?);
        }
        Ok(grid)
    })
    .await?;
    Ok(TripWeather {
        cycle: cycle.timestamp(),
        bounding_box,
        grid,
        terrain,
    })
}

fn zarr_err(e: impl std::fmt::Display) -> String {
    format!("Zarr store error: {e}")
}

fn summary(w: &TripWeather, store: &Path) -> WeatherSummary {
    WeatherSummary {
        source: SOURCE.into(),
        cycle: iso(w.cycle),
        valid_times: w.grid.times.iter().map(|&t| iso(t)).collect(),
        variables: [
            "wind",
            "gust",
            "pressure",
            "geopotential height",
            "temperature",
            "humidity",
            "terrain",
        ]
        .map(String::from)
        .to_vec(),
        levels_m: w.grid.levels_m.clone(),
        pressure_levels_hpa: w
            .grid
            .pressure_levels_pa
            .iter()
            .map(|p| p / 100.0)
            .collect(),
        grid: [w.grid.ny, w.grid.nx],
        terrain_grid: [w.terrain.height, w.terrain.width],
        terrain_resolution_m: w.terrain.resolution_m(w.bounding_box.center_lat),
        store: store.display().to_string(),
        size_bytes: 0,
    }
}

fn dir_size(path: &Path) -> u64 {
    std::fs::read_dir(path)
        .into_iter()
        .flatten()
        .flatten()
        .map(|e| match e.file_type() {
            Ok(t) if t.is_dir() => dir_size(&e.path()),
            _ => e.metadata().map(|m| m.len()).unwrap_or(0),
        })
        .sum()
}

struct ArraySpec<'a> {
    name: &'a str,
    shape: Vec<u64>,
    chunks: Vec<u64>,
    dims: &'a [&'a str],
    attrs: Value,
}

fn write_array<T: zarrs::array::Element + Copy>(
    store: &Arc<FilesystemStore>,
    spec: ArraySpec,
    data_type: zarrs::array::DataType,
    fill: impl Into<zarrs::array::FillValue>,
    data: &[T],
) -> Result<(), String> {
    let mut builder = ArrayBuilder::new(spec.shape, spec.chunks, data_type, fill.into());
    builder
        .bytes_to_bytes_codecs(vec![Arc::new(ZstdCodec::new(ZSTD_LEVEL, false))])
        .dimension_names(Some(spec.dims.to_vec()));
    if let Value::Object(attrs) = spec.attrs {
        builder.attributes(attrs);
    }
    let array = builder
        .build(store.clone(), &format!("/{}", spec.name))
        .map_err(zarr_err)?;
    array.store_metadata().map_err(zarr_err)?;
    array
        .store_array_subset(&array.subset_all(), data)
        .map_err(zarr_err)
}

/// Writes the trip's weather to a Zarr store at `path` (a directory), replacing any existing one.
/// The store is written next to `path` first and then renamed into place.
pub fn write_store(path: &Path, w: &TripWeather) -> Result<WeatherSummary, String> {
    let tmp = path.with_extension(format!("zarr.tmp-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    write_store_at(&tmp, w).inspect_err(|_| {
        let _ = std::fs::remove_dir_all(&tmp);
    })?;
    let _ = std::fs::remove_dir_all(path);
    std::fs::rename(&tmp, path).map_err(zarr_err)?;
    read_summary(path)
}

const LEVEL_DIMS: [&str; 4] = ["time", "height_above_ground", "y", "x"];
const PRESSURE_DIMS: [&str; 4] = ["time", "isobaric", "y", "x"];
const SURFACE_DIMS: [&str; 3] = ["time", "y", "x"];

/// (name, data, dimensions, units, description) of a stored variable.
type Variable<'a> = (
    &'static str,
    &'a Vec<f32>,
    &'static [&'static str],
    &'static str,
    &'static str,
);

/// The variables with levels.
fn level_fields(g: &WeatherGrid) -> [Variable<'_>; 5] {
    [
        (
            "u",
            &g.u,
            &LEVEL_DIMS,
            "m s-1",
            "Earth-relative wind toward the east",
        ),
        (
            "v",
            &g.v,
            &LEVEL_DIMS,
            "m s-1",
            "Earth-relative wind toward the north",
        ),
        (
            "geopotential_height",
            &g.geopotential_height,
            &PRESSURE_DIMS,
            "m",
            "Geopotential height",
        ),
        (
            "temperature",
            &g.temperature,
            &PRESSURE_DIMS,
            "K",
            "Air temperature",
        ),
        (
            "specific_humidity",
            &g.specific_humidity,
            &PRESSURE_DIMS,
            "kg kg-1",
            "Specific humidity",
        ),
    ]
}

/// The surface variables.
fn surface_fields(g: &WeatherGrid) -> [Variable<'_>; 5] {
    [
        (
            "gust",
            &g.gust,
            &SURFACE_DIMS,
            "m s-1",
            "Surface wind gust speed",
        ),
        (
            "surface_pressure",
            &g.surface_pressure,
            &SURFACE_DIMS,
            "Pa",
            "Surface pressure",
        ),
        (
            "surface_height",
            &g.surface_height,
            &SURFACE_DIMS,
            "m",
            "Model terrain height above sea level",
        ),
        (
            "temperature_2m",
            &g.temperature_2m,
            &SURFACE_DIMS,
            "K",
            "Temperature 2 m above ground",
        ),
        (
            "specific_humidity_2m",
            &g.specific_humidity_2m,
            &SURFACE_DIMS,
            "kg kg-1",
            "Specific humidity 2 m above ground",
        ),
    ]
}

fn write_store_at(path: &Path, w: &TripWeather) -> Result<(), String> {
    std::fs::create_dir_all(path).map_err(zarr_err)?;
    let store = Arc::new(FilesystemStore::new(path).map_err(zarr_err)?);
    let g = &w.grid;
    let (nt, ny, nx) = (g.times.len() as u64, g.ny as u64, g.nx as u64);

    let mut attrs = Map::new();
    attrs.insert("summary".into(), json!(summary(w, path)));
    attrs.insert("bounding_box".into(), json!(w.bounding_box));
    attrs.insert(
        "description".into(),
        json!("RRFS forecast cropped to a DroneOps trip's bounding box, with terrain heights"),
    );
    GroupBuilder::new()
        .attributes(attrs)
        .build(store.clone(), "/")
        .map_err(zarr_err)?
        .store_metadata()
        .map_err(zarr_err)?;

    for (name, data, dims, units, long_name) in level_fields(g) {
        let levels = if dims[1] == "isobaric" {
            g.pressure_levels_pa.len()
        } else {
            g.levels_m.len()
        } as u64;
        let spec = ArraySpec {
            name,
            shape: vec![nt, levels, ny, nx],
            chunks: vec![1, levels.max(1), ny, nx],
            dims,
            attrs: json!({"units": units, "long_name": long_name}),
        };
        write_array(&store, spec, data_type::float32(), f32::NAN, data)?;
    }
    for (name, data, dims, units, long_name) in surface_fields(g) {
        let spec = ArraySpec {
            name,
            shape: vec![nt, ny, nx],
            chunks: vec![1, ny, nx],
            dims,
            attrs: json!({"units": units, "long_name": long_name}),
        };
        write_array(&store, spec, data_type::float32(), f32::NAN, data)?;
    }
    for (name, data) in [("latitude", &g.lat), ("longitude", &g.lon)] {
        let spec = ArraySpec {
            name,
            shape: vec![ny, nx],
            chunks: vec![ny, nx],
            dims: &["y", "x"],
            attrs: json!({"units": "degrees"}),
        };
        write_array(&store, spec, data_type::float64(), f64::NAN, data)?;
    }
    for (name, data, units) in [
        ("height_above_ground", &g.levels_m, "m"),
        ("isobaric", &g.pressure_levels_pa, "Pa"),
    ] {
        let n = data.len() as u64;
        let spec = ArraySpec {
            name,
            shape: vec![n],
            chunks: vec![n.max(1)],
            dims: &[name],
            attrs: json!({"units": units}),
        };
        write_array(&store, spec, data_type::float64(), f64::NAN, data)?;
    }
    let spec = ArraySpec {
        name: "time",
        shape: vec![nt],
        chunks: vec![nt],
        dims: &["time"],
        attrs: json!({"units": "seconds since 1970-01-01T00:00:00Z", "rrfs_cycle": iso(w.cycle)}),
    };
    write_array(&store, spec, data_type::int64(), 0i64, &g.times)?;

    let t = &w.terrain;
    let tile = terrain::TILE_PX as u64;
    let spec = ArraySpec {
        name: "terrain",
        shape: vec![t.height as u64, t.width as u64],
        chunks: vec![tile, tile],
        dims: &["terrain_y", "terrain_x"],
        attrs: json!({
            "units": "m",
            "long_name": "Terrain height above sea level",
            "source": terrain::TERRAIN_TILES_URL,
            "crs": "EPSG:3857 pixel grid",
            "zoom": t.zoom,
            "tile_x": t.tile_x,
            "tile_y": t.tile_y,
        }),
    };
    write_array(&store, spec, data_type::float32(), f32::NAN, &t.heights)
}

fn open_store(path: &Path) -> Result<Arc<FilesystemStore>, String> {
    if !path.join("zarr.json").is_file() {
        return Err("No weather has been downloaded for this trip".into());
    }
    FilesystemStore::new(path).map(Arc::new).map_err(zarr_err)
}

pub fn read_summary(path: &Path) -> Result<WeatherSummary, String> {
    let store = open_store(path)?;
    let group = Group::open(store, "/").map_err(zarr_err)?;
    let mut s: WeatherSummary = group
        .attributes()
        .get("summary")
        .cloned()
        .ok_or("Weather store has no summary")
        .and_then(|v| serde_json::from_value(v).map_err(|_| "Bad weather summary"))?;
    s.store = path.display().to_string();
    s.size_bytes = dir_size(path);
    Ok(s)
}

/// An array's data, shape and attributes.
type ArrayContents<T> = (Vec<T>, Vec<u64>, Map<String, Value>);

fn read_array<T: zarrs::array::ElementOwned>(
    store: &Arc<FilesystemStore>,
    name: &str,
) -> Result<ArrayContents<T>, String> {
    let array = Array::open(store.clone(), &format!("/{name}")).map_err(zarr_err)?;
    let data = array
        .retrieve_array_subset::<Vec<T>>(&array.subset_all())
        .map_err(zarr_err)?;
    Ok((data, array.shape().to_vec(), array.attributes().clone()))
}

pub fn read_store(path: &Path) -> Result<TripWeather, String> {
    let store = open_store(path)?;
    let group = Group::open(store.clone(), "/").map_err(zarr_err)?;
    let bounding_box: BoundingBox = group
        .attributes()
        .get("bounding_box")
        .cloned()
        .and_then(|v| serde_json::from_value(v).ok())
        .ok_or("Weather store has no bounding box")?;
    let f32s = |name: &str| read_array::<f32>(&store, name).map(|a| a.0);
    let f64s = |name: &str| read_array::<f64>(&store, name).map(|a| a.0);
    let (lat, shape, _) = read_array::<f64>(&store, "latitude")?;
    let (times, _, time_attrs) = read_array::<i64>(&store, "time")?;
    let (heights, tshape, tattrs) = read_array::<f32>(&store, "terrain")?;
    let attr = |key: &str| -> Result<u32, String> {
        tattrs
            .get(key)
            .and_then(Value::as_u64)
            .map(|v| v as u32)
            .ok_or_else(|| format!("Terrain has no {key}"))
    };
    let cycle = time_attrs
        .get("rrfs_cycle")
        .and_then(Value::as_str)
        .and_then(|s| DateTime::parse_from_rfc3339(s).ok())
        .map_or(0, |t| t.timestamp());
    Ok(TripWeather {
        cycle,
        bounding_box,
        grid: WeatherGrid {
            times,
            levels_m: f64s("height_above_ground")?,
            pressure_levels_pa: f64s("isobaric")?,
            ny: shape[0] as usize,
            nx: shape[1] as usize,
            lat,
            lon: f64s("longitude")?,
            u: f32s("u")?,
            v: f32s("v")?,
            geopotential_height: f32s("geopotential_height")?,
            temperature: f32s("temperature")?,
            specific_humidity: f32s("specific_humidity")?,
            gust: f32s("gust")?,
            surface_pressure: f32s("surface_pressure")?,
            surface_height: f32s("surface_height")?,
            temperature_2m: f32s("temperature_2m")?,
            specific_humidity_2m: f32s("specific_humidity_2m")?,
        },
        terrain: TerrainGrid {
            zoom: attr("zoom")?,
            tile_x: attr("tile_x")?,
            tile_y: attr("tile_y")?,
            width: tshape[1] as usize,
            height: tshape[0] as usize,
            heights,
        },
    })
}

#[cfg(test)]
pub mod tests {
    use super::*;

    /// International Standard Atmosphere temperature (K) and pressure (Pa) at height `z` (m).
    pub fn standard_atmosphere(z: f64) -> (f64, f64) {
        let t = 288.15 - 0.0065 * z;
        (t, 101_325.0 * (t / 288.15).powf(5.255_88))
    }

    /// A small synthetic store: a uniform 5 m/s wind toward the east over flat terrain 100 m above
    /// sea level, in a dry standard atmosphere.
    pub fn sample(bounding_box: BoundingBox) -> TripWeather {
        let (ny, nx, nt) = (4, 5, 2);
        let cells = ny * nx;
        let b = Bounds::of_box(&bounding_box)
            .unwrap()
            .padded(CROP_PADDING_DEG);
        let lat: Vec<f64> = (0..cells)
            .map(|k| b.south + (b.north - b.south) * (k / nx) as f64 / (ny - 1) as f64)
            .collect();
        let lon: Vec<f64> = (0..cells)
            .map(|k| b.west + (b.east - b.west) * (k % nx) as f64 / (nx - 1) as f64)
            .collect();
        let zoom = 12;
        let (xs, ys) = terrain::tile_range(&b, zoom);
        let (w, h) = (xs.clone().count() * 256, ys.clone().count() * 256);
        let ground = 100.0;
        let (t0, p0) = standard_atmosphere(ground);
        let levels = [1000.0, 975.0, 950.0];
        // Heights of the pressure levels in the standard atmosphere.
        let z_of = |p: f64| 288.15 / 0.0065 * (1.0 - (p / 101_325.0).powf(1.0 / 5.255_88));
        let per_level = |f: &dyn Fn(f64) -> f64| -> Vec<f32> {
            (0..nt)
                .flat_map(|_| {
                    levels
                        .iter()
                        .flat_map(|&p| vec![f(p * 100.0) as f32; cells])
                })
                .collect()
        };
        let nl = WIND_LEVELS_M.len();
        TripWeather {
            cycle: 1_797_750_000,
            bounding_box,
            grid: WeatherGrid {
                times: vec![1_797_753_600, 1_797_757_200],
                levels_m: WIND_LEVELS_M.iter().map(|&l| f64::from(l)).collect(),
                pressure_levels_pa: levels.iter().map(|p| p * 100.0).collect(),
                ny,
                nx,
                lat,
                lon,
                u: vec![5.0; nt * nl * cells],
                v: vec![0.0; nt * nl * cells],
                geopotential_height: per_level(&|p| z_of(p)),
                temperature: per_level(&|p| standard_atmosphere(z_of(p)).0),
                specific_humidity: per_level(&|_| 0.0),
                gust: vec![7.0; nt * cells],
                surface_pressure: vec![p0 as f32; nt * cells],
                surface_height: vec![ground as f32; nt * cells],
                temperature_2m: vec![t0 as f32; nt * cells],
                specific_humidity_2m: vec![0.0; nt * cells],
            },
            terrain: TerrainGrid {
                zoom,
                tile_x: *xs.start(),
                tile_y: *ys.start(),
                width: w,
                height: h,
                heights: vec![ground as f32; w * h],
            },
        }
    }

    #[test]
    fn zarr_store_round_trips() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("trip-1.zarr");
        let bbox = BoundingBox {
            center_lat: 39.7,
            center_lon: -105.2,
            side_m: 4000.0,
        };
        let w = sample(bbox);
        let s = write_store(&path, &w).unwrap();
        assert_eq!(s.grid, [4, 5]);
        assert_eq!(s.valid_times.len(), 2);
        assert_eq!(s.pressure_levels_hpa, vec![1000.0, 975.0, 950.0]);
        assert!(s.size_bytes > 0);
        assert_eq!(read_store(&path).unwrap(), w);
        // Replacing an existing store works too.
        write_store(&path, &w).unwrap();
        assert!(path.join("geopotential_height/zarr.json").is_file());
        assert_eq!(read_summary(&path).unwrap().cycle, iso(w.cycle));
    }

    #[test]
    fn crop_outside_the_grid_is_none() {
        let (lat, lon) = (
            vec![40.0, 40.0, 41.0, 41.0],
            vec![-100.0, -99.0, -100.0, -99.0],
        );
        let far = Bounds {
            south: 10.0,
            north: 11.0,
            west: 0.0,
            east: 1.0,
        };
        assert_eq!(Crop::find(&lat, &lon, 2, &far), None);
        let all = Bounds {
            south: 39.0,
            north: 42.0,
            west: -101.0,
            east: -98.0,
        };
        assert_eq!(
            Crop::find(&lat, &lon, 2, &all).map(|c| (c.ny, c.nx)),
            Some((2, 2))
        );
    }

    #[test]
    fn missing_store_is_reported() {
        let dir = tempfile::tempdir().unwrap();
        assert!(read_summary(&dir.path().join("none.zarr")).is_err());
    }

    #[test]
    fn idx_ranges_find_fields() {
        let idx = "88:91728147:d=2026122003:UGRD:10 m above ground:1 hour fcst:\n\
                   89:93613415:d=2026122003:VGRD:10 m above ground:1 hour fcst:\n\
                   10:9338990:d=2026122003:GUST:surface:1 hour fcst:\n";
        let keys = [Field::V(0).idx_key(&[]), Field::Gust.idx_key(&[])];
        assert_eq!(
            idx_ranges(idx, &keys).unwrap(),
            vec![(93613415, Some(9338989)), (9338990, None)]
        );
        assert!(idx_ranges(idx, &[Field::U(3).idx_key(&[])]).is_err());
        assert_eq!(Field::Temperature(1).idx_key(&[1000, 975]), ":TMP:975 mb:");
    }

    #[test]
    fn pressure_levels_bracket_the_flight_heights() {
        // Near sea level, 1000 hPa may be below or above the ground.
        assert_eq!(select_pressure_levels(1013.0, 1016.0), vec![1000, 975, 950]);
        // Denver, about 840 hPa.
        assert_eq!(
            select_pressure_levels(835.0, 845.0),
            vec![850, 825, 800, 775, 750]
        );
        assert_eq!(select_pressure_levels(400.0, 410.0), vec![525, 500]);
    }

    #[test]
    fn file_urls_follow_the_noaa_layout() {
        let cycle = DateTime::parse_from_rfc3339("2026-12-20T03:00:00Z")
            .unwrap()
            .with_timezone(&Utc);
        assert_eq!(
            file_url(cycle, Product::Surface, 1),
            "https://noaa-rrfs-ops-pds.s3.amazonaws.com/rrfs.20261220/03/rrfs.t03z.2dfld.3km.f001.conus.grib2"
        );
        assert!(file_url(cycle, Product::PressureLevels, 12)
            .ends_with("rrfs.t03z.prslev.3km.f012.conus.grib2"));
    }

    #[test]
    fn grid_winds_rotate_to_earth() {
        let cone = cone_constant(38.5, 38.5);
        // No rotation on the central meridian.
        let (u, v) = rotate_to_earth(3.0, 4.0, -97.5, 262.5, cone);
        assert!((u - 3.0).abs() < 1e-9 && (v - 4.0).abs() < 1e-9);
        // West of it, grid north points east of true north, so grid-north wind gains a westward part.
        let (u, v) = rotate_to_earth(0.0, 10.0, -122.5, 262.5, cone);
        let angle = (cone * -25.0f64).to_radians();
        assert!((u - 10.0 * angle.sin()).abs() < 1e-9 && u < 0.0);
        assert!((u.hypot(v) - 10.0).abs() < 1e-9);
    }

    /// Downloads real RRFS data: `cargo test -p droneops-server -- --ignored`.
    #[tokio::test]
    #[ignore]
    async fn downloads_rrfs_for_a_small_box() {
        let mut trip = Trip::new("t".into(), "t".into());
        trip.bounding_box = Some(BoundingBox {
            center_lat: 39.75,
            center_lon: -105.22,
            side_m: 4000.0,
        });
        let w = download(&reqwest::Client::new(), &trip, Utc::now())
            .await
            .unwrap();
        let g = &w.grid;
        assert!(g.nx >= 2 && g.ny >= 2);
        let all = [
            &g.u,
            &g.v,
            &g.geopotential_height,
            &g.temperature,
            &g.specific_humidity,
            &g.gust,
            &g.surface_pressure,
            &g.surface_height,
            &g.temperature_2m,
            &g.specific_humidity_2m,
        ];
        assert!(all
            .iter()
            .all(|a| !a.is_empty() && a.iter().all(|x| x.is_finite())));
        // Golden, Colorado: about 800-850 hPa at the ground, levels rising with lower pressure.
        assert!(g
            .surface_pressure
            .iter()
            .all(|p| (75_000.0..88_000.0).contains(p)));
        assert!(g.pressure_levels_pa.len() >= 3);
        let cells = g.nx * g.ny;
        assert!(g.geopotential_height[0] < g.geopotential_height[cells]);
        let ground = w.terrain.height_at(39.75, -105.22);
        assert!((1500.0..2500.0).contains(&ground), "{ground}");
        let dir = tempfile::tempdir().unwrap();
        let s = write_store(&dir.path().join("t.zarr"), &w).unwrap();
        println!("{s:#?}");
    }
}
