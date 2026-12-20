//! Trip data model, JSON file format and bounding-box geometry.

use crate::coords::LatLon;
use serde::{Deserialize, Serialize};

pub const FILE_FORMAT_VERSION: u32 = 1;
/// A trip needs more than one waypoint.
pub const MIN_WAYPOINTS: usize = 2;
/// How far a trip's bounding box extends beyond its outermost waypoints.
pub const BOX_MARGIN_M: f64 = 1_000.0;

const WGS84_A: f64 = 6_378_137.0;
const WGS84_E2: f64 = 6.694_379_990_14e-3;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Waypoint {
    pub lat: f64,
    pub lon: f64,
    /// Height of the clicked surface (terrain or 3D tiles), in meters.
    pub elevation_m: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct BoundingBox {
    pub center_lat: f64,
    pub center_lon: f64,
    /// Side length of the square, in meters.
    pub side_m: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Trip {
    pub id: String,
    pub name: String,
    pub waypoints: Vec<Waypoint>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bounding_box: Option<BoundingBox>,
    #[serde(default)]
    pub updated_at: String,
}

impl Trip {
    pub fn new(id: String, name: String) -> Self {
        Trip {
            id,
            name,
            waypoints: Vec::new(),
            bounding_box: None,
            updated_at: String::new(),
        }
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.name.trim().is_empty() {
            return Err("Give the trip a name".into());
        }
        if self.waypoints.len() < MIN_WAYPOINTS {
            return Err(format!(
                "A trip needs at least {MIN_WAYPOINTS} waypoints (it has {})",
                self.waypoints.len()
            ));
        }
        Ok(())
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TripFile {
    pub version: u32,
    pub trips: Vec<Trip>,
}

pub fn to_json(trips: &[Trip]) -> String {
    let file = TripFile {
        version: FILE_FORMAT_VERSION,
        trips: trips.to_vec(),
    };
    serde_json::to_string_pretty(&file).unwrap_or_default()
}

pub fn from_json(text: &str) -> Result<Vec<Trip>, String> {
    let file: TripFile =
        serde_json::from_str(text).map_err(|e| format!("Not a valid trip file: {e}"))?;
    if file.version > FILE_FORMAT_VERSION {
        return Err(format!(
            "Trip file version {} is newer than this app supports ({FILE_FORMAT_VERSION})",
            file.version
        ));
    }
    let mut ids = std::collections::HashSet::new();
    if let Some(dup) = file.trips.iter().find(|t| !ids.insert(t.id.as_str())) {
        return Err(format!(
            "Trip file has more than one trip with id \"{}\"",
            dup.id
        ));
    }
    Ok(file.trips)
}

/// Geographic center of the waypoints (mean of their unit vectors, so it works across the antimeridian).
pub fn centroid(waypoints: &[Waypoint]) -> Option<LatLon> {
    if waypoints.is_empty() {
        return None;
    }
    let (mut x, mut y, mut z) = (0.0, 0.0, 0.0);
    for w in waypoints {
        let (lat, lon) = (w.lat.to_radians(), w.lon.to_radians());
        x += lat.cos() * lon.cos();
        y += lat.cos() * lon.sin();
        z += lat.sin();
    }
    let horizontal = x.hypot(y);
    if horizontal < 1e-12 && z.abs() < 1e-12 {
        return None;
    }
    Some(LatLon {
        lat: z.atan2(horizontal).to_degrees(),
        lon: if horizontal < 1e-12 {
            0.0
        } else {
            y.atan2(x).to_degrees()
        },
    })
}

/// Meters per degree of latitude and of longitude at `lat` on the WGS84 ellipsoid.
pub fn meters_per_degree(lat: f64) -> (f64, f64) {
    let rad = std::f64::consts::PI / 180.0;
    let lat = lat * rad;
    let s = 1.0 - WGS84_E2 * lat.sin().powi(2);
    let meridional = WGS84_A * (1.0 - WGS84_E2) / s.powf(1.5);
    let prime_vertical = WGS84_A / s.sqrt();
    (meridional * rad, prime_vertical * lat.cos() * rad)
}

pub fn wrap_lon(lon: f64) -> f64 {
    (lon + 540.0).rem_euclid(360.0) - 180.0
}

/// The smallest north-aligned square around all the waypoints that extends `margin_m` beyond the
/// outermost ones on every side.
pub fn enclosing_square(waypoints: &[Waypoint], margin_m: f64) -> Option<BoundingBox> {
    let reference = centroid(waypoints)?;
    let (mut south, mut north) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut west, mut east) = (f64::INFINITY, f64::NEG_INFINITY);
    for w in waypoints {
        let dlon = wrap_lon(w.lon - reference.lon);
        (south, north) = (south.min(w.lat), north.max(w.lat));
        (west, east) = (west.min(dlon), east.max(dlon));
    }
    let center_lat = (south + north) / 2.0;
    // Same scale `square_corners` uses, so the drawn square keeps the full margin.
    let (m_lat, m_lon) = meters_per_degree(center_lat);
    Some(BoundingBox {
        center_lat,
        center_lon: wrap_lon(reference.lon + (west + east) / 2.0),
        side_m: ((north - south) * m_lat).max((east - west) * m_lon) + 2.0 * margin_m,
    })
}

/// Corners (SW, SE, NE, NW) of a north-aligned square with sides of `side_m` meters, centered on `center`.
pub fn square_corners(center: LatLon, side_m: f64) -> Result<[LatLon; 4], String> {
    if !(side_m.is_finite() && side_m > 0.0) {
        return Err("Bounding box side must be a positive number of meters".into());
    }
    let half = side_m / 2.0;
    let (m_lat, m_lon) = meters_per_degree(center.lat);
    let dlat = half / m_lat;
    let dlon = half / m_lon;
    if center.lat + dlat >= 90.0 || center.lat - dlat <= -90.0 || dlon >= 180.0 {
        return Err("Bounding box is too large for this location".into());
    }
    Ok([
        LatLon {
            lat: center.lat - dlat,
            lon: wrap_lon(center.lon - dlon),
        },
        LatLon {
            lat: center.lat - dlat,
            lon: wrap_lon(center.lon + dlon),
        },
        LatLon {
            lat: center.lat + dlat,
            lon: wrap_lon(center.lon + dlon),
        },
        LatLon {
            lat: center.lat + dlat,
            lon: wrap_lon(center.lon - dlon),
        },
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wp(lat: f64, lon: f64) -> Waypoint {
        Waypoint {
            lat,
            lon,
            elevation_m: 0.0,
        }
    }

    /// Great-circle distance on a sphere, good to ~0.5% for checking box sizes.
    fn haversine_m(a: LatLon, b: LatLon) -> f64 {
        let (la1, la2) = (a.lat.to_radians(), b.lat.to_radians());
        let dla = la2 - la1;
        let dlo = (b.lon - a.lon).to_radians();
        let h = (dla / 2.0).sin().powi(2) + la1.cos() * la2.cos() * (dlo / 2.0).sin().powi(2);
        2.0 * 6_371_008.8 * h.sqrt().asin()
    }

    #[test]
    fn json_round_trip() {
        let mut trip = Trip::new("t1".into(), "Survey".into());
        trip.waypoints = vec![wp(40.0, -74.0), wp(40.1, -74.1)];
        trip.bounding_box = Some(BoundingBox {
            center_lat: 40.05,
            center_lon: -74.05,
            side_m: 500.0,
        });
        let trips = vec![trip, Trip::new("t2".into(), "Empty".into())];
        assert_eq!(from_json(&to_json(&trips)).unwrap(), trips);
    }

    #[test]
    fn rejects_bad_files() {
        assert!(from_json("not json").is_err());
        assert!(from_json(r#"{"trips": []}"#).is_err());
        assert!(from_json(r#"{"version": 99, "trips": []}"#).is_err());
        assert_eq!(from_json(r#"{"version": 1, "trips": []}"#).unwrap(), vec![]);
        let a = Trip::new("same".into(), "A".into());
        let b = Trip::new("same".into(), "B".into());
        assert!(from_json(&to_json(&[a, b])).is_err());
    }

    #[test]
    fn validates_trips() {
        let mut trip = Trip::new("t".into(), "Trip".into());
        assert!(trip.validate().is_err());
        trip.waypoints.push(wp(1.0, 1.0));
        assert!(trip.validate().is_err());
        trip.waypoints.push(wp(1.0, 2.0));
        assert!(trip.validate().is_ok());
        trip.name = "  ".into();
        assert!(trip.validate().is_err());
    }

    #[test]
    fn centroid_handles_antimeridian() {
        let c = centroid(&[wp(10.0, 179.0), wp(10.0, -179.0)]).unwrap();
        assert!((c.lat - 10.0).abs() < 0.01);
        assert!((c.lon.abs() - 180.0).abs() < 1e-6);
        let c = centroid(&[wp(0.0, 10.0), wp(0.0, 20.0)]).unwrap();
        assert!((c.lon - 15.0).abs() < 1e-9 && c.lat.abs() < 1e-9);
        assert!(centroid(&[]).is_none());
    }

    #[test]
    fn square_has_requested_side_length() {
        for (lat, side) in [
            (0.0, 1000.0),
            (40.75, 500.0),
            (-60.0, 2500.0),
            (70.0, 100.0),
        ] {
            let [sw, se, ne, nw] = square_corners(LatLon { lat, lon: 10.0 }, side).unwrap();
            let south = haversine_m(sw, se);
            let west = haversine_m(sw, nw);
            let north = haversine_m(nw, ne);
            for edge in [south, west, north] {
                assert!(
                    (edge - side).abs() / side < 0.01,
                    "lat {lat}: edge {edge} vs {side}"
                );
            }
        }
    }

    #[test]
    fn enclosing_square_extends_margin_beyond_outer_waypoints() {
        // 4 km east-west, ~2.2 km north-south around Manhattan.
        let points = [wp(40.74, -74.00), wp(40.76, -73.98), wp(40.75, -73.9527)];
        let b = enclosing_square(&points, 1000.0).unwrap();
        let [sw, _, ne, _] = square_corners(
            LatLon {
                lat: b.center_lat,
                lon: b.center_lon,
            },
            b.side_m,
        )
        .unwrap();
        let west_gap = haversine_m(
            LatLon {
                lat: 40.75,
                lon: sw.lon,
            },
            LatLon {
                lat: 40.75,
                lon: -74.00,
            },
        );
        let east_gap = haversine_m(
            LatLon {
                lat: 40.75,
                lon: -73.9527,
            },
            LatLon {
                lat: 40.75,
                lon: ne.lon,
            },
        );
        for gap in [west_gap, east_gap] {
            assert!((gap - 1000.0).abs() < 10.0, "gap {gap}");
        }
        for p in points {
            assert!(p.lat > sw.lat && p.lat < ne.lat && p.lon > sw.lon && p.lon < ne.lon);
        }
        assert!(enclosing_square(&[], 1000.0).is_none());
    }

    #[test]
    fn enclosing_square_contains_poleward_clusters() {
        let points = [
            wp(60.0, 10.0),
            wp(60.0, 10.4),
            wp(60.1, 10.0),
            wp(60.1, 10.4),
            wp(59.8, 10.2),
        ];
        let b = enclosing_square(&points, 1000.0).unwrap();
        let center = LatLon {
            lat: b.center_lat,
            lon: b.center_lon,
        };
        let [sw, _, ne, _] = square_corners(center, b.side_m).unwrap();
        let (m_lat, m_lon) = meters_per_degree(b.center_lat);
        for p in points {
            assert!((p.lat - sw.lat) * m_lat >= 999.0 && (ne.lat - p.lat) * m_lat >= 999.0);
            assert!((p.lon - sw.lon) * m_lon >= 999.0 && (ne.lon - p.lon) * m_lon >= 999.0);
        }
    }

    #[test]
    fn enclosing_square_handles_antimeridian() {
        let b = enclosing_square(&[wp(0.0, 179.99), wp(0.0, -179.99)], 1000.0).unwrap();
        assert!((b.side_m - 4226.4).abs() < 5.0, "side {}", b.side_m);
        assert!((b.center_lon.abs() - 180.0).abs() < 1e-6);
    }

    #[test]
    fn square_rejects_bad_sizes() {
        let c = LatLon { lat: 0.0, lon: 0.0 };
        assert!(square_corners(c, 0.0).is_err());
        assert!(square_corners(c, -5.0).is_err());
        assert!(square_corners(c, f64::NAN).is_err());
        assert!(square_corners(
            LatLon {
                lat: 89.99,
                lon: 0.0
            },
            10_000.0
        )
        .is_err());
    }

    #[test]
    fn square_wraps_longitude() {
        let [sw, se, ..] = square_corners(
            LatLon {
                lat: 0.0,
                lon: 179.999,
            },
            1000.0,
        )
        .unwrap();
        assert!(sw.lon > 179.0 && se.lon < -179.0);
    }
}
