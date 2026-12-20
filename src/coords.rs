//! Parsing and formatting of geographic coordinates.

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub struct LatLon {
    pub lat: f64,
    pub lon: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Axis {
    Lat,
    Lon,
}

/// Parses "lat, lon" from a single string.
///
/// Accepts comma, semicolon or whitespace separators, an optional degree sign, and
/// optional N/S/E/W hemisphere letters (prefix or suffix), e.g. `40.7484, -73.9857`,
/// `40.7484 -73.9857` or `73.9857W 40.7484N`.
pub fn parse_lat_lon(input: &str) -> Result<LatLon, String> {
    let normalized = input.replace('°', " ");
    let parts: Vec<String> = if normalized.contains([',', ';']) {
        normalized
            .split([',', ';'])
            // A half that still has inner spaces (e.g. `4 0.7484`) is rejected by `parse_component`.
            .map(|part| join_hemisphere_letters(part.split_whitespace()).join(" "))
            .collect()
    } else {
        join_hemisphere_letters(normalized.split_whitespace())
    };
    if parts.len() != 2 {
        return Err("Enter latitude and longitude, e.g. 40.7484, -73.9857".into());
    }

    let a = parse_component(&parts[0])?;
    let b = parse_component(&parts[1])?;
    let (lat, lon) = match (a.1, b.1) {
        (Some(Axis::Lon), Some(Axis::Lat)) | (Some(Axis::Lon), None) | (None, Some(Axis::Lat)) => {
            (b.0, a.0)
        }
        (Some(x), Some(y)) if x == y => {
            return Err("Both values use the same hemisphere axis (N/S or E/W)".into());
        }
        _ => (a.0, b.0),
    };

    if !(-90.0..=90.0).contains(&lat) {
        return Err(format!("Latitude {lat} is out of range (-90 to 90)"));
    }
    if !(-180.0..=180.0).contains(&lon) {
        return Err(format!("Longitude {lon} is out of range (-180 to 180)"));
    }
    Ok(LatLon { lat, lon })
}

/// For input without a comma, attaches standalone hemisphere letters to their number, so
/// `40.7 N 73.9 W` and `N 40.7 W 73.9` become `40.7N 73.9W` and `N40.7 W73.9`.
fn join_hemisphere_letters<'a>(tokens: impl Iterator<Item = &'a str>) -> Vec<String> {
    let is_letter = |t: &str| matches!(t.to_ascii_uppercase().as_str(), "N" | "S" | "E" | "W");
    let tokens: Vec<&str> = tokens.collect();
    let letter_first = tokens.first().is_some_and(|t| is_letter(t));
    let mut joined: Vec<String> = Vec::new();
    let mut pending_prefix: Option<&str> = None;
    for token in tokens {
        if is_letter(token) {
            match joined.last_mut() {
                Some(prev) if !letter_first => prev.push_str(token),
                _ => pending_prefix = Some(token),
            }
        } else if let Some(prefix) = pending_prefix.take() {
            joined.push(format!("{prefix}{token}"));
        } else {
            joined.push(token.to_string());
        }
    }
    if let Some(prefix) = pending_prefix {
        joined.push(prefix.to_string());
    }
    joined
}

fn parse_component(token: &str) -> Result<(f64, Option<Axis>), String> {
    let upper = token.to_ascii_uppercase();
    let (number, hemi) = match (upper.chars().next(), upper.chars().last()) {
        (Some(c @ ('N' | 'S' | 'E' | 'W')), _) => (&upper[1..], Some(c)),
        (_, Some(c @ ('N' | 'S' | 'E' | 'W'))) => (&upper[..upper.len() - 1], Some(c)),
        _ => (upper.as_str(), None),
    };
    let value: f64 = number
        .parse()
        .map_err(|_| format!("'{token}' is not a valid coordinate"))?;
    if !value.is_finite() {
        return Err(format!("'{token}' is not a valid coordinate"));
    }
    match hemi {
        None => Ok((value, None)),
        Some(_) if value < 0.0 => Err(format!(
            "'{token}' mixes a negative sign with a hemisphere letter"
        )),
        Some('N') => Ok((value, Some(Axis::Lat))),
        Some('S') => Ok((-value, Some(Axis::Lat))),
        Some('E') => Ok((value, Some(Axis::Lon))),
        Some(_) => Ok((-value, Some(Axis::Lon))),
    }
}

pub fn format_lat(lat: f64) -> String {
    format!("{:.6}° {}", lat.abs(), if lat < 0.0 { 'S' } else { 'N' })
}

pub fn format_lon(lon: f64) -> String {
    format!("{:.6}° {}", lon.abs(), if lon < 0.0 { 'W' } else { 'E' })
}

pub fn format_height(meters: f64) -> String {
    format!("{meters:.1} m")
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ok(input: &str) -> LatLon {
        parse_lat_lon(input).unwrap_or_else(|e| panic!("{input}: {e}"))
    }

    #[test]
    fn parses_signed_decimal_pairs() {
        let expected = LatLon {
            lat: 40.7484,
            lon: -73.9857,
        };
        assert_eq!(ok("40.7484, -73.9857"), expected);
        assert_eq!(ok("40.7484 -73.9857"), expected);
        assert_eq!(ok("  40.7484 ,-73.9857  "), expected);
        assert_eq!(ok("40.7484;-73.9857"), expected);
        assert_eq!(ok("40.7484°, -73.9857°"), expected);
    }

    #[test]
    fn parses_hemisphere_letters_in_any_order() {
        let expected = LatLon {
            lat: 40.7484,
            lon: -73.9857,
        };
        assert_eq!(ok("40.7484N 73.9857W"), expected);
        assert_eq!(ok("N40.7484, W73.9857"), expected);
        assert_eq!(ok("73.9857W 40.7484N"), expected);
        assert_eq!(ok("73.9857w, 40.7484"), expected);
        assert_eq!(ok("40.748400° N, 73.985700° W"), expected);
        assert_eq!(ok("40.7484 N 73.9857 W"), expected);
        assert_eq!(ok("N 40.7484, W 73.9857"), expected);
        assert_eq!(ok("40.7484, W 73.9857"), expected);
        assert_eq!(ok("N 40.7484, 73.9857 W"), expected);
        assert_eq!(
            ok("33.8688S 151.2093E"),
            LatLon {
                lat: -33.8688,
                lon: 151.2093
            }
        );
    }

    #[test]
    fn rejects_bad_input() {
        for input in [
            "", "40.7", "1 2 3", "abc, def", "91, 0", "0, 181", "40N 50S", "-40N 50E", "NaN, 0",
            "inf, 0", "N, W",
        ] {
            assert!(parse_lat_lon(input).is_err(), "{input:?} should fail");
        }
    }

    #[test]
    fn accepts_range_bounds() {
        assert_eq!(
            ok("-90, 180"),
            LatLon {
                lat: -90.0,
                lon: 180.0
            }
        );
        assert_eq!(
            ok("90, -180"),
            LatLon {
                lat: 90.0,
                lon: -180.0
            }
        );
    }

    #[test]
    fn formats_with_hemispheres() {
        assert_eq!(format_lat(40.7484), "40.748400° N");
        assert_eq!(format_lat(-33.8688), "33.868800° S");
        assert_eq!(format_lon(-73.9857), "73.985700° W");
        assert_eq!(format_lon(151.2093), "151.209300° E");
        assert_eq!(format_height(443.24), "443.2 m");
    }
}
