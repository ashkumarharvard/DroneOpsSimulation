//! Terrain heights from AWS Terrain Tiles (Terrarium PNG tiles, heights in meters above sea level).

use crate::weather::{get_bytes, Bounds};
use futures::{StreamExt, TryStreamExt};
use std::f64::consts::PI;
use std::ops::RangeInclusive;

pub const TERRAIN_TILES_URL: &str = "https://s3.amazonaws.com/elevation-tiles-prod/terrarium";
pub const TILE_PX: usize = 256;
/// Zoom 14 pixels are about 7 m at mid-latitudes; the source data is 10-30 m in most places.
const MAX_ZOOM: u32 = 14;
const MAX_TILES: usize = 36;
const DOWNLOAD_CONCURRENCY: usize = 8;
const EARTH_CIRCUMFERENCE_M: f64 = 40_075_016.686;
const MAX_MERCATOR_LAT: f64 = 85.051_128_78;

/// A mosaic of terrain tiles on the Web Mercator pixel grid.
#[derive(Debug, Clone, PartialEq)]
pub struct TerrainGrid {
    pub zoom: u32,
    /// Column and row of the north-west tile.
    pub tile_x: u32,
    pub tile_y: u32,
    pub width: usize,
    pub height: usize,
    /// Row-major heights in meters above sea level, northernmost row first.
    pub heights: Vec<f32>,
}

/// Position in Web Mercator pixels at `zoom`.
pub fn world_px(lat: f64, lon: f64, zoom: u32) -> (f64, f64) {
    let scale = TILE_PX as f64 * 2f64.powi(zoom as i32);
    let lat = lat.clamp(-MAX_MERCATOR_LAT, MAX_MERCATOR_LAT).to_radians();
    let x = (lon + 180.0) / 360.0 * scale;
    let y = (1.0 - (lat.tan() + 1.0 / lat.cos()).ln() / PI) / 2.0 * scale;
    (x, y)
}

pub fn tile_range(b: &Bounds, zoom: u32) -> (RangeInclusive<u32>, RangeInclusive<u32>) {
    let (x0, y0) = world_px(b.north, b.west, zoom);
    let (x1, y1) = world_px(b.south, b.east, zoom);
    let tile = |v: f64| (v / TILE_PX as f64).floor() as u32;
    (tile(x0)..=tile(x1), tile(y0)..=tile(y1))
}

/// The most detailed zoom whose tiles over `b` number at most `MAX_TILES`.
pub fn choose_zoom(b: &Bounds) -> u32 {
    (1..=MAX_ZOOM)
        .rev()
        .find(|&z| {
            let (xs, ys) = tile_range(b, z);
            xs.count() * ys.count() <= MAX_TILES
        })
        .unwrap_or(1)
}

/// Bilinear interpolation in a row-major grid, clamped to its edges.
pub fn bilinear(values: &[f32], width: usize, height: usize, x: f64, y: f64) -> f64 {
    let x = x.clamp(0.0, (width - 1) as f64);
    let y = y.clamp(0.0, (height - 1) as f64);
    let (x0, y0) = (x.floor() as usize, y.floor() as usize);
    let (x1, y1) = ((x0 + 1).min(width - 1), (y0 + 1).min(height - 1));
    let (fx, fy) = (x - x0 as f64, y - y0 as f64);
    let at = |xi: usize, yi: usize| f64::from(values[yi * width + xi]);
    let top = at(x0, y0) * (1.0 - fx) + at(x1, y0) * fx;
    let bottom = at(x0, y1) * (1.0 - fx) + at(x1, y1) * fx;
    top * (1.0 - fy) + bottom * fy
}

impl TerrainGrid {
    pub fn height_at(&self, lat: f64, lon: f64) -> f64 {
        let (x, y) = world_px(lat, lon, self.zoom);
        // Pixel values describe pixel centers.
        let x = x - (self.tile_x as usize * TILE_PX) as f64 - 0.5;
        let y = y - (self.tile_y as usize * TILE_PX) as f64 - 0.5;
        bilinear(&self.heights, self.width, self.height, x, y)
    }

    /// Ground distance covered by one pixel at `lat`.
    pub fn resolution_m(&self, lat: f64) -> f64 {
        EARTH_CIRCUMFERENCE_M * lat.to_radians().cos()
            / (TILE_PX as f64 * 2f64.powi(self.zoom as i32))
    }
}

/// Decodes a Terrarium tile: height = R * 256 + G + B / 256 - 32768.
pub fn decode_terrarium(png_bytes: &[u8]) -> Result<Vec<f32>, String> {
    let bad = |e: &dyn std::fmt::Display| format!("Bad terrain tile: {e}");
    let decoder = png::Decoder::new(std::io::Cursor::new(png_bytes));
    let mut reader = decoder.read_info().map_err(|e| bad(&e))?;
    let size = reader
        .output_buffer_size()
        .ok_or_else(|| bad(&"image too large"))?;
    let mut buf = vec![0; size];
    let info = reader.next_frame(&mut buf).map_err(|e| bad(&e))?;
    if info.bit_depth != png::BitDepth::Eight
        || info.width as usize != TILE_PX
        || info.height as usize != TILE_PX
    {
        return Err(bad(&"expected a 256x256 8-bit tile"));
    }
    let channels = info.color_type.samples();
    if channels < 3 {
        return Err(bad(&"expected RGB pixels"));
    }
    Ok(buf[..info.buffer_size()]
        .chunks_exact(channels)
        .map(|p| f32::from(p[0]) * 256.0 + f32::from(p[1]) + f32::from(p[2]) / 256.0 - 32768.0)
        .collect())
}

pub async fn fetch(client: &reqwest::Client, b: &Bounds) -> Result<TerrainGrid, String> {
    let zoom = choose_zoom(b);
    let (xs, ys) = tile_range(b, zoom);
    let (tile_x, tile_y) = (*xs.start(), *ys.start());
    let (nx, ny) = (xs.clone().count(), ys.clone().count());
    let tiles: Vec<(u32, u32)> = ys.flat_map(|y| xs.clone().map(move |x| (x, y))).collect();
    let decoded: Vec<(u32, u32, Vec<f32>)> = futures::stream::iter(tiles)
        .map(|(x, y)| async move {
            let url = format!("{TERRAIN_TILES_URL}/{zoom}/{x}/{y}.png");
            let bytes = get_bytes(client, &url, None).await?;
            decode_terrarium(&bytes).map(|h| (x, y, h))
        })
        .buffer_unordered(DOWNLOAD_CONCURRENCY)
        .try_collect()
        .await?;

    let (width, height) = (nx * TILE_PX, ny * TILE_PX);
    let mut heights = vec![0f32; width * height];
    for (x, y, tile) in decoded {
        let (ox, oy) = (
            (x - tile_x) as usize * TILE_PX,
            (y - tile_y) as usize * TILE_PX,
        );
        for row in 0..TILE_PX {
            let dst = (oy + row) * width + ox;
            heights[dst..dst + TILE_PX].copy_from_slice(&tile[row * TILE_PX..(row + 1) * TILE_PX]);
        }
    }
    Ok(TerrainGrid {
        zoom,
        tile_x,
        tile_y,
        width,
        height,
        heights,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn world_px_matches_slippy_map_tiles() {
        // Central Park is in tile 13/2412/3077.
        let (x, y) = world_px(40.7829, -73.9654, 13);
        assert_eq!(((x / 256.0) as u32, (y / 256.0) as u32), (2412, 3077));
    }

    #[test]
    fn zoom_is_limited_by_tile_count() {
        let small = Bounds {
            south: 40.0,
            north: 40.05,
            west: -105.05,
            east: -105.0,
        };
        assert_eq!(choose_zoom(&small), MAX_ZOOM);
        let large = Bounds {
            south: 39.0,
            north: 41.0,
            west: -106.0,
            east: -104.0,
        };
        let z = choose_zoom(&large);
        let (xs, ys) = tile_range(&large, z);
        assert!(z < MAX_ZOOM && xs.count() * ys.count() <= MAX_TILES);
    }

    #[test]
    fn decodes_terrarium_heights() {
        let mut png_bytes = Vec::new();
        {
            let mut enc = png::Encoder::new(&mut png_bytes, 256, 256);
            enc.set_color(png::ColorType::Rgb);
            enc.set_depth(png::BitDepth::Eight);
            let mut w = enc.write_header().unwrap();
            // 32768 + 1609.5 m = 0x86 * 256 + 0x49 + 128 / 256
            let px = [0x86u8, 0x49, 0x80];
            w.write_image_data(&px.repeat(256 * 256)).unwrap();
        }
        let h = decode_terrarium(&png_bytes).unwrap();
        assert_eq!(h.len(), 256 * 256);
        assert!((h[0] - 1609.5).abs() < 1e-3, "{}", h[0]);
    }

    #[test]
    fn bilinear_interpolates_and_clamps() {
        let v = [0.0f32, 10.0, 20.0, 30.0];
        assert_eq!(bilinear(&v, 2, 2, 0.5, 0.5), 15.0);
        assert_eq!(bilinear(&v, 2, 2, -3.0, 9.0), 20.0);
    }
}
