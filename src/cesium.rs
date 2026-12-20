//! Rust bindings for `js/cesium_bridge.js`, which wraps the global CesiumJS build.

use crate::coords::LatLon;
use serde::Serialize;
use wasm_bindgen::prelude::*;

#[wasm_bindgen(module = "/js/cesium_bridge.js")]
extern "C" {
    #[wasm_bindgen(js_name = initViewer, catch)]
    async fn init_viewer_js(
        container_id: &str,
        ion_token: &str,
        on_hover: &Closure<dyn FnMut(f64, f64, f64, f64)>,
        on_status: &Closure<dyn FnMut(String)>,
        on_click: &Closure<dyn FnMut(f64, f64, f64)>,
    ) -> Result<JsValue, JsValue>;

    #[wasm_bindgen(js_name = destroyViewer)]
    pub fn destroy_viewer();

    /// Moves the camera to show the current trip overlay.
    #[wasm_bindgen(js_name = flyToTripOverlay)]
    pub fn fly_to_trip_overlay();

    #[wasm_bindgen(js_name = setTripOverlay, catch)]
    fn set_trip_overlay_js(json: &str) -> Result<(), JsValue>;

    #[wasm_bindgen(js_name = flyTo, catch)]
    async fn fly_to_js(lat: f64, lon: f64, range_m: f64) -> Result<JsValue, JsValue>;

    #[wasm_bindgen(js_name = setBuildingSource, catch)]
    async fn set_building_source_js(source: &str) -> Result<JsValue, JsValue>;
}

/// A sample of the surface under the mouse cursor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HoverSample {
    pub lat: f64,
    pub lon: f64,
    /// Height of whatever is under the cursor (terrain or 3D tiles), in meters.
    pub surface: f64,
    /// Height of the terrain alone, when the globe is shown.
    pub ground: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BuildingSource {
    None,
    OsmBuildings,
    GooglePhotorealistic,
}

impl BuildingSource {
    pub const ALL: [BuildingSource; 3] = [
        BuildingSource::OsmBuildings,
        BuildingSource::GooglePhotorealistic,
        BuildingSource::None,
    ];

    pub fn id(self) -> &'static str {
        match self {
            BuildingSource::None => "none",
            BuildingSource::OsmBuildings => "osm",
            BuildingSource::GooglePhotorealistic => "google",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            BuildingSource::None => "No 3D buildings",
            BuildingSource::OsmBuildings => "Cesium OSM Buildings",
            BuildingSource::GooglePhotorealistic => "Google Photorealistic 3D Tiles",
        }
    }

    pub fn from_id(id: &str) -> Self {
        Self::ALL
            .into_iter()
            .find(|s| s.id() == id)
            .unwrap_or(BuildingSource::None)
    }
}

pub fn js_error(e: JsValue) -> String {
    e.as_string()
        .or_else(|| js_sys_message(&e).filter(|m| !m.is_empty()))
        .unwrap_or_else(|| format!("{e:?}"))
}

fn js_sys_message(e: &JsValue) -> Option<String> {
    e.dyn_ref::<js_sys::Error>()
        .map(|err| String::from(err.message()))
}

/// Creates the Cesium viewer in the element with `container_id`, replacing any previous one.
/// `on_click` receives the lat, lon and surface height of left clicks on the map.
/// Returns whether Cesium ion is used.
pub async fn init_viewer(
    container_id: &str,
    ion_token: &str,
    on_hover: impl FnMut(Option<HoverSample>) + 'static,
    on_status: impl FnMut(String) + 'static,
    on_click: impl FnMut(f64, f64, f64) + 'static,
) -> Result<bool, String> {
    let mut on_hover = on_hover;
    let hover = Closure::<dyn FnMut(f64, f64, f64, f64)>::new(
        move |lat: f64, lon: f64, surface: f64, ground: f64| {
            let sample = (lat.is_finite() && lon.is_finite()).then(|| HoverSample {
                lat,
                lon,
                surface,
                ground: ground.is_finite().then_some(ground),
            });
            on_hover(sample);
        },
    );
    let status = Closure::<dyn FnMut(String)>::new(on_status);
    let click = Closure::<dyn FnMut(f64, f64, f64)>::new(on_click);
    let result = init_viewer_js(container_id, ion_token, &hover, &status, &click).await;
    // The viewer keeps calling these until it is destroyed.
    hover.forget();
    status.forget();
    click.forget();
    result
        .map(|v| v.as_bool().unwrap_or(false))
        .map_err(js_error)
}

pub async fn fly_to(lat: f64, lon: f64, range_m: f64) -> Result<(), String> {
    fly_to_js(lat, lon, range_m)
        .await
        .map(|_| ())
        .map_err(js_error)
}

pub async fn set_building_source(source: BuildingSource) -> Result<(), String> {
    set_building_source_js(source.id())
        .await
        .map(|_| ())
        .map_err(js_error)
}

/// A point of a planned flight path, with heights above sea level.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct PathVertex {
    pub lat: f64,
    pub lon: f64,
    pub ground_m: f64,
    pub height_m: f64,
}

/// Trip geometry drawn on the map: numbered waypoints joined by a route, an optional square and
/// planned flight paths.
#[derive(Debug, Clone, PartialEq, Serialize, Default)]
pub struct TripOverlay {
    pub waypoints: Vec<LatLon>,
    pub bounding_box: Option<[LatLon; 4]>,
    pub paths: Vec<Vec<PathVertex>>,
}

pub fn set_trip_overlay(overlay: &TripOverlay) -> Result<(), String> {
    let json = serde_json::to_string(overlay).map_err(|e| e.to_string())?;
    set_trip_overlay_js(&json).map_err(js_error)
}
