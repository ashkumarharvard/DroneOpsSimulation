# DroneOpsSimulation

A Rust + [Dioxus](https://dioxuslabs.com) web app (compiled to WebAssembly) that renders a 3D globe with [CesiumJS](https://cesium.com/platform/cesiumjs/).

- Enter `lat, lon` in the search box (e.g. `40.7484, -73.9857`, `40.7484 -73.9857` or `40.7484N 73.9857W`) and press **Go** to fly there.
- Hover over the map to see latitude, longitude and elevation under the cursor. Over a building, the readout also shows the ground elevation and the height above ground.
- Pick the 3D building source from the dropdown.
- The top bar switches between the **Trip data** and **Drone** pages (Drone is empty for now).

## Trip data

The Trip data page has a dialog for planning trips:

- **New trip**, then click the map to add numbered waypoints (toggle with **Record waypoints**). A trip needs at least 2 waypoints.
- **Bounding box**: enter a side length in meters and **Add box** to draw a north-aligned square centered on the waypoints. Move it with **Pick center on map** or **Center on waypoints**.
- **Save trip** writes all trips to a local JSON file (`trips.json` by default). In Chrome and Edge the file is picked once and later saves overwrite it; other browsers download a new copy. **Open file…** loads a trip file and **Save as…** writes to a new one.
- **Edit** loads a saved trip back into the editor; **Delete** removes it (and rewrites the linked file).
- Trips are also autosaved in the browser's localStorage, so a reload keeps them.

Trip file format:

```json
{
  "version": 1,
  "trips": [
    {
      "id": "trip-1797747000000-3fa2c1",
      "name": "Midtown survey",
      "waypoints": [
        { "lat": 40.747472, "lon": -73.984103, "elevation_m": 25.2 },
        { "lat": 40.746828, "lon": -73.981571, "elevation_m": -18.0 }
      ],
      "bounding_box": { "center_lat": 40.74715, "center_lon": -73.982837, "side_m": 500.0 },
      "updated_at": "2026-12-20T06:30:00.000Z"
    }
  ]
}
```

`elevation_m` is the height of the clicked surface (terrain or 3D tiles), using the same datum as the hover readout. `bounding_box` is omitted when a trip has none.

## Data sources

| Data | With a Cesium ion token | Without a token |
| --- | --- | --- |
| Elevation (terrain) | [Cesium World Terrain](https://cesium.com/platform/cesium-ion/content/cesium-world-terrain/) | [Esri World Elevation 3D](https://elevation3d.arcgis.com/arcgis/rest/services/WorldElevation3D/Terrain3D/ImageServer) |
| Imagery | Bing Maps Aerial (via ion) | Esri World Imagery (Cesium's default ArcGIS key) |
| 3D buildings | [Cesium OSM Buildings](https://cesium.com/platform/cesium-ion/content/cesium-osm-buildings/) or [Google Photorealistic 3D Tiles](https://cesium.com/platform/cesium-ion/content/google-photorealistic-3d-tiles/) | None |

Elevations from Cesium World Terrain and Google tiles are heights above the WGS84 ellipsoid; Esri elevations are orthometric (above mean sea level).

Get a free Cesium ion token at <https://ion.cesium.com/tokens>. For Google Photorealistic 3D Tiles, add the "Google Photorealistic 3D Tiles" asset to your ion account from the Asset Depot.

## Running

```sh
rustup target add wasm32-unknown-unknown
cargo binstall dioxus-cli@0.7.10   # or: cargo install dioxus-cli@0.7.10

CESIUM_ION_TOKEN=<your token> dx serve --platform web
```

The token is read at build time; omit it to use the token-free sources. `dx bundle --platform web --release` produces a static build in `target/dx/`.

## Layout

- `src/main.rs`: routes and the shared layout (top bar with navigation, search box, building source picker, hover readout).
- `src/trip_page.rs`: the Trip data dialog.
- `src/trips.rs`: trip model, JSON format and bounding-box geometry (unit tested).
- `src/storage.rs`, `src/file_io.rs`, `js/file_io.js`: localStorage autosave and local file open/save.
- `src/coords.rs`: coordinate parsing and formatting (unit tested with `cargo test`).
- `src/cesium.rs`: `wasm-bindgen` bindings to the Cesium bridge.
- `js/cesium_bridge.js`: viewer setup, hover and click picking, fly-to, 3D tile loading and trip overlays. CesiumJS itself is loaded from a CDN in `index.html`.
