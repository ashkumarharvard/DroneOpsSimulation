# DroneOpsSimulation

A Rust + [Dioxus](https://dioxuslabs.com) web app (compiled to WebAssembly) that renders a 3D globe with [CesiumJS](https://cesium.com/platform/cesiumjs/).

- Enter `lat, lon` in the search box (e.g. `40.7484, -73.9857`, `40.7484 -73.9857` or `40.7484N 73.9857W`) and press **Go** to fly there.
- Hover over the map to see latitude, longitude and elevation under the cursor. Over a building, the readout also shows the ground elevation and the height above ground.
- Pick the 3D building source from the dropdown.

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

- `src/main.rs`: Dioxus UI (search box, building source picker, hover readout).
- `src/coords.rs`: coordinate parsing and formatting (unit tested with `cargo test`).
- `src/cesium.rs`: `wasm-bindgen` bindings to the Cesium bridge.
- `js/cesium_bridge.js`: viewer setup, hover picking, fly-to and 3D tile loading. CesiumJS itself is loaded from a CDN in `index.html`.
