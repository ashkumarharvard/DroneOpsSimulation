# DroneOpsSimulation

A Rust + [Dioxus](https://dioxuslabs.com) web app (compiled to WebAssembly) that renders a 3D globe with [CesiumJS](https://cesium.com/platform/cesiumjs/).

- Enter `lat, lon` in the search box (e.g. `40.7484, -73.9857`, `40.7484 -73.9857` or `40.7484N 73.9857W`) and press **Go** to fly there.
- Hover over the map to see latitude, longitude and elevation under the cursor. Over a building, the readout also shows the ground elevation and the height above ground.
- Pick the 3D building source from the dropdown.
- The top bar switches between the **Trip data** and **Drone** pages.

See [docs/ALGORITHMS.md](docs/ALGORITHMS.md) for every algorithm the simulation uses, with flow and sequence diagrams.

## Trip data

The Trip data page has a dialog for planning trips:

- **New trip**, then click the map to add numbered waypoints (toggle with **Record waypoints**). A trip needs at least 2 waypoints.
- **Draw bounding box** draws a north-aligned square around all the waypoints that extends 1 km beyond the outermost ones. It follows the waypoints as you edit them; click the button again to remove it.
- **Save trip** creates or updates the trip, **Edit** loads it back into the editor and **Delete** removes it.
- All trips live in one JSON file, `data/trips.json`, managed by the trips server in `server/`. It works like a small CRUD database: every save or delete rewrites the file. The browser keeps a copy to show if the server is down, and keeps the trip being edited across reloads.

Trips API (served by `server/`):

| Method | Path | Action |
| --- | --- | --- |
| `GET` | `/api/trips` | The whole trips file |
| `GET` | `/api/trips/{id}` | One trip |
| `POST` | `/api/trips` | Create a trip (409 if the id exists) |
| `PUT` | `/api/trips/{id}` | Replace a trip (404 if missing) |
| `DELETE` | `/api/trips/{id}` | Delete a trip |

Trips need a name and at least 2 waypoints (otherwise 422).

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

## Flight planning

Once a saved trip has a bounding box, the editor's **Flight planning** section can:

- **Get weather**: download the latest NOAA [RRFS](https://registry.opendata.aws/noaa-rrfs/) forecast (3 km CONUS grid, the next 3 hours) and terrain for the box into a Zarr store.
- **Plan path**: plan the lowest-energy path for every leg with RRT*, departing now. Paths are drawn in orange in 3D, with lines down to the ground at each turn, and a table lists energy, time, distance, headwind, crosswind and air density per leg.

Downloading weather replaces the trip's store. Changing a trip's bounding box or deleting the trip deletes its weather.

**Weather store** (`data/weather/<trip-id>.zarr`, Zarr v3, zstd, one chunk per forecast hour). GRIB2 messages are fetched by byte range using the `.idx` inventories, decoded in Rust with [gribberish](https://crates.io/crates/gribberish), cropped to the box and written with [zarrs](https://crates.io/crates/zarrs):

| Array | Dimensions | Source |
| --- | --- | --- |
| `u`, `v` (earth-relative wind) | time, height_above_ground (10–320 m), y, x | RRFS `2dfld` |
| `gust`, `surface_pressure`, `surface_height`, `temperature_2m`, `specific_humidity_2m` | time, y, x | RRFS `2dfld` |
| `geopotential_height`, `temperature`, `specific_humidity` | time, isobaric, y, x | RRFS `prslev` |
| `terrain` | terrain_y, terrain_x | [AWS Terrain Tiles](https://registry.opendata.aws/terrain-tiles/), about 5–30 m |

Only the pressure levels (every 25 hPa) from just below the ground to about 550 m above it are downloaded, chosen from the forecast surface pressure. A download takes about 10 s and the store is about 3 MB.

**Planner** (`server/src/planner.rs`):

- 3D RRT* inside the bounding box, between 30 and 120 m above the terrain; waypoints are at 50 m above ground. Paths are shortened afterwards where a straight segment uses no more energy.
- Air density at the drone's altitude: pressure is interpolated log-linearly in height between the surface and the pressure levels, temperature and humidity linearly, then density = p / (R_d T_v).
- Energy: the rotary-wing power model of Zeng et al. (2019) for a 2 kg quadcopter. Hover power grows as 1/√density, available thrust falls with density, and climbs add weight × climb rate. For each segment the airspeed is chosen to minimize energy given the headwind and crosswind; gusts above the mean wind add power, and segments that need more than 80% of the available thrust are rejected.

Weather API:

| Method | Path | Action |
| --- | --- | --- |
| `GET` | `/api/trips/{id}/weather` | Summary of the stored weather (404 if none) |
| `POST` | `/api/trips/{id}/weather` | Download the weather for the trip's saved bounding box |
| `POST` | `/api/trips/{id}/plan` | Plan every leg with the stored weather, departing now |

## Drone design

The **Drone** page designs the cheapest quadcopter, built from off-the-shelf parts, that can fly a trip's planned path with a given cargo. Pick a trip that has been planned ("Plan path"), enter the cargo in kg and click **Design drone**.

**Parts catalog** (`catalog/*.csv`): propellers, motors, ESCs, batteries, frames (material, arm length, largest propeller) and avionics, with approximate prices, masses and electrical specs. The web app only reads these files (`GET /api/catalog`); edit them directly and design again. `DRONEOPS_CATALOG_DIR` points the server at another catalog.

**Propulsion model** (`server/src/design/`):

- `bemt.rs`: blade element momentum theory with Prandtl tip loss gives each propeller's thrust and torque, tabulated against advance ratio.
- `electric.rs`, `powertrain.rs`: motor (Kv, winding resistance, no-load current), ESC efficiency and battery voltage sag give each rotor's rpm, current and power for a thrust, and the limits it must stay within.
- `airframe.rs`, `flight.rs`: X-quad layout, frame drag and the mixer that splits thrust and moments between the 4 rotors.
- `mission.rs`: flies the planned path (takeoff, every leg, landing) in the stored weather, sample by sample.
- `tolerance.rs`: the strongest horizontal and vertical gust the drone can hold against with 20% of thrust kept for control, against RRFS gusts and Dryden (MIL-F-8785C) turbulence.

A design passes when the props fit, thrust-to-weight is at least 2 at the lowest air density on the route, current and voltage stay within the motor, ESC and battery limits, the mission uses at most 80% of the battery, it tolerates the mission's gusts, and it completes at least 95% of 200 Monte Carlo flights. Cargo is added to the takeoff mass in every check.

**Search** (`genetic.rs`, `montecarlo.rs`): a genetic algorithm over the five part choices (frame, motor, ESC, propeller, battery) instead of trying every combination. Fitness is cost plus a penalty that grows with how badly a design fails. It uses tournament selection, uniform crossover, mutation, repair of incompatible batteries and propellers, elitism, 4 independent populations and a local search at the end. With the starter catalog it evaluates about 10% of the 37,800 combinations, and a unit test checks that it finds the same cheapest design as brute force. The cheapest passing designs then fly the mission 200 times through random, correlated Dryden gusts; the answer is the cheapest that completes at least 95% of them. Each listed design also reports the most cargo it can carry on the mission.

**Outputs** (`data/designs/<trip-id>/`, deleted with the trip or when its plan or weather changes):

- `configurations.csv`: every design the search evaluated, cheapest passing first, with cost, mass, margins, gust tolerance, success probability and why it fails.
- `rotor_speeds.csv`: for the cheapest design, each of the 4 rotors' rpm and current, battery voltage, current and energy used, with time, position, altitude, wind and air density, from takeoff to landing.

Design API:

| Method | Path | Action |
| --- | --- | --- |
| `GET` | `/api/catalog` | The parts catalog |
| `POST` | `/api/trips/{id}/design` | Design for the trip's saved plan; body `{"cargo_kg": 1.5}` (optional, default 0) |
| `GET` | `/api/trips/{id}/design` | The last design summary (404 if none) |
| `GET` | `/api/trips/{id}/design/configurations.csv`, `.../rotor_speeds.csv` | The design's CSV files |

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

cargo run -p droneops-server &                    # trips server on 127.0.0.1:8081
CESIUM_ION_TOKEN=<your token> dx serve --platform web
```

The token is read at build time; omit it to use the token-free sources. `dx serve` forwards `/api/` requests to the trips server (see `Dioxus.toml`).

To run as one process, bundle the app and let the trips server serve it:

```sh
CESIUM_ION_TOKEN=<your token> dx bundle --platform web --release
DRONEOPS_STATIC_DIR=target/dx/drone-ops-simulation/release/web/public cargo run --release -p droneops-server
```

Server settings: `DRONEOPS_DATA_FILE` (default `data/trips.json`), `DRONEOPS_CATALOG_DIR` (default `catalog`), `DRONEOPS_ADDR` (default `127.0.0.1:8081`), `DRONEOPS_STATIC_DIR` (optional).

## Layout

- `src/main.rs`: routes and the shared layout (top bar with navigation, search box, building source picker, hover readout).
- `src/trip_page.rs`: the Trip data dialog.
- `src/trips.rs`: trip model, JSON format and bounding-box geometry (unit tested).
- `src/api.rs`: client for the trips API.
- `src/storage.rs`: browser copy of the trips and of the unsaved draft.
- `src/planning.rs`: weather summary and flight plan types shared with the server.
- `server/`: trips server (axum) that stores all trips in one JSON file; reuses `src/trips.rs`.
- `server/src/weather.rs`: RRFS download, GRIB2 decoding and the Zarr store; `server/src/terrain.rs`: terrain tiles; `server/src/planner.rs`: air density, power model and RRT*.
- `src/drone_page.rs`, `src/drone.rs`: the Drone page and the catalog and design types shared with the server.
- `server/src/design/`: propulsion model, genetic search and Monte Carlo trials; `server/src/design_routes.rs`: design API; `catalog/`: parts CSVs.
- `src/coords.rs`: coordinate parsing and formatting (unit tested with `cargo test`).
- `src/cesium.rs`: `wasm-bindgen` bindings to the Cesium bridge.
- `js/cesium_bridge.js`: viewer setup, hover and click picking, fly-to, 3D tile loading and trip overlays. CesiumJS itself is loaded from a CDN in `index.html`.
