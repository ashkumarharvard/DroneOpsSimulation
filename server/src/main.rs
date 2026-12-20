//! Trip database server: create, read, update and delete trips stored in one JSON file, download
//! each trip's RRFS weather into a Zarr store, plan energy-optimal flight paths and design the
//! cheapest drone, from the parts catalog, that flies them.
//!
//! Optionally also serves the built web app (`DRONEOPS_STATIC_DIR`), so the whole app runs from one process.

#[allow(dead_code)]
#[path = "../../src/coords.rs"]
mod coords;
#[allow(dead_code)]
#[path = "../../src/drone.rs"]
mod drone;
#[allow(dead_code)]
#[path = "../../src/planning.rs"]
mod planning;
#[allow(dead_code)]
#[path = "../../src/trips.rs"]
mod trips;

mod design;
mod design_routes;
mod planner;
mod terrain;
mod weather;

use axum::extract::{Path, Request, State};
use axum::http::StatusCode;
use axum::middleware::{self, Next};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use planning::{FlightPlan, WeatherSummary};
use std::collections::HashSet;
use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::Mutex;
use tower_http::services::{ServeDir, ServeFile};
use trips::{Trip, TripFile, FILE_FORMAT_VERSION};

const DEFAULT_DATA_FILE: &str = "data/trips.json";
const DEFAULT_ADDR: &str = "127.0.0.1:8081";
/// Weather stores live in this directory next to the trips file.
const WEATHER_DIR: &str = "weather";
/// Planned missions and drone designs live in this directory next to the trips file.
const DESIGN_DIR: &str = "designs";
const DEFAULT_CATALOG_DIR: &str = "catalog";

type ApiError = (StatusCode, String);
type ApiResult<T> = Result<T, ApiError>;

fn internal(e: impl std::fmt::Display) -> ApiError {
    (StatusCode::INTERNAL_SERVER_ERROR, e.to_string())
}

fn not_found(id: &str) -> ApiError {
    (StatusCode::NOT_FOUND, format!("No trip with id \"{id}\""))
}

/// The trips file. Each request runs to completion on a blocking thread while holding the lock,
/// so a client that disconnects mid-request cannot leave a write running unguarded.
struct Store {
    path: PathBuf,
    lock: Mutex<()>,
    weather_dir: PathBuf,
    design_dir: PathBuf,
    /// The parts catalog's CSV files, read but never written.
    catalog_dir: PathBuf,
    client: reqwest::Client,
    /// Trips whose weather is being downloaded.
    downloading: Mutex<HashSet<String>>,
}

impl Store {
    fn new(path: PathBuf, catalog_dir: PathBuf) -> Self {
        let dir = match path.parent() {
            Some(d) if !d.as_os_str().is_empty() => d.to_path_buf(),
            _ => PathBuf::from("."),
        };
        Store {
            weather_dir: dir.join(WEATHER_DIR),
            design_dir: dir.join(DESIGN_DIR),
            catalog_dir,
            path,
            lock: Mutex::new(()),
            client: reqwest::Client::new(),
            downloading: Mutex::new(HashSet::new()),
        }
    }

    /// Checks that a trip id is safe to use as a file name.
    fn safe_id(id: &str) -> ApiResult<()> {
        let safe = !id.is_empty()
            && id
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '-' || c == '_');
        if !safe {
            return Err((
                StatusCode::BAD_REQUEST,
                "Weather is only kept for trip ids made of letters, digits, '-' and '_'".into(),
            ));
        }
        Ok(())
    }

    /// The trip's Zarr weather store.
    fn weather_path(&self, id: &str) -> ApiResult<PathBuf> {
        Self::safe_id(id)?;
        Ok(self.weather_dir.join(format!("{id}.zarr")))
    }

    /// The trip's planned mission and drone design.
    fn design_path(&self, id: &str) -> ApiResult<PathBuf> {
        Self::safe_id(id)?;
        Ok(self.design_dir.join(id))
    }

    /// Removes the trip's planned mission and drone design.
    async fn remove_design(self: &Arc<Self>, id: String) -> ApiResult<()> {
        let Ok(design) = self.design_path(&id) else {
            return Ok(());
        };
        tokio::task::spawn_blocking(move || design_routes::remove_dir(&design))
            .await
            .map_err(internal)?
    }

    /// Removes the trip's weather and everything derived from it.
    async fn remove_weather(self: &Arc<Self>, id: String) -> ApiResult<()> {
        let (Ok(weather), Ok(design)) = (self.weather_path(&id), self.design_path(&id)) else {
            return Ok(());
        };
        tokio::task::spawn_blocking(move || {
            design_routes::remove_dir(&weather)?;
            design_routes::remove_dir(&design)
        })
        .await
        .map_err(internal)?
    }

    async fn trip(self: &Arc<Self>, id: String) -> ApiResult<Trip> {
        self.run(false, move |all| {
            all.iter()
                .find(|t| t.id == id)
                .cloned()
                .ok_or_else(|| not_found(&id))
        })
        .await
    }

    fn load(&self) -> ApiResult<Vec<Trip>> {
        match std::fs::read_to_string(&self.path) {
            Ok(text) => trips::from_json(&text).map_err(internal),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(Vec::new()),
            Err(e) => Err(internal(format!("{}: {e}", self.path.display()))),
        }
    }

    /// Writes to a temporary file, syncs it and renames it over the trips file, so a crash leaves
    /// either the old or the new file and an acknowledged save survives power loss.
    fn save(&self, trips: &[Trip]) -> ApiResult<()> {
        let dir = match self.path.parent() {
            Some(d) if !d.as_os_str().is_empty() => d,
            _ => std::path::Path::new("."),
        };
        std::fs::create_dir_all(dir).map_err(internal)?;
        let tmp = self.path.with_extension("json.tmp");
        let mut file = std::fs::File::create(&tmp).map_err(internal)?;
        file.write_all(trips::to_json(trips).as_bytes())
            .and_then(|_| file.sync_all())
            .map_err(internal)?;
        std::fs::rename(&tmp, &self.path).map_err(internal)?;
        #[cfg(unix)]
        std::fs::File::open(dir)
            .and_then(|d| d.sync_all())
            .map_err(internal)?;
        Ok(())
    }

    /// Runs `f` on the trips under the lock, saving them afterwards if `f` succeeds and `write` is set.
    async fn run<T: Send + 'static>(
        self: &Arc<Self>,
        write: bool,
        f: impl FnOnce(&mut Vec<Trip>) -> ApiResult<T> + Send + 'static,
    ) -> ApiResult<T> {
        let store = Arc::clone(self);
        tokio::task::spawn_blocking(move || {
            let _guard = store.lock.lock().unwrap_or_else(|e| e.into_inner());
            let mut all = store.load()?;
            let result = f(&mut all)?;
            if write {
                store.save(&all)?;
            }
            Ok(result)
        })
        .await
        .map_err(internal)?
    }
}

fn validate(trip: &Trip) -> ApiResult<()> {
    trip.validate()
        .map_err(|e| (StatusCode::UNPROCESSABLE_ENTITY, e))
}

async fn list_trips(State(store): State<Arc<Store>>) -> ApiResult<Json<TripFile>> {
    let trips = store.run(false, |all| Ok(std::mem::take(all))).await?;
    Ok(Json(TripFile {
        version: FILE_FORMAT_VERSION,
        trips,
    }))
}

async fn get_trip(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
) -> ApiResult<Json<Trip>> {
    store.trip(id).await.map(Json)
}

async fn create_trip(
    State(store): State<Arc<Store>>,
    Json(trip): Json<Trip>,
) -> ApiResult<(StatusCode, Json<Trip>)> {
    validate(&trip)?;
    let saved = trip.clone();
    store
        .run(true, move |all| {
            if all.iter().any(|t| t.id == trip.id) {
                return Err((
                    StatusCode::CONFLICT,
                    format!("A trip with id \"{}\" already exists", trip.id),
                ));
            }
            all.push(trip);
            Ok(())
        })
        .await?;
    Ok((StatusCode::CREATED, Json(saved)))
}

async fn update_trip(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
    Json(trip): Json<Trip>,
) -> ApiResult<Json<Trip>> {
    if trip.id != id {
        return Err((
            StatusCode::BAD_REQUEST,
            "Trip id does not match the URL".into(),
        ));
    }
    validate(&trip)?;
    let saved = trip.clone();
    let (box_changed, route_changed) = store
        .run(true, move |all| {
            let existing = all
                .iter_mut()
                .find(|t| t.id == id)
                .ok_or_else(|| not_found(&id))?;
            let changed = (
                existing.bounding_box != trip.bounding_box,
                existing.waypoints != trip.waypoints,
            );
            *existing = trip;
            Ok(changed)
        })
        .await?;
    // The weather covers the old box only; a planned path and design fit the old route only.
    if box_changed {
        store.remove_weather(saved.id.clone()).await?;
    } else if route_changed {
        store.remove_design(saved.id.clone()).await?;
    }
    Ok(Json(saved))
}

async fn delete_trip(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
) -> ApiResult<StatusCode> {
    let removed = id.clone();
    store
        .run(true, move |all| {
            let before = all.len();
            all.retain(|t| t.id != removed);
            if all.len() == before {
                return Err(not_found(&removed));
            }
            Ok(())
        })
        .await?;
    store.remove_weather(id).await?;
    Ok(StatusCode::NO_CONTENT)
}

async fn get_weather(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
) -> ApiResult<Json<WeatherSummary>> {
    let path = store.weather_path(&id)?;
    store.trip(id).await?;
    tokio::task::spawn_blocking(move || {
        if !path.join("zarr.json").is_file() {
            return Err((
                StatusCode::NOT_FOUND,
                "No weather has been downloaded for this trip".into(),
            ));
        }
        weather::read_summary(&path).map_err(internal)
    })
    .await
    .map_err(internal)?
    .map(Json)
}

/// Marks a trip's weather as downloading until dropped.
struct Downloading(Arc<Store>, String);

impl Downloading {
    fn start(store: &Arc<Store>, id: &str) -> ApiResult<Self> {
        let mut set = store.downloading.lock().unwrap_or_else(|e| e.into_inner());
        if !set.insert(id.to_string()) {
            return Err((
                StatusCode::CONFLICT,
                "The weather for this trip is already downloading".into(),
            ));
        }
        Ok(Downloading(Arc::clone(store), id.to_string()))
    }
}

impl Drop for Downloading {
    fn drop(&mut self) {
        let mut set = self.0.downloading.lock().unwrap_or_else(|e| e.into_inner());
        set.remove(&self.1);
    }
}

/// Downloads the RRFS forecast and terrain for the trip's bounding box into its Zarr store.
async fn download_weather(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
) -> ApiResult<Json<WeatherSummary>> {
    let path = store.weather_path(&id)?;
    let design = store.design_path(&id)?;
    let trip = store.trip(id.clone()).await?;
    if trip.bounding_box.is_none() {
        return Err((
            StatusCode::UNPROCESSABLE_ENTITY,
            "Draw and save a bounding box for the trip first".into(),
        ));
    }
    let _downloading = Downloading::start(&store, &id)?;
    let data = weather::download(&store.client, &trip, chrono::Utc::now())
        .await
        .map_err(|e| (StatusCode::BAD_GATEWAY, e))?;
    // Written under the trips lock, so a trip deleted or given a new box meanwhile gets none.
    store
        .run(false, move |all| {
            if !all
                .iter()
                .any(|t| t.id == trip.id && t.bounding_box == trip.bounding_box)
            {
                return Err((
                    StatusCode::CONFLICT,
                    "The trip changed during the download. Get weather again.".into(),
                ));
            }
            let summary = weather::write_store(&path, &data).map_err(internal)?;
            // Paths and designs made with the old forecast no longer apply.
            design_routes::remove_dir(&design)?;
            Ok(summary)
        })
        .await
        .map(Json)
}

/// The model run and valid times of a stored forecast.
fn forecast_of(path: &std::path::Path) -> Option<(String, Vec<String>)> {
    weather::read_summary(path)
        .ok()
        .map(|s| (s.cycle, s.valid_times))
}

/// Plans an energy-optimal path for every leg of the trip with its stored weather, and keeps the
/// mission it flies for drone design.
async fn plan_path(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
) -> ApiResult<Json<FlightPlan>> {
    let path = store.weather_path(&id)?;
    let weather = path.clone();
    let design = store.design_path(&id)?;
    // Read under the trips lock, which weather downloads also write under, so the store is never
    // read while it is being replaced.
    let (trip, data, forecast) = store
        .run(false, move |all| {
            let trip = all
                .iter()
                .find(|t| t.id == id)
                .cloned()
                .ok_or_else(|| not_found(&id))?;
            let data = weather::read_store(&path).map_err(|e| (StatusCode::CONFLICT, e))?;
            Ok((trip, data, forecast_of(&path)))
        })
        .await?;
    let (planned_box, planned_route) = (trip.bounding_box, trip.waypoints.clone());
    let trip_id = trip.id.clone();
    let mission = tokio::task::spawn_blocking(move || {
        planner::plan_trip(&trip, &data, chrono::Utc::now().timestamp())
    })
    .await
    .map_err(internal)?
    .map_err(|e| (StatusCode::CONFLICT, e))?;
    let plan = mission.plan.clone();
    // Saved under the trips lock, and only if the trip and its forecast are unchanged.
    store
        .run(false, move |all| {
            let same_trip = all.iter().any(|t| {
                t.id == trip_id && t.bounding_box == planned_box && t.waypoints == planned_route
            });
            let same_weather = forecast.is_some() && forecast_of(&weather) == forecast;
            if !(same_trip && same_weather) {
                return Err((
                    StatusCode::CONFLICT,
                    "The trip or its weather changed during planning. Plan again.".into(),
                ));
            }
            design_routes::save_mission(&design, &mission)
        })
        .await?;
    Ok(Json(plan))
}

/// Refuses requests that the browser marks as coming from another origin, so other web pages
/// cannot read or change trips (for example through the `dx serve` proxy).
async fn same_origin_only(request: Request, next: Next) -> Response {
    let cross_origin = request
        .headers()
        .get("sec-fetch-site")
        .is_some_and(|site| site != "same-origin" && site != "none");
    if cross_origin {
        return (
            StatusCode::FORBIDDEN,
            "Cross-origin requests are not allowed",
        )
            .into_response();
    }
    next.run(request).await
}

fn app(data_file: PathBuf, catalog_dir: PathBuf, static_dir: Option<PathBuf>) -> Router {
    let store = Arc::new(Store::new(data_file, catalog_dir));
    let api = Router::new()
        .route("/api/trips", get(list_trips).post(create_trip))
        .route(
            "/api/trips/{id}",
            get(get_trip).put(update_trip).delete(delete_trip),
        )
        .route(
            "/api/trips/{id}/weather",
            get(get_weather).post(download_weather),
        )
        .route("/api/trips/{id}/plan", post(plan_path))
        .route("/api/catalog", get(design_routes::get_catalog))
        .route(
            "/api/trips/{id}/design",
            get(design_routes::get_design).post(design_routes::run_design),
        )
        .route(
            "/api/trips/{id}/design/configurations.csv",
            get(design_routes::get_configurations),
        )
        .route(
            "/api/trips/{id}/design/rotor_speeds.csv",
            get(design_routes::get_rotor_speeds),
        )
        .with_state(store)
        .layer(middleware::from_fn(same_origin_only));
    match static_dir {
        Some(dir) => {
            let index = ServeFile::new(dir.join("index.html"));
            api.fallback_service(ServeDir::new(dir).fallback(index))
        }
        None => api,
    }
}

#[tokio::main]
async fn main() {
    let data_file = PathBuf::from(
        std::env::var("DRONEOPS_DATA_FILE").unwrap_or_else(|_| DEFAULT_DATA_FILE.into()),
    );
    let catalog_dir = PathBuf::from(
        std::env::var("DRONEOPS_CATALOG_DIR").unwrap_or_else(|_| DEFAULT_CATALOG_DIR.into()),
    );
    let static_dir = std::env::var_os("DRONEOPS_STATIC_DIR").map(PathBuf::from);
    let addr = std::env::var("DRONEOPS_ADDR").unwrap_or_else(|_| DEFAULT_ADDR.into());

    let listener = tokio::net::TcpListener::bind(&addr)
        .await
        .unwrap_or_else(|e| panic!("Could not listen on {addr}: {e}"));
    println!(
        "Trips in {}; listening on http://{addr}",
        data_file.display()
    );
    axum::serve(listener, app(data_file, catalog_dir, static_dir))
        .await
        .expect("server error");
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::body::Body;
    use axum::http::Request;
    use http_body_util::BodyExt;
    use tower::ServiceExt;
    use trips::Waypoint;

    fn catalog() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../catalog")
    }

    fn trip(id: &str, points: usize) -> Trip {
        let mut t = Trip::new(id.into(), format!("Trip {id}"));
        t.waypoints = (0..points)
            .map(|i| Waypoint {
                lat: 40.0 + i as f64 * 0.01,
                lon: -74.0,
                elevation_m: 10.0,
            })
            .collect();
        t
    }

    async fn send(
        app: &Router,
        method: &str,
        uri: &str,
        body: Option<&Trip>,
    ) -> (StatusCode, String) {
        let body = body.map_or_else(Body::empty, |t| Body::from(serde_json::to_vec(t).unwrap()));
        let req = Request::builder()
            .method(method)
            .uri(uri)
            .header("content-type", "application/json")
            .body(body)
            .unwrap();
        let resp = app.clone().oneshot(req).await.unwrap();
        let status = resp.status();
        let bytes = resp.into_body().collect().await.unwrap().to_bytes();
        (status, String::from_utf8(bytes.to_vec()).unwrap())
    }

    #[tokio::test]
    async fn crud_round_trip_persists_to_file() {
        let dir = tempfile::tempdir().unwrap();
        let file = dir.path().join("nested/trips.json");
        let app = app(file.clone(), catalog(), None);

        let (status, body) = send(&app, "GET", "/api/trips", None).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(trips::from_json(&body).unwrap(), vec![]);

        let a = trip("a", 2);
        let b = trip("b", 3);
        assert_eq!(
            send(&app, "POST", "/api/trips", Some(&a)).await.0,
            StatusCode::CREATED
        );
        assert_eq!(
            send(&app, "POST", "/api/trips", Some(&b)).await.0,
            StatusCode::CREATED
        );
        assert_eq!(
            send(&app, "POST", "/api/trips", Some(&a)).await.0,
            StatusCode::CONFLICT
        );

        let mut a2 = a.clone();
        a2.name = "Renamed".into();
        assert_eq!(
            send(&app, "PUT", "/api/trips/a", Some(&a2)).await.0,
            StatusCode::OK
        );
        assert_eq!(
            send(&app, "PUT", "/api/trips/b", Some(&a2)).await.0,
            StatusCode::BAD_REQUEST
        );
        assert_eq!(
            send(&app, "PUT", "/api/trips/zzz", Some(&trip("zzz", 2)))
                .await
                .0,
            StatusCode::NOT_FOUND
        );

        let (status, body) = send(&app, "GET", "/api/trips/a", None).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(serde_json::from_str::<Trip>(&body).unwrap(), a2);

        assert_eq!(
            send(&app, "DELETE", "/api/trips/b", None).await.0,
            StatusCode::NO_CONTENT
        );
        assert_eq!(
            send(&app, "DELETE", "/api/trips/b", None).await.0,
            StatusCode::NOT_FOUND
        );

        let on_disk = trips::from_json(&std::fs::read_to_string(&file).unwrap()).unwrap();
        assert_eq!(on_disk, vec![a2]);
    }

    #[tokio::test]
    async fn rejects_cross_origin_requests() {
        let dir = tempfile::tempdir().unwrap();
        let app = app(dir.path().join("trips.json"), catalog(), None);
        for (site, expected) in [
            ("cross-site", StatusCode::FORBIDDEN),
            ("same-site", StatusCode::FORBIDDEN),
            ("same-origin", StatusCode::OK),
        ] {
            let req = Request::builder()
                .uri("/api/trips")
                .header("sec-fetch-site", site)
                .body(Body::empty())
                .unwrap();
            assert_eq!(
                app.clone().oneshot(req).await.unwrap().status(),
                expected,
                "{site}"
            );
        }
    }

    #[tokio::test]
    async fn weather_is_planned_with_and_removed_with_its_trip() {
        let dir = tempfile::tempdir().unwrap();
        let app = app(dir.path().join("trips.json"), catalog(), None);
        let mut t = trip("trip-1", 2);
        t.waypoints[0].lat = 39.69;
        t.waypoints[0].lon = -105.21;
        t.waypoints[1].lat = 39.71;
        t.waypoints[1].lon = -105.19;
        let bbox = trips::BoundingBox {
            center_lat: 39.7,
            center_lon: -105.2,
            side_m: 4000.0,
        };
        t.bounding_box = Some(bbox);
        assert_eq!(
            send(&app, "POST", "/api/trips", Some(&t)).await.0,
            StatusCode::CREATED
        );

        let (status, body) = send(&app, "POST", "/api/trips/trip-1/plan", None).await;
        assert_eq!(status, StatusCode::CONFLICT, "{body}");
        assert_eq!(
            send(&app, "GET", "/api/trips/trip-1/weather", None).await.0,
            StatusCode::NOT_FOUND
        );

        let store = dir.path().join("weather/trip-1.zarr");
        weather::write_store(&store, &weather::tests::sample(bbox)).unwrap();
        let (status, body) = send(&app, "GET", "/api/trips/trip-1/weather", None).await;
        assert_eq!(status, StatusCode::OK, "{body}");
        assert_eq!(
            serde_json::from_str::<WeatherSummary>(&body).unwrap().grid,
            [4, 5]
        );
        let (status, body) = send(&app, "POST", "/api/trips/trip-1/plan", None).await;
        assert_eq!(status, StatusCode::OK, "{body}");
        assert_eq!(
            serde_json::from_str::<FlightPlan>(&body)
                .unwrap()
                .legs
                .len(),
            1
        );

        // The planned mission is kept for drone design.
        let design = dir.path().join("designs/trip-1");
        assert!(design.join("mission.json").is_file());
        let (status, body) = send(&app, "POST", "/api/trips/trip-1/design", None).await;
        assert_eq!(status, StatusCode::OK, "{body}");
        let summary: drone::DesignSummary = serde_json::from_str(&body).unwrap();
        assert!(summary.best.is_some(), "{:?}", summary.failures);
        let (status, body) = send(&app, "GET", "/api/trips/trip-1/design", None).await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(
            serde_json::from_str::<drone::DesignSummary>(&body).unwrap(),
            summary
        );
        let (status, csv) = send(
            &app,
            "GET",
            "/api/trips/trip-1/design/rotor_speeds.csv",
            None,
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert!(csv.lines().next().unwrap().contains("rotor4_rpm"));
        let (status, csv) = send(
            &app,
            "GET",
            "/api/trips/trip-1/design/configurations.csv",
            None,
        )
        .await;
        assert_eq!(status, StatusCode::OK);
        assert_eq!(csv.lines().count(), summary.evaluated + 1);

        // Renaming keeps the weather and design; changing the box removes them.
        let mut renamed = t.clone();
        renamed.name = "Renamed".into();
        send(&app, "PUT", "/api/trips/trip-1", Some(&renamed)).await;
        assert!(store.is_dir() && design.is_dir());
        // Moving a waypoint inside the same box keeps the weather but not the path's design.
        let mut rerouted = renamed.clone();
        rerouted.waypoints[0].lat += 0.001;
        send(&app, "PUT", "/api/trips/trip-1", Some(&rerouted)).await;
        assert!(store.is_dir() && !design.exists());
        let mut reboxed = rerouted.clone();
        reboxed.bounding_box = None;
        send(&app, "PUT", "/api/trips/trip-1", Some(&reboxed)).await;
        assert!(!store.exists() && !design.exists());
        let (status, body) = send(&app, "POST", "/api/trips/trip-1/design", None).await;
        assert_eq!(status, StatusCode::CONFLICT, "{body}");

        weather::write_store(&store, &weather::tests::sample(bbox)).unwrap();
        assert_eq!(
            send(&app, "DELETE", "/api/trips/trip-1", None).await.0,
            StatusCode::NO_CONTENT
        );
        assert!(!store.exists());
    }

    #[tokio::test]
    async fn serves_the_catalog_read_only() {
        let dir = tempfile::tempdir().unwrap();
        let app = app(dir.path().join("trips.json"), catalog(), None);
        let (status, body) = send(&app, "GET", "/api/catalog", None).await;
        assert_eq!(status, StatusCode::OK);
        assert!(!serde_json::from_str::<drone::Catalog>(&body)
            .unwrap()
            .motors
            .is_empty());
        let (status, _) = send(&app, "PUT", "/api/catalog", None).await;
        assert_eq!(status, StatusCode::METHOD_NOT_ALLOWED);
    }

    #[tokio::test]
    async fn weather_needs_a_safe_id_and_a_bounding_box() {
        let dir = tempfile::tempdir().unwrap();
        let app = app(dir.path().join("trips.json"), catalog(), None);
        assert_eq!(
            send(&app, "GET", "/api/trips/..%2Fx/weather", None).await.0,
            StatusCode::BAD_REQUEST
        );
        send(&app, "POST", "/api/trips", Some(&trip("a", 2))).await;
        assert_eq!(
            send(&app, "POST", "/api/trips/a/weather", None).await.0,
            StatusCode::UNPROCESSABLE_ENTITY
        );
    }

    #[tokio::test]
    async fn rejects_invalid_trips() {
        let dir = tempfile::tempdir().unwrap();
        let app = app(dir.path().join("trips.json"), catalog(), None);
        let (status, _) = send(&app, "POST", "/api/trips", Some(&trip("one", 1))).await;
        assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY);
        assert!(!dir.path().join("trips.json").exists());
    }
}
