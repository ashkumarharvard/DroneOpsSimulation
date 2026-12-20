//! Trip database server: create, read, update and delete trips stored in one JSON file.
//!
//! Optionally also serves the built web app (`DRONEOPS_STATIC_DIR`), so the whole app runs from one process.

#[allow(dead_code)]
#[path = "../../src/coords.rs"]
mod coords;
#[allow(dead_code)]
#[path = "../../src/trips.rs"]
mod trips;

use axum::extract::{Path, Request, State};
use axum::http::StatusCode;
use axum::middleware::{self, Next};
use axum::response::{IntoResponse, Response};
use axum::routing::get;
use axum::{Json, Router};
use std::io::Write;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::Mutex;
use tower_http::services::{ServeDir, ServeFile};
use trips::{Trip, TripFile, FILE_FORMAT_VERSION};

const DEFAULT_DATA_FILE: &str = "data/trips.json";
const DEFAULT_ADDR: &str = "127.0.0.1:8081";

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
}

impl Store {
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
    store
        .run(false, move |all| {
            all.iter()
                .find(|t| t.id == id)
                .cloned()
                .ok_or_else(|| not_found(&id))
        })
        .await
        .map(Json)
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
    store
        .run(true, move |all| {
            let existing = all
                .iter_mut()
                .find(|t| t.id == id)
                .ok_or_else(|| not_found(&id))?;
            *existing = trip;
            Ok(())
        })
        .await?;
    Ok(Json(saved))
}

async fn delete_trip(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
) -> ApiResult<StatusCode> {
    store
        .run(true, move |all| {
            let before = all.len();
            all.retain(|t| t.id != id);
            if all.len() == before {
                return Err(not_found(&id));
            }
            Ok(StatusCode::NO_CONTENT)
        })
        .await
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

fn app(data_file: PathBuf, static_dir: Option<PathBuf>) -> Router {
    let store = Arc::new(Store {
        path: data_file,
        lock: Mutex::new(()),
    });
    let api = Router::new()
        .route("/api/trips", get(list_trips).post(create_trip))
        .route(
            "/api/trips/{id}",
            get(get_trip).put(update_trip).delete(delete_trip),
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
    let static_dir = std::env::var_os("DRONEOPS_STATIC_DIR").map(PathBuf::from);
    let addr = std::env::var("DRONEOPS_ADDR").unwrap_or_else(|_| DEFAULT_ADDR.into());

    let listener = tokio::net::TcpListener::bind(&addr)
        .await
        .unwrap_or_else(|e| panic!("Could not listen on {addr}: {e}"));
    println!(
        "Trips in {}; listening on http://{addr}",
        data_file.display()
    );
    axum::serve(listener, app(data_file, static_dir))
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
        let app = app(file.clone(), None);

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
        let app = app(dir.path().join("trips.json"), None);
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
    async fn rejects_invalid_trips() {
        let dir = tempfile::tempdir().unwrap();
        let app = app(dir.path().join("trips.json"), None);
        let (status, _) = send(&app, "POST", "/api/trips", Some(&trip("one", 1))).await;
        assert_eq!(status, StatusCode::UNPROCESSABLE_ENTITY);
        assert!(!dir.path().join("trips.json").exists());
    }
}
