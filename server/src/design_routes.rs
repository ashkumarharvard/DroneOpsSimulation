//! Drone design endpoints: the read-only parts catalog, and the cheapest drone for a trip's
//! planned mission with its CSV files.

use super::{internal, ApiResult, Store};
use crate::design::{self, catalog};
use crate::drone::{Catalog, DesignSummary};
use crate::planner::PlannedTrip;
use axum::extract::{Path, State};
use axum::http::{header, StatusCode};
use axum::response::IntoResponse;
use axum::Json;
use std::path::{Path as FsPath, PathBuf};
use std::sync::Arc;

pub const MISSION_FILE: &str = "mission.json";
pub const SUMMARY_FILE: &str = "design.json";
pub const CONFIGURATIONS_FILE: &str = "configurations.csv";
pub const ROTOR_SPEEDS_FILE: &str = "rotor_speeds.csv";

fn no_mission() -> (StatusCode, String) {
    (
        StatusCode::CONFLICT,
        "No planned path for this trip. Plan it on the Trip data page first.".into(),
    )
}

fn read_if_present(path: &FsPath) -> ApiResult<Option<Vec<u8>>> {
    match std::fs::read(path) {
        Ok(bytes) => Ok(Some(bytes)),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(internal(e)),
    }
}

/// Replaces the trip's design directory with `files`, through a temporary directory.
pub fn replace_dir(dir: &FsPath, files: &[(&str, &[u8])]) -> ApiResult<()> {
    let tmp = dir.with_extension("tmp");
    remove_dir(&tmp)?;
    std::fs::create_dir_all(&tmp).map_err(internal)?;
    for (name, bytes) in files {
        std::fs::write(tmp.join(name), bytes).map_err(internal)?;
    }
    remove_dir(dir)?;
    std::fs::rename(&tmp, dir).map_err(internal)
}

pub fn remove_dir(dir: &FsPath) -> ApiResult<()> {
    match std::fs::remove_dir_all(dir) {
        Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(internal(e)),
        _ => Ok(()),
    }
}

/// Saves a freshly planned mission, dropping any design made for the previous one.
pub fn save_mission(dir: &FsPath, mission: &PlannedTrip) -> ApiResult<()> {
    let json = serde_json::to_vec(mission).map_err(internal)?;
    replace_dir(dir, &[(MISSION_FILE, &json)])
}

/// The parts catalog. It is only read here; the CSV files are edited by hand.
pub async fn get_catalog(State(store): State<Arc<Store>>) -> ApiResult<Json<Catalog>> {
    let dir = store.catalog_dir.clone();
    tokio::task::spawn_blocking(move || catalog::load(&dir))
        .await
        .map_err(internal)?
        .map(Json)
        .map_err(internal)
}

/// The trip's design directory, checking the trip exists.
async fn trip_design_dir(store: &Arc<Store>, id: String) -> ApiResult<PathBuf> {
    let dir = store.design_path(&id)?;
    store.trip(id).await?;
    Ok(dir)
}

pub async fn get_design(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
) -> ApiResult<Json<DesignSummary>> {
    let dir = trip_design_dir(&store, id).await?;
    let bytes = read_if_present(&dir.join(SUMMARY_FILE))?.ok_or((
        StatusCode::NOT_FOUND,
        "No drone has been designed for this trip".to_string(),
    ))?;
    serde_json::from_slice(&bytes).map(Json).map_err(internal)
}

/// Designs the cheapest drone that flies the trip's planned mission.
pub async fn run_design(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
) -> ApiResult<Json<DesignSummary>> {
    let dir = trip_design_dir(&store, id.clone()).await?;
    let mission_path = dir.join(MISSION_FILE);
    let mission_bytes = {
        let path = mission_path.clone();
        store
            .run(false, move |_| {
                read_if_present(&path)?.ok_or_else(no_mission)
            })
            .await?
    };
    let mission: PlannedTrip = serde_json::from_slice(&mission_bytes).map_err(internal)?;
    let catalog_dir = store.catalog_dir.clone();
    let out = tokio::task::spawn_blocking(move || {
        let catalog = catalog::load(&catalog_dir)?;
        let created = chrono::Utc::now().format("%Y-%m-%dT%H:%M:%SZ").to_string();
        design::design(&catalog, &mission.samples, created)
    })
    .await
    .map_err(internal)?
    .map_err(|e| (StatusCode::UNPROCESSABLE_ENTITY, e))?;
    let summary = out.summary.clone();
    // Saved under the trips lock, and only if the mission was not replaced or removed meanwhile.
    store
        .run(false, move |_| {
            if read_if_present(&mission_path)?.as_deref() != Some(&mission_bytes[..]) {
                return Err((
                    StatusCode::CONFLICT,
                    "The trip's path changed during the design. Design again.".into(),
                ));
            }
            let json = serde_json::to_vec_pretty(&out.summary).map_err(internal)?;
            let mut files = vec![
                (MISSION_FILE, &mission_bytes[..]),
                (SUMMARY_FILE, &json[..]),
                (CONFIGURATIONS_FILE, &out.configurations_csv[..]),
            ];
            if let Some(csv) = &out.rotor_speeds_csv {
                files.push((ROTOR_SPEEDS_FILE, csv));
            }
            replace_dir(&dir, &files)
        })
        .await?;
    Ok(Json(summary))
}

/// Serves one of the design's CSV files as a download.
async fn csv_file(
    store: Arc<Store>,
    id: String,
    file: &'static str,
) -> ApiResult<impl IntoResponse> {
    let dir = trip_design_dir(&store, id.clone()).await?;
    let bytes = read_if_present(&dir.join(file))?.ok_or((
        StatusCode::NOT_FOUND,
        "This file has not been generated. Design a drone for the trip first.".to_string(),
    ))?;
    let disposition = format!("attachment; filename=\"{id}-{file}\"");
    Ok((
        [
            (header::CONTENT_TYPE, "text/csv; charset=utf-8".to_string()),
            (header::CONTENT_DISPOSITION, disposition),
        ],
        bytes,
    ))
}

pub async fn get_configurations(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
) -> ApiResult<impl IntoResponse> {
    csv_file(store, id, CONFIGURATIONS_FILE).await
}

pub async fn get_rotor_speeds(
    State(store): State<Arc<Store>>,
    Path(id): Path<String>,
) -> ApiResult<impl IntoResponse> {
    csv_file(store, id, ROTOR_SPEEDS_FILE).await
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn replacing_a_directory_drops_old_files() {
        let tmp = tempfile::tempdir().unwrap();
        let dir = tmp.path().join("trip-1");
        replace_dir(&dir, &[("a.txt", b"1"), ("b.txt", b"2")]).unwrap();
        replace_dir(&dir, &[("a.txt", b"3")]).unwrap();
        assert_eq!(std::fs::read(dir.join("a.txt")).unwrap(), b"3");
        assert!(!dir.join("b.txt").exists());
        assert!(!dir.with_extension("tmp").exists());
        assert_eq!(read_if_present(&dir.join("b.txt")).unwrap(), None);
        remove_dir(&dir).unwrap();
        remove_dir(&dir).unwrap();
        assert!(!dir.exists());
    }
}
