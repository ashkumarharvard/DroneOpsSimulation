//! Browser localStorage: a copy of the trips (shown if the trips server is unreachable) and the unsaved draft.

use crate::trips::{self, Trip};

const TRIPS_KEY: &str = "droneops.trips-cache.v2";
/// Where trips were kept before the trips server existed; uploaded once, then removed.
const LEGACY_TRIPS_KEY: &str = "droneops.trips.v1";
const DRAFT_KEY: &str = "droneops.draft.v1";

fn local_storage() -> Option<web_sys::Storage> {
    web_sys::window()?.local_storage().ok()?
}

fn load(key: &str) -> Vec<Trip> {
    local_storage()
        .and_then(|s| s.get_item(key).ok().flatten())
        .and_then(|text| trips::from_json(&text).ok())
        .unwrap_or_default()
}

/// The cached trips, or the pre-server trips if this browser has not reached the server yet.
pub fn load_trips() -> Vec<Trip> {
    let has_cache = local_storage().is_some_and(|s| s.get_item(TRIPS_KEY).ok().flatten().is_some());
    if has_cache {
        load(TRIPS_KEY)
    } else {
        load(LEGACY_TRIPS_KEY)
    }
}

pub fn load_legacy_trips() -> Vec<Trip> {
    load(LEGACY_TRIPS_KEY)
}

pub fn clear_legacy_trips() {
    if let Some(storage) = local_storage() {
        let _ = storage.remove_item(LEGACY_TRIPS_KEY);
    }
}

pub fn save_trips(trips: &[Trip]) {
    if let Some(storage) = local_storage() {
        let _ = storage.set_item(TRIPS_KEY, &trips::to_json(trips));
    }
}

/// The trip being edited, kept so a page reload does not lose unsaved work.
pub fn load_draft() -> Option<Trip> {
    let text = local_storage()?.get_item(DRAFT_KEY).ok()??;
    serde_json::from_str(&text).ok()
}

pub fn save_draft(draft: Option<&Trip>) {
    let Some(storage) = local_storage() else {
        return;
    };
    let _ = match draft.and_then(|t| serde_json::to_string(t).ok()) {
        Some(json) => storage.set_item(DRAFT_KEY, &json),
        None => storage.remove_item(DRAFT_KEY),
    };
}
