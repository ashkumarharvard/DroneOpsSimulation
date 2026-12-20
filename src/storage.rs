//! Browser localStorage autosave for trips.

use crate::trips::{self, Trip};

const TRIPS_KEY: &str = "droneops.trips.v1";
const DRAFT_KEY: &str = "droneops.draft.v1";

fn local_storage() -> Option<web_sys::Storage> {
    web_sys::window()?.local_storage().ok()?
}

pub fn load_trips() -> Vec<Trip> {
    local_storage()
        .and_then(|s| s.get_item(TRIPS_KEY).ok().flatten())
        .and_then(|text| trips::from_json(&text).ok())
        .unwrap_or_default()
}

pub fn save_trips(trips: &[Trip]) -> Result<(), String> {
    local_storage()
        .ok_or("Browser storage is unavailable")?
        .set_item(TRIPS_KEY, &trips::to_json(trips))
        .map_err(|_| "Browser storage is full or blocked".to_string())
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
