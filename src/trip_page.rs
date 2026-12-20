//! "Trip data" page: a dialog that records waypoints from map clicks, edits trips and their
//! bounding boxes, and saves them through the trips server to one JSON file.

use crate::cesium::{self, TripOverlay};
use crate::coords::{self, LatLon};
use crate::trips::{self, BoundingBox, Trip, Waypoint};
use crate::{api, storage, MapContext};
use dioxus::prelude::*;

/// Where the trips server keeps the trips (see `server/`).
const DATA_FILE: &str = "data/trips.json";

/// Trip state kept by the shell so it survives page navigation.
#[derive(Clone, Copy)]
pub struct TripStore {
    pub trips: Signal<Vec<Trip>>,
    /// The trip being created or edited, if any.
    pub draft: Signal<Option<Trip>>,
    /// Set while the trips server cannot be read; the list then shows the browser's copy.
    pub server_error: Signal<Option<String>>,
    pub dialog_open: Signal<bool>,
}

impl TripStore {
    pub fn provide() -> Self {
        let store = use_context_provider(|| TripStore {
            trips: Signal::new(storage::load_trips()),
            draft: Signal::new(storage::load_draft()),
            server_error: Signal::new(None),
            dialog_open: Signal::new(true),
        });
        use_hook(move || spawn(store.reload()));
        use_effect(move || storage::save_trips(&store.trips.read()));
        store
    }

    /// Fetches the trips from the server, first uploading any saved in this browser before the
    /// server existed.
    pub async fn reload(mut self) {
        let result = match api::list_trips().await {
            Ok(mut list) => upload_legacy_trips(&mut list).await.map(|()| list),
            Err(e) => Err(e),
        };
        match result {
            Ok(list) => {
                self.trips.set(list);
                self.server_error.set(None);
            }
            Err(e) => self.server_error.set(Some(e)),
        }
    }
}

/// Uploads the trips this browser kept before the trips server existed, skipping any the server
/// already has (so an interrupted upload resumes), then forgets them.
async fn upload_legacy_trips(server: &mut Vec<Trip>) -> Result<(), String> {
    for trip in storage::load_legacy_trips() {
        if server.iter().any(|t| t.id == trip.id) {
            continue;
        }
        api::create_trip(&trip)
            .await
            .map_err(|e| format!("Could not upload \"{}\": {e}", trip.name))?;
        server.push(trip);
    }
    storage::clear_legacy_trips();
    Ok(())
}

#[derive(Clone, Copy, PartialEq)]
enum ClickMode {
    Off,
    Waypoints,
}

#[derive(Clone, PartialEq)]
struct Notice {
    text: String,
    error: bool,
}

impl Notice {
    fn info(text: impl Into<String>) -> Option<Self> {
        Some(Notice {
            text: text.into(),
            error: false,
        })
    }

    fn error(text: impl Into<String>) -> Option<Self> {
        Some(Notice {
            text: text.into(),
            error: true,
        })
    }
}

fn confirm(message: &str) -> bool {
    web_sys::window()
        .and_then(|w| w.confirm_with_message(message).ok())
        .unwrap_or(true)
}

fn new_trip_id() -> String {
    let random = (js_sys::Math::random() * f64::from(0xFF_FFFF)) as u32;
    format!("trip-{}-{random:06x}", js_sys::Date::now() as u64)
}

fn now_iso() -> String {
    js_sys::Date::new_0().to_iso_string().into()
}

fn box_corners(b: &BoundingBox) -> Result<[LatLon; 4], String> {
    trips::square_corners(
        LatLon {
            lat: b.center_lat,
            lon: b.center_lon,
        },
        b.side_m,
    )
}

fn overlay_for(trip: &Trip) -> TripOverlay {
    TripOverlay {
        waypoints: trip
            .waypoints
            .iter()
            .map(|w| LatLon {
                lat: w.lat,
                lon: w.lon,
            })
            .collect(),
        bounding_box: trip.bounding_box.as_ref().and_then(|b| box_corners(b).ok()),
    }
}

/// The trip's bounding box: 1 km beyond its outermost waypoints, once it has enough of them.
fn box_for(waypoints: &[Waypoint]) -> Option<BoundingBox> {
    if waypoints.len() < trips::MIN_WAYPOINTS {
        return None;
    }
    trips::enclosing_square(waypoints, trips::BOX_MARGIN_M)
}

/// Keeps a drawn bounding box fitted to the waypoints after they change (left as is while there
/// are none, so it comes back when waypoints are added again).
fn refit_box(trip: &mut Trip) {
    if trip.bounding_box.is_some() {
        if let Some(b) = trips::enclosing_square(&trip.waypoints, trips::BOX_MARGIN_M) {
            trip.bounding_box = Some(b);
        }
    }
}

/// Whether the draft differs from its saved version (or, for a new trip, has any content).
fn has_unsaved_changes(trips: &[Trip], draft: &Trip) -> bool {
    match trips.iter().find(|t| t.id == draft.id) {
        Some(saved) => saved != draft,
        None => !draft.waypoints.is_empty() || draft.bounding_box.is_some(),
    }
}

#[component]
pub fn TripData() -> Element {
    let store = use_context::<TripStore>();
    let map = use_context::<MapContext>();
    let mut trips = store.trips;
    let mut draft = store.draft;
    let server_error = store.server_error;
    let mut dialog_open = store.dialog_open;
    let mut click_handler = map.click_handler;
    let mut crosshair = map.crosshair;
    let mut status = map.status;

    let mut mode = use_signal(|| ClickMode::Off);
    let mut notice = use_signal(|| None::<Notice>);
    let mut fly_after_draw = use_signal(|| false);

    let on_map_click = use_callback(move |wp: Waypoint| {
        let current = *mode.peek();
        if current == ClickMode::Off || !*dialog_open.peek() || draft.peek().is_none() {
            return;
        }
        draft.with_mut(|d| {
            if let Some(trip) = d {
                trip.waypoints.push(wp);
                refit_box(trip);
            }
        });
    });

    use_effect(move || click_handler.set(Some(on_map_click)));
    use_effect(move || crosshair.set(dialog_open() && mode() != ClickMode::Off));
    use_effect(move || storage::save_draft(draft.read().as_ref()));
    use_effect(move || {
        let overlay = draft.read().as_ref().map(overlay_for).unwrap_or_default();
        if let Err(e) = cesium::set_trip_overlay(&overlay) {
            status.set(Some(format!("Could not draw the trip: {e}")));
        }
        if *fly_after_draw.peek() {
            fly_after_draw.set(false);
            cesium::fly_to_trip_overlay();
        }
    });
    use_drop(move || {
        click_handler.set(None);
        crosshair.set(false);
        let _ = cesium::set_trip_overlay(&TripOverlay::default());
    });

    let confirm_discard = move || match draft.peek().as_ref() {
        Some(d) if has_unsaved_changes(&trips.peek(), d) => {
            confirm(&format!("Discard unsaved changes to \"{}\"?", d.name))
        }
        _ => true,
    };

    let new_trip = move |_| {
        if !confirm_discard() {
            return;
        }
        let name = format!("Trip {}", trips.peek().len() + 1);
        draft.set(Some(Trip::new(new_trip_id(), name)));
        mode.set(ClickMode::Waypoints);
        notice.set(None);
    };

    let mut edit_trip = move |id: String| {
        if !confirm_discard() {
            return;
        }
        let Some(trip) = trips.peek().iter().find(|t| t.id == id).cloned() else {
            return;
        };
        draft.set(Some(trip));
        mode.set(ClickMode::Off);
        notice.set(None);
        fly_after_draw.set(true);
    };

    let delete_trip = move |id: String| async move {
        let Some(name) = trips
            .peek()
            .iter()
            .find(|t| t.id == id)
            .map(|t| t.name.clone())
        else {
            return;
        };
        if !confirm(&format!("Delete trip \"{name}\"?")) {
            return;
        }
        if let Err(e) = api::delete_trip(&id).await {
            notice.set(Notice::error(format!("\"{name}\" not deleted: {e}")));
            return;
        }
        trips.with_mut(|list| list.retain(|t| t.id != id));
        if draft.peek().as_ref().is_some_and(|d| d.id == id) {
            draft.set(None);
            mode.set(ClickMode::Off);
        }
        notice.set(Notice::info(format!("Deleted \"{name}\"")));
    };

    let save_trip = move |_| async move {
        let Some(edited) = draft.peek().clone() else {
            return;
        };
        let mut trip = edited.clone();
        trip.name = trip.name.trim().to_string();
        if let Err(e) = trip.validate() {
            notice.set(Notice::error(e));
            return;
        }
        trip.updated_at = now_iso();
        let exists = trips.peek().iter().any(|t| t.id == trip.id);
        let result = if exists {
            api::update_trip(&trip).await
        } else {
            api::create_trip(&trip).await
        };
        if let Err(e) = result {
            notice.set(Notice::error(format!("Not saved: {e}")));
            return;
        }
        trips.with_mut(|list| match list.iter_mut().find(|t| t.id == trip.id) {
            Some(existing) => *existing = trip.clone(),
            None => list.push(trip.clone()),
        });
        notice.set(Notice::info(format!(
            "Saved \"{}\" to {DATA_FILE}",
            trip.name
        )));
        // Edits made while the request was in flight stay in the draft, unsaved.
        if draft.peek().as_ref() == Some(&edited) {
            draft.set(Some(trip));
            mode.set(ClickMode::Off);
        }
    };

    let close_editor = move |_| {
        if confirm_discard() {
            draft.set(None);
            mode.set(ClickMode::Off);
            notice.set(None);
        }
    };

    let toggle_box = move |_| {
        draft.with_mut(|d| {
            if let Some(t) = d {
                t.bounding_box = match t.bounding_box {
                    Some(_) => None,
                    None => box_for(&t.waypoints),
                };
            }
        });
    };

    if !dialog_open() {
        return rsx! {};
    }

    let saved = trips();
    let current = draft();
    let editing_id = current.as_ref().map(|t| t.id.clone());

    rsx! {
        section { class: "panel dialog", role: "dialog", aria_label: "Trip data",
            div { class: "dialog-header",
                h2 { "Trip data" }
                button {
                    class: "icon",
                    title: "Close",
                    aria_label: "Close trip dialog",
                    onclick: move |_| {
                        mode.set(ClickMode::Off);
                        dialog_open.set(false);
                    },
                    "×"
                }
            }

            div { class: "section",
                div { class: "section-title",
                    span { "Saved trips" }
                    span { class: "muted", title: "Trips file on the server", "{DATA_FILE}" }
                }
                if let Some(e) = server_error() {
                    div { class: "notice error",
                        "{e}. Showing this browser's copy. "
                        button { onclick: move |_| store.reload(), "Retry" }
                    }
                }
                if saved.is_empty() {
                    p { class: "muted", "No saved trips yet." }
                }
                ul { class: "trip-list",
                    for trip in saved {
                        li {
                            key: "{trip.id}",
                            class: if editing_id.as_deref() == Some(trip.id.as_str()) { "selected" },
                            span { class: "trip-name", "{trip.name}" }
                            span { class: "muted", "{trip.waypoints.len()} pts" }
                            button {
                                onclick: {
                                    let id = trip.id.clone();
                                    move |_| edit_trip(id.clone())
                                },
                                "Edit"
                            }
                            button {
                                class: "danger",
                                onclick: {
                                    let id = trip.id.clone();
                                    move |_| delete_trip(id.clone())
                                },
                                "Delete"
                            }
                        }
                    }
                }
            }

            div { class: "section",
                match current {
                    None => rsx! {
                        button { class: "primary", onclick: new_trip, "New trip" }
                    },
                    Some(trip) => rsx! {
                        TripEditor {
                            trip,
                            mode: mode(),
                            on_name: move |name: String| draft.with_mut(|d| {
                                if let Some(t) = d {
                                    t.name = name;
                                }
                            }),
                            on_toggle_record: move |_| {
                                let next = if mode() == ClickMode::Waypoints {
                                    ClickMode::Off
                                } else {
                                    ClickMode::Waypoints
                                };
                                mode.set(next);
                            },
                            on_remove_waypoint: move |i: usize| draft.with_mut(|d| {
                                if let Some(t) = d {
                                    if i < t.waypoints.len() {
                                        t.waypoints.remove(i);
                                        refit_box(t);
                                    }
                                }
                            }),
                            on_clear_waypoints: move |_| draft.with_mut(|d| {
                                if let Some(t) = d {
                                    t.waypoints.clear();
                                    t.bounding_box = None;
                                }
                            }),
                            on_toggle_box: toggle_box,
                            on_save: save_trip,
                            on_close: close_editor,
                        }
                    },
                }
            }

            if let Some(n) = notice() {
                div {
                    class: if n.error { "notice error" } else { "notice" },
                    role: "status",
                    "{n.text}"
                }
            }
        }
    }
}

#[component]
fn TripEditor(
    trip: Trip,
    mode: ClickMode,
    on_name: EventHandler<String>,
    on_toggle_record: EventHandler<()>,
    on_remove_waypoint: EventHandler<usize>,
    on_clear_waypoints: EventHandler<()>,
    on_toggle_box: EventHandler<()>,
    on_save: EventHandler<()>,
    on_close: EventHandler<()>,
) -> Element {
    let recording = mode == ClickMode::Waypoints;
    let count = trip.waypoints.len();
    let can_save = count >= trips::MIN_WAYPOINTS;
    let box_error = trip
        .bounding_box
        .as_ref()
        .and_then(|b| box_corners(b).err());

    rsx! {
        label { class: "field",
            span { "Trip name" }
            input {
                r#type: "text",
                value: "{trip.name}",
                oninput: move |e| on_name.call(e.value()),
            }
        }

        div { class: "section-title",
            span { "Waypoints" }
            span { class: "muted", "{count}" }
        }
        div { class: "row",
            button {
                class: if recording { "record active" } else { "record" },
                aria_pressed: recording,
                onclick: move |_| on_toggle_record.call(()),
                if recording { "Stop recording" } else { "Record waypoints" }
            }
            button { disabled: count == 0, onclick: move |_| on_clear_waypoints.call(()), "Clear" }
        }
        if recording {
            p { class: "hint", "Click the map to add waypoints." }
        }
        ol { class: "waypoints",
            for (i, w) in trip.waypoints.iter().enumerate() {
                li { key: "{i}",
                    span { class: "wp-index", "{i + 1}" }
                    span { {coords::format_lat(w.lat)} }
                    span { {coords::format_lon(w.lon)} }
                    span { class: "muted", {coords::format_height(w.elevation_m)} }
                    button {
                        class: "icon",
                        title: "Remove waypoint",
                        aria_label: "Remove waypoint {i + 1}",
                        onclick: move |_| on_remove_waypoint.call(i),
                        "×"
                    }
                }
            }
        }
        if !can_save {
            p { class: "muted", "A trip needs at least {trips::MIN_WAYPOINTS} waypoints." }
        }

        div { class: "section-title",
            span { "Bounding box" }
        }
        div { class: "row",
            button {
                class: if trip.bounding_box.is_some() { "active" },
                aria_pressed: trip.bounding_box.is_some(),
                disabled: trip.bounding_box.is_none() && !can_save,
                title: "Square extending 1 km beyond the outermost waypoints",
                onclick: move |_| on_toggle_box.call(()),
                "Draw bounding box"
            }
        }
        if let Some(b) = trip.bounding_box {
            p { class: "muted",
                "{b.side_m / 1000.0:.2} km square, centered on {coords::format_lat(b.center_lat)}, {coords::format_lon(b.center_lon)}"
            }
        }
        if let Some(e) = box_error {
            div { class: "error", "{e}" }
        }

        div { class: "row actions",
            button {
                class: "primary",
                disabled: !can_save,
                onclick: move |_| on_save.call(()),
                "Save trip"
            }
            button { onclick: move |_| on_close.call(()), "Close editor" }
        }
    }
}
