//! "Trip data" page: a dialog that records waypoints from map clicks, edits trips and their
//! bounding boxes, and saves them to a local JSON file.

use crate::cesium::{self, TripOverlay};
use crate::coords::{self, LatLon};
use crate::trips::{self, BoundingBox, Trip, Waypoint};
use crate::{file_io, storage, MapContext};
use dioxus::prelude::*;

const DEFAULT_FILE_NAME: &str = "trips.json";
const DEFAULT_BOX_SIDE_M: &str = "500";

/// Trip state kept by the shell so it survives page navigation.
#[derive(Clone, Copy)]
pub struct TripStore {
    pub trips: Signal<Vec<Trip>>,
    /// The trip being created or edited, if any.
    pub draft: Signal<Option<Trip>>,
    /// Name of the linked JSON file, once one has been opened or saved.
    pub file_name: Signal<Option<String>>,
    pub dialog_open: Signal<bool>,
}

impl TripStore {
    pub fn provide() -> Self {
        use_context_provider(|| TripStore {
            trips: Signal::new(storage::load_trips()),
            draft: Signal::new(storage::load_draft()),
            file_name: Signal::new(None),
            dialog_open: Signal::new(true),
        })
    }
}

#[derive(Clone, Copy, PartialEq)]
enum ClickMode {
    Off,
    Waypoints,
    BoxCenter,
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

fn parse_side(text: &str) -> Result<f64, String> {
    match text.trim().parse::<f64>() {
        Ok(side) if side.is_finite() && side > 0.0 => Ok(side),
        _ => Err("Bounding box side must be a positive number of meters".into()),
    }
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
    let mut file_name = store.file_name;
    let mut dialog_open = store.dialog_open;
    let mut click_handler = map.click_handler;
    let mut crosshair = map.crosshair;
    let mut status = map.status;

    let mut mode = use_signal(|| ClickMode::Off);
    let mut box_side = use_signal(|| {
        draft
            .peek()
            .as_ref()
            .and_then(|t| t.bounding_box)
            .map(|b| b.side_m.to_string())
            .unwrap_or_else(|| DEFAULT_BOX_SIDE_M.into())
    });
    let mut notice = use_signal(|| None::<Notice>);
    let mut fly_after_draw = use_signal(|| false);

    let on_map_click = use_callback(move |wp: Waypoint| {
        let current = *mode.peek();
        if current == ClickMode::Off || !*dialog_open.peek() || draft.peek().is_none() {
            return;
        }
        draft.with_mut(|d| {
            let Some(trip) = d else { return };
            match current {
                ClickMode::Waypoints => trip.waypoints.push(wp),
                ClickMode::BoxCenter => {
                    let side_m = parse_side(&box_side.peek()).unwrap_or(500.0);
                    trip.bounding_box = Some(BoundingBox {
                        center_lat: wp.lat,
                        center_lon: wp.lon,
                        side_m,
                    });
                }
                ClickMode::Off => {}
            }
        });
        if current == ClickMode::BoxCenter {
            mode.set(ClickMode::Off);
        }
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

    let write_file = move |save_as: bool| async move {
        let text = trips::to_json(&trips.peek());
        let suggested = file_name
            .peek()
            .clone()
            .unwrap_or_else(|| DEFAULT_FILE_NAME.into());
        match file_io::save_text_file(&suggested, &text, save_as).await {
            Ok(Some(name)) => {
                notice.set(Notice::info(format!("Saved {name}")));
                file_name.set(Some(name));
            }
            Ok(None) if storage::load_trips() == *trips.peek() => notice.set(Notice::info(
                "File not saved; trips are kept in this browser",
            )),
            Ok(None) => notice.set(Notice::error(
                "File not saved and browser autosave failed: changes will be lost on reload",
            )),
            Err(e) => notice.set(Notice::error(format!("Could not save file: {e}"))),
        }
    };

    // Returns false (and shows why) if the trips could not be kept in the browser.
    let mut persist = move || match storage::save_trips(&trips.peek()) {
        Ok(()) => true,
        Err(e) => {
            notice.set(Notice::error(format!("Trips not autosaved: {e}")));
            false
        }
    };

    let new_trip = move |_| {
        if !confirm_discard() {
            return;
        }
        let name = format!("Trip {}", trips.peek().len() + 1);
        draft.set(Some(Trip::new(new_trip_id(), name)));
        box_side.set(DEFAULT_BOX_SIDE_M.into());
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
        box_side.set(
            trip.bounding_box
                .map(|b| b.side_m.to_string())
                .unwrap_or_else(|| DEFAULT_BOX_SIDE_M.into()),
        );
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
        trips.with_mut(|list| list.retain(|t| t.id != id));
        if draft.peek().as_ref().is_some_and(|d| d.id == id) {
            draft.set(None);
            mode.set(ClickMode::Off);
        }
        if persist() {
            notice.set(Notice::info(format!("Deleted \"{name}\"")));
        }
        if file_name.peek().is_some() {
            write_file(false).await;
        }
    };

    let save_trip = move |_| async move {
        let Some(mut trip) = draft.peek().clone() else {
            return;
        };
        trip.name = trip.name.trim().to_string();
        if let Err(e) = trip.validate() {
            notice.set(Notice::error(e));
            return;
        }
        trip.updated_at = now_iso();
        trips.with_mut(|list| match list.iter_mut().find(|t| t.id == trip.id) {
            Some(existing) => *existing = trip.clone(),
            None => list.push(trip.clone()),
        });
        draft.set(Some(trip));
        mode.set(ClickMode::Off);
        persist();
        write_file(false).await;
    };

    let close_editor = move |_| {
        if confirm_discard() {
            draft.set(None);
            mode.set(ClickMode::Off);
            notice.set(None);
        }
    };

    let open_file = move |_| async move {
        match file_io::open_text_file().await {
            Ok(Some(file)) => match trips::from_json(&file.text) {
                Ok(loaded) => {
                    let replace = trips.peek().is_empty()
                        || confirm(&format!(
                            "Replace the {} trips in the app with the {} trips in {}?",
                            trips.peek().len(),
                            loaded.len(),
                            file.name
                        ));
                    if !replace || !confirm_discard() {
                        return;
                    }
                    file_io::use_opened_file();
                    let count = loaded.len();
                    trips.set(loaded);
                    draft.set(None);
                    mode.set(ClickMode::Off);
                    if persist() {
                        notice.set(Notice::info(format!(
                            "Loaded {count} trips from {}",
                            file.name
                        )));
                    }
                    file_name.set(Some(file.name));
                }
                Err(e) => notice.set(Notice::error(format!("{}: {e}", file.name))),
            },
            Ok(None) => {}
            Err(e) => notice.set(Notice::error(format!("Could not open file: {e}"))),
        }
    };

    let on_side_input = move |evt: FormEvent| {
        let text = evt.value();
        if let Ok(side_m) = parse_side(&text) {
            draft.with_mut(|d| {
                if let Some(b) = d.as_mut().and_then(|t| t.bounding_box.as_mut()) {
                    b.side_m = side_m;
                }
            });
        }
        box_side.set(text);
    };

    let add_box = move |_| {
        let side_m = match parse_side(&box_side.peek()) {
            Ok(side) => side,
            Err(e) => {
                notice.set(Notice::error(e));
                return;
            }
        };
        let center = draft
            .peek()
            .as_ref()
            .and_then(|t| trips::centroid(&t.waypoints));
        match center {
            Some(c) => draft.with_mut(|d| {
                if let Some(t) = d {
                    t.bounding_box = Some(BoundingBox {
                        center_lat: c.lat,
                        center_lon: c.lon,
                        side_m,
                    });
                }
            }),
            None => mode.set(ClickMode::BoxCenter),
        }
    };

    let center_on_waypoints = move |_| {
        let center = draft
            .peek()
            .as_ref()
            .and_then(|t| trips::centroid(&t.waypoints));
        if let Some(c) = center {
            draft.with_mut(|d| {
                if let Some(b) = d.as_mut().and_then(|t| t.bounding_box.as_mut()) {
                    b.center_lat = c.lat;
                    b.center_lon = c.lon;
                }
            });
        }
    };

    if !dialog_open() {
        return rsx! {};
    }

    let saved = trips();
    let current = draft();
    let editing_id = current.as_ref().map(|t| t.id.clone());
    let file_label = file_name().unwrap_or_else(|| "No file linked".into());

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
                    span { class: "muted", title: "Linked JSON file", "{file_label}" }
                }
                div { class: "row",
                    button { onclick: open_file, "Open file…" }
                    button { onclick: move |_| write_file(true), "Save as…" }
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
                            box_side: box_side(),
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
                                    }
                                }
                            }),
                            on_clear_waypoints: move |_| draft.with_mut(|d| {
                                if let Some(t) = d {
                                    t.waypoints.clear();
                                }
                            }),
                            on_side_input,
                            on_add_box: add_box,
                            on_remove_box: move |_| {
                                if mode() == ClickMode::BoxCenter {
                                    mode.set(ClickMode::Off);
                                }
                                draft.with_mut(|d| {
                                    if let Some(t) = d {
                                        t.bounding_box = None;
                                    }
                                });
                            },
                            on_pick_center: move |_| mode.set(ClickMode::BoxCenter),
                            on_center_on_waypoints: center_on_waypoints,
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
    box_side: String,
    on_name: EventHandler<String>,
    on_toggle_record: EventHandler<()>,
    on_remove_waypoint: EventHandler<usize>,
    on_clear_waypoints: EventHandler<()>,
    on_side_input: EventHandler<FormEvent>,
    on_add_box: EventHandler<()>,
    on_remove_box: EventHandler<()>,
    on_pick_center: EventHandler<()>,
    on_center_on_waypoints: EventHandler<()>,
    on_save: EventHandler<()>,
    on_close: EventHandler<()>,
) -> Element {
    let recording = mode == ClickMode::Waypoints;
    let count = trip.waypoints.len();
    let can_save = count >= trips::MIN_WAYPOINTS;
    let side_error = parse_side(&box_side).err();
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
            label { class: "inline",
                span { "Side (m)" }
                input {
                    r#type: "number",
                    min: "1",
                    step: "any",
                    class: if side_error.is_some() { "invalid" },
                    value: "{box_side}",
                    oninput: move |e| on_side_input.call(e),
                }
            }
            if trip.bounding_box.is_some() {
                button { onclick: move |_| on_remove_box.call(()), "Remove box" }
            } else {
                button {
                    disabled: side_error.is_some(),
                    onclick: move |_| on_add_box.call(()),
                    "Add box"
                }
            }
        }
        if let Some(b) = trip.bounding_box {
            p { class: "muted",
                "Centered on {coords::format_lat(b.center_lat)}, {coords::format_lon(b.center_lon)}"
            }
            div { class: "row",
                button {
                    class: if mode == ClickMode::BoxCenter { "active" },
                    onclick: move |_| on_pick_center.call(()),
                    "Pick center on map"
                }
                button {
                    disabled: count == 0,
                    onclick: move |_| on_center_on_waypoints.call(()),
                    "Center on waypoints"
                }
            }
        }
        if mode == ClickMode::BoxCenter {
            p { class: "hint", "Click the map to place the box center." }
        }
        if let Some(e) = side_error.clone().or(box_error) {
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
