mod api;
mod cesium;
mod coords;
mod drone;
mod drone_page;
mod planning;
mod storage;
mod trip_page;
mod trips;

use cesium::{BuildingSource, HoverSample};
use dioxus::prelude::*;
use futures_util::StreamExt;
use trip_page::{TripData, TripStore};
use trips::Waypoint;

const MAIN_CSS: Asset = asset!("/assets/main.css");

/// Cesium ion access token, read at build time. Without it the app falls back to token-free sources.
const ION_TOKEN: &str = match option_env!("CESIUM_ION_TOKEN") {
    Some(token) => token,
    None => "",
};

const CESIUM_CONTAINER_ID: &str = "cesium-container";
const FLY_TO_RANGE_M: f64 = 1500.0;
/// Below this difference the surface under the cursor is treated as bare terrain.
const BUILDING_HEIGHT_THRESHOLD_M: f64 = 2.0;

enum ViewerEvent {
    Hover(Option<HoverSample>),
    Status(String),
    Click(Waypoint),
}

#[derive(Routable, Clone, PartialEq, Debug)]
#[rustfmt::skip]
enum Route {
    #[layout(Shell)]
        #[route("/")]
        TripData {},
        #[route("/drone")]
        Drone {},
}

/// Map state shared between the shell and the pages.
#[derive(Clone, Copy)]
pub struct MapContext {
    /// Receives map clicks; set by the page that is currently listening.
    pub click_handler: Signal<Option<Callback<Waypoint>>>,
    /// Shows a crosshair cursor over the map while clicks are being recorded.
    pub crosshair: Signal<bool>,
    pub status: Signal<Option<String>>,
}

fn main() {
    dioxus::launch(App);
}

#[component]
fn App() -> Element {
    rsx! {
        document::Stylesheet { href: MAIN_CSS }
        Router::<Route> {}
    }
}

#[component]
fn Drone() -> Element {
    rsx! { drone_page::DronePage {} }
}

/// Layout shared by all pages: the globe, the top navigation bar and the hover readout.
#[component]
fn Shell() -> Element {
    let mut hover = use_signal(|| None::<HoverSample>);
    let mut status = use_signal(|| None::<String>);
    let mut ion_enabled = use_signal(|| false);
    let mut buildings = use_signal(|| BuildingSource::OsmBuildings);
    let mut query = use_signal(String::new);
    let mut query_error = use_signal(|| None::<String>);
    let click_handler = use_signal(|| None::<Callback<Waypoint>>);
    let crosshair = use_signal(|| false);
    use_context_provider(|| MapContext {
        click_handler,
        crosshair,
        status,
    });
    let mut trip_store = TripStore::provide();
    let route = use_route::<Route>();

    // Cesium callbacks arrive outside the Dioxus runtime, so they are funneled through a channel.
    let events = use_coroutine(move |mut rx: UnboundedReceiver<ViewerEvent>| async move {
        while let Some(event) = rx.next().await {
            match event {
                ViewerEvent::Hover(sample) => hover.set(sample),
                ViewerEvent::Status(message) => status.set(Some(message)),
                ViewerEvent::Click(waypoint) => {
                    let handler = *click_handler.peek();
                    if let Some(handler) = handler {
                        handler.call(waypoint);
                    }
                }
            }
        }
    });

    let init_viewer = move |_| async move {
        let hover_tx = events.tx();
        let status_tx = events.tx();
        let click_tx = events.tx();
        let result = cesium::init_viewer(
            CESIUM_CONTAINER_ID,
            ION_TOKEN,
            move |sample| {
                let _ = hover_tx.unbounded_send(ViewerEvent::Hover(sample));
            },
            move |message| {
                let _ = status_tx.unbounded_send(ViewerEvent::Status(message));
            },
            move |lat, lon, elevation_m| {
                let _ = click_tx.unbounded_send(ViewerEvent::Click(Waypoint {
                    lat,
                    lon,
                    elevation_m,
                }));
            },
        )
        .await;
        match result {
            Ok(true) => {
                ion_enabled.set(true);
                if let Err(e) = cesium::set_building_source(buildings()).await {
                    status.set(Some(format!("Could not load 3D buildings: {e}")));
                }
            }
            Ok(false) => {
                buildings.set(BuildingSource::None);
                status.set(Some(
                    "No Cesium ion token: using ArcGIS elevation and imagery, 3D buildings are off."
                        .into(),
                ));
            }
            Err(e) => status.set(Some(format!("Could not start the globe: {e}"))),
        }
    };

    let on_search = move |evt: FormEvent| async move {
        evt.prevent_default();
        match coords::parse_lat_lon(&query()) {
            Ok(target) => {
                query_error.set(None);
                if let Err(e) = cesium::fly_to(target.lat, target.lon, FLY_TO_RANGE_M).await {
                    status.set(Some(format!("Could not fly to location: {e}")));
                }
            }
            Err(e) => query_error.set(Some(e)),
        }
    };

    let on_buildings_change = move |evt: FormEvent| async move {
        let source = BuildingSource::from_id(&evt.value());
        buildings.set(source);
        status.set(None);
        if let Err(e) = cesium::set_building_source(source).await {
            status.set(Some(format!("Could not load {}: {e}", source.label())));
        }
    };

    let on_trip_page = matches!(route, Route::TripData {});

    rsx! {
        div { class: "app",
            div {
                id: CESIUM_CONTAINER_ID,
                class: if crosshair() { "crosshair" },
                onmounted: init_viewer,
            }
            header { class: "panel topbar",
                nav { class: "nav", aria_label: "Pages",
                    Link {
                        to: Route::TripData {},
                        class: "nav-link",
                        active_class: "active",
                        onclick: move |_| trip_store.dialog_open.set(true),
                        "Trip data"
                    }
                    Link { to: Route::Drone {}, class: "nav-link", active_class: "active", "Drone" }
                }
                if on_trip_page {
                    button {
                        class: if (trip_store.dialog_open)() { "toggle active" } else { "toggle" },
                        aria_pressed: (trip_store.dialog_open)(),
                        onclick: move |_| {
                            let open = (trip_store.dialog_open)();
                            trip_store.dialog_open.set(!open);
                        },
                        "Trip dialog"
                    }
                }
                div { class: "spacer" }
                form { onsubmit: on_search,
                    input {
                        r#type: "text",
                        class: if query_error().is_some() { "invalid" },
                        placeholder: "Lat, Lon  e.g. 40.7484, -73.9857",
                        aria_label: "Latitude and longitude",
                        value: "{query}",
                        oninput: move |evt| query.set(evt.value()),
                    }
                    button { r#type: "submit", "Go" }
                }
                select {
                    aria_label: "3D buildings",
                    disabled: !ion_enabled(),
                    onchange: on_buildings_change,
                    for source in BuildingSource::ALL {
                        option {
                            value: source.id(),
                            selected: buildings() == source,
                            {source.label()}
                        }
                    }
                }
                if let Some(error) = query_error() {
                    div { class: "error", "{error}" }
                }
            }
            Outlet::<Route> {}
            HoverReadout { sample: hover() }
            if let Some(message) = status() {
                div { class: "panel status", "{message}" }
            }
        }
    }
}

#[component]
fn HoverReadout(sample: Option<HoverSample>) -> Element {
    let Some(s) = sample else {
        return rsx! {
            div { class: "panel readout",
                span { class: "label", "Hover over the globe" }
            }
        };
    };
    let above_ground = s
        .ground
        .map(|ground| s.surface - ground)
        .filter(|h| *h > BUILDING_HEIGHT_THRESHOLD_M);
    rsx! {
        div { class: "panel readout",
            span { class: "label", "Lat" }
            span { {coords::format_lat(s.lat)} }
            span { class: "label", "Lon" }
            span { {coords::format_lon(s.lon)} }
            span { class: "label", "Elevation" }
            span { {coords::format_height(s.surface)} }
            if let (Some(ground), Some(height)) = (s.ground, above_ground) {
                span { class: "label", "Ground" }
                span { {coords::format_height(ground)} }
                span { class: "label", "Above ground" }
                span { {coords::format_height(height)} }
            }
        }
    }
}
