//! "Drone" page: designs the cheapest quadcopter, from the off-the-shelf parts catalog, that can
//! fly a trip's planned path, and links its rotor-speed schedule.

use crate::api;
use crate::drone::{Catalog, DesignRow, DesignSummary, Parts, Requirements};
use crate::trip_page::TripStore;
use crate::trips::Trip;
use dioxus::prelude::*;

const CATALOG_DIR: &str = "catalog/";

fn usd(v: f64) -> String {
    format!("${v:.2}")
}

fn opt(v: Option<f64>, digits: usize) -> String {
    v.map_or("–".into(), |v| format!("{v:.digits$}"))
}

/// Trips that can be planned (they have a bounding box).
fn plannable(trips: &[Trip]) -> Vec<Trip> {
    trips
        .iter()
        .filter(|t| t.bounding_box.is_some())
        .cloned()
        .collect()
}

/// Cargo in kilograms from the input, if it is a valid amount.
fn parse_cargo(text: &str) -> Option<f64> {
    let kg: f64 = text.trim().parse().ok()?;
    (kg.is_finite() && (0.0..=50.0).contains(&kg)).then_some(kg)
}

fn percent(p: Option<f64>) -> String {
    p.map_or("–".into(), |p| format!("{:.0}%", 100.0 * p))
}

fn catalog_text(c: &Catalog) -> String {
    format!(
        "{} frames, {} motors, {} ESCs, {} propellers, {} batteries, {} avionics items",
        c.frames.len(),
        c.motors.len(),
        c.escs.len(),
        c.propellers.len(),
        c.batteries.len(),
        c.avionics.len()
    )
}

#[component]
pub fn DronePage() -> Element {
    let store = use_context::<TripStore>();
    let trips = plannable(&store.trips.read());
    let mut selected = use_signal(|| None::<String>);
    let id = selected()
        .filter(|s| trips.iter().any(|t| &t.id == s))
        .or_else(|| trips.first().map(|t| t.id.clone()));
    let catalog = use_resource(api::get_catalog);

    rsx! {
        div { class: "panel dialog drone",
            div { class: "dialog-header",
                h2 { "Drone design" }
            }
            p { class: "muted",
                "Finds the cheapest quadcopter, built from off-the-shelf parts, that flies a trip's planned path."
            }
            match &*catalog.read() {
                None => rsx! { p { class: "muted", "Loading the parts catalog…" } },
                Some(Err(e)) => rsx! { div { class: "error", "Parts catalog: {e}" } },
                Some(Ok(c)) => rsx! {
                    p { class: "muted", title: "Edit the CSV files in {CATALOG_DIR} on the server; the app only reads them",
                        "Catalog ({CATALOG_DIR}*.csv, read-only): {catalog_text(c)}."
                    }
                },
            }
            if trips.is_empty() {
                p { class: "muted", "Save a trip with a bounding box on the Trip data page first." }
            } else {
                div { class: "field",
                    label { r#for: "design-trip", "Trip" }
                    select {
                        id: "design-trip",
                        value: id.clone().unwrap_or_default(),
                        onchange: move |e| selected.set(Some(e.value())),
                        for t in trips.iter() {
                            option { key: "{t.id}", value: "{t.id}", "{t.name}" }
                        }
                    }
                }
                if let Some(id) = id.clone() {
                    DesignPanel { key: "{id}", id }
                }
            }
        }
    }
}

#[component]
fn DesignPanel(id: String) -> Element {
    let mut busy = use_signal(|| false);
    let mut error = use_signal(|| None::<String>);
    let mut cargo_text = use_signal(|| "0".to_string());
    let cargo = parse_cargo(&cargo_text());
    let mut design = use_resource(use_reactive!(
        |id| async move { api::get_design(&id).await }
    ));

    let run = {
        let id = id.clone();
        move |_| {
            let id = id.clone();
            async move {
                let Some(cargo_kg) = cargo else { return };
                busy.set(true);
                error.set(None);
                let result = api::design_drone(&id, cargo_kg).await;
                busy.set(false);
                match result {
                    Ok(_) => design.restart(),
                    Err(e) => error.set(Some(e)),
                }
            }
        }
    };

    let state = design.read().clone();
    rsx! {
        div { class: "row actions",
            label { class: "inline", r#for: "cargo",
                "Cargo (kg)"
                input {
                    id: "cargo",
                    r#type: "number",
                    min: "0",
                    max: "50",
                    step: "0.1",
                    class: if cargo.is_none() { "invalid" },
                    value: "{cargo_text}",
                    oninput: move |e| cargo_text.set(e.value()),
                }
            }
            button {
                class: "primary",
                disabled: busy() || cargo.is_none(),
                title: "Evaluate every combination of catalog parts on the trip's planned path",
                onclick: run,
                "Design drone"
            }
        }
        if busy() {
            p { class: "hint", role: "status", "Searching part combinations (genetic algorithm), then flying the best through random gusts…" }
        }
        if let Some(e) = error() {
            div { class: "error", "{e}" }
        }
        match state {
            None => rsx! { p { class: "muted", "Checking for a design…" } },
            Some(Err(e)) => rsx! { div { class: "error", "{e}" } },
            Some(Ok(None)) => rsx! {
                p { class: "muted", "No drone designed for this trip yet. Plan its path on the Trip data page, then design." }
            },
            Some(Ok(Some(s))) => rsx! { DesignView { id: id.clone(), summary: s } },
        }
    }
}

#[component]
fn DesignView(id: String, summary: DesignSummary) -> Element {
    let s = summary;
    rsx! {
        p { class: "muted",
            "Designed {s.created} for {s.cargo_kg} kg of cargo. The genetic algorithm evaluated "
            "{s.evaluated} of {s.configurations} combinations in {s.generations} generations; "
            "{s.feasible} fly the mission. The cheapest are flown {s.trials} times through random "
            "gusts and must complete {percent(Some(s.required_success))} of them."
        }
        RequirementsView { r: s.requirements }
        match (s.best.clone(), s.parts.clone()) {
            (Some(best), Some(parts)) => rsx! {
                BestDesign { best, parts }
                DownloadLinks { id: id.clone(), rotor_speeds: true }
                if !s.alternatives.is_empty() {
                    Alternatives { rows: s.alternatives.clone() }
                }
            },
            _ => rsx! {
                div { class: "error", "No combination of catalog parts can fly this mission." }
                DownloadLinks { id: id.clone(), rotor_speeds: false }
            },
        }
        Failures { failures: s.failures.clone() }
    }
}

#[component]
fn RequirementsView(r: Requirements) -> Element {
    rsx! {
        div { class: "section-title", span { "Mission demands" } }
        table { class: "plan",
            tbody {
                tr { td { "Flight time" } td { "{r.duration_s / 60.0:.1} min" } }
                tr { td { title: "Airspeed plus forecast gust or 3σ Dryden turbulence", "Wind + gust to hold" } td { "{r.gust_ms:.1} m/s" } }
                tr { td { title: "3σ Dryden vertical turbulence", "Vertical gust" } td { "{r.vertical_gust_ms:.1} m/s" } }
                tr { td { "Thinnest air" } td { "{r.min_air_density:.3} kg/m³" } }
            }
        }
    }
}

#[component]
fn BestDesign(best: DesignRow, parts: Parts) -> Element {
    let rows = [
        (
            "Frame",
            format!(
                "{} ({}, {:.0} mm arms)",
                parts.frame.name, parts.frame.material, parts.frame.arm_length_mm
            ),
        ),
        (
            "Motors ×4",
            format!("{} ({:.0} KV)", parts.motor.name, parts.motor.kv_rpm_per_v),
        ),
        (
            "ESCs ×4",
            format!("{} ({:.0} A)", parts.esc.name, parts.esc.max_current_a),
        ),
        (
            "Propellers ×4",
            format!("{} ({})", parts.propeller.name, parts.propeller.material),
        ),
        ("Battery", parts.battery.name.clone()),
    ];
    rsx! {
        div { class: "section-title",
            span { "Cheapest design" }
            span { "{usd(best.cost_usd)}" }
        }
        table { class: "plan parts",
            tbody {
                for (part, name) in rows {
                    tr { key: "{part}", td { "{part}" } td { "{name}" } }
                }
            }
        }
        table { class: "plan",
            tbody {
                tr { td { "Takeoff mass (with cargo)" } td { "{best.mass_kg:.3} kg" } }
                tr { td { title: "Share of Monte Carlo flights through random gusts that complete the mission", "Mission success" } td { {percent(best.success_probability)} } }
                tr { td { "Cargo capacity on this mission" } td { "{opt(best.max_cargo_kg, 2)} kg" } }
                tr { td { "Thrust-to-weight" } td { {opt(best.thrust_to_weight, 2)} } }
                tr { td { "Hover speed" } td { "{opt(best.hover_rpm, 0)} rpm" } }
                tr { td { "Highest rotor speed" } td { "{opt(best.max_rpm, 0)} rpm" } }
                tr { td { "Peak motor current" } td { "{opt(best.peak_motor_current_a, 1)} A" } }
                tr { td { "Energy used / usable" } td { "{opt(best.energy_wh, 1)} / {opt(best.usable_energy_wh, 1)} Wh" } }
                tr { td { "Gust tolerance" } td { "{opt(best.gust_tolerance_ms, 1)} m/s" } }
                tr { td { "Vertical gust tolerance" } td { "{opt(best.vertical_gust_tolerance_ms, 1)} m/s" } }
            }
        }
    }
}

#[component]
fn DownloadLinks(id: String, rotor_speeds: bool) -> Element {
    rsx! {
        div { class: "row downloads",
            a { href: api::design_file_url(&id, "configurations.csv"), download: "", "All configurations (CSV)" }
            if rotor_speeds {
                a { href: api::design_file_url(&id, "rotor_speeds.csv"), download: "", "Rotor speeds over the mission (CSV)" }
            }
        }
    }
}

#[component]
fn Alternatives(rows: Vec<DesignRow>) -> Element {
    rsx! {
        div { class: "section-title", span { "Next cheapest" } }
        table { class: "plan",
            thead {
                tr { th { "Cost" } th { "Motor" } th { "Prop" } th { "Battery" } th { title: "Cargo capacity, kg", "Cargo" } }
            }
            tbody {
                for (k, r) in rows.iter().enumerate() {
                    tr { key: "{k}",
                        td { {usd(r.cost_usd)} }
                        td { "{r.motor}" }
                        td { "{r.propeller}" }
                        td { "{r.battery}" }
                        td { {opt(r.max_cargo_kg, 1)} }
                    }
                }
            }
        }
    }
}

#[component]
fn Failures(failures: Vec<(String, usize)>) -> Element {
    if failures.is_empty() {
        return rsx! {};
    }
    rsx! {
        div { class: "section-title", span { "Why the others fail" } }
        table { class: "plan",
            tbody {
                for (reason, n) in failures.iter() {
                    tr { key: "{reason}", td { "{reason}" } td { "{n}" } }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_optional_values() {
        assert_eq!(opt(Some(1.234), 1), "1.2");
        assert_eq!(opt(None, 1), "–");
        assert_eq!(usd(612.5), "$612.50");
    }

    #[test]
    fn cargo_must_be_a_sensible_weight() {
        assert_eq!(parse_cargo(" 1.5 "), Some(1.5));
        assert_eq!(parse_cargo("0"), Some(0.0));
        assert_eq!(parse_cargo("-1"), None);
        assert_eq!(parse_cargo("80"), None);
        assert_eq!(parse_cargo("heavy"), None);
        assert_eq!(percent(Some(0.955)), "96%");
    }

    #[test]
    fn only_trips_with_a_box_can_be_designed_for() {
        let mut with_box = Trip::new("b".into(), "Boxed".into());
        with_box.bounding_box = Some(crate::trips::BoundingBox {
            center_lat: 40.0,
            center_lon: -105.0,
            side_m: 3000.0,
        });
        let trips = [Trip::new("a".into(), "Open".into()), with_box.clone()];
        assert_eq!(plannable(&trips), vec![with_box]);
    }
}
