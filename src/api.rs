//! Client for the trips server (`server/`), which keeps every trip in one JSON file.

use crate::drone::{Catalog, DesignRequest, DesignSummary};
use crate::planning::{FlightPlan, WeatherSummary};
use crate::trips::{self, Trip};
use gloo_net::http::{Request, RequestBuilder, Response};
use serde::de::DeserializeOwned;

const TRIPS_URL: &str = "/api/trips";

fn trip_url(id: &str) -> String {
    format!("{TRIPS_URL}/{}", js_sys::encode_uri_component(id))
}

async fn send(request: RequestBuilder, body: Option<&Trip>) -> Result<Response, String> {
    let request = match body {
        Some(trip) => request.json(trip),
        None => request.build(),
    }
    .map_err(|e| e.to_string())?;
    let response = request
        .send()
        .await
        .map_err(|_| "Trips server is not reachable".to_string())?;
    if response.ok() {
        return Ok(response);
    }
    let detail = response.text().await.unwrap_or_default();
    Err(if detail.is_empty() {
        format!("Trips server error {}", response.status())
    } else {
        detail
    })
}

pub async fn list_trips() -> Result<Vec<Trip>, String> {
    let text = send(Request::get(TRIPS_URL), None)
        .await?
        .text()
        .await
        .map_err(|e| e.to_string())?;
    trips::from_json(&text)
}

pub async fn create_trip(trip: &Trip) -> Result<(), String> {
    send(Request::post(TRIPS_URL), Some(trip)).await.map(drop)
}

pub async fn update_trip(trip: &Trip) -> Result<(), String> {
    send(Request::put(&trip_url(&trip.id)), Some(trip))
        .await
        .map(drop)
}

pub async fn delete_trip(id: &str) -> Result<(), String> {
    send(Request::delete(&trip_url(id)), None).await.map(drop)
}

async fn parse<T: DeserializeOwned>(response: Response) -> Result<T, String> {
    let text = response.text().await.map_err(|e| e.to_string())?;
    serde_json::from_str(&text).map_err(|e| format!("Unexpected server response: {e}"))
}

fn weather_url(id: &str) -> String {
    format!("{}/weather", trip_url(id))
}

/// The weather stored for a saved trip, if any has been downloaded.
pub async fn get_weather(id: &str) -> Result<Option<WeatherSummary>, String> {
    match send(Request::get(&weather_url(id)), None).await {
        Ok(response) => parse(response).await.map(Some),
        Err(e) if e.starts_with("No weather") => Ok(None),
        Err(e) => Err(e),
    }
}

/// Downloads the RRFS forecast and terrain for a saved trip's bounding box.
pub async fn download_weather(id: &str) -> Result<WeatherSummary, String> {
    parse(send(Request::post(&weather_url(id)), None).await?).await
}

/// Plans every leg of a saved trip with its stored weather, departing now.
pub async fn plan_flight(id: &str) -> Result<FlightPlan, String> {
    parse(send(Request::post(&format!("{}/plan", trip_url(id))), None).await?).await
}

/// The parts catalog (read-only; its CSV files are edited on the server).
pub async fn get_catalog() -> Result<Catalog, String> {
    parse(send(Request::get("/api/catalog"), None).await?).await
}

fn design_url(id: &str) -> String {
    format!("{}/design", trip_url(id))
}

/// Download link for one of a trip's design CSV files.
pub fn design_file_url(id: &str, file: &str) -> String {
    format!("{}/{file}", design_url(id))
}

/// The drone designed for a saved trip, if any.
pub async fn get_design(id: &str) -> Result<Option<DesignSummary>, String> {
    match send(Request::get(&design_url(id)), None).await {
        Ok(response) => parse(response).await.map(Some),
        Err(e) if e.starts_with("No drone") => Ok(None),
        Err(e) => Err(e),
    }
}

/// Designs the cheapest drone, from the catalog, that flies a trip's planned path with `cargo_kg`.
pub async fn design_drone(id: &str, cargo_kg: f64) -> Result<DesignSummary, String> {
    let request = Request::post(&design_url(id))
        .json(&DesignRequest { cargo_kg })
        .map_err(|e| e.to_string())?;
    let response = request
        .send()
        .await
        .map_err(|_| "Trips server is not reachable".to_string())?;
    if !response.ok() {
        return Err(response.text().await.unwrap_or_default());
    }
    parse(response).await
}
