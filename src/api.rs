//! Client for the trips server (`server/`), which keeps every trip in one JSON file.

use crate::trips::{self, Trip};
use gloo_net::http::{Request, RequestBuilder, Response};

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
