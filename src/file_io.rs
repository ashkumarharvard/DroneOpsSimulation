//! Bindings for `js/file_io.js`.

use crate::cesium::js_error;
use wasm_bindgen::prelude::*;

#[wasm_bindgen(module = "/js/file_io.js")]
extern "C" {
    #[wasm_bindgen(js_name = saveTextFile, catch)]
    async fn save_text_file_js(
        suggested_name: &str,
        text: &str,
        save_as: bool,
    ) -> Result<JsValue, JsValue>;

    #[wasm_bindgen(js_name = openTextFile, catch)]
    async fn open_text_file_js() -> Result<JsValue, JsValue>;

    /// Makes the file last returned by `open_text_file` the target of later saves.
    #[wasm_bindgen(js_name = useOpenedFile)]
    pub fn use_opened_file();
}

pub struct OpenedFile {
    pub name: String,
    pub text: String,
}

/// Saves `text`, reusing the last opened/saved file unless `save_as`. Returns `None` if cancelled.
pub async fn save_text_file(
    suggested_name: &str,
    text: &str,
    save_as: bool,
) -> Result<Option<String>, String> {
    let result = save_text_file_js(suggested_name, text, save_as)
        .await
        .map_err(js_error)?;
    Ok(result.as_string())
}

/// Lets the user pick a file and reads it. Returns `None` if cancelled.
pub async fn open_text_file() -> Result<Option<OpenedFile>, String> {
    let result = open_text_file_js().await.map_err(js_error)?;
    if result.is_null() || result.is_undefined() {
        return Ok(None);
    }
    let field = |key: &str| {
        js_sys::Reflect::get(&result, &JsValue::from_str(key))
            .ok()
            .and_then(|v| v.as_string())
            .unwrap_or_default()
    };
    Ok(Some(OpenedFile {
        name: field("name"),
        text: field("text"),
    }))
}
