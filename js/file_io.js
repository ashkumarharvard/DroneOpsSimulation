// Opens and saves a local JSON file. Uses the File System Access API when available (Chrome, Edge),
// so repeated saves write to the same file; otherwise falls back to upload/download.

const PICKER_TYPES = [{ description: "Trip data (JSON)", accept: { "application/json": [".json"] } }];

let fileHandle = null;
let openedHandle = null;

function isAbort(e) {
  return e && e.name === "AbortError";
}

// Returns the saved file's name, or null if the user cancelled.
export async function saveTextFile(suggestedName, text, saveAs) {
  if (window.showSaveFilePicker) {
    try {
      if (!fileHandle || saveAs) {
        fileHandle = await window.showSaveFilePicker({ suggestedName, types: PICKER_TYPES });
      }
      const writable = await fileHandle.createWritable();
      await writable.write(text);
      await writable.close();
      return fileHandle.name;
    } catch (e) {
      if (isAbort(e)) return null;
      throw e;
    }
  }
  const url = URL.createObjectURL(new Blob([text], { type: "application/json" }));
  const a = document.createElement("a");
  a.href = url;
  a.download = suggestedName;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
  return suggestedName;
}

// Makes the most recently opened file the save target, once its contents have been accepted.
export function useOpenedFile() {
  if (openedHandle) fileHandle = openedHandle;
  openedHandle = null;
}

// Returns { name, text }, or null if the user cancelled.
export async function openTextFile() {
  if (window.showOpenFilePicker) {
    try {
      const [handle] = await window.showOpenFilePicker({ types: PICKER_TYPES });
      const file = await handle.getFile();
      openedHandle = handle;
      return { name: file.name, text: await file.text() };
    } catch (e) {
      if (isAbort(e)) return null;
      throw e;
    }
  }
  return new Promise((resolve, reject) => {
    const input = document.createElement("input");
    input.type = "file";
    input.accept = ".json,application/json";
    input.addEventListener("change", async () => {
      const file = input.files && input.files[0];
      if (!file) return resolve(null);
      try {
        resolve({ name: file.name, text: await file.text() });
      } catch (e) {
        reject(e);
      }
    });
    input.addEventListener("cancel", () => resolve(null));
    input.click();
  });
}
