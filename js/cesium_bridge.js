// Thin bridge between the Dioxus (WASM) app and the global CesiumJS build loaded in index.html.

const ARCGIS_ELEVATION_URL =
  "https://elevation3d.arcgis.com/arcgis/rest/services/WorldElevation3D/Terrain3D/ImageServer";

let viewer = null;
let buildingTileset = null;
let marker = null;

function cesium() {
  const C = window.Cesium;
  if (!C) {
    throw new Error("CesiumJS failed to load");
  }
  return C;
}

export async function initViewer(containerId, ionToken, onHover, onStatus) {
  const C = cesium();
  const hasIon = ionToken.length > 0;
  if (hasIon) {
    C.Ion.defaultAccessToken = ionToken;
  }

  const terrain = hasIon
    ? C.Terrain.fromWorldTerrain({ requestVertexNormals: true, requestWaterMask: true })
    : new C.Terrain(C.ArcGISTiledElevationTerrainProvider.fromUrl(ARCGIS_ELEVATION_URL));
  const baseLayer = hasIon
    ? C.ImageryLayer.fromWorldImagery()
    : C.ImageryLayer.fromProviderAsync(
        C.ArcGisMapServerImageryProvider.fromBasemapType(C.ArcGisBaseMapType.SATELLITE),
      );

  terrain.errorEvent.addEventListener((e) => onStatus(`Terrain error: ${e}`));

  viewer = new C.Viewer(containerId, {
    terrain,
    baseLayer,
    animation: false,
    timeline: false,
    geocoder: false,
    baseLayerPicker: false,
    sceneModePicker: false,
    navigationHelpButton: false,
    fullscreenButton: false,
    infoBox: false,
    selectionIndicator: false,
  });
  const scene = viewer.scene;
  scene.globe.depthTestAgainstTerrain = true;

  // The cursor position is re-sampled when it moves, when the camera moves and while tiles stream in.
  let cursor = null;
  let dirty = false;
  let lastKey = "";
  const markDirty = () => {
    if (cursor) dirty = true;
  };
  const handler = new C.ScreenSpaceEventHandler(scene.canvas);
  handler.setInputAction((m) => {
    cursor = C.Cartesian2.clone(m.endPosition);
    dirty = true;
  }, C.ScreenSpaceEventType.MOUSE_MOVE);
  scene.canvas.addEventListener("mouseleave", () => {
    cursor = null;
    dirty = false;
    lastKey = "";
    onHover(NaN, NaN, NaN, NaN);
  });
  viewer.camera.changed.addEventListener(markDirty);
  viewer.camera.moveEnd.addEventListener(markDirty);
  scene.globe.tileLoadProgressEvent.addEventListener(markDirty);

  // Sample at most once per rendered frame so picking reads a fresh depth buffer and never floods the WASM side.
  scene.postRender.addEventListener(() => {
    if (!dirty || !cursor) return;
    dirty = false;
    const s = samplePosition(C, cursor);
    const key = s ? `${s.lat.toFixed(6)},${s.lon.toFixed(6)},${s.surface.toFixed(1)},${s.ground.toFixed(1)}` : "";
    if (key === lastKey) return;
    lastKey = key;
    if (s) onHover(s.lat, s.lon, s.surface, s.ground);
    else onHover(NaN, NaN, NaN, NaN);
  });

  return hasIon;
}

function samplePosition(C, windowPos) {
  const scene = viewer.scene;
  let groundCarto = null;
  if (scene.globe.show) {
    const ray = viewer.camera.getPickRay(windowPos);
    const ground = ray && scene.globe.pick(ray, scene);
    if (ground) groundCarto = C.Cartographic.fromCartesian(ground);
  }

  // Use the depth buffer only when the cursor is over 3D tiles; it is imprecise for distant terrain.
  let surfaceCarto = null;
  if (buildingTileset && scene.pickPositionSupported) {
    const picked = scene.pick(windowPos);
    const onTiles = picked && (picked instanceof C.Cesium3DTileFeature || picked.primitive === buildingTileset);
    const surface = onTiles && scene.pickPosition(windowPos);
    if (surface) {
      const c = C.Cartographic.fromCartesian(surface);
      if (c && Number.isFinite(c.height)) surfaceCarto = c;
    }
  }

  const carto = surfaceCarto ?? groundCarto;
  if (!carto) return null;
  // Over 3D tiles the camera ray hits terrain behind the roof, so read the terrain directly beneath it.
  const ground = surfaceCarto
    ? scene.globe.show
      ? scene.globe.getHeight(surfaceCarto)
      : undefined
    : groundCarto?.height;
  return {
    lat: C.Math.toDegrees(carto.latitude),
    lon: C.Math.toDegrees(carto.longitude),
    surface: carto.height,
    ground: ground ?? NaN,
  };
}

export async function flyTo(lat, lon, rangeM) {
  const C = cesium();
  if (!viewer) return;
  const carto = C.Cartographic.fromDegrees(lon, lat);
  // Start the flight quickly: use already-loaded terrain, refined by a detailed sample if it arrives in time.
  let height = viewer.scene.globe.getHeight(carto) ?? 0;
  try {
    const sampled = await Promise.race([
      C.sampleTerrainMostDetailed(viewer.terrainProvider, [carto]).then(([c]) => c),
      new Promise((resolve) => setTimeout(resolve, 1500)),
    ]);
    if (sampled && Number.isFinite(sampled.height)) height = sampled.height;
  } catch (_) {
    // Some terrain providers cannot be sampled; keep the loaded-tile height.
  }
  const target = C.Cartesian3.fromDegrees(lon, lat, height);

  if (marker) viewer.entities.remove(marker);
  marker = viewer.entities.add({
    position: target,
    point: {
      pixelSize: 10,
      color: C.Color.ORANGE,
      outlineColor: C.Color.WHITE,
      outlineWidth: 2,
      heightReference: C.HeightReference.CLAMP_TO_GROUND,
      disableDepthTestDistance: Number.POSITIVE_INFINITY,
    },
  });

  viewer.camera.flyToBoundingSphere(new C.BoundingSphere(target, 0), {
    offset: new C.HeadingPitchRange(0, C.Math.toRadians(-35), rangeM),
    duration: 2.5,
  });
}

// source: "osm" (Cesium OSM Buildings), "google" (Google Photorealistic 3D Tiles) or "none".
export async function setBuildingSource(source) {
  const C = cesium();
  if (!viewer) return;
  const scene = viewer.scene;
  if (buildingTileset) {
    scene.primitives.remove(buildingTileset);
    buildingTileset = null;
  }
  scene.globe.show = true;
  if (source === "osm") {
    buildingTileset = scene.primitives.add(await C.createOsmBuildingsAsync());
  } else if (source === "google") {
    buildingTileset = scene.primitives.add(
      await C.createGooglePhotorealistic3DTileset({ onlyUsingWithGoogleGeocoder: true }),
    );
    // Photorealistic tiles already contain terrain and imagery.
    scene.globe.show = false;
  }
}
