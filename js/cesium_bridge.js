// Thin bridge between the Dioxus (WASM) app and the global CesiumJS build loaded in index.html.

const ARCGIS_ELEVATION_URL =
  "https://elevation3d.arcgis.com/arcgis/rest/services/WorldElevation3D/Terrain3D/ImageServer";

// Initial and "home" view: the continental United States.
const HOME_RECTANGLE = [-125.0, 24.0, -66.5, 49.5];

const MIN_SURFACE_HEIGHT_M = -500;
const MAX_SURFACE_HEIGHT_M = 9000;

let viewer = null;
let buildingTileset = null;
let marker = null;
let tripSource = null;
let tripPositions = [];
let overlayVersion = 0;

// Largest plausible difference between Cesium terrain heights and heights above sea level (the
// geoid separation is under 110 m everywhere).
const MAX_GEOID_OFFSET_M = 150;

function cesium() {
  const C = window.Cesium;
  if (!C) {
    throw new Error("CesiumJS failed to load");
  }
  return C;
}

export function destroyViewer() {
  if (viewer && !viewer.isDestroyed()) viewer.destroy();
  viewer = null;
  buildingTileset = null;
  marker = null;
  tripSource = null;
  tripPositions = [];
  overlayVersion++;
}

export async function initViewer(containerId, ionToken, onHover, onStatus, onClick) {
  const C = cesium();
  destroyViewer();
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

  C.Camera.DEFAULT_VIEW_RECTANGLE = C.Rectangle.fromDegrees(...HOME_RECTANGLE);
  C.Camera.DEFAULT_VIEW_FACTOR = 0;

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
  handler.setInputAction((e) => {
    const s = samplePosition(C, e.position);
    if (s) onClick(s.lat, s.lon, s.surface);
  }, C.ScreenSpaceEventType.LEFT_CLICK);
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

function isOverTiles(C, windowPos) {
  const scene = viewer.scene;
  const isTile = (p) => p && (p instanceof C.Cesium3DTileFeature || p.primitive === buildingTileset);
  const top = scene.pick(windowPos);
  if (isTile(top)) return true;
  // Markers, routes and bounding boxes are drawn over the tiles; look beneath them.
  if (top && top.id instanceof C.Entity) return scene.drillPick(windowPos, 8).some(isTile);
  return false;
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
    const surface = isOverTiles(C, windowPos) && scene.pickPosition(windowPos);
    if (surface) {
      const c = C.Cartographic.fromCartesian(surface);
      // The depth buffer is unreliable while tiles stream in; reject points far outside Earth's surface range.
      if (c && Number.isFinite(c.height) && c.height > MIN_SURFACE_HEIGHT_M && c.height < MAX_SURFACE_HEIGHT_M) {
        surfaceCarto = c;
      }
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

// Planned paths use heights above sea level; Cesium terrain may use heights above the WGS84
// ellipsoid. Returns the median difference at the path vertices, or 0 if terrain is unavailable.
async function terrainOffset(C, vertices) {
  try {
    const cartos = vertices.map((p) => C.Cartographic.fromDegrees(p.lon, p.lat));
    const sampled = await C.sampleTerrainMostDetailed(viewer.terrainProvider, cartos);
    const diffs = sampled
      .map((c, i) => c.height - vertices[i].ground_m)
      .filter(Number.isFinite)
      .sort((a, b) => a - b);
    const median = diffs.length ? diffs[Math.floor(diffs.length / 2)] : 0;
    return Math.abs(median) <= MAX_GEOID_OFFSET_M ? median : 0;
  } catch {
    return 0;
  }
}

function addPaths(C, entities, paths, offset) {
  for (const path of paths) {
    entities.add({
      polyline: {
        positions: path.map((p) => C.Cartesian3.fromDegrees(p.lon, p.lat, p.height_m + offset)),
        width: 6,
        material: new C.PolylineGlowMaterialProperty({ glowPower: 0.25, color: C.Color.ORANGE }),
      },
    });
    for (const p of path) {
      entities.add({
        polyline: {
          positions: C.Cartesian3.fromDegreesArrayHeights([
            p.lon, p.lat, p.ground_m + offset,
            p.lon, p.lat, p.height_m + offset,
          ]),
          width: 1,
          material: C.Color.ORANGE.withAlpha(0.7),
        },
      });
    }
  }
}

// overlay: { waypoints: [{lat, lon}], bounding_box: [{lat, lon} x4] | null,
//            paths: [[{lat, lon, ground_m, height_m}]] }
export function setTripOverlay(json) {
  if (!viewer) return;
  const version = ++overlayVersion;
  const C = cesium();
  const overlay = JSON.parse(json);
  if (!tripSource) {
    tripSource = new C.CustomDataSource("trip");
    viewer.dataSources.add(tripSource);
  }
  const entities = tripSource.entities;
  entities.suspendEvents();
  entities.removeAll();

  const box = overlay.bounding_box;
  if (box) {
    const ring = box.map((p) => C.Cartesian3.fromDegrees(p.lon, p.lat));
    entities.add({
      polygon: {
        hierarchy: ring,
        material: C.Color.YELLOW.withAlpha(0.12),
        classificationType: C.ClassificationType.BOTH,
      },
    });
    entities.add({
      polyline: {
        positions: [...ring, ring[0]],
        width: 3,
        material: C.Color.YELLOW,
        clampToGround: true,
      },
    });
  }

  const points = overlay.waypoints.map((p) => C.Cartesian3.fromDegrees(p.lon, p.lat));
  tripPositions = [...points, ...(box ? box.map((p) => C.Cartesian3.fromDegrees(p.lon, p.lat)) : [])];
  if (points.length >= 2) {
    entities.add({
      polyline: {
        positions: points,
        width: 4,
        material: new C.PolylineOutlineMaterialProperty({
          color: C.Color.DEEPSKYBLUE,
          outlineColor: C.Color.WHITE,
          outlineWidth: 1,
        }),
        clampToGround: true,
      },
    });
  }
  points.forEach((position, i) => {
    entities.add({
      position,
      point: {
        pixelSize: 12,
        color: C.Color.DEEPSKYBLUE,
        outlineColor: C.Color.WHITE,
        outlineWidth: 2,
        heightReference: C.HeightReference.CLAMP_TO_GROUND,
        disableDepthTestDistance: Number.POSITIVE_INFINITY,
      },
      label: {
        text: String(i + 1),
        font: "bold 14px sans-serif",
        fillColor: C.Color.WHITE,
        outlineColor: C.Color.BLACK,
        outlineWidth: 3,
        style: C.LabelStyle.FILL_AND_OUTLINE,
        pixelOffset: new C.Cartesian2(0, -18),
        heightReference: C.HeightReference.CLAMP_TO_GROUND,
        disableDepthTestDistance: Number.POSITIVE_INFINITY,
      },
    });
  });
  entities.resumeEvents();

  const paths = overlay.paths || [];
  if (paths.length) {
    terrainOffset(C, paths.flat()).then((offset) => {
      if (version !== overlayVersion || !viewer) return;
      addPaths(C, entities, paths, offset);
    });
  }
}

export function flyToTripOverlay() {
  if (!viewer || tripPositions.length === 0) return;
  const C = cesium();
  const sphere = C.BoundingSphere.fromPoints(tripPositions);
  // The overlay is clamped to the ground, so lift the sphere onto the loaded terrain.
  const center = C.Cartographic.fromCartesian(sphere.center);
  center.height = viewer.scene.globe.getHeight(center) ?? 0;
  const target = new C.BoundingSphere(C.Cartographic.toCartesian(center), sphere.radius);
  viewer.camera.flyToBoundingSphere(target, {
    offset: new C.HeadingPitchRange(0, C.Math.toRadians(-50), Math.max(sphere.radius * 3, 1500)),
    duration: 2,
  });
}
