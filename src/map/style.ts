import type { StyleSpecification, LayerSpecification, ExpressionSpecification } from "maplibre-gl";

const streets = { source: "world", "source-layer": "transportation" };
const level = ["coalesce", ["get", "class"], ""] as ExpressionSpecification;
const path = ["in", level, ["literal", ["path", "track", "pedestrian", "cycleway", "footway", "steps"]]] as ExpressionSpecification;
const railway = ["in", level, ["literal", ["rail", "transit"]]] as ExpressionSpecification;
const ground: ExpressionSpecification = ["!", ["in", level, ["literal", ["ferry", "aerialway", "pier"]]]];
const roadWidth: ExpressionSpecification = ["match", level,
  ["motorway", "trunk"], 11, ["primary", "secondary"], 8, ["tertiary", "minor"], 6, "service", 3.6, 5];
const width = (margin: number): ExpressionSpecification => ["interpolate", ["exponential", 2], ["zoom"],
  10, 0.9, 14, ["*", 0.31, ["+", roadWidth, margin]], 20, ["*", 19.5, ["+", roadWidth, margin]]];
const label = ["coalesce", ["get", "name:latin"], ["get", "name"]] as ExpressionSpecification;
const font = ["Noto Sans Regular"];
const halo = { "text-color": "#343e42", "text-halo-color": "#ffffffdc", "text-halo-width": 1.7 };

const surfaces = ["hard", "road", "walk", "island"];
export const surveyLayers = surfaces.map(kind => `survey-${kind}`);
export const labels = ["street-label", "town", "water-label"];
export const buildings = ["shadow", "blocks", "roofs"];

function survey(kind: string, color: string): LayerSpecification {
  return { id: `survey-${kind}`, type: "fill", source: "survey", "source-layer": kind,
    paint: { "fill-color": color, "fill-antialias": false } };
}

const dem = { type: "raster-dem" as const, encoding: "terrarium" as const, tileSize: 512, maxzoom: 15,
  tiles: ["https://tiles.mapterhorn.com/{z}/{x}/{y}.webp"],
  attribution: '<a href="https://mapterhorn.com/attribution">© Mapterhorn</a>' };

export function landscape(): StyleSpecification {
  return {
    version: 8,
    glyphs: "https://tiles.openfreemap.org/fonts/{fontstack}/{range}.pbf",
    light: { anchor: "map", position: [1.4, 235, 42], intensity: 0.52, color: "#fff4df" },
    sky: { "sky-color": "#7bb8e8", "horizon-color": "#eff7f8", "fog-color": "#d6e5ee",
      "sky-horizon-blend": 0.65, "horizon-fog-blend": 0.45, "fog-ground-blend": 0.82 },
    sources: {
      world: { type: "vector", url: "https://tiles.openfreemap.org/planet" },
      elevation: dem,
      // Hillshading needs its own tile lifecycle while terrain is active.
      relief: { ...dem, maxzoom: 12 },
      survey: { type: "vector", minzoom: 14, maxzoom: 14, tiles: ["surfaces://tile/{z}/{x}/{y}"],
        attribution: '<a href="https://www4.ti.ch/dfe/de/ucr/prodotti-servizi/reperibilita-dati-mu">© MU Cantone Ticino</a>' },
      aerial: { type: "raster", tileSize: 256, maxzoom: 19,
        tiles: ["ortho://tile/{z}/{x}/{y}"],
        attribution: "SWISSIMAGE, swissBUILDINGS3D © swisstopo | Esri, Vantor, Earthstar Geographics, GIS User Community" },
    },
    terrain: { source: "elevation", exaggeration: 1 },
    layers: [
      { id: "base", type: "background", paint: { "background-color": "#d4d9b3" } },
      { id: "land", type: "fill", source: "world", "source-layer": "landuse",
        paint: { "fill-color": ["match", level, ["residential", "commercial", "retail", "industrial"], "#e6dfce",
          "cemetery", "#adc28b", ["wood", "forest"], "#779970", ["farmland", "farm"], "#cfd699", "#d7dbbb"] } },
      { id: "cover", type: "fill", source: "world", "source-layer": "landcover",
        paint: { "fill-color": ["match", level, "wood", "#719568", "grass", "#adc989", "sand", "#e5d4ad",
          "rock", "#c7c4b6", "ice", "#edf5fa", "#9bb684"] } },
      { id: "parks", type: "fill", source: "world", "source-layer": "park",
        paint: { "fill-color": "#a2c586", "fill-opacity": 0.55 } },
      { id: "relief", type: "hillshade", source: "relief", maxzoom: 16,
        paint: { "hillshade-shadow-color": "#394446", "hillshade-highlight-color": "#fff4dd",
          "hillshade-exaggeration": ["interpolate", ["linear"], ["zoom"], 13, 0.42, 16, 0] } },
      { id: "water", type: "fill", source: "world", "source-layer": "water", paint: { "fill-color": "#5ba9c1" } },
      { id: "streams", type: "line", source: "world", "source-layer": "waterway",
        paint: { "line-color": "#5ba9c1", "line-width": ["interpolate", ["exponential", 2], ["zoom"], 12, 1, 18, 14] } },
      { id: "paths", type: "line", ...streets, filter: path, paint: { "line-color": "#efe9d9",
        "line-width": ["interpolate", ["exponential", 2], ["zoom"], 13, 0.5, 19, 18] } },
      { id: "rails", type: "line", ...streets, filter: railway,
        paint: { "line-color": "#978e82", "line-width": 2, "line-dasharray": [3, 1] } },
      ...["pavement", "streets"].map((id, i): LayerSpecification => ({
        id, type: "line", ...streets, filter: ["all", ground, ["!", path], ["!", railway], ["!=", ["get", "brunnel"], "tunnel"]],
        layout: { "line-join": "round", "line-cap": "round" },
        paint: { "line-color": i ? "#939a9b" : "#f8f0df", "line-width": width(i ? 0 : 2.4) },
      })),
      survey("hard", "#d2cec1"), survey("road", "#939a9b"), survey("walk", "#f6eedb"), survey("island", "#efdfb9"),
      { id: "lines", type: "line", ...streets, minzoom: 16, filter: ["all",
        ["in", level, ["literal", ["motorway", "trunk", "primary", "secondary", "tertiary"]]],
        ["!=", ["get", "brunnel"], "tunnel"]],
        paint: { "line-color": "#fcf7ea", "line-width": ["interpolate", ["linear"], ["zoom"], 16, 0.7, 20, 3],
          "line-dasharray": [6, 5] } },
      { id: "photo", type: "raster", source: "aerial", paint: { "raster-contrast": 0.08, "raster-saturation": 0.13 } },
      { id: "shadow", type: "fill", source: "world", "source-layer": "building", minzoom: 14,
        paint: { "fill-color": "#353f4d", "fill-opacity": 0.22,
          "fill-translate": ["interpolate", ["exponential", 2], ["zoom"], 14, ["literal", [1, -1]], 19, ["literal", [43, -38]]] } },
      { id: "blocks", type: "fill-extrusion", source: "world", "source-layer": "building", minzoom: 14,
        filter: ["!=", ["get", "hide_3d"], true],
        paint: { "fill-extrusion-color": "#fff5df", "fill-extrusion-height": ["coalesce", ["get", "render_height"], 9],
          "fill-extrusion-base": ["coalesce", ["get", "render_min_height"], 0] } },
      { id: "roofs", type: "fill-extrusion", source: "world", "source-layer": "building", minzoom: 14,
        filter: ["!=", ["get", "hide_3d"], true],
        paint: { "fill-extrusion-color": ["step", ["coalesce", ["get", "render_height"], 9],
          "#c49a86", 8, "#b48069", 11, "#c3927e", 14, "#ab7560", 17, "#c4b5a6", 20, "#b2ac9e"],
          "fill-extrusion-height": ["+", ["coalesce", ["get", "render_height"], 9], 0.45],
          "fill-extrusion-base": ["coalesce", ["get", "render_height"], 9] } },
      { id: "street-label", type: "symbol", source: "world", "source-layer": "transportation_name", filter: ground, minzoom: 14,
        layout: { "symbol-placement": "line", "text-field": label, "text-font": font, "text-size": 12, "symbol-spacing": 350 },
        paint: halo },
      { id: "water-label", type: "symbol", source: "world", "source-layer": "water_name",
        layout: { "text-field": label, "text-font": font, "text-size": 14, "text-letter-spacing": 0.12 },
        paint: { ...halo, "text-color": "#175873" } },
      { id: "town", type: "symbol", source: "world", "source-layer": "place", maxzoom: 16,
        layout: { "text-field": label, "text-font": ["Noto Sans Bold"], "text-size": ["match", level, "city", 21, "town", 17, 13] },
        paint: halo },
    ],
  };
}
