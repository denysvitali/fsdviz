"""Regione Lombardia DBGT 2.0, aerial survey vectors licensed CC BY 4.0."""

import json

import requests

BASE = "https://www.cartografia.servizirl.it/arcgis5/rest/services/BaseMap/"
TRANSPORT = "DBGT_Strato01_Viabilità_mobilità_e_trasporti"
VEGETATION = "DBGT_Strato06_Vegetazione"


def features(city, dataset, layer, fields, source=None, *, heights=False):
    """Query a bounded ArcGIS layer in stable object order or read a saved export."""
    if source:
        yield from json.loads(source.read_bytes())["features"]
        return
    params = {
        "f": "geojson",
        "geometry": ",".join(f"{v:.8f}" for v in city.bounds(150)),
        "geometryType": "esriGeometryEnvelope",
        "spatialRel": "esriSpatialRelIntersects",
        "inSR": 4326,
        "outSR": 4326,
        "geometryPrecision": 8,
        "outFields": fields,
        "orderByFields": "OBJECTID",
        "resultRecordCount": 1000,
        "resultOffset": 0,
    }
    if heights:
        params["returnZ"] = "true"
    url = f"{BASE}{dataset}/MapServer/{layer}/query"
    with requests.Session() as session:
        while True:
            response = session.get(url, params=params, timeout=(15, 90))
            response.raise_for_status()
            page = response.json()
            if "features" not in page:
                raise ValueError(f"Invalid DBGT response for {dataset}/{layer}")
            yield from page["features"]
            if not page.get("exceededTransferLimit"):
                return
            if not page["features"]:
                raise ValueError(f"Incomplete DBGT page for {dataset}/{layer}")
            params["resultOffset"] += len(page["features"])
