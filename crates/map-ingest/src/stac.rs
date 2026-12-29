//! Keep the selected flights in the region lock. A runner can drop the large
//! aerial photos and still rebuild them from the same verified sheets without
//! asking the catalogue for every square kilometre again.
use crate::Error;
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

type Cell = (i64, i64);
/// Year, download URL and SHA-256 of a whole sheet.
pub type Flight = (String, String, String);
pub type Flights = BTreeMap<Cell, Flight>;
/// The query includes both the collection and its exact bounding box.
pub type Catalogue = BTreeMap<String, Vec<(Cell, Flight)>>;

fn latest(sheets: &mut Flights, cell: Cell, flight: Flight) {
    if sheets.get(&cell).is_none_or(|f| f.0 < flight.0) { sheets.insert(cell, flight); }
}

pub fn collect(
    catalogue: &mut Catalogue, url: String, sheets: &mut Flights,
    load: impl Fn(&str) -> Result<Value, Error>, parse: impl Fn(&Value) -> Option<(Cell, Flight)>,
) -> Result<(), Error> {
    if let Some(found) = catalogue.get(&url) {
        for (cell, flight) in found { latest(sheets, *cell, flight.clone()); }
        return Ok(());
    }
    let mut found = Flights::new();
    let mut seen = BTreeSet::new();
    let mut next = Some(url.clone());
    while let Some(link) = next {
        if !seen.insert(link.clone()) { return Err(Error(format!("{link}: repeated catalogue page"))); }
        let page = load(&link)?;
        let items = page["features"].as_array().ok_or_else(|| Error(format!("{link}: unexpected content")))?;
        for (cell, flight) in items.iter().filter_map(&parse) { latest(&mut found, cell, flight); }
        next = page["links"].as_array().and_then(|l| l.iter().find(|l| l["rel"] == "next")).and_then(|l| l["href"].as_str()).map(Into::into);
    }
    // A failed or empty query must be retried, including for optional scans.
    if !found.is_empty() {
        catalogue.insert(url, found.iter().map(|(c, f)| (*c, f.clone())).collect());
        for (cell, flight) in found { latest(sheets, cell, flight); }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cache::Lock;
    use serde_json::json;

    fn parse(v: &Value) -> Option<(Cell, Flight)> {
        Some(((v[0].as_i64()?, 0), (v[1].as_str()?.into(), "sheet".into(), "checksum".into())))
    }

    #[test]
    fn lock_restores_complete_queries_and_only_those() {
        let mut lock: Lock = serde_json::from_value(json!({"config":"a","sources":[],"files":{},"missing":[]})).unwrap();
        let mut sheets = Flights::new();
        let first = json!({"features":[[1,"2021"]],"links":[{"rel":"next","href":"second"}]});
        let down = |_: &str| Err(Error("offline".into()));
        let partial = |s: &str| if s == "first" { Ok(first.clone()) } else { down(s) };
        assert!(collect(&mut lock.catalogue, "first".into(), &mut sheets, partial, parse).is_err());
        assert!(sheets.is_empty() && lock.catalogue.is_empty());
        let all = |s: &str| if s == "first" { Ok(first.clone()) } else { Ok(json!({"features":[[1,"2024"],[2,"2020"]]})) };
        collect(&mut lock.catalogue, "first".into(), &mut sheets, all, parse).unwrap();
        assert_eq!(sheets[&(1, 0)].0, "2024");
        let mut saved: Lock = serde_json::from_slice(&serde_json::to_vec(&lock).unwrap()).unwrap();
        let mut restored = Flights::new();
        collect(&mut saved.catalogue, "first".into(), &mut restored, down, parse).unwrap();
        assert_eq!(restored, sheets);
        assert!(collect(&mut saved.catalogue, "other".into(), &mut restored, down, parse).is_err());
    }
}
