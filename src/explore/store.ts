const defaultConfigured = () => (import.meta.env ? import.meta.env.VITE_MAPS_URL || "" : "");

/** Where the map's tiles are: `?maps=` if it is safe, else `VITE_MAPS_URL`, else beside the page. */
export function storeUrl(wanted: string | null, page: string, configured = defaultConfigured()) {
  const url = new URL(wanted || configured || "./maps/", page);
  if (url.origin !== new URL(page).origin && url.protocol !== "https:") throw Error("?maps= takes an https address or one on this site");
  if (url.username || url.password || url.search || url.hash) throw Error("?maps= takes a plain address");
  return url.href;
}
