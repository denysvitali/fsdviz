/** Where the map's tiles are: `?maps=` if it is safe, else beside the page. */
export function storeUrl(wanted: string | null, page: string) {
  const url = new URL(wanted || "./maps/", page);
  if (url.origin !== new URL(page).origin && url.protocol !== "https:") throw Error("?maps= takes an https address or one on this site");
  if (url.username || url.password || url.search || url.hash) throw Error("?maps= takes a plain address");
  return url.href;
}
