// Free navigation doesn't need the replay engine, decoders or a drive file.
const params = new URLSearchParams(location.search);
// Old welcome links open Explore too. A hash still names an aerial viewpoint.
if (params.has("map") && !location.hash && !["street", "pick", "url", "inspect"].some(key => params.has(key))) {
  params.delete("map");
  params.set("explore", "");
  history.replaceState(null, "", "?" + params.toString().replace("explore=", "explore"));
}
const page = params.has("explore") || params.has("inspect") ? import("./explore/main")
  : !params.has("map") || params.has("url") ? import("./replay")
  : params.get("street") ? import("./map/street/city")
  : params.has("street") ? import("./map/street/view") : import("./map/explore");
page.catch((error) => {
  const root = document.getElementById("root")!;
  root.textContent = `Could not open viewer · ${error} `;
  const back = document.createElement("a");
  back.href = "./";
  back.textContent = "Back to FSD Replay";
  root.append(back);
});
