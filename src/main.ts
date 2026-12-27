// Free navigation doesn't need the replay engine, decoders or car models.
const params = new URLSearchParams(location.search);
const page = params.has("map") && !params.has("url") ? import("./map/explore") : import("./replay");
page.catch((error) => {
  const root = document.getElementById("root")!;
  root.textContent = `Could not open viewer · ${error} `;
  const back = document.createElement("a");
  back.href = "./";
  back.textContent = "Back to FSD Replay";
  root.append(back);
});
