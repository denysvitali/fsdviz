// Included only in a private review with --links. No tiles in the export.
// A click requests one view. Playback never sends a stream of locations.
export function project(lat, lon, zoom) {
  const rad = Math.PI / 180, n = 2 ** zoom;
  const x = (lon + 180) / 360 * n;
  const y = (1 - Math.asinh(Math.tan(lat * rad)) / Math.PI) / 2 * n;
  return { n, x, y, metres: 40075016.69 * Math.cos(lat * rad) / (n * 256) };
}

// A fixed zoom can show little more than the width of a lane near
// the poles. Keep a junction in view at every supported latitude.
export function detail(lat, wide) {
  const scale = Math.cos(lat * Math.PI / 180) / Math.SQRT1_2;
  return (wide ? 18 : 19) + Math.min(0, Math.round(Math.log2(scale)));
}

function compare(project, detail) {
  const dialog = document.querySelector("#satellite");
  const frame = dialog.querySelector("#still");
  const map = dialog.querySelector("#overhead");
  const caption = dialog.querySelector("#position");
  const zoom = dialog.querySelector("#wide");
  let point, revision = 0, closeZoom;
  async function tile(z, x, y) {
    const url = `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${z}/${y}/${x}`;
    const result = await fetch(url, { referrerPolicy: "no-referrer", credentials: "omit", signal: AbortSignal.timeout(10000) });
    if (!result.ok) return null;
    const blob = await result.blob();
    // The same successful "Map data not yet available" JPEG rejected
    // by Source::placeholder in the viewer. Check only this exact size.
    if (blob.size === 2521) {
      const hash = new DataView(await crypto.subtle.digest("SHA-256", await blob.arrayBuffer()));
      if (hash.getUint32(0) === 0x9eafd300 && hash.getUint32(4) === 0xd6139318) return null;
    }
    return createImageBitmap(blob);
  }
  async function draw(generation = ++revision, fallback = 0) {
    const [lat, lon, heading] = point;
    const ctx = map.getContext("2d");
    ctx.clearRect(0, 0, map.width, map.height);
    if (Math.abs(lat) > 85) {
      caption.textContent = "Outside satellite coverage";
      return;
    }
    caption.textContent = "Loading imagery…";
    const z = Math.min(detail(lat, zoom.checked), zoom.checked ? closeZoom - 1 : 19) - fallback;
    const { n, x, y, metres } = project(lat, lon, z);
    const tiles = document.createElement("canvas");
    tiles.width = tiles.height = 768;
    const mosaic = tiles.getContext("2d");
    const left = Math.floor(x) - 1, top = Math.floor(y) - 1;
    let missing = 0, centre = false;
    await Promise.all(Array.from({ length: 9 }, async (_, i) => {
      const u = i % 3, v = Math.floor(i / 3);
      const image = await tile(z, (left + u + n) % n, top + v).catch(() => null);
      if (!image) { missing++; return; }
      if (i === 4) centre = true;
      mosaic.drawImage(image, 256 * u, 256 * v, 256, 256);
      image.close();
    }));
    if (generation !== revision || !dialog.open) return;
    if (!centre) {
      if (fallback < 3 && navigator.onLine) return draw(generation, fallback + 1);
      caption.textContent = "No imagery at this position";
      return;
    }
    if (!zoom.checked) closeZoom = z;
    // 320 × 240, fix two thirds down. A 3 × 3 mosaic covers all four
    // corners at any heading, even with the fix on a tile boundary.
    ctx.save();
    ctx.translate(160, 160);
    ctx.rotate(-(heading ?? 0) * Math.PI / 180);
    ctx.drawImage(tiles, (left - x) * 256, (top - y) * 256);
    ctx.restore();
    ctx.strokeStyle = "white";
    ctx.lineWidth = 2;
    ctx.fillStyle = "#1876ea";
    ctx.beginPath();
    ctx.arc(160, 160, 4, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
    const distance = metres > 0.75 ? 100 : metres > 0.25 ? 25 : 10;
    const length = distance / metres;
    ctx.fillStyle = "#000a";
    ctx.fillRect(7, 208, length + 12, 25);
    ctx.fillStyle = "white";
    ctx.font = "11px system-ui";
    ctx.fillText(distance + " m", 13, 222);
    ctx.fillRect(13, 226, length, 2);
    caption.textContent = (heading == null ? "North up" : "Facing along the drive")
      + " · GPS fix in blue" + (fallback ? " · Lower resolution" : "") + (missing ? " · Some imagery unavailable" : "");
  }
  zoom.onchange = () => draw();
  dialog.onclose = () => { revision++; };
  document.addEventListener("click", async (event) => {
    const button = event.target.closest("[data-point]");
    if (!button) return;
    const card = button.closest("figure");
    const video = document.querySelector("video");
    video?.pause();
    const source = card ? card.querySelector("img") : video;
    const stamp = card ? card.querySelector("b") : document.querySelector("output");
    if (card && !source.naturalWidth) await source.decode().catch(() => {});
    if (dialog.open || (card ? !source.naturalWidth : video.readyState < 2 || video.seeking)) return;
    frame.width = source.naturalWidth || source.videoWidth;
    frame.height = source.naturalHeight || source.videoHeight;
    frame.getContext("2d").drawImage(source, 0, 0);
    dialog.querySelector("h2").textContent = stamp.textContent;
    point = button.dataset.point.split(",").map(Number);
    closeZoom = detail(point[0], false);
    dialog.showModal();
    draw();
  });
}

export function satelliteDialog() {
  return `<dialog id="satellite" aria-label="Satellite comparison">
<form method="dialog"><h2></h2><label><input id="wide" type="checkbox"> Wider view</label><button>Close</button></form>
<div class="pair"><canvas id="still"></canvas><div><canvas id="overhead" width="320" height="240"></canvas>
<p id="position" aria-live="polite"></p><footer>Imagery © Esri, Vantor, Earthstar Geographics and the GIS User Community</footer></div></div>
</dialog><script>(${compare})(${project}, ${detail})</script>`;
}
