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
  const north = dialog.querySelector("#north");
  const swiss = dialog.querySelector("#swiss");
  const street = dialog.querySelector("#panorama");
  const credit = dialog.querySelector("#credit");
  let point, camera, revision = 0, closeZoom;
  async function tile(z, x, y) {
    const url = swiss.checked
      ? `https://wmts.geo.admin.ch/1.0.0/ch.swisstopo.swissimage/default/current/3857/${z}/${x}/${y}.jpeg`
      : `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${z}/${y}/${x}`;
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
    north.onchange = null;
    credit.textContent = swiss.checked ? "SWISSIMAGE © swisstopo"
      : "Imagery © Esri, Vantor, Earthstar Geographics and the GIS User Community";
    const ctx = map.getContext("2d");
    ctx.clearRect(0, 0, map.width, map.height);
    if (Math.abs(lat) > 85) {
      caption.textContent = "Outside satellite coverage";
      return;
    }
    caption.textContent = "Loading imagery…";
    const base = swiss.checked ? (zoom.checked ? 19 : 20) : detail(lat, zoom.checked);
    const z = Math.min(base, zoom.checked ? closeZoom - 1 : Infinity) - fallback;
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
    // Rotation reuses this mosaic without requesting the location again.
    north.onchange = paint;
    paint();
    function paint() {
      ctx.clearRect(0, 0, map.width, map.height);
      // 320 × 240, fix two thirds down. A 3 × 3 mosaic covers all four
      // corners at any heading, even with the fix on a tile boundary.
      ctx.save();
      ctx.translate(160, 160);
      const bearing = (heading ?? 0) * Math.PI / 180;
      if (!north.checked) ctx.rotate(-bearing);
      ctx.drawImage(tiles, (left - x) * 256, (top - y) * 256);
      let reference = "";
      if (camera) {
        const p = project(camera[0], camera[1], z);
        const dx = (p.x - x - n * Math.round((p.x - x) / n)) * 256;
        const dy = (p.y - y) * 256;
        const centre = ctx.getTransform().transformPoint({ x: dx, y: dy });
        if (centre.x >= 0 && centre.x < map.width && centre.y >= 0 && centre.y < map.height) {
          ctx.strokeStyle = "#ffb320";
          ctx.lineWidth = 3;
          ctx.beginPath();
          ctx.arc(dx, dy, 7, 0, Math.PI * 2);
          ctx.stroke();
          reference = " · Street View camera in orange";
        } else reference = " · Street View camera outside view";
      }
      if (heading != null) {
        ctx.rotate(bearing);
        ctx.strokeStyle = "white";
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(0, 0);
        ctx.lineTo(0, -17);
        ctx.stroke();
      }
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
      caption.textContent = (north.checked || heading == null ? "North up" : "Facing along the drive")
        + " · GPS fix in blue" + reference + (fallback ? " · Lower resolution" : "") + (missing ? " · Some imagery unavailable" : "");
    }
  }
  zoom.onchange = () => draw();
  swiss.onchange = () => {
    closeZoom = Infinity;
    draw();
  };
  dialog.onclose = () => { revision++; north.onchange = null; };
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
    camera = button.dataset.camera?.split(",").map(Number);
    const reference = card?.querySelector(".reference");
    street.hidden = !reference;
    if (reference) {
      street.querySelector("a").href = street.querySelector("img").src = reference.href;
      street.querySelector("footer").textContent = card.querySelector("span").textContent + " · ";
      const link = card.querySelector("figcaption a[href*='map_action=pano']").cloneNode();
      link.textContent = "Look around in Google Maps";
      street.querySelector("footer").append(link);
    }
    swiss.checked = false;
    // Restrict requests to the coarse Swiss coverage bounds used by the viewer.
    const [lat, lon] = point;
    swiss.parentElement.hidden = lat < 45.8 || lat > 47.85 || lon < 5.9 || lon > 10.5;
    closeZoom = Infinity;
    dialog.showModal();
    draw();
  });
}

export function satelliteDialog() {
  return `<dialog id="satellite" aria-label="Satellite comparison">
<form method="dialog"><h2></h2><label><input id="wide" type="checkbox"> Wider view</label>
<label><input id="north" type="checkbox"> North up</label>
<label><input id="swiss" type="checkbox"> SWISSIMAGE (Switzerland only)</label><button>Close</button></form>
<div class="pair"><canvas id="still"></canvas><div><canvas id="overhead" width="320" height="240"></canvas>
<p id="position" aria-live="polite"></p><footer id="credit"></footer></div>
<div id="panorama" hidden><a target="_blank" rel="noreferrer"><img alt="Street View"></a><footer></footer></div></div>
</dialog><script>(${compare})(${project}, ${detail})</script>`;
}
