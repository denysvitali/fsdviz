// Standalone review page. Its only dependencies are files in the export.
import { mapLinks } from "./capture-plan.mjs";
import { satelliteDialog } from "./capture-map.mjs";

// Browse the downloaded pairs locally. Never request a panorama while
// scrubbing or assume one camera covers the intervening video frames.
function cameras() {
  const dialog = document.querySelector("#cameras");
  const photos = [...document.querySelectorAll(".reference")];
  const [car, street] = dialog.querySelectorAll("a");
  const back = dialog.querySelector("#back"), forward = dialog.querySelector("#forward");
  let at;
  function show(i) {
    if (!photos[i]) return;
    at = i;
    const card = photos[i].closest("figure");
    const images = card.querySelectorAll("img");
    for (const [j, link] of [car, street].entries()) {
      link.href = link.firstElementChild.src = images[j].src;
      link.firstElementChild.alt = images[j].alt;
    }
    dialog.querySelector("h2").textContent = card.querySelector("b").textContent + " · " + (i + 1) + " / " + photos.length;
    dialog.querySelector("footer").textContent = card.querySelector("span").textContent;
    back.disabled = !photos[i - 1];
    forward.disabled = !photos[i + 1];
  }
  photos.forEach((photo, i) => photo.addEventListener("click", (event) => {
    if (event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
    event.preventDefault();
    document.querySelector("video")?.pause();
    show(i);
    dialog.showModal();
  }));
  back.onclick = () => show(at - 1);
  forward.onclick = () => show(at + 1);
  dialog.addEventListener("keydown", (event) => {
    if (event.altKey || event.ctrlKey || event.metaKey) return;
    if (event.key !== "ArrowLeft" && event.key !== "ArrowRight") return;
    event.preventDefault();
    show(at + (event.key === "ArrowRight" ? 1 : -1));
  });
}

function cameraDialog() {
  return `<dialog id="cameras" aria-label="Camera comparison">
<form method="dialog"><h2 aria-live="polite"></h2>
<button type="button" id="back" aria-label="Previous comparison">←</button>
<button type="button" id="forward" aria-label="Next comparison">→</button>
<button autofocus>Close</button></form>
<div class="pair"><a target="_blank" rel="noreferrer"><img alt=""></a>
<div><a target="_blank" rel="noreferrer"><img alt=""></a><footer></footer></div></div>
</dialog><script>(${cameras})()</script>`;
}

// Copied into the review so it can be opened directly over file://.
function player(start, fps, frames, points, links) {
  const video = document.querySelector("video");
  const stamp = document.querySelector("output");
  const map = document.querySelector("#map");
  const frame = () => Math.min(frames - 1, Math.floor((video.currentTime + 0.0005) * fps));
  let shown;
  function show(n) {
    if (n === shown) return;
    shown = n;
    stamp.textContent = (start + n / fps).toFixed(3) + " s · " + (n + 1) + " / " + frames;
    if (points.length) map.innerHTML = links(points[n]) || "No recent GPS fix";
  }
  function seek(index) {
    video.pause();
    // WebM timestamps round to milliseconds. Aim inside the frame.
    video.currentTime = (Math.max(0, Math.min(frames - 1, index)) + 0.25) / fps;
    show(frame());
  }
  document.addEventListener("click", (event) => {
    const jump = event.target.closest("[data-frame]");
    if (!jump || event.ctrlKey || event.metaKey || event.shiftKey) return;
    event.preventDefault();
    seek(Number(jump.dataset.frame));
    video.scrollIntoView({ block: "nearest" });
  });
  document.querySelector("#prev").onclick = () => seek(frame() - 1);
  document.querySelector("#next").onclick = () => seek(frame() + 1);
  document.addEventListener("keydown", (event) => {
    if (event.altKey || event.ctrlKey || event.metaKey) return;
    if (event.key !== "ArrowLeft" && event.key !== "ArrowRight") return;
    if (document.querySelector("dialog[open]")) return;
    event.preventDefault();
    seek(frame() + (event.key === "ArrowRight" ? 1 : -1));
  }, true);
  // The native timeupdate event can be several frames behind the image.
  if (video.requestVideoFrameCallback) {
    video.requestVideoFrameCallback(function paint(_, { mediaTime }) {
      if (!video.seeking) show(Math.min(frames - 1, Math.round(mediaTime * fps)));
      video.requestVideoFrameCallback(paint);
    });
  } else video.addEventListener("timeupdate", () => show(frame()));
  video.addEventListener("seeked", () => show(frame()));
  function openTime() {
    const at = new URLSearchParams(location.hash.slice(1)).get("t");
    if (at && Number.isFinite(Number(at))) seek(Math.round((Number(at) - start) * fps));
  }
  window.addEventListener("hashchange", openTime);
  if (video.readyState) openTime();
  else video.addEventListener("loadedmetadata", openTime, { once: true });
  show(frame());
}

export function reviewPage(o, { start, frames }, shots, jumps, points) {
  if (!o.links) points = [];
  const title = o.path === "driven" ? "Overview · driven path" : o.view === "overview" ? "Overview" : "Car view";
  const clip = (time) => {
    const i = Math.round((time - start) * o.fps);
    return `href="clip.webm#t=${(i / o.fps).toFixed(6)}" data-frame="${i}"`;
  };
  const compare = shots.some((s) => s.street || s.snapshot);
  const source = o.roadcam ? "Front camera" : "Street View";
  const cards = (items) => items.map(({ time, location, file, thumbnail, street, snapshot, camera, cameraFix, pano }) => {
    const src = file ?? "data:image/jpeg;base64," + thumbnail.toString("base64");
    const target = file ? `href="${file}"` : clip(time);
    const photo = snapshot?.file ?? street;
    const reference = photo ? `<a class="reference" href="${photo}" title="Enlarge comparison"><img loading="lazy" src="${photo}" alt="${source} at ${time} s"></a>` : "";
    const caption = snapshot ? `<span>Front camera · frame ${snapshot.number}</span>` : camera ? `<span>${street ? "Street View © Google · " : ""}${camera}</span>` : "";
    const jump = file && time >= start && Math.round((time - start) * o.fps) < frames ? `<a ${clip(time)}>Seek</a>` : "";
    return `<figure><div class="views"><a ${target}><img loading="lazy" src="${src}" alt="${title} at ${time} s"></a>${reference}</div>
      <figcaption><b>${Number(time.toFixed(4))} s</b>${caption} ${jump} ${o.links ? mapLinks(location, { cameraFix, pano }) : ""}</figcaption></figure>`;
  }).join("\n");
  // When both were requested, keep the video-only thumbnails out of
  // the wide comparison grid. A missing panorama stays with the stills.
  const split = compare && shots.some((s) => s.file) && shots.some((s) => !s.file);
  const gallery = split
    ? `<section>${cards(shots.filter((s) => s.file))}</section>
       <h2>Video frames</h2><section class="samples">${cards(shots.filter((s) => !s.file))}</section>`
    : `<section>${cards(shots)}</section>`;
  const theme = o.night == null ? "Auto light" : o.night ? "Night" : "Day";
  return `<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<meta name="fsdviz-private-capture" content="1"><title>FSD replay · ${title}</title>
<style>
*{box-sizing:border-box}body{margin:auto;padding:1.4rem;max-width:1500px;background:#101319;color:#eef2f8;font:16px system-ui}
header,nav,figcaption{display:flex;align-items:center;gap:.7rem;flex-wrap:wrap}
h1{margin:0 auto 0 0;font-size:1.45rem;letter-spacing:-.02em}nav{justify-content:center}
p,footer{color:#b4bdca;font-size:.9rem;line-height:1.6}a{color:#94caff;text-underline-offset:3px}
main{display:grid;align-items:start;gap:1.5rem;margin:1.5rem 0}
section{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,${compare ? 570 : frames ? 235 : 295}px),1fr));gap:1rem}
.samples{grid-template-columns:repeat(auto-fit,minmax(min(100%,170px),1fr))}main>div{min-width:0}
.views{display:grid;grid-template-columns:${o.width / o.height}fr ${o.roadcam ? 4 / 3 : 1.77778}fr;gap:.5rem;align-items:center}
.views a:only-child{grid-column:1/-1}.views a{min-width:0}figcaption span{color:#c0cce0}
.views img{aspect-ratio:auto ${o.width}/${o.height}}.views .reference img{aspect-ratio:auto ${o.roadcam ? "4/3" : "16/9"};cursor:zoom-in}
${compare ? ".views a:only-child img{max-height:min(42vh,360px)}" : ""}
figure{margin:0}figcaption{padding:.65rem .2rem;font-size:.88rem}b{margin-right:auto}
button{background:#242d3b;border:1px solid #485565;color:inherit;border-radius:6px;padding:.45rem .8rem;cursor:pointer;font:inherit}
button:hover{background:#344051}button:disabled{opacity:.4;cursor:default}output,b{font-variant-numeric:tabular-nums}
button[data-point]{font-size:.85rem;padding:.28rem .5rem;margin:.2rem 0}
dialog{background:#101319;color:inherit;width:min(97vw,1120px);border:1px solid #485565;border-radius:12px}
dialog::backdrop{background:#06080dd9}dialog form{display:flex;align-items:center;gap:1rem;flex-wrap:wrap;margin-bottom:1rem}
dialog h2{font-size:1.1rem;margin:0 auto 0 0}dialog .pair{display:grid;grid-template-columns:2fr 3fr;align-items:center;gap:1rem}
dialog canvas,dialog .pair img{width:100%;display:block;object-fit:contain;max-height:75vh;background:#090b10;border-radius:6px}
dialog .pair>*{min-width:0}dialog footer{margin-top:.75rem}
dialog:has(#panorama:not([hidden])){width:min(97vw,1500px)}
@media(min-width:861px){dialog .pair:has(#panorama:not([hidden])){grid-template-columns:2fr 3fr 3fr}}
@media(max-width:860px){#panorama{grid-column:1/-1}}
@media(max-width:630px){dialog .pair{grid-template-columns:1fr}dialog canvas,dialog .pair img{max-height:34vh}}
@media(max-width:480px){dialog form{gap:.45rem}dialog form button{padding:.42rem .55rem}dialog h2{font-size:1rem}}
img,video{display:block;width:100%;max-height:80vh;object-fit:contain;border-radius:8px;background:#090b10}
video{max-height:68vh;margin-bottom:.8rem}#map,aside p{text-align:center}
@media(min-width:900px){main:has(aside){grid-template-columns:2fr 3fr}aside{position:sticky;top:1rem}video{max-height:clamp(240px,100vh - 12rem,68vh)}}
</style><header><h1>${title}</h1><a href="sheet.jpg">Contact sheet</a>${frames ? '<a href="clip.webm">Video</a>' : ""}</header>
<p>${o.width} × ${o.height} · ${o.background} · ${o.detail} · ${theme} · ${o.scenery ? "Online scenery" : "No online scenery"}
${frames ? ` · ${o.fps} fps` : ""}${o.links ? "<br>Private GPS links open Google Maps. Compare satellite loads imagery from Esri for the selected frame. Switch to SWISSIMAGE to request Swiss aerial imagery from swisstopo." : ""}
${o.roadcam ? "<br>Front camera · matched by UTC. Click a picture to enlarge the pair. Use ← and → to browse the available snapshots. Keep these images private." : compare ? "<br>Click a Street View image to enlarge the pair. Use ← and → to browse. Offsets follow the recorded heading. Check for side streets and older imagery." : ""}</p>
<main>${frames ? `<aside><video controls playsinline src="clip.webm"></video>
<nav><button id="prev" aria-label="Previous frame">←</button><output></output><button id="next" aria-label="Next frame">→</button></nav>
<p id="map"></p>${jumps.length ? `<p>Largest frame changes<br>${jumps.map(({ time }) => `<a ${clip(time)}>${time.toFixed(3)} s</a>`).join(" · ")}</p>` : ""}
</aside>` : ""}<div>${gallery}</div></main>
<footer>Crossing colours · swissBOUNDARIES3D © swisstopo${o.scenery ? "<br>Map data © OpenStreetMap contributors · OpenFreeMap · OpenMapTiles · Natural Earth" : ""}${o.scenery && o.hills ? " · Terrain © Mapterhorn" : ""}
${o.scenery && !["map", "osm"].includes(o.background) ? "<br>Imagery · SWISSIMAGE © swisstopo · Esri, Vantor, Earthstar Geographics, GIS User Community" : ""}</footer>
${frames ? `<script>(${player})(${start},${o.fps},${frames},${JSON.stringify(points)},${o.links ? mapLinks : "null"})</script>` : ""}
${o.links ? satelliteDialog() : ""}${compare ? cameraDialog() : ""}</html>`;
}
