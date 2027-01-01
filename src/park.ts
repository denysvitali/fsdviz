// The public Park preview uses the same LiveScene and synthetic frames as
// the dashboard. Its car is loaded here only, never in the car bundle.
import { LiveScene } from "../viewer/pkg/fsd_viewer.js";
import poster from "../assets/park.webp?url";
import "./park.css";

const studio = "https://denysvitali.github.io/many-town-superchargers/cars/";

// The vehicle studio publishes highland-white.glb as content-addressed
// chunks inside its standalone document. Read only its JSON manifest.
async function highland() {
  const response = await fetch(studio, { referrerPolicy: "no-referrer", signal: AbortSignal.timeout(20000) });
  if (!response.ok) throw Error(`Vehicle studio HTTP ${response.status}`);
  const html = await response.text();
  const tag = '<script type="application/json" id="assets">';
  const start = html.indexOf(tag);
  const end = html.indexOf("</script>", start);
  if (start < 0 || end < 0 || end - start > (20 << 20)) throw Error("Vehicle assets unavailable");
  const { files, parts } = JSON.parse(html.slice(start + tag.length, end));
  const keys = files?.["highland-white"];
  if (!Array.isArray(keys) || !keys.length || keys.length > 16) throw Error("Missing Highland");
  const chunks: Uint8Array<ArrayBuffer>[] = [];
  let size = 0;
  for (const key of keys) {
    const part = parts[key];
    if (typeof part !== "string" || (size += part.length) > (12 << 20)) throw Error("Invalid vehicle part");
    const bytes = Uint8Array.from(atob(part), c => c.charCodeAt(0));
    const hash = new Uint8Array(await crypto.subtle.digest("SHA-256", bytes));
    if (Array.from(hash, b => b.toString(16).padStart(2, "0")).join("") !== key) throw Error("Invalid vehicle data");
    chunks.push(bytes);
  }
  return new Blob(chunks).arrayBuffer();
}

export async function park(root: HTMLElement, ready: Promise<unknown>, model: (name: "Generic" | "walking_ped") => Promise<ArrayBuffer | undefined>) {
  document.title = "Highland · Park | FSDViz";
  root.className = "park";
  root.innerHTML = `<canvas aria-label="Rotate the parked Highland"></canvas><canvas aria-hidden="true"></canvas>
    <img src="${poster}" alt="White Highland in the FSDViz Park view">
    <header>
      <a href="./" class="back" aria-label="Back to FSD Replay"><svg width="20" height="20" viewBox="0 0 20 20" aria-hidden="true">
        <path d="M9 3 2 10l7 7M2 10h16" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linejoin="round"/></svg></a>
      <div><strong>Highland · Park</strong><small>Model by <a href="${studio}">many-town</a></small></div>
      <button hidden>Reset<span>&nbsp;view</span></button>
    </header>
    <footer>
      <nav hidden aria-label="Surroundings">
        <button value="park">Day</button><button value="sunset">Sunset</button>
        <button value="night">Night</button><button value="garage">Garage</button><button value="reverse">Assist</button>
        <button value="supercharger">Charge</button>
      </nav>
      <div role="status">Loading the 3D model…</div>
      <small hidden></small>
    </footer>`;
  const [canvas, overlay] = root.querySelectorAll("canvas");
  const image = root.querySelector("img")!;
  const reset = root.querySelector("header button") as HTMLButtonElement;
  const controls = root.querySelector("nav")!;
  const status = root.querySelector("[role=status]")!;
  const credits = root.querySelector<HTMLElement>("footer small")!;
  const buttons = controls.querySelectorAll("button");
  function fallback(error: unknown) {
    console.error(error);
    credits.hidden = true;
    image.hidden = false;
    controls.hidden = reset.hidden = true;
    status.textContent = "3D unavailable · Showing the Park reference";
  }
  try {
    const [body] = await Promise.all([highland(), ready]);
    Object.assign(globalThis, {
      __FSDVIZ_MODEL__: (name: "Highland" | "Generic" | "walking_ped") => name === "Highland" ? Promise.resolve(body) : model(name),
    });
    const finish = { color: 0xf4f5f7, metallic: 0.62, roughness: 0.25, trim: "black" };
    const scene = await LiveScene.create(canvas, overlay, "Highland", JSON.stringify(finish), false, new Uint8Array());
    let frame = 0;
    let remaining = 0;
    let idle = 0;
    let until = 0;
    let selected = "sunset";
    let loading = false;
    function draw(now: number) {
      frame = 0;
      try {
        const moved = scene.draw(now);
        const pending = scene.loading_map() && now < until;
        const sources = scene.map_credits();
        if (credits.textContent !== (sources ?? "")) {
          credits.textContent = sources ?? "";
          credits.hidden = !sources;
        }
        const place = sources ? "Zurich · many-town" : pending ? "Loading surroundings…" :
          selected === "garage" ? "Garage" : selected === "reverse" ? "Park assist" : "Local map unavailable";
        const message = `Drag to rotate · Synthetic scene · ${place}`;
        if (status.textContent !== message) status.textContent = message;
        if (moved || (loading && !pending)) remaining = 10;
        loading = pending;
        // The current never rests. Everything else holds its picture.
        if (--remaining > 0 || selected === "supercharger") frame = requestAnimationFrame(draw);
        else if (now < until && selected !== "garage" && (pending || !sources)) {
          // During a temporary outage many-town backs off between
          // requests. Keep the still demo awake at a lower rate then.
          const delay = pending ? 85 : selected === "reverse" ? 300 : 2000;
          idle = window.setTimeout(() => { frame = requestAnimationFrame(draw); }, delay);
        }
        if (!image.hidden) {
          image.hidden = true;
          controls.hidden = reset.hidden = false;
        }
      } catch (error) { fallback(error); }
    }
    function wake() {
      // Let the still frame accumulate its subpixel samples, then sleep.
      clearTimeout(idle);
      remaining = 10;
      if (!frame) frame = requestAnimationFrame(draw);
    }
    function choose(button: HTMLButtonElement) {
      for (const item of buttons) item.setAttribute("aria-pressed", String(item === button));
      // A fixed sample has no incoming packets to wake it for tiles
      // or the neighbouring cars. Stop polling even if a request hangs.
      selected = button.value;
      const assist = selected === "reverse";
      until = performance.now() + (assist ? 10000 : 90000);
      scene.set_background(assist ? "satellite" : "map");
      scene.set_night(button.value === "night");
      scene.set_preview(button.value === "night" ? "park" : button.value);
      wake();
    }
    for (const button of buttons) button.onclick = () => choose(button);
    reset.onclick = () => { scene.reset_camera(); wake(); };
    canvas.addEventListener("pointerdown", wake);
    canvas.addEventListener("wheel", wake);
    new ResizeObserver(wake).observe(canvas);
    choose(buttons[1]);
  } catch (error) { fallback(error); }
}
