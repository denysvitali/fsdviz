import type { City, Position } from "./catalog";
import type { Network, Journey, Edge } from "./network";

// Rasterize the overview once. The small map can then pan without touching
// thousands of edges or fetching a second set of tiles while riding.
export function minimap(city: City, network: Network, canvas: HTMLCanvasElement, go: (p: Position) => void) {
  const overview = document.createElement("canvas");
  overview.width = overview.height = Math.min(3072, city.radius * 2);
  const grid = overview.width / (2 * city.radius);
  const paper = overview.getContext("2d")!;
  paper.translate(overview.width / 2, overview.height / 2);
  paper.scale(grid, grid);
  paper.fillStyle = "#243746";
  paper.fillRect(-city.radius, -city.radius, city.radius * 2, city.radius * 2);
  paper.lineCap = "round";
  function path(c: CanvasRenderingContext2D, edge: Edge) {
    const [first, ...points] = edge.points;
    c.moveTo(first.x, first.z);
    for (const p of points) c.lineTo(p.x, p.z);
  }
  for (const major of [false, true]) {
    paper.beginPath();
    for (const edge of network.edges) if (edge.width >= 6 === major) path(paper, edge);
    paper.lineWidth = major ? 6 : 3;
    paper.strokeStyle = major ? "#a9b9c4" : "#668093";
    paper.stroke();
  }
  let x = 0,
    z = 0,
    scale = 1;
  canvas.onclick = (e) => {
    const box = canvas.getBoundingClientRect();
    go({
      x: x + (e.clientX - box.left - box.width / 2) / scale,
      z: z + (e.clientY - box.top - box.height / 2) / scale,
    });
  };
  const ctx = canvas.getContext("2d")!;
  let last = "";
  return (trip: Journey, pos: Position, heading: number, expanded: boolean) => {
    const width = canvas.clientWidth,
      height = canvas.clientHeight;
    if (!width || !height) return;
    const next = [
      Math.round(pos.x),
      Math.round(pos.z),
      Math.round(heading * 40),
      width,
      height,
      expanded,
      trip.position.edge.a,
      trip.junction()?.selected,
    ].join();
    if (last === next) return;
    last = next;
    const dpr = Math.min(2, devicePixelRatio);
    if (canvas.width !== Math.round(width * dpr) || canvas.height !== Math.round(height * dpr)) {
      canvas.width = Math.round(width * dpr);
      canvas.height = Math.round(height * dpr);
    }
    const side = Math.min(width, height);
    scale = side / (expanded ? city.radius * 2 : 335);
    x = expanded ? 0 : pos.x;
    z = expanded ? 0 : pos.z;
    ctx.setTransform(dpr, 0, 0, dpr, (width * dpr) / 2, (height * dpr) / 2);
    ctx.fillStyle = "#111d28";
    ctx.fillRect(-width / 2, -height / 2, width, height);
    ctx.scale(scale, scale);
    ctx.translate(-x, -z);
    ctx.drawImage(overview, -city.radius, -city.radius, city.radius * 2, city.radius * 2);
    ctx.lineWidth = (expanded ? 2 : 4) / scale;
    ctx.lineCap = "round";
    ctx.strokeStyle = "#75c6ff";
    ctx.beginPath();
    path(ctx, trip.position.edge);
    const decision = trip.junction();
    if (decision?.options.length) path(ctx, decision.options[decision.selected].edge);
    ctx.stroke();
    ctx.translate(pos.x, pos.z);
    ctx.rotate(heading);
    ctx.scale(1 / scale, 1 / scale);
    ctx.lineWidth = 2;
    ctx.fillStyle = "#2085ef";
    ctx.strokeStyle = "#fff";
    ctx.beginPath();
    ctx.moveTo(0, -12);
    ctx.lineTo(8, 9);
    ctx.lineTo(0, 6);
    ctx.lineTo(-8, 9);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
  };
}
