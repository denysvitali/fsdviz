import type { PerspectiveCamera } from "three";
import { degrees, radians, type Location } from "./catalog";

// Only the explicit comparison link sends a pose to Google. Street View
// expects a horizontal FOV. Three.js uses the vertical angle.
export function panorama({ lat, lon }: Location, camera: PerspectiveCamera) {
  const half = Math.tan((radians * camera.fov) / 2);
  const fov = Math.round(2 * Math.atan(half * camera.aspect) * degrees);
  const bearing = (((-camera.rotation.y * degrees) % 360) + 360) % 360;
  return (
    "https://www.google.com/maps/@?api=1&map_action=pano" +
    `&viewpoint=${lat.toFixed(7)},${lon.toFixed(7)}&heading=${bearing.toFixed(1)}&pitch=${Math.round(camera.rotation.x * degrees)}&fov=${Math.max(10, Math.min(fov, 100))}`
  );
}

export function dragView(canvas: HTMLCanvasElement, move: (dx: number, dy: number) => void) {
  let drag: { x: number; y: number } | undefined;
  canvas.onpointerdown = (e) => {
    canvas.setPointerCapture(e.pointerId);
    drag = { x: e.clientX, y: e.clientY };
  };
  canvas.onpointermove = (e) => {
    if (!drag) return;
    move((e.clientX - drag.x) * 0.004, (e.clientY - drag.y) * 0.004);
    drag = { x: e.clientX, y: e.clientY };
  };
  canvas.onlostpointercapture = () => (drag = undefined);
}
