export type Point = { x: number; y: number };

function pair([a, b]: Point[]) {
  const x = (a.x + b.x) / 2;
  const y = (a.y + b.y) / 2;
  const spread = Math.max(24, Math.hypot(a.x - b.x, a.y - b.y));
  return { x, y, spread, angle: Math.atan2(a.y - b.y, a.x - b.x) };
}

/** One sample per frame so the two pointer events of a pinch move together. */
export class Gesture {
  private last;
  private mode: "tilt" | "pinch" | undefined;
  private twist = 0;
  private rotating = false;

  constructor(points: Point[]) {
    this.last = pair(points);
  }

  move(points: Point[]) {
    const from = this.last;
    const to = pair(points);
    const dx = to.x - from.x, dy = to.y - from.y;
    const turn = Math.atan2(Math.sin(to.angle - from.angle), Math.cos(to.angle - from.angle));
    // Lock parallel vertical swipes to tilt. A pinch can drift off centre.
    if (!this.mode) {
      const stretch = Math.abs(to.spread - from.spread);
      if (stretch < 5 && Math.abs(turn) < 0.07 && Math.abs(dx) < 8 && Math.abs(dy) < 8) return;
      this.mode = Math.abs(dy) > 2 * Math.max(Math.abs(dx), stretch, Math.abs(turn) * from.spread) ? "tilt" : "pinch";
    }
    this.last = to;
    if (this.mode === "tilt") return { tilt: dy };
    // Ignore incidental rotation without throwing away the first deliberate turn.
    this.twist += turn;
    if (!this.rotating && Math.abs(this.twist) > 0.14) {
      this.rotating = true;
      this.twist -= Math.sign(this.twist) * 0.14;
    }
    const rotation = this.rotating ? this.twist : 0;
    if (this.rotating) this.twist = 0;
    return { from, to, spread: to.spread / from.spread, rotation };
  }
}
