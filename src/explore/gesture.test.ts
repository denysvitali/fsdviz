import { expect, test } from "vitest";
import { Gesture } from "./gesture";

const fingers = (width: number, y = 0, angle = 0) =>
  [-width / 2, width / 2].map(d => ({ x: d * Math.cos(angle), y: y + d * Math.sin(angle) }));

test("small movements accumulate before a pinch starts, and reversing it restores the scale", () => {
  const gesture = new Gesture(fingers(100));
  expect(gesture.move(fingers(103))).toBeUndefined();
  expect(gesture.move(fingers(200, 12, 0.05))).toMatchObject({ spread: 2, rotation: 0 });
  expect(gesture.move(fingers(100))).toMatchObject({ spread: 0.5, rotation: 0 });
});

test("parallel swipes tilt without zooming when the fingers drift apart", () => {
  const gesture = new Gesture(fingers(100));
  expect(gesture.move(fingers(102, 15))).toEqual({ tilt: 15 });
  expect(gesture.move(fingers(110, 12))).toEqual({ tilt: -3 });
});

test("a deliberate turn crosses the angle boundary smoothly and can reverse", () => {
  const gesture = new Gesture(fingers(150, 0, Math.PI - 0.1));
  expect(gesture.move(fingers(150, 0, -Math.PI + 0.1))?.rotation).toBeCloseTo(0.06);
  expect(gesture.move(fingers(150, 0, -Math.PI + 0.08))?.rotation).toBeCloseTo(-0.02);
});
