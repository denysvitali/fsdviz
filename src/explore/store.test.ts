import { expect, test } from "vitest";
import { storeUrl } from "./store";

test("the map store is beside the page, on this site or behind https", () => {
  const page = "http://localhost:5173/view/?explore#46,8";
  expect(storeUrl(null, page)).toBe("http://localhost:5173/view/maps/");
  expect(storeUrl("/other", page)).toBe("http://localhost:5173/other");
  expect(storeUrl("https://maps.example/m/", page)).toBe("https://maps.example/m/");
  expect(storeUrl("https://maps.example/rolling.fsdmap", page)).toBe("https://maps.example/rolling.fsdmap");
  for (const bad of ["http://maps.example/", "javascript:alert(1)", "data:,x", "https://a:b@maps.example/", "https://maps.example/?k=1"])
    expect(() => storeUrl(bad, page)).toThrow();
});

test("falls back to configured VITE_MAPS_URL before ./maps/ while still validating it", () => {
  const page = "http://localhost:5173/view/?explore#46,8";
  expect(storeUrl(null, page, "https://cdn.example/maps/")).toBe("https://cdn.example/maps/");
  expect(storeUrl("", page, "https://cdn.example/rolling.fsdmap")).toBe("https://cdn.example/rolling.fsdmap");
  expect(storeUrl("https://override.example/m/", page, "https://cdn.example/rolling.fsdmap")).toBe("https://override.example/m/");
  expect(storeUrl(null, page, "")).toBe("http://localhost:5173/view/maps/");
  expect(() => storeUrl(null, page, "http://insecure.example/rolling.fsdmap")).toThrow();
  expect(() => storeUrl(null, page, "https://cdn.example/rolling.fsdmap?token=1")).toThrow();
});
