import { expect, test } from "vitest";
import { storeUrl } from "./store";

test("the map store is beside the page, on this site or behind https", () => {
  const page = "http://localhost:5173/view/?explore#46,8";
  expect(storeUrl(null, page)).toBe("http://localhost:5173/view/maps/");
  expect(storeUrl("/other", page)).toBe("http://localhost:5173/other");
  expect(storeUrl("https://maps.example/m/", page)).toBe("https://maps.example/m/");
  for (const bad of ["http://maps.example/", "javascript:alert(1)", "data:,x", "https://a:b@maps.example/", "https://maps.example/?k=1"])
    expect(() => storeUrl(bad, page)).toThrow();
});
