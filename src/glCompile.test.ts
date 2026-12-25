import { expect, it } from "vitest";
// @ts-expect-error plain JavaScript, bundled into the viewer's wasm glue
import { compileTogether } from "../viewer/src/render/gl_compile.js";

it("reports a broken shader when its program fails to link", () => {
  class Shaders {
    getShaderParameter() { return false; }
    getShaderInfoLog(shader: string) { return shader === "bad" ? "ERROR: 0:1" : ""; }
    getProgramParameter(program: string) { return program === "good"; }
    getProgramInfoLog(program: string) { return program === "good" ? "" : "Not linked"; }
    getAttachedShaders() { return ["fine", "bad"]; }
  }
  const gl = new Shaders() as unknown as Record<string, (...args: unknown[]) => unknown>;
  compileTogether(gl);
  expect([gl.getShaderParameter("bad", 0x8b81), gl.getShaderInfoLog("bad")]).toEqual([true, ""]);
  expect(gl.getProgramInfoLog("good")).toBe("");
  expect(gl.getProgramInfoLog("broken")).toBe("Not linked\nERROR: 0:1");
});
