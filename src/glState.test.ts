import { expect, it } from "vitest";
// @ts-expect-error plain JavaScript, bundled into the viewer's wasm glue
import { dropRepeats } from "../viewer/src/render/gl_state.js";

const [DRAW, READ, BOTH] = [0x8ca9, 0x8ca8, 0x8d40];
const [COLOR, DEPTH, DEPTH_STENCIL] = [0x8ce0, 0x8d00, 0x821a];

/** The state of WebGL that the filter knows about. */
class Gl {
  calls = 0;
  caps: Record<number, boolean> = {};
  unit = 0;
  textures: Record<string, unknown> = {};
  levels = new Map<unknown, Record<number, number>>();
  samplers: Record<number, unknown> = {};
  buffers: Record<number, unknown> = {};
  array: unknown = null;
  attributes = new Map<unknown, Record<string, unknown>>();
  framebuffers: Record<number, unknown> = {};
  attached = new Map<unknown, Record<number, unknown>>();

  enable(cap: number) { this.calls++; this.caps[cap] = true; }
  disable(cap: number) { this.calls++; this.caps[cap] = false; }
  activeTexture(unit: number) { this.calls++; this.unit = unit; }
  bindTexture(target: number, t: unknown) { this.calls++; this.textures[`${this.unit} ${target}`] = t; }
  texParameteri(target: number, name: number, value: number) {
    this.calls++;
    const t = this.textures[`${this.unit} ${target}`];
    if (t) this.levels.set(t, { ...this.levels.get(t), [name]: value });
  }
  deleteTexture(t: unknown) { this.calls++; this.clear(this.textures, t); }
  bindSampler(i: number, s: unknown) { this.calls++; this.samplers[i] = s; }
  deleteSampler(s: unknown) { this.calls++; this.clear(this.samplers, s); }
  bindBuffer(target: number, b: unknown) { this.calls++; this.buffers[target] = b; }
  deleteBuffer(b: unknown) { this.calls++; this.clear(this.buffers, b); }
  bindVertexArray(a: unknown) { this.calls++; this.array = a; }
  deleteVertexArray(a: unknown) { this.calls++; if (this.array === a) this.array = null; }
  attribute(key: string, value: unknown) { this.calls++; this.attributes.set(this.array, { ...this.attributes.get(this.array), [key]: value }); }
  enableVertexAttribArray(i: number) { this.attribute(`on ${i}`, true); }
  disableVertexAttribArray(i: number) { this.attribute(`on ${i}`, false); }
  vertexAttribDivisor(i: number, d: number) { this.attribute(`divisor ${i}`, d); }
  bindFramebuffer(target: number, f: unknown) { this.calls++; for (const t of target === BOTH ? [DRAW, READ] : [target]) this.framebuffers[t] = f; }
  deleteFramebuffer(f: unknown) { this.calls++; this.clear(this.framebuffers, f); }
  attach(target: number, at: number, object: unknown) {
    this.calls++;
    const f = this.framebuffers[target === BOTH ? DRAW : target];
    if (!f) return;
    const parts = at === DEPTH_STENCIL ? [DEPTH, 0x8d20] : [at];
    this.attached.set(f, { ...this.attached.get(f), ...Object.fromEntries(parts.map((p) => [p, object ?? null])) });
  }
  framebufferTexture2D(target: number, at: number, _: number, t: unknown) { this.attach(target, at, t); }
  framebufferTextureLayer(target: number, at: number, t: unknown) { this.attach(target, at, t); }
  framebufferRenderbuffer(target: number, at: number, _: number, r: unknown) { this.attach(target, at, r); }

  clear(bindings: Record<string | number, unknown>, gone: unknown) {
    for (const key in bindings) if (bindings[key] === gone) bindings[key] = null;
  }
  state() {
    const { calls: _, ...rest } = this;
    const set = (o: object) => Object.entries(o).filter(([, v]) => v !== null && v !== undefined);
    return { ...rest, attached: [...this.attached].map(([f, a]) => [f, set(a)]), textures: set(this.textures), samplers: set(this.samplers), buffers: set(this.buffers), framebuffers: set(this.framebuffers) };
  }
}

const objects = new Map<string, object>();
const object = (id: string) => objects.get(id) ?? (objects.set(id, { id }), objects.get(id)!);

it("drops calls without ever changing the state of WebGL", () => {
  let seed = 7;
  const random = (n: number) => (seed = (seed * 48271) % 2147483647) % n;
  const [plain, filtered] = [new Gl(), new Gl()];
  // Whatever was set before the filter came stays unknown to it.
  for (const gl of [plain, filtered]) {
    gl.enable(1);
    gl.activeTexture(2);
    gl.bindTexture(3553, object("t0"));
    gl.bindVertexArray(object("a0"));
    gl.enableVertexAttribArray(1);
    gl.bindFramebuffer(BOTH, object("f0"));
    gl.framebufferTexture2D(DRAW, COLOR, 3553, object("t0"));
  }
  dropRepeats(filtered);
  const [name, target, attachment] = [(kind: string) => random(4) ? object(`${kind}${random(3)}`) : null, () => 3553 + random(2), () => [COLOR, COLOR + 1, DEPTH, DEPTH_STENCIL][random(4)]];
  const steps: (() => [string, ...unknown[]])[] = [
    () => ["enable", random(3)], () => ["disable", random(3)],
    () => ["activeTexture", random(3)], () => ["bindTexture", target(), name("t")],
    () => ["texParameteri", target(), 0x813c + random(3), random(2)], () => ["deleteTexture", object(`t${random(3)}`)],
    () => ["bindSampler", random(2), name("s")], () => ["deleteSampler", object(`s${random(3)}`)],
    () => ["bindBuffer", 0x8892 + random(2), name("b")], () => ["deleteBuffer", object(`b${random(3)}`)],
    () => ["bindVertexArray", name("a")], () => ["deleteVertexArray", object(`a${random(3)}`)],
    () => ["enableVertexAttribArray", random(2)], () => ["disableVertexAttribArray", random(2)], () => ["vertexAttribDivisor", random(2), random(2)],
    () => ["bindFramebuffer", [DRAW, READ, BOTH][random(3)], name("f")], () => ["deleteFramebuffer", object(`f${random(3)}`)],
    () => ["framebufferTexture2D", [DRAW, READ, BOTH][random(3)], attachment(), 3553, name("t")],
    () => ["framebufferTextureLayer", DRAW, attachment(), name("t")],
    () => ["framebufferRenderbuffer", DRAW, attachment(), 36161, name("r")],
  ];
  for (let i = 0; i < 100000; i++) {
    // Deleting forgets a lot, so it is as rare as in a drive.
    let step = steps[random(steps.length)]();
    while (step[0].startsWith("delete") && random(20)) step = steps[random(steps.length)]();
    const [method, ...args] = step;
    for (const gl of [plain, filtered] as unknown as Record<string, (...args: unknown[]) => void>[]) gl[method](...args);
    if (i % 20 === 0) expect(filtered.state(), `${i}: ${method}(${args})`).toEqual(plain.state());
  }
  expect(filtered.calls).toBeLessThan(plain.calls * 0.85);
});
