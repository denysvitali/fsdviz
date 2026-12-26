// What one Car mode frame asks of the GPU, by shader, without timing it.
//
//   node scripts/gpu-census.mjs http://localhost:4173/ drive.fsdv2 [--json=FILE] [--cards] [--phone] [--scale=N] [--full] [--hybrid] [--light=Night] [--zoom=N] … t1 t2 …
//
// Takes the view flags of replay-frames.mjs. Lists for every program and pass the
// draws, the vertices (or indices), the pixels it shades and what each of them costs:
// texture reads and `cloud_hash` calls (four to a `cloud_noise`), in the branches it takes.
// `overdraw` is the scene's shaded pixels over the size of the screen.
// Pixels hidden behind earlier ones don't count. `run` adds those that the shader ran
// for and discarded: at most, as the leaves of one draw hide each other.
// --cards draws them one by one and counts them exactly, in a minute or two a frame. It
// lists only shaders that discard: so many draws spoil the later ones.
// SwiftShader draws the frame, but these counts hold for any GPU (docs/performance.md).
import { writeFileSync } from "node:fs";
import { frameCamera, openReplay, options, seek, VIEW_FLAGS } from "./replay-page.mjs";

const args = process.argv.slice(2);
// The census identifies the scene by its multisampled target. Software
// rendering otherwise starts in Fast, where every target is single-sampled.
const o = { ...options(args), auto: true, full: true };
const [url, recording, ...rest] = args.filter((a) => !a.startsWith("--"));
const times = rest.map(Number);
const cards = args.includes("--cards");
if (!url || !recording || !times.length || times.some((t) => !(t >= 0)))
  throw Error(`Expected http://localhost:4173/ recording.fsdv2 [--json=FILE] [--cards] ${VIEW_FLAGS} t1 t2 …`);

const { browser, page, scene, check, settle } = await openReplay(url, recording, o, { init: () => {
  const gl = WebGL2RenderingContext.prototype;
  const real = Object.fromEntries(Object.getOwnPropertyNames(gl)
    .filter((n) => typeof Object.getOwnPropertyDescriptor(gl, n).value === "function").map((n) => [n, gl[n]]));
  // Every fragment shader can count instead of colour: 4/255 of red for each
  // sample it covers, which resolves to a whole number for a quarter of a pixel,
  // 1/255 of green for a texture read and of blue for four hashes.
  const STEP = 4;
  const counted = (text) => {
    // `texture(…)` becomes `(reads += 1., texture(…))`, inside out.
    const call = /\b(texture|textureLod|textureGrad|texelFetch)\(/g;
    let out = "", from = 0;
    for (let m; (m = call.exec(text)); ) {
      let end = call.lastIndex;
      for (let depth = 1; depth; end++) depth += { "(": 1, ")": -1 }[text[end]] ?? 0;
      out += `${text.slice(from, m.index)}(reads += 1., ${m[0]}${counted(text.slice(call.lastIndex, end))})`;
      from = call.lastIndex = end;
    }
    return out + text.slice(from);
  };
  const sources = new WeakMap();
  gl.shaderSource = function (shader, text) {
    const out = /layout\(location = 0\) out vec4 (\w+);/.exec(text)?.[1];
    if (out && real.getShaderParameter.call(this, shader, this.SHADER_TYPE) === this.FRAGMENT_SHADER)
      text = counted(text)
        .replace(/^float cloud_hash\(.*\{$/m, "$& hashes += 1.;")
        .replace(/^precision highp int;$/m, "$&\nuniform bool censusAll;\nfloat reads = 0., hashes = 0.;")
        .replace(/\bdiscard;/g, "{ if (!censusAll) discard; }")
        .replace("void main()", "uniform float census;\nvoid shade()")
        + `\nvoid main() { shade(); if (census > 0.) ${out} = censusAll ? vec4(0., 0., census * 0.5, 0.) : vec4(census, reads / 255., hashes / 1020., 0.); }\n`;
    sources.set(shader, text);
    return real.shaderSource.call(this, shader, text);
  };
  // Naga keeps no entry point names. What `main` calls tells them apart.
  const called = (text) => {
    const body = text.slice(text.search(/void (main|shade)\(\)/));
    const own = new Set([...text.matchAll(/^\w+ (\w+)\(.*\) \{$/gm)].map((m) => m[1]));
    return [...new Set([...body.matchAll(/\b(\w+)\(/g)].map((m) => m[1]).filter((n) => own.has(n) && n !== "main" && n !== "shade"))].slice(0, 3);
  };
  const names = new WeakMap();
  let programs = 0;
  gl.linkProgram = function (program) {
    const texts = real.getAttachedShaders.call(this, program).map((s) => sources.get(s));
    const [vertex, fragment] = [texts.find((t) => t.includes("gl_Position")), texts.find((t) => !t.includes("gl_Position"))];
    names.set(program, {
      id: ++programs, vertex: called(vertex).join("+"), fragment: called(fragment).join("+"),
      samplers: (fragment.match(/^uniform .*sampler/gm) ?? []).length, bytes: fragment.length,
    });
    return real.linkProgram.call(this, program);
  };
  let frame = null;
  const resolved = {};
  const covered = (ctx, w, h) => {
    const [read, draw] = [ctx.getParameter(ctx.READ_FRAMEBUFFER_BINDING), ctx.getParameter(ctx.DRAW_FRAMEBUFFER_BINDING)];
    const pack = ctx.getParameter(ctx.PIXEL_PACK_BUFFER_BINDING);
    const scissor = ctx.isEnabled(ctx.SCISSOR_TEST);
    if (resolved.w !== w || resolved.h !== h) {
      Object.assign(resolved, { w, h, fbo: real.createFramebuffer.call(ctx), rb: real.createRenderbuffer.call(ctx), px: new Uint8Array(w * h * 4) });
      real.bindRenderbuffer.call(ctx, ctx.RENDERBUFFER, resolved.rb);
      real.renderbufferStorage.call(ctx, ctx.RENDERBUFFER, ctx.RGBA8, w, h);
      real.bindFramebuffer.call(ctx, ctx.DRAW_FRAMEBUFFER, resolved.fbo);
      real.framebufferRenderbuffer.call(ctx, ctx.DRAW_FRAMEBUFFER, ctx.COLOR_ATTACHMENT0, ctx.RENDERBUFFER, resolved.rb);
    }
    if (scissor) real.disable.call(ctx, ctx.SCISSOR_TEST);
    real.bindFramebuffer.call(ctx, ctx.READ_FRAMEBUFFER, draw);
    real.bindFramebuffer.call(ctx, ctx.DRAW_FRAMEBUFFER, resolved.fbo);
    real.blitFramebuffer.call(ctx, 0, 0, w, h, 0, 0, w, h, ctx.COLOR_BUFFER_BIT, ctx.NEAREST);
    real.bindFramebuffer.call(ctx, ctx.READ_FRAMEBUFFER, resolved.fbo);
    real.bindBuffer.call(ctx, ctx.PIXEL_PACK_BUFFER, null);
    real.readPixels.call(ctx, 0, 0, w, h, ctx.RGBA, ctx.UNSIGNED_BYTE, resolved.px);
    real.bindBuffer.call(ctx, ctx.PIXEL_PACK_BUFFER, pack);
    real.bindFramebuffer.call(ctx, ctx.READ_FRAMEBUFFER, read);
    real.bindFramebuffer.call(ctx, ctx.DRAW_FRAMEBUFFER, draw);
    if (scissor) real.enable.call(ctx, ctx.SCISSOR_TEST);
    const sum = [0, 0, 0];
    for (let i = 0; i < resolved.px.length; i += 4) for (let k = 0; k < 3; k++) sum[k] += resolved.px[i + k];
    return [sum[0] / STEP, sum[1], sum[2] * 4];
  };
  for (const name of Object.keys(real).filter((n) => /^(buffer|tex)(Sub)?(Data|Image)/.test(n)))
    gl[name] = function (...given) {
      if (frame) frame.uploads += given.reduce((n, a) => Math.max(n, a?.byteLength ?? 0), 0);
      return real[name].apply(this, given);
    };
  for (const name of ["clearBufferfv", "bindFramebuffer"])
    gl[name] = function (...given) {
      if (frame) frame.total = [0, 0, 0];
      return real[name].apply(this, given);
    };
  for (const name of Object.keys(real).filter((n) => /^draw(Arrays|Elements|RangeElements)/.test(n)))
    gl[name] = function (...given) {
      if (!frame) return real[name].apply(this, given);
      const program = this.getParameter(this.CURRENT_PROGRAM);
      const vertices = given[name.startsWith("drawArrays") ? 2 : name === "drawRangeElements" ? 3 : 1] * (name.endsWith("Instanced") ? given.at(-1) : 1);
      const [, , w, h] = this.getParameter(this.VIEWPORT);
      const main = this.getParameter(this.SAMPLES) > 1;
      const colour = this.getParameter(this.DRAW_FRAMEBUFFER_BINDING) === null
        || this.getFramebufferAttachmentParameter(this.DRAW_FRAMEBUFFER, this.COLOR_ATTACHMENT0, this.FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE) !== this.NONE;
      const pass = main ? "scene" : colour ? `${w}x${h}` : "shadow";
      const uniform = main && this.getUniformLocation(program, "census");
      let [pixels, reads, hashes] = [colour && !main ? w * h : 0, 0, 0];
      let run;
      if (uniform) {
        const blend = this.isEnabled(this.BLEND);
        const func = [this.BLEND_SRC_RGB, this.BLEND_DST_RGB, this.BLEND_SRC_ALPHA, this.BLEND_DST_ALPHA].map((p) => this.getParameter(p));
        const equation = [this.BLEND_EQUATION_RGB, this.BLEND_EQUATION_ALPHA].map((p) => this.getParameter(p));
        real.uniform1f.call(this, uniform, STEP / 255);
        real.enable.call(this, this.BLEND);
        real.blendFunc.call(this, this.ONE, this.ONE);
        real.blendEquation.call(this, this.FUNC_ADD);
        // A shader that discards also counts the pixels it ran for, in blue, by
        // drawing without depth first. With --cards,
        // instanced quads go one by one, as they hide each other within a draw.
        const all = this.getUniformLocation(program, "censusAll");
        const twice = (...one) => {
          const depth = this.getParameter(this.DEPTH_WRITEMASK);
          real.uniform1i.call(this, all, 1);
          real.depthMask.call(this, false);
          real[name].apply(this, one);
          real.depthMask.call(this, depth);
          real.uniform1i.call(this, all, 0);
          real[name].apply(this, one);
        };
        if (!all) real[name].apply(this, given);
        else if (!window.cards || name !== "drawElementsInstanced") twice(...given);
        else {
          const [mode, count, type, offset, instances] = given;
          const size = type === this.UNSIGNED_INT ? 4 : 2;
          const attributes = [...Array(this.getParameter(this.MAX_VERTEX_ATTRIBS)).keys()]
            .filter((i) => this.getVertexAttrib(i, this.VERTEX_ATTRIB_ARRAY_ENABLED) && this.getVertexAttrib(i, this.VERTEX_ATTRIB_ARRAY_DIVISOR))
            .map((i) => [i, this.getVertexAttrib(i, this.VERTEX_ATTRIB_ARRAY_BUFFER_BINDING), ...["SIZE", "TYPE", "NORMALIZED", "STRIDE"]
              .map((n) => this.getVertexAttrib(i, this[`VERTEX_ATTRIB_ARRAY_${n}`])), this.getVertexAttribOffset(i, this.VERTEX_ATTRIB_ARRAY_POINTER)]);
          // In a vertex array of its own: wgpu trusts the state it left.
          const [bound, indices, theirs] = [this.ARRAY_BUFFER_BINDING, this.ELEMENT_ARRAY_BUFFER_BINDING, this.VERTEX_ARRAY_BINDING].map((n) => this.getParameter(n));
          const own = real.createVertexArray.call(this);
          real.bindVertexArray.call(this, own);
          real.bindBuffer.call(this, this.ELEMENT_ARRAY_BUFFER, indices);
          for (const [i] of attributes) {
            real.enableVertexAttribArray.call(this, i);
            real.vertexAttribDivisor.call(this, i, 1);
          }
          for (let k = 0; k < instances; k++) {
            for (const [i, buffer, n, kind, normalized, stride, start] of attributes) {
              real.bindBuffer.call(this, this.ARRAY_BUFFER, buffer);
              real.vertexAttribPointer.call(this, i, n, kind, normalized, stride, start + k * stride);
            }
            for (let at = 0; at < count; at += 6) twice(mode, 6, type, offset + at * size, 1);
          }
          real.bindVertexArray.call(this, theirs);
          real.deleteVertexArray.call(this, own);
          real.bindBuffer.call(this, this.ARRAY_BUFFER, bound);
        }
        if (!blend) real.disable.call(this, this.BLEND);
        real.blendFuncSeparate.call(this, ...func);
        real.blendEquationSeparate.call(this, ...equation);
        real.uniform1f.call(this, uniform, 0);
        const total = covered(this, w, h);
        [pixels, reads, hashes] = total.map((n, i) => n - frame.total[i]);
        if (all) [run, hashes] = [hashes / 8, 0];
        frame.total = total;
        frame.size = [w, h];
      } else real[name].apply(this, given);
      frame.draws.push({ ...names.get(program), pass, vertices, pixels, reads, hashes, run: run ?? pixels });
    };
  // Counts the next frame that draws.
  window.census = () => new Promise((resolve) => {
    const step = () => requestAnimationFrame(() => {
      if (frame?.draws.length) {
        const done = frame;
        frame = null;
        return resolve(done);
      }
      frame ??= { draws: [], total: [0, 0, 0], uploads: 0 };
      step();
    });
    step();
  });
} });
const all = {};
try {
  await page.evaluate((on) => { window.cards = on; }, cards);
  for (const time of times) {
    await seek(page, time);
    await page.waitForTimeout(4000);
    if (o.zoom) await frameCamera(page, scene, o);
    await settle();
    const count = page.evaluate(() => window.census());
    await page.locator(".rp-play").click();
    const { draws, size, uploads } = await count;
    await page.locator(".rp-play").click();
    check();
    if (!size) throw Error("No multisampled scene to count. The GPU census needs full detail and 4× MSAA.");
    const rows = new Map();
    for (const d of draws) {
      const key = `${d.pass} ${d.id}`;
      const row = rows.get(key) ?? { ...d, draws: 0, vertices: 0, pixels: 0, reads: 0, hashes: 0, run: 0 };
      row.draws++;
      row.vertices += d.vertices;
      for (const n of ["pixels", "reads", "hashes", "run"]) row[n] += Math.round(d[n]);
      rows.set(key, row);
    }
    const list = [...rows.values()].filter((r) => !cards || r.run > r.pixels);
    const sum = (field, of = list) => of.reduce((n, r) => n + r[field], 0);
    const screens = (field) => Number((sum(field, list.filter((r) => r.pass === "scene")) / (size[0] * size[1])).toFixed(2));
    const result = { time, size, overdraw: screens("pixels"), reads: screens("reads"), hashes: screens("hashes"), draws: sum("draws"), vertices: sum("vertices"), uploadKB: Math.round(uploads / 1024), programs: list };
    all[time] = result;
    console.log(`${time} s: ${size.join("x")}, overdraw ${result.overdraw}, ${result.reads} reads and ${result.hashes} hashes per pixel, ${result.draws} draws, ${result.vertices} vertices, ${result.uploadKB} KB uploaded`);
    console.log(["pass", "draws", "vertices", "screens", "run", "reads", "hashes", "shader kB", "program"].map((h, i) => (i ? h.padStart(9) : h.padEnd(9))).join(" "));
    for (const r of list.toSorted((a, b) => b.pixels - a.pixels || b.vertices - a.vertices))
      console.log([r.pass.padEnd(9), r.draws, r.vertices, (r.pixels / (size[0] * size[1])).toFixed(3), (r.run / (size[0] * size[1])).toFixed(3), ...[r.reads, r.hashes].map((n) => (r.pass === "scene" && r.pixels ? n / r.pixels : 0).toFixed(1)), (r.bytes / 1024).toFixed(0)]
        .map((v) => String(v).padStart(9)).join(" ") + `  ${r.id} ${r.vertex} | ${r.fragment}`);
  }
} finally {
  await browser.close();
}
if (o.flag("json")) writeFileSync(o.flag("json"), JSON.stringify(all, null, 1));
