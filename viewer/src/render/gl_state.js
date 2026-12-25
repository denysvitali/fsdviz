// wgpu sets most WebGL state again before every pass and draw, and each call
// costs the page and the browser's GPU process time. This drops those that
// change nothing. Everything has to go through `gl` from here on. What was set
// before is unknown, so the first call always counts.

const READ_FRAMEBUFFER = 0x8ca8;
/** DEPTH_ATTACHMENT, STENCIL_ATTACHMENT and DEPTH_STENCIL_ATTACHMENT. */
const DEPTHS = [0x8d00, 0x8d20, 0x821a];
const TEXTURE_MAX_LEVEL = 0x813d, TEXTURE_BASE_LEVEL = 0x813c;
const ARRAY_BUFFER = 0x8892;

export function dropRepeats(gl) {
  // Looked up per call: the benchmark counts calls on the prototype.
  const own = Object.getPrototypeOf(gl);
  const override = (name, call) => Object.defineProperty(gl, name, { value: call, configurable: true });

  const enabled = new Map();
  override("enable", (cap) => {
    if (enabled.get(cap) === true) return;
    enabled.set(cap, true);
    own.enable.call(gl, cap);
  });
  override("disable", (cap) => {
    if (enabled.get(cap) === false) return;
    enabled.set(cap, false);
    own.disable.call(gl, cap);
  });

  let unit; // unknown until the first activeTexture
  const bound = []; // by unit: target → texture
  const samplers = [];
  let levels = new WeakMap(); // texture → its base and highest level
  override("activeTexture", (next) => {
    if (unit === next) return;
    unit = next;
    own.activeTexture.call(gl, next);
  });
  override("bindTexture", (target, texture) => {
    if (unit !== undefined) {
      const slot = bound[unit] ??= new Map();
      if (slot.get(target) === texture) return;
      slot.set(target, texture);
    }
    own.bindTexture.call(gl, target, texture);
  });
  override("texParameteri", (target, name, value) => {
    if (name === TEXTURE_BASE_LEVEL || name === TEXTURE_MAX_LEVEL) {
      const texture = bound[unit]?.get(target);
      if (texture) {
        let known = levels.get(texture);
        if (!known) levels.set(texture, known = {});
        if (known[name] === value) return;
        known[name] = value;
      } else levels = new WeakMap(); // it changes a texture bound before
    }
    own.texParameteri.call(gl, target, name, value);
  });
  // Deleting an object also unbinds it.
  override("deleteTexture", (texture) => {
    for (const slot of bound) slot?.forEach((held, target) => { if (held === texture) slot.delete(target); });
    own.deleteTexture.call(gl, texture);
  });
  override("bindSampler", (index, sampler) => {
    if (samplers[index] === sampler) return;
    samplers[index] = sampler;
    own.bindSampler.call(gl, index, sampler);
  });
  override("deleteSampler", (sampler) => {
    samplers.length = 0;
    own.deleteSampler.call(gl, sampler);
  });

  // The buffer of the next vertexAttribPointer. Index buffers belong to the
  // vertex array and always pass.
  let vertices;
  override("bindBuffer", (target, buffer) => {
    if (target === ARRAY_BUFFER) {
      if (vertices === buffer) return;
      vertices = buffer;
    }
    own.bindBuffer.call(gl, target, buffer);
  });
  override("deleteBuffer", (buffer) => {
    vertices = undefined;
    own.deleteBuffer.call(gl, buffer);
  });
  const arrays = [], divisors = []; // of the current vertex array
  override("bindVertexArray", (array) => {
    arrays.length = divisors.length = 0;
    own.bindVertexArray.call(gl, array);
  });
  override("deleteVertexArray", (array) => {
    arrays.length = divisors.length = 0;
    own.deleteVertexArray.call(gl, array);
  });
  override("enableVertexAttribArray", (index) => {
    if (arrays[index] === true) return;
    arrays[index] = true;
    own.enableVertexAttribArray.call(gl, index);
  });
  override("disableVertexAttribArray", (index) => {
    if (arrays[index] === false) return;
    arrays[index] = false;
    own.disableVertexAttribArray.call(gl, index);
  });
  override("vertexAttribDivisor", (index, divisor) => {
    if (divisors[index] === divisor) return;
    divisors[index] = divisor;
    own.vertexAttribDivisor.call(gl, index, divisor);
  });

  // Every pass first detaches all that could be attached. Only that is
  // dropped, and only where nothing was attached since the last time.
  let drawing; // unknown until the first bindFramebuffer
  let empty = new WeakMap(); // framebuffer → attachments known to be empty
  override("bindFramebuffer", (target, framebuffer) => {
    if (target !== READ_FRAMEBUFFER) drawing = framebuffer;
    own.bindFramebuffer.call(gl, target, framebuffer);
  });
  override("deleteFramebuffer", (framebuffer) => {
    if (drawing === framebuffer) drawing = null;
    own.deleteFramebuffer.call(gl, framebuffer);
  });
  const attaches = (name, objectAt) => override(name, (...args) => {
    const [target, attachment] = args;
    // Whatever is bound to read may also be drawn to.
    if (target === READ_FRAMEBUFFER || drawing === undefined) empty = new WeakMap();
    else if (drawing) {
      let known = empty.get(drawing);
      if (!known) empty.set(drawing, known = new Set());
      if (args[objectAt]) {
        known.delete(attachment);
        // These three overlap.
        if (DEPTHS.includes(attachment)) for (const each of DEPTHS) known.delete(each);
      } else {
        if (known.has(attachment)) return;
        known.add(attachment);
      }
    }
    own[name].apply(gl, args);
  });
  attaches("framebufferTexture2D", 3);
  attaches("framebufferTextureLayer", 2);
  attaches("framebufferRenderbuffer", 3);
}
