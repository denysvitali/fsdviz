const COMPILE_STATUS = 0x8b81, LINK_STATUS = 0x8b82;

/**
 * wgpu asks how a shader compiled before it hands over the next one, so the
 * browser can't compile both of a pipeline at once. A program with a broken
 * shader doesn't link either: answer then. Replaces methods of `gl` itself.
 */
export function compileTogether(gl) {
  const own = Object.getPrototypeOf(gl);
  gl.getShaderParameter = (shader, name) => name === COMPILE_STATUS || own.getShaderParameter.call(gl, shader, name);
  gl.getShaderInfoLog = () => "";
  gl.getProgramInfoLog = (program) => {
    const log = own.getProgramInfoLog.call(gl, program);
    if (own.getProgramParameter.call(gl, program, LINK_STATUS)) return log;
    const shaders = own.getAttachedShaders.call(gl, program) ?? [];
    return [log, ...shaders.map((shader) => own.getShaderInfoLog.call(gl, shader))].filter(Boolean).join("\n");
  };
}
