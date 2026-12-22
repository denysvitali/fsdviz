export interface CompressedPage {
  size: number;
  deflate: Blob;
}

export async function inflatePage(page: CompressedPage): Promise<Uint8Array<ArrayBuffer>> {
  // Bound expansion before passing any bytes to the typed decoder.
  const { size, deflate } = page;
  if (!Number.isSafeInteger(size) || size < 1 || size > (64 << 20) || !(deflate instanceof Blob) || deflate.size >= size)
    throw Error("Invalid cache page");
  const out = new Uint8Array(size);
  const stream = deflate.stream().pipeThrough(new DecompressionStream("deflate"));
  const reader = stream.getReader();
  let offset = 0;
  try {
    for (;;) {
      const { done, value } = await reader.read();
      if (done) break;
      out.set(value, offset);
      offset += value.length;
    }
  } finally {
    await reader.cancel();
  }
  if (offset !== size) throw Error("Truncated cache page");
  return out;
}
