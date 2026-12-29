import { describe, expect, it } from "vitest";
import { createHandler } from "./worker.js";

const ORIGIN = "https://denysvitali.github.io";
const HASH64 = "a".repeat(64);
const HASH20 = "b".repeat(20);
const PACK = `tiles-v1-${HASH64}-0.zst`;
const SIGNED = "https://release-assets.githubusercontent.com/asset/123?sig=ok";

function mockFetch(responses) {
  const calls = [];
  const fn = async (url, init = {}) => {
    calls.push({ url: String(url), method: init.method ?? "GET", headers: new Headers(init.headers), redirect: init.redirect });
    const next = responses.shift();
    if (!next) throw Error(`Unexpected fetch to ${url}`);
    return typeof next === "function" ? next(url, init) : next;
  };
  return { fn, calls };
}

describe("maps-proxy worker", () => {
  it("answers OPTIONS preflight for allowed origins and blocks foreign ones", async () => {
    const handle = createHandler();
    const ok = await handle(new Request(`https://proxy.test/${PACK}`, { method: "OPTIONS", headers: { Origin: ORIGIN } }));
    expect(ok.status).toBe(204);
    expect(ok.headers.get("Access-Control-Allow-Origin")).toBe(ORIGIN);
    expect(ok.headers.get("Access-Control-Allow-Headers")).toContain("Range");
    expect(ok.headers.get("Access-Control-Expose-Headers")).toContain("Content-Range");
    expect(ok.headers.get("Access-Control-Max-Age")).toBe("86400");

    const local = await handle(new Request(`https://proxy.test/${PACK}`, { method: "OPTIONS", headers: { Origin: "http://localhost:5173" } }));
    expect(local.status).toBe(204);
    expect(local.headers.get("Access-Control-Allow-Origin")).toBe("http://localhost:5173");

    const bad = await handle(new Request(`https://proxy.test/${PACK}`, { method: "OPTIONS", headers: { Origin: "https://evil.example" } }));
    expect(bad.status).toBe(403);
  });

  it("only proxies valid release map pack filenames", async () => {
    const { fn } = mockFetch([]);
    const handle = createHandler({ fetchImpl: fn });
    for (const bad of ["site.tar", "../secret", "rolling.fsdmap/extra", "archive-v1-abc.sha256", ""]) {
      const res = await handle(new Request(`https://proxy.test/${bad}`, { headers: { Origin: ORIGIN } }));
      expect(res.status, bad).toBe(404);
    }
  });

  it("forwards byte ranges, caches immutable redirects, and sets CORS + immutable cache headers", async () => {
    const { fn, calls } = mockFetch([
      new Response(null, { status: 302, headers: { Location: SIGNED } }),
      new Response(new Uint8Array([1, 2, 3, 4]), {
        status: 206,
        headers: { "Content-Range": "bytes 10-13/100", "Content-Length": "4", ETag: '"e1"' },
      }),
      // Second range reuses the cached redirect without hitting github.com again.
      new Response(new Uint8Array([5, 6]), {
        status: 206,
        headers: { "Content-Range": "bytes 20-21/100", "Content-Length": "2" },
      }),
    ]);
    const handle = createHandler({ fetchImpl: fn });

    const r1 = await handle(new Request(`https://proxy.test/${PACK}`, { headers: { Origin: ORIGIN, Range: "bytes=10-13" } }));
    expect(r1.status).toBe(206);
    expect(r1.headers.get("Access-Control-Allow-Origin")).toBe(ORIGIN);
    expect(r1.headers.get("Content-Range")).toBe("bytes 10-13/100");
    expect(r1.headers.get("Cache-Control")).toBe("public, max-age=31536000, immutable");
    expect(new Uint8Array(await r1.arrayBuffer())).toEqual(new Uint8Array([1, 2, 3, 4]));

    const r2 = await handle(new Request(`https://proxy.test/${PACK}`, { headers: { Origin: ORIGIN, Range: "bytes=20-21" } }));
    expect(r2.status).toBe(206);
    expect(new Uint8Array(await r2.arrayBuffer())).toEqual(new Uint8Array([5, 6]));

    expect(calls).toHaveLength(3);
    expect(calls[0].url).toBe(`https://github.com/denysvitali/fsdviz/releases/download/maps/${PACK}`);
    expect(calls[1].url).toBe(SIGNED);
    expect(calls[1].headers.get("Range")).toBe("bytes=10-13");
    expect(calls[1].headers.get("Accept-Encoding")).toBe("identity");
    expect(calls[2].url).toBe(SIGNED);
    expect(calls[2].headers.get("Range")).toBe("bytes=20-21");
  });

  it("refreshes an expired signed redirect once and does not cache channel redirects", async () => {
    const signed2 = "https://release-assets.githubusercontent.com/asset/123?sig=fresh";
    const { fn, calls } = mockFetch([
      new Response(null, { status: 302, headers: { Location: SIGNED } }),
      new Response("expired", { status: 403 }),
      new Response(null, { status: 302, headers: { Location: signed2 } }),
      new Response(new Uint8Array([9, 8]), { status: 200, headers: { "Content-Length": "2" } }),
    ]);
    const handle = createHandler({ fetchImpl: fn });
    const snap = await handle(new Request(`https://proxy.test/snapshot-${HASH20}.pb`, { headers: { Origin: ORIGIN } }));
    expect(snap.status).toBe(200);
    expect(new Uint8Array(await snap.arrayBuffer())).toEqual(new Uint8Array([9, 8]));
    expect(calls.map((c) => c.url)).toEqual([
      `https://github.com/denysvitali/fsdviz/releases/download/maps/snapshot-${HASH20}.pb`,
      SIGNED,
      `https://github.com/denysvitali/fsdviz/releases/download/maps/snapshot-${HASH20}.pb`,
      signed2,
    ]);
  });

  it("rejects malformed ranges, untrusted redirects, and whole-file 200 replies to range requests", async () => {
    const { fn } = mockFetch([
      new Response(null, { status: 302, headers: { Location: "https://evil.example/file" } }),
      new Response(null, { status: 302, headers: { Location: SIGNED } }),
      new Response("too much", { status: 200 }),
    ]);
    const handle = createHandler({ fetchImpl: fn });

    const badRange = await handle(new Request(`https://proxy.test/${PACK}`, { headers: { Origin: ORIGIN, Range: "bytes=-100" } }));
    expect(badRange.status).toBe(416);

    const badRedir = await handle(new Request(`https://proxy.test/rolling.fsdmap`, { headers: { Origin: ORIGIN } }));
    expect(badRedir.status).toBe(502);

    const ignoredRange = await handle(new Request(`https://proxy.test/${PACK}`, { headers: { Origin: ORIGIN, Range: "bytes=0-3" } }));
    expect(ignoredRange.status).toBe(502);
  });

  it("enforces DAILY_LIMIT and resets on the next UTC day", async () => {
    let clock = Date.parse("2026-12-29T23:59:59Z");
    const { fn } = mockFetch([
      new Response(null, { status: 302, headers: { Location: SIGNED } }),
      new Response(new Uint8Array([1]), { status: 200 }),
      new Response(null, { status: 302, headers: { Location: SIGNED } }),
      new Response(new Uint8Array([2]), { status: 200 }),
    ]);
    const handle = createHandler({ fetchImpl: fn, now: () => clock });
    const env = { DAILY_LIMIT: "1" };

    expect((await handle(new Request("https://proxy.test/rolling.fsdmap", { headers: { Origin: ORIGIN } }), env)).status).toBe(200);
    expect((await handle(new Request("https://proxy.test/rolling.fsdmap", { headers: { Origin: ORIGIN } }), env)).status).toBe(429);

    clock = Date.parse("2026-12-30T00:00:00Z");
    expect((await handle(new Request("https://proxy.test/rolling.fsdmap", { headers: { Origin: ORIGIN } }), env)).status).toBe(200);
  });
});
