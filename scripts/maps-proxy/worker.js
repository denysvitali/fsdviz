// Cloudflare Worker CORS + byte-range proxy for GitHub Releases map packs.
// Deploy on Cloudflare's Free plan ($0 hard ceiling) and point repo variable
// MAPS_URL at https://<worker-host>/rolling.fsdmap (see docs/hosting.md).

const ASSET = /^(?:[a-z0-9_-]+\.fsdmap|snapshot-[0-9a-f]{20}\.pb|tiles-v1-[0-9a-f]{64}-\d+\.zst|regions-v1-[0-9a-f]{20}-\d+\.zst)$/;
const RANGE = /^bytes=\d+-\d+$/;
const REDIRECT_TTL_MS = 10 * 60 * 1000;
const MAX_REDIRECTS = 128;

const DEFAULT_REPO = "denysvitali/fsdviz";
const DEFAULT_TAG = "maps";
const DEFAULT_ORIGINS = ["https://denysvitali.github.io"];
const DEFAULT_DAILY_LIMIT = 10_000;

function isAllowedOrigin(origin, allowed) {
  if (!origin) return true;
  if (allowed.includes("*")) return true;
  if (allowed.includes(origin)) return true;
  try {
    const u = new URL(origin);
    return u.protocol === "http:" && (u.hostname === "localhost" || u.hostname === "127.0.0.1");
  } catch {
    return false;
  }
}

function isTrustedRedirect(location) {
  try {
    const u = new URL(location);
    return u.protocol === "https:" && (u.hostname === "githubusercontent.com" || u.hostname.endsWith(".githubusercontent.com"));
  } catch {
    return false;
  }
}

function corsHeaders(origin, allowed) {
  const headers = new Headers({
    "Access-Control-Allow-Methods": "GET, HEAD, OPTIONS",
    "Access-Control-Allow-Headers": "Range, If-None-Match, If-Modified-Since",
    "Access-Control-Expose-Headers": "Content-Range, Content-Length, Accept-Ranges, ETag",
    "Access-Control-Max-Age": "86400",
    Vary: "Origin",
  });
  if (origin) {
    headers.set("Access-Control-Allow-Origin", allowed.includes("*") ? "*" : origin);
  }
  return headers;
}

export function createHandler({ fetchImpl = fetch, now = () => Date.now() } = {}) {
  /** @type {Map<string, { url: string, expires: number }>} */
  const redirects = new Map();
  let day = "";
  let count = 0;

  async function resolveAsset(repo, tag, file, immutable) {
    const key = `${repo}/${tag}/${file}`;
    const t = now();
    if (immutable) {
      const cached = redirects.get(key);
      if (cached && cached.expires > t) return cached.url;
      redirects.delete(key);
    }
    const releaseUrl = `https://github.com/${repo}/releases/download/${tag}/${file}`;
    const res = await fetchImpl(releaseUrl, {
      method: "GET",
      redirect: "manual",
      headers: { "User-Agent": "fsdviz-maps-proxy" },
    });
    if (res.status < 300 || res.status >= 400) {
      await res.body?.cancel?.();
      return { status: res.status === 404 ? 404 : 502 };
    }
    const location = res.headers.get("location");
    await res.body?.cancel?.();
    if (!location || !isTrustedRedirect(location)) return { status: 502 };
    if (immutable) {
      if (redirects.size >= MAX_REDIRECTS) redirects.delete(redirects.keys().next().value);
      redirects.set(key, { url: location, expires: t + REDIRECT_TTL_MS });
    }
    return location;
  }

  return async function handle(request, env = {}) {
    const allowed = (env.ALLOWED_ORIGINS ?? DEFAULT_ORIGINS.join(","))
      .split(",")
      .map((s) => s.trim())
      .filter(Boolean);
    const origin = request.headers.get("Origin");
    if (!isAllowedOrigin(origin, allowed)) {
      return new Response("Forbidden origin", { status: 403 });
    }
    const cors = corsHeaders(origin, allowed);

    if (request.method === "OPTIONS") {
      return new Response(null, { status: 204, headers: cors });
    }
    if (request.method !== "GET" && request.method !== "HEAD") {
      cors.set("Allow", "GET, HEAD, OPTIONS");
      return new Response("Method not allowed", { status: 405, headers: cors });
    }

    const limit = Number(env.DAILY_LIMIT ?? DEFAULT_DAILY_LIMIT);
    if (Number.isFinite(limit) && limit > 0) {
      const today = new Date(now()).toISOString().slice(0, 10);
      if (today !== day) {
        day = today;
        count = 0;
      }
      if (count >= limit) {
        cors.set("Retry-After", "3600");
        return new Response("Daily request cap reached", { status: 429, headers: cors });
      }
      count++;
    }

    const path = new URL(request.url).pathname.replace(/^\/+/, "");
    if (!ASSET.test(path)) {
      return new Response("Not found", { status: 404, headers: cors });
    }

    const range = request.headers.get("Range");
    if (range !== null && !RANGE.test(range)) {
      return new Response("Invalid Range", { status: 416, headers: cors });
    }

    const repo = env.GITHUB_REPO || DEFAULT_REPO;
    const tag = env.RELEASE_TAG || DEFAULT_TAG;
    const immutable = !path.endsWith(".fsdmap");

    const fetchUpstream = async (fresh) => {
      if (fresh) redirects.delete(`${repo}/${tag}/${path}`);
      const target = await resolveAsset(repo, tag, path, immutable);
      if (typeof target !== "string") return new Response("Upstream error", { status: target.status, headers: cors });
      const reqHeaders = new Headers({
        "Accept-Encoding": "identity",
        "User-Agent": "fsdviz-maps-proxy",
      });
      if (range) reqHeaders.set("Range", range);
      else {
        const inm = request.headers.get("If-None-Match");
        if (inm) reqHeaders.set("If-None-Match", inm);
      }
      return fetchImpl(target, { method: request.method, headers: reqHeaders });
    };

    let upstream = await fetchUpstream(false);
    // A cached SAS URL may have expired or been replaced; resolve once more.
    if (immutable && (upstream.status === 403 || upstream.status === 404)) {
      await upstream.body?.cancel?.();
      upstream = await fetchUpstream(true);
    }

    // Never stream a full pack when the caller asked for a byte range.
    if (range && upstream.status === 200) {
      await upstream.body?.cancel?.();
      return new Response("Upstream ignored Range", { status: 502, headers: cors });
    }

    const headers = new Headers(cors);
    headers.set("Content-Type", "application/octet-stream");
    headers.set("Accept-Ranges", "bytes");
    headers.set("Cache-Control", immutable ? "public, max-age=31536000, immutable" : "public, max-age=60");
    for (const h of ["Content-Length", "Content-Range", "ETag", "Last-Modified"]) {
      const v = upstream.headers.get(h);
      if (v !== null) headers.set(h, v);
    }
    return new Response(request.method === "HEAD" ? null : upstream.body, {
      status: upstream.status,
      headers,
    });
  };
}

const handler = createHandler();

export default {
  fetch(request, env) {
    return handler(request, env);
  },
};
