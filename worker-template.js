// Sliding-window rate limiter (per Worker isolate, best-effort).
// 30 requests per 60s per IP. Prunes itself to bound memory.
const RL_WINDOW_MS = 60000;
const RL_MAX = 30;
const RL_BUCKETS = new Map();
function rateLimited(ip) {
  const now = Date.now();
  let arr = RL_BUCKETS.get(ip);
  if (!arr) { arr = []; RL_BUCKETS.set(ip, arr); }
  while (arr.length && now - arr[0] >= RL_WINDOW_MS) arr.shift();
  if (arr.length >= RL_MAX) return true;
  arr.push(now);
  if (RL_BUCKETS.size > 5000) {
    for (const [k, v] of RL_BUCKETS) { if (!v.length || now - v[v.length - 1] >= RL_WINDOW_MS) RL_BUCKETS.delete(k); if (RL_BUCKETS.size <= 4000) break; }
  }
  return false;
}

// Last-good ADS-B cache (per Worker isolate). When every upstream is down,
// serve the most recent successful list flagged stale instead of an empty
// scope — 60s-old positions beat a blank scope, and the frontend shows a
// STALE pill instead of flipping to DEGRADED on every busy poll.
let ADS_CACHE = null; // {key, ac, ts}

export default {
  async fetch(request, env) {
    const url = new URL(request.url);
    const ALLOWED_ORIGIN = "https://fire.xyqen.com";
    const origin = request.headers.get("Origin") || "";
    const corsOrigin = origin === ALLOWED_ORIGIN ? ALLOWED_ORIGIN : "";
    const cors = {
      "Access-Control-Allow-Origin": corsOrigin,
      "Access-Control-Allow-Methods": "GET, OPTIONS",
      "Access-Control-Allow-Headers": "Content-Type",
      "Vary": "Origin",
    };
    const secHeaders = {
      "X-Content-Type-Options": "nosniff",
      "X-Frame-Options": "SAMEORIGIN",
      "Referrer-Policy": "no-referrer",
      "Permissions-Policy": "geolocation=(self), camera=(), microphone=()",
    };

    if (request.method === "OPTIONS") {
      return new Response(null, { status: 204, headers: { ...cors, ...secHeaders } });
    }

    if (url.pathname === "/api/health") {
      return new Response(JSON.stringify({ ok: true, service: "fire", ts: Date.now() }), {
        headers: { "content-type": "application/json", "cache-control": "no-store", ...cors, ...secHeaders },
      });
    }

    if (url.pathname === "/api/adsb") {
      // Best-effort per-isolate rate limit: 30 req/min per IP. The zone's
      // http_ratelimit phase only allows 1 rule (already used by the auth
      // burst rule), so this in-worker check is the second layer. The
      // legitimate frontend polls every 10s (6/min), far under the cap.
      const ip = request.headers.get("cf-connecting-ip") || "unknown";
      if (rateLimited(ip)) {
        return new Response(JSON.stringify({ error: "rate limited", ac: [] }), {
          status: 429,
          headers: { "content-type": "application/json", "cache-control": "no-store", "Retry-After": "60", ...cors, ...secHeaders },
        });
      }
      const lat = url.searchParams.get("lat");
      const lon = url.searchParams.get("lon");
      const dist = url.searchParams.get("dist") || "150";
      if (!lat || !lon) {
        return new Response(JSON.stringify({ error: "lat and lon required", ac: [] }), {
          status: 400,
          headers: { "content-type": "application/json", "cache-control": "no-store", ...cors, ...secHeaders },
        });
      }
      // Upstream endpoints come from Worker environment variables (set at deploy
      // time). No upstream hostname or API key is hardcoded in this source.
      // Each upstream gets a hard 2.5s timeout: a hung upstream (observed
      // Dec 6 — an upstream blackholing Cloudflare egress hung the whole
      // handler, /api/adsb never answered) must not stall the response.
      // An upstream that answers with an EMPTY aircraft list is skipped,
      // not returned, so the chain falls through to the next source instead
      // of serving an empty scope.
      // Do NOT send a User-Agent header. Verified Dec 6 from Cloudflare
      // egress (diag worker, two colos): adsb.lol returns 429 to any request
      // carrying a User-Agent (custom "MLS-Omega/1.0" AND browser UAs).
      // The live `fire` worker still sent one until Dec 7 — that was
      // 429ing the primary on most polls; removing it matches adsbproxyy.
      const fetchJson = async (u, ms) => {
        const c = new AbortController();
        const t = setTimeout(() => c.abort(), ms);
        try {
          const res = await fetch(u, {
            headers: { Accept: "application/json" },
            signal: c.signal,
          });
          if (!res.ok) return null;
          return await res.json();
        } catch { return null; } finally { clearTimeout(t); }
      };
      const fill = (tpl) => tpl.replaceAll("{lat}", lat).replaceAll("{lon}", lon).replaceAll("{dist}", dist);
      const upstreams = [env.ADSB_UPSTREAM_1, env.ADSB_UPSTREAM_2, env.ADSB_UPSTREAM_3]
        .filter(Boolean)
        .map(fill);
      const nonEmpty = (d) => { const ac = d && (d.ac || d.aircraft); return Array.isArray(ac) && ac.length ? ac : null; };
      const okHeaders = { "content-type": "application/json", "cache-control": "no-store", ...cors, ...secHeaders };
      const freshResp = (ac, source) => new Response(JSON.stringify({ ac, source }), { headers: okHeaders });
      const key = `${Math.round(Number(lat) * 10) / 10},${Math.round(Number(lon) * 10) / 10},${dist}`;
      const staleResp = (entry) => new Response(JSON.stringify({ ac: entry.ac, source: "cache", stale: true, ageSec: Math.round(entry.ageMs / 1000) }), { headers: okHeaders });
      // Last-good cache, three layers: in-memory (per isolate, fastest),
      // Cloudflare KV (GLOBAL — the per-colo Cache API below is the flaw:
      // Cloudflare routes consecutive polls to different colos/isolates
      // with different cache states, so the cache missed and the chain
      // returned empty), and the per-colo Cache API as a final fallback.
      // KV writes are throttled to at most once per 300s per location key
      // (free tier is 1,000 writes/day; one user polling every 10s would
      // otherwise cost ~8,640/day). Reads are cheap (100k/day free).
      const kvKey = `adsb:${key}`;
      const kvRead = async () => {
        if (!env.ADSB_KV) return null;
        try {
          const body = await env.ADSB_KV.get(kvKey, "json");
          if (!body || !Array.isArray(body.ac) || !body.ac.length) return null;
          return { ac: body.ac, ageMs: Date.now() - (body.cachedAt || 0) };
        } catch { return null; }
      };
      const kvWrite = async (ac) => {
        if (!env.ADSB_KV) return;
        try {
          const cur = await env.ADSB_KV.get(kvKey, "json");
          if (cur && Date.now() - (cur.cachedAt || 0) < 300000) return; // written recently
          await env.ADSB_KV.put(kvKey, JSON.stringify({ ac, cachedAt: Date.now() }), { expirationTtl: 900 });
        } catch { /* cache is best-effort; never break the response */ }
      };
      const cacheReq = new Request(`https://fire.xyqen.com/__adsb-cache?lat=${Math.round(Number(lat) * 10) / 10}&lon=${Math.round(Number(lon) * 10) / 10}&dist=${dist}`);
      const readSharedCache = async () => {
        try {
          const res = await caches.default.match(cacheReq);
          if (!res) return null;
          const body = await res.json();
          if (!body || !Array.isArray(body.ac) || !body.ac.length) return null;
          return { ac: body.ac, ageMs: Date.now() - (body.cachedAt || 0) };
        } catch { return null; }
      };
      const writeSharedCache = async (ac) => {
        try {
          await caches.default.put(cacheReq, new Response(JSON.stringify({ ac, cachedAt: Date.now() }), { headers: { "Content-Type": "application/json", "Cache-Control": "max-age=90" } }));
        } catch { /* cache is best-effort; never break the response */ }
      };
      const bestCache = async () => {
        const cached = ADS_CACHE && ADS_CACHE.key === key ? ADS_CACHE : null;
        const cacheAge = cached ? Date.now() - cached.ts : Infinity;
        const kv = await kvRead();
        const kvAge = kv ? kv.ageMs : Infinity;
        const shared = await readSharedCache();
        const sharedAge = shared ? shared.ageMs : Infinity;
        let best = null, bestAge = Infinity;
        if (cached && cacheAge < bestAge) { best = { ac: cached.ac, ageMs: cacheAge }; bestAge = cacheAge; }
        if (kv && kvAge < bestAge) { best = kv; bestAge = kvAge; }
        if (shared && sharedAge < bestAge) { best = shared; bestAge = sharedAge; }
        return best;
      };
      const openSkyAc = async (ms) => {
        const skyTpl = env.ADSB_UPSTREAM_OPENSKY || "";
        if (!skyTpl) return null;
        const dLat = Number(dist) / 60;
        const dLon = Number(dist) / (60 * Math.max(0.2, Math.cos((Number(lat) * Math.PI) / 180)));
        const sky = skyTpl
          .replaceAll("{lamin}", String(Number(lat) - dLat))
          .replaceAll("{lomin}", String(Number(lon) - dLon))
          .replaceAll("{lamax}", String(Number(lat) + dLat))
          .replaceAll("{lomax}", String(Number(lon) + dLon));
        const body = await fetchJson(sky, ms);
        if (!body) return null;
        const ac = [];
        for (const row of body.states || []) {
          if (!Array.isArray(row) || row[8] === true) continue;
          if (row[6] == null || row[5] == null) continue;
          ac.push({
            hex: String(row[0] || ""),
            flight: String(row[1] || "").trim(),
            lat: row[6],
            lon: row[5],
            alt_baro: (row[7] || 0) * 3.28084,
            gs: (row[9] || 0) * 1.94384,
            track: row[10] || 0,
          });
        }
        return ac.length ? ac : null;
      };
      // 1) Fresh cache wins — no upstream call at all. Cache-first (Dec 7):
      // the frontend polls every 10s, and hitting the primary first on
      // every poll burned one upstream call per poll, rate-limiting
      // adsb.lol from Cloudflare egress (observed Dec 7: ~half of Columbia
      // polls served stale cache while other colos got fresh upstream in
      // the same minute). Serving a <60s cache first cuts upstream calls
      // to ~1/min per location. The frontend flags it STALE, which is
      // honest — positions are up to 60s old. (This matches adsbproxyy,
      // whose cache-first flow never reached live traffic because only
      // the `fire` worker is routed.)
      const best = await bestCache();
      if (best && best.ageMs < 60000) return staleResp(best);
      // 2) Primary source, short timeout — the common case stays fast.
      if (upstreams[0]) {
        const ac = nonEmpty(await fetchJson(upstreams[0], 1500));
        if (ac) { ADS_CACHE = { key, ac, ts: Date.now() }; await writeSharedCache(ac); await kvWrite(ac); return freshResp(ac, "upstream"); }
      }
      // 3) Parallel fallback: remaining upstreams + OpenSky, first
      // non-empty wins. Worst case 1.5s + 2.5s = 4s, inside the
      // frontend's 7s abort.
      const rest = await Promise.all([
        ...upstreams.slice(1).map((u) => fetchJson(u, 2500)),
        openSkyAc(2500),
      ]);
      for (const d of rest) {
        const ac = Array.isArray(d) ? d : nonEmpty(d);
        if (ac) { ADS_CACHE = { key, ac, ts: Date.now() }; await writeSharedCache(ac); await kvWrite(ac); return freshResp(ac, "upstream"); }
      }
      // 4) Older cache as a last resort (up to 15 min — KV entries live 900s).
      if (best && best.ageMs < 900000) return staleResp(best);
      return new Response(JSON.stringify({ ac: [], msg: "upstreams busy — retry" }), {
        headers: okHeaders,
      });
    }

    const html = __HTML_JSON__;
    const withBeacon = html.replace("</head>", '<script async src="https://admin92.xyqen.com/api/track.js"></script></head>');
    const csp = [
      "default-src 'self'",
      "script-src 'self' 'unsafe-inline' https://admin92.xyqen.com",
      "style-src 'self' 'unsafe-inline' https://fonts.googleapis.com",
      "font-src https://fonts.gstatic.com",
      "connect-src 'self'",
      "img-src 'self' data: https://gibs.earthdata.nasa.gov",
      "frame-ancestors 'self'",
      "base-uri 'self'",
      "form-action 'none'",
    ].join("; ");
    return new Response(withBeacon, {
      headers: {
        "content-type": "text/html; charset=utf-8",
        "cache-control": "no-cache",
        "Content-Security-Policy": csp,
        ...secHeaders,
      },
    });
  }
};
