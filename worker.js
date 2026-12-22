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
    };

    if (request.method === "OPTIONS") {
      return new Response(null, { status: 204, headers: { ...cors, ...secHeaders } });
    }

    const lat = url.searchParams.get("lat");
    const lon = url.searchParams.get("lon");
    const dist = url.searchParams.get("dist") || "80";

    if (!lat || !lon) {
      return json({ error: "lat and lon required" }, 400, cors, secHeaders);
    }

    // Do NOT send a User-Agent header. Verified Dec 6 from Cloudflare
    // egress (diag worker, two colos): adsb.lol returns 429 to any request
    // carrying a User-Agent (custom "MLS-Omega/1.0" AND browser UAs), but
    // 200 with ~200 aircraft when no User-Agent is set. adsb.fi is 403
    // regardless of UA (blocked at their edge) and OpenSky hangs — both
    // stay as fast-failing fallbacks only.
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
    const key = `${Math.round(Number(lat) * 10) / 10},${Math.round(Number(lon) * 10) / 10},${dist}`;
    const staleResp = (entry) => json({ ac: entry.ac, source: "cache", stale: true, ageSec: Math.round(entry.ageMs / 1000) }, 200, cors, secHeaders);
    // Last-good cache, three layers: in-memory (per isolate, fastest),
    // Cloudflare KV (GLOBAL — the per-colo Cache API below is the flaw:
    // Cloudflare routes consecutive polls to different colos/isolates
    // with different cache states, so the cache missed and the chain
    // returned empty), and the per-colo Cache API as a final fallback.
    // KV writes throttled to at most once per 300s per location key
    // (free tier is 1,000 writes/day). Reads are cheap (100k/day free).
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
        await env.ADSB_KV.put(kvKey, JSON.stringify({ ac, cachedAt: Date.now() }), { expirationTtl: 1800 });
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
        await caches.default.put(cacheReq, new Response(JSON.stringify({ ac, cachedAt: Date.now() }), { headers: { "Content-Type": "application/json", "Cache-Control": "max-age=120" } }));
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
    // Cache-first flow (Dec 6). adsb.lol 429s Cloudflare egress
    // intermittently even with no User-Agent, so the upstreams cannot be
    // trusted on every poll. The frontend polls every 10s; serving a
    // <60s-old cache first keeps the scope populated and cuts upstream
    // calls to ~1/min per location (far less rate-limit pressure). The
    // frontend flags it STALE, which is honest. Only when the cache is
    // older than 60s (or empty) do we hit the upstreams; the last-good
    // cache is served for up to 30 min as a final fallback.
    const best = await bestCache();
    // 1) Fresh cache wins — no upstream call at all.
    if (best && best.ageMs < 60000) return staleResp(best);
    // 2) Primary source, short timeout — the common case stays fast.
    if (upstreams[0]) {
      const ac = nonEmpty(await fetchJson(upstreams[0], 1500));
      if (ac) { ADS_CACHE = { key, ac, ts: Date.now() }; await writeSharedCache(ac); await kvWrite(ac); return json({ ac, source: "upstream" }, 200, cors, secHeaders); }
    }
    // 3) Parallel fallback: remaining upstreams + OpenSky, first non-empty wins.
    const rest = await Promise.all([
      ...upstreams.slice(1).map((u) => fetchJson(u, 2500)),
      openSkyAc(2500),
    ]);
    for (const d of rest) {
      const ac = Array.isArray(d) ? d : nonEmpty(d);
      if (ac) { ADS_CACHE = { key, ac, ts: Date.now() }; await writeSharedCache(ac); await kvWrite(ac); return json({ ac, source: "upstream" }, 200, cors, secHeaders); }
    }
    // 4) Older cache as a last resort (up to 30 min — KV entries live 1800s).
    if (best && best.ageMs < 1800000) return staleResp(best);

    return json({ ac: [], msg: "upstreams busy — retry" }, 200, cors, secHeaders);
  },
};

function json(data, status, cors, secHeaders) {
  return new Response(JSON.stringify(data), {
    status,
    headers: { "Content-Type": "application/json", "Cache-Control": "no-store", ...cors, ...secHeaders },
  });
}
